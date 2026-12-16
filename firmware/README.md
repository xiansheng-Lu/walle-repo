# 瓦力固件 v0.1.3（ESP32-S3）— 对齐 interface-baseline **v3.2（I1/I2/I8 v1.3）**

> 算法侧现在就能真联调；上真机只换 `port/` 层，`core/` 一行不改。
> 协议以 `contracts/uart_protocol_v1.md`（I2 **v1.3**）与 `contracts/joint_table_v1.json`（I1 **v1.3**）为准，
> 与 `tools/fake_mcu`（Python 版假 MCU，I8 **v1.3**）**同一套帧格式**，两边可互相替换。

| 项 | 值 |
|---|---|
| 版本 | v0.1.3（M1 前） |
| 协议版本 | `VER=1`，载荷按 I2 **v1.3** |
| 目标芯片 | ESP32-S3-WROOM-1 **N16R8** |
| IDF | v5.3（v5.1+ 均可） |
| 主机测试 | **184 项全过**（含与 Python 金样本逐字节比对） |
| fake_mcu 自测 | **74 项全过** |

---

## 1. 目录结构

```
firmware/
├── CMakeLists.txt           ESP-IDF 工程入口
├── sdkconfig.defaults       S3 / 240MHz / 16MB / PSRAM 八线
├── core/                    ★ 纯 C，无 ESP-IDF 依赖，主机可直接编译
│   ├── walle_cfg.h          几何/阈值（I1 v1.2：r_ref 66.25、edge_rise 40、edge_abs 150、fwd_burst 2）
│   ├── joint_table.c        I1 默认值（NVS 标定后覆盖）
│   ├── proto.h / proto.c    I2 v1.2：CRC、重同步、序号窗、18 个 type（含 0x07）
│   ├── motion.h / motion.c  8 舵机 S 曲线 + 履带速度关键帧 + 三重限幅
│   ├── safety.h / safety.c  安全状态机：五条 ToF 判据 / 唇口互检 / TCRT 3ms / 急停 / deadman / 堵转
│   ├── commands.h / commands.c  8 条离线指令表（C1~C8）+ 前置条件
│   └── robot.h / robot.c    顶层：收帧分发 → 安全 → 运动 → 配额 → 遥测（20Hz）
├── port/                    换硬件只改这里
│   ├── board_pins.h         引脚全表（I6 v1.1：PCA9555 16/16）
│   ├── hal.h                端口接口（含 r_ref 的 NVS 读写钩子）
│   └── hal_esp32.c          LEDC / MCPWM / UART / I2C / PCA9555 / 3×ToF / 断电制动 / NVS
├── main/app_main.c          单任务 5ms 控制环 + r_ref 落 NVS
└── test/
    ├── Makefile
    ├── host_test.c          161 项单元/集成测试（不需要硬件）
    └── host_sim.c           ★ 真固件 core 跑在主机，stdio 直连上位
```

**分层铁律**：`core/` 不 include 任何 `esp_*`；`port/` 不含业务判断；`test/host_*.c` 只依赖 `core/`。

---

## 2. v3.1 基线落地清单

### 2.1 防跌落：判据只认"相对 r_ref 的变化量"（RFC-15）

几何：`h=28`、`θ=25°`、光斑 `D=42.0mm`（前缘前）、镜头后缩 `s=18.05`、标称斜距 `r_ref=66.25`。

`c = √(r²−h²) − s` 与 `edge_clear_mm` **已删除** —— 该式对 r 单调递增，方向与"边缘"相反
（桌沿让 r 变大，c 也变大），v3.0 的 `c≤20` 实际是近距障碍判据且在本几何永远打不到。

| # | 条件（每颗 ToF 独立，23ms≈2 帧确认） | 结论 | 锁存 | `EVENT(0x51)` arg |
|---|---|---|---|---|
| 1 | `Δr = r − r_ref > +40` | EDGE_STOP | 是 | 1 |
| 2 | `r > 150` 且 `r_ref < 120` | EDGE_STOP（绝对兜底） | 是 | 2 |
| 3 | 无效/无目标 连续 2 帧 | EDGE_STOP（**23ms 只报 EVENT，不报 FAULT**）+ 几何型禁行 | 是 | 3 |
| 4 | `Δr < −40` | 停车（障碍/台阶） | **否**（可 ARM 续行） | 5 |
| 5 | 其余 | 正常 | — | — |

- 优先级：`TCRT 失地 3ms`（否决，arg=通道号 4~8） > `ToF 规则 1/2/3`（23ms） > `IMU`。
- **`r_ref` 上电学习**：静止时每 600ms 采一点、5 点取中位数（`boot_median_5`），存 **NVS**（`port/hal_esp32.c`），
  下次上电直接回灌；**`0x07 TABLE_PRESET` 触发重学**（换桌面）。未学完前 STATE[44] 上报 255，判据按标称 66.25。
- 停车算术：`42.0 − 0.11×0.023×1000 − 0.11²/6 = 37.45mm ≥ 30` ✓
- **实测（主机仿真，见 §5）**：前进 **40.6mm**、倒车 **41.4mm**；Python 假 MCU **38.9mm**。
- 停车后 **后退 20mm**；**30s 内有边缘事件 → 限速 80mm/s**（A3）。

### 2.2 唇口 8mm 与 ToF 互检（0x0206，四个分支全部 900ms 长窗）

| 唇口 | ToF | 判读 | 停车 | 报障 |
|---|---|---|---|---|
| 有地面 | 规则 1~3 触发 | 正常边缘 | 23ms（按 ToF 停车，arg=1/2/3） | 不报 |
| 无地面 | 规则 1~3 触发 | 一致 | 23ms（arg=3 / TCRT 通道号） | 不报 |
| 无地面 | 仍在标称（`|r−r_ref|<20`） | 矛盾（ToF 被骗 / 唇口脏） | 3ms（唇口否决） | **900ms 满 → 0x0206** |
| 有地面 | 持续无目标 | ToF 故障 | 23ms（规则 3） | **900ms 满 → 0x0206** |

**安全账**：900ms 只延后"故障上报"，不延后停车，也不延后禁行 —— 宁可少报，不可晚停。
窗口内只留 `EVENT(0x50/0x51)` 痕迹；任一帧有效即清零重计。

### 2.3 "该方向禁行"的解除矩阵（v3.2 §3.2.3）

| 性质 | 触发 | 解除条件 | 实现 |
|---|---|---|---|
| **几何型** | 规则 1/2/3 的 EDGE_STOP | ① 后退 20mm 完成 ② 转向 ≥45° ③ 30s 无事件 | `sf.ban_mask` |
| **硬件型** | 持续无目标 >900ms、`0x0206`、唇口恒无地面 | ① 断电 ② **`0x07` 重跑自检且该路恢复**；**转向无效** | `sf.ban_hw_mask` / `sf.hw_lip` |
| **配额型** | `0x0207` | 转向 ≥45° 或断电 | `robot.fwd_burst` + `lock207` |

- 自检通过时清几何型 + 该路已恢复的硬件型；电源重启清全部。
- `0x0206` 不再允许**人工 ARM** 清（v3.1 的"ARM = 人工确认"作废），只认断电 / 自检通过。

### 2.4 前进配额（RFC-16 / A2 的可执行版）

| 项 | 实现 |
|---|---|
| 计数器 | `robot.fwd_burst`（u8），随 `STATE[45]` 上报 |
| +1 条件 | 任一次**实际位移 >5mm** 的前进（`MOVE kind=1/7` 或 `TWIST` 双轮同向为正） |
| 清零（仅三条） | ① **累计转向 ≥45°**（按 `yaw` 实际变化累计，spin/arc 都算）② **30s** 既无边缘事件也无前进命令 ③ 断电 |
| ARM 的作用 | **不清零**（否则"第 3 次"永远到不了） |
| 第 3 次前进 | 拒绝 + `FAULT(0x0207)` sev=error + `EVENT(0x51)` arg=**7** |
| `0x0207` 锁存类 | **`LATCH_TURN_OR_POWER`**：ARM 返回 status=2；仅"转向 ≥45°"或断电可清 |
| 锁存期间允许 | **只允许转向**：`MOVE kind=3/4/5/6`、单次 ≤90°、`vmax 0.06m/s`、8 路全绿；禁前进/后退 |

> 配额锁存与"禁行"是两件事：**禁行管"当下能不能继续"**（几何型后退 20mm 即解），
> **配额管"还能试几次"**（转向 ≥45° 或断电）。两者分开后，第 2 次前进不会被规则 3 的禁行挡掉。

### 2.5 I2 v1.3 协议

- `STATE` 第 **43~45** 字节 = `tof_min_mm / tof_ref_mm / fwd_burst`，**删 `edge_clear_mm`**，46~47 置 0，**帧长仍 70B**。
  `tof_min_mm`：3 颗 ToF 的最小有效斜距（0~250，255=全无效）。
  `tof_ref_mm`（v1.3 定死）：两颗前 ToF 的 `r_ref` **取较小者**；`0~250` 有效（>250 **饱和到 250**），
  `251~254` 保留不用，`255`=未学习（两颗都学完才算学到）。
  **规则 1/2 内部一律用每颗自己的 `r_ref`，不读这个上报字节**（上报值只给算法判"学没学到/是不是玻璃桌"）。
- `0x07 TABLE_PRESET` 第 3 字节改名 `edge_rise_mm`（原 `edge_jump_mm`），语义 = 规则 1 的 Δr 门限；
  收到即触发 `r_ref` 重学。
- `0x04 SAY_LOCAL` 尾部 `act / lib_id / lib_ver`；`0x07` 下行 8B / 上行 4B / 需 ACK。

### 2.6 I3 v1.1 动作脚本

- `to` 对 **M1/M2 为 mm/s（线上 0.1mm/s）**：`core/motion.c` 里作为**履带速度关键帧**执行，
  `dur` 参与保持时间，`task`（距离/角度闭环）优先。
- 关节与履带的 `dur` 校验都补上**峰值系数 1.5**：`dur ≥ 1.5·Δ/vmax`。
  实测 J1 `Δ770(限幅) → dur=963ms`（请求 100ms）。

### 2.7 I6 v1.1 端口

- PCA9555 16/16 用满：5 路 TCRT（含 LIP）、急停、充电 ×2、nFAULT、3×XSHUT、PI_RUN、CAM_IND、KEY_FUNC、nSLEEP。
- 3V3 改 buck；断电制动 NFET ×2（`5V_E` 掉电即短接电机绕组）；ToF 0x29/0x2A/0x2B 分时改址。

---

## 3. 三条使用路径

### 3.1 算法联调：主机仿真（推荐）

```bash
cd firmware/test && make sim
./host_sim.out --edge 320          # 到桌沿 320mm
./host_sim.out --soc 30 --estop    # 低电量 / 按着急停
```

```python
import subprocess, sys
sys.path.insert(0, "tools")
from fake_mcu import frame as F
p = subprocess.Popen(["firmware/test/host_sim.out"], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
p.stdin.write(F.encode(F.HEARTBEAT, 1, F.p_heartbeat(3, 0)))
p.stdin.write(F.encode(F.ARM, 2, F.p_arm()))
p.stdin.write(F.encode(F.TABLE_PRESET, 3, F.p_preset(3, 50, 1, 60, 80, 0x0D)))
p.stdin.write(F.encode(F.MOVE, 4, F.p_move(1, 60, 1500, 5000)))
```

### 3.2 台面联调：ESP32-S3-DevKitC

只接 UART 也能跑：ToF 读不到时 STATE 的 `tof_ref_mm=255`、`tof_min_mm=255`，
安全层按 fail-safe 禁行，STATE/EVENT/ACK/时间同步照常。
（注意：ToF 与唇口同时"有地面/无目标"的互检在 ToF 缺席时不会误报 —— 互检要求两颗前 ToF 都完成 `r_ref` 学习。）

### 3.3 整机：自研板（改线只改 `port/board_pins.h`）

---

## 4. 主机测试

```bash
cd firmware/test && make          # 构建并运行（无硬件）
```

无 `cc` 时用 Zig 的 C 前端：

```bash
cd firmware/test
python3 -m pip install --user ziglang
python3 -m ziglang cc -std=c11 -O1 -Wall -Wextra -o host_test.out host_test.c ../core/*.c -lm && ./host_test.out
```

| 组 | 用例 | 断言要点 |
|---|---|---|
| 协议 | CRC 标准向量 / 往返 / 重同步 / 坏包 / 序号回退 | 逐字节 |
| 协议 | **STATE 70B 金样本** | 与 `fake_mcu` 一致；43/44/45 = tof_min/tof_ref/fwd_burst，46/47=0 |
| 协议 | **0x07 往返** | ACK status=0、上行 4B、`edge_rise_mm`、`preset_vmax`、**触发 r_ref 重学**；坏长度拒 |
| 判据 | **规则 1** `Δr=+44` | EDGE_STOP、arg=1、`FAULT 0x0010`；条件仍在时 ARM 被拒 |
| 判据 | **规则 2** `r=155, r_ref=115` | EDGE_STOP、arg=2（Δr 只有 +40，只能靠绝对兜底） |
| 判据 | **规则 3** 后向 ToF 无效 2 帧 | EDGE_STOP、arg=3、`SABAN_REAR`，**23ms 不报 FAULT**；禁行期间后退不动、前进正常 |
| 判据 | **规则 4** `Δr=−45` | 只停车：不进 EDGE_STOP/FAULT、`armed` 保持、arg=5；障碍消失可直接续行 |
| 判据 | **r_ref 学习** | 1.4s 未学完/不写 NVS；3s 后 5 点中位数=66；离群点不影响；NVS 回灌后不再学 |
| 互检 | **0x0206 A/B（900ms）** | 200ms 时只有 EDGE_STOP、无 0x0206；900ms 满才 FAULT + 硬件型禁行；**ARM 被拒**；`0x07`+该路恢复才清 |
| 禁行 | **解除矩阵** | 几何型：后退完成即解除；持续无效 >900ms 升级硬件型；硬件型转向无效、ARM 无效 |
| 遥测 | **tof_ref_mm 饱和** | 两前取较小者；>250 → 250（不出现 251~254）；只有一颗学完 → 255 |
| 配额 | **fwd_burst** | 两次前进=2；第 3 次拒 + `FAULT 0x0207` + `EVENT 0x51 arg=7`；ARM 无效 |
| 配额 | **锁存期只转向** | 前进/后退不动；>90° 拒；`vmax ≤60mm/s`；转向 ≥45° 后锁与配额一并清 |
| 配额 | **30s 静默** | 无边缘事件且无前进命令 30s → 清零 |
| 遥测 | **STATE v1.2** | `tof_min_mm` 取 3 颗最小、全无效=255；`tof_ref_mm` 未学=255；`fwd_burst` 随命令变化 |
| 运动 | 速度限幅（峰值系数 1.5） | J1 峰值 ≤120°/s、`dur=963ms` |
| 运动 | 眼睛先行 | 头段 `t0 ≥ 眼段 t0 + 80ms` |
| 安全 | 前进/倒车冲边缘 | 停车 **40.6 / 41.4mm ≥ 30** |
| 安全 | deadman / 急停锁存 / ARM 拒绝 / 堵转 / CRC 风暴进 L4 | — |
| 安全 | **A3 限速** | 边缘事件后 `vcap=80`，30s 后恢复 110 |
| 遥测 | STATE 20Hz | 1s 内 19~21 帧 |
| 指令 | 8 条指令桩 | 前置条件（8 路着地/电量/充电/说话）与置信度门限 |

---

## 5. 已验证项（实跑）

```
== walle firmware v0.1.2 主机测试 ==
    edge_fwd: 停在距桌沿 40.6 mm，采到 60 帧 STATE
    edge_rev: 停在距桌沿 41.4 mm
    rule1: Δr=44 → EDGE_STOP
    J1 Δ770 dur=963ms
184 passed, 0 failed
```

C 固件 ↔ Python 上位（`host_sim.out` + `fake_mcu.frame`，v1.2）：

```
STATE n=174 len=70
上电 3.5s（静止学习）：{'state':1,'ir_mask':31,'tof_min_mm':66,'tof_ref_mm':255}
学习完成：            {'tof_ref_mm':66}
发 0x07 后：          {'tof_ref_mm':255}   ← 换桌面即重学
MOVE 150mm 后：       {'state':3,'fwd_burst':1}
acks ['08020000','07030000'] up ['03ff0000'] events ['3000']
```

`python3 -m fake_mcu.selftest` → **74 passed, 0 failed**
（新增：压沿 900ms 窗内零 `0x0206`、禁行双性质解除、`tof_ref_mm` 饱和、r_ref 学习、五条判据、配额锁存、STATE 43~45，回归基线 37±3mm = 38.9mm）。

| 验证项 | 结论 |
|---|---|
| 协议逐字节兼容（70B STATE、0x07、0x04） | ✅ |
| 防跌落：前瞻 42mm、23ms 确认、停车 ≥30mm | ✅ 40.6 / 41.4（C），38.9（Python） |
| 五条判据（Δr/绝对/无效/障碍/正常） | ✅ 逐条单测 |
| r_ref 5 点中位数学习 + NVS + 0x07 重学 | ✅ 主机侧；NVS 实机待 M1 |
| 唇口 8mm 与 ToF 互检（900ms 长窗、只延后上报） | ✅ |
| 禁行双性质解除矩阵（几何 / 硬件 / 配额） | ✅ |
| `tof_ref_mm` 取两前较小者 + 250 饱和 + 255 未学习 | ✅ |
| 前进配额 + `LATCH_TURN_OR_POWER` + 只转向 | ✅ |
| A3 限速（30s 内 80mm/s） | ✅ |
| 速度关键帧（I3 v1.1 `to=mm/s`）与 1.5 峰值系数 | ✅ |
| ESP-IDF 编译 | ⚠️ 未在沙箱验证（无 IDF） |
| 真机 ToF/IMU/灯/音频 | ⚠️ v0.1 范围外 |

---

## 6. 与契约对应 & 已知差异

| 契约 | 落点 | 状态 |
|---|---|---|
| I1 v1.3 | `core/walle_cfg.h` + `contracts/joint_table_v1.json` 的 `safety` 段（+900ms / 禁行矩阵 / tof_ref 上报规则） | 已同步 |
| I2 v1.3 | `core/proto.c`（STATE 43~45 / 0x07）+ `robot_tof_ref()` 饱和规则 | 已实现 |
| I3 v1.1 | `motion_schedule` + `motion_move` | 已实现（mm/s、1.5 峰值系数） |
| I6 v1.1 | `port/board_pins.h`、`hal_esp32.c` | 已接（5 TCRT、3 XSHUT、断电制动） |
| I8 v1.3 | `test/host_sim.c` + `tools/fake_mcu`（900ms 窗 / 禁行矩阵 / 饱和） | 两套并存，接口一致 |
| I10 v1.4 | `proto.h` 的 `F_*` | `0x0206` 只在 900ms 窗口满置位；`0x0020` 降为**自检期专用**（运行时不发） |

**v3.1 的三条解释性取舍已被架构确认（R3/R4/R5），本版按 v3.2 落地**

| 取舍 | 结论 | 本版实现 |
|---|---|---|
| **R3** 规则 3 与互检 B 是同一现象 | 规则 3 先停（23ms，只报 EVENT），互检用 900ms 长窗兜 ToF 真故障 | `tof_scan` 触发时不 `fault()`；`lip_interlock` 两分支都 900ms |
| **R4** 禁行解除条件 | 转向 ≥45° 只解**几何型**；硬件型只能断电/自检通过 | `ban_mask` 与 `ban_hw_mask` 分开；`0x07` → `safety_selftest_restart` |
| **R5** `tof_ref_mm` 单字节 | 两前取较小者、250 饱和、255 未学习；规则 2 用每颗自己的 r_ref | `robot_tof_ref()`；`tof_ref(s,i)` 不读上报值 |

其余：`tof_clear` 前置条件用"未判到边缘且前向未禁行"；`speaking` 暂由 `HEARTBEAT.degrade==0xFF` 占位。

> 故障码分工：`0x0020 TOF_TIMEOUT` 只在**上电自检窗口**内出现（说明某颗 ToF 上电起就没读到东西）；
> 运行期的测距超时/无目标一律由 `0x0206` 承担，固件运行期不发 `0x0020`。算法侧不要等 `0x0020`。
>
> 已知边界：`tof_valid_mm` 仍按 I1 的 `[40,400]`。玻璃桌 `r_ref≈1000` 超出该区间，
> 学习与规则 1 都会把它当"无目标"，实际靠 `preset=3` 降速 + 唇口否决兜底。若后续要在玻璃上跑规则 1，
> 需要 RFC 把 `tof_valid` 上限抬到 `max(400, 1.5·r_ref)`。

---

## 7. 下一步（M1）

1. PCNT + QMI8658 闭环；2. WS2812 RMT；3. VL53L1X ULD 落地 + `0x07` 参数实测；
4. 台面 5 次复现 A1 触发距离（判据 ≥35mm）；5. 后 ToF 窗口对称件到货后补倒车 A1；
6. 实机验证 NVS 里的 `r_ref` 换桌后重学（`0x07` → 断电 → 上电）。
