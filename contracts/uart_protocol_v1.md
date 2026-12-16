# I2 通信协议 · Pi ⇄ ESP32-S3（UART 3Mbps）

| 项 | 内容 |
|---|---|
| 版本 | **v1.3**（M0 冻结；字段只增不改，改动走 RFC + 版本号 +1）<br>v1.1：STATE 40~47 重排、新增 0x07、0x04 增 act/id/ver<br>v1.2：STATE 43~45 = `tof_min_mm`/`tof_ref_mm`/`fwd_burst`，删 `edge_clear_mm`；0x07 改名 `edge_rise_mm`；EVENT(0x51) arg=7 = 配额<br>**v1.3（interface-baseline v3.2）**：`tof_ref_mm` 语义定死（两前取较小者、250 饱和、251~254 保留、255 未学习），布局不变 |
| 物理层 | UART，8N1，**3 000 000 bps**，无流控，3.3V TTL，共地 |
| 线序 | 见 `pinmap_v1.md` §3（6pin JST-GH：TX/RX/ALIVE/RUN/GND/GND） |
| 字节序 | **小端（LE）** |
| 定长整数 | `u8 / u16 / i16 / u32` 均为定长 |
| 角度单位 | `i16`，**0.1°**（例：`-775` = −77.5°） |
| 长度单位 | `i16`，**0.1mm** |
| 最大载荷 | **1024 B**（整帧最大 1034 B，线上耗时 ≤2.8 ms） |

> 本文件是**唯一权威帧定义**。固件（C）与 `fake_mcu.py`（Python）都从本文件生成/对照，不允许在代码里私自加字段。

---

## 1. 帧格式

```
 0      1      2     3     4      5      6      7      8           8+LEN  10+LEN
 +------+------+-----+-----+------+------+------+------+-----------+------+------+
 | 0xAA | 0x55 | VER |TYPE |   SEQ (u16)  |   LEN (u16)  |  PAYLOAD  | CRC16 (u16)|
 +------+------+-----+-----+------+------+------+------+-----------+------+------+
   1B     1B    1B    1B     2B            2B            LEN B         2B
```

| 字段 | 说明 |
|---|---|
| `SOF` | 固定 `0xAA 0x55`。接收端失步时逐字节搜索该双字节 |
| `VER` | 当前 `0x01`。接收端遇到 `VER > 支持版本` → 丢弃该帧并上报 `EVENT(0x0E)`，**不静默** |
| `TYPE` | 见 §2 |
| `SEQ` | 发送方**每帧单调 +1**，`0xFFFF` 之后回绕到 `0x0001`（跳过 0）。接收端维护 64 位滑窗，重复/回退序号**丢弃**并计数 |
| `LEN` | payload 字节数，`0 ≤ LEN ≤ 1024`。超界立即丢弃（防缓冲区攻击） |
| `CRC16` | **CCITT-FALSE**：poly `0x1021`，init `0xFFFF`，不反射，xorout `0x0000`；覆盖范围 = `VER` 到 `payload` 末字节（即帧内偏移 2 … 8+LEN−1），**不含 SOF 和 CRC 自身** |

CRC 参考实现（两端必须逐字节一致，用 §9 的金样本自测）：

```c
uint16_t crc16_ccitt_false(const uint8_t *p, size_t n) {
    uint16_t crc = 0xFFFF;
    while (n--) {
        crc ^= (uint16_t)(*p++) << 8;
        for (int i = 0; i < 8; i++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}
```

**三条铁律（继承架构 §5.2，并给出实现口径）**

1. **运动 TTL 300ms**：MCU 侧任何"会产生运动"的指令（`0x01/0x05/0x06`）都记 `t_last_motion_cmd`；距现在 >300ms 且未收到新的 `0x7F HEARTBEAT`（内部刷新该时间戳）→ 立即按 S 曲线减速到 0 并进入 `HOLD`，上报 `EVENT(0x40 deadman)`。**心跳只续期"运动许可"，不续期"位置目标"。**
2. **CRC 错包丢弃并计数**；连续 **5** 包 CRC 错 → 进 L4（纯 MCU 独立运行），上报 `FAULT(0x0070)`。
3. **`SEQ` 严格递增**，乱序/重复包丢弃（防旧动作覆盖新动作）。

---

## 2. TYPE 总表

| TYPE | 名称 | 方向 | 频率 | 载荷 | 需 ACK |
|---|---|---|---|---|---|
| `0x01` | `MOTION_SCRIPT` | Pi→MCU | 事件 | 关节关键帧段 | 否（用 STATE 反馈） |
| `0x02` | `AUDIO_DOWN` | Pi→MCU | 流式 20ms/块 | TTS PCM | 否 |
| `0x03` | `LED` | Pi→MCU | 事件 | 眼灯/胸灯 | 否 |
| `0x04` | `SAY_LOCAL` | Pi→MCU | 事件 | 本地音效 ID | 否 |
| `0x05` | `TWIST` | Pi→MCU | 流式 20Hz（手动） | 左右轮速 | 否 |
| `0x06` | `MOVE` | Pi→MCU | 事件 | 高层移动原语 | 否 |
| `0x07` | `TABLE_PRESET` | 双向 | 事件 | 表型预设（下行 8B / 上行 4B） | **是** |
| `0x08` | `ARM` | Pi→MCU | 事件 | 运动使能 | **是** |
| `0x09` | `CONFIG` | Pi→MCU | 事件 | key/value | **是** |
| `0x10` | `STATE` | MCU→Pi | **20Hz** | 全量状态 | — |
| `0x11` | `EVENT` | MCU→Pi | 事件 | 事件码 | — |
| `0x12` | `AUDIO_UP` | MCU→Pi | 流式 20ms/块 | 麦 PCM（AEC 后） | — |
| `0x13` | `FAULT` | MCU→Pi | 事件 | 故障码 | — |
| `0x14` | `CONFIG_REPORT` | MCU→Pi | 事件 | 当前配置回读 | — |
| `0x20` | `TIME_SYNC_REQ` | Pi→MCU | 1Hz | t0 | — |
| `0x21` | `TIME_SYNC_RESP` | MCU→Pi | 1Hz | t0/t1 | — |
| `0x22` | `ACK` | 双向 | 事件 | 对某帧的应答 | — |
| `0x23` | `CMD_WORD` | MCU→Pi | 事件 | 离线命令词命中 | — |
| `0x7F` | `HEARTBEAT` | Pi→MCU | **10Hz** | 降级等级 | 否 |

---

## 3. 载荷定义

### 3.1 `0x01` MOTION_SCRIPT（Pi→MCU）

与架构冻结的 `motion_script_v1.schema.json` **一一对应**（JSON 是 Pi 侧表示，本表是线上表示）。

```
off sz  field
0   1   n_seg            关键帧段数（0~32）
1   1   flags            bit0=允许移动 bit1=抢占当前动作 bit2=要求边缘守卫 bit3=带 pose_from
2   1   priority         10~100，沿用架构 §8.4 的优先级表
3   1   t_ref            0=now（收到即排程）1=audio_start（以指定音频流首样本为原点）
4   2   ref_stream_id    t_ref=1 时有效，0=无效
6   4   script_hash      script_id 字符串的 CRC32，仅用于日志关联（字符串本体不上线）
10  2   transition_ms    抢占过渡段，下限 80
12  2   script_counter   单调 +1（u16），MCU 丢弃回退值 → 与帧头 SEQ 双保险
14  [20] pose_from        仅 flags.bit3=1：J1..J8、M1、M2 共 10×i16（0.1 单位）
... ... 段表，每段 10 B
```

段（10 B）：

| off | sz | 字段 | 说明 |
|---|---|---|---|
| 0 | 1 | `joint_id` | 见下表；`0x00` 非法 |
| 1 | 1 | `seg_flags` | bit0=相对当前位置；bit1=覆盖速度上限；bit2=编译器已做"眼睛先行"补偿；bit3..7 保留 |
| 2 | 2 | `to` | 目标位置，`i16`，0.1 单位（J1~J6 0.1°，J7/J8 0.1mm，M1/M2 **0.1mm/s**） |
| 4 | 2 | `t_start` | 相对 `t_ref` 的起手延迟，ms（0~5000，负数不允许，见 RFC-14） |
| 6 | 2 | `dur` | 段时长，ms（≥40；0 由 MCU 按 vmax 补齐，仅用于眼睛这类轻关节） |
| 8 | 1 | `easing` | 0=linear 1=scurve（架构 JSON 的两个值）2=quintic 3=const-v（扩展，可选） |
| 9 | 1 | `rsvd` | 0 |

**joint_id 映射**：`1..8` = J1..J8，`0x10` = M1 左履带，`0x11` = M2 右履带。

> **RFC-13（给架构）**：`motion_script_v1.schema.json` 里 `to` 的单位写"M1/M2 为 m/s"。线上 `i16` 若按 0.1 m/s 解析，分辨率只有 100 mm/s，等于不可用。**建议把该字段改为 mm/s**（本协议按 0.1mm/s 编码，范围 ±3276 mm/s，够用）。
>
> **RFC-14（给架构）**：`script_id` 是 8~32 位十六进制字符串，线上不传原文，只传 CRC32；**排序与去重由 `script_counter` + 帧头 `SEQ` 负责**。`pose_from` 为空时 MCU 用 STATE 的实际位姿（≤50ms 陈旧）兜底。`t_start` 必须非负——架构要求"眼睛先行减 100ms 后 `max(0,…)`"，这条由 Pi 侧保证，MCU 遇到负数直接丢弃该段（`EVENT(0x43)`）。

**MCU 侧必做的三重限幅（不信任上位）**

1. 行程：clamp 到 `joint_table` 的 `min/max`（软限位）。
2. 速度：`dur` 必须按**峰值角速度**算：`dur ≥ k·|Δ|/vmax`，其中 k 为缓动峰值系数（linear 1.0 / scurve **1.5** / quintic **1.875** / 梯形 1.25）。**架构 §8.3 与 schema 注释里的 `dur ≥ 峰值系数 × Δ / vmax` 少乘了这个系数**，照它做实测角速度会超 50%。不满足时固件自动延长 `dur`，上报 `EVENT(0x43 clamped)`。
3. 眼睛先行：若同一脚本内头部（J1/J2）的 `Δ>5°`，则要求至少一个眼部（J3/J4）段的 `t_start ≤ 头段 t_start − 80ms`；不满足时 MCU 把头段 `t_start` 顺延，上报 `EVENT(0x44 eye_ahead_fix)`。

**t_ref=audio_start 的排程规则**（实现"动作与声音同拍"，T6 契约）

```
MCU 收到 t_ref=1 的脚本时并不立即排程，而是等 ref_stream_id 的第一帧音频开始播放，
以"已播放样本数 / 24000"作为时间原点，把各段 t_start 加上该原点后再插补。
若 500ms 内该音频流没来 → 退回 now 排程并上报 EVENT(0x4A t_ref_timeout)。
```

### 3.2 `0x02` AUDIO_DOWN（Pi→MCU，TTS 音频）

```
0  2  stream_id
2  4  frame_idx       帧计数（丢帧检测，0 起）
6  1  codec           0 = PCM16LE / 24000Hz / 单声道
7  1  flags           bit0=本流最后一帧  bit1=立即播放（不预缓冲）  bit2=打断前的静音冲洗
8  2  n_samples       本帧采样数（20ms ⇒ 480）
10 ... int16[n_samples]
```

- **20ms/块，960B**（架构 §5.2 原写 40ms，与 ≤1024B 上限冲突：40ms×24k×2B = 1920B，**已按 20ms 修正**，见协议 RFC-02）。
- MCU 侧三级缓冲（3 块 = 60ms）。缓冲下溢 → 补静音 + `EVENT(0x45 underrun)`，**不阻塞 UART**。
- `flags.bit0` 到达后，等最后一帧播完再回 `EVENT(0x46 speak_end)`。

### 3.3 `0x03` LED（Pi→MCU）

```
0  1  mode      0=off 1=solid 2=breathe 3=blink 4=fade
1  1  target    bit0=左眼 bit1=右眼 bit2=胸灯
2  3  r,g,b
5  2  period_ms 呼吸/闪烁周期（0=用默认 1200ms）
7  1  brightness 0~100
```

### 3.4 `0x04` SAY_LOCAL（Pi→MCU）

```
0  1  sound_id 1~8（= 音效库里的 F1~F8，取数字部分；如 local_commands_v1.json 的 sfx:"F6" → 6）
1  1  gain_pct 0~100（默认 80）
2  1  act      0=play 1=fade_out(30ms) 2=stop_immediate   ← v1.1 新增
3  1  lib_id   音效库 ID（0=当前）                        ← v1.1 新增
4  1  lib_ver  音效库版本（MCU 回读到 STATE.filler_ver）  ← v1.1 新增
```
> v1.0 只有前 2 字节。解析端按 `LEN` 取，**旧帧（2B）仍合法**，缺省 `act=play / lib_id=0 / lib_ver=0`。

> 占位音效（打断用"嗯…"）与命令词反馈音共用这 8 个 ID，**必须与 TTS 音色同源**（C5 的保留条款）。

### 3.5 `0x05` TWIST（Pi→MCU，手动/网页直控）

```
0  2  v_l   i16  mm/s，−110~+110
2  2  v_r   i16  mm/s
4  2  ttl_ms u16 ≤300（同时作为本帧有效期的显式声明；MCU 取 min(ttl, 300)）
```
- 仅用于网页遥控/算法调试。**经 MOVE 相同的安全层**（限速、防跌落、电池 ≤8% 禁行）。

### 3.6 `0x06` MOVE（Pi→MCU，高层移动原语）

```
0  1  kind      0=stop 1=fwd 2=back 3=left 4=right 5=spin_cw 6=spin_ccw 7=approach_edge
1  1  speed_pct 0~100 → 0~110 mm/s（MCU 再按电量/边缘距离二次限速）
2  2  amount    i16，**0.1 单位**：直线 0.1mm（5000=500mm，0=不限由 TTL 控），转向 0.1°（3600=360°）
4  2  timeout_ms u16 ≤10000
6  1  flags     bit0=允许原地转向  bit1=完成后自动抬头
```

**模型白名单映射**（`model_output_v1.schema.json` → `kind`）：

| `move` | `kind` | 本地默认参数 |
|---|---|---|
| `none` | 0 | — |
| `forward` | 1 | 150mm，speed 50 |
| `back` | 2 | 100mm，speed 40（≤40mm/次） |
| `turn_left` / `turn_right` | 3 / 4 | 90°，speed 40 |
| `spin` | 5（默认顺时针） | 360°，speed 50，要求 7 传感器全部着地 |
| `approach_edge` | 7 | 40mm/s，遇边缘即停 |

模型**没有**距离字段，`amount` 一律由本地策略给（架构 §8.2）。

### 3.7 `0x07` TABLE_PRESET（双向，需 ACK；v1.1 新增，v1.2 改字段名）

**下行 8B**

```
0  1  preset_id            0 auto 1 light_wood 2 white_matte 3 glass 4 dark_cloth 5 unknown
1  1  tof_timing_budget_ms 20（默认）/ 50（玻璃：加长积分）
2  1  tof_roi              0=8×8 / 1=4×4
3  1  edge_rise_mm         40 默认 / 60（玻璃）；规则1 的 Δr 门限 = r - r_ref 超过它即判边缘
4  1  vmax_mmps            110 / 80 / 60
5  1  flags                bit0 允许 spin bit1 允许移动 bit2 启用唇口否决 bit3 要求 8 路全绿
6  2  rsvd                 置 0
```

**上行 4B（应用后的回读）**

```
0  1  preset_id
1  1  ground_mask   b0 ToF-FL b1 ToF-FR b2 ToF-R，b3~b7 = TCRT FL/FR/RL/RR/LIP（1=有地面）
2  1  tof_signal_rate 0~4 分档（替代原 IR ADC 强度）
3  1  rsvd
```

- **只允许包含电控能执行的量**：TCRT 是 LM393 数字 DO，没有 ADC 通道；禁止任何模拟阈值参数。
- `preset_id=3`（玻璃）时 MCU 强制 `vmax ≤ 60`、禁 spin、启用唇口否决。
- **收到 0x07 即触发 r_ref 重学**（换桌面）：清 NVS 里的旧 `tof_ref`，回落标称 66.25，重新取 5 点中位数。
- ACK 语义同 `0x08/0x09`：`status=0` 应用成功，`1` 长度/取值非法，`2` 当前状态拒绝。

> **type 号登记**：`0x05` 已被 `TWIST` 占用，因此表型预设用 **`0x07`**；下一个新类型从 `0x0A` 起，不得复用。

### 3.7 `0x08` ARM（Pi→MCU，需 ACK）

```
0  1  magic 0xA5
1  1  flags bit0=允许移动 bit1=允许舵机上电
```
- 上电、急停复位、故障清除后**必须**收到一次 `ARM` 才允许 PWM 输出。
- MCU 拒绝时回 `ACK(status=2 not_armed)`。

### 3.8 `0x09` CONFIG（Pi→MCU，需 ACK）

```
0  1  key_len
1  1  val_len
2  key_len  key   ASCII，见下表
... val        字符串或原始字节
```

| key | val | 说明 |
|---|---|---|
| `table` | `light_matte` / `white` / `glass` / `cloth` | 桌型预设，直接换 ToF/TCRT 阈值组（C8） |
| `vmax` | `0.03`~`0.11` | 全局限速 |
| `tof_budget_ms` | `20`/`33`/`50` | ToF 测距时间预算 |
| `servo_db_us` | `0`~`8` | 舵机死区 |
| `log_level` | `0`~`3` | |

### 3.9 `0x10` STATE（MCU→Pi，20Hz）

```
off sz  field
0   4   ts_us         u32 MCU 单调 µs（与 Pi 时基同步后用于验收举证）
4   2   vbat_mv       u16
6   1   soc_pct       u8 0~100
7   1   flags         bit0 exec_on bit1 estop bit2 charging bit3 full bit4 moving bit5 armed bit6 L4
8   2   ibat_ma       i16，放电为正
10  16  joint[8]      i16 × 0.1°（J7/J8 为 0.1mm）
26  4   motor_rpm[2]  i16
30  4   motor_ma[2]   i16
34  4   tof[2]        u16 mm（前左/前右；0xFFFF=无效）
38  2   tof_rear      u16 mm
40  1   ir_mask       bit0 FL bit1 FR bit2 RL bit3 RR bit4 LIP（1=有地面）  ← v1.1
41  1   filler_ver    本地音效库版本号（0x04 的 lib_ver 回读）              ← v1.1
42  1   table_preset  表型预设 ID（0x07 回读）                              ← v1.1
43  1   tof_min_mm    3 颗 ToF 的最小有效斜距（0~250，255=全无效）           ← v1.2
44  1   tof_ref_mm    前两颗 r_ref 的较小者（0~250，>250 饱和为 250；
                       251~254 保留，255=未学习）                                 ← v1.3
45  1   fwd_burst     前进配额已用次数（0~2，≥3 应已锁存 0x0207）            ← v1.2
46  2   rsvd          置 0                                                   ← v1.2
48  12  imu           i16 ax,ay,az (mg) / gx,gy,gz (0.1dps)
60  1   state         0 INIT 1 SELFTEST 2 HOLD 3 ARMED 4 MOVING 5 EDGE_STOP 6 ESTOP 7 FAULT 8 L4 9 SHIPDOWN
61  1   degrade       0~4
62  2   fault_flags   u16 当前激活故障位图（见 fault_codes_v1.md）
64  1   fault_count   u8 累计故障计数
65  5   rsvd          置 0
```
共 **70 B**（`tools/fake_mcu/selftest.py` 有断言）。20Hz ⇒ 1.4 KB/s。

> **`edge_clear_mm` 已删除**（RFC-15：`c = √(r²−h²)−s` 对 r 单调递增，方向与"边缘"相反）。
> 算法侧改为读 `tof_min_mm` / `tof_ref_mm` / `fwd_burst`，**不再自己算边缘余量**。

### 3.10 `0x11` EVENT（MCU→Pi）

```
0  1  code    见 §6 事件码
1  1  arg     u8 参数（关节 ID / 传感器 ID / 等级）
2  4  ts_us
6  2  detail_len
8  ...detail_utf8（JSON 片段，可空）
```

### 3.11 `0x12` AUDIO_UP（MCU→Pi，麦克风）

```
0  2   stream_id
2  4   frame_idx
6  1   codec     0 = PCM16LE / 16000Hz / 单声道（AEC+NS 后）
7  1   flags     bit0=vad_active bit1=afe_processed bit2=本帧有效 bit3=满帧
8  2   n_samples 20ms ⇒ 320
10  ... int16[320]   ⇒ 640B
```

### 3.12 `0x13` FAULT

```
0  2  code       见 fault_codes_v1.md
2  2  arg
4  1  severity   0=info 1=warn 2=error 3=fatal
5  1  rsvd
6  4  ts_us
```

### 3.13 `0x14` CONFIG_REPORT

```
0  2  total_len
2  ...JSON（如 {"table":"light_matte","vmax":0.10,...}）
```

### 3.14 `0x20 / 0x21` TIME_SYNC

```
REQ (Pi→MCU):  0  4  t0_us (Pi 发送时刻)
RESP (MCU→Pi): 0  4  t0_us (回显)   4  4  t1_us (MCU 收到时刻)   8  2  processing_us
```
Pi 侧：`offset = ((t1 − t0) + (t1 − t2)) / 2`（t2 = Pi 收到时刻），取 9 次中位数。
要求：**1Hz 常发**；偏差 >10ms 时 Pi 记 `EVENT(0x47 clock_jump)` 并在报告中标注。

### 3.15 `0x22` ACK

```
0  1  acked_type
1  2  acked_seq
3  1  status    0=OK 1=拒绝(格式) 2=未 ARM 3=已限幅但执行 4=忙(丢弃) 5=故障态
```

### 3.16 `0x23` CMD_WORD（离线命令词命中）

```
0  1  word_id  见 §7
1  1  conf_pct 0~100
2  2  rsvd
```

### 3.17 `0x7F` HEARTBEAT

```
0  1  flags    bit0=Pi 侧云服务健康 bit1=算法进程存活 bit2=处于 SPEAKING
1  1  degrade  0~4（Pi 侧判定的降级等级，供 MCU 对齐 LED 表现）
2  2  ttl_ms   心跳有效期，固定 300
```

---

## 4. 时序与失败处理

| 场景 | 处理 |
|---|---|
| 连续 300ms 无 `HEARTBEAT` | 运动减速到 0 → `HOLD`，`EVENT(0x40)`；Pi 心跳恢复后**不自动恢复运动**，需重新 `ARM` |
| `AUDIO_DOWN` 中断 >200ms | 视为 TTS 中断，播完缓冲后回 `EVENT(0x46)`，不报故障 |
| `AUDIO_UP` 下游不消费 | MCU 侧环形缓冲满 → **丢最旧帧**并置 `EVENT(0x48 up_overflow)`；绝不反压 I2S |
| `SEQ` 回退 | 丢弃 + `EVENT(0x49 seq_regress)`（每 5s 最多一次，防刷屏） |
| `VER` 不支持 | 丢弃 + `EVENT(0x0E)`，每 10s 一次 |
| Pi 硬复位中（GPIO 拉低 200ms） | MCU 侧检测到 `PI_ALIVE` 下降沿 → 立即停运动、`EVENT(0x41 pi_reset)` |
| UART 物理断线 | `PI_ALIVE` 无跳变且 UART 无帧 1s → L4 |

**带宽核算**：STATE 1.4 + AUDIO_UP 32.5 + AUDIO_DOWN 48.5 + 控制 ≈ 85 KB/s = **0.68 Mbps**，占 3Mbps 的 **23%**。留足余量给重传和日志突发。

---

## 5. ARM / 急停 / 上电握手时序

```
上电 → MCU 自检通过 → EVT(0x30 boot_ok)
     → Pi 启动完成 → HB ×3 → ARM(magic=0xA5) → ACK(0)
     → MCU: EXEC_EN=1，舵机以 500ms 慢速回 home → STATE.flags.armed=1
急停按下 → 硬件断执行轨（<5ms）→ MCU 读 ESTOP_STAT → EVT(0x42 estop) → STATE.state=ESTOP
急停释放 → MCU 保持 ESTOP_LATCHED，必须收到 ARM 才恢复（FR-40 "不可软件绕过"）
```

---

## 6. 事件码表

| code | 名称 | 来源 | 含义 |
|---|---|---|---|
| `0x01` | `wake` | MCU | 唤醒词命中 |
| `0x02` | `attn_start` | MCU | 注意动作起手（本地，不等 Pi） |
| `0x03` | `vad_begin` / `0x04 vad_end` | MCU | VAD 边界 |
| `0x05` | `cmd_word` | MCU | 离线命令词命中（同 `0x23`） |
| `0x0E` | `bad_version` | 双向 | 协议版本不支持 |
| `0x30` | `boot_ok` | MCU | 自检通过 |
| `0x31` | `selftest_fail` | MCU | 自检失败（arg=传感器组） |
| `0x40` | `deadman` | MCU | 心跳超时停车 |
| `0x41` | `pi_reset` | MCU | 检测到 Pi 复位 |
| `0x42` | `estop` | MCU | 急停按下/释放（arg: 1=按下 0=释放） |
| `0x43` | `clamped` | MCU | 运动指令被限幅（arg=joint_id） |
| `0x44` | `eye_ahead_fix` | MCU | 头部被顺延以满足眼睛先行 |
| `0x45` | `underrun` | MCU | 下行音频缓冲下溢 |
| `0x46` | `speak_end` | MCU | 播放完毕 |
| `0x47` | `clock_jump` | Pi | 时基跳变 |
| `0x48` | `up_overflow` | MCU | 上行音频缓冲溢出丢帧 |
| `0x49` | `seq_regress` | 双向 | 序号回退 |
| `0x4A` | `t_ref_timeout` | MCU | `t_ref=audio_start` 但 500ms 内无该音频流，已退回 now 排程 |
| `0x50` | `edge_warn` | MCU | 边缘预警（arg=传感器 ID） |
| `0x51` | `edge_stop` | MCU | 已停车。**arg = 规则号**：1 Δr>+40 / 2 r>150 且 r_ref<120 / 3 无效 2 帧 / 5 障碍·台阶（不锁存）/ 7 前进配额耗尽；TCRT 触发时 arg = 通道号 4~8 |
| `0x50` | `edge_warn` | MCU | 预判/障碍（arg=5）；规则 3 与互检冲突期间**只留痕不报 FAULT** |
| `0x52` | `stall` | MCU | 堵转（arg=1 左 / 2 右） |
| `0x53` | `grip_empty` | MCU | 夹空（电流/位置判据） |
| `0x60` | `degrade_L1..L4` | 双向 | 降级等级切换（arg=等级） |
| `0x61` | `recover` | 双向 | 降级恢复 |

---

## 7. 离线命令词 ID（8 条，MCU MultiNet）

`word_id` 与 `local_commands_v1.json` 的 `C1~C8` **一一对应**（C1→1 … C8→8），语义与动作计划以该文件为准；本表只补 MCU 侧的拼音输入与前置条件落实。

| id | C 编号 | 词 | 拼音（MultiNet 输入） | MCU 本地执行 | L4 |
|---|---|---|---|---|---|
| 1 | C1 | 过来 | `guo lai` | `MOVE fwd`（≤200mm）+ 抬头 15° | ✔ |
| 2 | C2 | 转一圈 | `zhuan yi quan` | `MOVE spin` 360°（要求 7 个下视传感器全部着地） | ✘ |
| 3 | C3 | 看看我 | `kan kan wo` | 抬头 +30° + 眼灯最亮 + `EVENT` 请 Pi 开摄像头 | ✔（无视觉时只做动作） |
| 4 | C4 | 挥手 | `hui shou` | `gesture=wave`（双臂 3 次往复） | ✘ |
| 5 | C5 | 停下 | `ting xia` | 立即停车 + `HOLD`（优先级 80） | ✔ |
| 6 | C6 | 睡觉 | `shui jiao` | 收臂低头 + LED 10% + 3s 后关执行轨 | ✔ |
| 7 | C7 | 起床 | `qi chuang` | 抬头 + LED 60% + 开执行轨 | ✔ |
| 8 | C8 | 你好 | `ni hao` | greet：点头 + 短音效 + 抬臂 20° | ✘ |

- 阈值：`conf ≥ 0.85`；`ni hao` 只有 2 音节，单独提到 **0.92**。
- **L4 子集按已冻结的 `l4_subset = [C5,C6,C7,C1]` 执行**（停下/睡觉/起床/过来），不擅自扩表。若 M2 实测 L4 静音环境下误触发 <1 次/30min，再走 RFC 讨论扩到 6 条（挥手/看看我）。
- 前置条件由 MCU 自查并在不满足时回 `reject_feedback`：`all_ground`、`tof_clear_150mm`、`battery_gt_8pct`、`not_charging_move`、`not_speaking`；`camera_window_open` 属于 Pi 侧。
- 唤醒词"瓦力瓦力"= `wa li wa li`，需定制 WakeNet 模型（见主文档风险 R-E2）。

---

## 8. 版本与兼容

### v1.0 → v1.1（2026-12-16，interface-baseline v3）

| 变更 | 影响 | 兼容性 |
|---|---|---|
| STATE `40..47` 语义重排（`ir_mask`/`filler_ver`/`table_preset`/`edge_clear_mm`/`rsvd[4]`） | 两端同批升级 | **不兼容**（帧长仍 70B，但 40~43 语义变了） |
| 新增 `0x07 TABLE_PRESET` | 表型预设 | 兼容（新 type） |
| `0x04` 尾部追加 `act/lib_id/lib_ver` | 本地音效 | 兼容（按 LEN 取） |
| `edge_clear_mm` 由 MCU 计算并上报 | 算法不再自行换算 | 新增字段 |

> 旧固件会把 `ir_mask` 当 `tcrt[0]` 的低字节读：数值不同、**布尔语义仍可用**，属"可容忍的错读"而非兼容。

### v1.1 → v1.2（2026-12-16，interface-baseline v3.1 / RFC-15 + RFC-16）

| 变更 | 影响 | 兼容性 |
|---|---|---|
| STATE `43` 由 `edge_clear_mm` 改为 `tof_min_mm` | 算法不再自己算边缘余量 | **不兼容**（同偏移、异语义，帧长仍 70B） |
| 新增 STATE `44 tof_ref_mm`、`45 fwd_burst`，`46..47` 为 rsvd | 诊断量 + 前进配额 | **不兼容**（原 44~47 是 rsvd） |
| `0x07` 第 3 字节 `edge_jump_mm` → `edge_rise_mm` | 语义不变（规则1 Δr 门限），仅改名 | 兼容（取值含义一致） |
| `EVENT(0x51)` arg 语义：1/2/3 = ToF 规则号，5 = 障碍/台阶，7 = 前进配额，TCRT 时 = 通道号 4~8 | 算法侧按 arg 分派 | 兼容（值域扩展） |
| `FAULT 0x0206` = 下视通道失效（唇口↔ToF 互检）、`0x0207` = 前进配额耗尽 | 见 `fault_codes_v1.md` | 兼容（码值不变） |

### v1.2 → v1.3（2026-12-16，interface-baseline v3.2 / R3~R5）

| 变更 | 影响 | 兼容性 |
|---|---|---|
| `STATE[44] tof_ref_mm` 语义定死：两前取较小者、**250 饱和**、251~254 保留、255=未学习 | 算法可据此判"是否已学 / 是否玻璃桌" | **兼容**（布局不动，取值域收敛） |
| `0x0206` 只在 900ms 窗口满时置位；窗口内只报 `EVENT(0x50/0x51)` | 故障日志不再被每次压沿刷屏 | 兼容 |
| 禁行分"几何型/硬件型"：转向 ≥45° 只解几何型 | 算法不能再用转向去"刷掉"硬件故障 | 兼容（行为收紧） |
| `0x07` 同时是**重跑自检**入口：硬件型禁行只有该路恢复才清 | 换桌面/换环境时顺手做恢复 | 兼容（语义扩展） |

> **两端必须同批升级**：旧固件把 `tof_min_mm` 当 `edge_clear_mm` 读会得到"接近 42 的数"，
> 语义完全错误且不会报错，比 v1.0→v1.1 的错读危险得多。

- 新增 TYPE 或载荷尾部追加字段 = **兼容变更**（不升 VER，但 `contracts/CHANGELOG.md` 必须记）。
- 已有字段改语义、改类型、改单位 = **不兼容**（VER +1，双端同步）。
- `LEN` 是判定的唯一依据：解析端按 `LEN` 截断，**多出的字节忽略并告警**。

---

## 9. 金样本（两端自测用，必须逐字节一致）

```
HEARTBEAT(seq=1, flags=0x03, degrade=0, ttl=300)
AA 55 01 7F 01 00 04 00 | 03 00 2C 01 | CRC
整帧十六进制：AA55017F0100040001 0003002C01 <crc_lo crc_hi>

MOVE fwd 100mm 50% timeout 3000 (seq=2)
payload: 01 32 64 00 B8 0B 00        (kind=1 speed=50 amount=1000 timeout=3000 flags=0)
```
> 实际 CRC 值由 `tools/fake_mcu/frame.py --selftest` 生成并写入 `contracts/golden_frames.txt`，**两端以该文件为准做一致性测试**。
