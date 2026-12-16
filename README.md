# 瓦力复刻套件（walle-kit）

> 桌面级智能 AI 瓦力 · 第一代（MVP）设计与实现套件
> 打包日期：2026-12-16 ｜ 手册版本：Build Manual v1.1（终版）

## 这个包里有什么

| 路径 | 内容 | 版本 |
|---|---|---|
| `build-manual.md` | **《瓦力建造手册》v1.1 终版**：采购 / 打印 / 装配 / 软件部署 / 标定 / 验收 / 风险，七部分 + 6 个附录 | v1.1 |
| `product-def-v2.md` | 产品定义：目标、44 条 FR、范围红线、里程碑 | v2.2 |
| `product-def.md` | 产品定义初版（历史留档，**以 v2 为准**） | v1.0 |
| `product-decisions.md` | C1~C10 关键决策与理由（电池、唤醒词、摄像头、头部几何） | v1.1 |
| `tech-architecture-v2.md` | 双芯片架构、延迟预算、功耗、BOM | v2.0 |
| `electronics-design.md` | 电源树、引脚、安全时序、电控 BOM、装配要点 | v1.0 |
| `perception-design.md` | 云端语音链路、动作编排、视觉认人、降级策略 | v1.1 |
| `interface-baseline-v3.md` | **I1~I10 接口基线（唯一共同真相）**，含 R3~R5 解释性取舍 | **v3.2** |
| `contracts/` | 冻结契约：关节表、UART、动作词典、本地指令、故障码、引脚、桌型预设、JSON Schema | I1 v1.3 / I2 v1.3 / I3 v1.1 / I6 v1.2 / I10 v1.4 |
| `firmware/` | ESP32-S3 固件（core 纯逻辑 + port 硬件适配 + 主机测试 + 台面仿真） | v0.1.3，**184 项**主机测试 |
| `software/` | 树莓派上位软件（对话状态机、动作编译、假 MCU/假云、视觉管线、CLI） | v0.1，**105 项**测试 |
| `tools/fake_mcu/` | 假 MCU：无硬件也能调算法、注入 6 种故障 | **74 项**自测 |
| `structure/` | 空目录占位。**结构设计与 CAD/STL 包不在本压缩包内，由用户单独持有** | — |

> 已排除 `__pycache__`、`*.pyc` 等运行缓存，保证包内只有源码与文档。

## 先做哪三件事

```bash
# 1) 读手册（从第 0 章"三种开工路径"开始）
less build-manual.md

# 2) 零硬件跑通整条链（不需要任何硬件）
cd software
python3 -m unittest discover -s tests -q     # 期望 Ran 105 tests ... OK
python3 -m walle.cli demo "我回来啦"          # 期望结论 PASS
python3 -m walle.cli verify --n 50            # 期望 A P95≈320ms / B P95≈1950ms

# 3) 假 MCU 自测（需在 tools 的上级目录执行）
cd ../tools
python3 -m fake_mcu.selftest                  # 期望 74 passed, 0 failed
```

固件编译（需自行安装 ESP-IDF v5.3）：

```bash
cd firmware
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

主机逻辑测试（需 C 编译器）：`cd firmware/test && make` → 期望 `184 passed, 0 failed`。

## 关键数字（详见手册附录 A）

- 整机 130 × 100 × 130 mm，约 **619 g**；打印件约 **234 g**，头部 **63.7 g**；底盘内高 **37.5 mm**
- 头部包络 66 × 54 × 36 mm，眼距 **36 mm**，眼径 22 mm；磁吸脱开 **6 N**；四角 TPU 护块
- 防跌落：光轴高 28 mm、下俯 25°、光斑在**前缘前 42 mm**、停车余量 **37.45 mm**（要求 ≥30 mm）
- 预算：硬件 + 3 个月云费 ≈ **2593 元**（B 档 3000 元内）

## 已知限制（务必先看手册 6.1 / 6.3）

1. **ESP-IDF 未在本项目沙箱编译过**：184 项是主机逻辑测试，首次 `idf.py build` 仍需你自己确认。
2. **真视觉 / 真音频 / 真云未接线**：分别是入口桩、正弦占位音、未实现的 real adapter。
3. **Pi 侧 UART 帧编码与常驻 `run` 入口未实现**：整机联调第一步需要补这两块。
4. **无 OTA 分区**：当前 `SINGLE_APP_LARGE`，只能 USB 烧录。
5. **辅助工具未交付**：`table_sim` / `motion_sim` / `latency_report` / `abx_voice` 不在包内，相关回归只能手工。
6. **结构 CAD/STL 不在此包**：手册第 2 章的零件名与数量需与用户手上的结构 zip 对签。

## 版本冲突时以谁为准

`interface-baseline-v3.md`（v3.2）→ `contracts/*` → 各设计文档正文。
三者不一致时以基线为准；已修的 8 项漂移与仍存在的限制见手册 6.3。
