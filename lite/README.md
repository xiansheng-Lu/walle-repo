# Lite 线（walle-lite）

> **一条独立低价产品线**，不是 130 mm 基线（`../`）的减配版。目标：**110 mm 高、300 元内、ESP32-S3 单芯片接云端大模型、无摄像头**。
> 只保留四件事：**能走、能转头、能说话、不掉桌**。

| 项 | 值 |
|---|---|
| 整机 | 高 **110 mm**，投影 **100 × 110 mm**，约 **318 g** |
| 打印件 | 11 种 **24 件**，约 **147~149 g**（PETG 136.9 + TPU 9.9） |
| 成本 | 推荐档 **285 元**（物料 267.5 + 余量 17.5）｜上限档 **299 元**（物料 286.5 + 余量 12.5） |
| 主控 | **ESP32-S3-WROOM-1**（N16R8）+ 转接板，单芯片跑语音与运动 |
| 感知 | **1 麦克风 + 2 路 IR**；**无摄像头**、无 ToF、无 IMU |
| 运动 | 双履带（N20 1:80 ×2）+ 头部 yaw/pitch 双舵机（方案 C：yaw 在车身、pitch 卧放头内） |
| 语音 | 云端 ASR/LLM/TTS，本地仅唤醒 + 播放 |

## 当前状态（2026-12-18）

| 维度 | 状态 |
|---|---|
| 结构 | **v1.3 已冻结**（HEAD_Y 8→17 前移 9 mm；主板与充电板均平装） |
| 电控 | **已签字 v1.3**（同意路径 B 平装；天线朝 **+X** 右侧散热窗；前端间隙按 2.0 mm） |
| 成本 | **285 / 299 两档定案**，均落在 300 元内 |
| 打印 | 24 件 / 11 种 / 177 min（单机，P1S 0.4 喷嘴） |
| 固件 | **v0.2**：ESP-IDF **v5.3 编译通过（0 error / 0 warning）**，宿主机 **186 项测试全过**；**烧录与实机未验证** |
| 开工包 | **START-HERE + 采购清单已就绪**：285 档物料 267.5 / 299 升级 +19 / 备件 48.5 单列 |
| 验收/上电 | **到货验收与上电指南已就绪**（`incoming-inspection.md` / `bringup.md`，含 flash/monitor 脚本） |
| 已知偏差 | **俯仰 −15° 会顶死 ≈0.3 mm**：装配后修 P05 法兰前缘 0.3~0.5 mm，或软件限位设 −12°（v1.3 唯一已知偏差） |

## 下一步

> 直接照 **[START-HERE.md](START-HERE.md)** 走：下单 → 打印 → 到货验收 → 装配 → 烧录。

1. **下单**：按 `electronics/bom-order-lite-v1.0.csv`（38 行，含"档位"列）；预算紧可先买首批 **151 元**（语音 + 底盘先跑通）。
2. **打印 24 件**：用 `print-pack-lite.zip`（24 个 STL + 清单 + 参数页），约 **3.0 h**。
3. **M1 验收**：装配按 `docs/assembly-guide-lite.md`；验收项见 `docs/structure-design-lite-v1.0.md` §11 与 `docs/interface-signoff-lite-v1.3-final.md` §2。

## 关键文件入口

| 入口 | 说明 |
|---|---|
| `START-HERE.md` | **开工顺序**：下单 → 打印 → 到货验收 → 装配 → 烧录（含 10 条通用验收） |
| `procurement/shopping-list.md` / `.csv` | **285 档采购清单**（299 升级单列、备件 48.5 可选、淘宝搜索词、验收点） |
| `docs/structure-design-lite-v1.0.md` | 结构方案 **v1.3** 正文（尺寸链、24 件清单、验收） |
| `docs/interface-signoff-lite-v1.3-final.md` | 结构 **v1.3 冻结签字** + −15° 修配说明 |
| `electronics/interface-signoff-lite-electrics-v1.3.md` | 电控 **v1.3 回签**（天线 +X、主板坐标、间隙） |
| `electronics/electronics-design-lite-v1.0.md` | 电控设计 v1.1（285/299 定案、电源树、引脚） |
| `electronics/bom-review-lite-v1.0.md` | BOM 复核（两档价格怎么来的、备件另列） |
| `electronics/bom-order-lite-v1.0.csv` | **可直接下单**的 38 行 BOM |
| `docs/print-list-lite.md` / `.csv` | 24 件打印清单（材料/克重/时间/姿态） |
| `print-pack-lite.zip` | **打印包**：24 个 STL + 清单 + `print-notes.md` |
| `firmware/firmware-lite/README.md` | **固件 v0.2** 入口（分层、IDF 5.3 构建烧录、186 项宿主机测试、`FIRST_BUILD.md` 首编踩坑） |
| `electronics/incoming-inspection.md` | **到货验收详细版**（12 类电控件，先测后焊/先测后上电） |
| `firmware/firmware-lite/bringup.md` | **上电与首次点亮**（严格上电顺序 + `scripts/flash.sh` / `monitor.sh`） |
| `structure/model/step/` | 11 件 STEP + `walle_lite_assembly.step` |
| `structure/model/stl/` | 11 个唯一 STL（已按打印姿态摆好） |
| `structure/renders/` | 等轴测 / 三视图 / 布局图 |
| `structure/src/walle_lite.py` | 参数化模型（`HEAD_Y=17.0`）；另有 `check_clearance.py`、`render_zbuf.py`、`make_print_list.py` |
| `docs/assembly-guide-lite.md` | 装配顺序、螺丝、线束、易错点 |

## 与 130 mm 基线的关系

- **不复用** 基线的 STEP/STL，也不共用验收指标（基线的 116×130、900 g、3000 元 BOM 对 Lite **全部作废**）。
- 只复用"分层模块 + 前脸比例"的设计思路。
- 归档说明：原 `structure/docs/` 中的文档已提到本目录 `docs/`，`structure/` 只保留 `model/ renders/ src/`，避免同一文档两份漂移。
