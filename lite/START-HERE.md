# START HERE · Lite 开工顺序

> 目标：**285 推荐档**，一台能走、能转头、能说话、不掉桌的 110 mm 瓦力。
> 299 只是三处升级（舵机/电池/升压），下单前选一次，之后别改。

| 阶段 | 做什么 | 耗时 | 依赖 | 入口 |
|---|---|---|---|---|
| ① 下单 | 按清单买齐（电池最先） | 30~45 min | 选定 285 / 299 | [采购清单](procurement/shopping-list.md) · [CSV](procurement/shopping-list.csv) |
| ② 打印 | 24 件 / 3 盘 | 机时 3.0 h（跨 1 天） | PETG 150 g、TPU 95A | [print-pack-lite.zip](print-pack-lite.zip) |
| ③ 到货验收 | 10 条通用检查 | 1~2 h | 快递到齐 | 下方 §3；详细版待电控补 |
| ④ 装配 | 五层合装 + 线束 | 2~3 h | 打印件 + 五金 + 电控 | [装配指南](docs/assembly-guide-lite.md) |
| ⑤ 烧录 | IDF 5.3 首编 + 烧录 | 1~2 h（首次装 IDF 另 1~2 h） | USB-TTL、J9 排针 | [FIRST_BUILD.md](firmware/firmware-lite/FIRST_BUILD.md) |

**关键路径**：电池（UN38.3，3~7 天）→ 装配。其余都能并行；IDF 安装可第一天就做，别等到装配完。

## 1. 先下单

- 打开 [shopping-list.md](procurement/shopping-list.md)，按 **A→F** 顺序勾；**E10 电池排最前**（最长交期）。
- 285 档物料 **267.5 元** + 余量 17.5 = **285**；299 档只在 E09/E10/E12 三行换成 U 版（+19）⇒ 286.5 + 12.5 = **299**。
- **备件 48.5 元不含在 285/299 里**，可选；M1 前建议一起买（MG90S 扫齿、TCRT 静电）。
- 工具 T01/T02（73 元）也**不计入整机价**，但必须有。

## 2. 先打印

- 解压 [print-pack-lite.zip](print-pack-lite.zip)：24 个 STL + 清单 + 参数页。
- 先打 **盘 1（P01/P03/P04/P05）** 验证配合，再打盘 2（外观件）、盘 3（P10×10 + TPU 履带）。
- 参数、支撑、**俯仰 −15° 的 P05 前缘修 0.3~0.5 mm** 都写在包内 `print-notes.md`。
- 打印与下单**并行**：耗材若没有，S05/S06 第一批就买。

## 3. 到货验收（10 条通用）

1. 外包装无压溃、无受潮；电池单独气泡袋、无鼓包。
2. 逐项对**型号与数量**，与 CSV 的"准确型号"一致（不接受“同规格替代”除非清单里写了）。
3. ESP32-S3 模组：`esptool.py flash_id` 应 **16MB**，PSRAM 测试应 **8MB octal**（防 N8R2 改标）。
4. MG90S：拆底盖看**金属齿（银色）**，称重 ≈13.4 g（9 g 塑料齿是 SG90 换壳）。
5. 18650：量**含保护板总长 ≤68 mm**、直径 ≤18.6 mm；查 UN38.3 报告编号；0.2C 放电 10 min 压降正常。
6. MAX98357：只接 BCLK/WS/DIN 三线能响（PAM8403 冒充不会响）。
7. INMP441：安静房间录音，幅度 ≈−26 dBFS、底噪 ≈−90 dBFS。
8. TCRT5000 ×2：白纸/黑桌分别测输出翻转，去壳后尺寸能进 14×9 槽。
9. 五金：684ZZ 8 只手感顺滑无沙沙；Ø3 光轴直线度目测无弯；M2/M3 套装数量对。
10. 打印件：24 件齐全，关键孔（Ø3 轴孔、舵机耳孔、M3 孔）**未扩孔**，P05 前缘已按需修边。

> 详细验收（含电气上电前检查）由电控补：`lite/electronics/incoming-inspection.md`（**待补，先留链接**）。

## 4. 装配

按 [assembly-guide-lite.md](docs/assembly-guide-lite.md) 五层顺序：**底盘 → 车身 → 后板 → 电控层板 → 头颈**。

- 螺丝只用十字/内六角；舵机盘先对中再锁。
- 头颈线束留 40 mm 余量（R6），J1 处不要拉直。
- 合壳前先空载拨动履带，确认不蹭壳。

## 5. 烧录

按 [FIRST_BUILD.md](firmware/firmware-lite/FIRST_BUILD.md)：

1. 装 ESP-IDF **v5.3**（含 submodule + `install.sh esp32s3`），补装 cmake/ninja。
2. `idf.py set-target esp32s3 && idf.py build` —— 已验证 **0 error / 0 warning**。
3. 走 **J9 排针 + USB-TTL** 烧录（模组无 USB）；`idf.py -p /dev/ttyUSB0 flash monitor`。
4. 首次上电先跑 **IR 自检**，自检不过运动指令会被拒绝（设计如此，不是 bug）。

> 固件只在宿主机与编译层验证过，**烧录与实机动作未验证**；第一台请按 FIRST_BUILD 的台面步骤逐步来。
