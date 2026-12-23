# Lite 上电与首次点亮（bringup）

配套脚本：[`scripts/flash.sh`](scripts/flash.sh)、[`scripts/monitor.sh`](scripts/monitor.sh)。
到货验收先做：[`incoming-inspection.md`](incoming-inspection.md)。

---

## 1. 上电顺序（严格按这个来，不要一次全插）

| 级 | 接什么 | 限流 | 期望电流 | 通过判据 |
|---|---|---|---|---|
| 0 | 电池 → 保护板 → PPTC（不接升压） | — | — | 万用表测 PPTC 后 3.6~4.2V；短路 0A |
| 1 | + IP2312（Type-C 不插） | — | — | 充电板静态 <10mA |
| 2 | + MT3608，**输出不接负载** | 500mA | 5~15mA | 输出调到 **5.00V ±0.1** |
| 3 | + 5V 母线（含 2200µF），仍不接主板 | 500mA | 5~15mA | 5V 稳定，电容不烫、极性正确 |
| 4 | + 主板（3V3 由板载 LDO/模组供电） | 1.5A | 40~80mA | 串口有启动日志 |
| 5 | + 舵机（先只接 yaw） | 2A | 空载 +150mA | 回中不抖 |
| 6 | + 电机驱动 DRV8833（电机先空转） | 3A | 空载 +50mA | `M 200 200` 两轮同向 |
| 7 | + 功放 + 喇叭 | 3A | 静态 +3mA | 有声音 |

**每一步都要在下一步之前确认上一步的电流正常。** 电流异常（比期望大 3 倍）立刻断电，按 §5 排查。

## 2. 烧录

```bash
cd firmware-lite
./scripts/flash.sh              # 自动找 /dev/ttyACM* / ttyUSB*
./scripts/flash.sh -p /dev/ttyACM0
./scripts/flash.sh -e           # 先 erase-flash（换分区表/换固件分支时必做）
```

脚本做的事：检查 `IDF_PATH` → 在工程外用 `-B $LITE_BUILD_DIR` 构建 → `idf.py flash` → 打印镜像分区表。

**首次烧录必带 `-e`**：分区表从默认改成 `partitions.csv`（含 9MB model 分区），不擦会报 `invalid header`。

烧完看这两行就说明镜像对了：

```
Project build complete.
...
App "firmware-lite" version: 1
```

## 3. 首次上电：日志逐行对照

用 `./scripts/monitor.sh` 打开串口（115200）。下面是**正常冷启动**的日志骨架，左边是"该看到什么"，右边是"看不到说明什么"。

| 日志行（节选） | 说明 / 看不到时的含义 |
|---|---|
| `ESP-ROM:esp32s3-20210327` | ROM 起来了。没有 → 供电或 USB 线问题 |
| `rst:0x1 (POWERON)` | 上电复位。若是 `rst:0xc (RTC_SW_CPU_RST)` 说明在反复重启 |
| `I (xx) boot: ESP-IDF v5.3 ...` | bootloader 正常。卡在这里 → flash 模式/容量不匹配 |
| `I (xx) esp_psram: Found 8MB PSRAM device` | **关键**。显示 0MB 或 `PSRAM not found` → 见 §4.2 |
| `I (xx) esp_psram: Speed: 80MHz` | 八线 PSRAM 生效 |
| `I (xxx) bsp: bsp init done (lite v0.2)` | GPIO/PWM/ADC 初始化完成 |
| `I (xxx) bsp_audio: audio 16000/16000 Hz, 60ms frame` | 两路 I2S 起来了 |
| `W (xxx) app: 唤醒词未启用（CONFIG_LITE_ENABLE_SR=0 ...）` | **预期内**（默认关）。若你开了 SR 还看到这行 → 模型没读到 |
| `I (xxx) app: BOOT -> SELFTEST` | 状态机开始跑（约 300ms 后） |
| `I (xxx) app: SELFTEST -> LOCAL` | 无网 → LOCAL；有网会进 `IDLE` |
| `I (xxx) app: lite v0.2 boot, 10 tasks` | 10 个任务建完 |
| `cloud: ws disconnected` / `ws connected` | 服务端没起就是 disconnected，**不影响本地功能** |
| `> ` | 串口命令行就绪 |

## 4. 串口自检序列（照抄执行）

```
SELFTEST          # → SELFTEST ok，状态进 IDLE（这一步不做，运动指令全被拒）
BAT?              # → BAT 3xxxmV xx%     （3.7V 电池应在 3550~4050mV）
OC?               # → OC 0                （1 = 过流比较器动作，先查电机）
IR?               # → IR L=0 R=0         （手指遮住应变 1）
S 0 20            # → 抬头
S 0 -12           # → 低头
S 0 0             # → 回中
M 200 200         # → 两轮同向慢转
M 200 -200        # → 原地自转
M 0 0             # → 停
WS ws://<PC_IP>:8000/xiaozhi/v1/   # → ws connected
STAT              # → state=IDLE batt=xx% charging=0 table=1 wake=0 tts=0 to=0
```

> `SELFTEST` 只是把 `table_ok` 置真，**不代替真机的 IR 遮挡测试**。M1 阶段要改成上电自动跑：两路各遮挡 3 次，都翻转才置真。

## 5. 四类常见启动/运行故障

### 5.1 供电不足（最常见）

**现象**：`Brownout detector was triggered` → 反复重启；或一开电机/舵机就重启；或 WIFI 连不上。

| 检查 | 判据 |
|---|---|
| 5V 母线带载电压 | 静置 ≥4.9V；双舵机同时动时 **≥4.6V**（低于 4.6 就是 R4 保护该动作了） |
| 电池 1A 压降 | <0.15V；>0.3V 说明内阻大/电池老化 |
| PPTC 温升 | 明显发烫 = 已在动作边缘，换真 5A 件 |
| 2200µF | 容量不足会让舵机启动瞬间掉压，先量电容 |
| 接线 | 电机线 22AWG、母线尽量短；杜邦线过流会掉 0.3V 以上 |

**处理**：先拔舵机只留主板（能起来 → 电源问题而非主板问题）；再逐个加负载定位。

### 5.2 PSRAM 未识别

**现象**：`esp_psram: PSRAM not found` / `Found 0MB` / 启动到一半 `Cache disabled but cached memory region accessed` 崩溃。

| 检查 | 修法 |
|---|---|
| menuconfig PSRAM Mode | 必须是 **Octal Mode PSRAM**（选 Quad 起不来） |
| Flash 模式 | QIO；若模组标 DIO 则改 DIO |
| 模组型号 | `esptool flash_id` 只有 8MB → 买到了 **N8R2 冒充 N16R8**，退 |
| 供电 | 3.3V 纹波大也会导致 PSRAM 初始化失败，先并 100µF |
| 频率 | 降到 40MHz 试；能起说明信号完整性差（转接板排针过长） |

### 5.3 I2S 没声音

按这个顺序查，**不要一上来换功放**：

| # | 检查 | 判据 |
|---|---|---|
| 1 | `AMP_SD`（GPIO18）电平 | 必须是 **高** 才有输出；v0.2 上电默认低（静音），进 SPEAK 才拉高 |
| 2 | I2S 时钟 | 示波器/逻辑分析仪看 BCLK=512kHz、WS=16kHz；没有 → 引脚冲突或 `bsp_audio_init` 失败 |
| 3 | 喇叭 | 万用表测 8Ω 通断；Ø28 喇叭接 MAX98357 的 +/- 不要接反（接反不烧但相位反） |
| 4 | GAIN 引脚 | 悬空 9dB、接 VDD 15dB、接 GND 3dB；接错会"极小音量" |
| 5 | 数据格式 | 服务端 PCM/Opus 必须与固件一致：默认 `format=pcm`，16k/16bit/单声道 |
| 6 | 半双工 | 播放时麦克风是关的（设计），别误判成"麦坏了" |
| 7 | 音量 | 喇叭 Ø28 出声孔比纸盆小 12%，主观音量本就偏低，属预期 |

> v0.2 的 `PLAY` 命令还是占位（没有正弦发生器）。想脱离云测喇叭，先在 `t_audio_out` 里生成 1kHz 正弦写 `bsp_spk_write`，这是一行代码的事。

### 5.4 IR 没回波

**现象**：`IR?` 一直是 `L=0 R=0`（怎么挡都不变），或一直 `1`（常触发，车不敢走）。

| 检查 | 判据/修法 |
|---|---|
| 极性 | 本方案 `0 = 悬空`（模块 DO 低有效时相反），先确认你买的模块是高有效还是低有效 |
| 阈值电位器 | 白纸 10mm 时拧到刚好翻转；**不要调到极限**，留 20% 余量 |
| 供电 | TCRT 模块 5V 供电（VCC 接 5V），DO 输出 5V 电平 → 接 S3 前串 1kΩ 或确认模块是 3.3V 兼容 |
| 发射管 | **用手机摄像头对着 IR 发射管看**，应有紫白点；不亮 = 发射管坏或限流电阻错 |
| 共地 | 5V 模块 GND 必须与主板 GND 共地 |
| 遮挡物 | 黑胶带/深色地毯反射弱是正常物理现象，验收用白纸 |
| 软件 | 采样 5ms + 2 帧去抖（10ms）；单帧毛刺不会触发，属设计 |

## 6. 点亮后的验收（M0 通过标准）

1. 冷启动日志完整，无 brownout、无 PSRAM 报错；
2. `BAT?` 与万用表实测电压差 <100mV；
3. 两路 IR 在白纸 10mm 处稳定翻转，日志 `EDGE brake`；
4. 双舵机全行程无卡滞；
5. 两轮低速正反转正常，`M 300 0` 单轮转动（验证差速）；
6. `WS` 连上 `fake_cloud.py` 后能走完一轮：唤醒→STT→LLM→TTS→FOLLOW→IDLE。

## 7. 烧完出问题先看这里

| 现象 | 第一反应 |
|---|---|
| 串口完全没输出 | 线是充电线不是数据线；或模组没进 boot（按住 BOOT 再按 RST） |
| 一直 `rst:0xc` 重启 | 布朗输出/看门狗：先量 3.3V 与 5V |
| `invalid header: 0xffffffff` | 没烧或分区表变了 → `./scripts/flash.sh -e` |
| 起来了但命令没回显 | monitor 的换行设置；或 `>` 提示符没出来（10 个任务没建完） |
| 连上 wifi 但 ws 一直断 | 服务端地址/端口错；`python3 tools/fake_cloud.py --port 8000` 确认在听 |
