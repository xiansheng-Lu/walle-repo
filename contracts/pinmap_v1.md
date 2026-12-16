# I6 电源轨 · GPIO · 连接器线序（MCU 侧）

| 项 | 内容 |
|---|---|
| 版本 | **v1.2**（M0 冻结，M2 实测可加字段；interface-baseline v3 同步）<br>v1.1：16/16 用满，TCRT 4→5、3×XSHUT、`CHG_FULL` 移 P1_0<br>v1.2：ToF I2C 地址改为 **0x29 / 0x2A / 0x2B**（与固件 `hal_esp32.c` 的 `0x29+idx` 一致，原 0x30/0x31 为笔误） |
| 适用 | ESP32-S3-WROOM-1 **N16R8**（8 线 PSRAM），树莓派 Zero 2 W |
| 关联 | `uart_protocol_v1.md`（I2）、`joint_table_v1.json`（I1）、`fault_codes_v1.md`（I10） |

> **凡标 ⚠ 的条目是对架构附录 B 的修正，必须在 M0 评审会上过一遍。**

---

## 1. 电源轨（I6）

| 轨 | 电压 | 额定 / 峰值 | 来源 | 保护 | 负载 |
|---|---|---|---|---|---|
| `VBAT` | 3.00–4.20 V | 3.0 A / 3.7 A | 1S 3000mAh + 保护板 | 保护板 6A、NTC、10A 保险丝 | 升压、3V3 |
| `5V_L` 逻辑 | 5.00 V ±3% | 2.0 A / 2.4 A | TPS61088 升压 | 2.5A PTC + TVS | Pi、3V3 buck、功放、眼灯 |
| `5V_E` 执行 | 5.00 V ±5% | 1.5 A / 2.0 A | `5V_L` 经 AON7407 + 急停 | 2A PTC，急停 NC 物理断栅极 | 8 舵机、2 电机 |
| `3V3` | 3.30 V ±2% | 0.6 A / 0.8 A | **TPS563201 buck**（5V_L→3V3，v1.1 由 LDO 改 buck） | 0.75A 限流 | ESP32-S3、3 ToF、IMU、麦、PCA9555 |

**上电/下电顺序（必须照此实现）**

```
上电：VBAT → 5V_L(软启动 20ms) → 3V3 → ESP32 启动(≈300ms)

**断电制动（v1.1）**：每个电机并一颗 AO3400，栅极由 `5V_E` 经 100k 上拉——`5V_E` 掉电即导通，把电机绕组短路成发电机负载，避免急停/掉电后自由滑行滚下桌。急停回路：NC 触点串 P-MOS 栅极 + `EXEC_EN`(GPIO25) 双路关断，<11ms 掉到 1.8V。
      → 自检 → 5V_E 使能(EXEC_EN=1, 软启动 20ms) → 舵机 500ms 慢速回 home
      → Pi RUN 释放 → Pi 启动(≈12s) → HB×3 → ARM → 运动使能
下电：CUT = 电池 ≤3% 或长按功能键 3s
      → 停运动 → 收臂低头(home) → 关 5V_E → Pi shutdown(≤10s) → MCU 深睡
      → 机械电源开关断开后彻底断电
```

**要点**
- `5V_E` 与 `5V_L` **必须分开**：舵机启动 1~2A 会把 5V 拉到 4.3V 以下，Pi 直接欠压复位。
- `5V_E` 的 P-MOS 栅极默认被 100k 上拉到源极 ⇒ **MCU 复位/死机时执行轨自然断电**（fail-safe）。
- 眼灯（WS2812）接 `5V_L` 而不是 `5V_E`：急停时眼睛还要能显示红色告警。

---

## 2. GPIO 全表（ESP32-S3）

| GPIO | 方向 | 功能 | 外设 | 备注 |
|---|---|---|---|---|
| 0 | I | `KEY_BOOT` | — | strapping；10k 上拉，按下=GND。仅烧录/恢复出厂 |
| 1 | I | `PI_ALIVE` | GPIO 中断 | Pi GPIO17 → 这里；100k 下拉（Pi 死=低） |
| 2 | I | `EXP_INT` | PCA9555 INT | 扩展 IO 中断（可省，默认轮询） |
| 3 | — | 预留 | — | strapping(JTAG)，不用 |
| 4 | O | J1 颈水平 PWM | LEDC ch0 | 50Hz / 14bit |
| 5 | O | J2 颈俯仰 PWM | LEDC ch1 | |
| 6 | O | J3 左眼 PWM | LEDC ch2 | |
| 7 | O | J4 右眼 PWM | LEDC ch3 | |
| 8 | I/O | I2C0 SDA | — | 400kHz，2.2k 上拉到 3V3 |
| 9 | O | 左电机 IN1 | MCPWM0 A | DRV8833，20kHz，死区 300ns |
| 10 | O | 左电机 IN2 | MCPWM0 B | |
| 11 | O | 右电机 IN1 | MCPWM1 A | |
| 12 | O | 右电机 IN2 | MCPWM1 B | |
| 13 | I | 左编码器 A | PCNT0 | 内部上拉，RC 滤波 100Ω+100pF |
| 14 | I | 左编码器 B | PCNT0 | |
| 15 | O | J5 左肩 PWM | LEDC ch4 | |
| 16 | O | J6 右肩 PWM | LEDC ch5 | |
| 17 | O | J7 左爪 PWM | LEDC ch6 | |
| 18 | O | J8 右爪 PWM | LEDC ch7 | |
| 19/20 | — | USB D−/D+ | USB-Serial-JTAG | **烧录 + 日志，禁止占用** |
| 21 | O | 眼灯/胸灯 WS2812 | RMT | 经 74AHCT1G125 电平转换 + 330Ω |
| 22 | I | 右编码器 A | PCNT1 | |
| 23 | I | 右编码器 B | PCNT1 | |
| 24 | I | `UART1_RX` ← Pi TX | UART1 | 3Mbps，串 33Ω |
| 25 | O | `EXEC_EN` | GPIO | **100k 下拉 ⇒ 复位即断电**；与急停 NC 串接后驱 P-MOS 栅极 |
| 38 | O | I2S0 BCLK(麦) | I2S0 | 16kHz×32 = 512kHz |
| 39 | O | I2S0 WS(麦) | I2S0 | |
| 40 | I | I2S0 DIN(麦) | I2S0 | 双麦共线，100k 下拉 |
| 41 | O | `AMP_SD` | GPIO | MAX98357A SD_MODE；**下拉=静音**，开机不响 |
| 42 | O | I2C0 SCL | — | 布线远离 43/44 |
| 43 | O | I2S1 BCLK(喇叭) | I2S1 | 24kHz |
| 44 | O | I2S1 WS(喇叭) | I2S1 | |
| 47 | O | `UART1_TX` → Pi RX | UART1 | 串 33Ω |
| 48 | O | I2S1 DOUT(喇叭) | I2S1 | |
| 45 | — | **禁用** | — | strapping(VDD_SPI)，上电必须为高，不做普通 IO |
| 46 | — | **禁用** | — | strapping(ROM log)，同上 |
| 26–32 | — | 内部接 Flash | — | 不可用 |
| 33–37 | — | 内部接 8 线 PSRAM | — | 不可用 |

**为什么 UART1 用 47/24 而不是 43/44**：GPIO43/44 是 UART0 的 ROM 默认脚，**每次复位时 bootloader 会在上面打 115200 的乱码日志**，直接灌进 3Mbps 的 Pi 链路。把功能串口挪走，日志走 USB-Serial-JTAG，两边都干净。

### PCA9555（I2C 0x20，16 路扩展 IO）

| 端口 | 方向 | 功能 | 默认态 |
|---|---|---|---|
| P0_0 ~ P0_3 | I | TCRT 前左 / 前右 / 后左 / 后右（数字 DO） | — |
| P0_4 | I | `ESTOP_NO`（急停 NO 触点） | 上拉 |
| P0_5 | I | **TCRT 前唇 LIP**（X0 前 8mm，VETO-ONLY）← v1.1 | — |
| P0_6 | I | `CHRG_STAT`（IP2312 CHRG，开漏） | 上拉 |
| P0_7 | I | `DRV_nFAULT`（DRV8833） | 上拉 |
| P1_0 | I | `CHG_FULL`（IP2312 STDBY） | 上拉 |
| P1_1 | O | `TOF_R_XSHUT` | 0（关断） |
| P1_2 | O | `PI_RUN`（经 NMOS 开漏拉低复位 Pi） | 1（不拉低） |
| P1_3 | O | `CAM_IND`（隐私指示灯） | 0（灭） |
| P1_4 | I | `KEY_FUNC`（短按唤醒/长按 5s 配网/10s 恢复出厂） | 上拉 |
| P1_5 | O | `DRV_nSLEEP` | 0（驱动休眠） |
| P1_6 | O | `TOF_FR_XSHUT` ← v1.1 | 0 |
| P1_7 | O | `TOF_FL_XSHUT` ← v1.1 | 0 |

> **v1.1：16/16 用满，零备用**。相对 v1.0 的变化：① TCRT 4→5（新增前唇 LIP 占 P0_5）；② 3 颗 ToF 各占一个 XSHUT（P1_1/P1_6/P1_7），支持 0x29/0x2A/0x2B 分时改址；③ `CHG_FULL` 移到 P1_0。
> 新增慢信号只能走 GPIO3（原调试脚）或把 `CHG_FULL` 并入 `CHRG_STAT`（DONE 可由充电电流判），**不允许再"顺手加一个 IO"**。
> 落盘位图：`ir_mask` 5 位（FL/FR/RL/RR/LIP），`ground_mask` 8 位（3 ToF + 5 TCRT）。

---

## 3. 连接器线序

### J1 · Pi 接口（6pin JST-GH 1.25）

| pin | 信号 | 说明 |
|---|---|---|
| 1 | `PI_TX` (GPIO14) | → MCU GPIO24，串 33Ω |
| 2 | `PI_RX` (GPIO15) | ← MCU GPIO47，串 33Ω |
| 3 | `PI_ALIVE` (GPIO17) | Pi 心跳方波 50Hz；MCU 100k 下拉 |
| 4 | `PI_RUN` | 拉低 200ms = 硬复位 Pi（NMOS 开漏，只在 MCU 侧驱动） |
| 5 | GND | |
| 6 | GND | 双地降低回流阻抗 |

### J2 · Pi 供电（2pin JST-XH 2.5）

| pin | 信号 | 说明 |
|---|---|---|
| 1 | `5V_L` | 串 3A PTC + 470µF + TVS；接到 Pi 40pin 的 5V(2,4) 与 GND(6,9) |
| 2 | GND | 22AWG |

### J3 · 摄像头 CSI（22pin 0.5mm FPC）
Pi Zero 2W 侧 22pin → 15pin 转接板 → IMX708。3.3V 由 Pi 提供（≤200mA），不从本板取电。

### J4 · 执行轨（4pin JST-VH 3.96，大电流）

| pin | 信号 | 说明 |
|---|---|---|
| 1 | `5V_E` | 22AWG，2A |
| 2 | `5V_E` | 并联降低压降 |
| 3 | GND | 22AWG |
| 4 | GND | |

### J5 · 急停（4pin JST-XH）
| pin | 信号 |
|---|---|
| 1 | `ESTOP_NC_A`（串在 P-MOS 栅极回路） |
| 2 | `ESTOP_NC_B` |
| 3 | `ESTOP_NO_A` → PCA9555 P0_4 |
| 4 | `ESTOP_NO_B` → GND |

### J6/J7 · 舵机排（各 4pin，3 组）

| pin | 信号 |
|---|---|
| 1 | `5V_E`（每舵机并 100µF） |
| 2 | GND |
| 3 | PWM（对应 GPIO） |
| 4 | NC（备用信号/AS5600 SDA 预留） |

### J8 · 电池（2pin JST-VH）
`VBAT+` / `GND`，串 10A 保险丝；NTC 走独立 2pin JST-SH 到充电模块。

### J9 · 电机（各 2pin JST-ZH 1.5 / 焊接）
`M+` / `M-`；编码器 4pin：`VCC(3V3) / GND / A / B`。

### J10 · 麦克风（每个 6pin FPC 或 5pin 排针）
`VDD(3V3) / GND / SCK / WS / SD / L-R`；左麦 `L/R=GND`，右麦 `L/R=3V3`，两麦 `SD` 并联到 GPIO40。

### J11 · 喇叭（2pin JST-PH）
`SPK+` / `SPK-`，28mm 4Ω 3W，独立音腔。

### J12 · 调试（4pin 排针）
`3V3 / GND / TX0(GPIO43) / RX0(GPIO44)`，仅台面用，整机不引出。

---

## 4. I2C0 地址表（400kHz）

| 器件 | 7bit 地址 | 数量 | 备注 |
|---|---|---|---|
| VL53L1X 前左 | `0x29` | 1 | 出厂默认 |
| VL53L1X 前右 | `0x2A` | 1 | 上电由 XSHUT 分时改址（= 0x29+1） |
| VL53L1X 后 | `0x2B` | 1 | 同上（= 0x29+2） |
| QMI8658 IMU | `0x6A` | 1 | SA0=0 |
| INA219 执行轨 | `0x40` | 1 | 0.02Ω 分流（舵机+电机总电流） |
| INA219 5V_L | `0x41` | 1 | 0.02Ω（Pi+3V3+功放） |
| MAX17048 | `0x36` | 1 | 电池 SOC |
| PCA9555 | `0x20` | 1 | A0/A1/A2=0 |

- 上拉：**2.2kΩ** 到 3V3（总线电容实测 ~80pF，400kHz 上升沿 <300ns）。
- 总线负载：ToF×3 在 100Hz 下读 8B ≈ 2.4KB/s，IMU 1.2KB/s，INA 0.16KB/s ⇒ **<40kbps，占用 10%**。
- ⚠ **AS5600 的默认地址也是 0x36**，与 MAX17048 冲突。若 M1 要给 J1/J2 加磁编码器，必须走**独立 I2C1**（预留 GPIO 3/2），不能挂 0x36。

---

## 5. 关键电气参数速查

| 项 | 值 |
|---|---|
| 舵机 PWM | 50Hz，500–2500µs 有效，14bit（步进 1.22µs ≈ 0.22°），死区 3µs |
| 舵机电流 | 静态保持 8–10mA/只；动态 120–350mA；堵转 ≤800mA（2s 内限流） |
| 电机 PWM | 20kHz（超听阈），死区 300ns，制动模式 IN1=IN2=1 |
| N20 电流 | 空载 55mA，额定 180mA，堵转 900mA（200ms 判定） |
| 编码器 | 11PPR×4×50 = 2200 CPR，0.0286mm/计，0.11m/s 时 3.85kHz/相 |
| ToF | 3.3V，20ms 预算，量程 40–400mm（本用途），I2C 400kHz，XSHUT 3.3V 逻辑 |
| TCRT5000 | 5V 供电（模块带 LM393），DO 3.3V 兼容，检测距离 3–20mm，响应 <1ms |
| IMU | 3.3V，ODR 100Hz，±4g / ±512dps |
| 麦克风 | INMP441 3.3V，2×1.6mA，灵敏度 −26dBFS，SNR 61dB |
| 功放 | MAX98357A 5V，3.2W@4Ω，SD_MODE 高=单声道，默认下拉=关断 |
| WS2812 | 5V 供电，**必须 5V 逻辑**（Vih=0.7×VDD=3.5V > 3.3V）⇒ 74AHCT1G125 |
| 电池 | 1S 3000mAh，放电 ≤3C(9A) 电芯、保护板 6A，充电 1.8A(0.6C) |
