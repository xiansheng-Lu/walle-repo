# firmware-lite v0.1

WALL·E Lite 电控固件骨架。**目标是在没有真机的情况下可编译、可跑通一轮语音状态机**，硬件相关部分留了明确的接口与 TODO。

- 主控：ESP32-S3-WROOM-1 **N16R8**（16MB Flash / 8MB 八线 PSRAM）
- 音频：INMP441（I2S0 收音）+ MAX98357（I2S1 放音，Ø28 喇叭）
- 运动：DRV8833 + 2× N20（1:80），2× 9g 舵机（yaw / pitch），2× TCRT5000
- 云链路：WebSocket，xiaozhi v1 协议子集（hello / listen / stt / llm / tts / abort）

## 1. 目录

```
firmware-lite/
├── components/lite_core/      纯 C99，无 IDF 依赖（可宿主机编译）
│   ├── include/  lc_state lc_edge lc_proto lc_frame lc_cmd lc_power lc_ring lc_console lc_config
│   └── src/
├── components/bsp/            ESP32-S3 硬件抽象（GPIO/PWM/I2S/ADC）
├── main/                      app_main + 10 个任务 + 云链路 + 串口
├── host_test/                 宿主机单元测试 + 假云（内存链路）
├── tools/fake_cloud.py        标准库 WebSocket 假服务端（真机联调用）
├── partitions.csv             N16R8 分区（双 OTA + 8MB 模型分区）
└── sdkconfig.defaults
```

分层规则：`lite_core`（纯逻辑，可测）← `bsp`（硬件）← `main`（业务）。**业务不得直接碰寄存器/驱动**。

## 2. 构建与烧录（ESP-IDF v5.3）

```bash
. $IDF_PATH/export.sh
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/ttyACM0 flash monitor      # 板载 USB-Serial-JTAG
```

- 分区表已指向 `partitions.csv`；`sdkconfig.defaults` 已开八线 PSRAM。
- 换芯片/换 flash 只改 `sdkconfig.defaults`，不动代码。

## 3. 宿主机测试（不需要板子）

```bash
cd host_test && ./run.sh                 # 默认 cc
CC="zig cc" ./run.sh                     # 无 gcc 时（本机即用此法）
```

覆盖：状态机 6 条路径、防跌时序、帧头编解码、JSON 解析/构造、电量换算与回差、环形缓冲、串口命令、8 条指令前置条件、**端到端一轮语音**、**端到端断网本地指令**。

假云协议测试（真 WebSocket，走 socket）：

```bash
python3 tools/fake_cloud.py --selftest          # 只跑编解码自检
python3 tools/fake_cloud.py --port 8000         # 起服务，配合下方客户端
```

## 4. 台面测试步骤（M0，无电机负载）

| # | 步骤 | 命令 | 期望 |
|---|---|---|---|
| 1 | 上电自检 | 看日志 | `BOOT -> SELFTEST -> LOCAL`（无网）|
| 2 | 串口自检 | `SELFTEST` | 回 `SELFTEST ok`，状态进 IDLE |
| 3 | 电压 | `BAT?` | 3.7V 电池读 3600~4000mV |
| 4 | 防跌 | `IR?` 后手指遮挡 | L/R 由 0 变 1，`EDGE brake` 日志 |
| 5 | 舵机 | `S 0 20` / `S 0 -12` | 抬头/低头，回中 `S 0 0` |
| 6 | 电机 | `M 300 300` | 两轮同向；`M 300 -300` 自转 |
| 7 | 云链路 | `WS ws://<PC_IP>:8000/xiaozhi/v1/` | 日志 `ws connected`，`STAT` 看状态 |
| 8 | 一轮语音 | 对麦说"你好小智" | `WAKING -> LISTEN -> THINK -> SPEAK -> FOLLOW -> IDLE`|

> 台面测试**必须**先做第 4 步：IR 自检不过时 `lc_sm.table_ok=false`，运动类指令全部拒绝（这是设计，不是 bug）。

## 5. 串口命令表（UART0，115200）

```
M <l> <r>          电机占空比 -1000~1000（不经过指令层，仅调试）
S <yaw> <pitch>    舵机角度（yaw ±70，pitch -15~25）
IR?                两路防跌电平
BAT?               电池电压与百分比
OC?                过流比较器输出
REC <s>            录音（TODO：M1 接 I2S）
PLAY <f> <ms>      播放（TODO）
SELFTEST           自检通过，允许运动
WIFI <ssid> <pwd>  配网（TODO：写 NVS）
WS <url>           覆盖服务端地址
STAT               状态/电量/计数
HELP
```

## 6. 状态机与 10 个任务

状态：`BOOT → SELFTEST → IDLE ⇄ WAKING → LISTEN → THINK → SPEAK → FOLLOW → IDLE`，另有 `LOCAL`（断网）、`SLEEP`、`FAULT_STALL / FAULT_LOWBATT / FAULT_TABLE`。

| 任务 | 核 | 优先级 | 周期 | 职责 |
|---|---|---|---|---|
| ir | 0 | 21 | 5ms | 防跌采样、短路制动、后退 375ms |
| ain | 1 | 9 | 帧驱动 | I2S 收音 → 唤醒词（TODO）/上行 |
| aout | 1 | 9 | 20ms | 下行音频 → I2S（TODO） |
| state | 0 | 8 | 50ms | 事件队列 + 超时 |
| motion | 0 | 7 | 20ms | 指令步骤序列 |
| cloud | 0 | 6 | 1s | 链路健康 → NET_OK/NET_LOST |
| servo | 0 | 5 | 100ms | 平滑插值（占位） |
| mon | 0 | 4 | 500ms | 电池/5V/过流 |
| con | 0 | 3 | 50ms | 串口命令 |
| led | 0 | 2 | 50ms | 眼灯呼吸/状态 |

## 7. 协议（与 `tools/fake_cloud.py` 对齐）

上行 `{"type":"hello","version":1,...}`、`{"type":"listen","state":"detect|stop","mode":"auto"}`、`{"type":"abort"}`；
下行 `stt` / `llm`(emotion) / `tts`(state=start|stop)；
二进制帧：16B 头 `version,type,reserved,payload_len,timestamp,seq`（大端）+ PCM 16k/16bit/mono。

## 8. 未验证项（已知）

1. **IDF 侧未编译**：本机无 ESP-IDF（无 gcc/IDF），`main/`、`components/bsp/` 只做了 API 级编写，首次 `idf.py build` 可能需修 1~3 处驱动宏（MCPWM/LEDC/I2S 版本差异）。
2. **唤醒词未接**：`esp-sr` WakeNet + MultiNet 8 条词条未集成，当前靠串口/按键/云端触发。
3. **Opus 未接**：音频按 PCM 直通，未接 `esp_opus_dec/enc`；接 Opus 后需改 `app_cloud.c` 的二进制分支。
4. **防跌未实测**：时序按 5ms 采样 + 2 帧去抖验证（host test），实机需测真实反射距离与 40mm/s 后退量。
5. **PSRAM/天线**：RSSI 与音频缓冲放在 PSRAM 的表现待 M1 实测（立装改平装后天线朝 +X）。
6. `sdkconfig.defaults` 的 `FREERTOS_HZ=1000` 写成了裸行，首次 configure 若被忽略，改 `CONFIG_FREERTOS_HZ=1000`。

## 9. 下一步

1. M1：接 `esp-sr` 唤醒词 + 8 条 MultiNet 指令（`t_audio_in` 里两个 TODO）。
2. 接 Opus 编解码，验证与 `xiaozhi-esp32-server` 互通。
3. 舵机平滑（`t_servo` 用 20ms 步进插值替代直接赋值）。
4. 台面跑第 4/7/8 步，补实测数据到 `host_test/results.txt` 之后的实机记录。
