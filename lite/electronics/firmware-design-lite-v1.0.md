# Lite 固件方案：任务划分、语音链路与安全逻辑 v1.0

| 项 | 内容 |
|---|---|
| 版本 | v1.0（M0 评审稿） |
| 日期 | 2026-12-18 |
| 作者 | 嵌入式工程师 |
| 平台 | ESP32-S3（N16R8，双核 240MHz，8MB 八线 PSRAM，16MB Flash），ESP-IDF v5.4 + esp-sr 2.x |
| 上游 | `electronics-design-lite-v1.0.md`（pinmap/电源预算）、`product-def-lite-v1.0.md` §2.4/§2.5/§2.7 |
| 协议 | 小智开源 WebSocket 协议 v1（推荐）/ 自建 PCM 直通（可选） |

---

## 0. 一页纸

```
[IDLE]  WakeNet9 常听（≈15% CPU，不联网）
   │ 唤醒词命中（≤250ms）
   ▼
[WAKING] 抬头 20° + 眼睛最亮 + yaw 转向中心（本地，与录音并行，≤400ms）
   │
   ▼
[LISTEN] INMP441 16k/16bit → PSRAM 环形缓冲 → WebSocket 上行（20ms/帧）
   │ 700ms 静音 → 断句
   ▼
[THINK] 服务端 ASR → LLM（首 token 回来先播"嗯……"）
   │
   ▼
[SPEAK] 下行 Opus/PCM → I2S → MAX98357（**麦关闭，半双工**）；按 emotion 字段做头部/眼睛动作
   │
   ▼
[FOLLOW 5s] yaw 回中注视 → [IDLE]
```

**三条铁律**
1. **安全任务优先级最高（22）**，5ms 周期，直接调 `motor_brake()`，不经过消息队列。
2. **播放时关麦**（半双工），否则单麦必啸叫；打断靠按键，不靠语音。
3. **断网不降能力**：唤醒词和多麦命令都在本地，云端只是"更聪明"，不是"能不能用"。

---

## 1. 工程与配置

### 1.1 目录

```
firmware-lite/
├── CMakeLists.txt
├── sdkconfig.defaults            # SPIRAM_MODE_OCT=y, FLASHSIZE_16MB, FREERTOS_HZ=1000
├── partitions.csv                # nvs 24K / otadata 8K / ota_0 6M / ota_1 6M / model 2M
├── main/
│   ├── app_main.c                # 只做：NVS → 外设 init → 建任务 → 启动状态机
│   ├── app_state.c/.h            # 状态机（表驱动）
│   ├── app_event.c/.h            # 事件总线（esp_event 自定义 base + 队列）
│   └── app_config.h              # 所有阈值集中在这里（禁止散落魔数）
├── bsp/                          # 只碰寄存器/HAL，不含业务
│   ├── bsp_power.c/.h            # ADC 电量、5V 监测、低电策略
│   ├── bsp_motor.c/.h            # MCPWM 差速、斜坡、制动、里程积分
│   ├── bsp_servo.c/.h            # 2 路 LEDC 50Hz、限速插值
│   ├── bsp_ir.c/.h               # TCRT 采样、去抖计数
│   ├── bsp_current.c/.h          # LM393 过流中断
│   ├── bsp_audio_in.c/.h         # I2S0 RX + 环形缓冲（PSRAM）
│   ├── bsp_audio_out.c/.h        # I2S1 TX + 数字音量
│   └── bsp_ui.c/.h              # 眼灯 PWM、RGB、提示音
└── app/
    ├── app_voice.c/.h            # AFE/WakeNet/MultiNet、VAD、上行推流
    ├── app_cloud.c/.h            # WebSocket 客户端、协议编解码、重连
    ├── app_cmd.c/.h              # 8 条本地指令 → 动作
    ├── app_motion.c/.h           # 动作编排（emotion → 舵机/电机序列）
    └── app_safety.c/.h           # 防跌/堵转/低电仲裁
```

**分层约束**（M1 起用代码评审卡）：`app/` 不许直接调 `i2s_*`/`mcpwm_*`；`bsp/` 不许 include `app_event.h`；`main/` 不许写业务逻辑。

### 1.2 关键 sdkconfig

```
CONFIG_ESPTOOLPY_FLASHSIZE_16MB=y
CONFIG_SPIRAM=y
CONFIG_SPIRAM_MODE_OCT=y          # N16R8 必须八线
CONFIG_SPIRAM_SPEED_80M=y
CONFIG_FREERTOS_HZ=1000           # 1ms tick，安全任务 5ms 周期才准
CONFIG_ESP_TASK_WDT_TIMEOUT_S=5
CONFIG_ESP_INT_WDT=y
CONFIG_FREERTOS_USE_TRACE_FACILITY=y   # STAT 命令要看栈水位
CONFIG_ESP_SR_MODEL_IN_FLASH=y
```

---

## 2. 任务划分

| 任务 | 核 | 优先级 | 周期/触发 | 栈 | 职责 | 超时/看护 |
|---|---|---|---|---|---|---|
| `t_safety` | 1 | **22** | 5 ms | 4K | IR 采样+去抖、过流中断处理、5V/VBAT 欠压、禁走锁 | 自身看护：连续 3 次超期 → 强制制动 + `FAULT_WDT` |
| `t_motion` | 1 | 18 | 10 ms | 6K | 差速解算、斜坡、里程（时间积分）、动作队列执行 | 队列空则 `vTaskDelay(1)` |
| `t_audio_out` | 0 | 16 | 事件/30 ms 块 | 6K | I2S1 写、数字音量、欠载补零、句末淡出 | 欠载计数 >5 → 重同步 |
| `t_audio_in` | 1 | 15 | 10 ms（160 点） | 8K | I2S0 读、DC 去除、32→16bit、写 PSRAM 环 | 环满丢最旧 |
| `t_wake` | 1 | 14 | 30 ms 帧 | 20K | WakeNet9 常听；唤醒窗口内叠加 MultiNet6 | 单帧 >25ms → 降采样率告警 |
| `t_servo` | 1 | 13 | 20 ms | 4K | 目标角 → 限速插值 → LEDC 占空；到位后降占空省电 | — |
| `t_cloud` | 0 | 10 | 事件驱动 | 10K | WS 连接/TLS/重连、编解码、抖动缓冲、心跳 | 3 次失败 → 本地模式 |
| `t_app` | 0 | 8 | 事件驱动 | 5K | 状态机、降级计时、动作编排、提示音 | 状态迁移打点 |
| `t_ui` | 1 | 6 | 20 ms | 3K | 眼睛呼吸/闪烁、RGB 状态、慢闪 | — |
| `t_power` | 0 | 5 | 1000 ms | 3K | 电量滤波、低电策略、充电状态 | — |

**CPU 预算（S3@240MHz，实测替换）**：core1 = 安全 3% + 运动 6% + 音频入 10% + 唤醒 18% + 舵机 2% + UI 2% ≈ **41%**；core0 = 音频出 8% + 云 15%（含 TLS）+ 应用 4% + 电源 1% ≈ **28%**。留 30% 余量给 Opus 编解码（≈8%）和 Wi-Fi 重传。

> **为什么唤起任务放 core1**：Wi-Fi 协议栈固定在 core0，TLS 解密、JSON 解析的抖动都在 core0。把 30ms 定周期的音频采集放 core1，帧边界才稳；否则 WakeNet 的窗口会漂，误唤醒率上升。

---

## 3. 状态机

### 3.1 状态与迁移

| 状态 | 进入条件 | 行为 | 出口 |
|---|---|---|---|
| `BOOT` | 上电 | 打印版本；NVS 读 Wi-Fi/音量 | 300ms → `SELFTEST` |
| `SELFTEST` | — | IR×3 自检、VBAT/5V、舵机慢速回中、喇叭"叮" | 通过 → 连 Wi-Fi；IR 持续悬空 → `FAULT_TABLE` |
| `IDLE` | 自检通过 + Wi-Fi 连上 | 眼灯呼吸、WakeNet 常听 | 唤醒 → `WAKING`；断网 → `LOCAL` |
| `WAKING` | 唤醒词命中 | 抬头 20° + 眼最亮 + 播 150ms"嗯？" | 400ms 后 → `LISTEN` |
| `LISTEN` | — | 上行推流、VAD 监听 | 700ms 静音 → `THINK`；3s 无语音 → `IDLE` |
| `THINK` | 断句 | 等 `stt`/`llm` 首包 | 收到 tts → `SPEAK`；>8s → 兜底句 |
| `SPEAK` | — | 关麦、播 PCM/Opus、按 emotion 动头 | `tts stop` → `FOLLOW` |
| `FOLLOW` | 播完 | yaw 回中、注视 5s | 5s → `IDLE` |
| `LOCAL` | Wi-Fi 失败/断网 >5s | 8 条指令 + 3 种眼神可用；LED 慢闪 | 重连成功 → `IDLE` |
| `SLEEP` | "睡觉" | 低头、熄灯、只响应唤醒词 | 唤醒/"起床" → `WAKING` |
| `FAULT_*` | 堵转 3 次 / 低电 <8% / 过温 | 禁走、红闪、保留对话 | 按键长按 / 充电恢复 |

### 3.2 事件

| 事件 | 产生者 | 消费者 | 说明 |
|---|---|---|---|
| `EV_WAKE` | t_wake | t_app, t_ui | 唤醒词命中 |
| `EV_VAD_END` | t_audio_in | t_app, t_cloud | 700ms 静音 |
| `EV_STT` / `EV_LLM` / `EV_TTS_START` / `EV_TTS_END` | t_cloud | t_app | 云事件 |
| `EV_EDGE` | t_safety | t_app, t_ui | 桌沿（已就地制动，只做后续动作） |
| `EV_STALL` / `EV_OVERCURRENT` | t_safety | t_app | 堵转/过流 |
| `EV_5V_SAG` | t_power | t_motion, t_servo | 母线跌落 |
| `EV_LOW_BATT` | t_power | t_app | <15% / <8% |
| `EV_KEY_SHORT` / `EV_KEY_LONG` | t_app（GPIO 中断） | t_app | 短按打断，长按 3s 配网 |
| `EV_NET_LOST` / `EV_NET_OK` | t_cloud | t_app | 降级/恢复 |

**规则**：`EV_EDGE` / `EV_STALL` 到达时，安全任务**已经**完成了制动，事件只驱动"后退 15mm + 表情"，不允许状态机再决定要不要停 —— 这是 80ms 响应的前提。

---

## 4. 唤醒词与 8 条本地指令

### 4.1 唤醒

| 项 | 做法 |
|---|---|
| 模型 | esp-sr WakeNet9 中文内置（"你好小智"），16kHz/30ms 帧，单麦 |
| 目标 | 1m/50dB 10 次 ≥8 次；30min 误唤醒 ≤2 次 |
| 省算力 | 只在 `IDLE`/`SLEEP`/`LOCAL`/`FOLLOW` 跑；`SPEAK` 时直接停（半双工，避免自唤醒） |
| 自定义"瓦力瓦力" | 走乐鑫定制（需语料，2~4 周）；**拿不到就用内置词，不阻塞 M2**（产品 §8-D1） |
| 增益 | INMP441 数字麦无 AGC，按 1m 实测调 `afe_config->pcm_gain`（默认 0dB，常在 +6dB） |

### 4.2 8 条指令（MultiNet6，离线）

| # | 说法 | 动作序列 | 前置 | 失败反馈 |
|---|---|---|---|---|
| 1 | 瓦力，过来 | 抬头 → 前进 200mm（遇边停）→ 眼灯常亮 | 电量 >8%、不在充电、IR 自检通过 | 摇头 + 两声短"嘀" |
| 2 | 转一圈 | 原地 360°（差速 ±，限 8s）→ 眼灯快闪 | 同上 | 摇头 |
| 3 | 停下 | 立即制动 + 清空动作队列 | 无 | 无 |
| 4 | 抬头 | pitch +20°（0.5~0.9s） | 无 | 无 |
| 5 | 低头 | pitch −12° | 无 | 无 |
| 6 | 看看我 | yaw 回中 + pitch +20° + 眼最亮 | 无 | 无 |
| 7 | 睡觉 | 低头 → 熄灯 → `SLEEP`（只响应唤醒词） | 无 | 无 |
| 8 | 起床 | 抬头 → 眼呼吸 → 回 `IDLE` | 无 | 无 |

**识别策略（关键）**

| 项 | 做法 | 原因 |
|---|---|---|
| 常时只跑 WakeNet | MultiNet 只在 `WAKING` 后 3s 窗口内启用 | 8 条短词常开会把电视/聊天听成"停下"，误唤醒直接超 2 次/30min |
| 断网时窗口放宽到 8s | `LOCAL` 状态唤醒后 8s 内都可下指令 | 断网演示靠这个，用户说得慢 |
| 词条写法 | 用完整短句（"瓦力过来"、"转一圈"），不用单字 | MultiNet6 对 2 字词混淆高；"停"并入"停下" |
| 阈值 | `mn_threshold` 从 0.55 起调，用真实环境录 20 条误样本 | 默认值在 50dB 环境偏松 |
| 降级 | 若识别率 <90%，砍到 6 条（去掉 4/5，合并到"看看我"） | 产品 §2.5 已授权 |

**与云端的关系**：本地 8 条**优先生效**（本地识别命中直接执行，同时 `abort` 云端会话），云端 LLM 只负责开放式对话。这样"停下"永远不依赖网络。

---

## 5. 桌沿停车（P0，逐条实现）

### 5.1 参数

| 参数 | 值 | 依据 |
|---|---|---|
| 采样周期 | 5 ms（`t_safety`） | 80ms 响应预算 |
| 去抖 | 连续 2 帧（10ms） | 抑制桌垫反光毛刺 |
| 触发条件 | 任一路 DO = 低（反射弱） | TCRT 悬空输出高/低以实测为准，M1 定标 |
| 制动 | `IN1=IN2=1`（DRV8833 短路制动） | 比滑行停快 4 倍 |
| 退让 | 后退 15 mm（0.04 m/s × 375ms） | 把车拉回安全区 |
| 禁止 | 触发后 500ms 禁前进 | 防止用户连喊"过来"把它推下去 |
| 倒车保护 | 单次 ≤0.8s、≤0.04m/s，且必须"最近一次是前进" | 无后向传感器 |

### 5.2 伪代码（安全任务，不允许阻塞）

```c
void t_safety(void *arg) {
    int low_cnt = 0;
    while (1) {
        bool raw_void = ir_read_void();          // 两路 OR
        low_cnt = raw_void ? low_cnt + 1 : 0;

        if (low_cnt >= 2 && !edge_latched) {
            edge_latched = true;
            motor_brake();                        // 立即，不经队列
            motion_abort();                       // 清动作队列
            xTaskNotify(t_app, EV_EDGE, eSetBits); // 只通报，不决策
            backoff_async(15);                    // 375ms 后退 + 500ms 禁前进
            ui_flash(3, 80);                      // 眼灯快闪
        }
        if (!raw_void && low_cnt == 0) edge_latched = false;

        if (current_over_limit()) {               // LM393 → GPIO48 中断置位
            motor_brake();
            xTaskNotify(t_app, EV_OVERCURRENT, eSetBits);
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}
```

### 5.3 时序核对

```
检测 10ms（2 帧） + 制动 30ms = 40ms  ≤ 80ms ✓
位移 0.10 m/s × 40ms = 4mm；总停距 7~8mm（光斑前 10mm）
后退 15mm ⇒ 最终距桌沿 22~23mm（C1 按此验收）
```

### 5.4 开机自检（防深色/玻璃桌误判）

```
上电：两路各读 3 次（间隔 20ms）
  两路都"悬空" → FAULT_TABLE：拒绝移动、红慢闪、语音提示"请把我放到桌面上"
  一路悬空      → 允许移动，但该侧 IR 屏蔽 + 黄慢闪（单侧失效降级）
  正常          → 记录基线，500ms 后允许移动
```

**基线的用法**：浅色桌面反射强、深色弱，绝对阈值不可靠。自检时记 `base`，运行中判 `raw < base × 0.4` 为悬空（相对判据），比固定阈值稳。

---

## 6. 电机与舵机控制

| 项 | 做法 |
|---|---|
| 差速 | `v_l = v + ω·B/2`，`v_r = v − ω·B/2`，B=100mm（履带中心距） |
| 速度环 | 开环 + 电压前馈：`duty = duty_nominal × (3.7 / vbat)`，补偿电量下降 20% 的速度漂移 |
| 斜坡 | 加速 300ms、减速 150ms；方向切换先制动 60ms |
| 死区 | duty <80/1000 不出力，直接给 0（避免嗡嗡响不转） |
| PWM | 20kHz，MCPWM 4 通道，死区 300ns |
| 里程 | `s = ∫v dt`，按 10ms 积分；每 10mm 回调一次做"到点停" |
| 舵机限速 | 0→60° 用 800ms（产品 A7 要求 0.6~1.2s），角速度上限 90°/s |
| 舵机省电 | 到位 300ms 后占空降到维持值（约 60%），静态电流从 10mA 降到 6mA |
| 并发 | 舵机动作进队列串行，间隔 120ms（`R1`）；`SPEAK` 状态拒绝电机移动（`R2`） |

**原地转 360° 的核算**：履带中心距 100mm ⇒ 单侧行程 π×100 = 314mm，0.1m/s 需 3.1s，加斜坡 ≈4s ≤8s ✓（A4）。

---

## 7. 云端链路

### 7.1 推荐方案：小智开源栈（可落地、不锁定供应商）

| 层 | 选型 | 说明 |
|---|---|---|
| 端侧固件 | `xiaozhi-esp32`（开源，MIT，以仓库 LICENSE 为准） | 已支持 ESP32-S3 + INMP441 + MAX98357 + 双 I2S，直接改 pinmap 就能跑 |
| 服务端 | `xiaozhi-esp32-server`（Python，Docker 一键） | 自带 WS 网关、VAD、会话管理、OTA 配置接口 |
| ASR | FunASR / SenseVoiceSmall（本地 CPU 可跑）或阿里/火山流式 | 流式返回，中文短句够用 |
| LLM | 任意 OpenAI 兼容（DeepSeek / Qwen / GLM / 本地 Ollama） | 换一家只改 base_url + key |
| TTS | EdgeTTS（免费）/ 火山 / CosyVoice | 必须支持**流式 PCM 或 Opus 分句** |
| 部署 | 1C2G 云主机或家里 PC + 内网穿透 | 端口 8000；`/xiaozhi/v1/`（WS）、`/xiaozhi/ota/`（配置下发） |

**为什么选它**：① 端侧代码已经把"唤醒→上行→ASR→LLM→TTS→播放"跑通，M2 的时间花在调参而不是搭管道；② 服务端 ASR/LLM/TTS 都是插件式，满足产品 R1 的"可替换层"；③ 协议是公开的 JSON + 二进制帧，自建也不冲突。

### 7.2 协议（v1 摘要）

| 消息 | 方向 | 关键字段 | 本机处理 |
|---|---|---|---|
| `hello` | 端→服 | `version, transport, audio_params{format, sample_rate, channels, frame_duration}` | 上报 16k/单声道/60ms |
| `hello` | 服→端 | `session_id, audio_params` | 存 session，准备 I2S |
| `listen` | 端→服 | `state: start/detect/stop`, `mode: auto/manual/realtime` | 唤醒后发 `detect`（带唤醒词文本），断句发 `stop` |
| `stt` | 服→端 | `text` | 打点；用于"我没听清"判断 |
| `llm` | 服→端 | `emotion, text` | **emotion 驱动头部动作（先动后说）** |
| `tts` | 服→端 | `state: start/sentence_start/stop`, `text` | `start` 开麦关、`stop` 转 `FOLLOW` |
| 二进制帧 | 双向 | 16B 头（version/type/len/timestamp/seq）+ Opus 负载 | 上行/下行音频 |
| `abort` | 端→服 | — | 本地指令命中或按键打断时发 |
| `iot` / `mcp` | 双向 | 设备描述 / 工具调用 | M3 再接；Lite 不依赖 |

> 字段以仓库 `docs/` 的协议文档为准。**若不想用 Opus**，把 `audio_params.format` 改 `pcm`，服务端透传 16k/16bit 裸 PCM（32KB/s 上行 + 32KB/s 下行 = 512kbps），家用 Wi-Fi 可以，但 2.4G 拥塞时会抖。

### 7.3 延迟预算（P50/P95，与产品 §2.4 对齐）

| 段 | P50 | P95 | 谁负责 | 本机可做的补偿 |
|---|---|---|---|---|
| 唤醒检测 | 150 | 250 | 嵌入式 | 唤醒即抬头，不等网络 |
| 上行 + ASR 首字 | 500 | 900 | 云 | 20ms 小帧，减少首包等待 |
| 断句静音 | 700 | 700 | 固定 | 断句瞬间播 150ms"嗯？" |
| LLM 首 token | 500 | 1000 | 云 | 收到 `llm` 先播占位音，再等 TTS |
| TTS 首包 + 下行 | 400 | 800 | 云 | 抖动缓冲 4×30ms，不追帧 |
| **语义首字** | **2250** | **3650** | — | ≤2.5s / ≤4.5s ✓ |
| **感知响应** | **≤400** | **≤800** | 嵌入式 | 抬头 + 占位音全本地 ✓ |

### 7.4 半双工与打断

| 场景 | 行为 |
|---|---|
| 播放中 | `AMP_SD=1`，麦停采（I2S RX 关闭），WakeNet 暂停 ⇒ 不会自唤醒 |
| 想打断 | 短按 `KEY_BOOT` ⇒ 立即 `abort` + 淡出 80ms + 回 `IDLE` |
| 句间空隙 | **不抢话**（不插话识别），这是单麦的硬限制，写在使用卡里 |
| 播放中断网 | 播完当前缓冲句即停（`tts stop` 超时 3s 兜底） |

### 7.5 降级矩阵

| 故障 | 检测 | 用户感知 | 系统动作 |
|---|---|---|---|
| Wi-Fi 连不上 | 8s 超时 / 断线 3 次 | LED 慢闪 + 降调"叮" | `LOCAL`：8 条指令 + 眼神可用 |
| ASR 超时 >3s | 计时 | "我没听清" + 歪头 | 允许重说 1 次 |
| LLM >5s | 计时 | 先"嗯……" | >8s 说兜底句回 `IDLE` |
| 连续 3 次失败 | 计数 | "我有点晕，歇一下" | 10s 冷却，LED 慢闪 |
| 云端全挂 | 重连失败 | 仍能走、转头、应答固定句 | 本地模式常驻 |
| 电量 <8% | ADC | 提示 + 禁走 | 只保留对话与头部动作 |

### 7.6 配网（SoftAP）

| 项 | 做法 |
|---|---|
| 触发 | 首次上电无凭据 / 长按 `KEY_BOOT` 3s（清 Wi-Fi，保留音量等） |
| AP | `WALLE-XXXX`（MAC 后 4 位），密码 `12345678`，IP 192.168.4.1 |
| 页面 | `esp_http_server` 单页：扫描列表 + 密码 + 保存；DNS 劫持做 captive portal |
| 反馈 | 配网中 RGB 蓝呼吸，成功绿闪 2 次，失败红慢闪；5min 无操作退出 |
| 存储 | NVS `wifi/ssid`、`wifi/pwd`、`cfg/volume`、`cfg/ws_url`、`cfg/ir_base` |

---

## 8. 打点与验收对应

| 验收项 | 固件证据 |
|---|---|
| B1 唤醒率 | `STAT` 里的 `wake_ok/wake_try` 计数 + 串口日志 |
| B3 唤醒响应 | `TS,wake` → `TS,head_up_done` 差值 |
| B5 语义首字 | `TS,stt_first` / `TS,llm_first` / `TS,tts_first` / `TS,spk_first` |
| B6 感知响应 | `TS,vad_end` → `TS,placeholder_play` / `TS,head_up_done` |
| B10 断网降级 | `EV_NET_LOST` 到 `LOCAL` 的耗时（要求 ≤5s） |
| C2 防跌响应 | `TS,edge_raw` → `TS,motor_brake_done`（要求 ≤80ms） |
| C3 碰撞 | `TS,oc_irq` → `TS,backoff_start` |
| C7 低电 | `TS,low_batt` + 当时的 VBAT 值 |

日志格式统一 `TS,<event>,<us>`，一行一条，115200 不丢。PC 端 30 行脚本算 P50/P95（临时脚本，验收后删除）。

---

## 9. 风险与未决

| # | 风险 | 触发 | 对策 |
|---|---|---|---|
| F1 | 单麦唤醒在 50dB 环境不达标 | 10 次 <8 次 | 麦孔朝前、+6dB 增益、喇叭与麦拉开 30mm、结构加导音腔 |
| F2 | MultiNet 误识别 | 看电视时自己"停下" | 只在唤醒窗口开 MultiNet；阈值 0.55 起调 |
| F3 | TLS 握手吃内存 | 连不上/重启 | 静态 buffer + `CONFIG_MBEDTLS_DYNAMIC_BUFFER=n`；PSRAM 给环形缓冲 |
| F4 | I2S 欠载爆音 | 网络抖动 | 4×30ms 抖动缓冲 + 欠载补零 + 句首 5ms 淡入 |
| F5 | 无 AEC 的自激 | 音量 >70% 啸叫 | 半双工 + 音量锁 70% + 音腔隔离 |
| F6 | 唤醒词定制周期 | 2~4 周拿不到 | 默认用内置词，M2 不阻塞 |

**M0 需要架构确认**：① 接受 Opus（推荐）还是坚持 PCM；② 云端地址/密钥由谁下发（NVS 预置 or 配网页填）；③ 是否需要 OTA（当前分区已留双 OTA，但产品 §2.2 说走 USB，建议 M3 前决定，否则 6MB 分区白留）。
