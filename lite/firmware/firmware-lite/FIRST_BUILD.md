# FIRST_BUILD —— 从零到第一次 `idf.py build` 通过

环境：Linux x86_64、ESP-IDF **v5.3**、target **esp32s3**。本文按本机实际踩坑顺序写，命令可直接复制。

---

## 1. 装 IDF（本项目实测流程）

```bash
cd /home/trae
git clone --depth 1 -b v5.3 https://github.com/espressif/esp-idf.git esp-idf-v5.3
cd esp-idf-v5.3
git submodule update --init --depth 1 --jobs 4    # 约 600MB，必须做，否则编译缺 mbedtls 等
./install.sh esp32s3
```

国内网络慢可加镜像：`export IDF_GITHUB_ASSETS="dl.espressif.cn/github_assets"` 后再跑 `install.sh`。

**坑 1：`cmake` / `ninja` 没装上。** 本机 `install.sh` 只装了工具链和 openocd，没装 cmake/ninja，`idf.py` 直接报 `"cmake" must be available on the PATH`。补装：

```bash
. ./export.sh
python tools/idf_tools.py install cmake ninja
```

装完 `which cmake` 应指向 `~/.espressif/tools/cmake/3.24.0/bin/cmake`。

**坑 2：后台跑 clone 被杀。** 用 `nohup ... &` 起的 clone 在会话结束时会被回收，只剩半个 `.git`。要么前台跑（超时会转后台继续），要么用 `git clone` 完成后再 `submodule update`。

## 2. 编译本项目

```bash
. /home/trae/esp-idf-v5.3/export.sh
cd /workspace/firmware-lite
idf.py -B /home/trae/lite-build set-target esp32s3   # 首次
idf.py -B /home/trae/lite-build build
idf.py -B /home/trae/lite-build -p /dev/ttyACM0 flash monitor
```

- **构建目录放在工程外**（`-B`）：源码目录保持干净，同步/归档不会带 1GB 的 build。
- 首次 `set-target` 会从组件仓库拉 `espressif/esp_websocket_client`（约 2MB）。离线机器见 §4-3。
- 首次全量编译 1027 个目标，5 核约 4~6 分钟。

**实测结果（v5.3，-Og）**

| 项 | 值 |
|---|---|
| 结果 | `Project build complete`，**0 error / 0 warning** |
| 镜像 | `firmware-lite.bin` 616,800 B（分区 3MB，占 20%） |
| Flash Code / Data | 393,910 / 137,736 B |
| DIRAM | 79,083 B（23.1%） |
| IRAM 行 | 16,383 / 16,384（该行只统计链接脚本里固定 16KB 的段，不是全部 IRAM；启用 esp-sr 后需复测） |

## 3. menuconfig 必选项

`idf.py menuconfig`：

| 路径 | 选项 | 值 | 说明 |
|---|---|---|---|
| Component config → ESP PSRAM | Support for external SPI RAM | **y** | N16R8 必须开 |
| | SPI RAM config → Mode | **Octal Mode PSRAM** | 八线；选 Quad 会起不来 |
| | Speed | **80MHz** | |
| Serial flasher config | Flash size | **16 MB** | |
| | Flash mode | **QIO** | |
| Partition Table | Custom partition table CSV | **y** | 文件名 `partitions.csv` |
| Component config → FreeRTOS | Tick rate (Hz) | **1000** | 5ms 防跌采样需要 |
| Lite firmware | 启用 esp-sr 唤醒词 + MultiNet | n（默认） | 见 §4-1 |
| | 启用 Opus 编解码 | n（默认） | 见 §4-2 |

`sdkconfig.defaults` 已写好上面这些，正常不用手改；只有换 flash/换 PSRAM 型号才动。

## 4. 两个可选功能怎么开

### 4-1 esp-sr（唤醒词 + 8 条 MultiNet）

1. `main/idf_component.yml` 取消注释：`espressif/esp-sr: "^2.1.0"`
2. `idf.py menuconfig` → `Lite firmware` → `启用 esp-sr 唤醒词 + MultiNet` = y，并填 `WakeNet 模型名`（默认 `wn9_hilexin`）
3. MultiNet 的 8 条命令词在 `esp-sr` 的 menuconfig 里配，**顺序必须与 `lc_sr_map()` 一致**：
   `瓦力过来 / 停下 / 转一圈 / 抬头 / 低头 / 看着我 / 去睡觉 / 起床`
4. `partitions.csv` 已留 `model` 分区（9MB），`esp_srmodel_init("model")` 从这里读模型。

不开也能编译运行：`app_wake.c` 走空实现，唤醒靠按键或云端 VAD。

### 4-2 Opus

1. `main/idf_component.yml` 取消注释 `espressif/esp_audio_codec`（含 libopus 头），或自行引入 opus 组件
2. menuconfig → `Lite firmware` → `启用 Opus 编解码` = y
3. 不开时音频 PCM 直通，**服务端需回 `format=pcm`**（`tools/fake_cloud.py` 默认就是 pcm）

### 4-3 离线编译

把 `managed_components/` 目录随源码一起拷贝，并在 `main/idf_component.yml` 里保留版本号；或指定本地组件源：

```bash
idf.py -D IDF_COMPONENT_MANAGER=0 build    # 完全关掉组件管理器（需手工放好依赖）
```

## 5. 常见报错与修法

| 报错 | 原因 | 修法 |
|---|---|---|
| `cmake must be available on the PATH` | 缺 cmake | `python tools/idf_tools.py install cmake ninja` |
| `esp_timer.h: No such file or directory` | bsp 组件没声明依赖 | `REQUIRES` 里加 `esp_timer`（本次已修，见 commit 说明） |
| `'gpio_config_t' has no member named 'pullup_en'` | IDF 5.x 字段名是 `pull_up_en` | 改字段名（`pull_down_en` 不变） |
| `invalid header: 0xffffffff` 上电刷屏 | flash 没烧或分区表不匹配 | `idf.py erase-flash` 后重烧 |
| 启动卡在 `SPI SRAM is not initialized` | PSRAM 模式选错（Quad/OCT） | menuconfig 改 **Octal Mode PSRAM** |
| `esp_srmodel_init` 返回 NULL | 没建 model 分区 / 模型没选 | 检查 `partitions.csv` 与 menuconfig 的模型选择 |
| `Failed to resolve component 'esp_websocket_client'` | 组件仓库不可达 | 配 `IDF_COMPONENT_REGISTRY_URL` 镜像，或按 §4-3 离线 |
| 改引脚后编译过但舵机乱转 | 忘了 `fullclean`（部分宏在 sdkconfig 里） | `idf.py -B <build> fullclean` |
| `IRAM overflow` | 启用 esp-sr 后 IRAM 吃紧 | menuconfig 关掉不必要的 `-O0` 调试项，或把大数组改到 PSRAM |

## 6. 台面 8 步测试（M0，无负载）

| # | 操作 | 期望 |
|---|---|---|
| 1 | 上电看日志 | `BOOT -> SELFTEST -> LOCAL`（无网时） |
| 2 | 串口 `SELFTEST` | 回 `SELFTEST ok`，进 `IDLE` |
| 3 | `BAT?` | 3.7V 电池读 3600~4000mV，百分比单调 |
| 4 | `IR?` + 手指遮挡 | L/R 变 1，日志 `EDGE brake`，车停 |
| 5 | `S 0 20` / `S 0 -12` / `S 0 0` | 抬头 / 低头 / 回中，无抖动异响 |
| 6 | `M 300 300` / `M 300 -300` / `M 0 0` | 直行 / 自转 / 停 |
| 7 | `WS ws://<PC_IP>:8000/xiaozhi/v1/` | `ws connected`，`STAT` 状态正确 |
| 8 | `python3 tools/fake_cloud.py --port 8000` 后对麦说话 | `WAKING -> LISTEN -> THINK -> SPEAK -> FOLLOW -> IDLE` |

第 4 步必须先做：IR 自检不过时运动类指令会被拒（`table_ok=false` 是设计行为）。

## 7. 复现矩阵

| 场景 | 命令 | 已验证 |
|---|---|---|
| 宿主机单测 | `cd host_test && ./run.sh` | ✅ 186 断言 |
| 假云自检 | `python3 tools/fake_cloud.py --selftest` | ✅ 7 项 |
| 真 WS 往返 | 起 fake_cloud + 客户端 | ✅ 握手/hello/stt/llm/tts/音频 |
| IDF 编译 | `idf.py build` | ✅ 616KB，0 warning |
| 烧录 + 台面 8 步 | `idf.py flash monitor` | ❌ 无板卡 |
