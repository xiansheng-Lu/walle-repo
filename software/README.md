# 桌面瓦力 · 感知与交互软件 v0.1

无硬件闭环跑通版。对应设计文档 `perception-design.md`（v1.0 / M0 冻结）。

**目标**：在一台没有摄像头、没有 MCU、没有云的机器上，把「一句话 → 占位音效 → 回复文本 → 动作脚本」整条链路跑通，并让延迟预算、契约容错、降级逻辑都变成**可执行、可断言的东西**，而不是文档里的数字。

- 纯标准库，**零第三方依赖**（不需要 numpy / onnxruntime / pydantic）
- 105 个自动化用例，`python -m unittest` 一条命令跑完（约 0.2s）
- 虚拟时钟：毫秒级跑完 10 秒的对话，且结果完全可复现（固定 seed）

---

## 1. 五分钟跑起来

```bash
cd software

# ① 一条命令看完整闭环（推荐先跑这个）
python3 -m walle.cli demo "我回来啦"

# ② 跑 N 轮，出 A/B 延迟的 P50/P95
python3 -m walle.cli verify --n 50

# ③ 视觉：闭环跟随 + 认人
python3 -m walle.cli vision --scenario s2_slow_pan

# ④ 五级降级演练 + 8 条本地指令关键词回退
python3 -m walle.cli degrade

# ⑤ 契约容错单点验证
python3 -m walle.cli contract truncate

# ⑥ 动作词典静态校验（行程/速度/眼睛先行）
python3 -m walle.cli dict

# ⑦ 全量测试
python3 -m unittest discover -s tests -q
```

要求：Python ≥ 3.10（用了 `X | None` 类型语法）。无 pip install 步骤。

---

## 2. `demo` 的输出怎么读

```
| 指标 | 实测 | 预算 | 结论 |
| A 感知响应（末字→filler 出声）        | 320 ms | ≤600  | PASS |
| B 语义首字（末字→TTS 首样本）         | 1160 ms | ≤3000 | PASS |
| 同拍偏差（motion_start−audio_play）   | 20 ms  | ≤120  | PASS |
| 眼睛先行（眼到位早于头到位）           | 430 ms | ≥80   | PASS |
```

四个数字分别对应设计文档的四个机制，每个都能追到事件日志里的时间戳：

| 指标 | 起点 | 终点 | 机制 |
|---|---|---|---|
| **A** | 末字 `t0` | `audio_play_sfx`（喇叭真出声） | 双窗端点：300ms 短窗就先出声，不等 800ms 长窗 |
| **B** | 末字 `t0` | `audio_play`（TTS 首样本） | 流式 ASR + `say` 提前闭合 + 首句先合成 |
| **同拍** | `audio_play` | `motion_start` | `t_ref=audio_start`：动作以音频样本时钟为原点 |
| **眼睛先行** | 眼到位 | 头到位 | `LOOK_AHEAD_MS=100`，编译器统一偏移 |

跑完会在 `out/demo/` 落五个产物：`events.jsonl`（埋点）、`motion.json`（动作脚本）、`filler.wav` / `tts.wav`（占位音，能听）、`report.md`（含完整事件时间线）。

> 占位音是**正弦占位**，只验证时序与文件产出。真机上 filler 必须是云端同一音色预合成（design §3.4），代码里换掉 `FillerBank.get()` 即可，接口不变。

---

## 3. 目录与模块

```
software/
├── walle/
│   ├── contracts.py          数据结构 + 12/8/7 白名单 + 非法值映射表 + 关节表
│   ├── contract_parser.py    5 级容错解析 + 清洗（30 字/2 句/黑名单/隐私过滤）
│   ├── action_dict.py        动作词典加载 + 静态校验（行程/速度/眼睛先行）
│   ├── action_compiler.py    ModelOutput → MotionScript（intensity 只缩幅度）
│   ├── limiter.py            三重限幅：行程 / 速度 / 并发（只拉时长，不删动作）
│   ├── timeline.py           音频样本时基 + accent 时刻 + 同拍偏差
│   ├── dialog_fsm.py         IDLE→ATTENDING→LISTENING→THINKING→SPEAKING→GAZING
│   ├── orchestrator.py       整链编排（一条 utterance 的完整生命周期）
│   ├── local_commands.py     8 条本地指令（关键词回退，L2b）
│   ├── memory.py             5 人 + 8 轮 + 隐私删除（sqlite）
│   ├── cloud/
│   │   ├── base.py           CloudProvider 协议 + CloudError 分类
│   │   ├── fake.py           fake_cloud：时延模型 + 故障注入 + 人设回复库
│   │   └── health.py         五级降级状态机 + 能力矩阵 + 退避
│   ├── vision/
│   │   ├── camera.py         fake_camera：synth / file / real 三模式
│   │   ├── track.py          检测替身 + IoU/Kalman 跟踪 + 跟随控制律
│   │   ├── recognize.py      认人（阈值 + margin）+ 属性 + 质量门
│   │   └── pipeline.py       camera→detect→track→recognize→VisionResult
│   ├── mcu/fake_mcu.py       fake_mcu：50Hz 插补 + 样本时钟 + 断言钩子
│   ├── audio/pcm.py          占位音生成 + WAV 落盘
│   ├── cli.py                命令行入口
│   └── config.py             环境变量 → 运行配置
├── contracts/                与 perception-design.md 同步的 JSON 契约（复制自 §10）
├── scenarios/                fake_camera 的场景脚本（4 个）
└── tests/                    105 个用例（7 个文件）
```

### 一条 utterance 的数据流

```
输入文本/ASR
   │
   ├─► [vision] 合成帧 → 检测 → 跟踪 → 认人/属性 ──► 视觉上下文「1 人；小林；戴眼镜/蓝衣服」
   │
   ├─► t0+300ms  短窗端点 → MCU 播 filler（A 段终点）
   ├─► ASR final（含 L1 重试 300/900ms）
   ├─► LLM 流式 → 见到 say 闭合引号 → 立刻解析 + 起 TTS（不等整个 JSON）
   ├─► TTS 按句合成 → 累加每句样本数 → 算 accent 时刻
   ├─► 编译器：emotion → 关键帧 → 限幅 → MotionScript(t_ref=audio_start)
   ├─► MCU：先挂起脚本，等第一个 TTS 样本播放，再按 t_start 排程（B 段终点）
   └─► 断言：行程不越界 / 无悬空脚本 / 指标达标
```

---

## 4. 关键机制怎么落地的

### 4.1 同拍：共用音频样本时基（不是"下发得快"）

```python
# fake_mcu._step()：消费样本 → 推进时钟
consume = min(self.tts_buf, int(SAMPLE_RATE * dt_ms / 1000))
self.played_samples += consume
# 动作的绝对时刻 = t_audio0 + seg.t_start
```

`t_ref="audio_start"` 的脚本在音频起播前**挂起**（`_pending`），音频第一个样本被消费时才排程。音频欠载时动作跟着停 —— 这是 `test_underrun_does_not_desync_but_stalls` 验证的行为：只给 40ms 音频跑 400ms，动作只走到 40ms 的位置，绝不"先动手后出声"。

### 4.2 `say` 提前闭合（B 段少 80~250ms）

`StreamingSayExtractor` 一见到 `"say":"…"` 的闭合引号就返回，TTS 立刻起播，不等 `emotion/gesture` 输出完。prompt 侧强制字段顺序 `say → emotion → intensity → gaze → gesture → move`。

### 4.3 intensity 只缩幅度、不缩时长

```python
to = HOME[joint] + (to - HOME[joint]) * k      # 幅度
dur = s["dur"]                                  # 时长不动
```

`test_intensity_scales_amplitude_not_duration` 断言两种 intensity 下所有 `dur` 完全相同、幅度不同。理由：慢是设计（产品机制 M3），快动作会让它"像机器"。

### 4.4 眼睛先行

模板层规则：`gaze != none` 的情绪，头部 `t_start` 必须 ≥ 100ms；编译时眼睛 `t_start -= 100`。这样眼睛 0ms 起手、120ms 到位，头部 100ms 起手、550ms 到位 —— 差 430ms，远高于要求的 80ms。

### 4.5 降级

`DegradationController` 三条硬规则，每条都有用例：

| 规则 | 用例 |
|---|---|
| 4xx 永不降级（是我们的 bug） | `test_4xx_never_degrades` |
| 连续 3 次失败 → L2 | `test_three_consecutive_is_L2` |
| 恢复需连续 3 次成功且间隔 ≥2s | `test_recovery_needs_three_spaced_probes` |
| Wi-Fi 断 → L3；恢复不跳 L0 | `test_network_drop_is_L3` / `test_wifi_up_does_not_jump_to_L0` |

L2/L3 下编排器走本地路径：占位音效照给（A 段仍 ≤600ms）、关键词命中 8 条指令、`b_ms = -1`（明确"本轮无 TTS"，而不是假装 0ms 达标）。

---

## 5. fake 三件套与切换

| 变量 | 可选值 | 说明 |
|---|---|---|
| `WALLE_CAM` | `synth:scenarios/s2_slow_pan.json` / `file:<path>` / `real` | `synth` 用轨迹插值 + 云台反馈，闭环跟随是真的闭环 |
| `WALLE_CLOUD` | `fake`（默认）/ `real` | `real` 需要 API key，v0.1 未接线 |
| `WALLE_MCU` | `fake`（默认）/ `uart:/dev/ttyAMA0` | `uart` 需要真机 |
| `WALLE_FAULT` | `timeout_llm` / `http_500_llm` / `bad_request` / `timeout_asr` / `timeout_tts` / `net_down` | 故障注入 |
| `WALLE_MALFORMED` | `fence` / `trailing_comma` / `truncate` / `plain` | 畸形输出注入 |
| `WALLE_SEED` / `WALLE_JITTER` | `7` / `0\|1` | 时延采样种子；`0` 关抖动（结果完全确定） |

```bash
# 只跑视觉，不调云
WALLE_CAM=synth:scenarios/s3_two_faces.json python3 -m walle.cli demo "他是谁"

# 复现"LLM 挂掉但 ASR 正常"的半挂状态（L2b 关键词回退）
python3 -m walle.cli demo "过来" --fault timeout_llm

# 复现 max_tokens 截断（最常见的真实故障）
python3 -m walle.cli demo "我回来啦" --malformed truncate
```

业务代码里**没有** `if FAKE:` 分支，全部在 `config.py` 一处构造。

---

## 6. 测试（105 例）

```bash
python3 -m unittest discover -s tests -q
```

| 文件 | 覆盖 | 例数 |
|---|---|---|
| `test_contract_parser.py` | L1~L5 + 兜底、30 字/2 句、Markdown、黑名单、白名单映射、隐私过滤、截断、流式提前闭合、**任意垃圾输入不崩** | 25 |
| `test_compiler.py` | 动作词典静态校验（行程/速度/眼睛先行）+ **RFC-03 峰值系数 1.5**（含"平均合规、峰值超限"的反例）+ intensity 不改时长、bearing 限幅、不越界、accent、收势去重、抢占从实际位姿起手、三重限幅 | 21 |
| `test_degradation.py` | 三条防抖规则、能力矩阵、退避、8 条指令 + 口语变体 + 未知输入 + L4 子集 | 13 |
| `test_timeline.py` | 句样本/accent、样本时钟、**音频未到动作不动**、**欠载不失步**、`now` 路径 | 8 |
| `test_vision.py` | 跟踪 ID 稳定/漏检保持、5 人认对、12 陌生人零误认、margin 拦截歧义、闭环跟随 ±15% 与 ≤350ms | 10 |
| `test_loopback.py` | 整链预算四项全过、事件顺序、产物落盘（WAV/JSONL/报告）、4 种畸形、3 种故障、记忆容量与隐私删除 | 18 |
| `test_v31_alignment.py` | **基线守卫**：废弃字段零命中（扫描百余文件）、桌型预设只允许分类+限速、本地指令前置条件为 v3.1 版、ToF 只认 `tof_min_mm`/`tof_ref_mm` 且 255 语义固定 | 10 |

---

## 7. 已验证 / 未验证（诚实清单）

### 已验证（可复现，有断言）

- [x] 一句话 → filler（320ms）→ ASR final → LLM 流式 → say 闭合 → TTS 首样本 → 动作脚本，全链无人工干预
- [x] A 段 P95 ≤600ms、B 段 P95 ≤3000ms（`verify --n 50`）
- [x] 同拍偏差 ≤40ms（实测 20ms，一个 20ms tick）
- [x] 眼睛到位早于头部 100~800ms（静态校验 0 违规）
- [x] 5 级契约容错：4 种真实畸形都能救回话来，任意垃圾输入不抛异常
- [x] 五级降级：L0↔L1↔L2↔L3 全部转换 + 去抖 + 4xx 不降级
- [x] 8 条本地指令关键词回退（含口语变体）
- [x] 视觉：检出/跟踪/认人/属性管线、闭环跟随稳态 ≤15%、反应 ≤350ms、陌生人零误认
- [x] 产物：`events.jsonl` / `motion.json` / `filler.wav` / `tts.wav` / `report.md`

### 未验证（v0.1 明确不做，别当成已通过）

- [ ] **真机延迟**：现在的 A/B 来自 fake_cloud 的 (p50,p95) 模型，证明的是"预算自洽"，不是真机性能。真数字要等 HIL（M3a）。
- [ ] **真视觉**：`YuNetOnnxDetector` / `MobileFaceNetEmbedder` 只是入口桩，会抛出带指引的异常。认人准确率/误认率**没有测过**——合成 embedding 只能验证"阈值 + margin"这段逻辑。
- [ ] **真音频**：占位音是正弦，不是人声；filler 与 TTS"同源"这一条**完全没验证**（需要真 TTS 音色 + ABX 盲听）。
- [ ] **真云**：`CloudProvider` 的真 adapter 未接线（超时分类已就绪）。
- [ ] **真 UART**：0x01/0x02/0x04 帧编码未实现，`FakeMCU` 是内存对象；`t_ref` 字段仍是 RFC R-1 待嵌入式确认。

---

## 8. 与设计文档的已知差异

| 项 | 文档 | v0.1 实现 | 原因 |
|---|---|---|---|
| 校验库 | pydantic v2 | 手写 `sanitize/validate` | Pi 上少一个依赖；行为等价，`additionalProperties:false` 的语义用显式白名单实现 |
| 并发模型 | asyncio | 同步 + 虚拟时钟 | 无硬件阶段先保证契约与逻辑正确；`CloudClient` 接口形状不变，接真云时改 async 不影响上层 |
| 视觉 | YuNet/MobileFaceNet | 合成 detector/embedder | 无 onnxruntime 与模型文件；真实入口已留桩并报明确错误 |
| 音频 | 云端 TTS 24k PCM | 正弦占位 | 无硬件；`FillerBank` / `TtsClient` 接口不变 |
| MCU | UART 3Mbps 帧 | 内存对象 | 等嵌入式 E9；帧格式已在 `contracts/` 冻结 |

**这些差异都收敛在 4 个 adapter 里**（`vision/detect`、`vision/recognize`、`audio/pcm`、`mcu/fake_mcu`），换真件不改业务代码——这是 v0.1 唯一重要的架构目标。

---

## 9. 下一步（M3a 清单）

1. 接真云（ASR/LLM/TTS），把 `LatencyModel` 换成实测；跑 `verify --n 200` 出真 P50/P95。
2. 换真 `FillerBank`（云端同音色预合成 8 条），做 ABX 盲听 + F0/MFCC 客观比对。
3. 接 UART 帧编码，与嵌入式联调 `t_ref`（RFC R-1）与 filler 淡出（RFC R-2）。
4. 接 YuNet/MobileFaceNet，用真实底库重标阈值（FAR=5%）与 `faces_reg_v1`。
5. 把 `test_loopback` 的四项预算断言搬进 HIL 回归脚本。

---

版本 v0.1 / 2026-12-16。设计依据：`perception-design.md` v1.0（M0 冻结）。
