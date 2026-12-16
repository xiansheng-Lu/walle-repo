"""瓦力感知/交互层的关键数据结构与接口契约（v1，M0 冻结）。

设计约束：
  1. 真件与假件实现同一 Protocol，切换只靠环境变量（WALLE_CAM / WALLE_CLOUD / WALLE_MCU）。
  2. ModelOutput 中不存在任何关节角度字段；模型只能输出枚举，编译器才碰关节（架构 A9）。
  3. 只依赖 Python 标准库，Pi 上零额外依赖即可 import。

对应文档：perception-design.md §4 / §5 / §10
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import AsyncIterator, Literal, Protocol

# ---------------------------------------------------------------------------
# 枚举白名单（与 action_dict_v1.json / model_output_v1.schema.json 保持一致）
# ---------------------------------------------------------------------------

Emotion = Literal[
    "idle", "alert", "listen", "think", "happy", "shy",
    "confused", "sad", "recognize", "walk", "edge_warn", "offline",
]
Gesture = Literal[
    "none", "wave", "wave3", "nod", "shake", "look_away",
    "shrug", "lean_in", "grab_attempt", "settle",
]
#: 模型可输出的 gesture 白名单（8 条）。`wave3` 是内部模板，只由本地指令 C4 触发，
#: 不出现在 model_output_v1.schema.json 的 enum 里——模型碰不到它。
Move = Literal[
    "none", "forward", "back", "turn_left", "turn_right", "spin", "approach_edge",
]
Gaze = Literal["user_face", "away", "down", "camera", "none"]
Joint = Literal["J1", "J2", "J3", "J4", "J5", "J6", "J7", "J8", "M1", "M2"]
DegradeLevel = Literal["L0", "L1", "L2", "L3", "L4"]

#: 非法 emotion → 安全映射（perception-design.md §4.3）
EMOTION_FALLBACK: dict[str, Emotion] = {
    "neutral": "idle", "calm": "idle", "normal": "idle", "": "idle",
    "excited": "happy", "laugh": "happy", "love": "happy",
    "angry": "idle", "annoyed": "idle", "sarcastic": "idle",
    "surprised": "alert", "shock": "alert",
    "sorry": "sad", "worried": "sad",
}
GESTURE_FALLBACK: dict[str, Gesture] = {
    "wave_hand": "wave", "hand_wave": "wave", "bow": "nod", "nod_head": "nod",
}
MOVE_FALLBACK: dict[str, Move] = {
    "forward_slow": "forward", "advance": "forward", "spin_360": "spin", "rotate": "spin",
}

# ---------------------------------------------------------------------------
# 模型输出契约（LLM → Pi）
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class ModelOutput:
    """LLM 的结构化输出。字段顺序即 prompt 要求的输出顺序：say 必须最先闭合。"""

    v: int
    say: str
    emotion: Emotion
    intensity: float = 0.6
    gaze: Gaze = "user_face"
    gesture: Gesture = "settle"
    move: Move = "none"
    memory_write: dict[str, str] | None = None

    def __post_init__(self) -> None:
        if not (0.1 <= self.intensity <= 1.0):
            raise ValueError("intensity 必须已 clamp 到 [0.1, 1.0]（0 会让动作完全不动）")


@dataclass(frozen=True)
class ParseResult:
    """契约解析结果：带上走到的容错级别，用于统计 parse_fallback_L{n} 比例。"""

    output: ModelOutput
    level: Literal["L1", "L2", "L3", "L4", "L5", "fallback"]
    raw_len: int
    note: str = ""


# ---------------------------------------------------------------------------
# 动作脚本（Pi → MCU，0x01）
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class Seg:
    joint: Joint
    to: float          # deg(J1~J6) / mm(J7,J8) / m·s⁻¹(M1,M2)
    t_start: int       # ms，相对 t_ref，非负
    dur: int           # ms，>= |Δ|/vmax
    easing: str = "scurve"
    gain: float = 1.0


@dataclass(frozen=True)
class MotionScript:
    v: int
    script_id: str
    t_ref: Literal["now", "audio_start"]
    priority: int
    segments: list[Seg]
    source: str = ""
    pose_from: dict[str, float] | None = None
    transition_ms: int = 80

    def duration_ms(self) -> int:
        return max((s.t_start + s.dur for s in self.segments), default=0)


# ---------------------------------------------------------------------------
# 视觉结果（vision → core）
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class FaceAttrs:
    glasses: bool | None = None
    cloth: str | None = None


@dataclass(frozen=True)
class Face:
    track_id: int
    bbox: tuple[float, float, float, float]     # 归一化 x, y, w, h
    score: float
    landmarks: list[tuple[float, float]] = field(default_factory=list)
    identity: str | None = None
    sim: float = 0.0
    status: Literal["known", "stranger", "unknown"] = "unknown"
    attrs: FaceAttrs = field(default_factory=FaceAttrs)
    registrable: bool = False


@dataclass(frozen=True)
class VisionResult:
    v: int
    ts_mono_us: int          # 采集时刻，不是处理完成时刻
    frame_id: int
    n_faces: int
    faces: list[Face]
    latency_ms: int = 0
    gaze_ok: bool = True


# ---------------------------------------------------------------------------
# 云端接口（真云 / fake_cloud 共用）
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class AsrEvent:
    kind: Literal["partial", "final", "error", "eos_flush"]
    text: str = ""
    ts_mono_us: int = 0
    detail: dict | None = None


@dataclass(frozen=True)
class LlmDelta:
    kind: Literal["first_token", "token", "say_closed", "done", "error"]
    text: str = ""
    ts_mono_us: int = 0
    detail: dict | None = None


@dataclass(frozen=True)
class Voice:
    voice_id: str
    pitch_semitones: int = 5      # 瓦力音色：+4~6 半音（C4）
    rate: float = 0.95
    style: str = ""


class AsrClient(Protocol):
    def stream(self, pcm: AsyncIterator[bytes], lang: str = "zh-CN") -> AsyncIterator[AsrEvent]: ...


class LlmClient(Protocol):
    def chat(
        self,
        messages: list[dict],
        schema: dict,
        timeout_first_token: float = 1.8,
        timeout_total: float = 8.0,
    ) -> AsyncIterator[LlmDelta]: ...


class TtsClient(Protocol):
    def synth(self, text: str, voice: Voice) -> AsyncIterator[bytes]:
        """返回 24kHz / 16bit / mono PCM 块（20ms = 960 字节，I2 v1.2 / RFC-02）。"""
        ...


class CloudProvider(Protocol):
    asr: AsrClient
    llm: LlmClient
    tts: TtsClient

    def health(self) -> bool:
        """便宜探测：TTS 合成 1 个字 + HTTP HEAD。禁止用 LLM 探测（烧预算）。"""
        ...


# ---------------------------------------------------------------------------
# 设备接口（真 MCU / fake_mcu 共用）
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class RobotState:
    ts_mono_us: int
    joints: dict[str, float]
    current_ma: dict[str, float]
    battery_pct: float
    # ToF 状态只用这两个量（I2 v1.2）：最小有效斜距与 r_ref，255 = 全无效 / 未学习
    tof_min_mm: int
    tof_ref_mm: int
    ir_mask: int                              # 5 路 TCRT，bit0..bit4
    table_preset: str
    fault_code: int
    charger: bool


class CameraSource(Protocol):
    def open(self) -> dict: ...              # {"w":640,"h":480,"fps":15,"hfov_deg":102}
    def read(self) -> tuple[int, object] | None: ...   # (pts_us, BGR ndarray|None)
    def close(self) -> None: ...


class RobotLink(Protocol):
    def send_script(self, script: MotionScript) -> None: ...
    def send_audio(self, pcm: bytes) -> None: ...
    def send_led(self, mode: str, bri: float, **kw) -> None: ...
    def send_sfx(self, sfx_id: str, act: Literal["play", "fade_out"] = "play") -> None: ...
    def state(self) -> RobotState: ...


# ---------------------------------------------------------------------------
# 降级与健康
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class DegradeState:
    level: DegradeLevel
    since_ts_mono_us: int
    reason: str
    probes_ok: int = 0      # L2→L0 需要连续 3 次


@dataclass(frozen=True)
class TimelineCtx:
    """动作与音频共用的时间轴上下文。"""

    t_audio0_us: int | None      # TTS 首样本播放时刻；None 表示本轮无语音（纯动作）
    samples_played: int          # 已播放样本数，动作时基按它推进（欠载不失步）
    sentence_samples: list[int]  # 每句的样本数，用于算句内 accent 时刻
