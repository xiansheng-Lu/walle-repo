"""v0.1 数据结构与枚举白名单（对齐 perception-design.md §4/§5/§10 与 contracts/）。"""

from __future__ import annotations

from dataclasses import dataclass, field, asdict
from typing import Literal

# ---------------------------------------------------------------------------
# 白名单（与 model_output_v1.schema.json 一致）
# ---------------------------------------------------------------------------

EMOTIONS = (
    "idle", "alert", "listen", "think", "happy", "shy",
    "confused", "sad", "recognize", "walk", "edge_warn", "offline",
)
#: 模型可输出的 gesture（8 条）
GESTURES = ("none", "wave", "nod", "shake", "look_away", "shrug", "lean_in",
            "grab_attempt", "settle")
#: 内部模板，模型不可输出（本地指令 C4 用）
GESTURES_INTERNAL = ("wave3",)
MOVES = ("none", "forward", "back", "turn_left", "turn_right", "spin", "approach_edge")
GAZES = ("user_face", "away", "down", "camera", "none")

#: 非法值 → 最近的安全动作（perception-design.md §4.3）
EMOTION_FALLBACK = {
    "neutral": "idle", "calm": "idle", "normal": "idle", "": "idle",
    "excited": "happy", "laugh": "happy", "love": "happy",
    "angry": "idle", "annoyed": "idle", "sarcastic": "idle",
    "surprised": "alert", "shock": "alert",
    "sorry": "sad", "worried": "sad",
}
GESTURE_FALLBACK = {
    "wave_hand": "wave", "hand_wave": "wave", "bow": "nod", "nod_head": "nod",
}
MOVE_FALLBACK = {
    "forward_slow": "forward", "advance": "forward",
    "spin_360": "spin", "rotate": "spin",
}

# ---------------------------------------------------------------------------
# 关节表（架构附录 A，I1）
# ---------------------------------------------------------------------------

JOINT_TABLE: dict[str, dict] = {
    "J1": {"name": "neck_yaw", "min": -77.0, "max": 77.0, "vmax": 120.0, "home": 0.0, "unit": "deg"},
    "J2": {"name": "neck_pitch", "min": -17.0, "max": 27.0, "vmax": 90.0, "home": 0.0, "unit": "deg"},
    "J3": {"name": "eye_l_pitch", "min": -13.0, "max": 13.0, "vmax": 300.0, "home": 0.0, "unit": "deg"},
    "J4": {"name": "eye_r_pitch", "min": -13.0, "max": 13.0, "vmax": 300.0, "home": 0.0, "unit": "deg"},
    "J5": {"name": "shoulder_l", "min": 2.0, "max": 88.0, "vmax": 150.0, "home": 2.0, "unit": "deg"},
    "J6": {"name": "shoulder_r", "min": 2.0, "max": 88.0, "vmax": 150.0, "home": 2.0, "unit": "deg"},
    "J7": {"name": "grip_l", "min": 1.0, "max": 19.0, "vmax": 100.0, "home": 19.0, "unit": "mm"},
    "J8": {"name": "grip_r", "min": 1.0, "max": 19.0, "vmax": 100.0, "home": 19.0, "unit": "mm"},
}
HOME = {j: t["home"] for j, t in JOINT_TABLE.items()}
EYES = ("J3", "J4")
HEAD = ("J1", "J2")
ARMS = ("J5", "J6")
GRIPS = ("J7", "J8")

SAMPLE_RATE = 24000          # TTS 下行（架构 0x02）
SAMPLE_RATE_UP = 16000       # 麦克风上行（架构 0x12）
BLOCK_MS = 20                # 下行音频块（I2 v1.2 / RFC-02：20ms = 960B，40ms 超帧长上限）
LOOK_AHEAD_MS = 100          # 眼睛先行（架构 §8.3，改动要过 RFC）

#: 托盘音效（filler），必须与 TTS 同源（perception-design.md §3.4）
FILLERS = {
    "F1": {"text": "嗯……", "ms": 320},
    "F2": {"text": "嗯？", "ms": 160},
    "F3": {"text": "哦！", "ms": 180},
    "F4": {"text": "呃……", "ms": 260},
    "F5": {"text": "嗯嗯", "ms": 200},
    "F6": {"text": "啊……", "ms": 200},
    "F7": {"text": "唔……", "ms": 280},
    "F8": {"text": "嘿", "ms": 140},
}

#: 预合成固定话术（降级/兜底用，perception-design.md §7.4）
FALLBACK_LINES = {
    "S1": "我有点晕，先陪你玩会儿。",
    "S2": "网络好像断了。",
    "S3": "我没听清，你再说一次？",
    "S4": "我还没想好。",
    "S5": "这个我还不会。",
    "S6": "等一下下。",
    "S7": "我在呢。",
    "S8": "我记住了。",
    "S9": "我有点饿了。",
    "S10": "这桌子我看不清，先不走了。",
    "S11": "要小心，快到边上了。",
    "S12": "我先歇一会儿。",
}


# ---------------------------------------------------------------------------
# 契约数据结构
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class ModelOutput:
    """LLM 输出。**没有**任何关节字段（架构 A9 安全边界）。"""

    v: int
    say: str
    emotion: str
    intensity: float = 0.6
    gaze: str = "user_face"
    gesture: str = "settle"
    move: str = "none"
    memory_write: dict | None = None

    def to_dict(self) -> dict:
        d = asdict(self)
        if d["memory_write"] is None:
            d.pop("memory_write")
        return d


@dataclass(frozen=True)
class ParseResult:
    """解析结果。level 用于统计 parse_fallback_L{n} 比例。"""

    output: ModelOutput
    level: str                    # L1..L5 | fallback
    notes: tuple[str, ...] = ()
    raw_len: int = 0


@dataclass(frozen=True)
class Seg:
    joint: str
    to: float
    t_start: int
    dur: int
    easing: str = "scurve"
    gain: float = 1.0


@dataclass(frozen=True)
class MotionScript:
    v: int
    script_id: str
    t_ref: str                    # "now" | "audio_start"
    priority: int
    segments: tuple[Seg, ...]
    source: str = ""
    transition_ms: int = 80

    def duration_ms(self) -> int:
        return max((s.t_start + s.dur for s in self.segments), default=0)

    def to_dict(self) -> dict:
        return {
            "v": self.v,
            "script_id": self.script_id,
            "t_ref": self.t_ref,
            "priority": self.priority,
            "source": self.source,
            "transition_ms": self.transition_ms,
            "segments": [
                {"joint": s.joint, "to": round(s.to, 3), "t_start": s.t_start,
                 "dur": s.dur, "easing": s.easing}
                for s in self.segments
            ],
        }


@dataclass(frozen=True)
class FaceAttrs:
    glasses: bool | None = None
    cloth: str | None = None


@dataclass(frozen=True)
class Face:
    track_id: int
    bbox: tuple[float, float, float, float]
    score: float
    identity: str | None = None
    sim: float = 0.0
    status: str = "unknown"          # known | stranger | unknown
    attrs: FaceAttrs = field(default_factory=FaceAttrs)
    registrable: bool = False


@dataclass(frozen=True)
class VisionResult:
    v: int
    ts_mono_us: int
    frame_id: int
    n_faces: int
    faces: tuple[Face, ...] = ()
    latency_ms: int = 0
    gaze_ok: bool = True

    #: 给 LLM 的视觉上下文（≤40 字）
    def context(self) -> str:
        if not self.n_faces:
            return "没看到人"
        known = [f.identity for f in self.faces if f.identity]
        parts = [f"{self.n_faces} 人"]
        if known:
            parts.append("、".join(known))
        else:
            parts.append("都不认识")
        for f in self.faces:
            if f.attrs.glasses or f.attrs.cloth:
                tags = []
                if f.attrs.glasses:
                    tags.append("戴眼镜")
                if f.attrs.cloth:
                    tags.append(f"{f.attrs.cloth}衣服")
                parts.append("/".join(tags))
                break
        s = "；".join(parts)
        return s[:40]


@dataclass(frozen=True)
class AsrEvent:
    kind: str                    # partial | final | eos_flush | error
    text: str = ""
    ts_us: int = 0


@dataclass(frozen=True)
class LlmDelta:
    kind: str                    # first_token | token | say_closed | done | error
    text: str = ""
    ts_us: int = 0


@dataclass(frozen=True)
class Voice:
    voice_id: str = "walle-v1"
    pitch_semitones: int = 5
    rate: float = 0.95
