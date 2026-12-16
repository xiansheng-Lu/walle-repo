"""输出契约解析：5 级容错 + 校验 + 清洗（perception-design.md §4.2）。

设计要点：
  * L1~L5 每一级都必须在**真实故障形态**上成立，且不抛异常；
  * 任何情况下 `say` 都要有话说（FR-36：静默 ≤3s）；
  * 模型输出里不存在关节字段，schema 之外的东西全部丢弃（架构 A9）。
"""

from __future__ import annotations

import json
import re

from .contracts import (
    EMOTIONS, EMOTION_FALLBACK, GESTURES, GESTURE_FALLBACK, GAZES,
    MOVES, MOVE_FALLBACK, ModelOutput, ParseResult,
)

MAX_CHARS = 30
MAX_SENTENCES = 2
BLACKLIST = (
    "作为一个ai", "很高兴为您服务", "抱歉，我无法", "我可以帮您",
    "请问还有什么", "作为ai", "我是一个语言模型",
)
FALLBACK_SAY = "我有点晕，先陪你玩会儿。"

_FENCE = re.compile(r"```(?:json|JSON)?\s*(.*?)```", re.S)
_SAY = re.compile(r'"say"\s*:\s*"((?:[^"\\]|\\.)*)"')
_UNESC = {"\\n": "\n", '\\"': '"', "\\\\": "\\", "\\t": " "}


# ---------------------------------------------------------------------------
# 工具
# ---------------------------------------------------------------------------


def _balanced_object(text: str) -> str | None:
    """从首个 `{` 起做括号配平，返回完整对象；不完整返回 None。"""
    start = text.find("{")
    if start < 0:
        return None
    depth = 0
    in_str = False
    esc = False
    for i in range(start, len(text)):
        ch = text[i]
        if in_str:
            if esc:
                esc = False
            elif ch == "\\":
                esc = True
            elif ch == '"':
                in_str = False
            continue
        if ch == '"':
            in_str = True
        elif ch == "{":
            depth += 1
        elif ch == "}":
            depth -= 1
            if depth == 0:
                return text[start:i + 1]
    return None


def _fix_common(text: str) -> str:
    """修常见病：中文引号、单引号、尾逗号、True/False/None。"""
    t = text
    t = t.replace("“", '"').replace("”", '"').replace("‘", "'").replace("’", "'")
    t = re.sub(r"'([^']*)'(\s*:)", '"\\1"\\2', t)          # 单引号 key
    t = re.sub(r":\s*'([^']*)'", ': "\\1"', t)             # 单引号 value
    t = re.sub(r"(?<![\w\"])True(?![\w\"])", "true", t)
    t = re.sub(r"(?<![\w\"])False(?![\w\"])", "false", t)
    t = re.sub(r"(?<![\w\"])None(?![\w\"])", "null", t)
    t = re.sub(r",\s*([}\]])", r"\1", t)                   # 尾逗号
    return t


def _unescape(s: str) -> str:
    for k, v in _UNESC.items():
        s = s.replace(k, v)
    return s


def _strip_markdown(s: str) -> str:
    s = re.sub(r"[*_`#>\[\]]", "", s)
    s = re.sub(r"^\s*[-+•]\s*", "", s, flags=re.M)
    s = re.sub(r"^\s*\d+[.、)]\s*", "", s, flags=re.M)
    return s.strip()


def split_sentences(text: str) -> list[str]:
    parts = re.findall(r"[^。！？!?；;\n]+[。！？!?；;]?", text)
    return [p for p in (x.strip() for x in parts) if p]


def sanitize_say(text: str, *, max_chars: int = MAX_CHARS,
                 max_sentences: int = MAX_SENTENCES) -> tuple[str, list[str]]:
    """截到 N 字 / M 句，剥 Markdown，命中黑名单返回空串。"""
    notes: list[str] = []
    s = _unescape(str(text or "")).strip()
    s2 = _strip_markdown(s)
    if s2 != s:
        notes.append("strip_markdown")
    s = s2
    s = re.sub(r"\s+", " ", s)
    if any(b in s.lower() for b in BLACKLIST):
        notes.append("blacklist")
        return "", notes
    sents = split_sentences(s)
    if len(sents) > max_sentences:
        sents = sents[:max_sentences]
        notes.append("truncate_sentences")
    s = "".join(sents)
    if len(s) > max_chars:
        s = s[:max_chars]
        notes.append("truncate_chars")
    return s.strip(), notes


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


def _enum(value, allowed: tuple[str, ...], fallback_map: dict, default: str,
          notes: list[str], field: str) -> str:
    v = str(value or "").strip().lower()
    if v in allowed:
        return v
    if v in fallback_map:
        notes.append(f"map_{field}:{v}->{fallback_map[v]}")
        return fallback_map[v]
    if v:
        notes.append(f"bad_{field}:{v}->{default}")
    return default


def _memory(obj, notes: list[str]) -> dict | None:
    if not isinstance(obj, dict):
        return None
    name = str(obj.get("name") or "").strip()[:8]
    note = str(obj.get("note") or "").strip()[:20]
    blob = name + note
    if re.search(r"\d{11,}", blob) or any(k in blob for k in ("身份证", "电话", "住址", "银行卡")):
        notes.append("memory_pii_dropped")
        return None
    if not name:
        return None
    return {"name": name, "note": note}


# ---------------------------------------------------------------------------
# 主入口
# ---------------------------------------------------------------------------


def _build(obj: dict, notes: list[str], level: str, raw_len: int) -> ParseResult:
    say, sn = sanitize_say(obj.get("say", ""))
    notes += sn
    forced = False
    if not say:
        notes.append("say_empty->fallback")
        say = FALLBACK_SAY
        forced = True
    emo_default = "confused" if forced else "idle"

    emotion = _enum(obj.get("emotion"), EMOTIONS, EMOTION_FALLBACK, emo_default, notes, "emotion")
    if forced:
        # 没话可说时统一给"疑惑"：这是产品 §5.5 的兜底语义
        emotion = "confused"
    gaze = _enum(obj.get("gaze", "user_face"), GAZES, {}, "user_face", notes, "gaze")
    gesture = _enum(obj.get("gesture", "settle"), GESTURES, GESTURE_FALLBACK, "settle", notes, "gesture")
    if str(obj.get("gesture", "")).lower() in ("wave3",):
        notes.append("internal_gesture_rejected:wave3->wave")
        gesture = "wave"
    move = _enum(obj.get("move", "none"), MOVES, MOVE_FALLBACK, "none", notes, "move")

    try:
        intensity = float(obj.get("intensity", 0.6))
    except (TypeError, ValueError):
        intensity = 0.6
        notes.append("intensity_not_number")
    if intensity != _clamp(intensity, 0.1, 1.0):
        notes.append(f"intensity_clamped:{intensity}")
    intensity = _clamp(intensity, 0.1, 1.0)

    out = ModelOutput(
        v=1, say=say, emotion=emotion, intensity=round(intensity, 3),
        gaze=gaze, gesture=gesture, move=move,
        memory_write=_memory(obj.get("memory_write"), notes),
    )
    return ParseResult(output=out, level=level, notes=tuple(notes), raw_len=raw_len)


def parse(raw: str) -> ParseResult:
    """5 级容错解析。任何输入都不抛异常。"""
    raw = raw if isinstance(raw, str) else str(raw or "")
    notes: list[str] = []
    stripped = raw.strip()
    if not stripped:
        notes.append("empty_input")
        return _build({"say": "", "emotion": "confused"}, notes, "fallback", 0)

    # L1 直接解析
    try:
        obj = json.loads(stripped)
        if isinstance(obj, dict):
            return _build(obj, notes, "L1", len(raw))
        notes.append("L1_not_object")
    except Exception:
        pass

    # L2 剥围栏 / 截取平衡括号
    candidate = None
    m = _FENCE.search(stripped)
    if m:
        candidate = m.group(1).strip()
        notes.append("strip_fence")
    else:
        candidate = _balanced_object(stripped)
        if candidate:
            notes.append("extract_balanced")
    if candidate:
        try:
            obj = json.loads(candidate)
            if isinstance(obj, dict):
                return _build(obj, notes, "L2", len(raw))
        except Exception:
            pass

    # L3 修常见病
    for src in filter(None, (candidate, stripped)):
        fixed = _fix_common(src)
        if fixed != src:
            try:
                obj = json.loads(fixed)
                if isinstance(obj, dict):
                    notes.append("fix_common")
                    return _build(obj, notes, "L3", len(raw))
            except Exception:
                pass

    # L4 截断：say 已闭合，其余丢弃（最常见的真实故障）
    m = _SAY.search(stripped) or _SAY.search(_fix_common(stripped))
    if m:
        notes.append("partial_json:say_only")
        obj = {"say": m.group(1), "emotion": "neutral"}
        return _build(obj, notes, "L4", len(raw))

    # L5 整段文本当 say
    text_only = _strip_markdown(stripped)
    if text_only:
        notes.append("plain_text_as_say")
        return _build({"say": text_only, "emotion": "confused"}, notes, "L5", len(raw))

    notes.append("unparseable")
    return _build({"say": "", "emotion": "confused"}, notes, "fallback", len(raw))


class StreamingSayExtractor:
    """从流式 token 里一见到 `say` 闭合引号就返回，用于 TTS 提前起播（§3.5 刀 2）。"""

    def __init__(self) -> None:
        self.buf = ""
        self.say: str | None = None
        self._closed = False

    def feed(self, delta: str) -> str | None:
        self.buf += delta
        if self._closed or '"say"' not in self.buf:
            return None
        m = _SAY.search(self.buf)
        if not m:
            return None
        self.say = m.group(1)
        self._closed = True
        return self.say
