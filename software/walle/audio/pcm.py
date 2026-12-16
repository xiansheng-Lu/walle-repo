"""PCM 占位音生成（无音频硬件也能跑通"出声"链路）。

诚实说明：这里生成的是**正弦占位音**，只用来验证时序与文件产出；
真机上 filler 由云端同一音色预合成（perception-design.md §3.4），代码里换 `FillerBank` 即可。
"""

from __future__ import annotations

import math
import wave
from pathlib import Path

from ..contracts import FILLERS, SAMPLE_RATE


def tone_pcm(ms: float, freq: float, *, amp: float = 0.25,
             sr: int = SAMPLE_RATE, fade_ms: float = 20.0) -> bytes:
    """带 20ms 淡入淡出的正弦（fade 是为了不产生"咔"，同 §3.4.3 的要求）。"""
    n = int(sr * ms / 1000)
    fade = max(1, int(sr * fade_ms / 1000))
    out = bytearray()
    for i in range(n):
        env = 1.0
        if i < fade:
            env = i / fade
        elif i > n - fade:
            env = max(0.0, (n - i) / fade)
        v = int(32767 * amp * env * math.sin(2 * math.pi * freq * i / sr))
        out += int(v).to_bytes(2, "little", signed=True)
    return bytes(out)


#: 每条 filler 的音高不同，便于在日志/听感上区分（真机是同源人声）
FILLER_FREQ = {"F1": 180, "F2": 260, "F3": 320, "F4": 200,
               "F5": 240, "F6": 300, "F7": 160, "F8": 360}


class FillerBank:
    """本地 filler 音效（MCU flash 副本的替身）。"""

    def __init__(self, sr: int = SAMPLE_RATE) -> None:
        self.sr = sr
        self._cache: dict[str, bytes] = {}

    def get(self, fid: str) -> bytes:
        if fid not in self._cache:
            ms = FILLERS[fid]["ms"]
            self._cache[fid] = tone_pcm(ms, FILLER_FREQ.get(fid, 220), amp=0.22, sr=self.sr)
        return self._cache[fid]

    def duration_ms(self, fid: str) -> int:
        return int(FILLERS[fid]["ms"])

    def total_bytes(self) -> int:
        return sum(len(self.get(k)) for k in FILLERS)


def speech_placeholder_pcm(text: str, *, sr: int = SAMPLE_RATE,
                           ms_per_char: float = 85.0) -> bytes:
    """TTS 占位：按字数生成一串短音（真机换成云端 TTS 的 24k PCM）。"""
    out = bytearray()
    for ch in text:
        if ch.strip():
            base = 220 + (ord(ch) % 12) * 18
            out += tone_pcm(ms_per_char, base, amp=0.18, sr=sr, fade_ms=12)
    return bytes(out)


def write_wav(path: str | Path, pcm: bytes, *, sr: int = SAMPLE_RATE) -> Path:
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    with wave.open(str(p), "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(sr)
        w.writeframes(pcm)
    return p
