"""fake_cloud：可控时延 + 可控故障的云端替身（perception-design.md §8.3）。

三种能力：
  * synth：按脚本生成回答与时延（默认，用于 CI 与演示）；
  * 故障注入：timeout / 5xx / malformed(L2~L5) / truncate / half_dead；
  * 时延按 (p50,p95) 对数正态采样，seed 固定 → 完全可复现。
"""

from __future__ import annotations

import json
import math
import random

from ..audio.pcm import speech_placeholder_pcm
from ..contracts import AsrEvent, LlmDelta, Voice
from .base import CloudError

#: 不同 p95/p50 比的采样（σ = ln(p95/p50)/1.645）
SIGMA_K = 1.0 / 1.645


class LatencyModel:
    def __init__(self, p50: float, p95: float, seed: int = 7, jitter: bool = True) -> None:
        self.p50, self.p95 = float(p50), float(p95)
        self.jitter = jitter
        self.rng = random.Random(seed)

    def sample(self) -> float:
        if not self.jitter or self.p50 <= 0:
            return self.p50
        sigma = math.log(self.p95 / self.p50) * SIGMA_K
        return min(self.p95 * 3, self.rng.lognormvariate(math.log(self.p50), sigma))


DEFAULT_PROFILE = {
    "asr_final": (200, 400),
    "llm_first": (600, 1200),
    "llm_token": (25, 45),
    "tts_first": (350, 700),
    "tts_block": (20, 40),
}

#: 真正会出现的畸形输出（不是想象的）
MALFORMED = {
    "fence": '```json\n{"v":1,"say":"你回来啦。我一直在等你。","emotion":"recognize","intensity":0.9,"gaze":"user_face","gesture":"wave","move":"none"}\n```',
    "trailing_comma": '{"v":1,"say":"好呀。","emotion":"happy","intensity":0.7,}',
    "truncate": '{"v":1,"say":"你回来啦。","emotion":"happy","inten',
    "plain": "你回来啦。我一直在等你。",
    "chinese_quote": '{“v”:1,“say”:“嗯嗯。”,“emotion”:“happy”}',
}

#: 人设护栏内的短句库（≤30 字、≤2 句、第一人称、带视觉引用）
REPLY_BANK = [
    ("你回来啦。", "recognize", "wave", 0.9),
    ("我在呢。你看起来有点累。", "listen", "lean_in", 0.6),
    ("蓝色……我喜欢那个颜色。", "happy", "nod", 0.8),
    ("我不知道。不过我可以陪你想想。", "think", "nod", 0.5),
    ("嗯？你再说一次。", "confused", "shake", 0.6),
    ("这个我还不会。", "shy", "look_away", 0.5),
    ("桌上有点亮，我看得清你。", "think", "nod", 0.5),
    ("我记住了，你叫小林。", "recognize", "wave", 0.9),
    ("我有点饿了。", "sad", "settle", 0.4),
    ("嘿，今天怎么样？", "happy", "wave", 0.8),
]


class FakeAsr:
    def __init__(self, parent: "FakeCloud") -> None:
        self.c = parent

    def transcribe(self, pcm: bytes = b"", *, text: str | None = None) -> list[tuple[float, AsrEvent]]:
        c = self.c
        if c.fault == "timeout_asr":
            raise CloudError("timeout", "asr")
        if c.fault == "http_500_asr":
            raise CloudError("5xx", "asr")
        delay = c.lat["asr_final"].sample()
        return [(0.0, AsrEvent("eos_flush", "", 0)),
                (delay, AsrEvent("final", text or c.default_text, 0))]


class FakeLlm:
    def __init__(self, parent: "FakeCloud") -> None:
        self.c = parent

    def chat(self, messages: list[dict], *, schema: dict | None = None,
             say: str | None = None) -> list[tuple[float, LlmDelta]]:
        c = self.c
        c.last_user_text = " ".join(m.get("content", "") for m in messages
                                    if m.get("role") == "user")
        if c.fault == "timeout_llm":
            raise CloudError("timeout", "llm")
        if c.fault == "http_500_llm":
            raise CloudError("5xx", "llm")
        if c.fault == "bad_request":
            raise CloudError("4xx", "llm")          # 不计入降级

        if c.malformed in MALFORMED and c.malformed != "truncate":
            first = c.lat["llm_first"].sample()
            return [(first, LlmDelta("token", MALFORMED[c.malformed], 0)),
                    (0.0, LlmDelta("done", "", 0))]

        say_text, emo, gesture, inten = say if isinstance(say, tuple) else c.pick_reply(c.last_user_text)
        # 字段顺序：say 必须最先闭合（§3.5 刀 2）
        payload = (f'{{"v":1,"say":"{say_text}","emotion":"{emo}",'
                   f'"intensity":{inten},"gaze":"user_face","gesture":"{gesture}",'
                   f'"move":"none"}}')
        if c.malformed == "truncate":
            payload = payload[:payload.index('"emotion"') + 14]

        # 切成小片，保证 say 的闭合引号单独一片 → 能测"提前闭合"
        close_at = payload.index('",', payload.index('"say"')) + 1
        pieces = [payload[:close_at], payload[close_at:close_at + 40], payload[close_at + 40:]]
        pieces = [p for p in pieces if p]

        out = [(c.lat["llm_first"].sample(), LlmDelta("first_token", pieces[0], 0))]
        for p in pieces[1:]:
            out.append((c.lat["llm_token"].sample(), LlmDelta("token", p, 0)))
        out.append((0.0, LlmDelta("done", "", 0)))
        return out


class FakeTts:
    def __init__(self, parent: "FakeCloud") -> None:
        self.c = parent

    def synth(self, text: str, voice: Voice | None = None) -> list[tuple[float, bytes]]:
        c = self.c
        if c.fault == "timeout_tts":
            raise CloudError("timeout", "tts")
        pcm = speech_placeholder_pcm(text)
        block = 960                                # 20ms @24k/16bit（RFC-02：40ms 会超 1024B 帧上限）
        blocks = [pcm[i:i + block] for i in range(0, len(pcm), block)] or [b""]
        out = [(c.lat["tts_first"].sample(), blocks[0])]
        for b in blocks[1:]:
            out.append((c.lat["tts_block"].sample(), b))
        return out


class FakeCloud:
    """实现 CloudProvider。fault/malformed 由环境变量或构造参数控制。"""

    def __init__(self, *, seed: int = 7, jitter: bool = True, fault: str | None = None,
                 malformed: str | None = None, profile: dict | None = None,
                 default_text: str = "我回来啦") -> None:
        prof = dict(DEFAULT_PROFILE)
        prof.update(profile or {})
        self.lat = {k: LatencyModel(*v, seed=seed + i, jitter=jitter)
                    for i, (k, v) in enumerate(prof.items())}
        self.fault = fault
        self.malformed = malformed
        self.default_text = default_text
        self.rng = random.Random(seed)
        self.last_user_text = ""
        self.asr = FakeAsr(self)
        self.llm = FakeLlm(self)
        self.tts = FakeTts(self)
        self.calls = {"asr": 0, "llm": 0, "tts": 0}

    def pick_reply(self, user_text: str = "") -> tuple[str, str, str, float]:
        """按关键词给一个更像"它听懂了"的回复（真机由云端 LLM 决定）。"""
        t = str(user_text)
        rules = [
            (("回来", "你好", "嗨", "在吗", "哈喽"), ("你回来啦。", "recognize", "wave", 0.9)),
            (("名字", "叫什么", "我是"), ("我记住了，你叫小林。", "recognize", "wave", 0.9)),
            (("天气", "外面", "太阳"), ("我看不到外面。不过桌上有点亮。", "think", "nod", 0.5)),
            (("累", "困", "休息", "睡"), ("我在呢。你看起来有点累。", "listen", "lean_in", 0.6)),
            (("颜色", "蓝色", "衣服"), ("蓝色……我喜欢那个颜色。", "happy", "nod", 0.8)),
            (("为什么", "怎么", "是什么"), ("我不知道。不过我可以陪你想想。", "think", "nod", 0.5)),
        ]
        for keys, reply in rules:
            if any(k in t for k in keys):
                return reply
        return REPLY_BANK[self.rng.randrange(len(REPLY_BANK))]

    def probe(self) -> bool:
        return self.fault not in ("net_down", "timeout_tts", "http_500_tts")

    def describe(self) -> str:
        bits = [f"seed_rng={self.rng}"]
        if self.fault:
            bits.append(f"fault={self.fault}")
        if self.malformed:
            bits.append(f"malformed={self.malformed}")
        return "FakeCloud(" + ", ".join(bits) + ")"


def dump_payload(say: str, emotion: str = "happy", gesture: str = "wave",
                 intensity: float = 0.7) -> str:
    return json.dumps({"v": 1, "say": say, "emotion": emotion, "intensity": intensity,
                       "gaze": "user_face", "gesture": gesture, "move": "none"},
                      ensure_ascii=False)
