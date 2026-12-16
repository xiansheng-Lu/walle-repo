"""云端 adapter 的公共接口与错误分类（perception-design.md §10.3）。

真正的 provider 只在这里换；上层（orchestrator / FSM）不认识任何一家云。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterator, Protocol

from ..contracts import AsrEvent, LlmDelta, Voice


class CloudError(Exception):
    """kind ∈ timeout | 5xx | conn | 4xx | protocol。4xx 不计入降级计数。"""

    def __init__(self, kind: str, detail: str = "") -> None:
        super().__init__(f"{kind}: {detail}")
        self.kind = kind
        self.detail = detail


@dataclass(frozen=True)
class Timing:
    """一次调用的时延（ms）。fake 按 (p50,p95) 对数正态采样，真 adapter 用实测。"""

    first_ms: float
    total_ms: float


class AsrClient(Protocol):
    def transcribe(self, pcm: bytes) -> Iterator[AsrEvent]: ...


class LlmClient(Protocol):
    def chat(self, messages: list[dict], *, schema: dict | None = None) -> Iterator[LlmDelta]: ...


class TtsClient(Protocol):
    def synth(self, text: str, voice: Voice | None = None) -> Iterator[bytes]: ...


class CloudProvider(Protocol):
    asr: AsrClient
    llm: LlmClient
    tts: TtsClient

    def probe(self) -> bool:
        """便宜探测（TTS 1 字 + HEAD）。禁止用 LLM 探测。"""
        ...
