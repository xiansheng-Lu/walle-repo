"""时钟抽象：真实时钟 / 虚拟时钟。

v0.1 用虚拟时钟，让"无硬件闭环"既有真实的时间语义（延迟预算按 ms 累计），
又能毫秒级跑完，且结果完全可复现（固定 seed + 固定时序）。
"""

from __future__ import annotations

import time
from typing import Protocol


class Clock(Protocol):
    def now_us(self) -> int: ...
    def sleep_ms(self, ms: float) -> None: ...


class RealClock:
    def __init__(self) -> None:
        self._t0 = time.monotonic_ns() // 1000

    def now_us(self) -> int:
        return time.monotonic_ns() // 1000 - self._t0

    def sleep_ms(self, ms: float) -> None:
        if ms > 0:
            time.sleep(ms / 1000.0)


class VirtualClock:
    """虚拟时钟：sleep 即推进，不真的等。"""

    def __init__(self, start_us: int = 0) -> None:
        self._now = int(start_us)

    def now_us(self) -> int:
        return self._now

    def sleep_ms(self, ms: float) -> None:
        if ms > 0:
            self._now += int(round(ms * 1000))

    def advance_us(self, us: int) -> None:
        self._now += int(us)

    def set_ms(self, ms: float) -> None:
        self._now = int(round(ms * 1000))
