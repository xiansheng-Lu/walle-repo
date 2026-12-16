"""事件日志（对应架构附录 E 的埋点规范），v0.1 落 jsonl。"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path


@dataclass
class Event:
    ts_us: int
    src: str            # pi | mcu | cloud | web
    event: str
    detail: dict = field(default_factory=dict)

    def to_dict(self) -> dict:
        return {"ts_mono": self.ts_us, "src": self.src,
                "event": self.event, "detail": self.detail}


class EventLog:
    """内存事件表 + 可选落盘。所有延迟指标都从这里算，不靠嘴说。"""

    def __init__(self) -> None:
        self.events: list[Event] = []

    # -- 写入 ---------------------------------------------------------------
    def emit(self, ts_us: int, src: str, event: str, **detail) -> Event:
        ev = Event(ts_us=int(ts_us), src=src, event=event, detail=detail)
        self.events.append(ev)
        return ev

    # -- 查询 ---------------------------------------------------------------
    def at(self, event: str) -> list[Event]:
        return [e for e in self.events if e.event == event]

    def first(self, event: str) -> Event | None:
        for e in self.events:
            if e.event == event:
                return e
        return None

    def first_ts(self, event: str) -> int | None:
        e = self.first(event)
        return e.ts_us if e else None

    def delta_ms(self, a: str, b: str) -> float | None:
        ta, tb = self.first_ts(a), self.first_ts(b)
        if ta is None or tb is None:
            return None
        return (tb - ta) / 1000.0

    def count(self, event: str) -> int:
        return len(self.at(event))

    # -- 输出 ---------------------------------------------------------------
    def to_jsonl(self, path: str | Path) -> Path:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        with p.open("w", encoding="utf-8") as f:
            for e in self.events:
                f.write(json.dumps(e.to_dict(), ensure_ascii=False) + "\n")
        return p

    def table(self, t0_us: int | None = None) -> str:
        """人类可读的事件时间线（相对 t0，ms）。"""
        base = self.events[0].ts_us if t0_us is None and self.events else (t0_us or 0)
        rows = ["| t(ms) | src | event | detail |", "|---:|---|---|---|"]
        for e in self.events:
            rel = (e.ts_us - base) / 1000.0
            detail = json.dumps(e.detail, ensure_ascii=False) if e.detail else ""
            rows.append(f"| {rel:.0f} | {e.src} | `{e.event}` | {detail} |")
        return "\n".join(rows)
