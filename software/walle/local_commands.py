"""8 条本地指令：关键词匹配（L2b 回退）+ 动作计划（perception-design.md §7.3）。

注意边界：这不是离线对话。只做"关键词 → 固定动作"，不做意图理解、不生成句子。
"""

from __future__ import annotations

import json
import re
from difflib import SequenceMatcher
from pathlib import Path

DEFAULT_PATH = Path(__file__).resolve().parent.parent.parent / "contracts" / "local_commands_v1.json"


def normalize(text: str) -> str:
    return re.sub(r"[\s，。！？、,.!?~～…]+", "", str(text or "")).lower()


class LocalCommands:
    def __init__(self, data: dict) -> None:
        self.data = data
        self.commands: dict = data["commands"]
        self.l4_subset: list[str] = data.get("l4_subset", [])

    @classmethod
    def load(cls, path: str | Path | None = None) -> "LocalCommands":
        p = Path(path) if path else DEFAULT_PATH
        with p.open(encoding="utf-8") as f:
            return cls(json.load(f))

    # -- 匹配 ---------------------------------------------------------------
    def match(self, text: str, *, threshold: float = 0.62) -> tuple[str | None, float]:
        """返回 (cmd_id, 置信度)。先做子串命中（最快最准），再做模糊匹配。"""
        t = normalize(text)
        if not t:
            return None, 0.0
        for cid, c in self.commands.items():
            for syn in c["synonyms"]:
                s = normalize(syn)
                if s and (s == t or s in t):
                    return cid, 1.0
        best, best_score = None, 0.0
        for cid, c in self.commands.items():
            for syn in c["synonyms"]:
                score = SequenceMatcher(None, t, normalize(syn)).ratio()
                if score > best_score:
                    best, best_score = cid, score
        return (best, round(best_score, 3)) if best_score >= threshold else (None, round(best_score, 3))

    def plan(self, cid: str) -> list[dict]:
        return list(self.commands[cid]["plan"])

    def precond(self, cid: str) -> list[str]:
        return list(self.commands[cid].get("precond", []))

    def accept(self, cid: str) -> str:
        return self.commands[cid].get("accept", "")

    def subset(self, level: str) -> list[str]:
        return self.l4_subset if level == "L4" else list(self.commands.keys())
