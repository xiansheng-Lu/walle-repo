"""动作词典加载 + 静态校验（把 M0 文档里的 ad-hoc 校验脚本变成 CI 门禁）。"""

from __future__ import annotations

import json
import re
from pathlib import Path

from .contracts import EYES, HEAD, HOME, JOINT_TABLE, LOOK_AHEAD_MS

DEFAULT_PATH = Path(__file__).resolve().parent.parent / "contracts" / "action_dict_v1.json"

#: S 曲线峰值 = 1.5 × 平均速度（RFC-03 / I3 校验器统一规则）。
#: 只按平均值算会"假绿"：Δ50°/400ms 平均 125°/s 看着合规，峰值 187.5 已超 J5 的 150。
PEAK_FACTOR = 1.5
#: 浮点容差（ms）：恰好等于上限的模板（如 edge_warn 的 Δ12/200ms）不应被误判
DUR_TOL_MS = 0.5


class ActionDict:
    def __init__(self, data: dict) -> None:
        self.data = data
        self.look_ahead_ms = int(data.get("look_ahead_ms", LOOK_AHEAD_MS))
        self.emotions: dict = data["emotions"]
        self.gestures: dict = data["gestures"]
        self.moves: dict = data["moves"]
        self.sfx: dict = data.get("sfx_registry", {})

    @classmethod
    def load(cls, path: str | Path | None = None) -> "ActionDict":
        p = Path(path) if path else DEFAULT_PATH
        with p.open(encoding="utf-8") as f:
            return cls(json.load(f))

    # -- 查询 ---------------------------------------------------------------
    def emotion(self, name: str) -> dict:
        return self.emotions[name]

    def gesture(self, name: str) -> dict:
        return self.gestures[name]

    def priority(self, name: str) -> int:
        return int(self.emotions[name].get("priority", 50))

    def base_targets(self, emotion: str) -> dict[str, float]:
        """情绪模板里每个关节的最终目标（overlay 的 base 参考）。"""
        tgt = dict(HOME)
        for s in self.emotions[emotion]["segments"]:
            v = resolve_expr(s["to"], s["joint"], tgt)
            if v is not None:
                tgt[s["joint"]] = v
        return tgt

    # -- 静态校验 -----------------------------------------------------------
    def validate(self) -> list[str]:
        """返回违规列表（空 = 通过）。规则见 perception-design.md §5.3。"""
        errs: list[str] = []

        for group in ("emotions", "gestures"):
            for name, d in getattr(self, group).items():
                last: dict[str, float] = {}
                for s in d["segments"]:
                    j = s["joint"]
                    if j not in JOINT_TABLE:
                        errs.append(f"{group}.{name}: 未知关节 {j}")
                        continue
                    lo, hi, vmax = (JOINT_TABLE[j][k] for k in ("min", "max", "vmax"))
                    tgt = resolve_expr(s["to"], j, HOME)
                    if tgt is not None and not (lo - 1e-6 <= tgt <= hi + 1e-6):
                        errs.append(f"{group}.{name}.{j}: to={s['to']} 超软限位[{lo},{hi}]")
                    prev = last.get(j, HOME[j])
                    if tgt is not None:
                        delta = abs(tgt - prev)
                        need_ms = PEAK_FACTOR * delta / vmax * 1000.0
                        if need_ms > s["dur"] + DUR_TOL_MS:
                            errs.append(
                                f"{group}.{name}.{j}: t={s['t_start']} dur={s['dur']}ms 不足"
                                f"（Δ={delta:.1f}，峰值需 {need_ms:.0f}ms = 1.5×Δ/vmax）")
                        last[j] = tgt

        # 眼睛先行：gaze!=none 时 头 t_start>=LOOK_AHEAD，且眼睛到位+80ms<=头部到位
        for name, d in self.emotions.items():
            if d.get("gaze", "none") == "none":
                continue
            eyes = [s for s in d["segments"] if s["joint"] in EYES]
            head = [s for s in d["segments"] if s["joint"] in HEAD]
            if not eyes:
                errs.append(f"emotions.{name}: gaze!=none 但缺 J3/J4 关键帧")
                continue
            if not head:
                continue
            eye_start = min(s["t_start"] for s in eyes)
            eye_arrive = min(max(0, s["t_start"] - self.look_ahead_ms) + s["dur"] for s in eyes)
            head_start = min(s["t_start"] for s in head)
            head_arrive = min(s["t_start"] + s["dur"] for s in head)
            if head_start < self.look_ahead_ms:
                errs.append(f"emotions.{name}: 头部 t_start={head_start} < {self.look_ahead_ms}"
                            "（眼睛先行会被 clamp 吃掉）")
            if eye_start >= head_start:
                errs.append(f"emotions.{name}: 眼睛起手 {eye_start} 不早于头部 {head_start}")
            if eye_arrive + 80 > head_arrive:
                errs.append(f"emotions.{name}: 眼睛到位 {eye_arrive} 未早于头部到位 {head_arrive} 80ms")
        return errs

    def eye_first_report(self) -> list[dict]:
        rows = []
        for name, d in self.emotions.items():
            if d.get("gaze", "none") == "none":
                continue
            eyes = [s for s in d["segments"] if s["joint"] in EYES]
            head = [s for s in d["segments"] if s["joint"] in HEAD]
            if not eyes or not head:
                continue
            rows.append({
                "emotion": name,
                "eye_arrive_ms": min(max(0, s["t_start"] - self.look_ahead_ms) + s["dur"] for s in eyes),
                "head_arrive_ms": min(s["t_start"] + s["dur"] for s in head),
            })
        return rows


_EXPR = re.compile(r"base([+-]\d+(?:\.\d+)?)?")


def resolve_expr(expr, joint: str, base: dict[str, float]) -> float | None:
    """解析 to：数字 / base / base±N / bearing_clamp(N)（运行时定，返回 None）。"""
    if isinstance(expr, (int, float)):
        return float(expr)
    e = str(expr).strip()
    if e.startswith("bearing_clamp"):
        return None
    m = _EXPR.fullmatch(e)
    if m:
        off = float(m.group(1) or 0)
        return base.get(joint, HOME[joint]) + off
    raise ValueError(f"无法解析表达式: {expr}")
