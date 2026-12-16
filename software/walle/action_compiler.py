"""动作编译器：ModelOutput → MotionScript（perception-design.md §5.3）。

三条不可破的规则：
  1. intensity 只缩放**幅度**，不缩放 dur（慢是设计，不是参数）；
  2. 眼睛关键帧统一提前 LOOK_AHEAD_MS（并 clamp t_start>=0）；
  3. 交接从**实际位姿**起手，插入 >=80ms 过渡段，不许瞬移。
"""

from __future__ import annotations

import uuid

from .action_dict import ActionDict, resolve_expr
from .contracts import HOME, JOINT_TABLE, LOOK_AHEAD_MS, ModelOutput, MotionScript, Seg
from .limiter import limit_all


def _sid() -> str:
    return uuid.uuid4().hex[:12]


class ActionCompiler:
    def __init__(self, action_dict: ActionDict, *, look_ahead_ms: int | None = None,
                 overlay_delay_ms: int = 120) -> None:
        self.ad = action_dict
        self.look_ahead_ms = int(look_ahead_ms if look_ahead_ms is not None else action_dict.look_ahead_ms)
        #: gesture 叠加相对情绪动作延后一点起手，避免同一关节两段同时抢
        self.overlay_delay_ms = int(overlay_delay_ms)

    # ------------------------------------------------------------------
    def compile(
        self,
        out: ModelOutput,
        *,
        pose: dict[str, float] | None = None,
        t_ref: str = "audio_start",
        bearing_deg: float | None = None,
        priority: int | None = None,
        extra_gestures: tuple[str, ...] = (),
    ) -> MotionScript:
        k = min(max(out.intensity, 0.1), 1.0)
        emo = self.ad.emotion(out.emotion)
        base = dict(HOME)
        segs: list[Seg] = []

        # ---- base 层：emotion ----
        for s in emo["segments"]:
            joint = s["joint"]
            to = resolve_expr(s["to"], joint, base)
            if to is None:                      # bearing_clamp(N)
                limit = float(str(s["to"]).split("(")[1].rstrip(")"))
                to = max(-limit, min(limit, bearing_deg or 0.0))
            if joint in JOINT_TABLE and joint not in ("J7", "J8"):
                to = HOME[joint] + (to - HOME[joint]) * k     # 只缩幅度
            t0 = int(s["t_start"])
            if joint in ("J3", "J4"):
                t0 = max(0, t0 - self.look_ahead_ms)          # 眼睛先行
            segs.append(Seg(joint, round(to, 3), t0, int(s["dur"]), s.get("easing", "scurve")))
            base[joint] = to

        # ---- overlay 层：gesture（叠加在 base 目标上）----
        gestures = list(extra_gestures)
        if out.gesture and out.gesture != "none":
            gestures.insert(0, out.gesture)
        # recognize 模板本身已含挥手，再叠 wave 会重复（同一关节两段冲突）
        if out.emotion == "recognize":
            gestures = [g for g in gestures if g not in ("wave", "wave3")]
        for gname in gestures:
            if gname not in self.ad.gestures:
                continue
            for s in self.ad.gesture(gname)["segments"]:
                joint = s["joint"]
                to = resolve_expr(s["to"], joint, base)
                if to is None:
                    continue
                if joint in JOINT_TABLE and joint not in ("J7", "J8"):
                    to = base.get(joint, HOME[joint]) + (to - base.get(joint, HOME[joint])) * k
                segs.append(Seg(joint, round(to, 3),
                                int(s["t_start"]) + self.overlay_delay_ms, int(s["dur"]),
                                s.get("easing", "scurve")))

        segs = limit_all(segs, prev=pose)
        return MotionScript(
            v=1, script_id=_sid(), t_ref=t_ref,
            priority=int(priority if priority is not None else emo.get("priority", 50)),
            segments=tuple(segs),
            source=f"emotion:{out.emotion}/gesture:{out.gesture}",
        )

    # ------------------------------------------------------------------
    def base_targets(self, out: ModelOutput) -> dict[str, float]:
        """该情绪在给定 intensity 下的 base 目标（收势/交接都要用**缩放后**的值）。"""
        k = min(max(out.intensity, 0.1), 1.0)
        base = dict(HOME)
        for s in self.ad.emotion(out.emotion)["segments"]:
            j = s["joint"]
            to = resolve_expr(s["to"], j, base)
            if to is None:
                to = 0.0
            if j in JOINT_TABLE and j not in ("J7", "J8"):
                to = HOME[j] + (to - HOME[j]) * k
            base[j] = round(to, 3)
        return base

    # ------------------------------------------------------------------
    def accents(self, sentence_samples: list[int], *, sample_rate: int = 24000,
                amplitude_deg: float = 2.5) -> list[Seg]:
        """句内 accent：每句开头一个小点头，让"每句话都有动作"成立（FR-31）。"""
        from .contracts import HEAD  # noqa: F401  (文档用)
        segs: list[Seg] = []
        offset = 0
        for i, n in enumerate(sentence_samples):
            start_ms = int(offset / sample_rate * 1000) + 40
            if i >= 1:                                     # 首句由情绪动作覆盖
                segs.append(Seg("J2", HOME["J2"] + amplitude_deg, start_ms, 160))
                segs.append(Seg("J2", HOME["J2"], start_ms + 200, 160))
            offset += n
        return segs

    # ------------------------------------------------------------------
    def with_settle(self, script: MotionScript, at_ms: int,
                    base: dict[str, float] | None = None) -> MotionScript:
        """收势：把**偏离 base 的关节**在说完时带回 base（§5.4）。

        只补真正偏离的关节：已经在 base 上的关节不加空动作，
        否则 idle 这类"本来就静止"的情绪会凭空多出一堆无意义轨迹。
        """
        base = base or dict(HOME)
        last: dict[str, float] = {}
        for s in sorted(script.segments, key=lambda x: (x.t_start, x.joint)):
            last[s.joint] = s.to
        segs = list(script.segments)
        added = False
        for s in self.ad.gesture("settle")["segments"]:
            j = s["joint"]
            target = base.get(j, HOME[j])
            if abs(last.get(j, HOME[j]) - target) <= 0.01:
                continue
            segs.append(Seg(j, float(target), int(at_ms) + int(s["t_start"]), int(s["dur"])))
            added = True
        if not added:
            return script
        segs = limit_all(segs)
        return MotionScript(v=script.v, script_id=script.script_id, t_ref=script.t_ref,
                            priority=script.priority, segments=tuple(segs),
                            source=script.source + "/settle", transition_ms=script.transition_ms)

    # ------------------------------------------------------------------
    def takeover(self, script: MotionScript, pose: dict[str, float],
                 transition_ms: int = 80) -> MotionScript:
        """抢占交接：从实际位姿插一段过渡，再跑目标脚本（§5.5）。"""
        segs: list[Seg] = []
        for j, pos in pose.items():
            if j in JOINT_TABLE:
                segs.append(Seg(j, pos, 0, transition_ms))
        for s in script.segments:
            segs.append(Seg(s.joint, s.to, s.t_start + transition_ms, s.dur, s.easing, s.gain))
        segs = limit_all(segs, prev=pose)
        return MotionScript(v=script.v, script_id=_sid(), t_ref=script.t_ref,
                            priority=script.priority, segments=tuple(segs),
                            source=script.source + "/takeover",
                            transition_ms=transition_ms)
