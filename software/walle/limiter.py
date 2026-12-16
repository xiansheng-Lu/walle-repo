"""三重限幅：行程 / 速度 / 并发（架构 §8.3，perception-design.md §5.3）。

限幅的原则：**只拉伸时长，不删动作、不超速**。
删动作会让表情缺一块；超速会让舵机啸叫并触发 MCU 侧 clamp（反而更慢）。
"""

from __future__ import annotations

from .contracts import HOME, JOINT_TABLE, Seg

GROUPS = {
    "J1": "head", "J2": "head",
    "J3": "eyes", "J4": "eyes",
    "J5": "arm_l", "J6": "arm_r",
    "J7": "grip_l", "J8": "grip_r",
    "M1": "track", "M2": "track",
}


def clamp_travel(segments: list[Seg]) -> list[Seg]:
    out = []
    for s in segments:
        if s.joint not in JOINT_TABLE:
            out.append(s)
            continue
        lo, hi = JOINT_TABLE[s.joint]["min"], JOINT_TABLE[s.joint]["max"]
        to = min(max(s.to, lo), hi)
        out.append(s if to == s.to else Seg(s.joint, to, s.t_start, s.dur, s.easing, s.gain))
    return out


def clamp_speed(segments: list[Seg], *, prev: dict[str, float] | None = None,
                peak_factor: float = 1.5) -> list[Seg]:
    """保证每个关键帧 dur >= peak_factor·|Δ|/vmax（S 曲线峰值，RFC-03）。不够就拉长 dur。"""
    prev = dict(prev or {})
    last = {j: prev.get(j, HOME.get(j, 0.0)) for j in JOINT_TABLE}
    out: list[Seg] = []
    for s in sorted(segments, key=lambda x: (x.t_start, x.joint)):
        vmax = JOINT_TABLE.get(s.joint, {}).get("vmax")
        need = 0.0 if vmax is None else peak_factor * abs(s.to - last.get(s.joint, s.to)) / vmax * 1000.0
        dur = max(int(s.dur), int(need + 0.999))
        out.append(s if dur == s.dur else Seg(s.joint, s.to, s.t_start, dur, s.easing, s.gain))
        last[s.joint] = s.to
    return out


def clamp_concurrency(segments: list[Seg], *, max_groups: int = 2,
                      max_track_motion: int = 1) -> list[Seg]:
    """同时运动的"组"不超过 max_groups（架构：最多 2 组，超了自动串行化）。

    串行化策略：把冲突段的 t_start 推到"最近一个让开的时刻"，其余参数不变。
    """
    segs = sorted(segments, key=lambda s: (s.t_start, s.joint))
    out: list[Seg] = []
    for s in segs:
        g = GROUPS.get(s.joint, s.joint)
        for _ in range(32):
            active = [a for a in out if a.t_start + a.dur > s.t_start]
            groups = {GROUPS.get(a.joint, a.joint) for a in active}
            if g not in groups:
                groups.add(g)
            tracks = sum(1 for a in active if GROUPS.get(a.joint) == "track")
            conflict = len(groups) > max_groups or \
                       (g == "track" and tracks >= max_track_motion)
            if not conflict:
                break
            ends = sorted(a.t_start + a.dur for a in active)
            if not ends:
                break
            s = Seg(s.joint, s.to, max(s.t_start, ends[0]), s.dur, s.easing, s.gain)
        out.append(s)
    return sorted(out, key=lambda x: (x.t_start, x.joint))


def limit_all(segments: list[Seg], *, prev: dict[str, float] | None = None,
              max_groups: int = 2) -> list[Seg]:
    tmp = clamp_concurrency(clamp_speed(clamp_travel(segments), prev=prev), max_groups=max_groups)
    return clamp_speed(tmp, prev=prev)
