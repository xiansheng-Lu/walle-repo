"""关节/电机/电池的简化物理模型（与固件同一套限幅规则）。

刻意与固件保持"同规则、不同语言"：
  * 限幅规则（行程/速度/眼睛先行）在两边各实现一遍，用 golden vector 对齐；
  * 插补算法（S 曲线）只要求曲线形状一致，不要求浮点位级一致。
"""
from __future__ import annotations

import json
import math
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path

HERE = Path(__file__).resolve().parent
DEFAULT_TABLE = HERE.parent.parent / "contracts" / "joint_table_v1.json"

JOINT_IDS = ["J1", "J2", "J3", "J4", "J5", "J6", "J7", "J8"]
NUM2ID = {i + 1: j for i, j in enumerate(JOINT_IDS)}


# 各缓动曲线的"峰值速度 / 平均速度"系数：dur 必须按峰值算，否则实际角速度超标
PEAK_FACTOR = {0: 1.0, 1: 1.5, 2: 1.875, 3: 1.25}


def ease(kind: int, x: float) -> float:
    """x∈[0,1] → 归一化位移。0=linear 1=scurve 2=quintic 3=梯形(常速段)"""
    x = 0.0 if x < 0 else (1.0 if x > 1 else x)
    if kind == 0:
        return x
    if kind == 2:
        return x * x * x * (10 - 15 * x + 6 * x * x)
    if kind == 3:  # 匀加速 20% / 匀速 60% / 匀减速 20%
        a = 0.2
        if x < a:
            return 0.5 * x * x / a
        if x > 1 - a:
            y = 1 - x
            return 1 - 0.5 * y * y / a
        return 0.5 * a + (x - a)
    return x * x * (3 - 2 * x)  # scurve


@dataclass
class Seg:
    t0: float      # ms，绝对
    dur: float     # ms
    p0: float
    p1: float
    easing: int = 1


@dataclass
class JointModel:
    jid: str
    pos: float
    lo: float
    hi: float
    vmax: float
    home: float
    segs: deque = field(default_factory=deque)

    def step(self, t_ms: float) -> None:
        while self.segs and t_ms >= self.segs[0].t0 + self.segs[0].dur:
            s = self.segs.popleft()
            self.pos = s.p1
        if self.segs:
            s = self.segs[0]
            if t_ms >= s.t0:
                x = (t_ms - s.t0) / s.dur if s.dur > 0 else 1.0
                self.pos = s.p0 + (s.p1 - s.p0) * ease(s.easing, x)

    @property
    def busy(self) -> bool:
        return bool(self.segs)


class MotionModel:
    def __init__(self, table_path: Path | None = None):
        path = Path(table_path) if table_path else DEFAULT_TABLE
        self.table = json.loads(path.read_text(encoding="utf-8"))
        self.joints: dict[str, JointModel] = {}
        for j in self.table["joints"]:
            if j["type"] != "servo":
                continue
            self.joints[j["id"]] = JointModel(
                jid=j["id"], pos=float(j["home"]), lo=float(j["min"]),
                hi=float(j["max"]), vmax=float(j["vmax"]), home=float(j["home"]),
            )
        self.eye_ahead_ms = float(self.table["limits"]["eye_ahead_ms"])
        self.events: list[tuple[int, int, str]] = []  # (code, arg, detail)

    # ---- 下位限幅：不信任上位 -------------------------------------------
    def schedule(self, now_ms: float, segs: list[dict], allow_move: bool = True) -> None:
        head: list[dict] = []
        eyes: list[dict] = []
        for s in segs:
            jid = NUM2ID.get(s["joint"])
            if jid is None:
                continue
            j = self.joints[jid]
            target = s["to"] / 10.0
            if s["flags"] & 0x01:  # 相对
                target = j.pos + target
            clamped = min(max(target, j.lo), j.hi)
            dur = float(s["dur"])
            delta = abs(clamped - j.pos)
            k = PEAK_FACTOR.get(s["easing"], 1.5)
            need = delta * k / max(j.vmax, 1e-6) * 1000.0
            if dur <= 0 or dur < need:
                dur = need
                self.events.append((0x43, s["joint"], f"dur->{dur:.0f}ms"))
            t0 = now_ms + max(0.0, float(s["t_start"]))
            j.segs.append(Seg(t0, max(dur, 1.0), j.pos, clamped, s["easing"]))
            item = {"jid": jid, "t0": t0, "d": delta}
            if jid in ("J1", "J2") and delta > 5.0:
                head.append(item)
            if jid in ("J3", "J4"):
                eyes.append(item)
        # 眼睛先行：头部必须晚于最早的眼部关键帧 ≥80ms
        if head and eyes:
            eye_t0 = min(e["t0"] for e in eyes)
            for h in head:
                if h["t0"] < eye_t0 + self.eye_ahead_ms:
                    shift = eye_t0 + self.eye_ahead_ms - h["t0"]
                    self.joints[h["jid"]].segs[-1].t0 += shift
                    self.events.append((0x44, 0, f"{h['jid']} +{shift:.0f}ms"))

    def step(self, t_ms: float) -> None:
        for j in self.joints.values():
            j.step(t_ms)

    def snapshot(self) -> list[float]:
        return [round(self.joints[k].pos * 10) for k in JOINT_IDS]

    @property
    def busy(self) -> bool:
        return any(j.busy for j in self.joints.values())


class MotorModel:
    """单侧履带：一阶跟随 + 加速度限幅 + 里程积分 + 堵转判定。"""

    def __init__(self, counts_per_mm: float, gauge_mm: float):
        self.cpm = counts_per_mm
        self.gauge = gauge_mm
        self.v = 0.0          # mm/s 实际
        self.v_ref = 0.0      # mm/s 目标
        self.dist = 0.0       # mm
        self._stall_ms = 0.0

    def step(self, dt_s: float, amax: float = 300.0, tau: float = 0.12,
             force_stall: bool = False, braking: bool = False) -> None:
        if braking:
            # 电机短接制动：不受一阶惯量约束，直接按 3 m/s² 减速
            lim = 3000.0 * dt_s
            self.v = self.v - max(-lim, min(lim, self.v))
            self.dist += self.v * dt_s
            return
        target = self.v_ref
        # 一阶惯量
        v = self.v + (target - self.v) * min(1.0, dt_s / tau)
        # 加速度限幅
        dv = v - self.v
        lim = amax * dt_s
        self.v = self.v + max(-lim, min(lim, dv))
        if force_stall:
            self.v = 0.0
        if braking and abs(self.v) < 1.0:
            self.v = 0.0
        self.dist += self.v * dt_s

    def stall_detected(self, dt_s: float) -> bool:
        if abs(self.v_ref) > 20 and abs(self.v) < 5:
            self._stall_ms += dt_s * 1000
        else:
            self._stall_ms = 0.0
        return self._stall_ms > 200

    @property
    def counts(self) -> int:
        return int(self.dist * self.cpm)


SOC_CURVE = [(0.0, 3.00), (0.08, 3.35), (0.30, 3.55), (0.55, 3.72),
             (0.80, 3.90), (1.0, 4.18)]


class BatteryModel:
    def __init__(self, wh_usable: float = 9.4, r_int: float = 0.12):
        self.wh = wh_usable
        self.wh_left = wh_usable
        self.r_int = r_int
        self.power = 1.65

    @property
    def soc(self) -> float:
        return max(0.0, min(1.0, self.wh_left / self.wh))

    @property
    def ocv(self) -> float:
        s = self.soc
        for i in range(1, len(SOC_CURVE)):
            if s <= SOC_CURVE[i][0]:
                s0, v0 = SOC_CURVE[i - 1]
                s1, v1 = SOC_CURVE[i]
                return v0 + (v1 - v0) * (s - s0) / max(s1 - s0, 1e-6)
        return SOC_CURVE[-1][1]

    @property
    def current(self) -> float:
        return self.power / max(self.ocv, 3.0)

    @property
    def vbat(self) -> float:
        return self.ocv - self.current * self.r_int

    def step(self, dt_s: float, power_w: float) -> None:
        self.power = power_w
        self.wh_left = max(0.0, self.wh_left - power_w * dt_s / 3600.0)
