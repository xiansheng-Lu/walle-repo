"""检测 / 跟踪 / 跟随控制律（perception-design.md §6.3、§6.4）。"""

from __future__ import annotations

import random
from dataclasses import dataclass


@dataclass(frozen=True)
class Detection:
    bbox: tuple[float, float, float, float]     # x, y, w, h（归一化）
    score: float


class SynthDetector:
    """模拟 YuNet 的行为特征：框抖动、偶发漏检、分数波动（seed 固定可复现）。"""

    def __init__(self, *, seed: int = 7, jitter: float = 0.004,
                 miss_rate: float = 0.03, score_base: float = 0.93) -> None:
        self.rng = random.Random(seed)
        self.jitter = jitter
        self.miss_rate = miss_rate
        self.score_base = score_base

    def detect(self, frame) -> list[Detection]:
        out = []
        for f in frame.truth:
            if self.rng.random() < self.miss_rate:
                continue
            j = self.jitter
            x = f.cx - f.w / 2 + self.rng.uniform(-j, j)
            y = f.cy - f.h / 2 + self.rng.uniform(-j, j)
            w = f.w + self.rng.uniform(-j, j)
            out.append(Detection((x, y, w, f.h), self.score_base - self.rng.uniform(0, 0.08)))
        return out


class YuNetOnnxDetector:
    """真机入口（YuNet 320×240 int8）。v0.1 不 vendored onnx 模型。"""

    def __init__(self, model_path: str | None = None) -> None:
        self.model_path = model_path

    def detect(self, frame):  # pragma: no cover
        try:
            import onnxruntime  # noqa: F401
        except Exception as exc:
            raise RuntimeError(
                "YuNet 需要 onnxruntime + yunet.onnx（架构 §2.1）。"
                "无硬件阶段请用 synth detector。原始错误: %s" % exc) from exc
        raise RuntimeError("YuNetOnnxDetector 在 v0.1 未接线（M3b 实现）")


# ---------------------------------------------------------------------------
# 跟踪
# ---------------------------------------------------------------------------


@dataclass
class Track:
    tid: int
    cx: float
    cy: float
    w: float
    h: float
    vx: float = 0.0
    vy: float = 0.0
    age: int = 1
    lost: int = 0
    score: float = 0.0


def _iou(a: tuple[float, float, float, float], b: tuple[float, float, float, float]) -> float:
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    x1, y1 = max(ax, bx), max(ay, by)
    x2, y2 = min(ax + aw, bx + bw), min(ay + ah, by + bh)
    if x2 <= x1 or y2 <= y1:
        return 0.0
    inter = (x2 - x1) * (y2 - y1)
    return inter / (aw * ah + bw * bh - inter)


class Tracker:
    """IoU 关联 + alpha-beta 平滑（等价于一维 Kalman 的简化版）。"""

    def __init__(self, *, iou_thr: float = 0.3, max_lost: int = 5,
                 alpha: float = 0.65, beta: float = 0.25) -> None:
        self.iou_thr = iou_thr
        self.max_lost = max_lost
        self.alpha = alpha
        self.beta = beta
        self.tracks: list[Track] = []
        self._next = 1

    def update(self, dets: list[Detection]) -> list[Track]:
        used = set()
        for d in dets:
            x, y, w, h = d.bbox
            cx, cy = x + w / 2, y + h / 2
            best, best_iou = None, self.iou_thr
            for t in self.tracks:
                if id(t) in used:
                    continue
                v = _iou((t.cx - t.w / 2, t.cy - t.h / 2, t.w, t.h), d.bbox)
                if v > best_iou:
                    best, best_iou = t, v
            if best is None:
                self.tracks.append(Track(self._next, cx, cy, w, h, score=d.score))
                self._next += 1
                used.add(id(self.tracks[-1]))
            else:
                pred_x = best.cx + best.vx
                pred_y = best.cy + best.vy
                err_x, err_y = cx - pred_x, cy - pred_y
                best.cx = pred_x + self.alpha * err_x
                best.cy = pred_y + self.alpha * err_y
                best.vx += self.beta * err_x
                best.vy += self.beta * err_y
                best.w = 0.7 * best.w + 0.3 * w
                best.h = 0.7 * best.h + 0.3 * h
                best.age += 1
                best.lost = 0
                best.score = d.score
                used.add(id(best))
        for t in self.tracks:
            if id(t) not in used:
                t.lost += 1
                t.cx += t.vx
                t.cy += t.vy
        self.tracks = [t for t in self.tracks if t.lost <= self.max_lost]
        return [t for t in self.tracks if t.lost == 0]

    def primary(self) -> Track | None:
        """主目标：面积最大且未丢（桌面场景同时最多 2~3 人）。"""
        live = [t for t in self.tracks if t.lost == 0]
        return max(live, key=lambda t: t.w * t.h) if live else None


# ---------------------------------------------------------------------------
# 跟随控制律
# ---------------------------------------------------------------------------


class HeadFollower:
    """死区迟滞 + PI + 速度前馈 + 限速（§6.4）。"""

    def __init__(self, *, hfov_deg: float = 102.0, vfov_deg: float = 82.0,
                 enter_band: float = 0.08, exit_band: float = 0.04,
                 kp: float = 2.6, ki: float = 0.6, vmax_yaw: float = 100.0,
                 vmax_pitch: float = 80.0, lead_ms: float = 100.0) -> None:
        self.hfov, self.vfov = hfov_deg, vfov_deg
        self.enter, self.exit = enter_band, exit_band
        self.kp, self.ki = kp, ki
        self.vmax_yaw, self.vmax_pitch = vmax_yaw, vmax_pitch
        self.lead_ms = lead_ms
        self._in_band = True
        self._i_yaw = 0.0
        self._i_pitch = 0.0
        self.last_cmd = (0.0, 0.0)
        self.last_dt = 0.0

    @staticmethod
    def _angle(offset: float, fov: float) -> float:
        """归一化偏移 → 角度（线性近似，与 fx 标定残差 <0.5°）。"""
        return offset * fov

    def update(self, cx: float, cy: float, *, dt_ms: float,
               vx: float = 0.0, vy: float = 0.0) -> tuple[float, float]:
        """输入人脸归一化中心，返回 (yaw_cmd_deg, pitch_cmd_deg) 的速度指令。"""
        dt = max(1.0, dt_ms)
        ex, ey = cx - 0.5, cy - 0.5
        err = max(abs(ex), abs(ey))
        if self._in_band:
            if err > self.enter:
                self._in_band = False
        else:
            if err < self.exit:
                self._in_band = True
        if self._in_band:
            self._i_yaw *= 0.8
            self._i_pitch *= 0.8
            self.last_cmd = (0.0, 0.0)
            self.last_dt = dt
            return self.last_cmd

        lead_x = ex + vx * (self.lead_ms / 1000.0)
        lead_y = ey + vy * (self.lead_ms / 1000.0)
        self._i_yaw = max(-20.0, min(20.0, self._i_yaw + self._angle(ex, self.hfov) * dt / 1000.0))
        self._i_pitch = max(-15.0, min(15.0, self._i_pitch + self._angle(ey, self.vfov) * dt / 1000.0))

        yaw = self.kp * self._angle(lead_x, self.hfov) + self.ki * self._i_yaw
        pitch = self.kp * self._angle(lead_y, self.vfov) + self.ki * self._i_pitch
        yaw = max(-self.vmax_yaw, min(self.vmax_yaw, yaw))
        pitch = max(-self.vmax_pitch, min(self.vmax_pitch, pitch))
        self.last_cmd = (round(yaw, 2), round(pitch, 2))
        self.last_dt = dt
        return self.last_cmd

    def bearing_deg(self, cx: float) -> float:
        return self._angle(cx - 0.5, self.hfov)
