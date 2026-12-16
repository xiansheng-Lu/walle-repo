"""fake_camera：三种模式（synth / file / real）。

synth 用"轨迹插值"而不是像素渲染：v0.1 要验证的是**时序与管线**（检出→跟踪→跟随→
识别→上下文注入），不是图像质量。像素级回归留给 M3b 的 `file` 模式（真实视频）。
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path


@dataclass(frozen=True)
class TruthFace:
    tid: int
    cx: float
    cy: float
    w: float
    h: float
    person: str | None = None
    glasses: bool = False
    cloth: str = "蓝"


@dataclass(frozen=True)
class Frame:
    pts_us: int
    frame_id: int
    truth: tuple[TruthFace, ...] = ()
    width: int = 640
    height: int = 480
    hfov_deg: float = 102.0


@dataclass
class TrackSpec:
    tid: int
    person: str | None = None
    glasses: bool = False
    cloth: str = "蓝"
    keys: list[tuple[int, float, float, float]] = field(default_factory=list)  # (at_ms, cx, cy, w)
    occlude: list[tuple[int, int]] = field(default_factory=list)
    h: float = 0.34

    def at(self, t_ms: float) -> tuple[float, float, float] | None:
        for a, b in self.occlude:
            if a <= t_ms <= b:
                return None
        if not self.keys:
            return None
        if t_ms <= self.keys[0][0]:
            _, cx, cy, w = self.keys[0]
            return cx, cy, w
        for (t0, x0, y0, w0), (t1, x1, y1, w1) in zip(self.keys, self.keys[1:]):
            if t0 <= t_ms <= t1:
                r = 0.0 if t1 == t0 else (t_ms - t0) / (t1 - t0)
                return x0 + (x1 - x0) * r, y0 + (y1 - y0) * r, w0 + (w1 - w0) * r
        _, cx, cy, w = self.keys[-1]
        return cx, cy, w


class SynthCamera:
    """按虚拟时间产出 Frame（含 ground truth，供 detector/recognizer 使用）。"""

    def __init__(self, tracks: list[TrackSpec], *, fps: int = 15,
                 duration_ms: int = 20000, hfov_deg: float = 102.0) -> None:
        self.tracks = tracks
        self.fps = fps
        self.duration_ms = duration_ms
        self.hfov_deg = hfov_deg
        self._n = 0
        #: 云台反馈：头部转动会让画面里的人"反向移动"，闭环跟随仿真需要它
        self.head_yaw = 0.0
        self.head_pitch = 0.0

    @classmethod
    def from_scenario(cls, path: str | Path) -> "SynthCamera":
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        tracks = [TrackSpec(**{k: v for k, v in t.items() if k != "keys"},
                            keys=[tuple(k) for k in t["keys"]])
                  for t in data["tracks"]]
        return cls(tracks, fps=data.get("fps", 15),
                   duration_ms=data.get("duration_ms", 20000),
                   hfov_deg=data.get("hfov_deg", 102.0))

    def open(self) -> dict:
        return {"w": 640, "h": 480, "fps": self.fps, "hfov_deg": self.hfov_deg,
                "mode": "synth", "tracks": len(self.tracks)}

    def read(self, now_ms: float) -> Frame:
        t = now_ms % max(1, self.duration_ms)
        faces = []
        for tr in self.tracks:
            pos = tr.at(t)
            if pos is None:
                continue
            cx, cy, w = pos
            cx -= self.head_yaw / self.hfov_deg        # 头右转 → 人脸在画面里左移
            cy -= self.head_pitch / 82.0
            if not (-0.2 <= cx <= 1.2):
                continue                                # 已出画
            faces.append(TruthFace(tr.tid, cx, cy, w, tr.h, tr.person, tr.glasses, tr.cloth))
        self._n += 1
        return Frame(pts_us=int(now_ms * 1000), frame_id=self._n, truth=tuple(faces),
                     width=640, height=480, hfov_deg=self.hfov_deg)

    def close(self) -> None:
        pass


class FileCamera:
    """回放录好的帧描述（JSONL，每行一个 Frame）。用于真实视频的离线回归。"""

    def __init__(self, path: str | Path) -> None:
        self.frames = [json.loads(l) for l in Path(path).read_text(encoding="utf-8").splitlines() if l.strip()]
        self._i = 0

    def open(self) -> dict:
        return {"w": 640, "h": 480, "fps": 15, "hfov_deg": 102.0, "mode": "file"}

    def read(self, now_ms: float) -> Frame:
        d = self.frames[min(self._i, len(self.frames) - 1)]
        self._i += 1
        faces = tuple(TruthFace(f["tid"], f["cx"], f["cy"], f["w"], f.get("h", 0.34),
                                f.get("person"), f.get("glasses", False), f.get("cloth", "蓝"))
                      for f in d.get("faces", []))
        return Frame(pts_us=int(now_ms * 1000), frame_id=self._i, truth=faces)

    def close(self) -> None:
        pass


class RealCamera:
    """真机入口。v0.1 不 vendored picamera2，故给出明确指引而不是静默失败。"""

    def __init__(self, **kw) -> None:
        self.kw = kw

    def open(self) -> dict:
        try:
            from picamera2 import Picamera2  # noqa: F401
        except Exception as exc:  # pragma: no cover - 只在真机上有意义
            raise RuntimeError(
                "RealCamera 需要 picamera2 + IMX708（C6）。开发期请用 "
                "WALLE_CAM=synth:<scenario.json>。原始错误: %s" % exc) from exc
        raise RuntimeError("RealCamera 在 v0.1 未接线（M3b 实现），请用 synth 模式")
