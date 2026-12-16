"""视觉管线：camera → detect → track → recognize/attrs → VisionResult + 跟随指令。"""

from __future__ import annotations

from dataclasses import dataclass

from ..contracts import Face, VisionResult
from .camera import Frame, SynthCamera
from .recognize import Recognizer, attributes, quality_gate
from .track import Detection, HeadFollower, SynthDetector, Track, Tracker


@dataclass
class VisionSnapshot:
    frame: Frame
    result: VisionResult
    primary: Track | None
    bearing_deg: float
    follower_cmd: tuple[float, float]

    def context(self) -> str:
        return self.result.context()


class VisionPipeline:
    def __init__(self, camera, *, detector=None, tracker=None, recognizer=None,
                 follower=None, fps: int = 15) -> None:
        self.camera = camera
        self.detector = detector or SynthDetector()
        self.tracker = tracker or Tracker()
        self.recognizer = recognizer or Recognizer()
        self.follower = follower or HeadFollower()
        self.fps = fps
        self.info = self.camera.open()
        self._last_ms: float | None = None
        self._frame_id = 0

    # -- 主循环 -------------------------------------------------------------
    def step(self, now_ms: float) -> VisionSnapshot:
        frame = self.camera.read(now_ms)
        dets: list[Detection] = self.detector.detect(frame)
        live = self.tracker.update(dets)
        truth = {t.tid: t for t in frame.truth}

        faces: list[Face] = []
        for tr in live:
            src = self._match_truth(tr, frame)
            ident = self.recognizer.identify(src.person if src else None, tid=tr.tid)
            attrs = attributes(src.glasses if src else None, src.cloth if src else None)
            faces.append(Face(
                track_id=tr.tid,
                bbox=(round(tr.cx - tr.w / 2, 4), round(tr.cy - tr.h / 2, 4),
                      round(tr.w, 4), round(tr.h, 4)),
                score=round(tr.score, 3),
                identity=ident.name, sim=ident.sim, status=ident.status,
                attrs=attrs,
                registrable=quality_gate(tr.w),
            ))

        primary = self.tracker.primary()
        dt = 0.0 if self._last_ms is None else max(1.0, now_ms - self._last_ms)
        self._last_ms = now_ms
        if primary is not None:
            cmd = self.follower.update(primary.cx, primary.cy, dt_ms=dt or 1000.0 / self.fps,
                                       vx=primary.vx, vy=primary.vy)
            bearing = self.follower.bearing_deg(primary.cx)
        else:
            cmd = (0.0, 0.0)
            bearing = 0.0

        self._frame_id += 1
        result = VisionResult(v=1, ts_mono_us=frame.pts_us, frame_id=self._frame_id,
                              n_faces=len(faces), faces=tuple(faces))
        return VisionSnapshot(frame=frame, result=result, primary=primary,
                              bearing_deg=round(bearing, 2), follower_cmd=cmd)

    @staticmethod
    def _match_truth(track: Track, frame: Frame):
        """把跟踪框对回 ground truth（真机由人脸对齐 + 底库替代这一步）。"""
        best, best_d = None, 1e9
        for t in frame.truth:
            d = abs(t.cx - track.cx) + abs(t.cy - track.cy)
            if d < best_d:
                best, best_d = t, d
        return best if best_d < 0.25 else None

    def close(self) -> None:
        self.camera.close()
