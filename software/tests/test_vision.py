"""视觉管线测试：跟踪稳定性、跟随闭环、认人阈值与 margin。"""

import unittest

from walle.config import ROOT
from walle.vision.camera import SynthCamera
from walle.vision.pipeline import VisionPipeline
from walle.vision.recognize import Recognizer, SynthEmbedder
from walle.vision.track import Detection, Tracker


class TestTracker(unittest.TestCase):
    def test_id_stable_under_motion(self):
        tr = Tracker()
        ids = set()
        for i in range(30):
            cx = 0.4 + i * 0.005
            live = tr.update([Detection((cx - 0.09, 0.32, 0.18, 0.34), 0.9)])
            ids |= {t.tid for t in live}
        self.assertEqual(len(ids), 1)

    def test_no_new_id_after_miss(self):
        tr = Tracker()
        tr.update([Detection((0.41, 0.32, 0.18, 0.34), 0.9)])
        for _ in range(3):                      # 漏检 3 帧
            tr.update([])
        live = tr.update([Detection((0.42, 0.33, 0.18, 0.34), 0.9)])
        self.assertEqual(live[0].tid, 1)

    def test_two_people_two_tracks(self):
        tr = Tracker()
        live = tr.update([Detection((0.2, 0.3, 0.15, 0.3), 0.9),
                          Detection((0.6, 0.3, 0.15, 0.3), 0.9)])
        self.assertEqual(len(live), 2)
        self.assertEqual(len({t.tid for t in live}), 2)


class TestRecognizer(unittest.TestCase):
    def setUp(self):
        self.r = Recognizer(SynthEmbedder(noise=0.25, seed=3))
        for p in ("小林", "阿May", "老王", "小张", "阿杰"):
            self.r.register(p)

    def test_known_people(self):
        for p in ("小林", "阿May", "老王", "小张", "阿杰"):
            ident = self.r.identify(p)
            self.assertEqual(ident.status, "known", p)
            self.assertEqual(ident.name, p)

    def test_strangers_not_misidentified(self):
        for tid in range(12):
            ident = self.r.identify(None, tid=tid)
            self.assertIsNone(ident.name, f"stranger{tid} 被误认成 {ident.name}")

    def test_margin_blocks_ambiguous(self):
        r = Recognizer(SynthEmbedder(noise=0.0, seed=1))
        r.register("A", "same")
        r.register("B", "same")               # 两人特征完全一样
        ident = r.identify("same")
        self.assertEqual(ident.status, "stranger")   # margin 生效，宁可问

    def test_empty_gallery_is_unknown(self):
        self.assertEqual(Recognizer().identify("小林").status, "unknown")


class TestFollowClosedLoop(unittest.TestCase):
    """把云台角度反馈回相机，形成真正的闭环（否则"跟随"是假的）。"""

    def _run(self, scenario: str, ms: int = 10000):
        cam = SynthCamera.from_scenario(ROOT / "scenarios" / f"{scenario}.json")
        pipe = VisionPipeline(cam, fps=cam.fps)
        dt = 1000.0 / cam.fps
        yaw, t = 0.0, 0.0
        crossed = react = None
        errs = []
        while t < ms:
            cam.head_yaw = yaw
            snap = pipe.step(t)
            cmd_yaw, _ = snap.follower_cmd
            if snap.frame.truth:
                cx = max(snap.frame.truth, key=lambda f: f.w).cx
                err = abs(cx - 0.5)
                if crossed is None and err > 0.08:
                    crossed = t
                elif crossed is not None and react is None and abs(cmd_yaw) > 0.01:
                    react = t
                if t > ms * 0.5:
                    errs.append(err)
            yaw = max(-77.0, min(77.0, yaw + cmd_yaw * dt / 1000.0))
            t += dt
        return yaw, errs, (None if react is None or crossed is None else react - crossed)

    def test_slow_pan_stays_in_band(self):
        yaw, errs, react = self._run("s2_slow_pan")
        self.assertTrue(errs)
        self.assertLessEqual(max(errs), 0.15, "稳态偏差超过画面 ±15%")
        self.assertIsNotNone(react)
        self.assertLessEqual(react, 350.0, "跟随反应延迟超标")
        self.assertLessEqual(abs(yaw), 77.0)

    def test_two_faces_counts(self):
        cam = SynthCamera.from_scenario(ROOT / "scenarios" / "s3_two_faces.json")
        pipe = VisionPipeline(cam, fps=15)
        snap = pipe.step(0)
        self.assertEqual(snap.result.n_faces, 2)
        self.assertIn("2 人", snap.result.context())

    def test_face_lost_returns_eventually(self):
        cam = SynthCamera.from_scenario(ROOT / "scenarios" / "s5_entry_exit.json")
        pipe = VisionPipeline(cam, fps=15)
        snap = pipe.step(4000)                  # 遮挡窗口内
        self.assertEqual(snap.result.n_faces, 0)
        self.assertEqual(snap.result.context(), "没看到人")


if __name__ == "__main__":
    unittest.main()
