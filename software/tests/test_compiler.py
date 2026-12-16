"""动作词典静态校验 + 编译器/限幅测试（perception-design.md §5.3）。"""

import unittest

from walle.action_compiler import ActionCompiler
from walle.action_dict import ActionDict
from walle.contracts import HOME, JOINT_TABLE, ModelOutput, Seg
from walle.limiter import clamp_concurrency, clamp_speed, clamp_travel


class TestDictionary(unittest.TestCase):
    def setUp(self):
        self.ad = ActionDict.load()

    def test_static_validation_zero_violation(self):
        """行程 / 速度 / 眼睛先行 三条规则必须全过（CI 门禁）。"""
        self.assertEqual(self.ad.validate(), [])

    def test_counts(self):
        self.assertEqual(len(self.ad.emotions), 12)
        self.assertEqual(len(self.ad.gestures), 9)     # 8 白名单 + wave3
        self.assertEqual(len(self.ad.moves), 7)

    def test_eye_first_at_least_80ms(self):
        rows = self.ad.eye_first_report()
        self.assertGreaterEqual(len(rows), 8)
        for r in rows:
            gap = r["head_arrive_ms"] - r["eye_arrive_ms"]
            self.assertGreaterEqual(gap, 80, r["emotion"])


class TestCompiler(unittest.TestCase):
    def setUp(self):
        self.ad = ActionDict.load()
        self.c = ActionCompiler(self.ad)

    def _out(self, emotion="happy", intensity=0.6, gesture="nod"):
        return ModelOutput(v=1, say="嗯。", emotion=emotion, intensity=intensity,
                           gaze="user_face", gesture=gesture, move="none")

    def test_intensity_scales_amplitude_not_duration(self):
        lo = self.c.compile(self._out(intensity=0.2))
        hi = self.c.compile(self._out(intensity=1.0))
        dur_lo = {s.joint: s.dur for s in lo.segments}
        dur_hi = {s.joint: s.dur for s in hi.segments}
        self.assertEqual(dur_lo, dur_hi)                    # 时长不许变
        amp_lo = max(abs(s.to - HOME[s.joint]) for s in lo.segments)
        amp_hi = max(abs(s.to - HOME[s.joint]) for s in hi.segments)
        self.assertLess(amp_lo, amp_hi)                     # 幅度要变

    def test_eyes_lead_head(self):
        script = self.c.compile(self._out(emotion="alert", intensity=1.0, gesture="settle"))
        eyes = [s for s in script.segments if s.joint in ("J3", "J4")]
        head = [s for s in script.segments if s.joint in ("J1", "J2")]
        self.assertTrue(eyes and head)
        self.assertLess(min(s.t_start for s in eyes), min(s.t_start for s in head))
        self.assertGreaterEqual(min(s.t_start + s.dur for s in head)
                                - min(s.t_start + s.dur for s in eyes), 80)

    def test_t_ref_and_priority(self):
        s = self.c.compile(self._out(emotion="sad"))
        self.assertEqual(s.t_ref, "audio_start")
        self.assertEqual(s.priority, self.ad.priority("sad"))

    def test_bearing_applied(self):
        s = self.c.compile(self._out(emotion="recognize", intensity=1.0), bearing_deg=25.0)
        j1 = [x for x in s.segments if x.joint == "J1"]
        self.assertTrue(j1)
        self.assertAlmostEqual(max(x.to for x in j1), 25.0, places=1)

    def test_bearing_clamped(self):
        s = self.c.compile(self._out(emotion="recognize", intensity=1.0), bearing_deg=70.0)
        j1 = [x for x in s.segments if x.joint == "J1"]
        self.assertLessEqual(max(x.to for x in j1), 40.0)

    def test_no_travel_violation(self):
        for emo in self.ad.emotions:
            s = self.c.compile(self._out(emotion=emo, intensity=1.0))
            for seg in s.segments:
                t = JOINT_TABLE[seg.joint]
                self.assertGreaterEqual(seg.to, t["min"] - 1e-6, (emo, seg))
                self.assertLessEqual(seg.to, t["max"] + 1e-6, (emo, seg))

    def test_accents_on_sentence_boundaries(self):
        segs = self.c.accents([24000, 48000])
        self.assertEqual(len(segs), 2)             # 只给第 2 句加 accent
        self.assertTrue(all(s.joint == "J2" for s in segs))
        self.assertGreater(segs[0].t_start, 1000)

    def test_settle_skips_joints_already_at_base(self):
        out = self._out(emotion="idle", gesture="none")
        s = self.c.compile(out)
        settled = self.c.with_settle(s, 800, self.c.base_targets(out))
        self.assertEqual(len(settled.segments), len(s.segments))   # 不需要收势

    def test_settle_brings_arm_back(self):
        out = self._out(emotion="happy", gesture="none")
        s = self.c.compile(out)
        settled = self.c.with_settle(s, 900, self.c.base_targets(out))
        self.assertGreaterEqual(len(settled.segments), len(s.segments))

    def test_takeover_starts_from_actual_pose(self):
        s = self.c.compile(self._out(emotion="happy"))
        pose = {"J1": 12.0, "J2": 8.0}
        t = self.c.takeover(s, pose, transition_ms=80)
        first = {(x.joint, x.t_start): x.to for x in t.segments}
        self.assertEqual(first[("J1", 0)], 12.0)
        self.assertEqual(first[("J2", 0)], 8.0)


class TestPeakFactor(unittest.TestCase):
    """RFC-03：限速式必须是 dur ≥ 1.5·|Δ|/vmax，不能按平均值算（假绿）。"""

    def setUp(self):
        self.ad = ActionDict.load()

    def test_validator_catches_average_style_pass(self):
        import copy
        d = copy.deepcopy(self.ad.data)
        # 旧的 wave：Δ50°/400ms，平均 125°/s「合规」，峰值 187.5°/s 超限
        for s in d["gestures"]["wave"]["segments"]:
            s["to"] = "base+50" if s["to"] != "base" else "base"
        ad = ActionDict(d)
        errs = ad.validate()
        self.assertTrue(any("wave" in e and "1.5" in e for e in errs), errs)

    def test_rfc03_numbers_in_place(self):
        wave = self.ad.gestures["wave"]["segments"]
        self.assertEqual({s["to"] for s in wave}, {"base+38", "base"})
        self.assertEqual(sum(s["dur"] for s in wave), 1600)
        w3 = self.ad.gestures["wave3"]["segments"]
        self.assertEqual(sum(s["dur"] for s in w3), 2400)
        self.assertLessEqual(sum(s["dur"] for s in w3), 2500)      # FR-18
        rec = [s for s in self.ad.emotions["recognize"]["segments"] if s["joint"] == "J5"]
        self.assertEqual([s["dur"] for s in rec], [430, 430])
        self.assertEqual(max(s["t_start"] + s["dur"] for s in rec), 1310)
        ew = [s for s in self.ad.emotions["edge_warn"]["segments"] if s["joint"] == "J1"]
        self.assertEqual(ew[0]["dur"], 400)

    def test_peak_factor_constant(self):
        from walle.action_dict import PEAK_FACTOR
        self.assertEqual(PEAK_FACTOR, 1.5)


class TestLimiter(unittest.TestCase):
    def test_travel_clamp(self):
        segs = clamp_travel([Seg("J2", 90.0, 0, 500), Seg("J1", -200.0, 0, 500)])
        self.assertEqual([s.to for s in segs], [27.0, -77.0])

    def test_speed_stretch(self):
        # J1 从 0 到 77° 需要 77/120*1000 = 642ms
        segs = clamp_speed([Seg("J1", 77.0, 0, 100)])
        self.assertGreaterEqual(segs[0].dur, 642)

    def test_speed_uses_previous_pose(self):
        segs = clamp_speed([Seg("J2", 27.0, 0, 100)], prev={"J2": 0.0})
        self.assertGreaterEqual(segs[0].dur, 300)

    def test_concurrency_at_most_two_groups(self):
        segs = [Seg("J1", 10, 0, 300), Seg("J5", 30, 0, 300), Seg("J7", 10, 0, 300)]
        out = clamp_concurrency(segs, max_groups=2)
        groups = {(s.joint) for s in out if s.t_start == 0}
        self.assertLessEqual(len(groups), 2)

    def test_concurrency_no_drop(self):
        segs = [Seg("J1", 10, 0, 300), Seg("J5", 30, 0, 300), Seg("J7", 10, 0, 300)]
        out = clamp_concurrency(segs, max_groups=2)
        self.assertEqual(len(out), 3)               # 串行化，不丢动作


if __name__ == "__main__":
    unittest.main()
