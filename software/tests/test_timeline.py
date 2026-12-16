"""音频时基与同步测试（perception-design.md §5.4）。"""

import unittest

from walle.action_compiler import ActionCompiler
from walle.action_dict import ActionDict
from walle.clock import VirtualClock
from walle.contracts import ModelOutput
from walle.events import EventLog
from walle.mcu.fake_mcu import FakeMCU
from walle.timeline import AudioTimeline, SampleClock, same_beat_offset_ms


class TestAudioTimeline(unittest.TestCase):
    def test_sentence_samples_and_ms(self):
        tl = AudioTimeline()
        tl.add_sentence(1920)          # 960 samples = 40ms
        tl.add_sentence(3840)          # 1920 samples = 80ms
        self.assertEqual(tl.sentence_samples, [960, 1920])
        self.assertAlmostEqual(tl.ms(), 120.0, places=3)
        self.assertEqual(tl.accent_ms(), [40, 80])

    def test_sample_clock(self):
        c = SampleClock()
        self.assertIsNone(c.now_ms())
        c.start(1_000_000)
        c.consume(24000)
        self.assertAlmostEqual(c.elapsed_ms, 1000.0, places=3)
        self.assertAlmostEqual(c.now_ms(), 1000.0, places=3)

    def test_same_beat_offset(self):
        self.assertAlmostEqual(same_beat_offset_ms(1_020_000, 1_000_000), 20.0)


class TestFakeMCUAnchor(unittest.TestCase):
    def setUp(self):
        self.clock = VirtualClock()
        self.log = EventLog()
        self.mcu = FakeMCU(self.clock, self.log)
        ad = ActionDict.load()
        self.script = ActionCompiler(ad).compile(
            ModelOutput(v=1, say="嗯。", emotion="alert", intensity=1.0), t_ref="audio_start")

    def test_motion_waits_for_audio(self):
        self.mcu.load_script(self.script)
        self.clock.sleep_ms(500)
        self.mcu.advance(500)
        self.assertIsNone(self.mcu.t_audio0_ms)
        self.assertIsNone(self.log.first_ts("motion_start"))
        with self.assertRaises(AssertionError):
            self.mcu.assert_audio_anchor()

    def test_motion_starts_with_audio(self):
        self.mcu.load_script(self.script)
        self.clock.sleep_ms(100)
        self.mcu.feed_audio(b"\x00\x00" * 960 * 5)      # 200ms 音频
        self.mcu.mark_eos()
        self.mcu.advance(400)
        play = self.log.first_ts("audio_play")
        mo = self.log.first_ts("motion_start")
        self.assertIsNotNone(play)
        self.assertIsNotNone(mo)
        self.assertLessEqual(same_beat_offset_ms(mo, play), 40.0)
        self.mcu.assert_audio_anchor()
        self.assertEqual(self.mcu.underruns, 0)
        self.assertIsNotNone(self.log.first_ts("speak_end"))

    def test_underrun_does_not_desync_but_stalls(self):
        """只给 40ms 音频，跑 400ms：动作只走到音频推进的位置，不会"抢跑"。"""
        self.mcu.load_script(self.script)
        self.mcu.feed_audio(b"\x00\x00" * 960)
        self.mcu.advance(400)
        self.assertGreater(self.mcu.underruns, 0)
        self.assertAlmostEqual(self.mcu.played_samples, 960, places=0)
        # 动作时基 = 音频时基：只推进了 40ms，所以还没到位
        self.assertLess(abs(self.mcu.pos["J2"] - 27.0), 20.0)

    def test_travel_guard(self):
        self.mcu.feed_audio(b"\x00\x00" * 960 * 50)
        self.mcu.load_script(self.script)
        for t in range(50):
            self.clock.sleep_ms(20)
            self.mcu.advance(20 + (t * 0))
        self.mcu.advance(3000)
        self.mcu.assert_travel()


class TestNoAudioPath(unittest.TestCase):
    def test_now_ref_runs_without_audio(self):
        clock, log = VirtualClock(), EventLog()
        mcu = FakeMCU(clock, log)
        ad = ActionDict.load()
        script = ActionCompiler(ad).compile(
            ModelOutput(v=1, say="嗯。", emotion="happy", intensity=1.0), t_ref="now")
        mcu.load_script(script)
        clock.sleep_ms(600)
        mcu.advance(600)
        self.assertIsNotNone(log.first_ts("motion_start"))
        mcu.assert_audio_anchor()


if __name__ == "__main__":
    unittest.main()
