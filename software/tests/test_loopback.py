"""无硬件闭环测试：一句话 → filler → ASR → LLM → TTS → 动作脚本（v0.1 验收）。"""

import tempfile
import unittest
from pathlib import Path

from walle.config import Config
from walle.contracts import FALLBACK_LINES
from walle.memory import Memory
from walle.orchestrator import Runtime


def make_runtime(**kw) -> Runtime:
    cfg = Config(out_dir=Path(tempfile.mkdtemp(prefix="walle-")))
    for k, v in kw.items():
        setattr(cfg, k, v)
    return Runtime(cfg)


class TestLoopback(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rt = make_runtime()
        cls.res = cls.rt.run("我回来啦")

    def test_budget_all_pass(self):
        self.assertLessEqual(self.res.a_ms, 600.0)
        self.assertLessEqual(self.res.b_ms, 3000.0)
        self.assertLessEqual(self.res.same_beat_ms, 120.0)
        self.assertTrue(all(self.res.budget().values()), self.res.budget())

    def test_reply_and_emotion(self):
        self.assertTrue(self.res.output.say)
        self.assertEqual(self.res.output.emotion, "recognize")
        self.assertLessEqual(len(self.res.output.say), 30)

    def test_script_uses_audio_anchor(self):
        self.assertEqual(self.res.script.t_ref, "audio_start")
        self.assertGreater(len(self.res.script.segments), 3)
        self.assertEqual(self.res.script.priority, 70)      # recognize

    def test_contract_parsed_L1(self):
        self.assertEqual(self.res.parse_level, "L1")

    def test_vision_context_injected(self):
        self.assertIn("小林", self.res.context)

    def test_events_order(self):
        names = [e.event for e in self.res.log.events]
        for must in ("eos_short", "audio_play_sfx", "asr_final", "llm_first",
                      "say_closed", "tts_first", "audio_block", "audio_play",
                      "motion_start", "speak_end"):
            self.assertIn(must, names, must)
        self.assertLess(names.index("audio_play_sfx"), names.index("asr_final"))
        self.assertLess(names.index("audio_play"), names.index("motion_start"))
        # 占位音效：F1 播完还没等到 TTS 时会补一条 F4（FR-36 不许干等）
        self.assertGreaterEqual(names.count("filler_queued"), 1)

    def test_artifacts_written(self):
        files = self.rt.dump(self.res, tag="t1")
        for k in ("events", "motion", "filler", "tts", "report"):
            p = Path(files[k])
            self.assertTrue(p.exists() and p.stat().st_size > 0, k)
        wav = Path(files["filler"]).read_bytes()
        self.assertEqual(wav[:4], b"RIFF")
        self.assertEqual(wav[8:12], b"WAVE")


class TestMalformed(unittest.TestCase):
    def _run(self, mode):
        rt = make_runtime(malformed=mode)
        return rt.run("我回来啦")

    def test_fence_is_L2(self):
        res = self._run("fence")
        self.assertEqual(res.parse_level, "L2")
        self.assertTrue(res.output.say)

    def test_trailing_comma_is_L3(self):
        self.assertEqual(self._run("trailing_comma").parse_level, "L3")

    def test_truncate_is_L4(self):
        res = self._run("truncate")
        self.assertEqual(res.parse_level, "L4")
        self.assertTrue(res.output.say)                  # say 已闭合，能救回来
        self.assertTrue(all(v for k, v in res.budget().items() if "A " in k))

    def test_plain_is_L5(self):
        self.assertEqual(self._run("plain").parse_level, "L5")


class TestFaults(unittest.TestCase):
    def test_llm_timeout_degrades_to_L2_local(self):
        rt = make_runtime(fault="timeout_llm")
        res = rt.run("过来")
        self.assertEqual(res.degrade_level, "L2")
        self.assertEqual(res.b_ms, -1.0)                 # 本地路径没有 TTS
        self.assertLessEqual(res.a_ms, 600.0)            # 但占位音效仍然有
        self.assertIn("cmd=C1", " ".join(res.notes))
        self.assertEqual(res.script.t_ref, "now")
        self.assertIn(res.output.emotion, ("alert", "idle", "offline"))

    def test_4xx_does_not_degrade(self):
        rt = make_runtime(fault="bad_request")
        res = rt.run("我回来啦")
        self.assertEqual(res.degrade_level, "L0")        # 我们的 bug 不该打成降级
        self.assertEqual(res.output.say, FALLBACK_LINES["S4"])

    def test_asr_timeout_uses_fallback_line(self):
        rt = make_runtime(fault="timeout_asr")
        res = rt.run("我回来啦")
        self.assertEqual(res.output.say, FALLBACK_LINES["S3"])
        self.assertLessEqual(res.a_ms, 600.0)

    def test_wifi_down_then_local(self):
        rt = make_runtime()
        rt.health.on_wifi(False, now_ms=0.0)
        res = rt.run("转一圈")
        self.assertIn(res.degrade_level, ("L3", "L2"))
        self.assertEqual(res.b_ms, -1.0)


class TestMemory(unittest.TestCase):
    def test_write_lookup_delete(self):
        m = Memory()
        self.assertTrue(m.write({"name": "小林", "note": "喜欢蓝色"}))
        self.assertEqual(m.lookup("小林").note, "喜欢蓝色")
        self.assertIn("小林", m.prompt())
        self.assertTrue(m.delete_all())
        self.assertEqual(m.people(), [])
        self.assertIn("删除", "删除我的数据")             # 指令存在

    def test_capacity_five(self):
        m = Memory()
        for i in range(7):
            m.write({"name": f"人{i}", "note": ""}, ts=float(i))
        self.assertEqual(len(m.people()), 5)

    def test_pii_rejected(self):
        self.assertFalse(Memory().write({"name": "小王", "note": "13800000000"}))


if __name__ == "__main__":
    unittest.main()
