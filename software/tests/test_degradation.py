"""降级状态机测试（perception-design.md §7.1 的三条防抖规则）。"""

import unittest

from walle.cloud.health import CAPABILITIES, DegradationController, RetryPolicy
from walle.events import EventLog
from walle.local_commands import LocalCommands


class TestRules(unittest.TestCase):
    def setUp(self):
        self.log = EventLog()
        self.h = DegradationController(log=self.log)

    def test_single_failure_is_L1(self):
        self.assertEqual(self.h.report("llm", False, "timeout", now_ms=0), "L1")
        self.assertEqual(self.h.report("llm", True, "ok", now_ms=100), "L0")

    def test_three_consecutive_is_L2(self):
        now = 0
        for _ in range(3):
            now += 400
            self.h.report("llm", False, "5xx", now_ms=now)
        self.assertEqual(self.h.level, "L2")
        self.assertFalse(self.h.allows("llm"))
        self.assertFalse(self.h.allows("camera"))
        self.assertTrue(self.h.allows("filler"))

    def test_4xx_never_degrades(self):
        for i in range(10):
            self.h.report("llm", False, "4xx", now_ms=i * 100)
        self.assertEqual(self.h.level, "L0")
        self.assertTrue(self.h.allows("llm"))
        self.assertGreaterEqual(self.log.count("health_ignored"), 10)

    def test_recovery_needs_three_spaced_probes(self):
        for i in range(3):
            self.h.report("llm", False, "timeout", now_ms=i * 10)
        self.assertEqual(self.h.level, "L2")
        # 间隔不足 → 不计数
        self.h.report("tts", True, "ok", now_ms=100)
        self.h.report("tts", True, "ok", now_ms=200)
        self.assertEqual(self.h.level, "L2")
        # 间隔 2s → 3 次成功
        for t in (2100, 4200, 6300):
            self.h.report("tts", True, "ok", now_ms=t)
        self.assertEqual(self.h.level, "L0")

    def test_network_drop_is_L3(self):
        self.assertEqual(self.h.on_wifi(False, now_ms=0), "L3")
        self.assertFalse(self.h.allows("vision"))
        self.assertEqual(CAPABILITIES["L3"]["move_limit_mm"], 100)

    def test_wifi_up_does_not_jump_to_L0(self):
        self.h.on_wifi(False, now_ms=0)
        self.h.on_wifi(True, now_ms=100)
        self.assertEqual(self.h.level, "L3")       # 去抖：不能一闪就回

    def test_l2_to_l4_not_skipped(self):
        for i in range(3):
            self.h.report("asr", False, "conn", now_ms=i)
        self.assertEqual(self.h.level, "L2")
        self.assertEqual(self.h.force_l4("演练", now_ms=10), "L4")
        self.assertEqual(CAPABILITIES["L4"]["local_cmds"],
                         "4 条（停/睡觉/起来/过来）")

    def test_capability_matrix_consistent(self):
        for lvl, cap in CAPABILITIES.items():
            self.assertIn("move_limit_mm", cap, lvl)
            if lvl in ("L2", "L3", "L4"):
                self.assertFalse(cap["llm"], lvl)
                self.assertFalse(cap["tts"], lvl)
                self.assertTrue(cap["filler"], lvl)


class TestRetry(unittest.TestCase):
    def test_backoff_schedule(self):
        self.assertEqual(list(RetryPolicy()), [300, 900])


class TestKeywordFallback(unittest.TestCase):
    def setUp(self):
        self.cmds = LocalCommands.load()

    def test_all_eight_commands(self):
        cases = {"过来": "C1", "转一圈": "C2", "看看我": "C3", "挥手": "C4",
                 "停下": "C5", "睡觉": "C6", "起床": "C7", "你好": "C8"}
        for text, want in cases.items():
            cid, score = self.cmds.match(text)
            self.assertEqual(cid, want, f"{text} → {cid}")
            self.assertGreater(score, 0.9)

    def test_colloquial_variants(self):
        for text, want in (("你过来呀", "C1"), ("转个圈给我看", "C2"),
                           ("你看我一眼", "C3"), ("别动了", "C5"),
                           ("睡吧", "C6"), ("醒醒", "C7"), ("嗨", "C8")):
            cid, _ = self.cmds.match(text)
            self.assertEqual(cid, want, text)

    def test_unknown(self):
        cid, score = self.cmds.match("今天天气怎么样")
        self.assertIsNone(cid)
        self.assertLess(score, 0.62)

    def test_l4_subset(self):
        self.assertEqual(self.cmds.subset("L4"), ["C5", "C6", "C7", "C1"])
        self.assertEqual(len(self.cmds.subset("L2")), 8)


if __name__ == "__main__":
    unittest.main()
