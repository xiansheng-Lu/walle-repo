"""契约解析测试：5 级容错 + 校验 + 清洗（对应 perception-design.md §4.2）。"""

import unittest

from walle.contract_parser import StreamingSayExtractor, parse, sanitize_say, split_sentences


class TestLevels(unittest.TestCase):
    def test_L1_plain_json(self):
        raw = ('{"v":1,"say":"你回来啦。","emotion":"happy","intensity":0.7,'
               '"gaze":"user_face","gesture":"wave","move":"none"}')
        pr = parse(raw)
        self.assertEqual(pr.level, "L1")
        self.assertEqual(pr.output.emotion, "happy")
        self.assertEqual(pr.output.gesture, "wave")

    def test_L2_fence(self):
        raw = '```json\n{"say":"嗯嗯。","emotion":"listen"}\n```'
        self.assertEqual(parse(raw).level, "L2")
        self.assertEqual(parse(raw).output.say, "嗯嗯。")

    def test_L2_prefix_chatter(self):
        raw = '好的，这是结果：{"say":"我在呢。","emotion":"alert"} 希望有帮助'
        pr = parse(raw)
        self.assertEqual(pr.level, "L2")
        self.assertEqual(pr.output.emotion, "alert")

    def test_L3_trailing_comma(self):
        raw = '{"say":"好呀。","emotion":"happy",}'
        pr = parse(raw)
        self.assertEqual(pr.level, "L3")
        self.assertEqual(pr.output.say, "好呀。")

    def test_L3_chinese_quotes(self):
        raw = '{“v”:1,“say”:“嗯嗯。”,“emotion”:“happy”}'
        pr = parse(raw)
        self.assertIn(pr.level, ("L3",))
        self.assertEqual(pr.output.emotion, "happy")

    def test_L3_capital_true(self):
        raw = '{"say":"嗨。","emotion":"happy","memory_write":None}'
        pr = parse(raw)
        self.assertEqual(pr.level, "L3")
        self.assertEqual(pr.output.say, "嗨。")

    def test_L4_truncated_after_say(self):
        raw = '{"v":1,"say":"你回来啦。","emotion":"happy","inten'
        pr = parse(raw)
        self.assertEqual(pr.level, "L4")
        self.assertEqual(pr.output.say, "你回来啦。")
        self.assertIn("partial_json:say_only", pr.notes)

    def test_L5_plain_text(self):
        pr = parse("你回来啦。我一直在等你。")
        self.assertEqual(pr.level, "L5")
        self.assertTrue(pr.output.say)

    def test_fallback_empty(self):
        pr = parse("")
        self.assertEqual(pr.level, "fallback")
        self.assertTrue(pr.output.say)          # 任何情况下都要有话说
        self.assertEqual(pr.output.emotion, "confused")


class TestSanitize(unittest.TestCase):
    def test_truncate_30_chars(self):
        s, notes = sanitize_say("一" * 80)
        self.assertLessEqual(len(s), 30)
        self.assertIn("truncate_chars", notes)

    def test_truncate_2_sentences(self):
        s, notes = sanitize_say("第一句。第二句！第三句？")
        self.assertIn("truncate_sentences", notes)
        self.assertEqual(len(split_sentences(s)), 2)
        self.assertNotIn("第三句", s)

    def test_strip_markdown(self):
        s, _ = sanitize_say("**你好**  `代码`\n- 列表\n1. 编号")
        for ch in ("*", "`", "-"):
            self.assertNotIn(ch, s)

    def test_blacklist(self):
        for bad in ("作为一个AI，我很乐意", "很高兴为您服务", "抱歉，我无法完成"):
            s, notes = sanitize_say(bad)
            self.assertEqual(s, "", bad)
            self.assertIn("blacklist", notes)

    def test_empty_say_gets_fallback(self):
        pr = parse('{"v":1,"say":"","emotion":"happy"}')
        self.assertTrue(pr.output.say)
        self.assertEqual(pr.output.emotion, "confused")


class TestWhitelist(unittest.TestCase):
    def test_emotion_fallback_map(self):
        cases = {"neutral": "idle", "excited": "happy", "angry": "idle",
                 "surprised": "alert", "sorry": "sad", "nonsense": "idle"}
        for raw, want in cases.items():
            pr = parse('{"say":"嗯。","emotion":"%s"}' % raw)
            self.assertEqual(pr.output.emotion, want, raw)

    def test_gaze_and_move_fallback(self):
        pr = parse('{"say":"嗯。","emotion":"idle","gaze":"sky","move":"forward_slow"}')
        self.assertEqual(pr.output.gaze, "user_face")
        self.assertEqual(pr.output.move, "forward")

    def test_internal_gesture_rejected(self):
        pr = parse('{"say":"嗯。","emotion":"happy","gesture":"wave3"}')
        self.assertEqual(pr.output.gesture, "wave")
        self.assertIn("internal_gesture_rejected:wave3->wave", pr.notes)

    def test_intensity_clamped(self):
        self.assertEqual(parse('{"say":"嗯。","emotion":"idle","intensity":0}').output.intensity, 0.1)
        self.assertEqual(parse('{"say":"嗯。","emotion":"idle","intensity":9}').output.intensity, 1.0)
        self.assertEqual(parse('{"say":"嗯。","emotion":"idle","intensity":"x"}').output.intensity, 0.6)

    def test_extra_fields_dropped(self):
        """模型幻觉出关节角度时必须被丢掉（架构 A9）。"""
        pr = parse('{"say":"嗯。","emotion":"happy","joint_angle":40,"J1":30}')
        self.assertFalse(hasattr(pr.output, "joint_angle"))
        self.assertEqual(pr.output.to_dict().get("joint_angle"), None)

    def test_memory_pii_filtered(self):
        pr = parse('{"say":"嗯。","emotion":"idle","memory_write":'
                   '{"name":"小林","note":"电话13800000000"}}')
        self.assertIsNone(pr.output.memory_write)

    def test_memory_name_truncated(self):
        pr = parse('{"say":"嗯。","emotion":"idle","memory_write":'
                   '{"name":"一二三四五六七八九十","note":"喜欢蓝色"}}')
        self.assertLessEqual(len(pr.output.memory_write["name"]), 8)

    def test_no_crash_on_garbage(self):
        for raw in ("{", "}", "null", "[]", "123", "{\"say\":", "<<<>>>", "\x00"):
            pr = parse(raw)
            self.assertTrue(pr.output.say)


class TestStreaming(unittest.TestCase):
    def test_say_closes_before_emotion(self):
        ex = StreamingSayExtractor()
        self.assertIsNone(ex.feed('{"v":1,"say":"你回来'))
        got = ex.feed('啦。","emotion":"happy"}')
        self.assertEqual(got, "你回来啦。")
        self.assertEqual(ex.buf, '{"v":1,"say":"你回来啦。","emotion":"happy"}')

    def test_no_double_emit(self):
        ex = StreamingSayExtractor()
        ex.feed('{"say":"嗯。"}')
        self.assertIsNone(ex.feed('"emotion":"happy"}'))

    def test_say_with_escaped_quote(self):
        ex = StreamingSayExtractor()
        self.assertEqual(ex.feed('{"say":"他说\\"好\\"。"}'), '他说\\"好\\"。')


if __name__ == "__main__":
    unittest.main()
