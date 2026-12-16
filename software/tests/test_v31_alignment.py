"""v3.1 基线回改的守卫测试。

1. 已废弃的"前缘余量"字段（I2 v1.2 偏移 45）在代码 / 契约 / 文档里**零命中**。
   注意：本文件用拼接串构造该词，所以扫到自己也不会命中（白名单额外排除自己）。
2. 桌型预设只允许"分类 + 限速"，不许夹带任何距离阈值，也不许引用 ToF 判据。
3. ToF 状态只允许 `tof_min_mm` / `tof_ref_mm` 两个量，255 语义固定。
"""

import json
import unittest
from pathlib import Path

SOFTWARE = Path(__file__).resolve().parents[1]
WORKSPACE = SOFTWARE.parent
CONTRACTS = SOFTWARE / "contracts"
SHARED_CONTRACTS = WORKSPACE / "contracts"
DOC = WORKSPACE / "perception-design.md"

RETIRED = "edge" + "_clear"                  # 拼接，勿改成字面量
PRESET_KEYS = {"category", "v_max_mm_s", "allow_move", "allow_spin", "note"}
FORBIDDEN_IN_PRESET = ("tof", "edge", "dist", "thresh", "mm_th", "adc")


def load(p: Path) -> dict:
    return json.loads(p.read_text(encoding="utf-8"))


class TestRetiredField(unittest.TestCase):
    """扫"我的产物"：software 全部 + 我交付的契约镜像 + 设计文档。

    共享目录里还有别人产出的文件（固件/协议），不归本测试管——它们命中不代表
    算法侧没改完，所以镜像目录只扫与 software/contracts 同名的那几个。
    """

    def test_zero_hits(self):
        files = [p for p in SOFTWARE.rglob("*")
                 if p.is_file() and p.suffix in {".py", ".md", ".json", ".yaml", ".yml", ".jsonl"}
                 and "__pycache__" not in p.parts]
        for p in CONTRACTS.iterdir():
            if p.is_file():
                files.append(p)
                twin = SHARED_CONTRACTS / p.name
                if twin.exists():
                    files.append(twin)
        if DOC.exists():
            files.append(DOC)
        hits = [str(p) for p in files
                if p.resolve() != Path(__file__).resolve()
                and RETIRED in p.read_text(encoding="utf-8", errors="ignore")]
        self.assertEqual(hits, [], f"命中废弃字段：{hits}")
        self.assertGreater(len(files), 20, "扫描范围不对，别把断言跑空")


class TestTablePresets(unittest.TestCase):
    def setUp(self):
        self.doc = load(CONTRACTS / "table_presets_v1.json")

    def test_two_copies_identical(self):
        shared = SHARED_CONTRACTS / "table_presets_v1.json"
        if shared.exists():
            self.assertEqual(load(shared), self.doc)

    def test_only_category_and_speed(self):
        for name, p in self.doc["presets"].items():
            self.assertEqual(set(p), PRESET_KEYS, name)
            self.assertIn(p["category"], self.doc["categories"], name)
            for bad in FORBIDDEN_IN_PRESET:
                self.assertFalse([k for k in p if bad in k.lower()],
                                 f"{name} 夹带了判据字段 {bad}")

    def test_zero_speed_means_no_move(self):
        for name, p in self.doc["presets"].items():
            self.assertEqual(p["v_max_mm_s"] == 0, not p["allow_move"], name)

    def test_default_site_preset(self):
        p = self.doc["presets"]["light_wood"]
        self.assertEqual(p["category"], "solid")
        self.assertEqual(p["v_max_mm_s"], 110)
        self.assertTrue(p["allow_spin"])


class TestLocalCommands(unittest.TestCase):
    def setUp(self):
        self.cmds = load(CONTRACTS / "local_commands_v1.json")["commands"]

    def test_motion_preconditions_are_v31(self):
        stale = {"tof_clear_150mm", "all_ground", "ir_mask_all5"}
        for cid, c in self.cmds.items():
            pre = set(c.get("precond") or [])
            self.assertFalse(pre & stale, f"{cid} 仍在用旧前置条件 {pre & stale}")

    def test_forward_has_step_cap(self):
        c1 = self.cmds["C1"]
        self.assertEqual(c1["max_step_mm"], 200)
        self.assertIn("down_all8_green", c1["precond"])
        self.assertIn("no_edge_event_30s", c1["precond"])
        self.assertIn("tof_ref_learned", c1["precond"])

    def test_eight_commands_intact(self):
        self.assertEqual(sorted(self.cmds), [f"C{i}" for i in range(1, 9)])


class TestInterfaceNames(unittest.TestCase):
    def test_robot_state_uses_two_tof_quantities(self):
        src = (SHARED_CONTRACTS / "perception_iface.py").read_text(encoding="utf-8")
        self.assertIn("tof_min_mm: int", src)
        self.assertIn("tof_ref_mm: int", src)
        self.assertIn("ir_mask: int", src)
        self.assertNotIn("tof_mm: tuple", src)

    def test_doc_uses_same_names(self):
        text = DOC.read_text(encoding="utf-8")
        for must in ("tof_min_mm", "tof_ref_mm", "ir_mask", "v_max_mm_s", "category"):
            self.assertIn(must, text, must)
        self.assertIn("255", text)
        # v1.0 的判据列必须已删除
        self.assertNotIn("突增判据", text)
        self.assertNotIn("IR(ADC)", text)


if __name__ == "__main__":
    unittest.main()
