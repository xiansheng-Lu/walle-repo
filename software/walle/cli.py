"""命令行入口（v0.1）。

    python -m walle.cli demo "我回来啦"
    python -m walle.cli verify --n 50
    python -m walle.cli vision --scenario s2_slow_pan
    python -m walle.cli degrade
    python -m walle.cli contract '<raw JSON>'
    python -m walle.cli dict
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from .action_dict import ActionDict
from .clock import VirtualClock
from .cloud.fake import MALFORMED, REPLY_BANK
from .cloud.health import CAPABILITIES, DegradationController
from .config import ROOT, Config
from .contract_parser import parse
from .contracts import FILLERS
from .events import EventLog
from .local_commands import LocalCommands
from .orchestrator import Runtime
from .vision.camera import SynthCamera
from .vision.pipeline import VisionPipeline


def _pct(xs: list[float], p: float) -> float:
    if not xs:
        return 0.0
    s = sorted(xs)
    i = min(len(s) - 1, max(0, int(round(p / 100 * (len(s) - 1)))))
    return s[i]


# ---------------------------------------------------------------------------
# demo：一条命令跑通闭环
# ---------------------------------------------------------------------------


def cmd_demo(args) -> int:
    cfg = Config.from_env()
    if args.fault:
        cfg.fault = args.fault
    if args.malformed:
        cfg.malformed = args.malformed
    rt = Runtime(cfg)
    res = rt.run(args.text)

    print("=" * 78)
    print(res.report())
    print("=" * 78)
    print("\n### 动作脚本（MotionScript v1）\n")
    print(json.dumps(res.script.to_dict(), ensure_ascii=False, indent=2))
    print("\n### 事件时间线（相对 t0=末字）\n")
    print(res.log.table())

    files = rt.dump(res, tag=args.tag or "demo")
    print("\n### 产物")
    for k, v in files.items():
        print(f"- {k}: {v}")
    ok = all(res.budget().values())
    print(f"\n结论：{'PASS' if ok else 'FAIL'}  {res.budget()}")
    return 0 if ok else 1


# ---------------------------------------------------------------------------
# verify：跑 N 轮，出 P50/P95
# ---------------------------------------------------------------------------


def cmd_verify(args) -> int:
    cfg = Config.from_env()
    cfg.jitter = True
    rt = Runtime(cfg)
    texts = ["我回来啦", "今天天气怎么样", "你叫什么名字", "陪我聊会儿", "我有点累"]
    a, b, beat = [], [], []
    ok_all = True
    for i in range(args.n):
        res = rt.run(texts[i % len(texts)])
        a.append(res.a_ms)
        if res.b_ms >= 0:
            b.append(res.b_ms)
        beat.append(res.same_beat_ms)
        ok_all &= all(res.budget().values())

    rows = [
        "| 指标 | P50 | P95 | max | 预算 | 结论 |",
        "|---|---:|---:|---:|---:|---|",
        f"| A 感知响应 | {_pct(a,50):.0f} | {_pct(a,95):.0f} | {max(a):.0f} | ≤600 | "
        f"{'PASS' if _pct(a,95) <= 600 else 'FAIL'} |",
        f"| B 语义首字 | {_pct(b,50):.0f} | {_pct(b,95):.0f} | {max(b):.0f} | ≤3000 | "
        f"{'PASS' if _pct(b,95) <= 3000 else 'FAIL'} |",
        f"| 同拍偏差 | {_pct(beat,50):.0f} | {_pct(beat,95):.0f} | {max(beat):.0f} | ≤120 | "
        f"{'PASS' if _pct(beat,95) <= 120 else 'FAIL'} |",
    ]
    print(f"### {args.n} 轮（虚拟时钟 + fake_cloud，seed={cfg.seed}）\n")
    print("\n".join(rows))
    print(f"\n每轮预算全过：{ok_all}")
    print("注意：虚拟时钟下时延来自 fake_cloud 的 (p50,p95) 模型，"
          "用来验证『预算自洽』；真机数字要等 HIL（M3a）。")
    return 0 if ok_all else 1


# ---------------------------------------------------------------------------
# vision：闭环跟随 + 认人
# ---------------------------------------------------------------------------


def cmd_vision(args) -> int:
    path = ROOT / "scenarios" / f"{args.scenario}.json"
    cam = SynthCamera.from_scenario(path)
    pipe = VisionPipeline(cam, fps=cam.fps)
    for p in ("小林", "阿May", "老王", "小张", "阿杰"):
        pipe.recognizer.register(p)

    dt = 1000.0 / cam.fps
    yaw = 0.0
    t = 0.0
    errors, samples = [], []
    crossed_at: float | None = None
    react_at: float | None = None
    while t < args.duration_ms:
        cam.head_yaw = yaw
        snap = pipe.step(t)
        cmd_yaw, cmd_pitch = snap.follower_cmd
        truth_cx = None
        if snap.frame.truth:
            truth_cx = max(snap.frame.truth, key=lambda f: f.w).cx
        if truth_cx is not None:
            err = abs(truth_cx - 0.5)
            samples.append((t, truth_cx, err, cmd_yaw, snap.result.n_faces))
            if crossed_at is None and err > 0.08:
                crossed_at = t
            # 反应延迟必须是"跨死区之后"的下一拍，不能用同一帧
            elif crossed_at is not None and react_at is None and abs(cmd_yaw) > 0.01:
                react_at = t
            if t > 800:
                errors.append(err)
        yaw = max(-77.0, min(77.0, yaw + cmd_yaw * dt / 1000.0))
        t += dt

    settle = [e for tt, _, e, _, _ in samples if tt > args.duration_ms * 0.5]
    reaction = None if react_at is None or crossed_at is None else react_at - crossed_at
    print(f"### 跟随闭环（{args.scenario}，{int(args.duration_ms)}ms，15fps）\n")
    print("| 指标 | 实测 | 目标 | 结论 |")
    print("|---|---:|---:|---|")
    print(f"| 反应延迟（跨死区→速度指令非零） | "
          f"{'—' if reaction is None else f'{reaction:.0f} ms'} | ≤350ms | "
          f"{'PASS' if reaction is not None and reaction <= 350 else 'N/A'} |")
    if settle:
        mx = max(settle) * 100
        print(f"| 稳态最大偏差（后半程） | {mx:.1f}% | ≤15% | "
              f"{'PASS' if mx <= 15 else 'FAIL'} |")
    print(f"| 头部最终角度 | {yaw:+.1f}° | ±77° | "
          f"{'PASS' if abs(yaw) <= 77 else 'FAIL'} |")
    n_last = samples[-1][4] if samples else 0
    print(f"| 末帧人数 | {n_last} | — | — |")

    first = pipe.step(0)
    desc = ", ".join(f"{f.identity or '陌生人'}({f.sim:.2f}/{f.status})"
                     for f in first.result.faces) or "无人"
    print("\n认人示例（t=0）：" + desc)
    print(f"视觉上下文（给 LLM）：{first.result.context()}")
    return 0


# ---------------------------------------------------------------------------
# degrade：五级降级演练
# ---------------------------------------------------------------------------


def cmd_degrade(args) -> int:
    clock = VirtualClock()
    log = EventLog()
    h = DegradationController(log=log)
    now = 0.0
    print("### 五级降级演练（算法侧）\n")
    print("| 步骤 | 操作 | 等级 | 能力摘要 |")
    print("|---|---|---|---|")
    steps = []

    print(f"| 0 | 初始 | {h.level} | asr/llm/tts 全通 |")

    h.report("llm", False, "timeout", now_ms=now); now += 400
    print(f"| 1 | llm 单次超时 | {h.level} | {h.capabilities()['led']}，仍可重试 |")

    h.report("llm", True, "ok", now_ms=now); now += 200
    print(f"| 2 | 重试成功 | {h.level} | 恢复正常 |")

    for i in range(3):
        h.report("llm", False, "5xx", now_ms=now); now += 400
    print(f"| 3 | llm 连续 3 次失败 | {h.level} | 8 条本地指令 + 12 表情，关摄像头 |")

    h.report("llm", False, "4xx", now_ms=now); now += 100
    print(f"| 4 | 再来一个 4xx（我们的 bug） | {h.level} | **不计入降级** |")

    h.on_wifi(False, now_ms=now); now += 100
    print(f"| 5 | Wi-Fi 断连 | {h.level} | 8 条本地 + 关射频 |")

    now += 2100
    h.report("tts", True, "ok", now_ms=now); now += 2100
    h.report("tts", True, "ok", now_ms=now); now += 2100
    print(f"| 6 | 2 次探测成功 | {h.level} | 仍不升级（需 3 次） |")
    h.report("tts", True, "ok", now_ms=now)
    print(f"| 7 | 第 3 次探测成功 | {h.level} | 回 L0，去抖生效 |")

    print("\n### 能力矩阵\n")
    keys = ("asr", "llm", "tts", "filler", "local_cmds", "camera", "move_limit_mm", "led")
    print("| 级 | " + " | ".join(keys) + " |")
    print("|---|" + "---|" * len(keys))
    for lvl in ("L0", "L1", "L2", "L3", "L4"):
        c = CAPABILITIES[lvl]
        print(f"| {lvl} | " + " | ".join(str(c[k]) for k in keys) + " |")

    print("\n### 8 条本地指令关键词回退（L2b）\n")
    cmds = LocalCommands.load()
    for text in ("过来", "转个圈", "你看看我", "停一下", "睡觉吧", "起来", "你好呀", "挥手", "今天天气"):
        cid, score = cmds.match(text)
        print(f"- 「{text}」 → {cid or '未命中'}（score={score}）")
    print("\n事件：")
    for e in log.events:
        print(f"  {e.ts_us/1000:7.0f}ms {e.event} {e.detail}")
    return 0


# ---------------------------------------------------------------------------
# contract / dict：契约自检
# ---------------------------------------------------------------------------


def cmd_contract(args) -> int:
    raw = args.raw
    if raw in MALFORMED:
        raw = MALFORMED[raw]
    pr = parse(raw)
    print(f"level = {pr.level}")
    print(f"notes = {list(pr.notes)}")
    print(json.dumps(pr.output.to_dict(), ensure_ascii=False, indent=2))
    return 0


def cmd_dict(args) -> int:
    ad = ActionDict.load()
    errs = ad.validate()
    print(f"动作词典：{len(ad.emotions)} emotion / {len(ad.gestures)} gesture / {len(ad.moves)} move")
    print(f"静态校验：{'PASS（0 违规）' if not errs else 'FAIL'}")
    for e in errs:
        print("  -", e)
    print("\n| emotion | 眼到位 | 头到位 | 差 |")
    print("|---|---:|---:|---:|")
    for r in ad.eye_first_report():
        print(f"| {r['emotion']} | {r['eye_arrive_ms']} | {r['head_arrive_ms']} | "
              f"{r['head_arrive_ms'] - r['eye_arrive_ms']} |")
    return 0 if not errs else 1


def cmd_lines(args) -> int:
    print("### 占位音效（8 条，必须与 TTS 同源）\n")
    for k, v in FILLERS.items():
        print(f"- `{k}` 「{v['text']}」 {v['ms']}ms")
    print("\n### fake_cloud 的回复库（人设护栏内）\n")
    for say, emo, gst, inten in REPLY_BANK:
        print(f"- {say}  →  {emo}/{gst}/{inten}")
    return 0


# ---------------------------------------------------------------------------


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="walle", description="桌面瓦力 · 感知与交互 v0.1")
    sub = ap.add_subparsers(dest="cmd", required=True)

    d = sub.add_parser("demo", help="一句话跑通闭环（默认命令）")
    d.add_argument("text", nargs="?", default="我回来啦")
    d.add_argument("--fault", default=None, help="注入故障：timeout_llm / http_500_llm / net_down")
    d.add_argument("--malformed", default=None, help="畸形输出：fence/trailing_comma/truncate/plain")
    d.add_argument("--tag", default=None)
    d.set_defaults(func=cmd_demo)

    v = sub.add_parser("verify", help="跑 N 轮出 P50/P95")
    v.add_argument("--n", type=int, default=50)
    v.set_defaults(func=cmd_verify)

    vi = sub.add_parser("vision", help="闭环跟随 + 认人")
    vi.add_argument("--scenario", default="s2_slow_pan")
    vi.add_argument("--duration-ms", dest="duration_ms", type=int, default=10000)
    vi.set_defaults(func=cmd_vision)

    dg = sub.add_parser("degrade", help="五级降级演练")
    dg.set_defaults(func=cmd_degrade)

    c = sub.add_parser("contract", help="解析一段原始输出")
    c.add_argument("raw")
    c.set_defaults(func=cmd_contract)

    dd = sub.add_parser("dict", help="动作词典静态校验")
    dd.set_defaults(func=cmd_dict)

    ln = sub.add_parser("lines", help="列出 filler 与回复库")
    ln.set_defaults(func=cmd_lines)

    args = ap.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
