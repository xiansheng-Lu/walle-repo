"""编排器：把整条链路串起来（v0.1 的主入口）。

一句话 → 占位音效 → ASR final → LLM 流式 → say 提前闭合 → TTS 首包 → 音频起播
        → 动作脚本（t_ref=audio_start）→ fake_mcu 插补 → 指标
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

from .action_compiler import ActionCompiler
from .action_dict import ActionDict
from .audio.pcm import FillerBank, write_wav
from .clock import VirtualClock
from .cloud.base import CloudError
from .cloud.fake import FakeCloud
from .cloud.health import DegradationController, RetryPolicy
from .config import Config
from .contract_parser import StreamingSayExtractor, parse, split_sentences
from .contracts import HOME, FILLERS, ModelOutput, MotionScript
from .dialog_fsm import DialogFSM
from .events import EventLog
from .local_commands import LocalCommands
from .mcu.fake_mcu import FakeMCU
from .memory import Memory
from .timeline import AudioTimeline, same_beat_offset_ms
from .vision.camera import SynthCamera
from .vision.pipeline import VisionPipeline
from .vision.recognize import Recognizer

DEFAULT_PEOPLE = ("小林", "阿May", "老王", "小张", "阿杰")


@dataclass
class UtteranceResult:
    text: str
    output: ModelOutput
    parse_level: str
    notes: tuple[str, ...]
    script: MotionScript
    filler_id: str
    context: str
    degrade_level: str
    a_ms: float
    b_ms: float
    same_beat_ms: float
    eye_first_ms: int
    speak_ms: float
    log: EventLog
    audio_files: dict[str, str] = field(default_factory=dict)

    def budget(self) -> dict:
        return {
            "A 感知响应 P95 目标 ≤600ms": self.a_ms <= 600,
            "B 语义首字 P95 目标 ≤3000ms": self.b_ms < 0 or self.b_ms <= 3000,
            "同拍偏差 ≤120ms（目标 ≤40ms）": self.same_beat_ms <= 120,
            "眼睛先行 ≥80ms（无凝视动作时不适用）": self.eye_first_ms < 0 or self.eye_first_ms >= 80,
        }

    def report(self) -> str:
        rows = [
            "## 一句话 → 闭环",
            "",
            f"- 输入（ASR final）：**{self.text}**",
            f"- 回复（`say`）：**{self.output.say}**",
            f"- 情绪/动作：`{self.output.emotion}` + `{self.output.gesture}`"
            f"（intensity {self.output.intensity}）",
            f"- 视觉上下文：{self.context}",
            f"- 契约解析：{self.parse_level}" + (f"（{', '.join(self.notes)}）" if self.notes else ""),
            f"- 降级等级：{self.degrade_level}",
            "",
            "| 指标 | 实测 | 预算 | 结论 |",
            "|---|---:|---:|---|",
            f"| A 感知响应（末字→filler 出声） | {self.a_ms:.0f} ms | ≤600 | "
            f"{'PASS' if self.a_ms <= 600 else 'FAIL'} |",
            f"| B 语义首字（末字→TTS 首样本） | "
            f"{'—（本路径无 TTS）' if self.b_ms < 0 else f'{self.b_ms:.0f} ms'} | ≤3000 | "
            f"{'PASS' if self.b_ms < 0 or self.b_ms <= 3000 else 'FAIL'} |",
            f"| 同拍偏差（motion_start−audio_play） | {self.same_beat_ms:.0f} ms | ≤120 | "
            f"{'PASS' if self.same_beat_ms <= 120 else 'FAIL'} |",
            f"| 眼睛先行（眼到位早于头到位） | "
            f"{'—（该情绪无凝视动作）' if self.eye_first_ms < 0 else f'{self.eye_first_ms} ms'} "
            f"| ≥80 | "
            f"{'PASS' if self.eye_first_ms < 0 or self.eye_first_ms >= 80 else 'FAIL'} |",
            f"| 语音总时长 | {self.speak_ms:.0f} ms | — | — |",
            "",
            f"占位音效：`{self.filler_id}` = 「{FILLERS[self.filler_id]['text']}」"
            f"（{FILLERS[self.filler_id]['ms']}ms，与 TTS 同源的要求见 design §3.4）",
        ]
        return "\n".join(rows)


class Runtime:
    def __init__(self, cfg: Config | None = None, *, people=DEFAULT_PEOPLE) -> None:
        self.cfg = cfg or Config.from_env()
        self.clock = VirtualClock()
        self.log = EventLog()
        self.cloud = FakeCloud(seed=self.cfg.seed, jitter=self.cfg.jitter,
                              fault=self.cfg.fault, malformed=self.cfg.malformed)
        self.filler = FillerBank()
        self.mcu = FakeMCU(self.clock, self.log)
        self.ad = ActionDict.load()
        self.compiler = ActionCompiler(self.ad, look_ahead_ms=self.cfg.look_ahead_ms)
        self.health = DegradationController(log=self.log, probe_gap_ms=self.cfg.probe_gap_ms)
        self.cmds = LocalCommands.load()
        self.memory = Memory()
        self.recognizer = Recognizer()
        self.fsm = DialogFSM(self.log)
        self._idx0 = 0
        self._filler_t0_ms = 0.0
        self._filler2_done = True

        spec = self.cfg.cam.split(":", 1)
        self.camera = (SynthCamera.from_scenario(self.cfg.cam_path())
                       if spec[0] != "real" else SynthCamera.from_scenario(self.cfg.cam_path()))
        self.pipeline = VisionPipeline(self.camera, recognizer=self.recognizer,
                                       fps=self.camera.fps)
        for p in people:
            self.recognizer.register(p)

    # ------------------------------------------------------------------
    def _now_ms(self) -> float:
        return self.clock.now_us() / 1000.0

    def _sleep(self, ms: float) -> None:
        if ms > 0:
            self.clock.sleep_ms(ms)
            self.mcu.advance(self._now_ms())

    def run(self, text: str | None = None) -> UtteranceResult:
        t0_ms = self._now_ms()
        idx0 = len(self.log.events)              # 本轮事件的起点（多轮统计要靠它）
        self._idx0 = idx0
        self.mcu = FakeMCU(self.clock, self.log)  # 每轮重置 MCU 状态（时钟与日志连续）
        self.fsm.on_wake(now_us=self.clock.now_us())
        self.fsm.on_listen(now_us=self.clock.now_us())

        # --- 视觉上下文（摄像头窗口内）---
        snap = self.pipeline.step(self._now_ms())
        context = snap.result.context()
        bearing = snap.bearing_deg
        self.log.emit(self.clock.now_us(), "pi", "vision", n=snap.result.n_faces,
                      ctx=context, bearing=bearing)

        # --- 云端不可用 → 本地路径 ---
        if not self.health.allows("llm"):
            return self._local_path(t0_ms, text or self.cloud.default_text, context)

        # --- 短窗端点：300ms 后先出声 ---
        self._sleep(self.cfg.eos_short_ms)
        self.log.emit(self.clock.now_us(), "mcu", "eos_short", silence_ms=self.cfg.eos_short_ms)
        filler_id = "F1"
        self.mcu.play_filler(filler_id, self.filler.get(filler_id))
        self.mcu.advance(self._now_ms())
        self.log.emit(self.clock.now_us(), "pi", "filler_play", id=filler_id)
        self._filler_t0_ms = self._now_ms()
        self._filler2_done = False
        self.fsm.on_think(now_us=self.clock.now_us())

        # --- ASR（含 L1 重试）---
        asr_text = text
        try:
            events = self._call_with_retry("asr", lambda: self.cloud.asr.transcribe(text=text))
            for delay, ev in events:
                self._sleep(delay)
                if ev.kind == "final":
                    asr_text = ev.text
                    self.log.emit(self.clock.now_us(), "cloud", "asr_final", text=ev.text)
        except CloudError as exc:
            self.health.report("asr", False, exc.kind, now_ms=self._now_ms())
            return self._fallback(t0_ms, "S3", "confused", context, exc.kind)

        asr_text = asr_text or self.cloud.default_text

        # --- LLM 流式 + say 提前闭合 ---
        extractor = StreamingSayExtractor()
        say_ready: str | None = None
        try:
            deltas = self._call_with_retry("llm", lambda: self.cloud.llm.chat(
                [{"role": "user", "content": asr_text}]))
            for delay, d in deltas:
                self._sleep(delay)
                self._maybe_filler2()
                if d.kind == "first_token":
                    self.log.emit(self.clock.now_us(), "cloud", "llm_first", len=len(d.text))
                if d.kind in ("first_token", "token"):
                    got = extractor.feed(d.text)
                    if got and say_ready is None:
                        say_ready = got
                        self.log.emit(self.clock.now_us(), "pi", "say_closed",
                                      n_chars=len(got), say=got)
                if d.kind == "done":
                    break
            raw = extractor.buf
            if say_ready is None:
                raw = extractor.buf
        except CloudError as exc:
            self.health.report("llm", False, exc.kind, now_ms=self._now_ms())
            if self.health.level in ("L2", "L3"):
                return self._local_path(t0_ms, asr_text, context)
            return self._fallback(t0_ms, "S4", "think", context, exc.kind)

        pr = parse(raw)
        out = pr.output
        self.health.report("llm", True, "ok", now_ms=self._now_ms())

        # --- TTS：按句切分，首句先合成 ---
        sentences = split_sentences(out.say)[:2] or [out.say]
        timeline = AudioTimeline()
        blocks: list[tuple[float, bytes]] = []
        try:
            for i, s in enumerate(sentences):
                got = self._call_with_retry("tts", lambda s=s: self.cloud.tts.synth(s))
                for delay, pcm in got:
                    blocks.append((delay, pcm))
                timeline.add_sentence(sum(len(b) for _, b in got))
                if i == 0:
                    self.log.emit(self.clock.now_us(), "cloud", "tts_first", chars=len(s))
        except CloudError as exc:
            self.health.report("tts", False, exc.kind, now_ms=self._now_ms())
            return self._fallback(t0_ms, "S3", "confused", context, exc.kind)

        # --- 动作脚本：先编译并挂起（等音频锚点），再喂音频 ---
        script = self.compiler.compile(out, t_ref="audio_start", bearing_deg=bearing)
        accents = self.compiler.accents(timeline.sentence_samples)
        if accents:
            from .contracts import Seg
            merged = list(script.segments) + accents
            script = MotionScript(v=1, script_id=script.script_id, t_ref=script.t_ref,
                                  priority=script.priority, segments=tuple(merged),
                                  source=script.source)
        script = self.compiler.with_settle(script, int(timeline.ms()) + 200,
                                          self.compiler.base_targets(out))
        self.mcu.load_script(script)
        self.fsm.on_speak(now_us=self.clock.now_us())

        for delay, pcm in blocks:
            self._sleep(delay)
            self._maybe_filler2()
            self.mcu.feed_audio(pcm)
            self.mcu.advance(self._now_ms())
        self.mcu.mark_eos()

        self._sleep(120)
        self.mcu.advance(self._now_ms())
        # 让动作跑完（含收势）
        end_ms = (self.mcu.t_audio0_ms or self._now_ms()) + script.duration_ms() + 60
        self._sleep(max(0.0, end_ms - self._now_ms()))
        self.mcu.advance(self._now_ms())

        if out.memory_write:
            self.memory.write(out.memory_write)
            self.log.emit(self.clock.now_us(), "pi", "memory_write", **out.memory_write)

        self.fsm.on_speak_end(now_us=self.clock.now_us())
        return self._finish(t0_ms, asr_text, pr.level, pr.notes, out, script,
                            "F1", context, timeline)

    # ------------------------------------------------------------------
    def _maybe_filler2(self) -> None:
        """filler 播完但 TTS 还没来 → 补一条 F4，别让用户听到干等（FR-36）。"""
        if getattr(self, "_filler2_done", True):
            return
        if self.mcu.t_audio0_ms is not None:
            self._filler2_done = True
            return
        if self._now_ms() - self._filler_t0_ms >= 570:
            self._filler2_done = True
            self.mcu.play_filler("F4", self.filler.get("F4"))
            self.mcu.advance(self._now_ms())
            self.log.emit(self.clock.now_us(), "pi", "filler_play", id="F4")

    def _call_with_retry(self, service: str, fn):
        """L1：单次失败 → 300ms/900ms 退避，最多 2 次。4xx 不重试也不降级。"""
        policy = RetryPolicy()
        for attempt, delay in enumerate([0, *policy]):
            if delay:
                self._sleep(delay)
            try:
                res = fn()
                self.health.report(service, True, "ok", now_ms=self._now_ms())
                return res
            except CloudError as exc:
                self.health.report(service, False, exc.kind, now_ms=self._now_ms())
                if exc.kind == "4xx":
                    raise
                if attempt >= len(policy):
                    raise
        raise CloudError("conn", "retry_exhausted")

    # ------------------------------------------------------------------
    def _local_path(self, t0_ms: float, text: str, context: str) -> UtteranceResult:
        cid, score = self.cmds.match(text)
        filler_id = "F6"
        self.mcu.play_filler(filler_id, self.filler.get(filler_id))
        self.mcu.advance(self._now_ms())
        self.log.emit(self.clock.now_us(), "pi", "cmd_hit_local", cmd=cid, score=score)

        if cid:
            plan = self.cmds.plan(cid)
            emo = next((p["value"] for p in plan if p["stage"] == "emotion"), "alert")
            gst = next((p["value"] for p in plan if p["stage"] == "gesture"), "settle")
            say = f"{self.cmds.data['commands'][cid]['name']}。"
        else:
            emo, gst, say = "offline", "shake", "我有点晕，先陪你玩会儿。"

        out = ModelOutput(v=1, say=say, emotion=emo, intensity=0.6,
                          gaze="user_face", gesture=gst, move="none")
        script = self.compiler.compile(out, t_ref="now", priority=80 if cid == "C5" else None)
        return self._finish(t0_ms, text, "local", (f"degrade={self.health.level}",
                                                   f"cmd={cid}"), out, script,
                            filler_id, context, None)

    def _fallback(self, t0_ms: float, line_id: str, emotion: str, context: str,
                  reason: str) -> UtteranceResult:
        from .contracts import FALLBACK_LINES
        out = ModelOutput(v=1, say=FALLBACK_LINES[line_id], emotion=emotion,
                          intensity=0.5, gaze="down", gesture="nod", move="none")
        script = self.compiler.compile(out, t_ref="audio_start")
        self.log.emit(self.clock.now_us(), "pi", "fallback_line", id=line_id, reason=reason)
        self.mcu.load_script(script)
        pcm = self.filler.get("F2")
        self.mcu.play_filler("F2", pcm)
        self.mcu.feed_audio(pcm)
        self.mcu.mark_eos()
        self._sleep(60)
        self.mcu.advance(self._now_ms())
        end_ms = (self.mcu.t_audio0_ms or self._now_ms()) + script.duration_ms() + 60
        self._sleep(max(0.0, end_ms - self._now_ms()))
        self.mcu.advance(self._now_ms())
        return self._finish(t0_ms, "", "fallback", (f"reason={reason}",), out, script,
                            "F2", context, None)

    # ------------------------------------------------------------------
    def _finish(self, t0_ms, text, level, notes, out, script, filler_id, context,
                timeline: AudioTimeline | None) -> UtteranceResult:
        evs = self.log.events[self._idx0:]

        def ts(name: str) -> int | None:
            return next((e.ts_us for e in evs if e.event == name), None)

        a, play, mo = ts("audio_play_sfx"), ts("audio_play"), ts("motion_start")
        a_ms = 0.0 if a is None else (a / 1000.0 - t0_ms)
        b_ms = -1.0 if play is None else (play / 1000.0 - t0_ms)
        beat = 0.0 if (mo is None or play is None) else same_beat_offset_ms(mo, play)
        eye_first = _eye_first_gap(script)
        speak_ms = timeline.ms() if timeline else 0.0
        self.mcu.assert_travel()
        self.mcu.assert_audio_anchor()
        return UtteranceResult(text=text, output=out, parse_level=level, notes=tuple(notes),
                               script=script, filler_id=filler_id, context=context,
                               degrade_level=self.health.level, a_ms=a_ms, b_ms=b_ms,
                               same_beat_ms=beat, eye_first_ms=eye_first,
                               speak_ms=speak_ms, log=self.log)

    # ------------------------------------------------------------------
    def dump(self, res: UtteranceResult, tag: str = "run") -> dict[str, str]:
        outdir = Path(self.cfg.out_dir) / tag
        outdir.mkdir(parents=True, exist_ok=True)
        files = {
            "events": str(res.log.to_jsonl(outdir / "events.jsonl")),
            "motion": str(outdir / "motion.json"),
            "filler": str(outdir / "filler.wav"),
            "tts": str(outdir / "tts.wav"),
            "report": str(outdir / "report.md"),
        }
        (outdir / "motion.json").write_text(
            __import__("json").dumps(res.script.to_dict(), ensure_ascii=False, indent=2),
            encoding="utf-8")
        write_wav(files["filler"], self.filler.get(res.filler_id))
        write_wav(files["tts"], self._tts_pcm(res))
        (outdir / "report.md").write_text(
            res.report() + "\n\n" + res.log.table() + "\n", encoding="utf-8")
        res.audio_files.update(files)
        return files

    def _tts_pcm(self, res: UtteranceResult) -> bytes:
        from .audio.pcm import speech_placeholder_pcm
        return speech_placeholder_pcm(res.output.say)


def _eye_first_gap(script: MotionScript) -> int:
    """眼到位早于头到位的毫秒数；该情绪无凝视动作时返回 -1（不适用）。"""
    eyes = [s for s in script.segments if s.joint in ("J3", "J4")]
    head = [s for s in script.segments if s.joint in ("J1", "J2")]
    if not eyes or not head:
        return -1
    eye_arrive = min(s.t_start + s.dur for s in eyes)
    head_arrive = min(s.t_start + s.dur for s in head)
    return int(head_arrive - eye_arrive)
