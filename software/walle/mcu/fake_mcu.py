"""fake_mcu：等价的 MCU 模拟器（架构附录 C / E9 的最小自建版）。

它做三件真 MCU 会做的事：
  1. 50Hz 插补 + 20Hz 上报（受 joint_table 限幅）；
  2. **以已消费样本数为时间原点**排动作（t_ref=audio_start），音频欠载时动作跟着停；
  3. 记录 motion_start / audio_play / speak_end，让"同拍"可举证。
"""

from __future__ import annotations

from dataclasses import dataclass

from ..clock import VirtualClock
from ..contracts import HOME, JOINT_TABLE, SAMPLE_RATE, MotionScript
from ..events import EventLog

TICK_MS = 20
STATE_MS = 50


def smoothstep(u: float) -> float:
    u = max(0.0, min(1.0, u))
    return u * u * (3 - 2 * u)


@dataclass
class ScheduledSeg:
    joint: str
    frm: float
    to: float
    start_ms: float
    dur: int
    done: bool = False


class FakeMCU:
    def __init__(self, clock: VirtualClock, log: EventLog, *, debug_states: bool = False) -> None:
        self.clock = clock
        self.log = log
        self.pos = dict(HOME)
        self.debug_states = debug_states
        self._last_tick_ms = 0
        self._next_state_ms = 0
        self.t_audio0_ms: float | None = None
        self.played_samples = 0
        self.filler_buf = 0
        self.tts_buf = 0
        self.total_tts_samples = 0
        self.total_filler_ms = 0
        self._sfx_started = False
        self._filler_faded = False
        self._pending: list[MotionScript] = []
        self._sched: list[ScheduledSeg] = []
        self.motion_started = False
        self.underruns = 0
        self.fault: str | None = None
        self.total_blocks = 0
        self._speak_end_logged = False
        self._eos = False

    def mark_eos(self) -> None:
        """Pi 侧音频推流结束（真实实现里等价于"这一轮不会再送 PCM"）。"""
        self._eos = True

    # -- 下行 ---------------------------------------------------------------
    def load_script(self, script: MotionScript) -> None:
        self.log.emit(self.clock.now_us(), "pi", "motion_cmd",
                      script_id=script.script_id, t_ref=script.t_ref,
                      priority=script.priority, segs=len(script.segments))
        if script.t_ref == "audio_start" and self.t_audio0_ms is None:
            self._pending.append(script)          # 等音频锚点
            return
        self._schedule(script)

    def _schedule(self, script: MotionScript) -> None:
        base = self.t_audio0_ms if script.t_ref == "audio_start" else self.clock.now_us() / 1000.0
        base = base or 0.0
        for s in sorted(script.segments, key=lambda x: x.t_start):
            frm = self.pos.get(s.joint, HOME.get(s.joint, 0.0))
            self._sched.append(ScheduledSeg(s.joint, frm, s.to, base + s.t_start, s.dur))

    def feed_audio(self, pcm: bytes) -> None:
        n = len(pcm) // 2
        self.total_tts_samples += n
        self.tts_buf += n
        self.total_blocks += 1
        self.log.emit(self.clock.now_us(), "pi", "audio_block", samples=n,
                      queued_samples=self.tts_buf)

    def play_filler(self, sfx_id: str, pcm: bytes) -> None:
        self.total_filler_ms = len(pcm) // 4          # 24k/16bit → bytes/4 = ms
        self.filler_buf += len(pcm) // 2
        self.log.emit(self.clock.now_us(), "mcu", "filler_queued", id=sfx_id,
                      ms=self.total_filler_ms)

    # -- 时间推进 -----------------------------------------------------------
    def advance(self, now_ms: float) -> None:
        while self._last_tick_ms + TICK_MS <= now_ms:
            self._last_tick_ms += TICK_MS
            self._step(TICK_MS)

    def _step(self, dt_ms: int) -> None:
        now = self._last_tick_ms
        # --- filler：TTS 到达即 30ms 淡出，不等它自然结束（§3.4.3）---
        if self.filler_buf > 0 and self.tts_buf > 0 and not self._filler_faded:
            self._filler_faded = True
            self.filler_buf = 0
            self.log.emit(int(now * 1000), "mcu", "filler_fade_out", ms=30)
        if self.filler_buf > 0:
            if not self._sfx_started:
                self._sfx_started = True
                self.log.emit(int(now * 1000), "mcu", "audio_play_sfx",
                              t_start_ms=round(now, 1), len_ms=self.total_filler_ms)
            consume = min(self.filler_buf, int(SAMPLE_RATE * dt_ms / 1000))
            self.filler_buf -= consume

        # --- TTS：以已消费样本数为时基（欠载时动作跟着停）---
        if self.tts_buf > 0:
            if self.t_audio0_ms is None:
                self.t_audio0_ms = now
                self.log.emit(int(now * 1000), "mcu", "audio_play", t_audio0_ms=round(now, 1))
                for sc in self._pending:
                    self._schedule(sc)
                self._pending.clear()
            consume = min(self.tts_buf, int(SAMPLE_RATE * dt_ms / 1000))
            self.tts_buf -= consume
            self.played_samples += consume
            if self._eos and self.tts_buf == 0 and not self._speak_end_logged:
                self._speak_end_logged = True
                self.log.emit(int(now * 1000), "mcu", "speak_end",
                              played=round(self.played_samples / SAMPLE_RATE, 3))
        elif self.t_audio0_ms is not None and not self._eos:
            # 音频缓冲空了但推流还没结束 → 欠载（动作会跟着停，不会抢跑）
            self.underruns += 1
            self.log.emit(int(now * 1000), "mcu", "audio_underrun",
                          played=self.played_samples, total=self.total_tts_samples)

        # --- 动作插补 ---
        for s in self._sched:
            if s.done or now < s.start_ms:
                continue
            u = (now - s.start_ms) / max(1, s.dur)
            val = s.frm + (s.to - s.frm) * smoothstep(min(1.0, u))
            self.pos[s.joint] = round(val, 4)
            if not self.motion_started and abs(val - s.frm) > 1e-3:
                self.motion_started = True
                self.log.emit(int(now * 1000), "mcu", "motion_start",
                              joint=s.joint, to=round(s.to, 2))
            if u >= 1.0:
                s.done = True
                self.log.emit(int(now * 1000), "mcu", "motion_done", joint=s.joint)

        # --- STATE 上报 ---
        if self.debug_states and now >= self._next_state_ms:
            self._next_state_ms += STATE_MS
            self.log.emit(int(now * 1000), "mcu", "state",
                          pos={k: round(v, 1) for k, v in self.pos.items()})

    # -- 断言 ---------------------------------------------------------------
    def assert_travel(self) -> None:
        for j, v in self.pos.items():
            t = JOINT_TABLE.get(j)
            if not t:
                continue
            assert t["min"] - 1e-6 <= v <= t["max"] + 1e-6, \
                f"关节 {j} 越过软限位: {v} not in [{t['min']},{t['max']}]"

    def assert_audio_anchor(self) -> None:
        if self._pending:
            raise AssertionError(f"有 {len(self._pending)} 个 t_ref=audio_start 脚本从未拿到音频锚点")

    def inject(self, fault: str) -> None:
        self.fault = fault
        self.log.emit(self.clock.now_us(), "mcu", "fault_code", code=fault)
