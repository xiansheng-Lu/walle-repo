"""对话状态机（架构 §6.3）。每个状态有入口动作与超时出口，不许临时拼。"""

from __future__ import annotations

from .events import EventLog

STATES = ("IDLE", "ATTENDING", "LISTENING", "THINKING", "SPEAKING", "GAZING")
CAMERA_WINDOW = ("ATTENDING", "LISTENING", "GAZING")


class DialogFSM:
    def __init__(self, log: EventLog) -> None:
        self.log = log
        self.state = "IDLE"
        self.camera_on = False
        self.wake_enabled = True

    def _enter(self, new: str, *, now_us: int, reason: str = "") -> None:
        if new == self.state:
            return
        old, self.state = self.state, new
        self.camera_on = new in CAMERA_WINDOW
        # 说话时关唤醒词，防"它说瓦力把自己叫醒"（架构 R3）
        self.wake_enabled = new != "SPEAKING"
        self.log.emit(now_us, "pi", "fsm", frm=old, to=new, reason=reason,
                      camera=self.camera_on, wake=self.wake_enabled)

    # -- 事件 ---------------------------------------------------------------
    def on_wake(self, *, now_us: int) -> None:
        self._enter("ATTENDING", now_us=now_us, reason="wake")

    def on_listen(self, *, now_us: int) -> None:
        self._enter("LISTENING", now_us=now_us, reason="vad_begin")

    def on_think(self, *, now_us: int) -> None:
        self._enter("THINKING", now_us=now_us, reason="eos")

    def on_speak(self, *, now_us: int) -> None:
        self._enter("SPEAKING", now_us=now_us, reason="tts_first")

    def on_barge_in(self, *, now_us: int) -> str:
        self.log.emit(now_us, "pi", "barge_in", frm=self.state)
        self._enter("LISTENING", now_us=now_us, reason="barge_in")
        return "stop_playback"

    def on_speak_end(self, *, now_us: int) -> None:
        self._enter("GAZING", now_us=now_us, reason="speak_end")

    def on_idle(self, *, now_us: int) -> None:
        self._enter("IDLE", now_us=now_us, reason="5s_no_input")

    # -- 超时 ---------------------------------------------------------------
    def timeout_exit(self, *, now_us: int, in_state_ms: float) -> str | None:
        if self.state == "GAZING" and in_state_ms > 5000:
            self._enter("IDLE", now_us=now_us, reason="gazing_timeout")
            return "IDLE"
        if self.state == "THINKING" and in_state_ms > 8000:
            self._enter("GAZING", now_us=now_us, reason="think_timeout")
            return "GAZING"
        return None

    def snapshot(self) -> dict:
        return dict(state=self.state, camera=self.camera_on, wake=self.wake_enabled)
