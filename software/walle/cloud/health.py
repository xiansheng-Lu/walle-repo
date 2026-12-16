"""断网五级降级的算法侧状态机（perception-design.md §7）。

三条防抖规则（不写清楚一定翻车）：
  1. **4xx 不触发降级**（那是我们的 bug，不是网络问题）；
  2. **健康探测必须便宜**（TTS 1 字 + HEAD），禁止用 LLM 探测；
  3. **恢复要滞后**：L2/L3 → L0 必须连续 3 次成功，且相邻间隔 >=2s。
"""

from __future__ import annotations

from dataclasses import dataclass, field

from ..events import EventLog

FAIL_KINDS = ("timeout", "5xx", "conn", "protocol")
IGNORED_KINDS = ("4xx",)

CAPABILITIES: dict[str, dict] = {
    "L0": dict(asr=True, llm=True, tts=True, filler=True, local_cmds="8 条（云端路径）",
               camera=True, vision=True, move_limit_mm=200, led="常态",
               first_line="模型生成", probe_ms=30000),
    "L1": dict(asr=True, llm=True, tts=True, filler=True, local_cmds="8 条",
               camera=True, vision=True, move_limit_mm=200, led="胸灯微黄",
               first_line="模型生成（重试中）", probe_ms=10000),
    "L2": dict(asr=False, llm=False, tts=False, filler=True, local_cmds="8 条（MCU MultiNet）",
               camera=False, vision=False, move_limit_mm=200, led="慢闪 0.5Hz",
               first_line="S1 我有点晕，先陪你玩会儿。", probe_ms=30000),
    "L3": dict(asr=False, llm=False, tts=False, filler=True, local_cmds="8 条（MCU MultiNet）",
               camera=False, vision=False, move_limit_mm=100, led="慢闪 1次/2s",
               first_line="S2 网络好像断了。", probe_ms=300000),
    "L4": dict(asr=False, llm=False, tts=False, filler=True, local_cmds="4 条（停/睡觉/起来/过来）",
               camera=False, vision=False, move_limit_mm=100, led="三短闪循环",
               first_line="（无语音，只有音效）", probe_ms=0),
}


@dataclass
class HealthState:
    level: str = "L0"
    reason: str = ""
    since_ms: float = 0.0
    consecutive: dict[str, int] = field(default_factory=lambda: {"asr": 0, "llm": 0, "tts": 0})
    probes_ok: int = 0
    last_probe_ms: float | None = None
    wifi_up: bool = True

    def snapshot(self) -> dict:
        return dict(level=self.level, reason=self.reason,
                    consecutive=dict(self.consecutive), probes_ok=self.probes_ok,
                    wifi_up=self.wifi_up)


class DegradationController:
    def __init__(self, *, log: EventLog | None = None, consecutive_fail: int = 3,
                 probe_gap_ms: int = 2000, recover_ok: int = 3) -> None:
        self.log = log or EventLog()
        self.consecutive_fail = consecutive_fail
        self.probe_gap_ms = probe_gap_ms
        self.recover_ok = recover_ok
        self.state = HealthState()

    # -- 只读 ---------------------------------------------------------------
    @property
    def level(self) -> str:
        return self.state.level

    def capabilities(self) -> dict:
        return dict(CAPABILITIES[self.state.level])

    def allows(self, feature: str) -> bool:
        return bool(self.capabilities().get(feature, False))

    # -- 事件驱动 -----------------------------------------------------------
    def _set(self, level: str, reason: str, now_ms: float) -> None:
        if level == self.state.level:
            return
        old = self.state.level
        self.state.level = level
        self.state.reason = reason
        self.state.since_ms = now_ms
        self.state.probes_ok = 0
        self.log.emit(int(now_ms * 1000), "pi", f"degrade_{level}",
                      frm=old, to=level, reason=reason)

    def report(self, service: str, ok: bool, kind: str = "ok", *, now_ms: float) -> str:
        """上报一次调用结果，返回（可能变化后的）等级。"""
        st = self.state
        if not ok and kind in IGNORED_KINDS:
            self.log.emit(int(now_ms * 1000), "pi", "health_ignored",
                          svc=service, kind=kind)
            return st.level

        if ok:
            st.consecutive[service] = 0
            if st.level == "L1":
                self._set("L0", f"{service} 恢复", now_ms)
            elif st.level in ("L2", "L3"):
                if st.last_probe_ms is None or now_ms - st.last_probe_ms >= self.probe_gap_ms:
                    st.probes_ok += 1
                    st.last_probe_ms = now_ms
                    self.log.emit(int(now_ms * 1000), "pi", "health_probe",
                                  svc=service, ok=True, probes_ok=st.probes_ok)
                    if st.probes_ok >= self.recover_ok:
                        self._set("L0", "连续 3 次探测成功", now_ms)
            return st.level

        st.consecutive[service] = st.consecutive.get(service, 0) + 1
        self.log.emit(int(now_ms * 1000), "pi", "service_fail",
                      svc=service, kind=kind, consecutive=st.consecutive[service])
        if st.consecutive[service] >= self.consecutive_fail:
            self._set("L2", f"{service} 连续 {st.consecutive[service]} 次失败", now_ms)
        elif st.level == "L0":
            self._set("L1", f"{service} 单次失败({kind})，重试", now_ms)
        return st.level

    def on_wifi(self, up: bool, *, now_ms: float) -> str:
        self.state.wifi_up = up
        if not up:
            self._set("L3", "Wi-Fi 断连", now_ms)
        else:
            self.log.emit(int(now_ms * 1000), "pi", "health_probe", svc="wifi", ok=True)
            self.state.probes_ok = 0
            self.state.last_probe_ms = None
        return self.state.level

    def force_l4(self, reason: str, *, now_ms: float) -> str:
        """仅供演练：Pi 侧只发"预告"，真正 L4 由 MCU 判定（架构 A8）。"""
        self._set("L4", f"预告: {reason}", now_ms)
        return self.state.level

    # -- 周期性 -------------------------------------------------------------
    def tick(self, *, now_ms: float) -> str:
        cap = CAPABILITIES[self.state.level]
        if cap["probe_ms"] and self.state.level in ("L2", "L3"):
            if self.state.last_probe_ms is None or now_ms - self.state.last_probe_ms >= cap["probe_ms"]:
                self.state.last_probe_ms = now_ms
                self.log.emit(int(now_ms * 1000), "pi", "health_probe_due",
                              level=self.state.level)
        return self.state.level


class RetryPolicy:
    """L1 的指数退避：300ms / 900ms，最多 2 次（架构 §9）。"""

    def __init__(self, delays_ms: tuple[int, ...] = (300, 900)) -> None:
        self.delays = delays_ms

    def __iter__(self):
        return iter(self.delays)

    def __len__(self) -> int:
        return len(self.delays)
