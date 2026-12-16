"""fake_mcu：对上位完全等价的 MCU 模拟器（I8）。

用法（算法侧不需要任何硬件）：
    # 1) 管道/串口：直接替换真机
    python -m fake_mcu --transport stdio
    python -m fake_mcu --transport tcp --port 7801

    # 2) 演示脚本：自动跑 20s 并按 20Hz 打印状态
    python -m fake_mcu --transport loop --duration 20 --script demo

    # 3) 故障注入（边缘/堵转/急停/CRC/心跳丢失）
    python -m fake_mcu --transport loop --duration 8 --inject edge --script forward

对外行为：
    * 收 MOTION_SCRIPT/MOVE/TWIST/ARM/CONFIG/TIME_SYNC/HEARTBEAT
    * 回 STATE(20Hz) / EVENT / ACK / TIME_SYNC_RESP
    * 所有运动都过 joint_table 的限幅与 SpeedClamp（与固件同规则）
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from fake_mcu import frame as F  # noqa: E402
from fake_mcu.model import (  # noqa: E402
    JOINT_IDS, BatteryModel, MotionModel, MotorModel, DEFAULT_TABLE,
)

WHEEL_DIA_MM = 23.0            # I1 v1.1：轮径 20→23
CPM = 2200.0 / (math.pi * WHEEL_DIA_MM)   # counts per mm ≈ 30.45（23mm 轮径）
GAUGE_MM = 88.0
TOF_SLANT_MM = 66.25                       # 28mm 高 / 25° 下俯（v3）
LOOKAHEAD_MM = 42.0                        # I1 v1.1：光斑 25°/h28/后缩18.05 → 42.0
EDGE_STOP_MM = 30.0
# 防跌落判据（interface-baseline v3.1 §3.2.1，RFC-15）：只认相对 r_ref 的变化量
TOF_H_MM = 28.0
TOF_SETBACK_MM = 18.05
TOF_SLANT_ON_TABLE = 66.25
TOF_INVALID_MM = 700
TOF_VALID_MIN_MM = 40
TOF_VALID_MAX_MM = 400
EDGE_CONFIRM_MS = 23
EDGE_RISE_MM = 40            # 规则1 Δr>+40
EDGE_RISE_FRAMES = 2
EDGE_ABS_MM = 150            # 规则2 r>150
EDGE_ABS_GUARD_REF_MM = 120  # 且 r_ref<120
OBSTACLE_FALL_MM = -40       # 规则4 Δr<-40（障碍/台阶，不锁存）
EDGE_BACKOFF_MM = 20
REF_LEARN_MS = 3000.0        # 上电静止 3s 学 r_ref（5 点中位数）
FWD_BURST_MAX = 2            # 前进配额
FWD_BURST_CLEAR_S = 30.0
FWD_BURST_CLEAR_TURN_DEG = 45.0
FWD_BURST_TURN_MAX_DEG = 90.0
FWD_BURST_TURN_VMAX = 60.0   # 0.06 m/s
LIP_TOF_FAIL_MS = 900.0      # v3.2：互检长窗（只延后 0x0206 上报，停车仍在 23ms）
LIP_TOF_AGREE_MM = 20.0

ST = dict(INIT=0, SELFTEST=1, HOLD=2, ARMED=3, MOVING=4,
          EDGE_STOP=5, ESTOP=6, FAULT=7, L4=8, SHIPDOWN=9)


class Core:
    """纯逻辑内核：无 IO、无真实时间，便于在 CI 里确定性回放。"""

    def __init__(self, table_path=DEFAULT_TABLE, inject=(), inject_at=2.0,
                 auto_hb=False, edge_ahead=320.0):
        self.motion = MotionModel(table_path)
        self.ml = MotorModel(CPM, GAUGE_MM)
        self.mr = MotorModel(CPM, GAUGE_MM)
        self.batt = BatteryModel()
        self.clock_us = 0
        self.seq = 1
        self.out: list[bytes] = []
        self.armed = False
        self.estop = False
        self.state = ST["INIT"]
        self.degrade = 0
        self.faults: list[tuple[int, int]] = []
        self.fault_flags = 0
        self.fault_count = 0
        self._edge_cfm_ms = 0.0
        self.preset_id = 0
        self.preset_budget = 20
        self.preset_roi = 0
        self.preset_jump = EDGE_RISE_MM
        self.preset_vmax = 110.0
        self.preset_flags = 0x0B
        self.filler_ver = 1
        # I1 v1.2：r_ref 上电学习（3s 后生效，之前按标称值判）
        self.tof_ref = int(round(TOF_SLANT_ON_TABLE))
        self.ref_learned = False
        # I1 v1.2：前进配额（LATCH_TURN_OR_POWER）
        self.fwd_burst = 0
        self._fwd_pending = None
        self._turn_accum_deg = 0.0
        self._last_yaw = 0.0
        self.t_last_fwd = -1e9
        self.lock207 = False
        self._bad_frames = 0
        self._obstacle = False
        self.ban_geo = 0          # 几何型禁行位（bit0 前  bit1 后）
        self._backoff_done = False
        self.ban_hw = 0           # 硬件型禁行位（转向无效）
        self._bad_ms = {"front": 0.0, "rear": 0.0}
        self._lip_lost_ms = 0.0
        self._t_last_edge = -1e9
        self._ref_learn_at = REF_LEARN_MS
        self.last_hb_us = -10**9
        self.last_state_us = -10**9
        self.last_motion_us = -10**9
        self.yaw = 0.0
        self.x = 0.0
        self.edge_ahead = edge_ahead  # 车体前缘到桌沿的距离（仿真用）
        self.edge_behind = edge_ahead
        self.vmax = 110.0
        self._deadman_sent = False
        self._stall_ms = {"L": 0.0, "R": 0.0}
        self._move = None           # 距离/角度闭环指令
        self._inject = set(inject)
        self._inject_at = inject_at
        self._injected = False
        self._force_stall = False
        self._braking = False
        self.last_state_payload = b"\x00" * 70
        self._last_counter = 0
        self._no_state = False
        self._crc_burst = 0
        self.auto_hb = auto_hb
        self._event("boot_ok", 0, "fake_mcu")

    # ---------------- 输出 ----------------
    def _emit(self, ftype: int, payload: bytes) -> None:
        data = F.encode(ftype, self.seq, payload)
        self.seq = 1 if self.seq >= 0xFFFF else self.seq + 1
        self.out.append(data)

    def _event(self, name: str, arg: int = 0, detail: str = "") -> None:
        code = EVENT_CODES.get(name, 0x0F)
        self._emit(F.EVENT, F.p_event(code, arg, self.clock_us, detail))

    def _fault(self, code: int, arg: int, sev: int) -> None:
        self.fault_count += 1
        self.faults.append((code, arg))
        self.fault_flags = code
        self._emit(F.FAULT, F.p_fault(code, arg, sev, self.clock_us))

    def drain(self) -> list[bytes]:
        out, self.out = self.out, []
        return out

    # ---------------- 输入 ----------------
    def feed(self, data: bytes) -> None:
        dec = getattr(self, "_dec", None)
        if dec is None:
            dec = self._dec = F.Decoder()
        for fr in dec.feed(data):
            self._handle(fr)

    def _handle(self, fr: F.Frame) -> None:
        t = fr.ftype
        if t == F.HEARTBEAT:
            self.last_hb_us = self.clock_us
            self._deadman_sent = False
            if self.state == ST["L4"]:
                self.state = ST["HOLD"]
        elif t == F.ARM:
            if len(fr.payload) >= 2 and fr.payload[0] == 0xA5:
                if self.estop:
                    self._emit(F.ACK, F.p_ack(t, fr.seq, 2))
                elif self.lock207:                      # 0x0207：ARM 不能清
                    self._emit(F.ACK, F.p_ack(t, fr.seq, 2))
                else:
                    self.armed = True
                    self.state = ST["ARMED"]
                    self._emit(F.ACK, F.p_ack(t, fr.seq, 0))
            else:
                self._emit(F.ACK, F.p_ack(t, fr.seq, 1))
        elif t == F.MOTION_SCRIPT:
            try:
                sc = F.parse_motion_script(fr.payload)
            except ValueError:
                return
            if not self.armed:
                self._event("clamped", 0, "not_armed")
                return
            if sc["counter"] and self._last_counter and \
                    ((sc["counter"] - self._last_counter) & 0xFFFF) > 0x8000:
                self._event("seq_regress", 0, "script_counter")
                return
            if sc["counter"]:
                self._last_counter = sc["counter"]
            self.motion.schedule(self.clock_us / 1000.0, sc["segs"])
            for code, arg, det in self.motion.events:
                self._event("clamped" if code == 0x43 else "eye_ahead_fix", arg, det)
            self.motion.events.clear()
            if sc["flags"] & 0x01:
                self.last_motion_us = self.clock_us
        elif t == F.MOVE:
            if self.estop:
                self._event("clamped", 0, "not_armed")
                return
            if not self.armed and not self.lock207:   # 0x0207 期间允许"只转向"
                self._event("clamped", 0, "not_armed")
                return
            self._apply_move(F.parse_move(fr.payload))
        elif t == F.TWIST:
            if not self.armed or self.estop:
                return
            d = F.parse_twist(fr.payload)
            vl, vr = float(d["v_l"]), float(d["v_r"])
            if self.lock207:
                if not ((vl > 0 > vr) or (vl < 0 < vr)):
                    self._event("clamped", 8, "fwd_quota_lock")
                    return
                vl = max(-FWD_BURST_TURN_VMAX, min(FWD_BURST_TURN_VMAX, vl))
                vr = max(-FWD_BURST_TURN_VMAX, min(FWD_BURST_TURN_VMAX, vr))
            elif vl > 0 and vr > 0:
                if self.fwd_burst >= FWD_BURST_MAX:
                    self._fault(0x0207, self.fwd_burst, 2)
                    self._event("edge_stop", 7, "fwd_quota")
                    self.lock207 = True
                    self.state = ST["FAULT"]
                    self.armed = False
                    self.ml.v_ref = self.mr.v_ref = 0.0
                    return
                self._fwd_take()
            self._braking = False
            self.ml.v_ref = max(-110.0, min(110.0, vl))
            self.mr.v_ref = max(-110.0, min(110.0, vr))
            self.last_motion_us = self.clock_us
            self._move = None
        elif t == F.TABLE_PRESET:
            self._apply_preset(fr.payload)
            self._emit(F.ACK, F.p_ack(t, fr.seq, 0))
        elif t == F.CONFIG:
            self._apply_config(fr.payload)
            self._emit(F.ACK, F.p_ack(t, fr.seq, 0))
        elif t == F.TIME_SYNC_REQ:
            if len(fr.payload) >= 4:
                (t0,) = __import__("struct").unpack_from("<I", fr.payload, 0)
                self._emit(F.TIME_SYNC_RESP,
                           F.p_timesync_resp(t0, self.clock_us & 0xFFFFFFFF))

    def _apply_preset(self, p: bytes) -> None:
        if len(p) < 6:
            self._emit(F.ACK, F.p_ack(F.TABLE_PRESET, 0, 1))
            return
        self.preset_id = p[0]
        self.preset_budget = p[1] or 20
        self.preset_roi = p[2]
        self.preset_jump = p[3] or EDGE_JUMP_MM
        self.preset_vmax = p[4] or 110.0
        self.preset_flags = p[5]
        # I1 v1.2：换桌面 → r_ref 重学
        self.ref_learned = False
        self._ref_learn_at = self.clock_us / 1000.0 + REF_LEARN_MS
        # v3.2：0x07 同时是"重跑自检"入口 —— 该路恢复才清硬件型禁行
        if self.ban_hw:
            ok_front = self.ban_hw & 1 and TOF_VALID_MIN_MM <= self._tof(self.edge_ahead) <= TOF_VALID_MAX_MM
            ok_rear = self.ban_hw & 2 and TOF_VALID_MIN_MM <= self._tof(self.edge_behind) <= TOF_VALID_MAX_MM
            if (not (self.ban_hw & 1) or ok_front) and (not (self.ban_hw & 2) or ok_rear):
                self.ban_hw = 0
                self.ban_geo = 0
                self._lip_lost_ms = 0.0
                self._bad_ms = {"front": 0.0, "rear": 0.0}
                if self.fault_flags == 0x0206:
                    self.fault_flags = 0
                    self.state = ST["HOLD"]
                    self._event("boot_ok", 1, "selfcheck")
            else:
                self._event("selftest_fail", 2, "channel_not_recovered")
        gm = 0
        for i, v in enumerate(self._ir()):
            if v:
                gm |= 1 << (3 + i)
        for i in range(3):
            gm |= 1 << i
        self._emit(F.TABLE_PRESET, F.p_preset_resp(self.preset_id, gm, 3))

    def _ir(self):
        """5 路下视：FL FR RL RR LIP"""
        fa = self.edge_ahead > 8.0
        re = self.edge_behind > 8.0
        return [fa, fa, re, re, fa]

    def _tof_min(self) -> int:
        """3 颗 ToF 的最小有效斜距（0~250，255=全无效）"""
        vals = [self._tof(self.edge_ahead), self._tof(self.edge_ahead),
                self._tof(self.edge_behind)]
        vals = [v for v in vals if TOF_VALID_MIN_MM <= v <= TOF_VALID_MAX_MM]
        if not vals:
            return 255
        return min(250, int(round(min(vals))))

    def _tof_ref_mm(self) -> int:
        """I2 v1.3：两前 ToF 的 r_ref 取较小者；0~250（>250 饱和），255=未学习"""
        if not self.ref_learned:
            return 255
        return min(250, int(round(self.tof_ref)))

    def _apply_config(self, p: bytes) -> None:
        if len(p) < 2:
            return
        kl, vl = p[0], p[1]
        key = p[2:2 + kl].decode("utf-8", "ignore")
        val = p[2 + kl:2 + kl + vl].decode("utf-8", "ignore")
        if key == "vmax":
            try:
                self.vmax = max(30.0, min(110.0, float(val) * 1000))
            except ValueError:
                pass
        self._emit(F.CONFIG_REPORT, json.dumps(
            {"table": getattr(self, "_table", "light_matte"),
             "vmax": round(self.vmax / 1000, 3)}).encode())

    def _apply_move(self, d: dict) -> None:
        kind, sp = d["kind"], d["speed_pct"]
        amount = d["amount"]

        # 0x0207（LATCH_TURN_OR_POWER）：只允许转向，≤90°/次、vmax 0.06m/s
        if self.lock207:
            deg = abs(amount) / 10.0
            if kind not in (3, 4, 5, 6) or (amount and deg > FWD_BURST_TURN_MAX_DEG):
                self._event("clamped", 8, "fwd_quota_lock")
                return

        # 前进配额：第 3 次拒绝 + FAULT(0x0207) + EVENT(0x51) reason=配额
        if kind in (1, 7):
            if self.fwd_burst >= FWD_BURST_MAX:
                self._fault(0x0207, self.fwd_burst, 2)
                self._event("edge_stop", 7, "fwd_quota")
                self.lock207 = True
                self.state = ST["FAULT"]
                self.armed = False
                self.ml.v_ref = self.mr.v_ref = 0.0
                self._move = None
                return
            self._fwd_take()

        self._braking = False
        cap = FWD_BURST_TURN_VMAX if self.lock207 else self.vmax
        v = cap * max(0, min(100, sp)) / 100.0
        self._move = None
        if kind == 0:
            self.ml.v_ref = self.mr.v_ref = 0.0
        elif kind in (1, 2):
            s = v if kind == 1 else -v
            self.ml.v_ref = self.mr.v_ref = s
            if amount:
                mm = abs(amount) / 10.0  # amount: 0.1mm
                self._move = dict(kind="dist", target=mm, start=self.x,
                                  dir=1 if s > 0 else -1,
                                  timeout=d["timeout_ms"], vmax=abs(s))
        elif kind in (3, 4):
            s = v * (1 if kind == 3 else -1)
            self.ml.v_ref, self.mr.v_ref = s * 0.35, s
        elif kind in (5, 6):
            w = v * (1 if kind == 5 else -1)  # 轮速 -> 角速度
            self.ml.v_ref, self.mr.v_ref = -w, w
            if amount:
                deg = abs(amount) / 10.0
                self._move = dict(kind="yaw", target=math.radians(deg), start=self.yaw,
                                  dir=1 if w > 0 else -1, timeout=d["timeout_ms"],
                                  vmax=abs(w))
        elif kind == 7:
            self.ml.v_ref = self.mr.v_ref = 40.0
            self._move = dict(kind="edge", target=0, dir=1,
                              timeout=d["timeout_ms"] or 5000)
        self.last_motion_us = self.clock_us

    # ---------------- 推进 ----------------
    def tick(self, dt_ms: float) -> None:
        dt_s = dt_ms / 1000.0
        self.clock_us += int(dt_ms * 1000)
        t_ms = self.clock_us / 1000.0

        if not self._injected and t_ms >= self._inject_at * 1000:
            self._injected = True
            self._do_inject()

        # r_ref 上电学习：静止 3s（5 点中位数，此处桌面恒定 66.25 → 66）
        if not self.ref_learned and t_ms >= self._ref_learn_at:
            if abs(self.ml.v) < 1 and abs(self.mr.v) < 1:
                self.ref_learned = True
                self.tof_ref = int(round(TOF_SLANT_ON_TABLE))

        # deadman
        if self.auto_hb:
            self.last_hb_us = self.clock_us
        if (self.clock_us - self.last_hb_us) > 300_000 and not self._deadman_sent:
            if self.ml.v_ref or self.mr.v_ref:
                self.ml.v_ref = self.mr.v_ref = 0.0
                self._move = None
                self._braking = True
                self._event("deadman", 0, "hb>300ms")
            self._deadman_sent = True
            self.state = ST["L4"] if self.state not in (ST["ESTOP"], ST["FAULT"]) else self.state

        # 电机
        self.ml.step(dt_s, force_stall=self._force_stall, braking=self._braking)
        self.mr.step(dt_s, force_stall=self._force_stall, braking=self._braking)
        ds = (self.ml.v + self.mr.v) / 2.0 * dt_s
        self.x += ds
        self.yaw += (self.mr.v - self.ml.v) / GAUGE_MM * dt_s
        self.edge_ahead -= ds
        self.edge_behind += ds

        # 距离 / 角度闭环（模拟固件里的里程环 + 到点前减速）
        if self._move:
            m = self._move
            if m["kind"] == "dist":
                rem = m["target"] - abs(self.x - m.get("start", 0.0))
                if rem <= 0.5:
                    self.ml.v_ref = self.mr.v_ref = 0.0
                    self._braking = True
                    self._move = None
                else:
                    v = min(abs(m.get("vmax", 110.0)), math.sqrt(2 * 300.0 * rem))
                    self.ml.v_ref = self.mr.v_ref = v * m["dir"]
            elif m["kind"] == "yaw":
                rem = m["target"] - abs(self.yaw - m.get("start", 0.0))
                if rem <= 0.01:
                    self.ml.v_ref = self.mr.v_ref = 0.0
                    self._braking = True
                    self._move = None
                else:
                    v = min(abs(m.get("vmax", 60.0)), 60 * math.sqrt(max(rem, 0)))
                    self.ml.v_ref, self.mr.v_ref = -v * m["dir"], v * m["dir"]

        # 堵转
        for name, mot in (("L", self.ml), ("R", self.mr)):
            if mot.stall_detected(dt_s) and name not in [f[0] for f in self.faults]:
                self._fault(0x0210, 1 if name == "L" else 2, 2)
                mot.v_ref = 0.0
                self.state = ST["FAULT"]

        # 防跌落（RFC-15：Δr / 绝对 / 无效 2 帧 / Δr<-40 障碍）
        hit, reason, side = self._edge_rule()
        dt_ms = 5.0
        # 23ms 确认（20ms 采样 + 2ms 判定 + 1ms 动作），与固件 EDGE_CONFIRM_MS 一致
        if hit and self.state != ST["EDGE_STOP"]:
            self._edge_cfm_ms += dt_ms
            if self._edge_cfm_ms >= EDGE_CONFIRM_MS:
                self._edge_cfm_ms = 0.0
                if reason == 4:
                    self._obstacle_stop(side)
                else:
                    self._edge_stop(side, reason)
        else:
            self._edge_cfm_ms = 0.0
            if not hit:
                self._obstacle = False

        # 唇口（8mm）恒无地面 >900ms → 硬件型禁行（转向无效）
        if self.edge_ahead <= 8.0:
            self._lip_lost_ms += dt_ms
        else:
            self._lip_lost_ms = 0.0
        if self._lip_lost_ms >= LIP_TOF_FAIL_MS and not (self.ban_hw & 1):
            self.ban_hw |= 1
            self.ban_geo |= 1
            if self.fault_flags != 0x0206:
                self._fault(0x0206, 3, 2)
                self.state = ST["FAULT"]
                self.armed = False
                self.ml.v_ref = self.mr.v_ref = 0.0
                self._braking = True

        # 停车后 400ms 请求后退 20mm（运动学等效：x 退 20，光斑回台面）
        if self.state == ST["EDGE_STOP"] and not self._backoff_done \
                and (t_ms - self._t_last_edge) > 400.0:
            self._backoff_done = True
            self.x -= EDGE_BACKOFF_MM
            self.edge_ahead += EDGE_BACKOFF_MM
            self.edge_behind -= EDGE_BACKOFF_MM

        # v3.2 §3.2.3：几何型禁行 = 后退 20mm 完成 / 转向 ≥45° / 30s 无事件
        if self.state == ST["EDGE_STOP"] and (t_ms - self._t_last_edge) > 1200.0:
            self.ban_geo = 0                        # 20mm 后退完成 + 结算
            if self.fault_flags == 0:
                self.state = ST["HOLD"]
        if self.ban_geo and (t_ms - self._t_last_edge) > 30000.0:
            self.ban_geo = 0

        # 前进配额：位移结算 / 转向 ≥45° 清 / 30s 静默清
        moving = abs(self.ml.v) > 1 or abs(self.mr.v) > 1
        if self._fwd_pending is not None and not moving and not self._move:
            self._fwd_settle()
        dyaw = abs(self.yaw - self._last_yaw)
        self._last_yaw = self.yaw
        if dyaw > 1e-9:
            self._turn_accum_deg += math.degrees(dyaw)
        if self._turn_accum_deg >= FWD_BURST_CLEAR_TURN_DEG:
            self._turn_accum_deg = 0.0
            self.fwd_burst = 0
            self.ban_geo = 0                 # 转向只解几何型；ban_hw 不动
            if self.lock207:
                self.lock207 = False
                self.fault_flags = 0
                self.state = ST["HOLD"]
                self._event("recover", 1, "fwd_quota_cleared")
        if self.fwd_burst and (t_ms - self.t_last_fwd) > FWD_BURST_CLEAR_S * 1000.0 \
                and (t_ms - self._t_last_edge) > FWD_BURST_CLEAR_S * 1000.0:
            self.fwd_burst = 0

        # 关节插补
        self.motion.step(t_ms)

        # 电量
        moving = abs(self.ml.v) > 1 or abs(self.mr.v) > 1
        busy = self.motion.busy
        self.batt.step(dt_s, 4.30 if (moving or busy) else 1.65)

        if moving and self.state in (ST["ARMED"], ST["HOLD"]):
            self.state = ST["MOVING"]
        elif not moving and self.state == ST["MOVING"] and not busy:
            self.state = ST["ARMED"]

        if self.clock_us - self.last_state_us >= 50_000 and not self._no_state:
            self.last_state_us = self.clock_us
            p = self._state_payload()
            self.last_state_payload = p
            self._emit(F.STATE, p)

    # ---------------- 内部 ----------------
    def _tof(self, edge_mm: float) -> float:
        return TOF_SLANT_MM if edge_mm > LOOKAHEAD_MM else 700.0

    def _edge_rule(self):
        """§3.2.1 五条规则（每颗 ToF 独立判）；返回 (hit, reason, side)"""
        any_invalid = False
        for side, r in (("front", self._tof(self.edge_ahead)),
                        ("rear", self._tof(self.edge_behind))):
            if r < TOF_VALID_MIN_MM or r > TOF_VALID_MAX_MM:
                any_invalid = True
                self._bad_ms[side] += 5.0
                self._bad_frames += 1
                if self._bad_ms[side] >= LIP_TOF_FAIL_MS:
                    # v3.2：持续无目标 >900ms → 硬件型禁行 + 0x0206
                    bit = 1 if side == "front" else 2
                    self.ban_geo |= bit
                    self.ban_hw |= bit
                    if self.fault_flags != 0x0206:
                        self._fault(0x0206, 3, 2)
                if self._bad_frames >= EDGE_RISE_FRAMES:
                    return True, 3, side               # 规则3（23ms，只报 EVENT）
                continue
            self._bad_ms[side] = 0.0
            d = r - self.tof_ref
            if d > self.preset_jump:
                return True, 1, side                   # 规则1
            if r > EDGE_ABS_MM and self.tof_ref < EDGE_ABS_GUARD_REF_MM:
                return True, 2, side                   # 规则2
            if d < OBSTACLE_FALL_MM:
                return True, 4, side                   # 规则4（不锁存）
        if not any_invalid:
            self._bad_frames = 0
        return False, 0, "front"

    def _edge_stop(self, side: str, reason: int) -> None:
        self.ml.v_ref = self.mr.v_ref = 0.0
        self._braking = True
        self._move = None
        self._fwd_pending = None
        self.state = ST["EDGE_STOP"]
        self._backoff_done = False
        self.armed = False
        self.ban_geo |= 1 if side == "front" else 2
        if reason != 3:                            # v3.2：23ms 内不提故障
            self._fault(0x0010 if side == "front" else 0x0012, reason, 2)
        self._t_last_edge = self.clock_us / 1000.0
        self._event("edge_stop", reason,
                    json.dumps({"edge_mm": round(self.edge_ahead if side == "front"
                                                 else self.edge_behind, 1)}))

    def _obstacle_stop(self, side: str) -> None:
        """规则4：只停车，不锁存、不取消 armed"""
        self.ml.v_ref = self.mr.v_ref = 0.0
        self._braking = True
        self._move = None
        self._fwd_pending = None
        if not self._obstacle:
            self._obstacle = True
            self._event("edge_warn", 5, json.dumps({"side": side}))

    def _fwd_settle(self) -> None:
        start, self._fwd_pending = self._fwd_pending, None
        if start is None:
            return
        if self.x - start > 5.0:
            self.fwd_burst = min(255, self.fwd_burst + 1)

    def _fwd_take(self) -> None:
        self._fwd_settle()
        self._fwd_pending = self.x
        self.t_last_fwd = self.clock_us / 1000.0

    def _do_inject(self) -> None:
        if "estop" in self._inject:
            self.estop = True
            self.armed = False
            self.state = ST["ESTOP"]
            self.ml.v_ref = self.mr.v_ref = 0.0
            self._fault(0x0001, 0, 2)
            self._event("estop", 1, "inject")
        if "stall" in self._inject:
            self._force_stall = True
        if "edge" in self._inject:
            self.edge_ahead = LOOKAHEAD_MM + 2.0
        if "crc" in self._inject:
            self._crc_burst = 3
        if "dead" in self._inject:
            self._no_state = True
        if "hb_loss" in self._inject:
            self.last_hb_us = -10**9

    def _state_payload(self) -> bytes:
        rpm = lambda v: int(v / (math.pi * WHEEL_DIA_MM) * 60 * 10)
        cur = lambda v: int(20 + abs(v) / 110.0 * 180)
        flags = (1 << 0 if self.armed else 0) | (1 << 1 if self.estop else 0) \
            | (1 << 4 if self.state == ST["MOVING"] else 0) \
            | (1 << 5 if self.armed else 0)
        return F.p_state(
            ts_us=self.clock_us,
            vbat_mv=int(self.batt.vbat * 1000),
            soc=int(self.batt.soc * 100),
            flags=flags,
            ibat_ma=int(self.batt.current * 1000),
            joints=self.motion.snapshot(),
            rpm=[rpm(self.ml.v), rpm(self.mr.v)],
            ma=[cur(self.ml.v), cur(self.mr.v)],
            tof=[int(self._tof(self.edge_ahead)), int(self._tof(self.edge_ahead))],
            tof_rear=int(self._tof(self.edge_behind)),
            ir_mask=sum((1 << i) if v else 0 for i, v in enumerate(self._ir())),
            imu=[0, 0, 1000, 0, 0, int(math.degrees((self.mr.v - self.ml.v) / GAUGE_MM) * 10)],
            state=self.state, degrade=self.degrade,
            fault_flags=self.fault_flags, fault_count=self.fault_count,
            filler_ver=getattr(self, "filler_ver", 0),
            table_preset=getattr(self, "preset_id", 0),
            tof_min_mm=self._tof_min(),
            tof_ref_mm=self._tof_ref_mm(),
            fwd_burst=self.fwd_burst,
        )


EVENT_CODES = {
    "wake": 0x01, "attn_start": 0x02, "vad_begin": 0x03, "vad_end": 0x04,
    "cmd_word": 0x05, "boot_ok": 0x30, "selftest_fail": 0x31, "deadman": 0x40,
    "pi_reset": 0x41, "estop": 0x42, "clamped": 0x43, "eye_ahead_fix": 0x44,
    "underrun": 0x45, "speak_end": 0x46, "clock_jump": 0x47, "up_overflow": 0x48,
    "seq_regress": 0x49, "edge_warn": 0x50, "edge_stop": 0x51, "stall": 0x52,
    "grip_empty": 0x53, "degrade": 0x60, "recover": 0x61,
}


# ------------------------- 传输层 / CLI -------------------------

def run_transport(core: Core, args) -> None:
    if args.transport == "stdio":
        stop = threading.Event()

        def reader():
            while not stop.is_set():
                b = sys.stdin.buffer.read1(4096)
                if not b:
                    stop.set()
                    return
                core.feed(b)

        threading.Thread(target=reader, daemon=True).start()
        t_next = time.monotonic()
        while not stop.is_set():
            core.tick(5.0)
            for f in core.drain():
                sys.stdout.buffer.write(f)
            sys.stdout.buffer.flush()
            t_next += 0.005
            time.sleep(max(0.0, t_next - time.monotonic()))
    elif args.transport == "tcp":
        import socket
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("127.0.0.1", args.port))
        srv.listen(1)
        print(f"[fake_mcu] listening 127.0.0.1:{args.port}", file=sys.stderr)
        conn, _ = srv.accept()
        conn.settimeout(0.005)
        t_next = time.monotonic()
        while True:
            core.tick(5.0)
            for f in core.drain():
                conn.sendall(f)
            try:
                b = conn.recv(4096)
                if b:
                    core.feed(b)
            except socket.timeout:
                pass
            t_next += 0.005
            time.sleep(max(0.0, t_next - time.monotonic()))
    else:  # loop（演示/自测）
        total_ms = args.duration * 1000.0
        step = 5.0
        t = 0.0
        script = (args.script or "").strip()
        if script:
            _preload_script(core, script)
        while t < total_ms:
            core.tick(step)
            t += step
            if args.print and int(t) % 1000 == 0:
                st = F.parse_state(core.last_state_payload)
                print(json.dumps({k: st[k] for k in
                                  ("soc", "state", "joints", "tof", "tof_rear")},
                                 ensure_ascii=False), file=sys.stderr)
        if args.print:
            print(f"[fake_mcu] events={len(core.faults)} faults={core.faults}", file=sys.stderr)
            print(f"[fake_mcu] x={core.x:.1f}mm yaw={math.degrees(core.yaw):.1f}° "
                  f"edge_ahead={core.edge_ahead:.1f}mm soc={core.batt.soc*100:.1f}%",
                  file=sys.stderr)


def _preload_script(core: Core, name: str) -> None:
    """给演示脚本喂一段真实协议帧，走和 Pi 完全相同的入口。"""
    core.feed(F.encode(F.HEARTBEAT, 1, F.p_heartbeat(0x03, 0)))
    core.tick(5)
    core.feed(F.encode(F.ARM, 2, F.p_arm()))
    core.tick(5)
    if name == "forward":
        core.feed(F.encode(F.MOVE, 3, F.p_move(1, 60, 3000, 5000)))
    elif name == "spin":
        core.feed(F.encode(F.MOVE, 3, F.p_move(5, 50, 3600, 8000)))
    elif name == "wave":
        segs = [(5, 0, 600, 0, 400, 1), (6, 0, 600, 0, 400, 1),
                (3, 0, 100, 0, 150, 1), (4, 0, 100, 0, 150, 1)]
        core.feed(F.encode(F.MOTION_SCRIPT, 3, F.p_motion_script(0, 1, segs)))
    elif name == "demo":
        segs = [(1, 0, 600, 200, 600, 1), (2, 0, 250, 100, 500, 1),
                (3, 0, 120, 0, 150, 1), (4, 0, 120, 0, 150, 1)]
        core.feed(F.encode(F.MOTION_SCRIPT, 3, F.p_motion_script(0, 2, segs)))
        core.feed(F.encode(F.MOVE, 4, F.p_move(1, 50, 1200, 6000)))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser("fake_mcu")
    ap.add_argument("--transport", default="loop",
                    choices=["stdio", "tcp", "loop"])
    ap.add_argument("--port", type=int, default=7801)
    ap.add_argument("--duration", type=float, default=10.0)
    ap.add_argument("--script", default="", choices=["", "forward", "spin", "wave", "demo"])
    ap.add_argument("--inject", default="", help="逗号分隔: stall,edge,estop,crc,dead,hb_loss")
    ap.add_argument("--inject-at", type=float, default=1.0)
    ap.add_argument("--table", default=str(DEFAULT_TABLE))
    ap.add_argument("--print", action="store_true")
    args = ap.parse_args(argv)
    inject = [x for x in args.inject.split(",") if x]
    core = Core(table_path=args.table, inject=inject, inject_at=args.inject_at,
                auto_hb=(args.transport == "loop"))
    run_transport(core, args)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
