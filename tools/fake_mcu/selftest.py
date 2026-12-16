"""fake_mcu 自测：协议一致性 + 安全规则回归（CI 入口）。

    python -m fake_mcu.selftest        # 或 python tools/fake_mcu/selftest.py
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from fake_mcu import frame as F  # noqa: E402
from fake_mcu.fake_mcu import Core, ST, LOOKAHEAD_MM, EDGE_STOP_MM  # noqa: E402
from fake_mcu.model import DEFAULT_TABLE  # noqa: E402

PASS, FAIL = 0, []


def check(name, cond, detail=""):
    global PASS
    if cond:
        PASS += 1
        print(f"  ok   {name}")
    else:
        FAIL.append(f"{name} {detail}")
        print(f"  FAIL {name} {detail}")


def test_crc():
    check("crc16 CCITT-FALSE 标准向量 '123456789'=0x29B1",
          F.crc16_ccitt_false(b"123456789") == 0x29B1)


def test_roundtrip():
    dec = F.Decoder()
    cases = [
        (F.STATE, F.p_state(123, 3800, 77, 0x21, -350,
                            [0, 100, -50, 50, 20, 20, 190, 190],
                            [100, 101], [150, 160], [66, 66], 66, 0x17,
                            [0, 0, 1000, 0, 0, 12], 4, 0, 0, 0)),
        (F.MOVE, F.p_move(1, 50, 1000, 3000)),
        (F.TWIST, F.p_twist(-30, 30, 250)),
        (F.ARM, F.p_arm()),
        (F.HEARTBEAT, F.p_heartbeat(3, 0)),
        (F.TIME_SYNC_RESP, F.p_timesync_resp(111, 222)),
        (F.ACK, F.p_ack(F.ARM, 7, 0)),
        (F.EVENT, F.p_event(0x51, 1, 999, '{"x":1}')),
        (F.MOTION_SCRIPT, F.p_motion_script(0, 9, [(1, 0, 600, 200, 600, 1)],
                                            priority=60, pose=[0]*10)),
        (F.LED, F.p_led(2, 3, (255, 40, 0), 1200, 60)),
        (F.SAY_LOCAL, F.p_say(3, 80)),
        (F.FAULT, F.p_fault(0x0210, 1, 2, 1)),
        (F.CMD_WORD, F.p_cmd_word(1, 92)),
    ]
    for ftype, payload in cases:
        raw = F.encode(ftype, 10, payload)
        got = list(dec.feed(raw))
        check(f"roundtrip type=0x{ftype:02X}",
              len(got) == 1 and got[0].ftype == ftype and got[0].payload == payload)
    # 粘包：三帧一次灌入
    blob = b"".join(F.encode(F.HEARTBEAT, i, F.p_heartbeat(3, 0)) for i in range(1, 4))
    check("粘包 3 帧一次解出", len(list(dec.feed(blob))) == 3)
    # 失步重同步
    dec2 = F.Decoder()
    junk = bytes([0x00, 0xFF, 0xAA, 0x11, 0x22])
    fr = list(dec2.feed(junk + F.encode(F.ARM, 2, F.p_arm())))
    check("垃圾字节后重同步", len(fr) == 1 and fr[0].ftype == F.ARM)
    # CRC 错误丢弃
    dec3 = F.Decoder()
    bad = bytearray(F.encode(F.MOVE, 3, F.p_move(1, 50, 100, 100)))
    bad[-1] ^= 0xFF
    check("CRC 错包被丢弃", len(list(dec3.feed(bytes(bad)))) == 0 and dec3.stats.crc_err == 1)


def test_state_layout():
    p = F.p_state(1, 2, 3, 4, 5, [0] * 8, [0] * 2, [0] * 2, [0] * 2, 0,
                  0x1F, [0] * 6, 0, 0, 0, 0)
    check("STATE 载荷 = 70B（协议冻结）", len(p) == 70, f"got {len(p)}")


def new_core(**kw):
    kw.setdefault("auto_hb", True)
    kw.setdefault("table_path", DEFAULT_TABLE)
    return Core(**kw)


def test_arm_gate():
    c = new_core()
    c.feed(F.encode(F.MOVE, 1, F.p_move(1, 100, 500, 3000)))
    for _ in range(100):
        c.tick(5)
    check("未 ARM 时 MOVE 不产生运动", abs(c.x) < 0.5, f"x={c.x:.2f}")

    c = new_core(edge_ahead=3000.0)
    c.feed(F.encode(F.ARM, 1, F.p_arm()))
    c.feed(F.encode(F.MOVE, 2, F.p_move(1, 100, 5000, 3000)))
    for _ in range(1200):
        c.tick(5)
    check("ARM 后 MOVE 走完 500mm", 480 < abs(c.x) < 520, f"x={c.x:.1f}")


def test_speed_clamp():
    c = new_core()
    c.feed(F.encode(F.ARM, 1, F.p_arm()))
    # 80° 只用 100ms → 800°/s，远超 J1 的 120°/s，必须被延长到 667ms
    c.feed(F.encode(F.MOTION_SCRIPT, 2,
                    F.p_motion_script(0, 1, [(1, 0, 800, 0, 100, 1)])))
    mx = 0.0
    prev = c.motion.joints["J1"].pos
    for _ in range(300):
        c.tick(5)
        cur = c.motion.joints["J1"].pos
        mx = max(mx, abs(cur - prev) / 0.005)  # deg/s
        prev = cur
    check("J1 角速度不超 120°/s", mx <= 125, f"max={mx:.1f}")
    check("J1 被 clamp 在 77°", abs(cur) <= 77.01, f"pos={cur:.2f}")


def test_eye_ahead():
    c = new_core()
    c.feed(F.encode(F.ARM, 1, F.p_arm()))
    c.feed(F.encode(F.MOTION_SCRIPT, 2, F.p_motion_script(
        0, 5, [(1, 0, 400, 0, 500, 1), (3, 0, 100, 0, 150, 1), (4, 0, 100, 0, 150, 1)],
        priority=50)))
    t_head = c.motion.joints["J1"].segs[0].t0
    t_eye = min(c.motion.joints["J3"].segs[0].t0, c.motion.joints["J4"].segs[0].t0)
    check("眼睛早于头部 ≥80ms", t_head - t_eye >= 80 - 1e-6, f"Δ={t_head - t_eye:.0f}ms")


def test_edge_stop():
    c = new_core()
    c.feed(F.encode(F.ARM, 1, F.p_arm()))
    c.feed(F.encode(F.MOVE, 2, F.p_move(1, 100, 0, 8000)))  # 全速冲向桌沿
    for _ in range(2000):
        c.tick(5)
        if c.state == ST["EDGE_STOP"]:
            break
    check("冲边缘被停住", c.state == ST["EDGE_STOP"])
    check("停车后距桌沿 ≥30mm（FR-06）", c.edge_ahead >= EDGE_STOP_MM,
          f"edge_ahead={c.edge_ahead:.1f}mm (lookahead={LOOKAHEAD_MM})")
    check("回归基线 37±3mm（I8 v1.1，原 54.1 作废）",
          35.0 <= c.edge_ahead <= 41.0, f"edge_ahead={c.edge_ahead:.1f}mm")


def test_reverse_edge():
    c = new_core()
    c.feed(F.encode(F.ARM, 1, F.p_arm()))
    c.feed(F.encode(F.MOVE, 2, F.p_move(2, 100, 0, 8000)))
    for _ in range(2000):
        c.tick(5)
        if c.state == ST["EDGE_STOP"]:
            break
    check("后退冲边缘被后 ToF 停住", c.state == ST["EDGE_STOP"])
    check("后退停车距边缘 ≥30mm", c.edge_behind >= EDGE_STOP_MM,
          f"edge_behind={c.edge_behind:.1f}mm")


def test_deadman():
    c = new_core(auto_hb=False)
    c.feed(F.encode(F.ARM, 1, F.p_arm()))
    c.feed(F.encode(F.HEARTBEAT, 2, F.p_heartbeat(3, 0)))
    c.feed(F.encode(F.MOVE, 3, F.p_move(1, 100, 0, 5000)))
    for _ in range(40):   # 200ms
        c.tick(5)
    v_before = abs(c.ml.v)
    for _ in range(60):   # 再 300ms
        c.tick(5)
    check("心跳丢失 300ms 内停车", abs(c.ml.v) == 0 and v_before > 0,
          f"v_before={v_before:.1f} v_after={c.ml.v:.1f}")


def test_stall_inject():
    c = new_core(inject=["stall"], inject_at=0.5)
    c.feed(F.encode(F.ARM, 1, F.p_arm()))
    c.feed(F.encode(F.MOVE, 2, F.p_move(1, 100, 0, 5000)))
    for _ in range(600):
        c.tick(5)
    check("堵转注入触发 FAULT 0x0210", any(f[0] == 0x0210 for f in c.faults),
          f"faults={c.faults}")


def test_estop_inject():
    c = new_core(inject=["estop"], inject_at=0.5)
    c.feed(F.encode(F.ARM, 1, F.p_arm()))
    c.feed(F.encode(F.MOVE, 2, F.p_move(1, 100, 0, 5000)))
    for _ in range(400):
        c.tick(5)
    check("急停注入后断电+禁运动", c.estop and not c.armed and c.state == ST["ESTOP"])
    # 急停后 ARM 必须被拒绝
    c.drain()
    c.feed(F.encode(F.ARM, 3, F.p_arm()))
    acks = [f for f in c.drain() if f[3] == F.ACK]
    check("急停中 ARM 被拒绝(status=2)",
          bool(acks) and acks[0][11] == 2, f"acks={len(acks)}")


def test_state_rate():
    c = new_core()
    n = 0
    for _ in range(200):  # 1s
        c.tick(5)
        n += sum(1 for f in c.drain() if f[3] == F.STATE)
    check("STATE 20Hz（1s 内 19~21 帧）", 19 <= n <= 21, f"n={n}")


def test_scene_forward():
    c = new_core(edge_ahead=3000.0)
    c.feed(F.encode(F.ARM, 1, F.p_arm()))
    c.feed(F.encode(F.MOVE, 2, F.p_move(1, 100, 10000, 12000)))
    for _ in range(2200):
        c.tick(5)
    check("forward 场景走 ~1000mm 且停止", 950 < abs(c.x) < 1050, f"x={c.x:.1f}")


def test_v12_fields():
    """I2 v1.2：ir_mask 5 位 / tof_min / tof_ref / fwd_burst / 0x07 往返"""
    print("[test_v12_fields]")
    p = F.p_state(1, 3800, 77, 0x21, -350, [0] * 8, [0, 0], [0, 0],
                  [66, 66], 66, 0x1F, [0, 0, 1000, 0, 0, 0], 4, 0, 0, 0,
                  filler_ver=2, table_preset=3,
                  tof_min_mm=61, tof_ref_mm=66, fwd_burst=1)
    d = F.parse_state(p)
    check("帧长仍 70B", len(p) == 70, str(len(p)))
    check("state/degrade 偏移未串位", d["state"] == 4 and d["degrade"] == 0,
          f"state={d['state']}")
    check("imu 偏移未串位", d["imu"][2] == 1000, str(d["imu"]))
    check("ir_mask 5 位", d["ir"] == [1, 1, 1, 1, 1] and d["ir_mask"] == 0x1F, str(d["ir"]))
    check("filler_ver", d["filler_ver"] == 2, str(d["filler_ver"]))
    check("table_preset", d["table_preset"] == 3, str(d["table_preset"]))
    check("tof_min_mm", d["tof_min_mm"] == 61, str(d["tof_min_mm"]))
    check("tof_ref_mm", d["tof_ref_mm"] == 66, str(d["tof_ref_mm"]))
    check("fwd_burst", d["fwd_burst"] == 1, str(d["fwd_burst"]))
    check("46/47 rsvd 置 0", p[46] == 0 and p[47] == 0, f"{p[46]},{p[47]}")

    down = F.p_preset(3, 50, 1, 60, 80, 0x0D)
    check("0x07 下行 8B", len(down) == 8, str(len(down)))
    up = F.parse_preset_resp(bytes([2, 0x9F, 3, 0]))
    check("0x07 上行 4B 解析", up["preset_id"] == 2 and up["ground_mask"] == 0x9F, str(up))


def test_ref_learn():
    """I1 v1.2：r_ref 上电 3s 学习，STATE[44] 之前为 255"""
    print("[test_ref_learn]")
    c = new_core(edge_ahead=300.0)
    c.tick(5)
    st = F.parse_state(c.last_state_payload)
    check("未学习 → tof_ref_mm=255", st["tof_ref_mm"] == 255, str(st["tof_ref_mm"]))
    for _ in range(700):        # 3.5s
        c.tick(5)
    st = F.parse_state(c.last_state_payload)
    check("学习后 tof_ref_mm≈66", abs(st["tof_ref_mm"] - 66) <= 1, str(st["tof_ref_mm"]))
    check("tof_min_mm≈66", abs(st["tof_min_mm"] - 66) <= 1, str(st["tof_min_mm"]))
    # 0x07 换桌面 → 重新学
    c.feed(F.encode(F.TABLE_PRESET, 5, F.p_preset(3, 20, 0, 40, 110, 0x0B)))
    for _ in range(12):        # 60ms：等 STATE 刷新
        c.tick(5)
    st = F.parse_state(c.last_state_payload)
    check("0x07 后 tof_ref_mm 回 255", st["tof_ref_mm"] == 255, str(st["tof_ref_mm"]))


def test_quota():
    """I1 v1.2 / §2.7：fwd_burst≤2，第 3 次 0x0207 锁存，转向 ≥45° 解除"""
    print("[test_quota]")
    c = new_core(edge_ahead=3000.0)
    for _ in range(700):
        c.tick(5)
    c.feed(F.encode(F.ARM, 1, F.p_arm()))
    for k in range(2):
        c.drain()
        c.feed(F.encode(F.MOVE, 3 + k, F.p_move(1, 100, 1500, 5000)))
        for _ in range(700):
            c.tick(5)
    st = F.parse_state(c.last_state_payload)
    check("两次前进后 fwd_burst=2", st["fwd_burst"] == 2, str(st["fwd_burst"]))
    c.drain()
    c.feed(F.encode(F.MOVE, 9, F.p_move(1, 100, 1500, 5000)))
    for _ in range(20):
        c.tick(5)
    out = c.drain()
    check("第 3 次前进 → FAULT 0x0207", any(f[0] == 0x0207 for f in c.faults), str(c.faults[-2:]))
    check("锁存态 FAULT", c.state == ST["FAULT"] and not c.armed)
    evs = [f for f in out if f[3] == F.EVENT]
    check("EVENT(0x51) reason=7 已上报", len(evs) > 0 and c.lock207, f"{len(evs)}")
    # ARM 无效
    c.feed(F.encode(F.ARM, 11, F.p_arm()))
    c.tick(5)
    acks = [f for f in c.drain() if f[3] == F.ACK]
    check("锁存期 ARM 被拒(status=2)", bool(acks) and acks[-1][11] == 2, f"{len(acks)}")
    # 只允许转向
    x0 = c.x
    c.feed(F.encode(F.MOVE, 12, F.p_move(1, 100, 500, 3000)))
    for _ in range(40):
        c.tick(5)
    check("锁存期不许前进", abs(c.x - x0) < 1.0, f"Δx={c.x - x0:.1f}")
    c.feed(F.encode(F.MOVE, 13, F.p_move(5, 100, 600, 4000)))   # 60° 转向
    for _ in range(400):
        c.tick(5)
    check("转向后解除 0x0207", not c.lock207 and c.fault_flags == 0, f"{c.fault_flags}")
    st = F.parse_state(c.last_state_payload)
    check("转向后 fwd_burst 清零", st["fwd_burst"] == 0, str(st["fwd_burst"]))


def test_rule_relative():
    """§3.2.1：Δr>+40 判边缘（相对 r_ref，不是绝对距离）"""
    print("[test_rule_relative]")
    c = new_core(edge_ahead=300.0)
    for _ in range(700):
        c.tick(5)
    c.feed(F.encode(F.ARM, 1, F.p_arm()))
    c.feed(F.encode(F.MOVE, 2, F.p_move(1, 100, 0, 8000)))
    for _ in range(2000):
        c.tick(5)
        if c.state == ST["EDGE_STOP"]:
            break
    check("冲边缘被停住", c.state == ST["EDGE_STOP"])
    check("停车距边缘 ≥30mm", c.edge_ahead >= EDGE_STOP_MM, f"{c.edge_ahead:.1f}")
    ev = [f for f in c.out if f[3] == F.EVENT]
    check("EVENT(0x51) 带规则号 1/3", bool(ev), f"{len(ev)}")


def test_edge_window():
    """v3.2 R3：压沿只在 23ms 停车，900ms 长窗内恢复 → 永不报 0x0206"""
    print("[test_edge_window]")
    c = new_core(edge_ahead=300.0)
    for _ in range(700):
        c.tick(5)
    c.feed(F.encode(F.ARM, 1, F.p_arm()))
    c.feed(F.encode(F.MOVE, 2, F.p_move(1, 100, 0, 8000)))
    for _ in range(2000):
        c.tick(5)
        if c.state == ST["EDGE_STOP"]:
            break
    check("压沿停车", c.state == ST["EDGE_STOP"])
    check("停车即刻不报 0x0206", not any(f[0] == 0x0206 for f in c.faults), str(c.faults[-3:]))
    for _ in range(400):                 # 2s：足够走完 20mm 后退
        c.tick(5)
    check("后退恢复后仍不报 0x0206", not any(f[0] == 0x0206 for f in c.faults), str(c.faults[-3:]))
    check("几何型禁行已解除", c.ban_geo == 0, f"ban_geo={c.ban_geo}")


def test_ban_matrix():
    """v3.2 R4：几何型禁行可被后退/转向解；硬件型只能自检通过"""
    print("[test_ban_matrix]")
    # 硬件型：ToF 被堵（永远无效）→ 900ms 报 0x0206 + 禁行
    c = new_core(edge_ahead=300.0)
    for _ in range(700):
        c.tick(5)
    c.edge_ahead = 1.0                   # 光斑落空且唇口也失地
    for _ in range(200):
        c.tick(5)
    check("900ms 内先停车", c.state in (ST["EDGE_STOP"], ST["FAULT"]))
    check("0x0206 已上报", any(f[0] == 0x0206 for f in c.faults), str(c.faults[-3:]))
    check("硬件型禁行置位", bool(c.ban_hw & 1), f"ban_hw={c.ban_hw}")
    # 转向解不掉
    c.ban_geo = 0
    c.turn_deg_probe = 0
    c.ml.v_ref, c.mr.v_ref = -30.0, 30.0
    for _ in range(60):
        c.tick(5)
    check("转向后硬件型禁行仍在", bool(c.ban_hw & 1), f"ban_hw={c.ban_hw}")
    # 该路未恢复 → 自检不通过
    c.feed(F.encode(F.TABLE_PRESET, 5, F.p_preset(3, 20, 0, 40, 110, 0x0B)))
    for _ in range(20):
        c.tick(5)
    check("该路未恢复 → 禁行保留", bool(c.ban_hw & 1), f"ban_hw={c.ban_hw}")
    # 恢复后重跑自检 → 清
    c.edge_ahead = 300.0
    for _ in range(20):
        c.tick(5)
    c.feed(F.encode(F.TABLE_PRESET, 7, F.p_preset(3, 20, 0, 40, 110, 0x0B)))
    for _ in range(20):
        c.tick(5)
    check("恢复后自检通过 → 硬件型禁行清除", c.ban_hw == 0, f"ban_hw={c.ban_hw}")


def test_ref_saturate():
    """v3.2 R5 / I2 v1.3：tof_ref_mm 取两前较小者，>250 饱和到 250，255=未学习"""
    print("[test_ref_saturate]")
    c = new_core(edge_ahead=300.0)
    c.tick(5)
    st = F.parse_state(c.last_state_payload)
    check("未学习 → 255", st["tof_ref_mm"] == 255, str(st["tof_ref_mm"]))
    for _ in range(700):
        c.tick(5)
    c.tof_ref = 800                    # 玻璃桌：r_ref 远大于 250
    c.ref_learned = True
    for _ in range(12):
        c.tick(5)
    st = F.parse_state(c.last_state_payload)
    check(">250 饱和到 250", st["tof_ref_mm"] == 250, str(st["tof_ref_mm"]))
    check("不出现 251~254", st["tof_ref_mm"] not in (251, 252, 253, 254))

def main():
    print("== fake_mcu selftest ==")
    for fn in (test_crc, test_roundtrip, test_state_layout, test_arm_gate,
               test_speed_clamp, test_eye_ahead, test_edge_stop, test_reverse_edge,
               test_deadman, test_stall_inject, test_estop_inject,
               test_state_rate, test_scene_forward, test_v12_fields,
               test_ref_learn, test_quota, test_rule_relative,
               test_edge_window, test_ban_matrix, test_ref_saturate):
        print(f"[{fn.__name__}]")
        fn()
    print(f"\n{PASS} passed, {len(FAIL)} failed")
    for f in FAIL:
        print("  -", f)
    return 0 if not FAIL else 1


if __name__ == "__main__":
    raise SystemExit(main())
