"""I2 协议帧编解码（与 C 固件逐字节一致）。

所有结构体均为小端、无对齐填充。改动必须同步 contracts/uart_protocol_v1.md。
"""
from __future__ import annotations

import struct
from dataclasses import dataclass, field
from typing import Iterator

SOF = b"\xaa\x55"
VER = 0x01
MAX_PAYLOAD = 1024

# --- TYPE ---------------------------------------------------------------
MOTION_SCRIPT = 0x01
AUDIO_DOWN = 0x02
LED = 0x03
SAY_LOCAL = 0x04
TWIST = 0x05
MOVE = 0x06
TABLE_PRESET = 0x07
ARM = 0x08
CONFIG = 0x09
STATE = 0x10
EVENT = 0x11
AUDIO_UP = 0x12
FAULT = 0x13
CONFIG_REPORT = 0x14
TIME_SYNC_REQ = 0x20
TIME_SYNC_RESP = 0x21
ACK = 0x22
CMD_WORD = 0x23
HEARTBEAT = 0x7F

STATE_SIZE = 70
MOTION_SEG = struct.Struct("<BBhHHBB")  # joint, flags, to, t_start, dur, easing, rsvd


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def encode(ftype: int, seq: int, payload: bytes = b"") -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"payload {len(payload)} > {MAX_PAYLOAD}")
    body = struct.pack("<BBHH", VER, ftype, seq & 0xFFFF, len(payload)) + payload
    return SOF + body + struct.pack("<H", crc16_ccitt_false(body))


@dataclass
class Frame:
    ftype: int
    seq: int
    payload: bytes


@dataclass
class DecodeStats:
    ok: int = 0
    crc_err: int = 0
    len_err: int = 0
    bad_ver: int = 0
    bytes_dropped: int = 0


class Decoder:
    """流式解码：内部缓存 + 失步重同步 + 错误计数。"""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.stats = DecodeStats()

    def feed(self, data: bytes) -> Iterator[Frame]:
        self._buf += data
        while True:
            i = self._buf.find(SOF)
            if i < 0:
                # 保留最后 1 字节，防止 SOF 被切成两半
                if len(self._buf) > 1:
                    self.stats.bytes_dropped += len(self._buf) - 1
                    del self._buf[:-1]
                return
            if i:
                self.stats.bytes_dropped += i
                del self._buf[:i]
            if len(self._buf) < 8:
                return
            ver, ftype, seq, ln = struct.unpack_from("<BBHH", self._buf, 2)
            if ln > MAX_PAYLOAD:
                self.stats.len_err += 1
                del self._buf[:2]
                continue
            total = 8 + ln + 2
            if len(self._buf) < total:
                return
            body = bytes(self._buf[2 : 8 + ln])
            (crc,) = struct.unpack_from("<H", self._buf, 8 + ln)
            if crc != crc16_ccitt_false(body):
                self.stats.crc_err += 1
                del self._buf[:2]
                continue
            if ver != VER:
                self.stats.bad_ver += 1
                del self._buf[:total]
                continue
            self.stats.ok += 1
            del self._buf[:total]
            yield Frame(ftype, seq, body[6:])


# --- 载荷构造 ------------------------------------------------------------

def p_state(ts_us: int, vbat_mv: int, soc: int, flags: int, ibat_ma: int,
            joints, rpm, ma, tof, tof_rear, ir_mask, imu,
            state: int, degrade: int, fault_flags: int, fault_count: int,
            filler_ver: int = 0, table_preset: int = 0,
            tof_min_mm: int = 0xFF, tof_ref_mm: int = 0xFF, fwd_burst: int = 0) -> bytes:
    j = list(joints) + [0] * (8 - len(joints))
    r = list(rpm) + [0] * (2 - len(rpm))
    m = list(ma) + [0] * (2 - len(ma))
    t = list(tof) + [0xFFFF] * (2 - len(tof))
    a = list(imu) + [0] * (6 - len(imu))
    return struct.pack(
        "<IHBBh8h2h2h2HH4B4B6hBBHB5B",   # I2 v1.2：40..45 = ir/filler/preset/tof_min/tof_ref/burst
        ts_us & 0xFFFFFFFF, vbat_mv & 0xFFFF, soc & 0xFF, flags & 0xFF,
        ibat_ma, *j, *r, *m, *t, tof_rear & 0xFFFF,
        ir_mask & 0xFF, filler_ver & 0xFF, table_preset & 0xFF,
        tof_min_mm & 0xFF, tof_ref_mm & 0xFF, fwd_burst & 0xFF,
        0, 0, *a,
        state & 0xFF, degrade & 0xFF, fault_flags & 0xFFFF, fault_count & 0xFF,
        0, 0, 0, 0, 0,
    )


def p_event(code: int, arg: int, ts_us: int, detail: str = "") -> bytes:
    d = detail.encode("utf-8")[:64]
    return struct.pack("<BBIH", code, arg, ts_us & 0xFFFFFFFF, len(d)) + d


MOTION_HDR = struct.Struct("<BBBBHIHH")  # n,flags,prio,t_ref,stream,hash,transition,counter


def p_motion_script(flags: int, counter: int, segs, priority: int = 50,
                    t_ref: int = 0, ref_stream: int = 0, script_hash: int = 0,
                    transition_ms: int = 80, pose=None) -> bytes:
    """segs: [(joint_id, seg_flags, to, t_start, dur, easing), ...]
    pose: 10×i16（J1..J8,M1,M2，0.1 单位）→ 抢占交接用，不许瞬移。
    """
    if pose:
        flags |= 0x08
    out = MOTION_HDR.pack(len(segs), flags, priority, t_ref, ref_stream,
                          script_hash & 0xFFFFFFFF, transition_ms, counter)
    if pose:
        out += struct.pack("<10h", *pose)
    for s in segs:
        out += MOTION_SEG.pack(*s, 0)
    return out


def p_move(kind: int, speed_pct: int, amount: int, timeout_ms: int, flags: int = 0) -> bytes:
    return struct.pack("<BBhHB", kind, speed_pct, amount, timeout_ms, flags)


def p_twist(v_l: int, v_r: int, ttl_ms: int) -> bytes:
    return struct.pack("<hhH", v_l, v_r, ttl_ms)


def p_heartbeat(flags: int, degrade: int, ttl_ms: int = 300) -> bytes:
    return struct.pack("<BBH", flags, degrade, ttl_ms)


def p_arm(flags: int = 0x03) -> bytes:
    return struct.pack("<BB", 0xA5, flags)


def p_timesync_resp(t0: int, t1: int, proc_us: int = 40) -> bytes:
    return struct.pack("<IIH", t0 & 0xFFFFFFFF, t1 & 0xFFFFFFFF, proc_us)


def p_ack(acked_type: int, acked_seq: int, status: int) -> bytes:
    return struct.pack("<BHB", acked_type, acked_seq & 0xFFFF, status)


def p_led(mode: int, target: int, rgb, period_ms: int = 0, brightness: int = 60) -> bytes:
    return struct.pack("<BB3BHB", mode, target, *rgb, period_ms, brightness)


def p_say(sound_id: int, gain: int = 80) -> bytes:
    return struct.pack("<BB", sound_id, gain)


def p_fault(code: int, arg: int, severity: int, ts_us: int) -> bytes:
    return struct.pack("<HHBxI", code, arg, severity, ts_us & 0xFFFFFFFF)


def p_cmd_word(word_id: int, conf_pct: int) -> bytes:
    return struct.pack("<BBH", word_id, conf_pct, 0)


def p_audio_up(stream_id: int, frame_idx: int, samples: bytes, flags: int = 0x0D) -> bytes:
    n = len(samples) // 2
    return struct.pack("<HIBBH", stream_id, frame_idx & 0xFFFFFFFF, 0, flags, n) + samples


# --- 载荷解析 ------------------------------------------------------------

def parse_motion_script(p: bytes):
    if len(p) < MOTION_HDR.size:
        raise ValueError("short")
    n, flags, prio, t_ref, stream, sid, trans, cnt = MOTION_HDR.unpack_from(p, 0)
    off = MOTION_HDR.size
    pose = None
    if flags & 0x08:
        pose = list(struct.unpack_from("<10h", p, off))
        off += 20
    if len(p) < off + n * MOTION_SEG.size:
        raise ValueError("short segs")
    segs = []
    for i in range(n):
        joint, sf, to, t0, dur, ease, _ = MOTION_SEG.unpack_from(p, off + i * MOTION_SEG.size)
        segs.append(dict(joint=joint, flags=sf, to=to, t_start=t0, dur=dur, easing=ease))
    return dict(flags=flags, priority=prio, t_ref=t_ref, ref_stream=stream,
                script_hash=sid, transition_ms=trans, counter=cnt,
                pose=pose, segs=segs)


def parse_move(p: bytes):
    kind, sp, amount, tmo, flags = struct.unpack_from("<BBhHB", p, 0)
    return dict(kind=kind, speed_pct=sp, amount=amount, timeout_ms=tmo, flags=flags)


def parse_twist(p: bytes):
    v_l, v_r, ttl = struct.unpack_from("<hhH", p, 0)
    return dict(v_l=v_l, v_r=v_r, ttl_ms=ttl)


def p_preset(preset_id: int, budget_ms: int = 20, roi: int = 0,
             jump_mm: int = 40, vmax: int = 110, flags: int = 0x0B) -> bytes:
    return struct.pack("<BBBBBB2B", preset_id & 0xFF, budget_ms & 0xFF, roi & 0xFF,
                       jump_mm & 0xFF, vmax & 0xFF, flags & 0xFF, 0, 0)


def p_preset_resp(preset_id: int, ground_mask: int, tof_signal_rate: int) -> bytes:
    """0x07 上行 4B：preset_id, ground_mask, tof_signal_rate, rsvd"""
    return struct.pack("<4B", preset_id & 0xFF, ground_mask & 0xFF,
                       tof_signal_rate & 0xFF, 0)


def parse_preset_resp(p: bytes):
    if len(p) < 4:
        return None
    return {"preset_id": p[0], "ground_mask": p[1], "tof_signal_rate": p[2]}


def parse_state(p: bytes):
    f = struct.unpack_from("<IHBBh8h2h2h2HH4B4B6hBBHB5B", p, 0)
    keys = ["ts_us", "vbat_mv", "soc", "flags", "ibat_ma"]
    d = dict(zip(keys, f[:5]))
    d["joints"] = list(f[5:13])
    d["rpm"] = list(f[13:15])
    d["ma"] = list(f[15:17])
    d["tof"] = list(f[17:19])
    d["tof_rear"] = f[19]
    d["ir_mask"] = f[20]          # I2 v1.2（字节 40）
    d["filler_ver"] = f[21]       # 41
    d["table_preset"] = f[22]     # 42
    d["tof_min_mm"] = f[23]       # 43
    d["tof_ref_mm"] = f[24]       # 44
    d["fwd_burst"] = f[25]        # 45
    d["rsvd"] = list(f[26:28])    # 46..47
    d["imu"] = list(f[28:34])     # 48..59
    d["state"], d["degrade"], d["fault_flags"], d["fault_count"] = f[34], f[35], f[36], f[37]
    d["ir"] = [(d["ir_mask"] >> i) & 1 for i in range(5)]
    return d
