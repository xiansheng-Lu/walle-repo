#!/usr/bin/env python3
"""Lite 假云端：实现 xiaozhi v1 协议子集，供真机/上位机联调。

用法:
  python3 fake_cloud.py --port 8000          # 起服务
  python3 fake_cloud.py --selftest           # 只跑协议自检（不占端口）

协议（与 components/lite_core 一致）:
  下行 text: {"type":"hello"|"stt"|"llm"|"tts", ...}
  下行 bin : 16B 头(version,type,reserved,payload_len,timestamp,seq) + 音频
  上行 text: hello / listen(state=detect|stop) / abort
  上行 bin : 同上，PCM 16k/16bit/mono
"""
import argparse
import base64
import hashlib
import json
import socket
import struct
import sys
import threading

GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
HDR = struct.Struct(">BBHIII")  # 16B


# ---------------- WebSocket ----------------
def accept_key(key: str) -> str:
    return base64.b64encode(hashlib.sha1((key + GUID).encode()).digest()).decode()


def ws_frame(opcode: int, payload: bytes) -> bytes:
    n = len(payload)
    if n < 126:
        head = struct.pack(">BB", 0x80 | opcode, n)
    elif n < 65536:
        head = struct.pack(">BBH", 0x80 | opcode, 126, n)
    else:
        head = struct.pack(">BBQ", 0x80 | opcode, 127, n)
    return head + payload


def ws_read(sock) -> tuple:
    """返回 (opcode, payload)；连接断开抛 EOFError"""
    b = sock.recv(2)
    if len(b) < 2:
        raise EOFError
    opcode = b[0] & 0x0F
    masked = b[1] & 0x80
    n = b[1] & 0x7F
    if n == 126:
        n = struct.unpack(">H", sock.recv(2))[0]
    elif n == 127:
        n = struct.unpack(">Q", sock.recv(8))[0]
    mask = sock.recv(4) if masked else b""
    data = b""
    while len(data) < n:
        chunk = sock.recv(n - len(data))
        if not chunk:
            raise EOFError
        data += chunk
    if masked:
        data = bytes(c ^ mask[i % 4] for i, c in enumerate(data))
    return opcode, data


# ---------------- 协议 ----------------
def frame(payload: bytes, seq: int, typ: int = 0) -> bytes:
    return HDR.pack(1, typ, 0, len(payload), 0, seq) + payload


def parse_hdr(buf: bytes):
    if len(buf) < 16:
        return None
    v, t, r, ln, ts, seq = HDR.unpack(buf[:16])
    return {"version": v, "type": t, "len": ln, "ts": ts, "seq": seq}


class Session:
    def __init__(self, sock, quiet=False):
        self.sock = sock
        self.quiet = quiet
        self.audio_in = 0

    def log(self, *a):
        if not self.quiet:
            print("[cloud]", *a, flush=True)

    def send_json(self, obj):
        body = json.dumps(obj, ensure_ascii=False).encode()
        self.sock.sendall(ws_frame(0x1, body))
        self.log("tx text", obj.get("type"), obj.get("state", ""))

    def send_audio(self, pcm: bytes, seq: int):
        self.sock.sendall(ws_frame(0x2, frame(pcm, seq)))
        self.log("tx audio", len(pcm), "B")

    def handle_text(self, raw: bytes):
        try:
            msg = json.loads(raw.decode())
        except Exception:
            self.log("bad json", raw[:40])
            return
        t = msg.get("type")
        if t == "hello":
            self.send_json({"type": "hello", "version": 1, "session_id": "fake-0001",
                            "audio_params": {"format": "pcm", "sample_rate": 16000,
                                             "channels": 1, "frame_duration": 60}})
        elif t == "listen":
            st = msg.get("state")
            self.log("listen", st, "mode", msg.get("mode"), "detect", msg.get("detect"))
            if st == "stop":
                self.respond()
        elif t == "abort":
            self.log("abort")
        else:
            self.log("ignore", t)

    def respond(self):
        """一轮固定剧本：stt → llm → tts(start) → 音频 → tts(stop)"""
        self.send_json({"type": "stt", "text": "瓦力转一圈"})
        self.send_json({"type": "llm", "emotion": "happy", "text": "好呀，我来转一圈"})
        self.send_json({"type": "tts", "state": "start", "text": "好呀"})
        for i in range(3):
            self.send_audio(b"\x00\x01" * 480, i)   # 60ms @16k
        self.send_json({"type": "tts", "state": "stop", "text": ""})

    def run(self):
        # 握手
        req = b""
        while b"\r\n\r\n" not in req:
            chunk = self.sock.recv(4096)
            if not chunk:
                return
            req += chunk
        headers = {}
        for line in req.decode(errors="ignore").split("\r\n")[1:]:
            if ": " in line:
                k, v = line.split(": ", 1)
                headers[k.lower()] = v
        key = headers.get("sec-websocket-key", "")
        resp = ("HTTP/1.1 101 Switching Protocols\r\n"
                "Upgrade: websocket\r\nConnection: Upgrade\r\n"
                f"Sec-WebSocket-Accept: {accept_key(key)}\r\n\r\n")
        self.sock.sendall(resp.encode())
        self.log("handshake ok")

        while True:
            try:
                op, data = ws_read(self.sock)
            except EOFError:
                self.log("client gone")
                return
            except OSError:
                return
            if op == 0x8:
                return
            if op == 0x1:
                self.handle_text(data)
            elif op == 0x2:
                h = parse_hdr(data)
                if h:
                    self.audio_in += 1
                    if self.audio_in in (1, 50) or self.audio_in % 200 == 0:
                        self.log("rx audio", h["len"], "B seq", h["seq"], "total", self.audio_in)


def serve(port: int, quiet=False):
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", port))
    srv.listen(4)
    print(f"[cloud] listening ws://0.0.0.0:{port}/xiaozhi/v1/", flush=True)
    while True:
        c, addr = srv.accept()
        print("[cloud] conn from", addr, flush=True)
        threading.Thread(target=lambda s=c: (Session(s, quiet).run(), s.close()),
                         daemon=True).start()


# ---------------- 自检 ----------------
def selftest() -> int:
    ok = 0
    bad = 0

    def chk(cond, name):
        nonlocal ok, bad
        if cond:
            ok += 1
        else:
            bad += 1
            print("  FAIL", name)

    chk(accept_key("dGhlIHNhbXBsZSBub25jZQ==") == "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=", "accept_key RFC6455")

    f = ws_frame(0x1, b"hi")
    chk(f[0] == 0x81 and f[1] == 2 and f[2:] == b"hi", "frame small")

    big = b"x" * 300
    f = ws_frame(0x2, big)
    chk(f[1] == 126 and struct.unpack(">H", f[2:4])[0] == 300, "frame 16bit len")

    h = parse_hdr(frame(b"abcd", 7))
    chk(h["version"] == 1 and h["len"] == 4 and h["seq"] == 7 and h["type"] == 0, "lc_frame hdr")

    chk(parse_hdr(b"\x01") is None, "short hdr")

    # 掩码帧解析（用 socketpair 模拟）
    a, b = socket.socketpair()
    payload = b"hello"
    mask = b"\x01\x02\x03\x04"
    masked = bytes(c ^ mask[i % 4] for i, c in enumerate(payload))
    a.sendall(struct.pack(">BB", 0x81, 0x80 | len(payload)) + mask + masked)
    op, data = ws_read(b)
    chk(op == 0x1 and data == b"hello", "masked frame decode")
    a.close()
    b.close()

    # JSON 往返
    obj = {"type": "stt", "text": "你好瓦力"}
    chk(json.loads(json.dumps(obj, ensure_ascii=False)) == obj, "json utf8 roundtrip")

    print(f"selftest: PASS {ok} / FAIL {bad}")
    return 0 if bad == 0 else 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--quiet", action="store_true")
    a = ap.parse_args()
    if a.selftest:
        sys.exit(selftest())
    try:
        serve(a.port, a.quiet)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
