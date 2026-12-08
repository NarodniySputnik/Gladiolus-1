#!/usr/bin/env python3
"""Gladiolus-1 ground / test-bench command tool.

Python mirror of firmware/common (AX.25 + byte-oriented HDLC + HMAC auth + SSTV
command set). Use it as a library (tests, ЦУП scripts) or as a CLI over a serial
RS-485/USB adapter.  Protocol description: firmware/README.md.

  python3 tools/gl_ground.py --port /dev/ttyUSB0 --key-file key.bin ls
  python3 tools/gl_ground.py --port /dev/ttyUSB0 --key-file key.bin put img.bmp
  python3 tools/gl_ground.py ... qadd img.bmp ; qls ; tx-at 1800003600 1800007200
"""
import argparse, hashlib, hmac, struct, sys, time, zlib

# ---------------------------------------------------------------- constants
GL_SS = dict(ground=0, mother=1, obc1=2, obc2=3, modem1=4, modem2=5, broadcast=15)
CMD = dict(PING=0x01, AUTH=0x02, FILE_LIST=0x10, UPLOAD_BEGIN=0x11, UPLOAD_DATA=0x12, UPLOAD_END=0x13,
           UPLOAD_ABORT=0x14, FILE_DELETE=0x15, Q_ADD=0x20, Q_LIST=0x21, Q_CLEAR=0x22,
           TX_NOW=0x30, TX_SCHEDULE=0x31, TX_STOP=0x32, TX_STATUS=0x33)
ERR = {0: "success", 1: "file doesn't exist. Err1", 2: "file locked. Err2",
       3: "reached the maximum amount of images. Err3", 4: "cannot put the file in the queue. Err4",
       5: "the queue doesn't exist. Err5", 6: "the queue cannot be transmitted. Err6", 7: "the queue is empty. Err7",
       8: "the date is in the past and cannot be transmitted. Err8",
       9: "the date is more than 15 days in the future. Err9",
       10: "invalid format, please, use unix-format. Err10", 11: "file doesn't exist. Err11",
       12: "upload cancelled. Try again. Err12", 13: "not enough space. Err13", 14: "SD card is busy. Err14",
       15: "datetime of the end of the broadcast is earlier than the datetime of the beginning of the broadcast. Err15",
       16: "Too long broadcast. Err16", 17: "uploaded image is too big. Err17",
       18: "queue cannot be purged. Err18", 19: "not authorized. Err19", 20: "invalid argument. Err20",
       21: "unknown command. Err21"}
MAX_UPLOAD = 10 * 1024 * 1024
CHUNK = 190          # data bytes per UPLOAD_DATA (info field limit is 200: cmd+seq+offset(4)+data)

class GroundError(Exception):
    def __init__(self, code):
        self.code = code
        super().__init__(ERR.get(code, "error %d" % code))

# ---------------------------------------------------------------- CRC / HDLC / AX.25
def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc ^ 0xFFFF

def crc32(data: bytes, state: int = 0) -> int:
    return zlib.crc32(data, state) & 0xFFFFFFFF

def hdlc_encode(raw: bytes) -> bytes:
    out = bytearray([0x7E])
    for b in raw:
        out += bytes([0x7D, b ^ 0x20]) if b in (0x7E, 0x7D) else bytes([b])
    out.append(0x7E)
    return bytes(out)

class HdlcRx:
    """Stream decoder; feed() returns a list of complete frames."""
    def __init__(self):
        self.buf, self.esc, self.sync = bytearray(), False, False
    def feed(self, data: bytes):
        frames = []
        for b in data:
            if b == 0x7E:
                if self.sync and self.buf and not self.esc:
                    frames.append(bytes(self.buf))
                self.buf.clear(); self.esc = False; self.sync = True
            elif not self.sync:
                continue
            elif b == 0x7D and not self.esc:
                self.esc = True
            else:
                if self.esc: b ^= 0x20; self.esc = False
                self.buf.append(b)
        return frames

def _addr(call: str, ssid: int, last: bool) -> bytes:
    call = call.upper()
    if not (1 <= len(call) <= 6) or not all(c.isalnum() and c.isascii() for c in call):
        raise ValueError("bad callsign %r" % call)
    return bytes((ord(c) << 1) for c in call.ljust(6)) + bytes([0x60 | (ssid << 1) | int(last)])

def ax25_build(dst, dst_ssid, src, src_ssid, info: bytes) -> bytes:
    raw = _addr(dst, dst_ssid, False) + _addr(src, src_ssid, True) + b"\x03\xF0" + info
    return raw + struct.pack("<H", crc16(raw))

def ax25_parse(raw: bytes):
    """-> (dst, dst_ssid, src, src_ssid, info); raises ValueError on bad frame."""
    if len(raw) < 18: raise ValueError("short frame")
    if struct.unpack("<H", raw[-2:])[0] != crc16(raw[:-2]): raise ValueError("bad FCS")
    def dec(p):
        return bytes(c >> 1 for c in p[:6]).decode().rstrip(), (p[6] >> 1) & 0xF
    d, s = dec(raw[0:7]), dec(raw[7:14])
    return d[0], d[1], s[0], s[1], raw[16:-2]

# ---------------------------------------------------------------- auth + commands
def auth_mac(key: bytes, counter: int, ssid: int) -> bytes:
    return hmac.new(key, b"GLAUTH" + struct.pack(">IB", counter, ssid), hashlib.sha256).digest()[:8]

def _name(n: str) -> bytes:
    b = n.encode("ascii"); return bytes([len(b)]) + b

class Link:
    """Command session with one subsystem. `transport(frame_bytes) -> bytes received`."""
    def __init__(self, transport, key: bytes, sat_call="GLAD1", ssid=GL_SS["obc2"], gnd_call="GND1"):
        self.tx, self.key, self.sat, self.ssid, self.gnd = transport, key, sat_call, ssid, gnd_call
        self.seq, self.counter = 0, 0

    def raw(self, cmd: int, args: bytes = b"", retries: int = 2):
        self.seq = (self.seq + 1) & 0xFF
        frame = hdlc_encode(ax25_build(self.sat, self.ssid, self.gnd, 0, bytes([cmd, self.seq]) + args))
        for _ in range(retries + 1):
            rx = HdlcRx()
            for f in rx.feed(self.tx(frame)):
                try: _, _, _, _, info = ax25_parse(f)
                except ValueError: continue
                if len(info) >= 3 and info[0] == (cmd | 0x80) and info[1] == self.seq:
                    return info[2], info[3:]
        raise TimeoutError("no response from node")

    def call(self, cmd, args=b""):
        err, data = self.raw(cmd, args)
        if err: raise GroundError(err)
        return data

    # --- scenario operations ---
    def ping(self): self.call(CMD["PING"])
    def auth(self):
        self.counter = max(self.counter + 1, int(time.time()))
        self.call(CMD["AUTH"], struct.pack(">I", self.counter) + auth_mac(self.key, self.counter, self.ssid))
    def list_files(self):
        files, start = [], 0
        while True:
            d = self.call(CMD["FILE_LIST"], struct.pack(">H", start))
            total, n, o = struct.unpack(">HB", d[:3])[0], d[2], 3
            for _ in range(n):
                l = d[o]; files.append((d[o+1:o+1+l].decode(), struct.unpack(">I", d[o+1+l:o+5+l])[0])); o += 5 + l
            start += n
            if n == 0 or start >= total: return files
    def upload(self, name: str, data: bytes):
        if len(data) > MAX_UPLOAD: raise GroundError(17)
        self.call(CMD["UPLOAD_BEGIN"], struct.pack(">I", len(data)) + _name(name))
        try:
            for off in range(0, len(data), CHUNK):
                self.call(CMD["UPLOAD_DATA"], struct.pack(">I", off) + data[off:off + CHUNK])
            self.call(CMD["UPLOAD_END"], struct.pack(">I", crc32(data)))
        except Exception:
            try: self.call(CMD["UPLOAD_ABORT"])
            except Exception: pass
            raise
        return "upload %s succeeded" % name
    def delete(self, name): self.call(CMD["FILE_DELETE"], _name(name)); return "%s deleted" % name
    def queue_add(self, name): return self.call(CMD["Q_ADD"], _name(name))[0]
    def queue_list(self):
        d, o, out = self.call(CMD["Q_LIST"]), 1, []
        for _ in range(d[0]):
            l = d[o + 1]; out.append((d[o], d[o+2:o+2+l].decode())); o += 2 + l
        return out
    def queue_clear(self): self.call(CMD["Q_CLEAR"])
    def tx_now(self): self.call(CMD["TX_NOW"])
    def tx_at(self, start: int, end: int): self.call(CMD["TX_SCHEDULE"], struct.pack(">II", start, end))
    def tx_stop(self): self.call(CMD["TX_STOP"])
    def status(self):
        d = self.call(CMD["TX_STATUS"]); st, lp, cur, s, e, qn = struct.unpack(">BBBIIB", d)
        return dict(state=("idle", "armed", "active")[st], loop=bool(lp), current=cur, start=s, end=e, queued=qn)

# ---------------------------------------------------------------- transports
class SerialTransport:
    def __init__(self, port, baud=115200, timeout=2.0):
        import serial   # pip install pyserial
        self.s = serial.Serial(port, baud, timeout=timeout)
    def __call__(self, frame: bytes) -> bytes:
        self.s.reset_input_buffer(); self.s.write(frame); self.s.flush()
        out, t0 = bytearray(), time.time()
        while time.time() - t0 < self.s.timeout:
            out += self.s.read(self.s.in_waiting or 1)
            if out.count(0x7E) >= 2 and out.endswith(b"\x7E"): break
        return bytes(out)

class SimTransport:
    """Drives firmware/build/sim_node (the real C core with a mock HAL) for testing."""
    def __init__(self, exe):
        import subprocess
        self.p = subprocess.Popen([exe], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
    def cmd(self, line: str) -> str:
        self.p.stdin.write(line + "\n"); self.p.stdin.flush(); return self.p.stdout.readline().strip()
    def __call__(self, frame: bytes) -> bytes:
        r = self.cmd("RXHEX " + frame.hex())
        return bytes.fromhex(r.split()[1]) if r.startswith("TXHEX") else b""
    def close(self):
        self.p.stdin.close(); self.p.wait(timeout=5); self.p.stdout.close()

# ---------------------------------------------------------------- CLI
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True); ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--key-file", required=True); ap.add_argument("--sat", default="GLAD1")
    ap.add_argument("--ssid", default="obc2", choices=GL_SS.keys())
    sp = ap.add_subparsers(dest="op", required=True)
    for n in ("ping", "ls", "qls", "qclear", "tx-now", "tx-stop", "status"): sp.add_parser(n)
    for n in ("put", "rm", "qadd"): sp.add_parser(n).add_argument("arg")
    p = sp.add_parser("tx-at"); p.add_argument("start", type=int); p.add_argument("end", type=int)
    a = ap.parse_args(argv)
    link = Link(SerialTransport(a.port, a.baud), open(a.key_file, "rb").read(), a.sat, GL_SS[a.ssid])
    try:
        if a.op != "ping": link.auth()
        if a.op == "ping": link.ping(); print("pong")
        elif a.op == "ls": [print("%8d  %s" % (s, n)) for n, s in link.list_files()] or print("(no files)")
        elif a.op == "put":
            import os; print(link.upload(os.path.basename(a.arg), open(a.arg, "rb").read()))
        elif a.op == "rm": print(link.delete(a.arg))
        elif a.op == "qadd": print("queued at position", link.queue_add(a.arg))
        elif a.op == "qls": [print(p, n) for p, n in link.queue_list()] or print("queue is empty")
        elif a.op == "qclear": link.queue_clear(); print("queue cleared")
        elif a.op == "tx-now": link.tx_now(); print("success")
        elif a.op == "tx-at": link.tx_at(a.start, a.end); print("success")
        elif a.op == "tx-stop": link.tx_stop(); print("success")
        elif a.op == "status": print(link.status())
    except GroundError as e:
        print("ERROR:", e); return 1
    except TimeoutError as e:
        print("ERROR:", e); return 2
    return 0

if __name__ == "__main__":
    sys.exit(main())
