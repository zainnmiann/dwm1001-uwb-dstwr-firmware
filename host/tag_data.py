#!/usr/bin/env python3
"""Tag-to-tag data sharing: set it up, send data, and listen for it.

Every tag can append up to data_len bytes (max 110) to its Poll. All other
tags hear it and print it as $TD (CSV/JSON) or binary record 0x04 (BIN), with
out_mask bit 5 (0x20) set.

    ./tag_data.py setup 110                 # this board: data_len 110, matching timing
    ./tag_data.py setup 110 --test          # same, and send the numbered test pattern
    ./tag_data.py setup 0                   # turn the feature off (back to the old hash)
    ./tag_data.py send 0102A0FF --hz 7      # load bytes into the attached tag, repeatedly
    ./tag_data.py listen -s 60              # count what the attached tag hears
    ./tag_data.py listen -s 60 --test       # also check the test pattern: loss, bad bytes

setup must give EVERY board (tags and anchors) the same data_len and the same
resp_base_us, or their config hashes differ and they stop hearing each other.
resp_base_us is always computed from --resp-base (default 600, the fleet value)
plus the longer Poll's extra air time, never from the board's current value,
so running setup twice or on boards in any order gives identical results.

Packing helpers for the ship computer: pack_own_state() and pack_object()
follow the layout in the payload report (12 + 10 bytes per object).
"""
import argparse
import math
import os
import struct
import sys
import time

import serial

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from dwm_ports import dwm_ports, normalise_sn  # noqa: E402

DATA_MAX = 110
RATE_BPS = {"110": 110_000, "850": 850_000, "6800": 6_800_000}
OUT_MASK_TAGDATA = 0x20
OUT_MASK_NEIGHBOURS = 0x40
FRAME_WIDE = 20000
SYNC = b"\xA5\x5A"
BIN_ID_TD = 0x04


# --------------------------------------------------------------------------- #
# Packing (the report's layout). All little-endian, all integers.
# --------------------------------------------------------------------------- #
def pack_own_state(ship_id, seq, x_m, y_m, heading_deg, vx_mps, vy_mps):
    """12 bytes: id, seq, x, y (cm), heading (0.01 deg), vx, vy (mm/s)."""
    return struct.pack("<BBhhHhh", ship_id & 0xFF, seq & 0xFF,
                       round(x_m * 100), round(y_m * 100),
                       round((heading_deg % 360) * 100) % 36000,
                       round(vx_mps * 1000), round(vy_mps * 1000))


def pack_object(obj_id, cls_conf, x_m, y_m, vx_mps, vy_mps):
    """10 bytes: id, class/confidence, x, y (cm), vx, vy (mm/s)."""
    return struct.pack("<BBhhhh", obj_id & 0xFF, cls_conf & 0xFF,
                       round(x_m * 100), round(y_m * 100),
                       round(vx_mps * 1000), round(vy_mps * 1000))


def pack_payload(own, objects):
    """Own state, object count, objects. Raises if it exceeds DATA_MAX."""
    p = own + bytes([len(objects)]) + b"".join(objects) if objects else own
    if len(p) > DATA_MAX:
        raise ValueError(f"payload {len(p)} B > {DATA_MAX} B")
    return p


# --------------------------------------------------------------------------- #
# Serial helpers
# --------------------------------------------------------------------------- #
def checksum(body):
    c = 0
    for ch in body:
        c ^= ord(ch)
    return c


def cmd(s, body, wait=0.35):
    s.reset_input_buffer()
    s.write(f"${body}*{checksum(body):02X}\r\n".encode())
    s.flush()
    time.sleep(wait)
    return s.read(65536).decode("ascii", "replace")


def ok(reply):
    return "$OK" in reply and "$ERR" not in reply


def get(s, key):
    for line in cmd(s, f"GET,{key}").splitlines():
        if line.startswith(f"$OK,{key},"):
            return line.split("*")[0].split(",")[2]
    return None


def table_b_required(s):
    for line in cmd(s, "TABLEB", 1.5).splitlines():
        f = line.split("*")[0].split(",")
        if "frame_dur_us_required" in f:
            return int(f[f.index("frame_dur_us_required") + 1])
    return None


def read_hash(s):
    for line in cmd(s, "CFG", 1.5).splitlines():
        if "hash=" in line:
            return line.split("hash=")[1].split("*")[0]
    return None


def extra_air_us(n, datarate):
    """Extra Poll air time for n data bytes: 8n bits with Reed-Solomon 378/330,
    as timing.c computes it, rounded up."""
    ps = 8 * n * 1e12 / RATE_BPS[datarate] * 378 / 330
    return math.ceil(ps / 1e6)


def boards(sn=None):
    ps = [p for p in dwm_ports() if sn is None or normalise_sn(p.serial_number) == normalise_sn(sn)]
    if not ps:
        sys.exit("no DWM1001 board attached" + (f" with serial {sn}" if sn else ""))
    return ps


# --------------------------------------------------------------------------- #
def do_setup(a):
    if not 0 <= a.data_len <= DATA_MAX:
        sys.exit(f"data_len must be 0..{DATA_MAX}")
    for p in boards(a.sn):
        s = serial.Serial(p.device, a.baud, timeout=0.3)
        time.sleep(0.3)
        s.write(b"\r\n")
        print(f"--- {p.device} (J-Link {normalise_sn(p.serial_number)})")
        cmd(s, "RANGE,STOP", 0.6)
        rate = get(s, "datarate")
        role = get(s, "role")
        if rate not in RATE_BPS:
            print(f"   FAILED: no reply at {a.baud} baud (datarate={rate})")
            s.close()
            continue
        resp_base = a.resp_base + (extra_air_us(a.data_len, rate) if a.data_len else 0)
        mask = int(get(s, "out_mask") or "0", 0)
        mask = (mask | OUT_MASK_TAGDATA) if a.data_len else (mask & ~OUT_MASK_TAGDATA)
        mask |= OUT_MASK_NEIGHBOURS      # the neighbour list works with or without data

        steps = [("frame_dur_us", FRAME_WIDE), ("data_len", a.data_len),
                 ("resp_base_us", resp_base), ("out_mask", mask),
                 ("data_test", 1 if (a.test and a.data_len) else 0)]
        bad = []
        for k, v in steps:
            r = cmd(s, f"SET,{k},{v}")
            if not ok(r):
                bad.append(f"{k}={v}: {r.strip().splitlines()[0] if r.strip() else 'no reply'}")
        req = table_b_required(s)
        if req is None or not ok(cmd(s, f"SET,frame_dur_us,{req}")):
            bad.append(f"frame_dur_us={req}")
        saved = cmd(s, "SAVE", 0.8)
        h = read_hash(s)
        cmd(s, "STAT,CLEAR")
        cmd(s, "RANGE,START")
        s.close()
        print(f"   role {role}  data_len {a.data_len}  resp_base_us {resp_base}  "
              f"frame_dur_us {req}  out_mask 0x{mask:02X}  data_test {int(a.test and a.data_len > 0)}")
        print(f"   hash {h}  {'saved' if ok(saved) else 'SAVE FAILED'}")
        for b in bad:
            print(f"   ERR {b}")
    print("\nEvery tag and anchor must show the same hash.")


def do_send(a):
    data = bytes.fromhex(a.hex) if a.hex else b""
    if len(data) > DATA_MAX:
        sys.exit(f"{len(data)} bytes > {DATA_MAX}")
    p = boards(a.sn)[0]
    s = serial.Serial(p.device, a.baud, timeout=0.2)
    period = 1.0 / a.hz if a.hz else None
    n = 0
    try:
        while True:
            body = f"DATA,{data.hex().upper()}" if data else "DATA"
            s.write(f"${body}*{checksum(body):02X}\r\n".encode())
            n += 1
            if period is None:
                time.sleep(0.4)
                print(s.read(4096).decode("ascii", "replace").strip())
                break
            time.sleep(period)
            if a.count and n >= a.count:
                break
    except KeyboardInterrupt:
        pass
    s.close()


class Listener:
    """Parses $TD text lines and binary 0x04 records from one byte stream."""

    def __init__(self):
        self.buf = bytearray()
        self.neighbours = []        # last $NB: [(frame, id, age)]

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            j = self.buf.find(b"$NB,")
            if j >= 0 and self.buf.find(b"\n", j) > 0:
                end = self.buf.find(b"\n", j)
                self._nb(self.buf[j:end].decode("ascii", "replace").strip())
                del self.buf[j:end + 1]
            i_txt = self.buf.find(b"$TD,")
            i_bin = self.buf.find(SYNC)
            cands = [i for i in (i_txt, i_bin) if i >= 0]
            if not cands:
                del self.buf[:-3]
                return out
            i = min(cands)
            del self.buf[:i]
            if self.buf.startswith(b"$TD,"):
                end = self.buf.find(b"\n")
                if end < 0:
                    return out
                line = self.buf[:end].decode("ascii", "replace").strip()
                del self.buf[:end + 1]
                rec = self._text(line)
            else:
                if len(self.buf) < 4:
                    return out
                rid, rlen = self.buf[2], self.buf[3]
                if len(self.buf) < 5 + rlen:
                    return out
                payload = bytes(self.buf[4:4 + rlen])
                crc = self.buf[4 + rlen]
                del self.buf[:5 + rlen]
                rec = self._bin(payload) if rid == BIN_ID_TD and crc8(payload) == crc else None
            if rec:
                out.append(rec)

    def _nb(self, line):
        body, _, cs = line[1:].rpartition("*")
        if not body or checksum(body) != int(cs[:2] or "0", 16):
            return
        f = body.split(",")
        self.neighbours = [(int(k), i[2:], int(age)) for k, i, age in (e.split(":") for e in f[4:])]

    @staticmethod
    def _text(line):
        body, _, cs = line[1:].rpartition("*")
        if not body or checksum(body) != int(cs[:2] or "0", 16):
            return None
        f = body.split(",")
        if len(f) != 7:
            return None
        return {"sfn": int(f[1]), "src": f[2][2:], "frame": int(f[3]),
                "data": bytes.fromhex(f[5]), "t_us": int(f[6])}

    @staticmethod
    def _bin(p):
        if len(p) < 10:
            return None
        sfn, src, frame, t_us, n = struct.unpack_from("<HHBIB", p)
        if len(p) != 10 + n:
            return None
        return {"sfn": sfn, "src": f"{src:04X}", "frame": frame, "data": p[10:], "t_us": t_us}


def crc8(d):
    c = 0xFF
    for b in d:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


def check_pattern(d):
    """(seq, bad_bytes) for the firmware's data_test pattern."""
    if len(d) < 2:
        return None, 0
    seq = d[0] | (d[1] << 8)
    bad = sum(1 for i in range(2, len(d)) if d[i] != ((seq + i) & 0xFF))
    return seq, bad


def do_listen(a):
    p = boards(a.sn)[0]
    s = serial.Serial(p.device, a.baud, timeout=0.2)
    s.reset_input_buffer()
    lis = Listener()
    st = {}
    t0 = time.time()
    try:
        while time.time() - t0 < a.seconds:
            for r in lis.feed(s.read(8192)):
                e = st.setdefault(r["src"], {"n": 0, "bytes": 0, "lens": set(), "first": None,
                                             "last": None, "bad": 0, "wrap": 0})
                e["n"] += 1
                e["bytes"] += len(r["data"])
                e["lens"].add(len(r["data"]))
                if a.test:
                    seq, bad = check_pattern(r["data"])
                    e["bad"] += bad
                    if e["first"] is None:
                        e["first"] = seq
                    elif seq is not None and e["last"] is not None and seq < e["last"]:
                        e["wrap"] += 1
                    e["last"] = seq
                if a.verbose:
                    print(f"{r['src']} sfn {r['sfn']} frame {r['frame']} {len(r['data'])} B "
                          f"{r['data'][:16].hex()}{'...' if len(r['data']) > 16 else ''}")
    except KeyboardInterrupt:
        pass
    s.close()
    dt = time.time() - t0
    if lis.neighbours:
        print("neighbours (last $NB): " + ", ".join(
            f"frame {k} 0x{i} heard {age} superframes ago" for k, i, age in lis.neighbours))
    if not st:
        print(f"nothing heard in {dt:.0f} s (out_mask 0x20 set? data_len > 0 on all nodes? same hash?)")
        return
    for src, e in sorted(st.items()):
        line = (f"tag 0x{src}: {e['n']} Polls with data, {e['n'] / dt:.2f} Hz, "
                f"{e['bytes'] / dt / 1000:.2f} kB/s, sizes {sorted(e['lens'])}")
        if a.test and e["first"] is not None:
            sent = e["last"] + 65536 * e["wrap"] - e["first"] + 1
            line += (f" | test: sent {sent}, received {e['n']}, lost {sent - e['n']} "
                     f"({100 * (sent - e['n']) / sent:.2f}%), bad bytes {e['bad']}")
        print(line)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--sn", help="only the board with this J-Link serial")
    sub = ap.add_subparsers(dest="what", required=True)

    p = sub.add_parser("setup", help="configure data_len and matching timing on attached board(s)")
    p.add_argument("data_len", type=int)
    p.add_argument("--resp-base", type=int, default=600, help="fleet resp_base_us without data (default 600)")
    p.add_argument("--test", action="store_true", help="tags send the numbered test pattern")
    p.set_defaults(fn=do_setup)

    p = sub.add_parser("send", help="load bytes into the attached tag")
    p.add_argument("hex", nargs="?", default="", help="payload as hex; empty clears")
    p.add_argument("--hz", type=float, default=0, help="repeat at this rate (data expires after ~1 s)")
    p.add_argument("--count", type=int, default=0)
    p.set_defaults(fn=do_send)

    p = sub.add_parser("listen", help="count tag data heard by the attached board")
    p.add_argument("-s", "--seconds", type=float, default=30)
    p.add_argument("--test", action="store_true", help="check the data_test pattern")
    p.add_argument("-v", "--verbose", action="store_true")
    p.set_defaults(fn=do_listen)

    a = ap.parse_args()
    a.fn(a)


if __name__ == "__main__":
    main()
