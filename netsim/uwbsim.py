#!/usr/bin/env python3
"""Discrete-event simulator for the DWM1001 TDMA DS-TWR network.

Every simulated board is a separate process running the real firmware
(../src, compiled for the host by the Makefile: build/node). Only the DW1000
driver, the UART and the flash page are replaced, by calls into this
simulator, which owns virtual time and the shared radio channel:

  * time      one global clock in DW1000 device time units; each node sees it
              through its own crystal (offset + wander + phase, 40-bit wrap)
  * CPU       every driver call costs a calibrated, jittered amount of node
              time (SPI transfers, frame build, printf), so late transmits and
              missed receive windows happen as they do on the hardware
  * PHY       preamble / SFD / PHR / Reed-Solomon payload air time from the
              DW1000 manual, delayed TX with RMARKER at DX_TIME, delayed RX,
              frame-wait timeouts, frame filtering, half-duplex
  * channel   propagation delay from node positions (static, tracks, circles),
              log-distance path loss + shadowing, sensitivity curve, NLOS bias,
              collisions with a capture threshold, blocked links
  * UART      the 4 KB TX ring draining at the configured baud, with drops
  * host      scripted commands per node (provisioning, $DATA, power cycles)

Nodes run one at a time in global time order (conservative: a node that is
waiting for a frame is only released once no other node can still put a frame
on the air before that instant), so a run is exactly reproducible from its
seed.
"""
import argparse
import heapq
import importlib.util
import json
import math
import os
import random
import signal
import socket
import struct
import subprocess
import sys
import time
from collections import deque

import medium as M

HERE = os.path.dirname(os.path.abspath(__file__))
NODE_BIN = os.path.join(HERE, "build", "node")

OP_HELLO, OP_TIME, OP_RXARM, OP_RXPOLL, OP_TX, OP_TXWAIT, OP_IDLE, OP_OUT, \
    OP_LINE, OP_FLASH, OP_RESET, OP_QUALITY, OP_CONF = range(13)
RX_FRAME, RX_TIMEOUT, RX_ERROR = 1, 0, -1

# Node CPU / SPI cost of each driver call, microseconds.
#
# Modelled as (SPI transactions the DW1000 driver makes) x SPI_TXN, plus 1 us
# per byte moved at 8 MHz, plus CPU. SPI_TXN was calibrated against two
# hardware measurements at once (calibrate.py reproduces both):
#   * the tag's Final-arming cliff: resp_pitch 615 us -> 87 % tx_late,
#     640 us -> 0.2 % (10x9, 2026-09-28); the cliff sits near 622 us
#   * the responder's Poll-to-Response arm cost, 313-320 us ($MEASURE)
# The Final path is ~10 transactions + 74 bytes, the responder path ~12
# transactions + 47 bytes; both fit with SPI_TXN = 17.0 us.
SPI_TXN = 17.0
DEFAULT_COSTS = {
    "call": 8.0,                # firmware logic between two driver calls
    "time": 1 * SPI_TXN,        # SYS_TIME read
    "rxarm": 4 * SPI_TXN,       # FWTO, SYS_CFG r/m/w, RX enable
    "rxpoll": 4 * SPI_TXN,      # timeout/error: status, clear, RX reset
    "rxpoll_frame": 5 * SPI_TXN,  # status, clear, RX_FINFO, data, timestamp ...
    "rx_byte": 1.0,             # ... plus the data read, per byte
    "tx": 6 * SPI_TXN,          # DX_TIME, TX buffer, TX_FCTRL, start, HPDWARN ...
    "tx_byte": 1.0,             # ... plus the TX buffer write, per byte
    "txwait": 2 * SPI_TXN,      # status poll + clear after TXFRS
    "idle": 5 * SPI_TXN,        # dwt_forcetrxoff
    "quality": 5 * SPI_TXN,     # dwt_readdiagnostics
    "out": 5.0,                 # per UART write (printf) ...
    "out_byte": 1.2,            # ... per byte formatted (~86 us per $RNG line)
    "line": 2.0,                # serial_poll with nothing waiting, radio busy
    "line_idle": 200.0,         # serial_poll in an idle loop (bounded spin)
    "flash": 90000.0,           # nRF52 page erase + write
    "rx_latency": 10.0,         # frame end -> RXFCG
    "tx_dx_margin": 92.0,       # TX command must complete this long before DX_TIME
    "jitter": 3.0,              # sigma added to every call
}


# --------------------------------------------------------------------------- #
class Frame:
    __slots__ = ("src", "phy", "rm", "start", "end", "data", "length", "pos",
                 "trunc", "rx", "seq", "rate_ppm")

    def __init__(self, **kw):
        for k, v in kw.items():
            setattr(self, k, v)
        self.trunc = False
        self.rx = {}        # receiver name -> (dbm, u, ts_err_dtu, arr_rm, arr_start, arr_end)


class Node:
    def __init__(self, sim, spec, idx):
        self.sim = sim
        self.spec = spec
        self.name = spec["name"]
        self.idx = idx
        r = sim.rng
        self.mob = M.Mobility(spec.get("pos", [0.0, 0.0, 0.0]))
        ck = spec.get("clock", {})
        self.clock = M.Clock(
            ppm=ck.get("ppm", r.uniform(-sim.p("ppm_max", 3.0), sim.p("ppm_max", 3.0))),
            drift_ppm=ck.get("drift_ppm", sim.p("drift_ppm", 0.3)),
            drift_period_s=ck.get("drift_period_s", r.uniform(60, 300)),
            phase=ck.get("phase", r.randrange(0, 1 << 40)))
        self.part_id = spec.get("part_id", 0x1000 + 17 * idx + r.randrange(1 << 16) * 65536)
        self.flash = b"\xff" * 4096
        self.err_tx = spec.get("ant_err_dtu", 0) / 2    # true - programmed delay
        self.err_rx = spec.get("ant_err_dtu", 0) / 2
        self.proc = None
        self.sock = None
        self.alive = False
        self.conf = None
        self.phy = None
        self.lines = deque()        # (t, line) host -> node
        self.log = open(os.path.join(sim.outdir, self.name + ".log"), "w")
        self.uart_raw = open(os.path.join(sim.outdir, self.name + ".uart"), "wb")
        self.reset_state()
        self.uart_level = 0.0
        self.uart_t = 0
        self.uart_dropped = 0
        self.linebuf = bytearray()
        self.watchers = []          # host tasks collecting output
        self.boots = 0

    def reset_state(self):
        self.t = 0
        self.req = None
        self.radio = "idle"
        self.rx_on = 0
        self.rx_deadline = None
        self.tx_frame = None
        self.waiting = False
        self.wait_ver = 0
        self.last_rx = None

    # -- process ------------------------------------------------------------ #
    def spawn(self, t):
        a, b = socket.socketpair()
        self.proc = subprocess.Popen([NODE_BIN, str(b.fileno())], pass_fds=(b.fileno(),),
                                     stdin=subprocess.DEVNULL)
        b.close()
        self.sock = a
        self.alive = True
        self.reset_state()
        self.t = t
        self.boots += 1
        self.sim.event(self, "boot", f"boot #{self.boots}")
        self.read_req()

    def kill(self):
        if self.proc:
            try:
                self.sock.close()
            except OSError:
                pass
            self.proc.kill()
            self.proc.wait()
        self.proc = None
        self.alive = False
        if self.tx_frame is not None and self.tx_frame.end > self.sim.now:
            self.tx_frame.trunc = True
            self.tx_frame.end = self.sim.now
        self.radio = "idle"
        self.waiting = False
        self.req = None

    def _recv(self, n):
        buf = bytearray()
        while len(buf) < n:
            k = self.sock.recv(n - len(buf))
            if not k:
                raise EOFError
            buf += k
        return bytes(buf)

    def read_req(self):
        """Read the node's next request and queue it at its issue time."""
        try:
            hdr = self._recv(9)
            op, cpu_ns, ln = struct.unpack("<BII", hdr)
            payload = self._recv(ln) if ln else b""
        except (EOFError, OSError):
            self.sim.event(self, "exit", "process ended")
            self.alive = False
            return
        cost = self.sim.cost("call")
        if self.sim.cpu_scale:
            cost += M.us(cpu_ns * 1e-3 * self.sim.cpu_scale)
        self.t += cost
        self.req = (op, payload)
        self.sim.push(self.t, 2, "node", self)

    def reply(self, data=b""):
        try:
            self.sock.sendall(struct.pack("<I", len(data)) + data)
        except OSError:
            self.alive = False

    # -- position / identity --------------------------------------------------- #
    def pos(self, g):
        return self.mob.pos(M.to_s(g))

    @property
    def node_id(self):
        return self.conf["node_id"] if self.conf else None

    # -- UART ------------------------------------------------------------------ #
    def uart_write(self, g, data):
        baud = self.sim.uart_baud(self)
        rate = baud / 10.0 / 1e12 * 1e12        # bytes per second
        dt = M.to_s(g - self.uart_t)
        self.uart_level = max(0.0, self.uart_level - dt * rate)
        self.uart_t = g
        room = int(4096 - self.uart_level)
        if len(data) > room:
            self.uart_dropped += len(data) - room
            data = data[:max(room, 0)]
        if not data:
            return
        t_out = g + M.us(self.uart_level / rate * 1e6)
        self.uart_level += len(data)
        self.uart_raw.write(data)
        self.linebuf += data
        while True:
            i = self.linebuf.find(b"\n")
            if i < 0:
                break
            line = self.linebuf[:i].decode("ascii", "replace").strip()
            del self.linebuf[:i + 1]
            if line:
                self.sim.on_line(self, t_out, line)


class Virtual:
    def __init__(self, spec):
        self.spec = spec
        self.name = spec["name"]
        self.mob = M.Mobility(spec.get("pos", [0.0, 0.0, 0.0]))


# --------------------------------------------------------------------------- #
class Sim:
    def __init__(self, scenario, outdir, seed=None, cpu_scale=0.0, quiet=False):
        self.sc = scenario
        self.params = dict(scenario.get("medium", {}))
        self.seed = seed if seed is not None else scenario.get("seed", 1)
        self.params["seed"] = self.seed
        self.rng = random.Random(self.seed)
        self.cpu_rng = random.Random(self.seed * 31 + 7)
        self.costs = dict(DEFAULT_COSTS)
        self.costs.update(scenario.get("costs", {}))
        self.cpu_scale = cpu_scale
        self.outdir = outdir
        self.quiet = quiet
        self.link = M.LinkModel(self.params)
        self.heap = []
        self.seq = 0
        self.now = 0
        self.frames = []
        self.stats = {"frames_tx": 0, "tx_late": 0, "rx_ok": 0, "rx_err": 0, "collisions": 0,
                      "filtered": 0, "missed_late_arm": 0, "below_sens": 0}
        self.events = open(os.path.join(outdir, "events.log"), "w")
        self.truth = open(os.path.join(outdir, "truth.jsonl"), "w")
        # Virtual entries (detected objects) only move; they have no board.
        self.nodes = [Node(self, s, i) for i, s in enumerate(scenario["nodes"]) if not s.get("virtual")]
        self.virtual = [Virtual(s) for s in scenario["nodes"] if s.get("virtual")]
        self.by_name = {n.name: n for n in self.nodes + self.virtual}
        self.hosts = []
        self.tx_slack = {}          # (node, msg type) -> [us of margin at each TX]

    # -- helpers ---------------------------------------------------------------- #
    def p(self, k, d):
        return self.params.get(k, d)

    def cost(self, k, extra_us=0.0):
        c = self.costs[k] + extra_us
        j = self.costs["jitter"]
        if j:
            c += self.cpu_rng.gauss(0, j)
        return M.us(max(c, 0.2))

    def uart_baud(self, node):
        return node.spec.get("uart_baud", self.sc.get("uart_baud", 460800))

    def push(self, t, prio, kind, obj, ver=0):
        self.seq += 1
        heapq.heappush(self.heap, (t, prio, self.seq, kind, obj, ver))

    def event(self, node, kind, msg):
        self.events.write(f"{M.to_s(self.now):.6f}\t{node.name if node else '-'}\t{kind}\t{msg}\n")

    def on_line(self, node, t, line):
        node.log.write(f"{M.to_s(t):.6f}\t{line}\n")
        for w in list(node.watchers):
            w.lines.append(line)

    # -- host scripting --------------------------------------------------------- #
    def add_host(self, gen, t=0.0):
        h = HostTask(self, gen)
        self.hosts.append(h)
        self.push(M.us(t * 1e6), 1, "host", h)

    def send_line(self, node, line, g=None):
        if not line.startswith("$"):
            line = "$" + line
        if "*" not in line:
            body = line[1:]
            c = 0
            for ch in body:
                c ^= ord(ch)
            line = f"{line}*{c:02X}"
        node.lines.append((self.now if g is None else g, line))
        node.log.write(f"{M.to_s(self.now):.6f}\t>> {line}\n")

    # -- radio ------------------------------------------------------------------ #
    def prop(self, f, rx, g):
        d = M.dist(f.pos, rx.pos(g))
        return d / M.C_M_S / M.DTU_S, d

    def rx_view(self, f, rx):
        """Per-(frame, receiver) arrival times and random draws, fixed once."""
        v = f.rx.get(rx.name)
        if v is None:
            pd, d = self.prop(f, rx, f.rm)
            dbm = self.link.rx_dbm(f.src.name, rx.name, d)
            u = self.link.rng.random()
            ts = self.link.ts_error_dtu(f.src.name, rx.name)
            pd = int(round(pd))
            v = (dbm, u, ts, f.rm + pd, f.start + pd, f.end + pd)
            f.rx[rx.name] = v
        return v

    def rx_outcome(self, n):
        """Earliest thing that will happen to receiver n, given every frame
        already on the air: (time, kind, frame) or None."""
        on, dl = n.rx_on, n.rx_deadline
        phy = n.phy
        acq_need = (phy.sfd_ns + self.p("acq_symbols", 24) * phy.sym_ns) * M.DTU_PER_US / 1000.0
        cands = []
        for f in self.frames:
            if f.src is n or f.phy.key != phy.key:
                continue
            v = self.rx_view(f, n)
            if v[5] <= on:
                continue
            cands.append((v[3], f, v))
        cands.sort(key=lambda c: c[0])
        lat = M.us(self.costs["rx_latency"])
        for arr_rm, f, v in cands:
            dbm, u, _, _, a_start, a_end = v
            if dl is not None and arr_rm > dl:
                break
            if arr_rm - acq_need < max(on, a_start):
                continue                    # came on too late, or preamble cut short
            if not self.link.visible(dbm):
                continue                    # preamble never detected
            # Collision: anything else audible overlapping this frame.
            hit = False
            for g in self.frames:
                if g is f or g.src is n or g.phy.channel != phy.channel:
                    continue
                w = self.rx_view(g, n)
                if w[4] < a_end and w[5] > a_start and self.link.visible(w[0]) \
                        and w[0] > dbm - self.link.capture_db:
                    hit = True
                    break
            good = (not hit) and (not f.trunc) and u < self.link.ok_prob(dbm)
            if good and n.conf["filter"] and not self.accept(n, f):
                # Rejected after the MAC header; the DW1000 goes back to
                # hunting for a preamble, so nothing that overlapped it counts.
                on = a_end
                continue
            return (a_end + lat, "frame" if good else ("collide" if hit else "error"), f)
        if dl is not None:
            return (dl, "timeout", None)
        return None

    @staticmethod
    def accept(n, f):
        d = f.data
        if len(d) < 9:
            return False
        fc = d[0] | (d[1] << 8)
        if (fc & 7) != 1:
            return False
        pan = d[3] | (d[4] << 8)
        dst = d[5] | (d[6] << 8)
        return pan in (n.conf["pan_id"], 0xFFFF) and dst in (n.conf["node_id"], 0xFFFF)

    def reschedule_waiters(self):
        for n in self.nodes:
            if n.alive and n.waiting:
                o = self.rx_outcome(n)
                n.wait_ver += 1
                if o is not None:
                    self.push(o[0], 3, "wait", n, n.wait_ver)

    def prune_frames(self):
        horizon = self.now - M.us(20000)
        if len(self.frames) > 64:
            self.frames = [f for f in self.frames if f.end > horizon]

    # -- request handlers ----------------------------------------------------- #
    def handle(self, n):
        op, pl = n.req
        n.req = None
        if op not in (OP_OUT,):
            n.last_op, n.prev_op = op, getattr(n, "last_op", None)
        g = n.t
        self.now = g
        if op == OP_OUT:
            n.t = g + self.cost("out", self.costs["out_byte"] * len(pl))
            n.uart_write(g, pl)
            n.read_req()
            return
        if op == OP_HELLO:
            n.t = g + M.us(1000)
            n.reply(struct.pack("<I", n.part_id & 0xFFFFFFFF) + n.flash)
        elif op == OP_CONF:
            keys = ("pan_id", "node_id", "filter", "channel", "prf", "preamble_code", "pac",
                    "preamble_len", "datarate", "sfd_mode", "ant_tx", "ant_rx")
            vals = struct.unpack("<HHBBBBBHBBHH", pl[:struct.calcsize("<HHBBBBBHBBHH")])
            n.conf = dict(zip(keys, vals))
            n.phy = M.Phy(n.conf)
            n.radio = "idle"
            n.t = g + self.cost("idle")
            n.reply()
        elif op == OP_TIME:
            t1 = g + self.cost("time")
            n.t = t1
            n.reply(struct.pack("<Q", n.clock.local(t1) & M.MASK40 & ~0x1FF))
        elif op == OP_RXARM:
            timeout_us, delayed, start_hi32 = struct.unpack("<IBI", pl)
            t1 = g + self.cost("rxarm")
            n.t = t1
            self.radio_off(n, t1)
            ok = 1
            if delayed:
                l = n.clock.unwrap(t1, (start_hi32 & 0xFFFFFFFF) << 8)
                on = n.clock.global_at(l)
                if on < t1:
                    ok = 0
                    self.stats["missed_late_arm"] += 1
            else:
                on = t1
            if ok:
                n.radio = "rx"
                n.rx_on = on
                if timeout_us:
                    uus = max(1, min(65535, timeout_us * 10000 // 10256))
                    n.rx_deadline = on + M.us(uus * 1.025641)
                else:
                    n.rx_deadline = None
            n.reply(bytes([ok]))
        elif op == OP_RXPOLL:
            (cap,) = struct.unpack("<H", pl[:2])
            n.rx_cap = cap
            if n.radio != "rx":
                n.t = g + self.cost("rxpoll")
                n.reply(struct.pack("<b", RX_TIMEOUT))
            else:
                n.waiting = True
                n.poll_t = g
                o = self.rx_outcome(n)
                n.wait_ver += 1
                if o is not None:
                    self.push(max(o[0], g), 3, "wait", n, n.wait_ver)
                return                      # no next request until it resolves
        elif op == OP_TX:
            hi32, ln = struct.unpack("<IH", pl[:6])
            data = pl[6:6 + ln]
            t1 = g + self.cost("tx", self.costs["tx_byte"] * ln)
            n.t = t1
            self.radio_off(n, t1)
            dx_local = n.clock.unwrap(t1, (hi32 & 0xFFFFFFFE) << 8)
            rm = n.clock.global_at(dx_local + n.conf["ant_tx"]) + int(round(n.err_tx))
            lead = M.us(n.phy.lead_ns() / 1000.0)
            start = rm - lead
            # HPDWARN: the DW1000 refuses a delayed TX whose command completes
            # later than tx_dx_margin before DX_TIME (fitted, see SPI_TXN).
            # Between there and the nominal preamble start it still sends,
            # with the preamble cut short -- receivers may then miss it.
            dx_g = n.clock.global_at(dx_local)
            slack = M.to_us(dx_g - M.us(self.costs["tx_dx_margin"]) - t1)
            self.tx_slack.setdefault((n.name, data[9] if len(data) > 9 else -1), []).append(slack)
            if slack < 0:
                self.stats["tx_late"] += 1
                n.reply(bytes([0]))
            else:
                if start < t1 + M.us(2.0):
                    start = t1 + M.us(2.0)
                    self.stats["short_preamble"] = self.stats.get("short_preamble", 0) + 1
                f = Frame(src=n, phy=n.phy, rm=rm, start=start,
                          end=rm + M.us(n.phy.tail_ns(ln) / 1000.0),
                          data=data, length=ln, pos=n.pos(rm), seq=self.stats["frames_tx"],
                          rate_ppm=n.clock.rate_ppm(rm))
                self.frames.append(f)
                self.stats["frames_tx"] += 1
                n.radio = "tx"
                n.tx_frame = f
                self.prune_frames()
                self.reschedule_waiters()
                n.reply(bytes([1]))
        elif op == OP_TXWAIT:
            t1 = g + self.cost("txwait")
            if n.radio == "tx" and n.tx_frame is not None:
                t1 = max(t1, n.tx_frame.end + self.cost("txwait"))
            n.radio = "idle"
            n.t = t1
            n.reply()
        elif op == OP_IDLE:
            t1 = g + self.cost("idle")
            self.radio_off(n, g)
            n.t = t1
            n.reply()
        elif op == OP_QUALITY:
            n.t = g + self.cost("quality")
            n.reply()
        elif op == OP_LINE:
            if n.lines and n.lines[0][0] <= g:
                _, line = n.lines.popleft()
                n.t = g + self.cost("line", 0.1 * len(line))
                n.reply(line.encode())
            else:
                # Throttle only a genuine idle loop (ranging off: serial_poll,
                # radio_idle, serial_poll, ...). After an RX timeout the radio
                # is idle too, but there the next call must cost what it costs
                # on the board, or every re-arm gets a fake blind window.
                spin = getattr(n, "last_op", None) == OP_IDLE
                n.t = g + self.cost("line_idle" if spin else "line")
                n.reply()
        elif op == OP_FLASH:
            n.flash = bytes(pl)
            n.t = g + self.cost("flash")
            self.event(n, "flash", "page written")
            n.reply()
        elif op == OP_RESET:
            self.event(n, "reset", "NVIC_SystemReset")
            n.kill()
            self.push(g + M.us(2000), 0, "power", n, 1)
            return
        else:
            raise RuntimeError(f"{n.name}: unknown op {op}")
        n.read_req()

    def radio_off(self, n, g):
        if n.radio == "tx" and n.tx_frame is not None and n.tx_frame.end > g:
            n.tx_frame.trunc = True
            n.tx_frame.end = g
            self.reschedule_waiters()
        n.radio = "idle"
        n.rx_deadline = None

    def deliver_wait(self, n, ver):
        if not n.alive or not n.waiting or ver != n.wait_ver:
            return
        o = self.rx_outcome(n)
        if o is None or o[0] > self.now:
            if o is not None:
                n.wait_ver += 1
                self.push(o[0], 3, "wait", n, n.wait_ver)
            return
        t, kind, f = o
        t = max(t, n.poll_t)
        n.waiting = False
        n.radio = "idle"
        if kind == "timeout":
            n.t = t + self.cost("rxpoll")
            n.reply(struct.pack("<b", RX_TIMEOUT))
        elif kind in ("error", "collide"):
            self.stats["rx_err"] += 1
            if kind == "collide":
                self.stats["collisions"] += 1
            n.t = t + self.cost("rxpoll")
            n.reply(struct.pack("<b", RX_ERROR))
        else:
            self.stats["rx_ok"] += 1
            v = f.rx[n.name]
            dbm, _, ts_err, arr_rm = v[0], v[1], v[2], v[3]
            data = f.data[:max(0, f.length - 2)]
            cap = getattr(n, "rx_cap", 127) or 127
            data = data[:cap]
            rx_ts = (n.clock.local(int(round(arr_rm))) + int(round(n.err_rx + ts_err))) & M.MASK40
            d_ppm = f.rate_ppm - n.clock.rate_ppm(int(arr_rm))
            integ = int(round(d_ppm / n.phy.ppm_per_integ
                              + self.link.rng.gauss(0, 0.03 / abs(n.phy.ppm_per_integ))))
            nlos = self.link.link(f.src.name, n.name).get("nlos")
            fp = dbm - (self.link.link(f.src.name, n.name).get("fp_drop_db", 8.0) if nlos else 1.5)
            q = struct.pack("<bQihhHHH", RX_FRAME, rx_ts, integ, int(dbm * 10), int(fp * 10),
                            int(30 + abs(self.link.rng.gauss(0, 5))),
                            int(n.phy.plen * 0.95), len(data))
            n.t = t + self.cost("rxpoll_frame", self.costs["rx_byte"] * len(data))
            n.reply(q + data)
        n.read_req()

    # -- truth ------------------------------------------------------------------- #
    def write_truth(self):
        t = M.to_s(self.now)
        rec = {"t": round(t, 4), "nodes": {}}
        for n in self.nodes:
            p = n.mob.pos(t)
            v = n.mob.vel(t)
            rec["nodes"][n.name] = {"p": [round(x, 4) for x in p], "v": [round(x, 4) for x in v],
                                    "alive": n.alive, "id": n.node_id}
        for v in self.virtual:
            rec["nodes"][v.name] = {"p": [round(x, 4) for x in v.mob.pos(t)],
                                    "v": [round(x, 4) for x in v.mob.vel(t)], "alive": False, "id": None}
        alive = [n for n in self.nodes if n.alive]
        # Link quality between every pair that is up: frame success
        # probability at the mean level (no fading). The analyser treats
        # p > 0.5 as "in range" and 0.02 < p < 0.98 as marginal (unscored).
        rec["links"], rec["marginal"] = [], []
        for i, a in enumerate(alive):
            for b in alive[i + 1:]:
                pk = self.link.ok_prob(self.link.mean_dbm(a.name, b.name, M.dist(a.mob.pos(t), b.mob.pos(t))))
                if pk > 0.5:
                    rec["links"].append([a.name, b.name])
                if 0.02 < pk < 0.98:
                    rec["marginal"].append([a.name, b.name])
        self.truth.write(json.dumps(rec) + "\n")

    # -- main loop ----------------------------------------------------------------- #
    def run(self, duration_s, realtime=False):
        t_end = M.us(duration_s * 1e6)
        for n in self.nodes:
            for (on, off) in n.spec.get("power", [(0.0, None)]):
                self.push(M.us(on * 1e6), 0, "power", n, 1)
                if off is not None:
                    self.push(M.us(off * 1e6), 0, "power", n, 0)
        truth_dt = M.us(self.sc.get("truth_dt_s", 0.1) * 1e6)
        self.push(0, 0, "truth", None)
        wall0 = time.time()
        last_print = wall0
        try:
            while self.heap:
                t, prio, _, kind, obj, ver = heapq.heappop(self.heap)
                if t > t_end:
                    break
                self.now = max(self.now, t)
                if realtime:
                    lag = M.to_s(t) - (time.time() - wall0)
                    if lag > 0:
                        time.sleep(lag)
                if kind == "node":
                    if obj.alive and obj.req is not None and obj.t == t:
                        self.handle(obj)
                elif kind == "wait":
                    self.deliver_wait(obj, ver)
                elif kind == "host":
                    obj.step()
                elif kind == "truth":
                    self.write_truth()
                    self.push(t + truth_dt, 0, "truth", None)
                elif kind == "power":
                    if ver == 1 and not obj.alive:
                        obj.spawn(t)
                    elif ver == 0 and obj.alive:
                        self.event(obj, "power", "off")
                        obj.kill()
                        self.reschedule_waiters()
                if not self.quiet and time.time() - last_print > 2.0:
                    last_print = time.time()
                    print(f"  sim t = {M.to_s(self.now):7.2f} s / {duration_s} s   "
                          f"(wall {last_print - wall0:5.1f} s)", file=sys.stderr)
        finally:
            for n in self.nodes:
                n.kill()
                n.log.close()
                n.uart_raw.close()
            self.events.close()
            self.truth.close()
        wall = time.time() - wall0
        meta = {"scenario": self.sc.get("name"), "seed": self.seed, "duration_s": duration_s,
                "wall_s": round(wall, 2), "stats": self.stats, "costs": self.costs,
                "medium": {k: v for k, v in self.params.items() if k != "links"},
                "nodes": {n.name: {"role": n.spec.get("role"), "index": n.spec.get("index"),
                                   "node_id": n.node_id, "boots": n.boots,
                                   "uart_dropped": n.uart_dropped,
                                   "ppm": round(n.clock.ppm, 3)} for n in self.nodes}}
        with open(os.path.join(self.outdir, "meta.json"), "w") as f:
            json.dump(meta, f, indent=1)
        return meta


# --------------------------------------------------------------------------- #
class HostTask:
    """A scripted host (the PC on the other end of a board's USB): a generator
    yielding Sleep(s), Send(node, line) or Cmd(node, line, wait) steps."""

    def __init__(self, sim, gen):
        self.sim = sim
        self.gen = gen
        self.lines = []
        self.pending = None
        self.value = None

    def step(self):
        if self.pending is not None:
            node = self.pending
            self.value = list(self.lines)
            node.watchers.remove(self)
            self.lines = []
            self.pending = None
        while True:
            try:
                act = self.gen.send(self.value)
            except StopIteration:
                return
            self.value = None
            if act[0] == "sleep":
                self.sim.push(self.sim.now + M.us(act[1] * 1e6), 1, "host", self)
                return
            if act[0] == "send":
                self.sim.send_line(self.sim.by_name[act[1]], act[2])
                continue
            if act[0] == "cmd":
                node = self.sim.by_name[act[1]]
                self.lines = []
                node.watchers.append(self)
                self.pending = node
                self.sim.send_line(node, act[2])
                self.sim.push(self.sim.now + M.us(act[3] * 1e6), 1, "host", self)
                return
            if act[0] == "now":
                self.value = M.to_s(self.sim.now)
                continue
            if act[0] == "truth":
                n = self.sim.by_name[act[1]]
                t = M.to_s(self.sim.now)
                self.value = (n.mob.pos(t), n.mob.vel(t))
                continue
            raise ValueError(act)


def Sleep(s):
    return ("sleep", s)


def Send(node, line):
    return ("send", node, line)


def Cmd(node, line, wait=0.05):
    return ("cmd", node, line, wait)


def Now():
    return ("now",)


def Truth(node):
    return ("truth", node)


# --------------------------------------------------------------------------- #
def load_scenario(path, overrides):
    spec = importlib.util.spec_from_file_location("scenario", path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules["scenario"] = mod
    spec.loader.exec_module(mod)
    sc = mod.build(**overrides) if hasattr(mod, "build") else mod.SCENARIO
    return sc


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("scenario", help="scenarios/<name>.py")
    ap.add_argument("--seed", type=int)
    ap.add_argument("--duration", type=float, help="override the scenario's duration (s)")
    ap.add_argument("--out", help="output directory (default runs/<name>-<seed>)")
    ap.add_argument("--set", action="append", default=[], metavar="K=V",
                    help="scenario parameter passed to build(), e.g. --set data_len=64")
    ap.add_argument("--cpu-scale", type=float, default=0.0,
                    help="add the node's measured host CPU time x this (default 0: deterministic)")
    ap.add_argument("--realtime", action="store_true", help="pace virtual time to the wall clock")
    ap.add_argument("--no-report", action="store_true")
    ap.add_argument("-q", "--quiet", action="store_true")
    a = ap.parse_args()

    if not os.path.exists(NODE_BIN):
        sys.exit("build the node first: make -C " + HERE)
    ov = {}
    for kv in a.set:
        k, v = kv.split("=", 1)
        try:
            v = json.loads(v)
        except ValueError:
            pass
        ov[k] = v
    sc = load_scenario(a.scenario, ov)
    seed = a.seed if a.seed is not None else sc.get("seed", 1)
    dur = a.duration or sc["duration_s"]
    out = a.out or os.path.join(HERE, "runs", f"{sc['name']}-s{seed}")
    os.makedirs(out, exist_ok=True)
    for f in os.listdir(out):
        os.remove(os.path.join(out, f))
    with open(os.path.join(out, "scenario.json"), "w") as f:
        json.dump({k: v for k, v in sc.items() if k not in ("hosts",)}, f, indent=1, default=str)

    sim = Sim(sc, out, seed=seed, cpu_scale=a.cpu_scale, quiet=a.quiet)
    for h in sc.get("hosts", []):
        if isinstance(h, tuple):
            sim.add_host(h[1], h[0])
        else:
            sim.add_host(h)
    if not a.quiet:
        print(f"{sc['name']}: {len(sim.nodes)} nodes, {dur} s simulated, seed {seed} -> {out}",
              file=sys.stderr)
    meta = sim.run(dur, realtime=a.realtime)
    if not a.quiet:
        print(f"done in {meta['wall_s']} s wall; medium: {meta['stats']}", file=sys.stderr)
    if not a.no_report:
        import analyze
        rc = analyze.report(out, sc)
        sys.exit(rc)


if __name__ == "__main__":
    signal.signal(signal.SIGINT, signal.default_int_handler)
    main()
