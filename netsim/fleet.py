"""Building blocks for scenarios: node layouts and the host scripts that
provision, start and feed the simulated boards.

provision() sends the same $-commands, in the same order, as
host/provision.py followed by host/tag_data.py setup: open the frame wide,
set identity and network size, the TIMING table, the local values, the
tag-data keys, close the frame to $TABLEB's required figure, anchor list,
$SAVE, then $RESET (README procedure) so the role takes effect. A mistake in that procedure (a rejected
$SET, a hash split between boards) therefore shows up in the simulation.
"""
import math
import os
import sys

from uwbsim import Cmd, Send, Sleep, Now, Truth

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "host"))
try:
    import tag_data as TD           # packing + extra-air figures, shared with the tool
except ImportError:                 # pyserial missing: load it with a stub
    import types
    sys.modules.setdefault("serial", types.ModuleType("serial"))
    dp = types.ModuleType("dwm_ports")
    dp.dwm_ports = lambda: []
    dp.normalise_sn = lambda s: s
    sys.modules.setdefault("dwm_ports", dp)
    import tag_data as TD

# The deployed 10 x 9 fleet (memory: hash 0x5576, frame 13 814 us, 7.24 Hz).
TIMING = {"resp_base_us": 600, "resp_pitch_us": 700, "report_base_us": 1000,
          "report_pitch_us": 611, "guard_us": 200}
LOCAL = {"proc_us": 320, "isr_us": 0, "margin_us": 100, "proc_final_us": 700,
         "proc_poll_us": 1000, "rate_div": 1, "out_format": "CSV",
         "uart_baud": 460800, "autostart": 1, "ant_delay_tx": 16436, "ant_delay_rx": 16436}
FRAME_WIDE = 20000

TAG_ID0 = 0x0001
ANCHOR_ID0 = 0x0101


def ok(lines):
    return any(l.startswith("$OK") for l in lines) and not any(l.startswith("$ERR") for l in lines)


def provision(name, role, index, n_tags, n_anch, data_len=0, data_test=False,
              timing=None, local=None, start_at=None, log=None, node_id=None, extra=()):
    """Host script for one board. Yields simulator steps."""
    timing = dict(TIMING, **(timing or {}))
    local = dict(LOCAL, **(local or {}))
    bad = []

    def setk(k, v):
        r = yield Cmd(name, f"SET,{k},{v}")
        if not ok(r):
            bad.append(f"{k}={v}: {(r or ['no reply'])[0]}")

    yield Sleep(0.02)                               # boot banner
    yield Cmd(name, "RANGE,STOP", 0.05)
    steps = [("frame_dur_us", FRAME_WIDE), ("role", role), ("init_count", n_tags),
             ("resp_count", n_anch),
             ("frame_index" if role == "INIT" else "slot_index", index)]
    steps += list(timing.items()) + list(local.items())
    for k, v in steps:
        yield from setk(k, v)

    # tag_data.py setup, from the fleet resp_base, never the board's current one.
    rate = "6800"
    resp_base = timing["resp_base_us"] + (TD.extra_air_us(data_len, rate) if data_len else 0)
    r = yield Cmd(name, "GET,out_mask")
    mask = 0x03
    for l in r or []:
        if l.startswith("$OK,out_mask,"):
            mask = int(l.split("*")[0].split(",")[2], 0)
    mask = (mask | TD.OUT_MASK_TAGDATA) if data_len else (mask & ~TD.OUT_MASK_TAGDATA)
    mask |= TD.OUT_MASK_NEIGHBOURS
    for k, v in [("data_len", data_len), ("resp_base_us", resp_base), ("out_mask", mask),
                 ("data_test", 1 if (data_test and data_len) else 0)] + list(extra):
        yield from setk(k, v)

    r = yield Cmd(name, "TABLEB", 0.1)
    req = None
    for l in r or []:
        f = l.split("*")[0].split(",")
        if "frame_dur_us_required" in f:
            req = int(f[f.index("frame_dur_us_required") + 1])
    if req is None:
        bad.append("TABLEB gave no frame_dur_us_required")
    else:
        yield from setk("frame_dur_us", req)

    for i in range(n_anch):
        r = yield Cmd(name, f"ANCHOR,{i},0x{ANCHOR_ID0 + i:04X},{i},0,0,0,0,1")
        if not ok(r):
            bad.append(f"anchor {i}: {(r or ['no reply'])[0]}")
    nid = node_id if node_id is not None else \
        ((ANCHOR_ID0 if role == "RESP" else TAG_ID0) + index)
    yield from setk("node_id", f"0x{nid:04X}")

    r = yield Cmd(name, "SAVE", 0.2)
    if not ok(r):
        bad.append("SAVE failed")
    r = yield Cmd(name, "CFG", 0.1)
    h = next((l.split("hash=")[1].split("*")[0] for l in r or [] if "hash=" in l), None)
    # A role change only takes effect at boot (main() picks the role loop
    # once), so the board is rebooted, as the README's procedure does with
    # $RESET -- provision.py does not, which is harmless only on boards whose
    # role was already right. autostart=1 starts ranging after the reboot;
    # start_at staggers it like boards powered up one by one.
    if start_at is not None:
        t = yield Now()
        if start_at > t:
            yield Sleep(start_at - t)
    yield Send(name, "RESET")
    if log is not None:
        log[name] = {"hash": h, "frame_dur_us": req, "resp_base_us": resp_base,
                     "out_mask": mask, "errors": bad}


def stat_at(name, t):
    """Dump $STAT near the end of a run, for the report."""
    def g():
        yield Sleep(t)
        yield Send(name, "STAT")
    return g()


def data_feeder(name, ship_id, hz, t0, t1, objects=None):
    """The ship computer: every 1/hz s, pack this tag's true state (+ objects)
    with tag_data.pack_payload() and load it with $DATA."""
    def g():
        yield Sleep(t0)
        seq = 0
        while True:
            t = yield Now()
            if t >= t1:
                return
            (x, y, _), (vx, vy, _) = yield Truth(name)
            hdg = math.degrees(math.atan2(vy, vx)) if (vx or vy) else 0.0
            own = TD.pack_own_state(ship_id, seq, x, y, hdg, vx, vy)
            objs = []
            for k, o in enumerate(objects or []):
                (ox, oy, _), (ovx, ovy, _) = yield Truth(o)
                objs.append(TD.pack_object(k + 1, 0x80 | 7, ox, oy, ovx, ovy))
            yield Send(name, f"DATA,{TD.pack_payload(own, objs).hex().upper()}")
            seq = (seq + 1) & 0xFF
            yield Sleep(1.0 / hz)
    return g()


def power_cycle(name, t_off, t_on):
    return [(0.0, t_off), (t_on, None)]


def anchors_ring(n, cx, cy, r, z=3.0):
    return [[cx + r * math.cos(2 * math.pi * i / n), cy + r * math.sin(2 * math.pi * i / n), z]
            for i in range(n)]
