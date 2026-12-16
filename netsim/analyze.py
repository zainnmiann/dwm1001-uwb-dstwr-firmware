#!/usr/bin/env python3
"""Score a simulation run against the ground truth the simulator recorded.

    ./analyze.py runs/<run>            print the report for a finished run

Everything is measured from what the boards printed on their UARTs (the same
lines a host would capture), compared with truth.jsonl (positions, power,
which tags were in radio range of each other):

  ranging     per tag-anchor link: update rate, DS-TWR share, flags,
              error vs true distance (bias, SD)
  tag data    per sender -> receiver: delivery ratio over the frames the
              sender transmitted while both were up and in range, corrupted
              payload bytes, latency for host-fed ($DATA) state, and the
              position error of the decoded state against the sender's truth
  neighbours  every $NB list against the tags that were really alive and in
              range: precision / recall, time to appear after a tag starts,
              time to drop after it stops
  health      tx_late, hash agreement, desync, UART drops, corrupt lines
"""
import bisect
import json
import math
import os
import struct
import sys
from collections import defaultdict


def cs_ok(line):
    if not line.startswith("$") or "*" not in line:
        return False
    body, _, cs = line[1:].rpartition("*")
    c = 0
    for ch in body:
        c ^= ord(ch)
    try:
        return int(cs[:2], 16) == c
    except ValueError:
        return False


class Truth:
    def __init__(self, path):
        self.t, self.rec = [], []
        with open(path) as f:
            for line in f:
                r = json.loads(line)
                self.t.append(r["t"])
                self.rec.append(r)

    def at(self, t):
        i = bisect.bisect_right(self.t, t) - 1
        return self.rec[max(0, min(i, len(self.rec) - 1))]

    def pos(self, name, t):
        i = bisect.bisect_right(self.t, t) - 1
        i = max(0, min(i, len(self.rec) - 2))
        a, b = self.rec[i], self.rec[i + 1]
        pa, pb = a["nodes"][name]["p"], b["nodes"][name]["p"]
        f = (t - a["t"]) / (b["t"] - a["t"]) if b["t"] > a["t"] else 0.0
        f = min(max(f, 0.0), 1.0)
        return [x + f * (y - x) for x, y in zip(pa, pb)]

    def alive(self, name, t):
        return self.at(t)["nodes"][name]["alive"]

    def in_range(self, a, b, t):
        r = self.at(t)
        return [a, b] in r["links"] or [b, a] in r["links"]

    def marginal(self, a, b, t):
        r = self.at(t)
        m = r.get("marginal", [])
        return [a, b] in m or [b, a] in m

    def steady(self, a, b, t0, t1):
        """Both up, and the link clearly in or clearly out, all through
        [t0, t1]; returns None when anything changed or was marginal."""
        state = None
        i = max(0, bisect.bisect_right(self.t, t0) - 1)
        while i < len(self.t) and self.t[i] <= t1:
            r = self.rec[i]
            if not (r["nodes"][a]["alive"] and r["nodes"][b]["alive"]):
                st = False
            elif [a, b] in r.get("marginal", []) or [b, a] in r.get("marginal", []):
                return None
            else:
                st = [a, b] in r["links"] or [b, a] in r["links"]
            if state is None:
                state = st
            elif st != state:
                return None
            i += 1
        return state


def stats(xs):
    if not xs:
        return None, None
    m = sum(xs) / len(xs)
    sd = math.sqrt(sum((x - m) ** 2 for x in xs) / (len(xs) - 1)) if len(xs) > 1 else 0.0
    return m, sd


def _hex(x):
    try:
        int(x, 16)
        return True
    except ValueError:
        return False


def well_formed(f):
    """Shape check per record type; the 8-bit XOR checksum lets ~1/256 of
    lines merged by a UART drop through."""
    try:
        if f[0] == "RNG":
            return len(f) == 12 and _hex(f[3]) and _hex(f[4]) and _hex(f[10]) \
                and f[6].lstrip("-").isdigit() and f[1].isdigit()
        if f[0] == "TD":
            return len(f) == 7 and _hex(f[2]) and f[4].isdigit() and len(f[5]) == 2 * int(f[4]) \
                and all(c in "0123456789ABCDEFabcdef" for c in f[5])
        if f[0] == "NB":
            return len(f) >= 4 and _hex(f[2]) and f[3].isdigit() and len(f) == 4 + int(f[3]) \
                and all(e.count(":") == 2 and _hex(e.split(":")[1]) for e in f[4:])
    except (ValueError, IndexError):
        return False
    return True


def load(run):
    meta = json.load(open(os.path.join(run, "meta.json")))
    truth = Truth(os.path.join(run, "truth.jsonl"))
    logs, bad = {}, defaultdict(int)
    for name in meta["nodes"]:
        out = []
        with open(os.path.join(run, name + ".log")) as f:
            for line in f:
                t, _, txt = line.rstrip("\n").partition("\t")
                if txt.startswith(">>"):
                    continue
                if not cs_ok(txt):
                    bad[name] += 1
                    continue
                f = txt[1:].rpartition("*")[0].split(",")
                if not well_formed(f):
                    bad[name] += 1          # merged by a UART drop, checksum passed by chance
                    continue
                out.append((float(t), f))
        logs[name] = out
    return meta, truth, logs, bad


def analyse(run, sc=None):
    meta, truth, logs, bad = load(run)
    sc = sc or json.load(open(os.path.join(run, "scenario.json")))
    warm = sc.get("warmup_s", 3.0)
    dur = meta["duration_s"]
    nodes = meta["nodes"]
    id2name = {v["node_id"]: k for k, v in nodes.items() if v["node_id"] is not None}
    tags = [k for k, v in nodes.items() if v["role"] == "INIT"]
    R = {"run": run, "scenario": meta["scenario"], "seed": meta["seed"], "duration_s": dur,
         "warmup_s": warm, "medium": meta["stats"], "corrupt_lines": dict(bad)}

    # ---------------- health ---------------- #
    hashes, stat, frame_us = {}, defaultdict(dict), {}
    for name, L in logs.items():
        for t, f in L:
            if f[0] == "I" and len(f) > 4 and f[1].startswith("role="):
                for kv in f:
                    if kv.startswith("hash="):
                        hashes[name] = kv[5:]
            if f[0] == "I" and len(f) > 1 and f[1].startswith("Tf="):
                frame_us[name] = int(f[1][3:].rstrip("us"))
            if f[0] == "STAT":
                kv = f[1:]
                for i in range(0, len(kv) - 1, 2):
                    try:
                        stat[name][kv[i]] = int(kv[i + 1])
                    except ValueError:
                        stat[name][kv[i]] = kv[i + 1]
    R["hash"] = hashes
    R["hash_agree"] = len(set(hashes.values())) <= 1
    R["frame_us"] = frame_us
    R["stat"] = stat
    R["uart_dropped"] = {k: v["uart_dropped"] for k, v in nodes.items()}
    R["boots"] = {k: v["boots"] for k, v in nodes.items()}

    # ---------------- ranging ---------------- #
    links = defaultdict(lambda: {"n": 0, "ok": 0, "ds": 0, "err": [], "flags": defaultdict(int)})
    for name in tags:
        for t, f in logs[name]:
            if f[0] != "RNG" or t < warm or len(f) < 12:
                continue
            tag = id2name.get(int(f[3], 16), f[3])
            anc = id2name.get(int(f[4], 16), f[4])
            L = links[(tag, anc)]
            L["n"] += 1
            fl = int(f[10], 16)
            for b, nm in ((1, "ss"), (2, "nlos"), (4, "resp_lost"), (8, "report_lost"),
                          (16, "desync"), (32, "hash_mismatch")):
                if fl & b:
                    L["flags"][nm] += 1
            if fl & 0x04:
                continue
            L["ok"] += 1
            if not fl & 0x01:
                L["ds"] += 1
            if anc in nodes and tag in nodes:
                d_true = math.dist(truth.pos(tag, t), truth.pos(anc, t))
                L["err"].append(int(f[6]) / 1000.0 - d_true)
    rng = {}
    span = max(dur - warm, 1e-9)
    for (tag, anc), L in sorted(links.items()):
        if L["ok"] == 0 and anc not in nodes:
            continue                    # slot with no anchor present
        m, sd = stats(L["err"])
        rng[f"{tag}-{anc}"] = {"hz": L["ok"] / span, "lines": L["n"], "ok": L["ok"],
                               "ds_frac": L["ds"] / L["ok"] if L["ok"] else 0.0,
                               "bias_cm": None if m is None else 100 * m,
                               "sd_cm": None if sd is None else 100 * sd,
                               "flags": dict(L["flags"])}
    R["ranging"] = rng

    # ---------------- tag data ---------------- #
    # Sent: from the sender's own td_tx counter is not per frame, so the set
    # of sequence numbers any receiver saw from a sender bounds what was sent;
    # test-pattern seq increments once per sent Poll.
    rx = defaultdict(dict)              # (src, dst) -> {seq: (t, bad)}
    states = defaultdict(list)          # (src, dst) -> [(t, x, y, seq)]
    test = any(v.get("data_test") for v in sc.get("provision", {}).values()) \
        if isinstance(sc.get("provision"), dict) else None
    for name in tags:
        for t, f in logs[name]:
            if f[0] != "TD" or len(f) < 7:
                continue
            src = id2name.get(int(f[2], 16), f[2])
            d = bytes.fromhex(f[5])
            if len(d) >= 2 and sc.get("data_test", True):
                seq = d[0] | (d[1] << 8)
                badb = sum(1 for i in range(2, len(d)) if d[i] != ((seq + i) & 0xFF))
                rx[(src, name)][seq] = (t, badb)
            if len(d) >= 12 and not sc.get("data_test", True):
                sid, sq, x, y, h, vx, vy = struct.unpack("<BBhhHhh", d[:12])
                states[(src, name)].append((t, x / 100.0, y / 100.0, sq))
    td = {}
    if sc.get("data_test", True):
        seqs_by_src = defaultdict(set)
        for (src, dst), m in rx.items():
            seqs_by_src[src] |= set(m)
        for src in tags:
            for dst in tags:
                if src == dst:
                    continue
                m = rx.get((src, dst), {})
                # Expected: every seq the sender sent after warm-up while both
                # were up and in range. A seq's send time is taken from any
                # receiver that heard it, else interpolated.
                times = {}
                for (s2, d2), mm in rx.items():
                    if s2 == src:
                        for q, (t, _) in mm.items():
                            times.setdefault(q, t)
                if not times:
                    if src in nodes and dst in nodes:
                        td[f"{src}->{dst}"] = {"expected": 0, "got": 0, "loss": None, "bad_bytes": 0}
                    continue
                qs = sorted(times)
                exp, got, badb = 0, 0, 0
                # Fill sequence gaps nobody heard, timing them linearly.
                for q in range(qs[0], qs[-1] + 1):
                    if q in times:
                        t = times[q]
                    else:
                        j = bisect.bisect_left(qs, q)
                        t0, t1 = times[qs[j - 1]], times[qs[j]]
                        t = t0 + (t1 - t0) * (q - qs[j - 1]) / (qs[j] - qs[j - 1])
                    if t < warm + 0.5 or truth.steady(src, dst, t - 0.2, t + 0.2) is not True:
                        continue
                    exp += 1
                    if q in m:
                        got += 1
                        badb += m[q][1]
                td[f"{src}->{dst}"] = {"expected": exp, "got": got,
                                       "loss": (1 - got / exp) if exp else None,
                                       "bad_bytes": badb}
    R["tag_data"] = td
    st = {}
    if not sc.get("data_test", True):
        # When each $DATA was handed to the sender (the host lines in its log).
        fed = {}
        for name in tags:
            with open(os.path.join(run, name + ".log")) as fh:
                for line in fh:
                    t, _, txt = line.rstrip("\n").partition("\t")
                    if txt.startswith(">> $DATA,"):
                        d = bytes.fromhex(txt.split(",", 1)[1].split("*")[0])
                        if len(d) >= 12:
                            fed[(name, d[1])] = (float(t), d)
        for (src, dst), L in states.items():
            lat, e_enc, e_now, objs = [], [], [], []
            for t, x, y, sq in L:
                if t <= warm:
                    continue
                f = fed.get((src, sq))
                if f is None or f[0] > t:
                    continue
                t_fed, d = f
                lat.append(t - t_fed)
                e_enc.append(math.dist((x, y), truth.pos(src, t_fed)[:2]))   # encoding only
                e_now.append(math.dist((x, y), truth.pos(src, t)[:2]))       # what the receiver uses
            if lat:
                lat.sort()
                st[f"{src}->{dst}"] = {"n": len(lat), "lat_med_ms": 1000 * lat[len(lat) // 2],
                                       "lat_max_ms": 1000 * lat[-1],
                                       "enc_max_cm": 100 * max(e_enc),
                                       "mean_cm": 100 * sum(e_now) / len(e_now),
                                       "max_cm": 100 * max(e_now)}
    R["state_error"] = st

    # ---------------- neighbours ---------------- #
    hold = sc.get("nb_grace_s", 1.6)
    nb = {}
    for name in tags:
        tp = fp = fn = 0
        first_seen, last_seen = {}, {}
        for t, f in logs[name]:
            if f[0] != "NB" or t < warm or len(f) < 4:
                continue
            listed = set()
            for e in f[4:]:
                p = e.split(":")
                if len(p) == 3:
                    listed.add(id2name.get(int(p[1], 16), p[1]))
            for o in listed:
                first_seen.setdefault(o, t)
                last_seen[o] = t
            for o in tags:
                if o == name:
                    continue
                # Scored only where the truth was steady over the hold window
                # (nothing switched, no marginal link): either answer is right
                # inside the ~1 s hold after a change, and at the edge of range.
                truth_v = truth.steady(name, o, t - hold, t)
                if truth_v is None:
                    continue
                if truth_v and o in listed:
                    tp += 1
                elif truth_v:
                    fn += 1
                elif o in listed:
                    fp += 1
        nb[name] = {"checks": tp + fp + fn,
                    "precision": tp / (tp + fp) if tp + fp else None,
                    "recall": tp / (tp + fn) if tp + fn else None,
                    "fp": fp, "fn": fn}
    R["neighbours"] = nb
    R["nb_events"] = nb_events(logs, truth, tags, id2name, warm, sc.get("nb_hold_s", 1.0))
    return R


def nb_events(logs, truth, tags, id2name, warm, hold=1.0):
    """Times for a tag to appear in / vanish from each other tag's $NB after
    it powers on / off (from the truth's alive flag)."""
    ev = []
    for o in tags:
        prev = None
        for t, r in zip(truth.t, truth.rec):
            a = r["nodes"][o]["alive"]
            if prev is not None and a != prev and t > warm:
                ev.append((t, o, "on" if a else "off"))
            prev = a
    # An outage shorter than the ~1 s hold is correctly never shown as a drop.
    keep = []
    for k, (t, o, kind) in enumerate(ev):
        if kind == "off":
            back = next((t2 for t2, o2, k2 in ev[k + 1:] if o2 == o and k2 == "on"), None)
            if back is not None and back - t < hold:
                continue
        keep.append((t, o, kind))
    ev = keep
    out = []
    for t0, o, kind in ev:
        for name in tags:
            if name == o or not truth.alive(name, t0):
                continue
            if kind == "off" and truth.steady(name, o, t0 - 1.5, t0 - 0.05) is not True:
                continue
            if kind == "on" and truth.steady(name, o, t0 + 0.05, t0 + 3.0) is not True:
                continue
            hit = None
            for t, f in logs[name]:
                if f[0] != "NB" or t < t0:
                    continue
                ids = {id2name.get(int(e.split(":")[1], 16)) for e in f[4:] if e.count(":") == 2}
                if (kind == "on" and o in ids) or (kind == "off" and o not in ids):
                    hit = t - t0
                    break
            out.append({"t": t0, "tag": o, "event": kind, "observer": name,
                        "latency_s": hit})
    return out


# --------------------------------------------------------------------------- #
def checks(R, C):
    res = []

    def add(name, ok, detail):
        res.append((name, bool(ok), detail))

    if C.get("hash_agree"):
        add("config hash identical on every board", R["hash_agree"], ", ".join(f"{k} {v}" for k, v in sorted(R["hash"].items())))
    if "expect_hash" in C:
        hs = set(R["hash"].values())
        add(f"hash is {C['expect_hash']} (deployed fleet)", hs == {C["expect_hash"]}, ", ".join(sorted(hs)))
    if "expect_frame_us" in C:
        fr = set(R.get("frame_us", {}).values())
        add(f"frame_dur_us is {C['expect_frame_us']}", fr == {C["expect_frame_us"]}, ", ".join(map(str, sorted(fr))))
    if "max_tx_late_frac" in C:
        worst = 0.0
        for k, s in R["stat"].items():
            fr = s.get("frames", 0)
            if fr and "tx_late" in s:
                worst = max(worst, s["tx_late"] / fr)
        add(f"tx_late <= {100 * C['max_tx_late_frac']:.1f} % of frames", worst <= C["max_tx_late_frac"], f"worst {100 * worst:.2f} %")
    present = {k: v for k, v in R["ranging"].items() if v["ok"] or v["lines"]}
    real = {k: v for k, v in present.items() if v["bias_cm"] is not None}
    # Every link to an anchor that exists, including ones that never ranged.
    links_present = {k: v for k, v in present.items() if not k.split("-")[1].startswith("0x")}
    if "min_ds_frac" in C and links_present:
        w = min(links_present.items(), key=lambda kv: kv[1]["ok"] / max(kv[1]["lines"], 1))
        frac = w[1]["ok"] / max(w[1]["lines"], 1)
        add(f"every link ranges in >= {100 * C['min_ds_frac']:.0f} % of frames", frac >= C["min_ds_frac"],
            f"worst {w[0]} {100 * frac:.1f} %")
    if "max_range_bias_cm" in C and real:
        w = max(real.items(), key=lambda kv: abs(kv[1]["bias_cm"]))
        add(f"range bias within {C['max_range_bias_cm']} cm", abs(w[1]["bias_cm"]) <= C["max_range_bias_cm"],
            f"worst {w[0]} {w[1]['bias_cm']:+.1f} cm")
    if "max_range_sd_cm" in C and real:
        w = max(real.items(), key=lambda kv: kv[1]["sd_cm"])
        add(f"range SD <= {C['max_range_sd_cm']} cm", w[1]["sd_cm"] <= C["max_range_sd_cm"],
            f"worst {w[0]} {w[1]['sd_cm']:.1f} cm")
    td = {k: v for k, v in R["tag_data"].items() if v["expected"]}
    if "max_td_loss" in C:
        if td:
            w = max(td.items(), key=lambda kv: kv[1]["loss"])
            add(f"tag data loss <= {100 * C['max_td_loss']:.1f} % on every pair", w[1]["loss"] <= C["max_td_loss"],
                f"worst {w[0]} {100 * w[1]['loss']:.2f} % ({w[1]['expected'] - w[1]['got']} of {w[1]['expected']})")
        else:
            add("tag data received", False, "no $TD lines")
    if "td_bad_bytes" in C and td:
        b = sum(v["bad_bytes"] for v in td.values())
        add("no corrupted data bytes", b <= C["td_bad_bytes"], f"{b} bad bytes")
    if "max_state_latency_ms" in C and R["state_error"]:
        w = max(R["state_error"].items(), key=lambda kv: kv[1]["lat_max_ms"])
        add(f"state reaches the other tags within {C['max_state_latency_ms']} ms",
            w[1]["lat_max_ms"] <= C["max_state_latency_ms"], f"worst {w[0]} {w[1]['lat_max_ms']:.0f} ms")
    if "max_encode_err_cm" in C and R["state_error"]:
        w = max(R["state_error"].items(), key=lambda kv: kv[1]["enc_max_cm"])
        add(f"decoded state equals what was sent (<= {C['max_encode_err_cm']} cm)",
            w[1]["enc_max_cm"] <= C["max_encode_err_cm"], f"worst {w[0]} {w[1]['enc_max_cm']:.2f} cm")
    if "max_state_err_cm" in C:
        se = R["state_error"]
        if se:
            w = max(se.items(), key=lambda kv: kv[1]["max_cm"])
            add(f"shared state within {C['max_state_err_cm']} cm of truth", w[1]["max_cm"] <= C["max_state_err_cm"],
                f"worst {w[0]} max {w[1]['max_cm']:.1f} cm, mean {w[1]['mean_cm']:.1f} cm")
        else:
            add("shared state received", False, "none decoded")
    nb = {k: v for k, v in R["neighbours"].items() if v["checks"]}
    for key, lab in (("nb_recall", "recall"), ("nb_precision", "precision")):
        if key in C and nb:
            vals = [(k, v[lab]) for k, v in nb.items() if v[lab] is not None]
            if vals:
                w = min(vals, key=lambda kv: kv[1])
                add(f"neighbour list {lab} >= {100 * C[key]:.0f} %", w[1] >= C[key], f"worst {w[0]} {100 * w[1]:.2f} %")
    if "nb_join_s" in C or "nb_drop_s" in C:
        for kind, key in (("on", "nb_join_s"), ("off", "nb_drop_s")):
            if key not in C:
                continue
            ev = [e for e in R["nb_events"] if e["event"] == kind]
            if not ev:
                continue
            missing = [e for e in ev if e["latency_s"] is None]
            worst = max((e["latency_s"] for e in ev if e["latency_s"] is not None), default=None)
            okk = not missing and worst is not None and worst <= C[key]
            add(f"tag {'appears in' if kind == 'on' else 'drops from'} neighbour lists within {C[key]} s",
                okk, f"worst {worst:.2f} s over {len(ev)} events" + (f", {len(missing)} never" if missing else "")
                if worst is not None else f"{len(missing)} never")
    if "max_uart_drop" in C:
        d = max(R["uart_dropped"].values())
        add("no UART output dropped", d <= C["max_uart_drop"], f"max {d} bytes")
    return res


def fmt_report(R, res):
    o = []
    o.append(f"\n=== {R['scenario']}  (seed {R['seed']}, {R['duration_s']} s, scored after {R['warmup_s']} s)")
    m = R["medium"]
    o.append(f"air: {m['frames_tx']} frames, {m['rx_ok']} received, {m['rx_err']} RX errors "
             f"({m['collisions']} collisions), {m['tx_late']} late TX")
    rg = {k: v for k, v in R["ranging"].items() if v["bias_cm"] is not None}
    if rg:
        o.append("\nranging (per tag, over its anchors)   anchors   Hz min-max    ok%    DS%   bias cm      SD cm")
        by = {}
        for k, v in rg.items():
            by.setdefault(k.split("-")[0], []).append(v)
        for tag in sorted(by, key=lambda x: (len(x), x)):
            L = by[tag]
            hz = [v["hz"] for v in L]
            okp = 100 * sum(v["ok"] for v in L) / max(sum(v["lines"] for v in L), 1)
            ds = 100 * sum(v["ds_frac"] * v["ok"] for v in L) / max(sum(v["ok"] for v in L), 1)
            bi = [v["bias_cm"] for v in L]
            sd = [v["sd_cm"] for v in L]
            o.append(f"  {tag:<36} {len(L):5d}   {min(hz):5.2f}-{max(hz):5.2f}  {okp:6.1f} {ds:6.1f}  "
                     f"{min(bi):+5.1f}..{max(bi):+4.1f}  {min(sd):4.1f}..{max(sd):4.1f}")
    td = {k: v for k, v in R["tag_data"].items()}
    if td:
        names = sorted({k.split("->")[0] for k in td} | {k.split("->")[1] for k in td},
                       key=lambda x: (len(x), x))
        tot_e = sum(v["expected"] for v in td.values())
        tot_g = sum(v["got"] for v in td.values())
        o.append(f"\ntag data: {tot_g} of {tot_e} payloads delivered "
                 f"({100 * (1 - tot_g / tot_e) if tot_e else 0:.2f} % lost), "
                 f"{sum(v['bad_bytes'] for v in td.values())} bad bytes")
        o.append("  loss % (row = sender, column = receiver; only while both up and in range)")
        o.append("        " + "".join(f"{n:>7}" for n in names))
        for a_ in names:
            row = ""
            for b_ in names:
                v = td.get(f"{a_}->{b_}")
                row += "      -" if (v is None or v["loss"] is None) else f"{100 * v['loss']:7.1f}"
            o.append(f"  {a_:<6}" + row)
    if R["state_error"]:
        o.append("\nshared state (decoded own-state x,y)   n   latency med/max ms   encode err cm   "
                 "error vs truth at receipt cm (mean/max)")
        for k, v in R["state_error"].items():
            o.append(f"  {k:<30} {v['n']:6d}   {v['lat_med_ms']:6.0f} / {v['lat_max_ms']:5.0f}"
                     f"        {v['enc_max_cm']:6.2f}          {v['mean_cm']:6.1f} / {v['max_cm']:6.1f}")
    if R["neighbours"]:
        o.append("\nneighbours       checks  precision   recall   false+  missed")
        for k, v in R["neighbours"].items():
            p = "   -   " if v["precision"] is None else f"{100 * v['precision']:7.2f}"
            r = "   -   " if v["recall"] is None else f"{100 * v['recall']:7.2f}"
            o.append(f"  {k:<14} {v['checks']:6d}   {p}   {r}  {v['fp']:6d} {v['fn']:6d}")
    if R["nb_events"]:
        o.append("\nneighbour events")
        for e in R["nb_events"]:
            lat = "never" if e["latency_s"] is None else f"{e['latency_s']:.2f} s"
            o.append(f"  t={e['t']:6.1f}  {e['tag']} {e['event']:<3} -> seen by {e['observer']} after {lat}")
    st = R["stat"]
    if st:
        o.append("\nboard counters   frames  tx_late  rx_err  desync  hash_mm  td_tx  td_rx  uart_drop")
        for k in sorted(st):
            s = st[k]
            o.append(f"  {k:<14} {s.get('frames', 0):6} {s.get('tx_late', 0):7} {s.get('rx_errors', 0):7} "
                     f"{s.get('desync', 0):7} {s.get('hash_mismatch', 0):8} {s.get('td_tx', 0):6} "
                     f"{s.get('td_rx', 0):6} {R['uart_dropped'].get(k, 0):9}")
    if any(R["corrupt_lines"].values()):
        o.append(f"\ncorrupt UART lines (checksum): {R['corrupt_lines']}")
    if res:
        o.append("\nchecks")
        for name, ok, det in res:
            o.append(f"  [{'PASS' if ok else 'FAIL'}] {name}: {det}")
    return "\n".join(o)


def report(run, sc=None):
    R = analyse(run, sc)
    C = (sc or {}).get("checks") or json.load(open(os.path.join(run, "scenario.json"))).get("checks", {})
    res = checks(R, C)
    txt = fmt_report(R, res)
    print(txt)
    with open(os.path.join(run, "report.txt"), "w") as f:
        f.write(txt + "\n")
    with open(os.path.join(run, "report.json"), "w") as f:
        json.dump({"result": R, "checks": [{"name": n, "pass": p, "detail": d} for n, p, d in res]},
                  f, indent=1, default=str)
    return 0 if all(p for _, p, _ in res) else 1


if __name__ == "__main__":
    sys.exit(report(sys.argv[1]))
