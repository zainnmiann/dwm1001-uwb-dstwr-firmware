#!/usr/bin/env python3
"""Turn a finished run into a self-contained page you can watch.

    ./view.py runs/<run>            writes runs/<run>/view.html and opens it
    ./view.py runs/<run> --no-open

Everything shown comes from the run's files: positions and power from
truth.jsonl, and what each board *said* on its UART (ranges, $TD receptions,
$NB neighbour lists, decoded ship states) from <node>.log.
"""
import json
import math
import os
import struct
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import analyze as A  # noqa: E402

DT = 0.1


def build(run):
    meta, truth, logs, bad = A.load(run)
    sc = json.load(open(os.path.join(run, "scenario.json")))
    dur = meta["duration_s"]
    nb = int(round(dur / DT)) + 1
    names = list(truth.rec[0]["nodes"].keys())
    roles = {}
    for n in sc.get("nodes", []):
        roles[n["name"]] = "OBJ" if n.get("virtual") else n.get("role", "INIT")
    for n in names:
        roles.setdefault(n, meta["nodes"].get(n, {}).get("role", "OBJ"))
    id2name = {v["node_id"]: k for k, v in meta["nodes"].items() if v.get("node_id") is not None}
    tags = [n for n in names if roles[n] == "INIT"]
    anchors = [n for n in names if roles[n] == "RESP"]

    def nm(h):
        try:
            return id2name.get(int(h, 16), h)
        except ValueError:
            return h

    P = {n: [] for n in names}
    ALIVE = {n: [] for n in names}
    LINKS = []
    for r in truth.rec:
        for n in names:
            nd = r["nodes"][n]
            P[n].append([round(nd["p"][0], 2), round(nd["p"][1], 2)])
            ALIVE[n].append(1 if nd["alive"] else 0)
        LINKS.append([[names.index(a), names.index(b)] for a, b in r["links"]
                      if roles[a] == "INIT" and roles[b] == "INIT"])

    def b(t):
        return max(0, min(nb - 1, int(t / DT)))

    rng = {t: [[] for _ in range(nb)] for t in tags}      # anchors ranged in bin
    err = {t: [None] * nb for t in tags}                   # mean |err| cm in bin
    td = {t: [[] for _ in range(nb)] for t in tags}        # sources heard in bin
    nbr = {t: [None] * nb for t in tags}                   # neighbour list (latest)
    seen = {t: [None] * nb for t in tags}                  # decoded ships/objects
    sent = {t: [0] * nb for t in tags}
    test = sc.get("data_test", True)
    for t in tags:
        errs = [[] for _ in range(nb)]
        believed = {}
        for tt, f in logs[t]:
            i = b(tt)
            if f[0] == "RNG" and len(f) >= 12:
                fl = int(f[10], 16)
                if fl & 0x04:
                    continue
                a = nm(f[4])
                if a in names:
                    rng[t][i].append(names.index(a))
                    d = math.dist(truth.pos(t, tt), truth.pos(a, tt))
                    errs[i].append(abs(int(f[6]) / 1000.0 - d) * 100)
            elif f[0] == "TD" and len(f) >= 7:
                s = nm(f[2])
                if s in names and names.index(s) not in td[t][i]:
                    td[t][i].append(names.index(s))
                if not test:
                    d = bytes.fromhex(f[5])
                    if len(d) >= 12:
                        _, _, x, y, h, _, _ = struct.unpack("<BBhhHhh", d[:12])
                        objs = []
                        if len(d) >= 13:
                            for k in range(d[12]):
                                o = d[13 + 10 * k: 23 + 10 * k]
                                if len(o) == 10:
                                    oid, _, ox, oy, _, _ = struct.unpack("<BBhhhh", o)
                                    objs.append([oid, ox / 100, oy / 100])
                        believed[s] = [x / 100, y / 100, h / 100, objs]
                seen[t][i] = {k: v for k, v in believed.items()}
        # carry latest NB/believed forward bin by bin
        cur_nb, cur_seen = None, None
        nb_lines = [(tt, f) for tt, f in logs[t] if f[0] == "NB"]
        j = 0
        for i in range(nb):
            while j < len(nb_lines) and nb_lines[j][0] < (i + 1) * DT:
                f = nb_lines[j][1]
                cur_nb = [names.index(nm(e.split(":")[1])) for e in f[4:]
                          if nm(e.split(":")[1]) in names]
                j += 1
            if not ALIVE[t][min(i, len(ALIVE[t]) - 1)]:
                cur_nb = None
            nbr[t][i] = cur_nb
            if seen[t][i] is not None:
                cur_seen = seen[t][i]
            seen[t][i] = cur_seen
            if errs[i]:
                err[t][i] = round(sum(errs[i]) / len(errs[i]), 1)
        with open(os.path.join(run, t + ".log")) as fh:
            for line in fh:
                tt, _, txt = line.partition("\t")
                if txt.startswith(">> $DATA"):
                    sent[t][b(float(tt))] += 1

    events = []
    ep = os.path.join(run, "events.log")
    if os.path.exists(ep):
        for line in open(ep):
            p = line.rstrip("\n").split("\t")
            if len(p) >= 3 and p[2] in ("power", "boot"):
                events.append([float(p[0]), p[1], p[2], p[3] if len(p) > 3 else ""])

    rep = ""
    rp = os.path.join(run, "report.txt")
    if os.path.exists(rp):
        rep = open(rp).read()

    return {"scenario": meta["scenario"], "seed": meta["seed"], "dur": dur, "dt": DT,
            "names": names, "roles": [roles[n] for n in names], "tags": tags,
            "anchors": anchors, "P": P, "alive": ALIVE, "links": LINKS,
            "rng": rng, "err": err, "td": td, "nb": nbr, "seen": seen, "sent": sent,
            "events": events, "report": rep, "data_test": test}


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    if not args:
        sys.exit(__doc__)
    run = args[0].rstrip("/")
    data = build(run)
    tpl = open(os.path.join(HERE, "view_template.html")).read()
    out = os.path.join(run, "view.html")
    with open(out, "w") as f:
        f.write(tpl.replace("/*__DATA__*/null", json.dumps(data, separators=(",", ":"))))
    print(out)
    if "--no-open" not in sys.argv:
        subprocess.run(["open", out])


if __name__ == "__main__":
    main()
