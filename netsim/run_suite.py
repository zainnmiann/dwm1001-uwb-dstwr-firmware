#!/usr/bin/env python3
"""Run every scenario (in parallel) and print one PASS/FAIL line each.

    ./run_suite.py                 the standard suite
    ./run_suite.py --quick         shorter runs
"""
import argparse
import json
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))

SUITE = [
    # (label, scenario, --set overrides, expect pass)
    ("bench: 2 tags, 1 anchor, 110 B test data", "bench.py", [], True),
    ("fleet: 10 x 9, 110 B to every tag", "fleet.py", [], True),
    ("fleet: 10 x 9, no data (old protocol hash)", "fleet.py", ["data_len=0"], True),
    ("neighbours: tags off/on, brown-out, sail away", "neighbours.py", [], True),
    ("ships: real state + 4 objects at 10 Hz", "ships.py", [], True),
    ("pool: real anchors, harsh channel, 110 B", "pool.py", [], True),
    ("pool: only 5 of 10 tags deployed", "pool.py", ["n_tags=5"], True),
    ("pool: 115200 baud CSV (expected to FAIL: UART overflow)", "pool.py", ["baud=115200"], False),
    ("half-done upgrade: 3 tags left at data_len 0 (expected to FAIL)", "fleet.py", ["old_tags=3"], False),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true", help="20 s runs")
    ap.add_argument("-j", type=int, default=4, help="runs in parallel")
    a = ap.parse_args()
    procs, results = [], {}
    t0 = time.time()
    queue = list(enumerate(SUITE))
    while queue or procs:
        while queue and len(procs) < a.j:
            i, (lab, sc, sets, _) = queue.pop(0)
            out = os.path.join(HERE, "runs", f"suite-{i}")
            cmd = [sys.executable, os.path.join(HERE, "uwbsim.py"), os.path.join(HERE, "scenarios", sc),
                   "-q", "--out", out] + sum((["--set", s] for s in sets), [])
            if a.quick:
                cmd += ["--duration", "20"]
            procs.append((i, out, subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)))
        for p in list(procs):
            i, out, pr = p
            if pr.poll() is not None:
                procs.remove(p)
                err = pr.stderr.read().decode()[-400:]
                try:
                    rep = json.load(open(os.path.join(out, "report.json")))
                    fails = [c for c in rep["checks"] if not c["pass"]]
                except (OSError, ValueError):
                    fails = [{"name": "crashed", "detail": err}]
                results[i] = (fails, out)
        time.sleep(0.2)
    allok = True
    print(f"\n{'scenario':<58} result   (runs/suite-N/report.txt)")
    for i, (lab, sc, sets, expect) in enumerate(SUITE):
        fails, out = results[i]
        passed = not fails
        ok = passed == expect
        allok &= ok
        tag = ("PASS" if passed else "FAIL") + ("" if ok else "  <-- UNEXPECTED")
        print(f"  {i}. {lab:<54} {tag}")
        if not passed:
            for c in fails[:4]:
                print(f"       - {c['name']}: {c['detail'][:90]}")
    print(f"\n{len(SUITE)} scenarios in {time.time() - t0:.0f} s; "
          f"{'all as expected' if allok else 'SOMETHING UNEXPECTED'}")
    sys.exit(0 if allok else 1)


if __name__ == "__main__":
    main()
