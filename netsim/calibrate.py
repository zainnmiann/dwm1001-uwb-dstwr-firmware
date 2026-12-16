#!/usr/bin/env python3
"""Check the simulator's timing against the hardware measurements it was
calibrated to (10x9 config, 1 tag + 1 anchor, 2026-09-28 / $MEASURE):

    resp_pitch_us   hardware: Final late (SS-TWR fallback)
        615               87 %
        640               0.2 %
    responder Poll->Response arm cost: 313-320 us

    ./calibrate.py            sweep and compare
"""
import os
import statistics as st
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import uwbsim as U  # noqa: E402

HW = {615: 87.0, 640: 0.2}


def run(pitch, dur=30.0):
    sc = U.load_scenario(os.path.join(HERE, "scenarios", "bench.py"),
                         {"n_tags": 1, "data_len": 0, "pitch": pitch, "duration_s": dur})
    out = os.path.join(HERE, "runs", f"calibrate-{pitch}")
    os.makedirs(out, exist_ok=True)
    sim = U.Sim(sc, out, quiet=True)
    for h in sc["hosts"]:
        sim.add_host(h)
    sim.run(dur)
    fin = sim.tx_slack.get(("T1", 0x31), [])[5:]
    resp = sim.tx_slack.get(("A1", 0x21), [])[5:]
    late = 100.0 * sum(1 for x in fin if x < 0) / max(len(fin), 1)
    # $MEASURE's proc_resp: Poll RMARKER -> Response armed, plus its own time read
    proc = 600 - sim.costs["tx_dx_margin"] - st.mean(resp) + sim.costs["time"] + sim.costs["call"]
    return late, proc, len(fin)


def main():
    print("pitch us   Final late (sim)   hardware     responder arm cost (sim; hw 313-320 us)")
    for p in (600, 615, 622, 628, 640, 660, 700):
        late, proc, n = run(p)
        hw = f"{HW[p]:5.1f} %" if p in HW else "    -  "
        print(f"  {p:4d}       {late:6.1f} %  ({n:3d})    {hw}      {proc:5.0f} us")


if __name__ == "__main__":
    main()
