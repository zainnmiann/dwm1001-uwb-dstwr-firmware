"""The real use: each ship's computer feeds its tag the ship's own state plus
the objects it has detected (tag_data.pack_payload: 12 B own state + 1 + 10 B
per object), and every other tag receives it.

Two ships (T1, T2) cross paths at 2 m/s; two buoys with tags (T3, T4) hold
station; four floating objects drift. Ship computers send at feed_hz. Scored:
latency from $DATA to the other tags' $TD, that the decoded state equals what
was sent, and how far the received position is from where the ship really is
by the time it arrives."""
import fleet as F


def build(data_len=64, feed_hz=10.0, n_objects=4, duration_s=40, speed=2.0):
    NT, NA = 10, 9
    nodes, hosts, log = [], [], {}
    for s, p in enumerate(F.anchors_ring(6, 0, 0, 20.0, 3.0)):
        nodes.append({"name": f"A{s+1}", "role": "RESP", "index": s, "pos": p})
    L = 30.0
    T = L / speed
    nodes.append({"name": "T1", "role": "INIT", "index": 0,
                  "pos": {"kind": "track", "points": [[0, -15, -3, 1.5], [8, -15, -3, 1.5],
                                                      [8 + T, 15, -3, 1.5], [8 + 2 * T, -15, -3, 1.5]]}})
    nodes.append({"name": "T2", "role": "INIT", "index": 1,
                  "pos": {"kind": "track", "points": [[0, 15, 3, 1.5], [8, 15, 3, 1.5],
                                                      [8 + T, -15, 3, 1.5], [8 + 2 * T, 15, 3, 1.5]]}})
    nodes.append({"name": "T3", "role": "INIT", "index": 2, "pos": [0, 12, 0.5]})
    nodes.append({"name": "T4", "role": "INIT", "index": 3, "pos": [0, -12, 0.5]})
    objs = []
    for k in range(n_objects):
        name = f"O{k+1}"
        nodes.append({"name": name, "role": "OBJ", "virtual": True,
                      "pos": {"kind": "circle", "center": [-8 + 5 * k, 0, 0], "radius": 2.0,
                              "period": 60.0 + 10 * k}})
        objs.append(name)
    for k, n in enumerate([n for n in nodes if not n.get("virtual")]):
        hosts.append(F.provision(n["name"], n["role"], n["index"], NT, NA, data_len, False,
                                 start_at=3.0 + 0.13 * k, log=log))
    for i, tag in enumerate(["T1", "T2", "T3", "T4"]):
        hosts.append(F.data_feeder(tag, i + 1, feed_hz, 6.0, duration_s,
                                   objects=objs if tag in ("T1", "T2") else []))
    for n in nodes:
        if not n.get("virtual"):
            hosts.append(F.stat_at(n["name"], duration_s - 0.3))
    return {"name": f"ships-d{data_len}-{feed_hz:g}hz", "duration_s": duration_s, "seed": 3,
            "nodes": nodes, "hosts": hosts, "provision_log": log, "warmup_s": 8.0,
            "data_test": False,
            "checks": {"hash_agree": True, "max_tx_late_frac": 0.01, "max_encode_err_cm": 0.71,
                       "max_state_latency_ms": 400, "nb_recall": 0.99, "nb_precision": 0.99}}
