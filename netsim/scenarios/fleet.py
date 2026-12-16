"""The full deployment: 10 tags x 9 anchors, every tag sharing data_len bytes
(numbered test pattern) with every other tag, plus the neighbour list.

Two ships of 5 tags each move slowly inside a ring of 9 anchors (30 m across),
boards power up one by one in random order like a real start-up."""
import random

import fleet as F


def build(data_len=110, n_tags=10, n_anchors=9, duration_s=40, speed=0.5, seed=1, old_tags=0):
    """old_tags: that many tags left at data_len 0 (a half-done upgrade)."""
    rnd = random.Random(seed)
    nodes, hosts, log = [], [], {}
    anchors = F.anchors_ring(n_anchors, 0.0, 0.0, 15.0, 3.0)
    for s, p in enumerate(anchors):
        nodes.append({"name": f"A{s+1}", "role": "RESP", "index": s, "pos": p})
    for i in range(n_tags):
        ship = i % 2
        # each ship: a circle of radius 6 m, tags spread ~1 m apart on deck
        off = (i // 2) * 1.0
        nodes.append({"name": f"T{i+1}", "role": "INIT", "index": i,
                      "pos": {"kind": "circle", "center": [(-4 if ship == 0 else 4) + off * 0.3, 0.0, 1.2],
                              "radius": 6.0, "period": 2 * 3.1416 * 6.0 / max(speed, 1e-3),
                              "phase": 3.1416 * ship + 0.17 * (i // 2)}})
    order = list(range(len(nodes)))
    rnd.shuffle(order)
    for k, j in enumerate(order):
        n = nodes[j]
        dl = 0 if (n["role"] == "INIT" and n["index"] >= n_tags - old_tags) else data_len
        hosts.append(F.provision(n["name"], n["role"], n["index"], n_tags, n_anchors, dl,
                                 True, start_at=3.0 + 0.25 * k, log=log))
    for n in nodes:
        hosts.append(F.stat_at(n["name"], duration_s - 0.3))
    checks = {"hash_agree": True, "max_tx_late_frac": 0.01, "min_ds_frac": 0.97,
              "max_td_loss": 0.03, "td_bad_bytes": 0, "nb_recall": 0.99,
              "nb_precision": 0.99, "max_range_bias_cm": 3.0, "max_range_sd_cm": 4.0,
              "max_uart_drop": 0}
    if data_len == 0:
        # Feature off must be the deployed fleet exactly: hash 0x5576, 13 814 us.
        del checks["max_td_loss"], checks["td_bad_bytes"]
        checks["expect_hash"] = "0x5576"
        checks["expect_frame_us"] = 13814
    return {"name": f"fleet-{n_tags}x{n_anchors}-d{data_len}" + (f"-old{old_tags}" if old_tags else ""), "duration_s": duration_s,
            "seed": seed, "nodes": nodes, "hosts": hosts, "provision_log": log,
            "warmup_s": 10.0, "data_test": True,
            "checks": checks}
