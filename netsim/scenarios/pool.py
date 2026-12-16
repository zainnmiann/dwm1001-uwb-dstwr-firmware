"""The real site: the 9 anchors at their surveyed positions (host/uwb_anchors.json),
boats with tags moving in the pool, in a harsher channel than the bench:

  * crystals spread +-10 ppm with drift, 2.5 dB per-frame fading, 1 % random loss
  * NLOS on chosen tag-anchor links (default: none; e.g. --set nlos='["T1-A6","T2-A9"]')
  * uart_baud and out_format as deployed (115200 drops CSV at full load: try it)
  * n_tags below 10 leaves frames empty, as when only T1-T5 were deployed

Two boats of n_tags/2 tags each sail figure-of-eight laps across the pool."""
import json
import math
import os

import fleet as F

HERE = os.path.dirname(os.path.abspath(__file__))


def build(data_len=110, n_tags=10, duration_s=40, baud=460800, nlos=(), speed=1.5,
          ppm=10.0, fade_db=2.5, loss=0.01, seed=4):
    anchors = json.load(open(os.path.join(HERE, "..", "..", "host", "uwb_anchors.json")))
    nodes, hosts, log = [], [], {}
    for s in range(9):
        nodes.append({"name": f"A{s+1}", "role": "RESP", "index": s, "pos": anchors[str(s + 1)]})
    cx, cy = 16.5, 14.4
    for i in range(n_tags):
        boat = i % 2
        k = i // 2
        per = 2 * math.pi * 8.0 / speed
        pts = []
        for j in range(41):
            t = j * per / 40
            a = 2 * math.pi * j / 40 + math.pi * boat
            # figure-of-eight, 16 m x 8 m; tags 0.8 m apart along the boat
            x = cx + 8.0 * math.sin(a) + 0.8 * k * math.cos(a)
            y = cy + 4.0 * math.sin(2 * a)
            pts.append([4.0 + t, x, y, 1.0])
        nodes.append({"name": f"T{i+1}", "role": "INIT", "index": i,
                      "pos": {"kind": "track", "points": [[0.0] + pts[0][1:]] + pts}})
    links = {}
    for l in nlos:
        links[l] = {"nlos": True, "nlos_db": 8.0, "bias_m": 0.35, "bias_sigma_m": 0.15}
    for k, n in enumerate(nodes):
        hosts.append(F.provision(n["name"], n["role"], n["index"], 10, 9, data_len, True,
                                 local={"uart_baud": baud}, start_at=3.0 + 0.09 * k, log=log))
        hosts.append(F.stat_at(n["name"], duration_s - 0.3))
    return {"name": f"pool-{n_tags}t-d{data_len}-{baud}", "duration_s": duration_s, "seed": seed,
            "nodes": nodes, "hosts": hosts, "provision_log": log, "warmup_s": 8.0,
            "data_test": True, "uart_baud": baud,
            "medium": {"ppm_max": ppm, "drift_ppm": 0.5, "fade_db": fade_db, "base_loss": loss,
                       "links": links},
            "checks": {"hash_agree": True, "max_tx_late_frac": 0.01, "min_ds_frac": 0.93,
                       "max_td_loss": 0.05, "td_bad_bytes": 0, "nb_recall": 0.99,
                       "nb_precision": 0.99, "max_range_bias_cm": 3.0, "max_range_sd_cm": 4.0,
                       "max_uart_drop": 0}}
