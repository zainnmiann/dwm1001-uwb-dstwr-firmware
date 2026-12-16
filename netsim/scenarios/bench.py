"""The planned bench test: 2 tags and 1 anchor on a table, tag data in test
mode (numbered pattern), as it would be run with tag_data.py on hardware."""
import fleet as F


def build(data_len=110, n_tags=2, n_anchors=1, duration_s=20, net_tags=None, net_anchors=None,
          pitch=None):
    NT = net_tags or 10          # network size configured (slots), may exceed present
    NA = net_anchors or 9
    nodes, hosts, log = [], [], {}
    timing = {"resp_pitch_us": pitch} if pitch else None
    for i in range(n_tags):
        nodes.append({"name": f"T{i+1}", "role": "INIT", "index": i, "pos": [1.0 * i, 0.0, 1.0]})
        hosts.append(F.provision(f"T{i+1}", "INIT", i, NT, NA, data_len, True,
                                 timing=timing, start_at=3.0 + 0.37 * i, log=log))
    for s in range(n_anchors):
        nodes.append({"name": f"A{s+1}", "role": "RESP", "index": s,
                      "pos": [0.5 + s, 2.855, 1.0]})
        hosts.append(F.provision(f"A{s+1}", "RESP", s, NT, NA, data_len, False,
                                 timing=timing, start_at=2.9, log=log))
    for n in nodes:
        hosts.append(F.stat_at(n["name"], duration_s - 0.3))
    return {"name": f"bench-{n_tags}t{n_anchors}a-d{data_len}", "duration_s": duration_s,
            "seed": 1, "nodes": nodes, "hosts": hosts, "provision_log": log,
            "warmup_s": 5.0, "data_test": True,
            "checks": {"hash_agree": True, "max_tx_late_frac": 0.01, "min_ds_frac": 0.98,
                       "max_td_loss": 0.02, "td_bad_bytes": 0, "nb_recall": 0.99,
                       "nb_precision": 0.99, "max_range_bias_cm": 3.0, "max_range_sd_cm": 4.0}}
