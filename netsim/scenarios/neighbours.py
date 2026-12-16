"""Does every tag know who is in the system? Tags come, go and drift away:

  T2  switched off at 15 s, back on at 25 s
  T3  brown-out: power lost for 50 ms at 20 s (reboots from flash)
  T4  sails away at 12 s to 150 m (out of everyone's range), back by 34 s
  T5  powered off after provisioning, first appears at 18 s
  T6  stays put (control)

Checks that each tag's $NB list matches who really is up and in range, how
fast a tag appears after it starts, how fast it drops after it stops, and
that data still flows between whoever can hear each other."""
import fleet as F


def build(data_len=64, duration_s=45, n_anchors=4):
    NT, NA = 10, 9
    nodes, hosts, log = [], [], {}
    anchors = F.anchors_ring(n_anchors, 0, 0, 12.0, 3.0)
    for s, p in enumerate(anchors):
        nodes.append({"name": f"A{s+1}", "role": "RESP", "index": s, "pos": p})
    base = [[-3, -2, 1], [-1, 2, 1], [1, -2, 1], [3, 2, 1], [0, 0, 1], [2, 0, 1]]
    power = {"T2": [(0.0, 15.0), (25.0, None)],
             "T3": [(0.0, 20.0), (20.05, None)],
             "T5": [(0.0, 4.0), (18.0, None)]}
    for i, p in enumerate(base):
        name = f"T{i+1}"
        spec = {"name": name, "role": "INIT", "index": i, "pos": p}
        if name == "T4":
            spec["pos"] = {"kind": "track", "points": [[0, *p], [12, *p], [22, 150, 2, 1],
                                                        [24, 150, 2, 1], [34, *p]]}
        if name in power:
            spec["power"] = power[name]
        nodes.append(spec)
    for k, n in enumerate(nodes):
        hosts.append(F.provision(n["name"], n["role"], n["index"], NT, NA, data_len, True,
                                 start_at=3.0 + 0.11 * k, log=log))
    for n in nodes:
        hosts.append(F.stat_at(n["name"], duration_s - 0.3))
    return {"name": f"neighbours-d{data_len}", "duration_s": duration_s, "seed": 2,
            "nodes": nodes, "hosts": hosts, "provision_log": log, "warmup_s": 6.0,
            "data_test": True, "nb_grace_s": 1.6,
            "checks": {"hash_agree": True, "nb_recall": 0.98, "nb_precision": 0.98,
                       "nb_join_s": 3.0, "nb_drop_s": 1.6, "max_td_loss": 0.03,
                       "td_bad_bytes": 0}}
