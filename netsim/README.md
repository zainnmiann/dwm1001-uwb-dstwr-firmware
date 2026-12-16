# Network simulator

Runs the **real firmware** (`../src`, compiled for the Mac, unmodified) as one
process per board. A discrete-event simulator stands in for everything the
firmware touches: the DW1000 radio, the UART and the flash page. Use it to test
the TDMA DS-TWR network, tag-to-tag data and the neighbour list before flashing
anything.

`../sim` is the older simulator (slot schedule and `sim/loop` role-loop
harness); it still builds and passes. This one adds the serial console,
flash, provisioning, moving boats, a radio channel and per-board UARTs.

```
make                                  # build/node: the firmware for the host
./run_suite.py                        # every scenario, PASS/FAIL each (~2.5 min)
./uwbsim.py scenarios/fleet.py        # one scenario, with its report
./uwbsim.py scenarios/pool.py --set n_tags=5 --set baud=115200 --seed 7
./analyze.py runs/<run>               # re-score a finished run
./calibrate.py                        # compare simulated timing with the hardware
./view.py runs/<run>                  # watch a finished run in the browser (view.html)
```

`view.py` draws the true positions and, over them, what each board printed:
ranges to anchors, `$TD` receptions from other tags, its `$NB` neighbour list
(dashed red = a tag in range that is missing from the list) and, for the ships
scenario, where the selected tag has been told the other ships and objects are.
Append `#t=17&pause` to the page URL to open at a given time.

Use `/usr/bin/python3`. Only the standard library is needed.

## What is simulated

| Part | Model |
|---|---|
| Time | One global clock in DW1000 time units (15.65 ps). Each node sees it through its own crystal: a ppm offset, a slow sinusoidal drift and a random phase, so the 40-bit counters wrap at different moments. |
| CPU / SPI | Each driver call costs its SPI transactions × 17 µs, plus 1 µs per byte, plus CPU time. Every call gets 3 µs of jitter. |
| PHY | Preamble, SFD, PHR and Reed-Solomon payload air time, taken from the DW1000 manual independently of `timing.c`. Delayed TX places the RMARKER at DX_TIME; the command is refused (HPDWARN) if it finishes less than 92 µs before DX_TIME. A late-armed frame goes out with a shortened preamble. Delayed RX, frame-wait timeouts, frame filtering and half-duplex are modelled. |
| Channel | Propagation delay from the node positions (fixed, waypoint tracks or circles). Log-distance path loss with per-frame fading; frame errors follow a logistic curve around −94 dBm. Optional per-link NLOS (bias plus extra spread, first-path drop), blocked links, collisions with a 6 dB capture threshold, and 2.8 cm noise on each RX timestamp. |
| UART | The 4 KB TX ring draining at the configured baud. Overflow drops bytes and corrupts lines, as on the board. |
| Host | Scripted per board: `fleet.provision()` sends the same `$SET`s in the same order as `provision.py` plus `tag_data.py setup`. `fleet.data_feeder()` acts as the ship computer, sending `$DATA` packed with `tag_data.pack_payload()`. Power cycles and brown-outs restart the board process; flash survives. |

The run is deterministic for a given `--seed`. `--cpu-scale` adds the node's
real host CPU time and so gives up determinism.

## Calibration

`calibrate.py` reproduces the hardware measurements the cost model was fitted to:

| | Simulator | Hardware |
|---|---|---|
| resp_pitch 615 µs: Final late | 80 % | 87 % |
| resp_pitch 640 µs: Final late | 0.5 % | 0.2 % |
| Responder Poll→Response arm cost | 316 µs | 313–320 µs |

These two fits are the only places the simulator was tuned to the hardware:

- The SPI transaction cost (17 µs) was fitted to the responder's arm cost.
- The HPDWARN margin (92 µs) was fitted to the Final cliff.

## Scenarios (`scenarios/`)

| Scenario | What it checks |
|---|---|
| `bench.py` | The planned bench test: 2 tags and 1 anchor, 110 B test pattern. |
| `fleet.py` | 10 × 9, 110 B shared with every tag. With `--set data_len=0` it must reproduce the deployed fleet exactly (hash 0x5576, 13,814 µs). With `--set old_tags=3` it models a half-done upgrade. |
| `neighbours.py` | Tags switched off and on, a 50 ms brown-out, one tag sailing out of range and back, one starting late. |
| `ships.py` | Real use: ship computers feed own state plus 4 objects at 10 Hz. Scores latency and staleness against the truth. |
| `pool.py` | The surveyed anchors (`host/uwb_anchors.json`), boats doing figure-of-eights, ±10 ppm crystals, fading, 1 % loss. Optional NLOS (`--set nlos='["T1-A6"]'`), `n_tags`, `baud`. |

Each run writes `runs/<name>-s<seed>/` containing:

- `<board>.log`: the timestamped UART lines, with host commands marked `>>`.
- `<board>.uart`: the raw bytes.
- `truth.jsonl`: positions, power state and link quality every 100 ms.
- `events.log`: boots, resets and flash writes.
- `report.txt` / `report.json`.

## What the report scores

- **Ranging:** per tag–anchor link, the update rate, the share of frames that produced a range, the DS-TWR share, and bias and SD against the true distance.
- **Tag data:** loss per sender→receiver pair, counted only while both were up and clearly in range; corrupted bytes; for `$DATA`, the latency and how far the received position is from the sender's true position.
- **Neighbours:** every `$NB` list against who was really up and in range, scored only where the truth was steady over the ~1 s hold. It also measures how long a tag takes to appear and to drop out.
- **Health:** hash agreement, tx_late, UART drops, and lines that are corrupt or merged by a drop.

## Limits

- **The cost model is a fit, not a measurement.** The fit reproduces both measurements above, but each call's real breakdown on the board is not known.
- **The channel has no multipath.** It has no CIR and no NLOS beyond the per-link bias model, so range accuracy here is the noise floor, not the ship or pool error.
- **The analyser reads CSV only.** BIN output is generated correctly by the firmware but is not scored.
