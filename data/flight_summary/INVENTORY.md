# Inventory: what this summary was built from

Source: the team's flight-test `results/` folder (about 4,500 files, 3.6 GB), read on 18 Dec 2026 after that
day's flights had been added. Only small derived files are here. No raw log, Vicon session or ToF capture is
copied, except the four downsampled holdout traces.

| File | Contents |
|---|---|
| `per_flight.csv` | One row per flight: 151 flights from 7 Nov to 18 Dec (53 of them on 18 Dec, 29 on 17 Dec) |
| `log_map.csv` | One row per unique PX4 log (80): log number → board ID → drone, date, run, target, method, how it was matched |
| `trends.md` | Per-drone, per-day and per-method medians and spreads, findings, and the flights that look mislabelled or odd |
| `holdout/` | 4 Vicon traces at 10 Hz (8–56 kB each) plus `index.csv`. These flights are left out of every figure in `trends.md` |

## What was read

| Source in `results/` | Used for |
|---|---|
| `**/*.ulg`: 83 files, 80 unique (md5) | `sys_uuid` (board ID), board, `SENS_FLOW_SCALE`, `EKF2_EV_CTRL`, `MAV_SYS_ID`, armed spans, `vehicle_local_position` (10 Hz). All 80 parsed. |
| Run folders with `telemetry.csv` (`experiments/`, `localisation_tests_20261217-18/results/experiments/`, `dataset/…/runs/*/experiment/`, `map_merging/*`) | Phases, armed time, EKF pose and velocity, PX4 boot time, drone ID; `run.json` (mode, target, build), `summary.json` (outcome, per-sensor ToF frame counts), `events.jsonl` |
| `tof.csv` (54 runs, 7 Nov – 15 Dec) | ToF zone noise and invalid-zone share |
| `**/scans.npz` + `records.csv` of the onboard localisation logs (81, `localisation/`, `localisation_tests_20261217-18/results/localisation/`) | ToF column noise and no-return share for 8, 17 and 18 Dec (those runs did not record `tof.csv`) |
| `**/vicon.csv` + `meta.json`: 25 unique sessions with data (10, 15, 17, 18 Dec) | Hover drift, flow scale error and cruise speed on the Vicon flights |
| `map_merging/safmc_drone2_map_merging/safmc_drone2_map_merging.zip` | Read without unpacking into `results/`. Holds four 15 Dec drone 6 runs, 3 Vicon sessions and the 15 Dec handoff run sheet that exist nowhere else. |
| Run sheets and notes: `drone8-flight-trials-2026-11-07.docx`, `localisation_tests_20261217-18/results/localisation/{flight_notes_20261217.csv, map_accuracy_20261217.csv, excluded_runs_20261217.txt, pairs_20261218.json}`, `localisation_tests_20261217-18/docs/*.md`, `…/results/export/README_localisation_tests.md`, `dataset/…/runs_index.csv` + `README.md` + `start_pose.json`, `localisation/runs.csv`, the zip's `handoff_20261215/README.md`, `localisation_tests_20261217-18/config/px4_expected.json` | `notes` column, targets, blocks, log numbers written on the sheets, expected per-drone parameters, Vicon object ↔ drone |

To decode raw packets, the decoder (`experiment_protocol.decode_native`) and the phase codes come from the team's
`urex-nanoslam/laptop` code. Nothing from that repository is copied here.

## How flights, logs, drones and Vicon were joined

- **Flight** = a run folder whose telemetry shows PX4 armed, or a PX4 log with an armed span longer than 5 s and no run
  folder. Copies of the same run (`map_merging/*`, the dataset, the zip) are merged by their telemetry timestamps.
- **PX4 log → run:** by content, not by file name. QGC names most logs `UnknownDate`, and drone 8's
  numbering restarted (`log_1` occurs on 7 Nov and on 10 Dec). Each run's PX4 boot time and EKF x/y are compared with
  each log's `vehicle_local_position`. A log is accepted when the rms is under 0.15 m, the armed span covers at least
  80 % of the run, and the lengths agree. Each log goes to one run only, best match first. 73 logs matched this way
  (median rms 0.000 m). All log numbers written on the run sheets or kept in a run's folder agree with this.
  2 logs are attached by folder only (truncated or no position data), and 5 are flights with no run folder.
- **Drone** = the hardware: `sys_uuid` of the PX4 log, labelled by the majority run label on that board
  (`…0041003f` → 6 in 56/57 runs, `…003e0034` → 8 in 18/18). With no log, the drone comes from a confident Vicon object
  match (`safmc_drone2` = 6, `safmc_drone1` = 8, per the export README), and otherwise from the run's own drone ID.
  `run_drone_id` keeps what the run said.
- **Vicon → flight:** for each Vicon object overlapping the flight, the Vicon speed is correlated with the EKF speed while
  the laptop-clock offset is searched (±20 s). The best object is kept if the correlation is at least 0.8 and its lag
  matches the rest of its session. The lag is 2–3 s on 17–18 Dec. 84 flights had a candidate; 78 were accepted (median correlation 0.98). The 6 rejected are flagged `VICON-AMBIGUOUS`.
- **Localisation log → flight:** by PX4 boot time + EKF x/y (rms < 0.1 m); 80 of 81 linked. Not linked:
  `mcl_run12_20261218_135349`, which belongs to the 5 s `run24` with no usable telemetry overlap.

## Figures: exact definitions

See the header of `trends.md`. The column meanings in `per_flight.csv`:
`drone_hw_id` (PX4 `sys_uuid`; blank when the flight has no PX4 log), `flow_scale_err_pct` (blank when there was no Vicon;
"n/a: EV fused" when `EKF2_EV_CTRL` ≠ 0), `tof_zone_*` (from `tof.csv`), `tof_column_*` (from localisation scans),
`tof_frame_drop_pct` (from `summary.json`), `split` (`summary` / `holdout`), `flags` (why a row looks odd).
On the 15 Dec afternoon runs, `sens_flow_scale` comes from the handoff sheet (1.0 for runs 1–2, 0.87 from run 3 on),
because those runs have no PX4 log.

## Holdout

The four flights in `holdout/index.csv` had clean Vicon matches (correlation 0.90–0.99) and no serious flag.
They were chosen to avoid the flights that `safmc_sim/validation/fit.py` (branch `sim-workflow-validation`) fits its
parameters on: the 17 Dec flow-only blocks 1/3a.
- 15 Dec `run3_124245` (drone 8, rectangle 7.5 × 5.5 m) is not in that branch's `l1_flights.csv` at all.
- The three 18 Dec flights (drone 8 MCL, drone 6 wall heading, drone 6 AMCL) are in `l1_flights.csv`, but only for its
  context statistics (speed, hover times), not for a fitted parameter.

Their Vicon-derived figures are blanked in `per_flight.csv` and left out of every aggregate in `trends.md`. The
traces start 3 s before arming and end 3 s after disarming. They hold only the drone's own object, with the
laptop-clock lag removed so they line up with the drone's telemetry.

## Skipped, and why

| Skipped | Why |
|---|---|
| 39 run folders that never armed (34: REJECTED, param or start check failed, interrupted, ABORT before arming) or have no telemetry (5) | Not flights. 18 Dec runs 40, 43, 53–55, 57–64 and 66 are among them. Runs 62–63 are called drone 8 in the export README, but their `run.json` says drone 6. |
| `packets.jsonl` | Re-decoded only to look for ToF frames. 8, 17 and 18 Dec recorded telemetry packets only (`--record-tof` off). |
| `dataset/drone8_flight_dataset_20261211.zip`, `vicon/vicon.zip`, `vicon/vicon-2.zip` | Checked against the unpacked folders: same runs and sessions, nothing new |
| Raw ToF frames, `scans.npz` arrays, Vicon sessions, `.ulg` files | Read, but never copied (only per-flight figures) |
| `slam/`, `mapping/`, `map_merging/merged_map*`, `maps/*.bin`, `occupancy.npz`, `trajectory.csv`, localisation `replay-*` | Map-building and offline replay outputs, not per-flight measurements |
| `logs/` (ESP-IDF build, flash and monitor logs, git evidence) | Firmware build records, not flight data. Some hold local paths and network settings. |
| `tof_calib/` (bench calibration, 10 Dec), `wall-spread-20261113/`, `overview_20261213/`, `report_20261216/`, `report-figures-20261114/`, `previews/`, `*.png`, `*.jpg`, `*.html` | Bench tests, figures and earlier analyses. Not re-used, so that each figure here is computed one way only. |
| `qgc-params/*.params` | Parameters were taken from each PX4 log's own header instead (what actually flew) |
| `localisation_tests_20261217-18/laptop/*.py`, `overview_20261213/*.py` | Analysis code, not data |
| Network addresses, the hotspot name and build `sdkconfig` details in run sheets and telemetry | Left out on purpose: this repository is public. No IP address, hostname, Wi-Fi detail or person's name is in these files. |
| `nus_flight_results_20261216.zip` and the `*.bin` backups one level above `results/` | Outside `results/` |

## Known limits

- **Drones and days are confounded:** drone 8 flew 7 Nov – 15 Dec, drone 6 flew 15–18 Dec, in different rooms and with different firmware and missions.
- **Flow scale error** exists only for flow-only flights with a good Vicon match: 28 flights on 15 and 17 Dec. On 18 Dec every flight fused EV.
- **Hover drift (Vicon)** exists only for 17–18 Dec. On 15 Dec the first hovers were too short or were sampled too sparsely by the starved link.
- **ToF zone noise** needs ToF frames recorded during a hover, so 8, 17 and 18 Dec rely on the coarser column noise instead.
