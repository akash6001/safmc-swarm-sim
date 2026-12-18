# Flight trends, 7 Nov – 18 Dec 2026

Built from `per_flight.csv` (151 flights, including today's 18 Dec runs). The tables cover the flights
marked `split=summary`; the 4 holdout flights (`holdout/`) are left out of every number here.
Each cell is **median [IQR] n=flights**.

**Drones.** Two PX4 boards appear in the logs, told apart by `sys_uuid`:

| drone | PX4 board `sys_uuid` | Vicon object | flights |
|---|---|---|---|
| 6 | `000600000000363239323333510a0041003f` | `safmc_drone2` | 84 (17–18 Dec, plus 4 on 15 Dec afternoon) |
| 8 | `000600000000363239323333510a003e0034` | `safmc_drone1` | 67 (7 Nov – 15 Dec, plus 2 on 18 Dec) |

Before 15 Dec every flight is drone 8, and from 17 Dec almost all are drone 6. So a difference
between the two drones is also a difference between rooms, firmware, missions and days, and can't be
put down to the airframe alone.

**How each figure is measured** (details in `INVENTORY.md`):
- *duration*: armed time of the main armed block.
- *cruise speed*: mean horizontal speed during the `LEG` phases (EKF from telemetry; Vicon = net leg displacement ÷ leg time).
- *hover wander (EKF)*: RMS horizontal spread of the EKF position during the first hover (`DWELL`). It can't see flow drift; on EV-fused flights it also picks up map corrections.
- *hover drift (Vicon)*: largest true horizontal move from where the first hover started.
- *flow scale error*: Σ EKF leg displacement ÷ Σ Vicon leg displacement − 1. Only computed when EKF2 ran on flow alone (`EKF2_EV_CTRL` 0), since EV fusion pulls the estimate toward the map fix.
- *ToF zone noise*: median temporal standard deviation of valid 8×8 zones (status 5/9, 0.1–4 m) during the hovers. This needs `tof.csv`, which exists only up to 15 Dec.
- *ToF column noise*: the same idea on the onboard localisation log's compressed scans (8 columns per sensor). It covers 8, 17 and 18 Dec. It is a coarser measure, so don't compare it directly with zone noise.
- *ToF frame drop*: 1 − frames received by the laptop ÷ (nominal rate × each sensor's streaming time). It measures the stream to the laptop, not just the sensor.

## Per drone
| drone | duration s | cruise speed EKF m/s | cruise speed Vicon m/s | hover wander EKF cm | hover drift Vicon cm | flow scale err % | ToF zone noise mm | ToF column noise mm | ToF frame drop % |
|---|---|---|---|---|---|---|---|---|---|
| 6 | 39.5 [35.9–42.9] n=82 | 0.211 [0.203–0.218] n=76 | 0.211 [0.194–0.218] n=72 | 2.7 [2–3.73] n=68 | 6 [4.38–7.62] n=68 | 0.45 [-0.625–2.75] n=28 | – | 18.2 [15.1–23.1] n=61 | 9.25 [6.83–90.8] n=78 |
| 8 | 73.8 [44.8–144] n=65 | 0.201 [0.178–0.209] n=53 | – | 1.9 [1.3–5.3] n=54 | – | – | 25.4 [21.9–30.3] n=35 | 21.3 [20.4–25.1] n=13 | 13.8 [8.05–27.2] n=56 |

## Per day and drone
| date | drone | duration s | cruise speed EKF m/s | cruise speed Vicon m/s | hover wander EKF cm | hover drift Vicon cm | flow scale err % | ToF zone noise mm | ToF column noise mm | ToF frame drop % |
|---|---|---|---|---|---|---|---|---|---|---|
| 2026-11-07 | 8 | 25 [17.9–62.4] n=19 | 0.175 [0.171–0.176] n=9 | – | 1.65 [1.15–6.17] n=12 | – | – | 25.6 [20.6–32.8] n=8 | – | 13.9 [10.2–27.9] n=11 |
| 2026-11-08 | 8 | 60.8 [56.6–96.7] n=11 | 0.177 [0.17–0.192] n=11 | – | 1.3 [1.05–2.35] n=11 | – | – | 23 [20.5–25.2] n=11 | – | 7.5 [6.65–11.4] n=11 |
| 2026-11-13 | 8 | 88.8 [44.8–116] n=9 | 0.201 [0.198–0.207] n=9 | – | 1.75 [1.45–4.9] n=8 | – | – | 26.3 [24.9–26.4] n=9 | – | 6.9 [6.6–9.5] n=9 |
| 2026-12-08 | 8 | 234 [224–255] n=15 | 0.206 [0.198–0.209] n=15 | – | 2.9 [1.8–7.6] n=15 | – | – | – | 21.3 [20.4–25.1] n=13 | 16.3 [13–23.6] n=15 |
| 2026-12-10 | 8 | 159 [127–178] n=4 | 0.22 [0.219–0.254] n=4 | – | 3.5 [2.5–3.85] n=3 | – | – | 38.9 [38.7–45] n=3 | – | 24.4 [22.1–44] n=3 |
| 2026-12-15 | 6 | 89.2 [72.8–112] n=4 | 0.215 [0.212–0.22] n=4 | 0.215 [0.204–0.22] n=3 | – | – | 0.1 [-0.1–8.85] n=3 | – | – | 96.6 [96–96.8] n=4 |
| 2026-12-15 | 8 | 75.5 [15.6–113] n=6 | 0.217 [0.207–0.22] n=4 | – | 1.6 [1.1–2.33] n=4 | – | – | 24.5 [21.1–26.6] n=4 | – | 43.7 [14.2–60.1] n=6 |
| 2026-12-17 | 6 | 39.2 [34.2–41.9] n=29 | 0.21 [0.205–0.215] n=26 | 0.214 [0.196–0.227] n=25 | 2.3 [1.7–2.8] n=23 | 5.3 [3.8–7.1] n=23 | 0.5 [-1.6–2.1] n=25 | – | 17 [13.9–20.9] n=25 | 90.9 [88.2–93.9] n=27 |
| 2026-12-18 | 6 | 38.9 [35.9–42.9] n=49 | 0.211 [0.202–0.218] n=46 | 0.209 [0.192–0.217] n=44 | 3.1 [2.1–4.7] n=45 | 6.2 [4.8–7.8] n=45 | – | – | 19 [15.8–24.9] n=36 | 6.9 [6.3–7.65] n=47 |
| 2026-12-18 | 8 | 35.8 (n=1) | 0.302 (n=1) | – | 2 (n=1) | – | – | – | – | 63.8 (n=1) |

## 17–18 Dec by method (drone 6 + the two drone 8 flights)
| date | method | duration s | cruise speed EKF m/s | cruise speed Vicon m/s | hover wander EKF cm | hover drift Vicon cm | flow scale err % | ToF zone noise mm | ToF column noise mm | ToF frame drop % |
|---|---|---|---|---|---|---|---|---|---|---|
| 2026-12-17 |  | 11.4 (n=1) | – | – | 1.7 (n=1) | 2.6 (n=1) | – | – | – | 91.5 (n=1) |
| 2026-12-17 | flow only | 22.2 (n=2) | – | – | – | – | – | – | – | – |
| 2026-12-17 | flow only (block 1) | 40.8 [38.1–42] n=17 | 0.212 [0.205–0.222] n=17 | 0.217 [0.196–0.236] n=16 | 2.1 [1.4–2.9] n=13 | 5.3 [3.8–6.7] n=13 | 0.35 [-3.38–1.27] n=16 | – | 16.1 [13.3–19.5] n=16 | 93.8 [90.6–94.5] n=17 |
| 2026-12-17 | flow only (sheet: block 3 MCL, accurate map; EV_CTRL 0) | 37.1 [34.2–41.8] n=9 | 0.208 [0.205–0.214] n=9 | 0.205 [0.2–0.212] n=9 | 2.5 [2.3–2.7] n=9 | 5.9 [4.6–9.9] n=9 | 1.3 [0.3–4.7] n=9 | – | 17 [15.4–21.8] n=9 | 88.1 [85.6–90.2] n=9 |
| 2026-12-18 | AMCL SLAM map | 39.4 [36.7–41.4] n=6 | 0.214 [0.206–0.221] n=6 | 0.208 [0.199–0.217] n=6 | 6.55 [3.52–9.72] n=6 | 5.65 [4.05–6.95] n=6 | – | – | 16.5 [14.2–18.6] n=6 | 6.9 [6.9–6.97] n=6 |
| 2026-12-18 | EV fused (EV_CTRL 9) | 22.1 (n=2) | 0.209 (n=1) | – | – | – | – | – | – | – |
| 2026-12-18 | ICP SLAM map | 34 [23–38] n=3 | 0.216 (n=2) | 0.216 (n=2) | 1.65 (n=2) | 4.9 (n=2) | – | – | 15 (n=2) | 6.3 [5.75–6.5] n=3 |
| 2026-12-18 | MCL SLAM map | 35.9 [33.9–42.9] n=13 | 0.212 [0.204–0.217] n=12 | 0.208 [0.198–0.215] n=10 | 4.7 [3.5–7.65] n=12 | 7.6 [6.1–8.8] n=11 | – | – | 22.8 [21–25.9] n=10 | 6.8 [6.6–7] n=13 |
| 2026-12-18 | MCL tape map | 41.3 [36.9–42.1] n=9 | 0.207 [0.199–0.22] n=9 | 0.199 [0.186–0.218] n=9 | 3.5 [2.7–4.1] n=9 | 6.2 [4.6–7.4] n=9 | – | – | 18.3 [16.9–26.1] n=9 | 89 [6.1–90.3] n=9 |
| 2026-12-18 | NDT SLAM map | 42 [38.9–42.9] n=9 | 0.214 [0.207–0.219] n=9 | 0.214 [0.198–0.216] n=9 | 2.9 [1.9–3.2] n=9 | 5.6 [5.3–8.6] n=9 | – | – | 19 [15.8–22.4] n=9 | 6.1 [5.7–7.3] n=9 |
| 2026-12-18 | wall heading (EV yaw, EV_CTRL 8) | 39 [36.9–42.9] n=8 | 0.205 [0.197–0.213] n=8 | 0.192 [0.181–0.214] n=8 | 2.25 [2–2.38] n=8 | 5.95 [5.5–6.33] n=8 | – | – | – | 7.6 [7.6–7.7] n=8 |

## What stands out

1. **Flow scale error follows `SENS_FLOW_SCALE`.** On 17 Dec, with EKF2 on flow only, it was −8.2 % at 0.83 (n=2), −2.5 % at 0.87 (n=6, 15 Dec included) and +2.3 ± 2.7 % at 0.90 (n=19). One 15 Dec flight at 1.0 read +17.6 %, which matches the handoff sheet's "legs ~13 % short". Linear between 0.87 and 0.90, zero error lands near **0.88**.
   This is confounded: three of the 0.87 flights on 17 Dec (logs 101–103, −3.1 to −4.6 %) were flown with the flow sensor loose. It was re-seated at 15:55, and log 104, flown after the fix, still read −3.2 %.
2. **The flow scale error depends on direction.** At 0.90: T2, which is straight sideways, reads **+5.9 ± 0.8 %** (n=6); T1 (mostly forward) reads +0.7 ± 0.7 % (n=8) and T3 +0.4 ± 1.3 % (n=5). A single scale for both axes can't fit both.
3. **Cruise speed is very stable.** Commanded 0.3 m/s, the drone actually holds 0.21 m/s on 17–18 Dec (EKF and Vicon agree within 0.01 m/s, IQR ±0.01). On drone 8 it rose from 0.175 m/s (7–8 Nov) to 0.20–0.22 m/s (13 Nov onward). The single 0.30 m/s on 18 Dec drone 8 is one flight.
4. **Hover drift (Vicon) is 5–6 cm.** Drone 6 had a median of 5.3 cm on 17 Dec and 6.2 cm on 18 Dec, with about 2–19 cm across flights. The EKF only "sees" 2–3 cm of it. MCL with the SLAM map had the largest median (7.6 cm) and ICP/NDT/AMCL the smallest (4.9–5.7 cm), but n is small per method.
5. **ToF frame drop comes from the firmware build, not from sensors dropping out.** The `loc-mcl-viconroom-start-d6` image used for all of 17 Dec streamed each sensor to the laptop at about 1.4 Hz, a "drop" of **88–94 %**. The `…-d6b` builds flashed on 18 Dec stream at full rate (**6–7 %**). On 15 Dec the link was starved (2–4 packets/s, per the handoff sheet; 97 %). On drone 8 in Nov the rate was 7–14 %, and 16–24 % on 8–10 Dec. All 8 sensors reported in every flight.
6. **ToF noise.** On drone 8, zone noise was 23–26 mm per day in Nov and on 15 Dec, but **39 mm on 10 Dec** (Vicon room, longer ranges). Column noise was 21 mm (drone 8, 8 Dec) against 17–19 mm (drone 6, 17–18 Dec).
7. **Duration** follows the mission: go-to flights are about 39 s, while drone 8's rectangles and laps ran 60–250 s. That is a difference in mission, not in drone.

## Flights that look mislabelled

- **15 Dec afternoon, drone 6 flying as "drone 8".** The run folders say drone 8, but `run8_20261215_164227`'s PX4 log (`log_99`) is on drone 6's board. `run2`, `run3` and `run7` were tracked as `safmc_drone2` (drone 6's object), and the handoff sheet says one drone, `safmc_drone2`, flew 15:06–16:42. At 16:42 drone 8 itself flew `run5` (board `…003e0034`), so **two drones were in the air at once, both reporting drone ID 8**. `run1_150627` and `run4_151413` have no log or usable Vicon and are flagged "possibly drone 6". In `per_flight.csv`, `drone` holds the hardware/Vicon answer and `run_drone_id` keeps what the run said.
- **17 Dec "block 3: MCL, accurate map" (9 flights, logs 119–127) actually flew on flow only.** PX4 had `EKF2_EV_CTRL` 0 in every one, which the 18 Dec command sheet also notes. Their `method` reads `flow only (sheet: block 3 …)`, and they are treated as flow-only flights.
- **18 Dec runs 62–63** are listed as drone 8 in the export README, but their `run.json` says drone 6. Neither flew (REJECTED), so they appear only in `INVENTORY.md`.
- **`SENS_FLOW_SCALE` differs from `px4_expected.json` (drone 6 = 0.90)** on 17 Dec logs 100–104 (0.87) and 105–106 (0.83). The parameter was being changed during the session, not left wrong by mistake, but these flights shouldn't be pooled with the 0.90 ones.

## Other odd flights

- **Vicon matches dropped:** the 10 Dec Vicon is unreliable (marker labels swapped; the dataset's own PX4→Vicon fit is off by 0.4–0.65 m). On 15 Dec, `run8` has no Vicon log at all (the match found was drone 8 flying alongside), `run5`'s match is weak (corr 0.62), and `run1_150627` has an inconsistent clock lag. On 18 Dec, `run41` (corr 0.66) and `run67` (lag −16.6 s against a usual +2.8 s) were also dropped.
- **EKF jumps on EV-fused flights:** 18 Dec `run27` (hover wander 118 cm), `run33` (64 cm) and `run23` (17 cm). These are map corrections moving the EKF. The PX4 logs for `run23`/`run33`/`run37` match the telemetry only to 7–14 cm rms for the same reason.
- **Landing (0,0) in `pairs_20261218.json`** for `run23` and `run24`: the landing was not measured, not a perfect landing.
- **PX4 logs with no run folder:** 17 Dec logs 108 and 110, 18 Dec logs 151 and 154 (15–29 s each: manual or failsafe flights), and 10 Dec `log_1` (a 372 s manual flight whose laptop telemetry is missing). Drone 8's log numbering restarted between 7 Nov and 10 Dec (`log_1` occurs twice), so a log number is only unique together with its date.
- **Short or failed flights:** 7 Nov `run1` (9 s), 15 Dec `run1`/`run2` at 12:1x (5 s, pilot took over), 17 Dec `run9` (ESP froze, excluded on the sheet), and 18 Dec `run24` (5 s) and `run41` (ICP, aborted after 12 s).

Every flagged flight with its reason:

| date | time | run | log | drone | why |
|---|---|---|---|---|---|
| 2026-11-07 | 16:48:51 | tofoff_run7_20261107_164851 | – | 8 | outlier hover_wander_ekf_cm=5.6 (drone 8 on 2026-11-07: median 1.65) |
| 2026-11-07 | 18:12:33 | tofoff_run14_20261107_181233 | – | 8 | outlier hover_wander_ekf_cm=15.8 (drone 8 on 2026-11-07: median 1.65) |
| 2026-11-07 | 19:36:29 | 4x4_30hz_run1_20261107_193629 | – | 8 | outlier hover_wander_ekf_cm=7.9 (drone 8 on 2026-11-07: median 1.65) |
| 2026-11-07 | 20:03:33 | 8x8_15hz_run8_20261107_200333 | – | 8 | outlier hover_wander_ekf_cm=8.8 (drone 8 on 2026-11-07: median 1.65) |
| 2026-11-07 | 21:31:39 | 8x8_15hz_run9_20261107_213139 | 0 | 8 | log by folder only (content did not match) |
| 2026-11-07 | 21:43:21 | 8x8_15hz_run10_20261107_214321 | 1 | 8 | log number 1 reused on this board (numbering restarted) |
| 2026-11-07 | 22:48:42 | 8x8_15hz_run11_20261107_224842 | – | 8 | outlier hover_wander_ekf_cm=5.6 (drone 8 on 2026-11-07: median 1.65) |
| 2026-11-08 | 15:46:46 | 8x8_15hz_run3_20261108_154646 | – | 8 | outlier hover_wander_ekf_cm=9.6 (drone 8 on 2026-11-08: median 1.3) |
| 2026-11-13 | 16:56:46 | 8x8_15hz_run3_20261113_165646 | – | 8 | outlier tof_hover_noise_mm=50.5 (drone 8 on 2026-11-13: median 26.3) |
| 2026-11-13 | 17:48:42 | 8x8_15hz_run11_20261113_174842 | – | 8 | outlier hover_wander_ekf_cm=7.9 (drone 8 on 2026-11-13: median 1.75) |
| 2026-12-08 | 15:04:13 | 8x8_15hz_run7_20261208_150413 | – | 8 | outlier tof_loc_noise_mm=39.6 (drone 8 on 2026-12-08: median 21.3) |
| 2026-12-08 | 17:11:12 | 8x8_15hz_run14_20261208_171112 | 55 | 8 | outlier hover_wander_ekf_cm=23.2 (drone 8 on 2026-12-08: median 2.9) |
| 2026-12-08 | 17:28:39 | 8x8_15hz_run15_20261208_172839 | 56 | 8 | outlier hover_wander_ekf_cm=16.9 (drone 8 on 2026-12-08: median 2.9) |
| 2026-12-08 | 17:42:37 | 8x8_15hz_run16_20261208_174237 | 57 | 8 | outlier hover_wander_ekf_cm=19.7 (drone 8 on 2026-12-08: median 2.9) |
| 2026-12-10 | – | 8x8_15hz_run1_20261210_160357 | 1 | 8 | log number 1 reused on this board (numbering restarted) |
| 2026-12-10 | 17:19:25 | 8x8_15hz_run3_20261210_171925 | – | 8 | VICON-AMBIGUOUS: Vicon 10 Dec unreliable (marker labels swapped |
| 2026-12-15 | 15:06:27 | 8x8_15hz_run1_20261215_150627 | – | 8 | VICON-AMBIGUOUS: Vicon clock lag 2.6 s far from the session's -0.2 s -> Vicon figures blanked; possibly drone 6: 15 Dec handoff sheet says one drone (safmc_drone2) flew 15:06-16:42, but this run has no PX4 log or usable Vicon |
| 2026-12-15 | 15:09:21 | 8x8_15hz_run2_20261215_150921 | – | 6 | MISLABEL: run says drone 8 but it was tracked as safmc_drone2 = drone 6 (no PX4 log |
| 2026-12-15 | 15:14:13 | 8x8_15hz_run4_20261215_151413 | – | 8 | possibly drone 6: 15 Dec handoff sheet says one drone (safmc_drone2) flew 15:06-16:42, but this run has no PX4 log or usable Vicon |
| 2026-12-15 | 15:23:31 | 8x8_15hz_run3_20261215_152331 | – | 6 | MISLABEL: run says drone 8 but it was tracked as safmc_drone2 = drone 6 (no PX4 log |
| 2026-12-15 | 16:13:38 | 8x8_15hz_run7_20261215_161338 | – | 6 | MISLABEL: run says drone 8 but it was tracked as safmc_drone2 = drone 6 (no PX4 log |
| 2026-12-15 | 16:42:27 | 8x8_15hz_run8_20261215_164227 | 99 | 6 | MISLABEL: run says drone 8 but PX4 board 0041003f is drone 6; VICON-AMBIGUOUS: run sheet says no Vicon was recorded; log by folder only (content did not match) |
| 2026-12-15 | 16:42:32 | 8x8_15hz_run5_20261215_164232 | 40 | 8 | VICON-AMBIGUOUS: Vicon match weak (speed corr 0.62) -> Vicon figures blanked |
| 2026-12-17 | – | – | 108 | 6 | PX4 log with no run folder (manual flight, failsafe or unrecorded run) |
| 2026-12-17 | – | – | 110 | 6 | PX4 log with no run folder (manual flight, failsafe or unrecorded run) |
| 2026-12-17 | 15:20:29 | 8x8_15hz_run1_20261217_152029 | 100 | 6 | marked INVALID on the run sheet |
| 2026-12-17 | 15:58:04 | 8x8_15hz_run5_20261217_155804 | 104 | 6 | outlier cruise_speed_ekf_mps=0.249 (drone 6 on 2026-12-17: median 0.21) |
| 2026-12-17 | 17:00:01 | 8x8_15hz_run9_20261217_170001 | – | 6 | excluded on the run sheet |
| 2026-12-17 | 18:02:48 | 8x8_15hz_run27_20261217_180248 | 123 | 6 | outlier hover_drift_vicon_cm=18.8 (drone 6 on 2026-12-17: median 5.3) |
| 2026-12-17 | 18:07:11 | 8x8_15hz_run29_20261217_180711 | 125 | 6 | armed 2 times in one run |
| 2026-12-18 | – | – | 151 | 6 | PX4 log with no run folder (manual flight, failsafe or unrecorded run) |
| 2026-12-18 | – | – | 154 | 6 | PX4 log with no run folder (manual flight, failsafe or unrecorded run) |
| 2026-12-18 | 13:40:00 | 8x8_15hz_run20_20261218_134000 | 146 | 6 | outlier hover_drift_vicon_cm=17.0 (drone 6 on 2026-12-18: median 6.2) |
| 2026-12-18 | 13:47:19 | 8x8_15hz_run23_20261218_134719 | 153 | 6 | log matched with 0.136 m rms (EV resets?) - check; landing recorded as (0,0) in pairs file; outlier hover_wander_ekf_cm=16.7 (drone 6 on 2026-12-18: median 3) |
| 2026-12-18 | 13:53:21 | 8x8_15hz_run24_20261218_135321 | – | 6 | landing recorded as (0,0) in pairs file |
| 2026-12-18 | 13:59:58 | 8x8_15hz_run27_20261218_135958 | – | 6 | outlier cruise_speed_ekf_mps=0.162 (drone 6 on 2026-12-18: median 0.212); outlier hover_wander_ekf_cm=117.8 (drone 6 on 2026-12-18: median 3) |
| 2026-12-18 | 14:24:23 | 8x8_15hz_run33_20261218_142423 | 162 | 6 | log matched with 0.074 m rms (EV resets?) - check; outlier hover_wander_ekf_cm=63.5 (drone 6 on 2026-12-18: median 3) |
| 2026-12-18 | 14:32:46 | 8x8_15hz_run36_20261218_143246 | 163 | 6 | outlier hover_wander_ekf_cm=10.5 (drone 6 on 2026-12-18: median 3) |
| 2026-12-18 | 14:34:35 | 8x8_15hz_run37_20261218_143435 | 164 | 6 | log matched with 0.073 m rms (EV resets?) - check |
| 2026-12-18 | 14:48:23 | 8x8_15hz_run41_20261218_144823 | – | 6 | VICON-AMBIGUOUS: Vicon match weak (speed corr 0.66) -> Vicon figures blanked |
| 2026-12-18 | 17:46:47 | 8x8_15hz_run67_20261218_174647 | – | 8 | VICON-AMBIGUOUS: Vicon clock lag -16.6 s far from the session's 2.8 s -> Vicon figures blanked |
