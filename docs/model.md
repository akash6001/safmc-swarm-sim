# How the simulator models the mission

Details behind the [README](../README.md): what each module simulates, where each number comes from,
and what is left out. Every default in `safmc_sim/config.py` is tagged with its source: [booklet],
[urex], [lab], [ds] (datasheet), [px4], [lit] (paper) or [assume].

## Play field: `arena.py` [booklet 3.2]
* 18 x 18 m field. Start Area 18 x 5, Known Search Area 11 x 6.5, Victim Reporting
  Area 7 x 6.5 with four 2 x 2 m zones, Unknown Search Area 18 x 6.5. All walls are
  2 m high, and netting surrounds the field.
* The Known Search Area follows the diagram: a room with two openings, a wall at the
  Known/VRA boundary and the inner wall with one doorway into the Unknown area. Each
  run jitters these positions by up to ±0.3 m, because the booklet does not give
  exact positions. The team's *prior map* is the un-jittered diagram, so it is wrong
  by that amount, like in reality.
* Unknown Search Area: 1-4 random walls, attached or free-standing, at least 2 m
  apart. 2-6 pillars (0.3 m diameter on a 0.5 m x 0.15 m base), at least 1 m from walls
  and from each other. Both counts are configurable.
* Targets: 2-4 regular victims, 1-4 bonus victims (biased towards "harder" places:
  near walls, corners, far from the doorway), 1-4 fires (50 % placed within 2.5 m of a
  victim) and 2 comms terminals. The Unknown area always holds at least one bonus
  victim, one fire and one terminal [booklet 3.3.8]. Every target has a reachable
  landing spot with line of sight.
* Two booklet ambiguities are config options:
  * `arena.perimeter_mode`: `as_drawn` (orange wall only around the Unknown area,
    netting elsewhere) or `full` (walls on three sides of the whole field).
  * `arena.pillar_gap_min`: the table says ≥ 1 m, the diagram legend ≥ 1.5 m.
* Team-designed markers (`arena.marker`): footprint, height, tag size, and tags on the
  top and/or sides. Markers taller than the flight altitude become ToF obstacles.

## Drone and PX4: `dynamics.py`
* Planar rigid-body motion at the flight altitude, plus take-off, landing and
  touch-down phases. The PX4 cascade runs in PX4's *own estimated* frame: a P position
  loop, a PID velocity loop and a tilt limit (MPC_* defaults, or your QGC `.params`
  file via `px4.params_file`). Attitude lag, rotor drag and turbulence are included.
* EKF2 optical-flow odometry, with no compass:
  * flow scale error per drone, N(+2 %, 1 %) by default [urex 4.4: rooms 2-3 % too large]; the
    fitted model (`configs/fitted/l1.yaml`) uses about 0 % forward with a separate sideways term
    (`odom.scale_side_mean`, `scale_side_sigma`), because drone 6 over-reads sideways by ~5.5 %;
  * coloured velocity noise and air turbulence (refitted to the real first hovers: 2.3 cm EKF
    wander, 5.6 cm true drift);
  * gyro bias drift [urex: < 0.03 °/s];
  * hand-placement error at take-off;
  * optional position resets;
  * optional flow dropouts over poor-texture floor, leading to a position freeze and
    the PX4 land failsafe [lab session 2].
* Battery: hover endurance with per-pack spread, a speed-dependent draw and the
  critical-battery land failsafe. A drone lands after about 562 s of hover, the time to PX4's
  critical level fitted from 49 flights' battery logs (see "Hover endurance" below).
* Collisions: walls, pillars, netting and drone-to-drone contact (`drone.crash_on_contact_p`,
  the chance that one contact brings both down, rolled once when two drones first touch). The touch-down slide is included [lab: PX4 slides up to ~3 s].

## Sensors: `sensors.py`
* **ToF ring**: 8 x VL53L5CX, 8 x 8 zones, rows 2-5. A zone sees a low object (marker,
  pillar base, landed drone) only when the object fills enough of the zone, so the
  ring looks over close low objects. Range noise, grazing-incidence spread, a detection
  probability falling with range, outliers and netting returns are modelled. The
  firmware column is the median of rows 2-5 with a 2.5 m "no target" cut [urex 3.3.2].
  The map uses the drone's full column rule (`map.column: firmware`): 0.3-2.5 m, at least two of
  rows 2-5 valid and within 10 cm of each other, otherwise the column is dropped. See
  `validation/reports/2026-12-25_tof_map_column.md`.
* **Body tilt** (`tilt`): the ring tilts with the drone. Tilt = atan(thrust acceleration / g)
  plus attitude noise (0.22 deg, 0.375 s) and a per-flight steady lean (0.5 deg per axis), fitted
  from 54 PX4 flights of drone 6 (`validation/data/tilt_fit.json`). Each zone's elevation follows the
  tilt. The floor never returns and does not hide the wall behind it (`floor_detect: pass`):
  in 39 recorded drone 8 flights (~250k 8x8 frames at 0.49 m) no zone returned the floor, not even
  the bottom row (19.7 deg down, floor 1.25-1.7 m out), which reads walls about as often as the
  middle rows. `block`, `grazing` (the 18 Dec model) and `full` are kept for comparison; an
  optional `ceiling_height` gives ceiling returns. `python -m safmc_sim.validation.tof_rows`
  flies all 8 rows in the Vicon room for this check. See `validation/reports/2026-12-18_tof_tilt.md`
  and `validation/reports/2026-12-19_tof_floor.md`.
* **Camera + AprilTag**: OV2640 at 320 x 240 (drone 8 calibration fx = 186.84). A tag
  decodes when its foreshortened short side is at least 10.3 px x quad_decimate, plus
  1.5 px per pixel of motion blur. This threshold was fitted to your tag-range numbers
  (12 cm → 0.55 m, 18 cm → 0.75 m at decimate 2; 0.65/0.85-0.9 m at 1.5; 0.45 m with
  3 px blur), and `tests/test_components.py` checks it. Detections need
  `camera.confirm_n` hits within a window (TAG_CONFIRMED). **The camera pitch is an
  assumption: set `camera.pitch_deg` to your mount.**
* **UWB** (optional, hypothetical hardware): two-way ranging to anchors that the rules
  allow (≤ 10 in the Known area + VRA, any number in the Start Area, none in the
  Unknown area), with a non-line-of-sight bias per wall crossed. Landed drones can act
  as anchors (Land & Localize).

## Localisation: `loc/` (`loc.method`)
| method | what it is | source |
|---|---|---|
| `odom` | PX4 EKF2 flow odometry only | baseline |
| `nanoslam` | Your port. Pose every `pose_interval_s`; 400 ms scan de-skewed by odometry; raw-odometry edges (8 cm, 0.1°) plus point-to-line ICP edges (3 cm, 3°); one loop closure per pose; Gauss-Newton every 5 poses, accepted only if the newest pose moves < 0.5 m; ESP32 pass time modelled (23 ms per ICP match). Graph cap `max_poses`; `on_full`: `stop` (firmware today) or `submap`. Optional `collab` inter-drone constraints from shared keyframes. | urex Table B.2, lab F1-F5; Niculescu 2024/2025; Censi 2008; Grisetti 2010 |
| `mcl` | Monte Carlo localisation on the prior map, likelihood-field sensor model | Dellaert 1999; Thrun 2005 |
| `amcl` | MCL with KLD-sampling adaptive particle count, ROS-style update thresholds and optional augmented-MCL recovery | Fox 2003 |
| `icp_map` | Scan-to-prior-map point-to-line ICP, blended into the estimate | Censi 2008 |
| `fw_mcl`, `fw_amcl`, `fw_icp`, `fw_ndt` | The matchers, first fix, gate and PX4 vision stream the drones flew in the Vicon room (`loc/firmware.py`). Accepted fixes pull PX4's own estimate | `urex-nanoslam` fc632ac; PX4 logs 128-164 |
| `fw_heading` | The drones' wall-heading filter: walls seen in the first hover are the references. PX4 fuses heading only | `urex-nanoslam` fc632ac |
| `uwb_ekf` | EKF fusing odometry with UWB ranges, chi-squared gating against NLOS outliers, landed drones as anchors | Mueller 2015; Pourjabar 2023 |
| `hybrid` | `loc.hybrid_known` (e.g. AMCL) outside the Unknown area, `loc.hybrid_unknown` (e.g. NanoSLAM) inside | |
| `loc.heading_snap` | Add-on for any method: orthogonal-wall (Manhattan) heading correction from straight wall segments in the ToF ring | Coughlan & Yuille 1999; Stückler & Behnke 2008; Peasley 2012 |

Planning always uses each drone's *estimate*. Setpoints are converted into PX4's frame
through the estimate, as the ESP32 would do, so localisation error moves the real drone.

## Mapping: `mapping.py`
Each drone builds its own 0.1 m log-odds grid from its ToF columns at its *estimated*
pose, seeded weakly with the prior map. ToF hits near broadcast teammate positions are
not marked as walls. A 0.2 m team grid holds free, occupied and "searched" cells
(floor inside the camera's tag-decoding footprint, with line of sight on the drone's
own map). Drones share the cells of their own map that changed [urex 5.6]. A drone's own
observations always win; for cells it has not seen itself it counts its teammates'
reports, and a cell is a wall while at least as many reports say wall as free. So one
teammate's stray wall (its localisation error, or another drone seen as an obstacle) is
cleared once more teammates report the cell free. The planner (8-connected Dijkstra on
this grid) keeps walls inflated by the drone radius plus `nav.wall_margin`; when no route
keeps that clearance it may pass through the clearance band at a high cost, and a goal
behind wall cells counts as unreachable (`fly_to` returns False).

## Radio: `radio.py` and `comms.py` (`comms.model`, `comms.protocol`)
* Model (`comms.model`): `packet` (default) simulates every frame with 802.11 CSMA/CA
  (DIFS, random backoff that freezes while the medium is busy, collisions, hidden
  terminals, capture by SINR, half duplex, ACK and retries for unicast) and fading that
  stays deep for a while, so loss comes in bursts. `analytic` is the older per-tick
  approximation below. Details, checks and which parameters are guesses:
  [docs/radio.md](radio.md).
* Channel: COST-231 multi-wall path loss (n = 2 plus 4 dB per board wall),
  temporally correlated log-normal shadowing, Rician/Rayleigh fading per packet, a
  per-drone antenna loss, and extra loss for drones landed on the floor. Packet error
  rate follows the ESP32-S3 sensitivity for the PHY rate (−98.4 dBm at 1 Mbps).
* MAC: CSMA fair sharing of the airtime left by other 2.4 GHz users
  (`ext_busy_frac`), residual collisions, and hidden-terminal collisions. Packets
  above `payload_max` are fragmented. ESP-NOW's ~4 ms per-packet driver overhead is
  modelled (Espressif measured ~214 kbit/s).
* Protocols:
  * `espnow`: broadcast, no ACK;
  * `espnow_mesh`: flooding with TTL and duplicate suppression; landed drones relay;
  * `wifi_ap`: star through an AP/GCS with unicast retries, client cap and rebroadcast;
  * `none`.
* Messages carry real payload sizes: beacons (5 Hz), target reports, bids, locks,
  landed notices, map deltas and keyframes.

## Swarm behaviour: `agent.py` (runs per drone on what that drone knows)

These are the built-in behaviours used by `run`, `mc` and `sweep`. Strategies in `strategies/`
(plug-in, see the README) replace the search and task logic through `safmc_sim/strategy_api.py`.

* **Strategies** (`strategy.name`):
  * `hybrid` (the UREx proposal): explorers do coverage search in the Unknown area;
    searchers sweep strips of the Known area, then join anywhere; reporters search
    and then report;
  * `frontier`: everyone does coverage/frontier search with a discount near
    teammates' goals [Burgard 2005];
  * `sweep`: area partition plus boustrophedon lanes [Choset 2000];
  * `wallfollow`: a mapless SGBA-like baseline [McGuire 2019].
* **Take-off**: at most two simultaneous groups, each with a ≤ 10 s spread. The run
  clock starts when a drone leaves the Start Area [booklet 3.3.1-3.3.2].
* **Task allocation** (`tasks.allocation`):
  * `auction`: CBBA-style consensus on the highest time-discounted bid, with locks
    near the target and timeouts [Choi 2009; Johnson 2011];
  * `nearest`;
  * `finder_lands`;
  * `central` (assignment by the GCS).
* **Victim, fire and comms logic**: fires are only extinguished when they block a known
  victim (or `extinguish_policy=all`). A combined landing spot is used when one landing
  can cover both. Victims are optionally only rescued once 2.5 m around them is
  searched [urex 5.6]. Both comms terminals count towards the 1.5x multiplier.
* **Landing** (`tasks.landing_mode`): `visual` re-detects the tag before touch-down
  and refines the spot relative to the tag; `blind` flies to the shared estimate.
* **Reporting**: `tasks.n_reporters` (0-3) land in the zone for the believed rescued
  count at `report_time_s`, or earlier if the battery requires it.
  `tasks.report_count_mode=visual` counts only visually confirmed rescues.
* **Avoidance**: the ToF stop/slow/repel thresholds (`avoid.d_stop`, `d_slow`,
  `d_repel`, `min_zones`) plus an emergency layer, and inter-drone avoidance from
  broadcast positions (`repulsive` or Buffered Voronoi Cells [Zhou 2017]). A
  give-way rule applies at the doorway.

## Onboard compute: `compute.py` (`compute.*`)
Each drone's ESP32-S3 (2 cores at 240 MHz) runs its work as prioritised tasks, scheduled at the
30 Hz simulator step. A task's input is taken when it is queued (the ToF scan, camera frame or
message) and its result only takes effect when the task finishes, so an overloaded core shows up
as behaviour, not as a crash.

| task | core / priority | what it runs | when the core is too busy |
|---|---|---|---|
| radio, tof | 0 / 9, 7 | Wi-Fi driver per frame; read-out of the 8 ToF sensors | delays everything below it |
| comms | 0 / 6 | message handlers, map merge, mesh relay | messages wait; past 32 the oldest is dropped |
| loc | 0 / 5 | MCL/AMCL, ICP to map, UWB EKF, NanoSLAM scan buffer, heading snap | scans skipped, pose correction late |
| decide | 0 / 4 | mission logic, frontier pick, Dijkstra, landing spot, avoidance, setpoints | ticks skipped, setpoints late |
| mapping | 0 / 2 | occupancy ray casting | updates skipped, planning on an older map |
| camera | 1 / 3 | AprilTag on the newest frame, searched-floor bookkeeping | frames skipped: fewer detections, narrower search |
| slam | 1 / 1 | NanoSLAM passes, teammates' keyframes | passes late; a newer pass replaces a waiting one |

Work is counted where it happens (particles x beams, grid cells per replan, pixels per frame,
bytes per message) and priced by `compute.costs`, each tagged in `compute.COST_SOURCES` as
measured on the drone [m], a published benchmark scaled to the ESP32-S3 [p], or an estimate [e].
The I2C buses limit the ToF ring rate (about 35 Hz at 1 MHz, 4 sensors per bus), and a static
memory plan puts what does not fit in the free SRAM into PSRAM, where the work that uses it runs
slower. `compute.speed_scale` scales every cost at once; `compute.enabled: false` turns the
model off. Runs add `cpu_*`, `apriltag_hz`, `loc_update_hz` and `decide_hz` to their results
(not part of the fixed metrics).

`python -m safmc_sim compute [--strategy NAME ...] [--seeds 0-1] [--compare]` prints the load,
rate, drops and latency of each task, the memory plan, every cost with its source, and the
on-chip timings that would sharpen the model most. On `default.yaml` all five example
strategies fit (core 0 about 15-19 % busy, core 1 about 40 %, nothing dropped). The tight spot
is core 1: AprilTag at quad_decimate 1.0 and 10 Hz, or a 640x480 frame, fills it, the camera
falls to about 4 Hz and NanoSLAM passes are starved (localisation error 0.26 to 0.5-0.66 m on
one seed). AMCL with 5000 particles, 25 drones and a 30 Hz ToF ring still fit.

## Scoring: `scoring.py` [booklet 3.4]
* Landed within 1 m with line of sight (no wall or pillar on the line).
* The 2.5 m fire rule.
* Comms x1.5 applied before reporting.
* Reporting: +1/+2/+3/+4 per drone fully inside the correct zone (max 3), −4 per drone
  in a wrong zone, total floored at 0. Drones on top of another drone do not count.
* Run time (the tie-breaker) is reported too. `tests/test_scoring.py` reproduces both
  worked examples in the booklet (22 and 18 points).
* `experiment.py` also reports **best-of-two**, E[max(S1, S2)], because the higher of
  the two runs counts.


## Calibration against the lab (`python -m safmc_sim calibrate`)

The logbook's autonomous rectangle (4 x 2.5 m, 0.5 m altitude, 0.3 m/s, 3 s corner
holds, takeoff 1.2 m / 3.7 m from the side surfaces) is rebuilt and scored as the
logbook does: landing error in the take-off frame.

| quantity | lab (drone 8) | simulator (20 flights) |
|---|---|---|
| PX4 landing error | 18, 31, 5.3 cm (+5 cm) | median 20 cm, p10-p90 9-32 cm |
| NanoSLAM landing error | 2.1, 1.7, 2.4, 6 cm | median 6.4 cm, p10-p90 3.7-9.6 cm |
| sequential ICP accepted | 55-65 % | 74 % |
| loop closures accepted | ~45-55 % | 70 % |

The simulator accepts more ICP matches than the lab. The lab had clutter (chair legs,
people, furniture) that the arena will not have, so the gap may be smaller in the arena. It is slightly pessimistic on NanoSLAM error.
The lab sample is only 4 flights. MCL, AMCL and ICP-to-map on the same course give
about 10 cm with an exact prior map.


## Hover endurance
`python -m safmc_sim flights battery --ulog DIR` reads the battery and land-detector topics of
every PX4 log in a folder. Logs from one power-up of the flight controller are one pack, because
`discharged_mah` keeps counting across them. One LiPo model is fitted to all airborne seconds:
cell voltage = standard LiPo open-circuit curve at (starting charge minus mAh used / capacity),
minus resistance x current. PX4 on these drones estimates the battery from voltage alone
(`BAT1_CAPACITY` = -1, `BAT1_V_EMPTY` 3.5 V, `BAT1_V_CHARGED` 4.35 V), so its critical
failsafe (`BAT_CRIT_THR` 0.07) fires at about 3.56 V per cell.

From the 18 Dec logs (49 flights, 15 packs, 32 min airborne):

| quantity | value |
|---|---|
| usable capacity | 2670 mAh (5-95 %: 2380-2970) |
| flight current | 14.6 A median (about 175 W) |
| starting charge | 0.89 (median of packs that started above 4.15 V per cell) |
| time to PX4 critical | **562 s** (5-95 %: 501-626 s) |
| time to PX4 low warning | 548 s |

`drone.hover_endurance_s` is 611 s, because the sim lands at `battery_land_frac` (8 %) of it,
which gives 562 s. The flights were slow go-to and hover tests, so the current is close to hover.
The deepest any flight went was 3.71 V per cell (remaining 0.25), so the last part of the curve
is extrapolated from the standard LiPo shape. One deliberate hover to the critical level would
confirm it. A pack starting fully charged (4.20 V per cell at rest) instead of the usual 4.10 would add
about 70 s.

## Main assumptions to measure and override
| parameter | default | why it matters |
|---|---|---|
| `drone.radius` | 0.13 m | collisions, landing clearance, reporting-zone fit |
| `camera.pitch_deg` | 40° | the search footprint; it is narrow for top-facing tags |
| `arena.marker.*` | 20 cm tag on top of a 30 cm box | **you design these markers**: side tags are seen from much further away |
| `drone.placement_yaw_sigma_deg` | 2° (fitted: 3.9°, fleet 4.8°) | a 2° heading error is 0.5 m at 15 m; a placement jig helps |
| `odom.scale_mean`, `scale_side_mean` | +2 %, 0 (fitted: -0.2 % forward, +5.6 % more sideways) | flow scale calibration (`SENS_FLOW_SCALE`); the error moves about 1.5 x the change in SENS and crosses zero near 0.886 on drone 6 |
| `drone.turbulence_acc`, `odom.vel_noise` | 0.12, 0.02 (fitted: 0.06, 0.005) | hover drift; the defaults drift about twice as much as the real drones |
| `comms.wall_loss_db`, `ext_busy_frac`, `interference_dbm` | 4 dB, 10 %, −95 dBm | venue walls and 2.4 GHz congestion are unknown and can't be measured; `configs/swarm/venue_stress.yaml` uses 8 dB, 35 %, −85 dBm |
| `arena.perimeter_mode`, `pillar_gap_min` | as drawn, 1 m | booklet ambiguities |
| `arena.floor_poor_texture_frac` | 0 | venue floor and lighting (optical flow), can't be measured; 0.05 in `venue_stress.yaml` |

## Limitations
* 2.5-D: flight is planar at one altitude band (the booklet caps it at 1.4 m). There
  is no downwash or ground-effect aerodynamics; take-off and landing are modelled as
  phases. The team plans to fly every drone at the same height to keep drones out of each
  other's downwash, so this matches the intended flight.
* The ToF ring stays level. The PX4 logs show the drones within 1.6° of level 90 % of
  the time and 2.7° 99 % of the time (about 0.19 m of beam height at 4 m). Tilt is being
  added on its own branch (`tof-tilt`).
* The ESP32 compute budget (`compute.py`) rests mostly on estimates: only NanoSLAM's
  ICP and solve times were measured on the drone, AprilTag and the particle filter come
  from published benchmarks scaled to the ESP32-S3, and planning, message handling and the
  PSRAM slow-down are engineering estimates. Scheduling is fluid within a 33 ms step, a
  strategy's own Python is priced as a fixed cost per decision tick, and cache effects
  beyond the SRAM/PSRAM split are not modelled. `python -m safmc_sim compute` lists the
  timings to measure first (AprilTag per frame, one replan, one MCL update).
* The radio is simulated per frame (`comms.model: packet`), but none of its channel
  parameters is measured on the team's hardware: the flight logs hold no radio data
  (see [docs/radio.md](radio.md)).
* The flight controller is an approximation of PX4, not PX4 itself. A PX4 SITL link for
  failsafe tests is being built on its own branch (`px4-sitl`).
* Markers are perfectly decodable when the pixel and blur criteria are met: no
  lighting or glare model, and no false positives.


## References
* SAFMC 2027 Category Swarm Challenge Booklet v1.0, 21 Sep 2026.
* M. Guico, "Development of autonomous drone swarm for search-and-rescue mission in SAFMC 2027", UREx report, NUS, 2026.
* V. Niculescu et al., "NanoSLAM: Enabling Fully Onboard SLAM for Tiny Robots", IEEE Internet of Things J. 11(8), 2024.
* V. Niculescu et al., "Ultra-Lightweight Collaborative SLAM for Robot Swarms", IEEE Access 13, 2025.
* C. Friess et al., "Fully Onboard SLAM for Distributed Mapping With a Swarm of Nano-Drones", IEEE Internet of Things J. 11(20), 2024.
* A. Censi, "An ICP Variant Using a Point-to-Line Metric", ICRA 2008.
* G. Grisetti, R. Kümmerle, C. Stachniss, W. Burgard, "A Tutorial on Graph-Based SLAM", IEEE ITS Magazine 2(4), 2010.
* F. Dellaert, D. Fox, W. Burgard, S. Thrun, "Monte Carlo Localization for Mobile Robots", ICRA 1999.
* S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics*, MIT Press, 2005.
* D. Fox, "Adapting the Sample Size in Particle Filters Through KLD-Sampling", Int. J. Robotics Research 22(12), 2003.
* M. W. Mueller, M. Hamer, R. D'Andrea, "Fusing Ultra-Wideband Range Measurements with Accelerometers and Rate Gyroscopes for Quadrocopter State Estimation", ICRA 2015.
* M. Pourjabar et al., "Land & Localize: An Infrastructure-free and Scalable Nano-Drones Swarm with UWB-based Localization", DCOSS-IoT 2023.
* J. M. Coughlan, A. L. Yuille, "Manhattan World: Compass Direction from a Single Image by Bayesian Inference", ICCV 1999.
* J. Stückler, S. Behnke, "Orthogonal Wall Correction for Visual Motion Estimation", ICRA 2008.
* B. Peasley, S. Birchfield, A. Cunningham, F. Dellaert, "Accurate On-Line 3D Occupancy Grids Using Manhattan World Constraints", IROS 2012.
* W. Burgard, M. Moors, C. Stachniss, F. Schneider, "Coordinated Multi-Robot Exploration", IEEE T-RO 21(3), 2005.
* B. Yamauchi, "A Frontier-Based Approach for Autonomous Exploration", CIRA 1997.
* H. Choset, "Coverage of Known Spaces: The Boustrophedon Cellular Decomposition", Autonomous Robots 9, 2000.
* K. N. McGuire et al., "Minimal Navigation Solution for a Swarm of Tiny Flying Robots to Explore an Unknown Environment", Science Robotics 4(35), 2019.
* H.-L. Choi, L. Brunet, J. How, "Consensus-Based Decentralized Auctions for Robust Task Allocation", IEEE T-RO 25(4), 2009.
* L. Johnson, S. Ponda, H.-L. Choi, J. How, "Asynchronous Decentralized Task Allocation for Dynamic Environments", Infotech@Aerospace 2011.
* D. Zhou, Z. Wang, S. Bandyopadhyay, M. Schwager, "Fast, On-line Collision Avoidance for Dynamic Vehicles Using Buffered Voronoi Cells", IEEE RA-L 2(2), 2017.
* M. Faessler, A. Franchi, D. Scaramuzza, "Differential Flatness of Quadrotor Dynamics Subject to Rotor Drag", IEEE RA-L 3(2), 2018.
* COST Action 231 final report (multi-wall indoor model), European Commission, 1999; ITU-R P.1238 (indoor propagation).
* D. Eridani, A. F. Rochim, F. N. Cesara, "Comparative Performance Study of ESP-NOW, Wi-Fi, Bluetooth Protocols", iSemantic 2021.
* E. Olson, "AprilTag: A Robust and Flexible Visual Fiducial System", ICRA 2011.
* V. Niculescu et al., DATE 2023, arXiv 2212.00710: MCL timing on GAP9 (1024 particles in 1.9 ms on 8 cores at 400 MHz).
* ESP32-S3 / ESP32 CoreMark scores (614 / 505 single core), hexrx.github.io CoreMark table; apriltag-esp32 port timings (github.com/raspiduino/apriltag-esp32); OpenMV H7 AprilTag frame rate (OpenMV forum, 2018).
* STMicroelectronics VL53L5CX datasheet DS13754; Espressif ESP32-S3 datasheet and ESP-NOW documentation; PX4 v1.15 parameter reference.
