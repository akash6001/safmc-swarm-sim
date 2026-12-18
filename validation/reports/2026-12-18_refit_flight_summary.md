# Validation report 2026-12-18_142943_flight-summary

Mode: full. Took 820 s. Overall: 7 fail, 3 holds, 1 known gap, 26 pass, 2 shifts.

## 1. Simulator checks

| Check | Result | Detail |
|---|---|---|
| booklet example 1 scores 22 | pass | scored 22.0 |
| booklet example 2 scores 18 (report floored at 0) | pass | scored 18.0, report 0 |
| no drone passes through a wall | pass | 0 crossings in 4 runs |
| altitude stays at or below 1.4 m | pass | highest 0.50 m |
| no drone keeps flying on an empty battery | pass | 0 drone-steps |
| run time at most 600 s | pass | longest 509 s |
| at most 2 take-off groups, each within 10 s | pass | most groups 2, widest 6.0 s |
| score between 0 and the arena maximum | pass | seed 0: 13/21, seed 1: 24/48, seed 2: 9/27, seed 3: 16/30 |
| same seed gives the same result | pass | seed 0: [13.0, 491.6, 0.924, 0] vs [13.0, 491.6, 0.924, 0] |

## 2. Lab rectangle (drone 8 logbook, 3-4 Dec)

| Check | Result | Detail |
|---|---|---|
| lab rectangle: px4 median cm in 5-31 cm | pass | sim 18.9 cm over 20 flights |
| lab rectangle: nanoslam median cm in 1-8 cm | pass | sim 6.1 cm over 20 flights |
| lab rectangle: seq accept in 50-70 % | fail | sim 73.4 % over 20 flights |
| lab rectangle: loop accept in 40-85 % | pass | sim 69.8 % over 20 flights |

## 3. Drone model fitted from the L-1 flights (17-18 Dec)

Flight controllers in the data: FC1. All parameters rest on one drone, so the fleet values below have their spreads widened by 1.414x. Add logs from a second drone to replace this guess.

| Parameter | Fleet value | One-drone value | Flights | Single drone | How |
|---|---|---|---|---|---|
| odom.scale_mean | -0.0019 | -0.0019 | 8 | yes | mean along-track (PX4 estimate / Vicon) - 1 at the final hover on T1 (straight ahead), flow-only blocks, SENS_FLOW_SCALE 0.90 |
| odom.scale_sigma | 0.0274 | 0.0193 | 14 | yes | flight-to-flight sd within each axis, pooled, times the fleet factor |
| odom.scale_side_mean | 0.0563 | 0.0563 | 6 | yes | T2 (straight right) scale error minus T1 |
| odom.scale_side_sigma | 0.0563 | 0.0 |  | yes | fleet: guess, drone-to-drone sd equal to the size of the axis difference; one drone: 0 (its spread is in scale_sigma) |
| drone.placement_yaw_sigma_deg | 4.797 | 3.938 | 19 | yes | rms heading error at the final hover (bias + spread); spread matches the Vicon yaw-at-rest spread of 2.7 deg from 66 takeoffs |
| drone.turbulence_acc | 0.06 | 0.06 | 22 | yes | grid fit of the sim's first hover to 22 flow-only Vicon hovers (median EKF wander 2.3 cm, true drift 5.6 cm); sim gives 2.0 / 5.7 cm |
| odom.vel_noise | 0.005 | 0.005 | 22 | yes | same grid fit; replaces the value tuned on the 3-4 Dec lab landings |

Measured but not used as sim parameters:

- flow_scale_by_axis: {'forward': {'n': 8, 'mean': -0.0019, 'sd': 0.0235, 'median': 0.0057, 'p10': -0.0243, 'p90': 0.0178}, 'sideways': {'n': 6, 'mean': 0.0543, 'sd': 0.0111, 'median': 0.0546, 'p10': 0.042, 'p90': 0.0664}}. scale error on T1 (straight ahead) vs T2 (straight right).
- flow_scale_vs_param: {'slope_per_unit': 1.5, 'zero_at': 0.8856, 'by_setting': {'0.83': {'n': 2, 'mean': -0.082, 'sd': 0.0036, 'median': -0.082, 'p10': -0.084, 'p90': -0.0799}, '0.87': {'n': 1, 'mean': -0.0303, 'sd': 0.0, 'median': -0.0303, 'p10': -0.0303, 'p90': -0.0303}, '0.90': {'n': 19, 'mean': 0.0217, 'sd': 0.0299, 'median': 0.0242, 'p10': -0.0109, 'p90': 0.0578}}}. straight-line fit of scale error against SENS_FLOW_SCALE, flow-only flights, logs 101-103 left out (loose sensor).
- heading_err_deg: median 2.8555, p10-p90 -0.5686-5.8546 (n=19). PX4 heading vs Vicon direction flown at the final hover, flow-only blocks.
- flight.speed: median 0.2276, p10-p90 0.2035-0.2504 (n=70). 5 Hz Vicon track, 1 s differences; profile of the L-1 test flights.
- flight.hover_before: median 11.6, p10-p90 0.0-12.2 (n=70). 5 Hz Vicon track, 1 s differences; profile of the L-1 test flights.
- flight.hover_after: median 6.6, p10-p90 6.38-9.44 (n=70). 5 Hz Vicon track, 1 s differences; profile of the L-1 test flights.
- est_err_flow_only_m: median 0.1883, p10-p90 0.1483-0.3441 (n=19). |PX4 estimate - Vicon| at the final hover, flow-only blocks.
- range_hf_sd_m: median 0.0451, p10-p90 0.0412-0.0503 (n=58). downward rangefinder sample-to-sample noise at hover.
- flow_innovation_m_s: median 0.0967, p10-p90 0.0829-0.1121 (n=59). median |optical-flow innovation| per flight (EKF2).

Hold-out checks (fit on one set, test on the other; 'shifts' means |z| >= 2):

- odom.scale (all axes): holds (train 0.0137, test 0.0307, z 1.06)
- heading_err_deg: holds (train 3.4695, test 2.1198, z -1.12)
- flight.speed (17 Dec -> 18 Dec): holds (train 0.2291, test 0.2242, z -0.85)

- Flow scale differs by axis on this drone: forward -0.002, sideways +0.054. The sim now draws a separate sideways scale for each drone.
- Flow scale error follows SENS_FLOW_SCALE: +0.015 per 0.01 step, zero error at 0.886. Calibrate this per drone; the fitted spread assumes it is set near 0.90.
- Heading drift is not measurable in these 33 s flights (spread left after placement: 0.0 deg). odom.gyro_bias_sigma_dps keeps its prior value.
- Heading error has a steady bias of +2.8 deg. It may be the start box tape, the Vicon object axis, or how the drone is placed; it is kept inside the placement error.
- Hover noise refit: turbulence 0.06 m/s^2 (was 0.12, an assumption) and flow velocity noise 0.005 m/s (was 0.02). The old values made the sim hover drift about twice the real 5-6 cm.

## 4. Flight replay vs Vicon

Each block flown in the sim with the one-drone values; pass if the median landing error is within max(8 cm, 40 %) of the real one, or, with 3 real flights or fewer, if the real median falls in the middle half of the sim flights.

| Block | Method (sim) | Cross | Real n | Real median | Sim median | Sim p90 | Runaways | Result |
|---|---|---|---|---|---|---|---|---|
| tune | flow_only (odom) | T1 | 6 | 0.35 | 0.23 | 0.46 | 0 | pass |
| 1 | flow_only (odom) | T1 | 5 | 0.21 | 0.23 | 0.46 | 0 | pass |
| 1 | flow_only (odom) | T2 | 3 | 0.14 | 0.26 | 0.37 | 0 | fail |
| 1 | flow_only (odom) | T3 | 2 | 0.22 | 0.18 | 0.36 | 0 | pass |
| 3a | flow_only (odom) | T1 | 3 | 0.16 | 0.23 | 0.46 | 0 | pass |
| 3a | flow_only (odom) | T2 | 3 | 0.12 | 0.26 | 0.37 | 0 | fail |
| 3a | flow_only (odom) | T3 | 3 | 0.18 | 0.18 | 0.36 | 0 | pass |
| 3 | mcl_accurate_map (mcl) | T1 | 3 | 0.08 | 0.14 | 0.22 | 0 | pass |
| 3 | mcl_accurate_map (mcl) | T2 | 3 | 0.27 | 0.14 | 0.19 | 0 | fail |
| 3 | mcl_accurate_map (mcl) | T3 | 3 | 0.20 | 0.10 | 0.20 | 0 | fail |
| 2 | wall_heading (heading_snap) | T1 | 2 | 0.16 | 0.12 | 0.19 | 0 | pass |
| 2 | wall_heading (heading_snap) | T2 | 3 | 0.19 | 0.19 | 0.26 | 0 | pass |
| 2 | wall_heading (heading_snap) | T3 | 3 | 0.10 | 0.12 | 0.22 | 0 | pass |
| 4 | mcl_slam_map (mcl) | T1 | 3 | 0.24 | 0.16 | 0.29 | 0 | pass |
| 4 | mcl_slam_map (mcl) | T2 | 4 | 1.85 | 0.24 | 0.34 | 2 | fail |
| 4 | mcl_slam_map (mcl) | T3 | 3 | 0.54 | 0.60 | 0.70 | 0 | pass |
| 5 | amcl_slam_map (amcl) | T1 | 2 | 0.20 | 0.18 | 0.29 | 0 | pass |
| 5 | amcl_slam_map (amcl) | T3 | 3 | 0.41 | 0.58 | 0.68 | 0 | pass |
| 7 | ndt_slam_map (icp_map) | T1 | 4 | 0.27 | 0.14 | 0.23 | 0 | fail |
| 7 | ndt_slam_map (icp_map) | T3 | 5 | 0.53 | 0.67 | 0.84 | 0 | pass |

Not modelled: runaways from scan matching against a distorted SLAM map (block 4/5 T2), NDT (block 7 uses icp_map as a stand-in).

## 4b. Hold-out flights

Flights the flight summary set aside (validation/data/holdout/): none of them is used in the fit or the replay. Each is flown in the sim with the fitted model; the real value holds if it falls between the 5th and 95th percentile of the simulated flights.

| Check | Real | Sim median | Sim 5-95 % | Percentile | Result |
|---|---|---|---|---|---|
| 2026-12-18 13:07 drone 6, wall_heading, T1: landing error (m) | 0.502 | 0.118 | 0.046 to 0.253 | 100.0 | shifts |
| 2026-12-18 14:28 drone 6, amcl_slam_map, T1: landing error (m) | 0.236 | 0.179 | 0.037 to 0.33 | 67.5 | holds |
| 2026-12-18 17:43 drone 8, mcl_slam_map, T2: landing error (m), fleet model | 1.585 | 0.279 | 0.074 to 0.503 | 100.0 | known gap |
| 15 Dec rectangle (drone 8): closure, takeoff to landing (m), fleet model | 0.984 | 0.186 | 0.058 to 0.393 | 100.0 | shifts |
| 15 Dec rectangle (drone 8): sideways minus forward scale error, fleet model | -0.014 | 0.051 | -0.064 to 0.134 | 12.5 | holds |
| 15 Dec rectangle (drone 8): overall scale error, fleet model | 0.11 | 0.028 | -0.031 to 0.08 | 100.0 | not judged |
| hover drift over the first 6 s (cm), real median of 68 flights | 6.0 | 5.6 | 3.0 to 8.9 | 62.5 | holds |

15 Dec rectangle as flown (Vicon stops): legs [4.988, 6.771, 4.865, 6.835] m against 5.5 / 7.5 / 5.5 / 7.5 commanded; forward scale error +0.117, sideways +0.102.

- SENS_FLOW_SCALE on this flight is not recorded; the fitted value is for SENS 0.90, and the error moves about 1.5 x the SENS change, so a different setting explains it

## 5. Statistics

Score over 4 seeds: mean 15.5, sd 6.4. To tell two configurations apart to within 1 point (95 % CI, paired seeds) needs about 155 seeds; within 2 points, about 39. Use `compare` for paired differences with CIs.

## 6. Unmeasured assumptions

Config values still marked [assume]; measure these on the real drone or venue:

- `sim.camera_hz`: AprilTag detection rate on the ESP32-S3 core 1 [assume]
- `arena.wall_height`: 2.0 m walls [booklet]; thickness [assume]
- `arena.wall_thickness`: 2.0 m walls [booklet]; thickness [assume]
- `arena.unknown_walls`: "unknown number of inner walls" [booklet] -> range [assume]
- `arena.pillars`: [assume]
- `arena.net_detect_prob`: ToF return probability off netting [assume]
- `arena.floor_poor_texture_frac`: fraction of floor where optical flow degrades [assume]
- `drone.radius`: collision radius (30 cm box max [booklet]) [assume]
- `drone.hover_endurance_s`: hover time to battery-critical [assume: MEASURE THIS]
- `drone.turbulence_acc`: OU acceleration disturbance std [m/s^2] [assume]
- `drone.placement_pos_sigma`: hand placement in Start Area [assume]
- `tof.noise_a`: range std = a + b*d [assume; fits ~5 cm wall spread]
- `tof.noise_b`: range std = a + b*d [assume; fits ~5 cm wall spread]
- `camera.pitch_deg`: camera tilt below horizontal [assume: set to your mount]
- `camera.exposure_s`: [assume]
- `comms.wall_loss_db`: board wall at 2.4 GHz [assume ~3-5 dB]
- `comms.landed_loss_db`: antenna near the floor (Fresnel-zone blockage) [assume]
- `comms.interference_dbm`: in-band interference level (venue, other teams) [assume]
- `comms.ext_busy_frac`: airtime used by other 2.4 GHz traffic [assume]
