"""Configuration: every tunable number in the simulator lives here.

Values are grouped by subsystem. Each default carries a short note on where it
comes from:
  [booklet]  SAFMC 2027 Category Swarm Challenge Booklet v1.0 (21 Sep 2026)
  [urex]     Maxwell Guico, UREx report (NanoSLAM on ESP32-S3), Nov 2026
  [lab]      team logbook / drone 8 notes (Dec 2026)
  [ds]       component datasheet (VL53L5CX DS13754, ESP32-S3 datasheet v2.x)
  [px4]      PX4 v1.15 parameter defaults
  [lit]      peer-reviewed literature (see README for references)
  [assume]   assumption - measure on your own drone / venue and override

Load order: DEFAULTS <- JSON/YAML file(s) <- --set key=value overrides.
Unknown keys and values of the wrong kind raise a ConfigError, so typos do not silently
do nothing. Settings that nothing reads any more (UNUSED) give a warning.
"""
from __future__ import annotations

import copy
import difflib
import json
import math
import numbers
import os
import warnings
from typing import Any

DEFAULTS: dict[str, Any] = {
    "seed": 0,                 # noise seed (sensors, comms, dynamics)
    "arena_seed": None,        # arena layout seed; None -> same as seed
    "sim": {
        "dt": 1 / 30,          # physics + PX4 control step [s]
        "mission_time_s": 600.0,   # 10 min run limit [booklet 3.3.1, UREx 1.1]
        "tof_hz": 15.0,        # 8x8 ToF frame rate [urex 3.3.2, ds: 15 Hz max at 8x8]
        "camera_hz": 5.0,      # AprilTag detection rate on the ESP32-S3 core 1 [assume]
        "decision_hz": 5.0,    # onboard mission/behaviour loop
        "comms_hz": 20.0,      # radio scheduler tick
        "replay_hz": 4.0,      # frames stored for the HTML replay (0 = off)
        "record_replay": False,
        "stop_when_all_landed": True,
    },
    "arena": {
        # Perimeter wall interpretation. The diagram draws the orange 2.0 m perimeter
        # wall only around the Unknown Search Area (top/left/right); text says "perimeter
        # wall on three sides, netting on all sides". "as_drawn" = walls only around the
        # Unknown Search Area, netting elsewhere. "full" = walls on left, right and far
        # side of the whole field. [booklet 3.2]
        "perimeter_mode": "as_drawn",
        "field_w": 18.0, "field_h": 18.0,          # [booklet]
        "start_depth": 5.0,                        # Start Area 18 x 5 [booklet]
        "band_depth": 6.5,                         # Known 11 x 6.5, VRA 7 x 6.5 [booklet]
        "known_w": 11.0,                           # [booklet]
        "wall_height": 2.0, "wall_thickness": 0.10,  # 2.0 m walls [booklet]; thickness [assume]
        "layout_jitter_m": 0.3,    # inner-wall positions are "not given" -> jitter around the diagram [booklet 3.2]
        "doorway_center_x": [2.5, 3.5],  # diagram: doorway ~2.0-4.0 m from the left wall
        "doorway_width": [2.0, 2.5],     # walls gap >= 2 m [booklet]
        "unknown_walls": [1, 4],         # "unknown number of inner walls" [booklet] -> range [assume]
        "unknown_wall_len": [1.5, 5.0],
        "unknown_wall_attached_p": 0.6,
        "unknown_wall_angles": "axis",   # "axis" or "any" (non-Manhattan walls)
        "wall_gap_min": 2.0,             # [booklet table + legend]
        "pillars": [2, 6],               # [assume]
        "pillar_radius": 0.15, "pillar_base_radius": 0.25, "pillar_base_height": 0.15,  # [booklet]
        "pillar_gap_min": 1.0,     # table says >=1 m, diagram legend says >=1.5 m [booklet]
        "n_regular": [2, 4],       # teams supply 4 regular markers [booklet 3.3.3]
        "n_bonus": [1, 4],         # 4 bonus markers; >=1 in Unknown area [booklet 3.3.8]
        "n_fire": [1, 4],          # 4 fire markers; >=1 in Unknown area [booklet]
        "p_regular_in_unknown": 0.25,
        "p_bonus_in_unknown": 0.8,  # "harder to rescue" regions [booklet 3.3.3]
        "p_fire_near_victim": 0.5,  # fire placed within 2.5 m of a victim
        "p_comms_both_unknown": 0.5,
        "target_wall_clearance": 0.35,
        "target_min_spacing": 0.6,
        "net_detect_prob": 0.15,    # ToF return probability off netting [assume]
        "marker": {                 # team-designed markers: <=30x30x100 cm, <1 kg [booklet]
            "footprint": 0.30,
            "height": 0.30,         # >= flight_alt - 0.15 makes the marker a ToF obstacle
            "tag_size": 0.20,       # printed AprilTag edge [m] (black square)
            "tag_faces": "top",     # "top" (facing up), "sides" (4 vertical faces) or "both"
        },
        "floor_poor_texture_frac": 0.0,  # fraction of floor where optical flow degrades [assume]
        "prior_error_report": True,
    },
    "drone": {
        "radius": 0.13,            # collision radius (30 cm box max [booklet]) [assume]
        "flight_alt": 0.5,         # cruise altitude [lab: 0.5 m]; max 1.4 m [booklet]
        "hover_endurance_s": 611.0,  # full-to-empty in the sim battery; lands at 0.92x = 562 s, the time to
                                   # PX4 critical fitted from 49 flights [logs: flights battery]
        "endurance_spread": 0.05,  # per-pack variation (fraction)
        "speed_power_coeff": 0.05, # extra power fraction per (m/s)^2
        "battery_land_frac": 0.08, # PX4 critical-battery failsafe -> land in place
        "drag": 0.35,              # linear rotor drag [1/s] (small quad) [lit: Faessler 2018]
        "turbulence_acc": 0.12,    # OU acceleration disturbance std [m/s^2] [assume]
        "turbulence_tau": 0.5,
        "tau_att": 0.08,           # attitude/thrust response time constant [s]
        "touchdown_slide_sigma": 0.05,  # slide after touchdown [lab: PX4 slides ~3 s before disarm]
        "touchdown_slide_big_p": 0.05,  # probability of a big slide (sigma x4)
        "landed_height": 0.08,
        "body_height": 0.08,
        "crash_on_contact_p": 0.8,  # chance that one drone-drone contact brings both down (rolled once per contact)
        "wall_contact_margin": 0.02,
        "placement_pos_sigma": 0.03,   # hand placement in Start Area [assume]
        "placement_yaw_sigma_deg": 2.0,  # [lab: 16 deg error once crashed a flight]
        "takeoff_hold_s": 2.0,
        "land_detect_s": 1.5,
        "crashed_count_as_landed": False,
    },
    "px4": {   # PX4 v1.15 multicopter position control defaults [px4]; override with a .params file
        "params_file": None,
        "MPC_XY_P": 0.95,
        "MPC_XY_VEL_P_ACC": 1.8,
        "MPC_XY_VEL_I_ACC": 0.4,
        "MPC_XY_VEL_D_ACC": 0.2,
        "MPC_XY_VEL_MAX": 1.0,     # [lab] raise from 0.4 to 1.0 before fast flights
        "MPC_TILTMAX_AIR": 45.0,
        "MPC_ACC_HOR": 3.0,
        "MPC_TKO_SPEED": 1.5,
        "MPC_LAND_SPEED": 0.7,
    },
    "odom": {  # PX4 EKF2 optical flow + rangefinder + gyro, no compass [urex 3.2.1]
        "scale_mean": 0.02,        # flow over-reads distance 2-3 % [urex 4.4]
        "scale_sigma": 0.01,
        "scale_side_mean": 0.0,    # extra scale error on the sideways axis (drone 6: +5.5 % over forward)
        "scale_side_sigma": 0.0,   # drone-to-drone spread of that extra; 0 = same for every drone
        "vel_noise": 0.02,         # coloured velocity noise std [m/s] (calibrated vs lab landing errors)
        "vel_noise_tau": 0.6,
        "gyro_bias_sigma_dps": 0.012,  # heading drift < 0.03 deg/s [urex 5.2]
        "gyro_rw_dps_sqrt_s": 0.003,
        "reset_rate_hz": 0.0,      # PX4 position resets per second (drone 8 after crash: 2-6/flight) [lab]
        "reset_sigma": 0.03,       # residual jump left after the ESP32 removes the reset step
        "dropout_rate_hz": 0.08,   # flow dropout rate while over poor-texture floor
        "dropout_dur_s": [0.5, 3.0],
        "failsafe_after_s": 1.5,   # PX4 position-loss failsafe -> land in place
    },
    "tof": {   # 8 x VL53L5CX ring [urex 3.2.2]
        "max_range": 3.5,          # 8x8 at 15 Hz ranges to ~3.5 m [ds]
        "slam_cutoff": 2.5,        # firmware "no target" beyond 2.5 m [urex 3.3.2]
        "min_valid": 0.3,          # shorter readings are dropped (prop guards, frame) [urex scan.h]
        "map_min_rows": 2,         # centre rows that must be valid and agree in a map column [urex scan.h]
        "row_spread": 0.10,        # largest difference between those rows [m] [urex scan.h]
        "ring_radius": 0.039,      # [urex D.2]
        "fov_deg": 45.0,           # 45 x 45 deg per sensor [ds]
        "rows_used": [2, 3, 4, 5], # centre rows, ~horizontal [urex 3.3.2]
        "noise_a": 0.008, "noise_b": 0.012,   # range std = a + b*d [assume; fits ~5 cm wall spread]
        "p_full_range": 1.5,       # detection prob ~p_max up to this range
        "p_max": 0.97, "p_at_max": 0.25,
        "grazing_exp": 0.6,        # detection prob *= cos(incidence)^exp
        "outlier_p": 0.01,
        "self_hit_range": 0.0,     # >0 to simulate frame/leg returns
    },
    "tilt": {  # body tilt seen by the ToF ring (rows tip toward floor/ceiling) [PX4 logs, drone 6, 54 flights]
        "enabled": True,           # False = ring stays level (the old model)
        # tilt = atan(|a_thrust| / g) along the thrust acceleration (the dynamics' lagged PX4 acc), plus:
        "noise_deg": 0.22,         # attitude minus acceleration-setpoint tilt, rms per axis [PX4 logs]
        "noise_tau": 0.375,         # its correlation time [s] [PX4 logs]
        "trim_sigma_deg": 0.5,     # steady lean per flight, each body axis [PX4 logs: sd 0.53 roll / 0.47 pitch];
                                   # may be partly IMU level-calibration bias, so 0 is a fair lower bound
        "ceiling_height": None,    # m above the floor; None = no ceiling within ToF range [assume]
        # What a zone does when its centre ray meets the floor before anything else. Flight data (drone 8,
        # 39 --record-tof runs, ~250k 8x8 frames at 0.49 m): no floor returns at all, and the bottom row, whose
        # centre is 19.7 deg down (floor 1.25-1.7 m out), reads walls about as often as the other rows. The
        # floor neither returns nor hides the wall [validation/reports/2026-12-19_tof_floor.md]:
        #   "pass"    no return, and the zone sees what is beyond, as if there were no floor (fits the flights;
        #             same as a mirror-like floor at grazing incidence or a ring pitched up)
        #   "block"   no return, and the wall behind is hidden (a dark, matte floor; the bottom row would then
        #             return 3x less often than the middle rows, which the flights do not show)
        #   "grazing" the wall grazing law, detection * |sin e|^k (the 18 Dec model; the bottom row would
        #             return the floor in about half of all frames)
        #   "full"    detected like a wall seen head-on (also the ceiling)
        "floor_detect": "pass",
        "floor_grazing": None,     # old switch, read only when floor_detect is left at "pass": true = grazing,
                                   # false = full
    },
    "camera": {  # OV2640 on XIAO ESP32S3 Sense, AprilTag 36h11 [lab 7 Dec]
        "enabled": True,
        "width": 320, "height": 240,
        "fx": 186.84, "fy": 186.64,   # drone 8 calibration [lab]
        "pitch_deg": 40.0,         # camera tilt below horizontal [assume: set to your mount]
        "decimate": 2.0,           # quad_decimate [lab]
        # Minimum foreshortened tag side in pixels = px_per_decimate * decimate.
        # Fitted to the lab simulation: 12 cm floor tag ~0.55 m, 18 cm ~0.75 m (decimate 2.0),
        # 0.65 / 0.85-0.9 m (decimate 1.5), 0.45 m with 3 px blur. [lab]
        "px_per_decimate": 10.3,
        "blur_gain": 1.5,          # +1.5 px threshold per px of motion blur [lab]
        "exposure_s": 0.02,        # [assume]
        "p_detect_max": 0.9,
        "confirm_n": 2,            # detections needed (TAG_CONFIRMED) [lab]
        "confirm_window_s": 2.0,
        "rel_noise_a": 0.03, "rel_noise_b": 0.04,  # relative position noise std = a + b*range
        "max_range": 4.0,
    },
    "uwb": {   # optional hardware (not on the current drone) [lit: Mueller 2015; Pourjabar 2023]
        "enabled": False,
        "anchors": [[1.0, 1.0, 1.5], [17.0, 1.0, 1.5], [1.0, 4.5, 1.5], [17.0, 4.5, 1.5],
                    [0.3, 11.2, 1.5], [10.7, 11.2, 1.5], [17.7, 11.2, 1.5]],
        "rate_hz": 10.0,           # ranges per drone per second (round-robin over anchors)
        "sigma_los": 0.05,
        "nlos_bias_per_wall": 0.25, "nlos_sigma": 0.15,
        "max_range": 25.0, "nlos_drop_p": 0.2,
        "landed_drones_as_anchors": True,   # Land & Localize [lit: Pourjabar 2023]
        "landed_anchor_extra_sigma": 0.10,
    },
    "loc": {
        # odom | nanoslam | mcl | amcl | icp_map | uwb_ekf | hybrid
        # as flown in the Vicon room: fw_heading | fw_mcl | fw_amcl | fw_icp | fw_ndt
        "method": "nanoslam",
        "heading_snap": False,     # Manhattan / orthogonal-wall heading correction [lit]
        "snap_gain": 0.25, "snap_max_err_deg": 8.0, "snap_min_line_m": 0.35,
        "hybrid_known": "amcl",    # hybrid: method used outside the Unknown Search Area
        "hybrid_unknown": "nanoslam",
    },
    "nanoslam": {  # [urex Table B.2, lab F2/F4/F5]
        "pose_interval_s": 1.0,
        "scan_window_s": 0.4,      # 5 ring snapshots over 400 ms [urex 3.3.1]
        "max_poses": 128,          # 64 baseline, 128 with incremental ICP [lab]
        "on_full": "stop",         # "stop" (as firmware) or "submap"
        "min_height": 0.30,        # no poses below 30 cm [lab F5]
        "optimise_every": 5,
        "gn_iters": 3,
        "max_newest_shift": 0.5,
        "icp_iters": 30,
        "corr_dist": 0.77, "inlier_dist": 0.15,
        "min_inlier_ratio": 0.5, "min_inliers": 15,
        "max_corr_m": 0.30, "max_corr_deg": 15.0,
        "degeneracy_ratio": 0.04,  # reject single-wall matches
        "loop_min_sep": 5, "loop_max_dist": 1.5, "loop_max_angle": 0.8,
        "odom_sigma_xy": 0.08, "odom_sigma_yaw_deg": 0.1,
        "icp_sigma_xy": 0.03, "icp_sigma_yaw_deg": 3.0,
        "icp_ms_per_match": 23.0,  # ESP32-S3 ICP time per match [urex 4.1]
        "solve_ms_per_pose": 4.5,  # solve 0.11-0.33 s at 18-60 poses [urex Table 4.1]
        "incremental": True,
        "collab": False,           # inter-drone loop closures from shared keyframes [lit: Niculescu 2025]
        "collab_sigma_xy": 0.06, "collab_sigma_yaw_deg": 3.0,
    },
    "mcl": {   # Monte Carlo localisation, likelihood field [lit: Dellaert 1999; Thrun 2005]
        "n_particles": 300,
        "rate_hz": 3.0,
        "beams": 32,
        "sigma_hit": 0.12, "z_hit": 0.85, "z_rand": 0.15,
        "alpha": [0.15, 0.05, 0.08, 0.02],  # odometry motion noise (rot/rot, rot/trans, trans/trans, trans/rot)
        "init_sigma_xy": 0.05, "init_sigma_yaw_deg": 2.0,
        "map_res": 0.05,
    },
    "amcl": {  # KLD-sampling [lit: Fox 2003], augmented MCL recovery [Thrun 2005]
        "min_particles": 100, "max_particles": 1000,
        "kld_err": 0.01, "kld_z": 2.326,   # ROS amcl defaults (kld_err 0.01, kld_z 0.99)
        "bin_xy": 0.25, "bin_yaw_deg": 10.0,
        "update_min_d": 0.2, "update_min_a_deg": 30.0,   # ROS amcl defaults
        "recovery_alpha_slow": 0.0, "recovery_alpha_fast": 0.0,
    },
    "icp_map": {   # scan-to-prior-map ICP (point-to-line) [lit: Censi 2008]
        "rate_hz": 2.0, "gain": 0.5,
        "min_inlier_ratio": 0.45, "min_inliers": 20,
        "max_corr_m": 0.5, "max_corr_deg": 10.0,
    },
    "firmware": {  # the drones' own localisation, fw_* methods (loc/firmware.py) [urex-nanoslam fc632ac]
        "flow_check": True,        # refuse fixes that disagree with flow-only odometry (added 18 Dec, after the block flights)
        "eva_noise": 0.32,         # EKF2_EVA_NOISE of the MCL/AMCL/ICP/NDT flights [rad]
        "eva_noise_heading": 0.05, # EKF2_EVA_NOISE of the wall-heading flights [rad]
    },
    "uwb_ekf": {"q_per_m": 0.03, "gate_chi2": 9.0},
    "map": {
        "res": 0.10,               # occupancy grid cell [m] (laptop map uses 0.05) [urex 3.3.4]
        "l_occ": 0.85, "l_free": -0.4, "l_clamp": 4.0,
        "column": "firmware",      # firmware: the drone's column rule (tof.map_min_rows, row_spread, 2.5 m cut);
                                   # any_row: median of whatever rows returned, out to tof.max_range (before 25 Dec)
        "clear_no_target": True,   # free space along no-target beams to slam_cutoff [urex fix 2]
        "use_prior": True,         # seed maps with the booklet diagram layout (approximate)
        "filter_teammates": True,  # do not mark ToF hits near broadcast teammate positions as walls
        "share": True, "share_period_s": 1.0,
        "plan_res": 0.20,
        "search_res": 0.20,
    },
    "comms": {
        # espnow | espnow_mesh | wifi_ap | none
        "protocol": "espnow",
        # packet: event-driven 802.11 CSMA/CA per frame (radio.py); analytic: per-tick airtime share (comms.py)
        "model": "packet",
        "phy_rate_mbps": 1.0,      # ESP-NOW default PHY rate 1 Mbps [Espressif ESP-NOW docs]
        "payload_max": 250,        # ESP-NOW v1.0 (v2.0: 1470 B from IDF 5.4)
        "tx_power_dbm": 15.0,      # ESP32-S3 up to +21 dBm (11b) [ds]; 15 dBm practical
        "pl0_db": 40.05,           # free-space loss at 1 m, 2.44 GHz
        "path_loss_exp": 2.0,      # COST-231 multi-wall: n~2 + explicit wall losses [lit]
        "wall_loss_db": 4.0,       # board wall at 2.4 GHz [assume ~3-5 dB]
        "shadow_sigma_db": 4.0,    # log-normal shadowing [lit: ITU-R P.1238]
        "shadow_tau_s": 2.0,
        "rician_k_db": 6.0,        # LOS small-scale fading; NLOS -> Rayleigh
        "antenna_sigma_db": 2.0,   # per-drone antenna placement/orientation loss [lab: XIAO antenna]
        "landed_loss_db": 6.0,     # antenna near the floor (Fresnel-zone blockage) [assume]
        "noise_floor_dbm": -95.0,
        "interference_dbm": -95.0, # in-band interference level (venue, other teams) [assume]
        "ext_busy_frac": 0.10,     # airtime used by other 2.4 GHz traffic [assume]
        "ext_burst_s": 0.0015,     # packet model: mean length of one sensed burst of that traffic (~1 Wi-Fi frame) [assume]
        "ext_hidden_frac": 0.02,   # packet model: share of time a source we cannot sense adds noise [assume]
        "ext_hidden_dbm": -85.0,   # packet model: its power at our receivers [assume]
        "ext_hidden_burst_s": 0.002,
        "fade_doppler_min_hz": 1.0,  # packet model: fading Doppler floor for static links (people moving) [assume]
        "fade_update_s": 0.005,    # packet model: fading update step
        "cw_min": None,            # packet model: None = PHY default (31 for 802.11b rates, 15 for OFDM)
        "cw_max": 1023,
        "cs_threshold_dbm": -82.0, # 802.11 carrier sense
        "sir_db": 10.0,
        "overhead_bytes": 43, "preamble_us": 192.0,
        "min_interpacket_s": 0.004,  # driver/send-callback overhead (~214 kbps measured) [Espressif FAQ]
        "queue_len": 40,
        "beacon_hz": 5.0, "beacon_bytes": 40,
        "mesh_ttl": 3, "mesh_jitter_s": 0.02,
        "ap_pos": [9.0, -0.3, 1.5],   # access point / GCS just outside the Start Area
        "ap_max_clients": 32,
        "ap_rate_mbps": 11.0,
        "retries": 4,
        "pl_update_s": 0.5,
        "msg_repeats": 3,          # repeat count for important broadcasts (targets, landings, locks)
    },
    "swarm": {
        "n_drones": 25,            # 10-25 [booklet]
        "start_spacing": 0.8,
        "start_rows": 3,
        "start_y0": 3.4,           # first row distance into the Start Area (toward the Known area)
        "group2_frac": 0.4,        # share of drones in take-off group 2 (max 2 groups) [booklet 3.3.2]
        "group2_time_s": 45.0,
        "takeoff_spread_s": 6.0,   # group spread must be <= 10 s [booklet]
    },
    "strategy": {
        "name": "hybrid",          # built-in: hybrid | frontier | sweep | wallfollow; or a folder in strategies/
        "path": None,              # explicit path to a strategy.py (overrides the strategies/<name>/ lookup)
        "params": {},              # free-form parameters for a plug-in strategy (its PARAMS give the defaults)
        "n_explorers": 8,          # hybrid: drones sent to the Unknown Search Area
        "explorer_group": 1,
        "explorers_can_land": True,
        "min_explorers_flying": 2,
        "lane_factor": 0.9,        # lane spacing = lane_factor * 2 * camera detection radius
        "search_radius_m": None,   # None -> from camera model
        "goal_spacing": 0.6,
        "teammate_penalty_m": 1.5,
        "cost_weight": 0.6,
        "replan_s": 3.0,
        "wf_side": "alternate",    # wall-follow side
        "wf_dist": 0.6,            # [lab default wall-follow distance]
        "end_when_done_cov": 0.97, # land everyone when coverage >= this and no open tasks
    },
    "nav": {
        "speed": 0.5,              # cruise speed while searching [m/s]
        "transit_speed": 0.7,      # speed for transits to targets / zones
        "lookahead_s": 0.6,
        "wall_margin": 0.30,       # planner clearance beyond drone radius
        "unknown_cost": 2.0,       # planning cost multiplier for unknown cells
        "goal_tol": 0.25,
        "doorway_rule": True,      # give way to drones already in the doorway
    },
    "avoid": {
        "d_stop": 0.35,            # stop if >= min_zones zones closer than this [m]
        "d_slow": 0.80,
        "d_repel": 0.50,
        "k_repel": 0.6,
        "d_emergency": 0.20,       # anything closer -> move straight away (safety layer)
        "min_zones": 2,            # single-zone triggers gave false aborts [lab]
        "sector_deg": 35.0,
        "inter_drone": "repulsive",  # none | repulsive | bvc
        "r_safe": 0.55,            # inter-drone separation target [m]
        "k_inter": 0.8,
        "neighbor_timeout_s": 1.5,
    },
    "tasks": {
        "allocation": "auction",   # auction | nearest | finder_lands | central
        "landing_mode": "visual",  # visual (re-detect tag before touchdown) | blind
        "land_offset_m": 0.45,     # planned landing distance from target (rule: <=1 m) [booklet]
        "land_hover_s": 1.0,
        "visual_search_s": 6.0,
        "lock_dist_m": 2.0,
        "claim_timeout_s": 8.0,
        "time_discount_s": 90.0,
        "extinguish_policy": "needed",   # needed (fires near known victims) | all
        "comms_link": True,
        "n_reporters": 2,          # drones that report the victim count (max 3 score) [booklet 3.4]
        "report_time_s": 500.0,    # when reporters commit to a count
        "report_min_count": 1,
        "report_slot_m": 0.30,     # reporter landing offsets from the zone centre (zone 2 x 2 m)
        "report_count_mode": "claimed",  # claimed | visual (count only visually confirmed landings)
        "fire_check_radius": 2.5,  # [booklet 3.3.3 rule 9]
        "require_area_explored_for_victim": True,  # only land on a victim once 2.5 m around it is searched [urex]
        "explored_frac_needed": 0.8,
        "battery_reserve_s": 25.0,  # land when remaining endurance below this
    },
    "compute": {   # onboard ESP32-S3 budget, see safmc_sim/compute.py (python -m safmc_sim compute)
        "enabled": True,           # False = old behaviour (only NanoSLAM's pass time modelled)
        "cores": 2, "cpu_mhz": 240.0,   # ESP32-S3 dual LX7 @ 240 MHz [ds]
        "speed_scale": 1.0,        # multiplies every cost below (calibrate against on-chip timings)
        # task -> [core, priority]; higher priority runs first on its core [assume: firmware layout]
        "tasks": {"radio": [0, 9], "tof": [0, 7], "comms": [0, 6], "loc": [0, 5], "decide": [0, 4],
                  "mapping": [0, 2], "camera": [1, 3], "slam": [1, 1]},
        "rx_queue_len": 32,        # ESP-NOW receive queue in the firmware [assume]
        # ToF read-out over I2C (VL53L5CX ULD): bytes per 8x8 frame with the outputs enabled,
        # ~16 ms per read at 400 kHz reported for a full frame (ST community) [assume: 700 B]
        "i2c_hz": 1.0e6, "i2c_buses": 2, "tof_frame_bytes": 700, "i2c_txn_overhead_ms": 0.2,
        "i2c_max_util": 0.9,
        # memory: XIAO ESP32S3 Sense, 512 KB SRAM, 8 MB octal PSRAM [ds]
        "sram_kb": 512, "sram_reserved_kb": 200,   # Wi-Fi/ESP-NOW, FreeRTOS, stacks, drivers [assume]
        "psram_kb": 8192,
        "lf_cell_bytes": 1,        # quantised likelihood field (as in Niculescu 2023)
        "occ_cell_bytes": 1,       # int8 log-odds
        "camera_fb_count": 2, "apriltag_bytes_per_px": 5.2,   # apriltag-esp32: 2.5 MB at SVGA [lit]
        "costs": {                 # microseconds at 240 MHz unless named otherwise; sources in compute.COST_SOURCES
            "decide_call_us": 300.0, "grid_cell_us": 0.02, "box_cell_us": 0.04, "dilate_op_us": 0.015,
            "edt_cell_us": 0.15, "dijkstra_cell_us": 2.5, "los_sample_us": 0.1, "ray_cell_us": 0.05,
            "beam_us": 0.3, "tof_sensor_frame_us": 300.0,
            "mcl_particle_beam_us": 0.35, "mcl_motion_particle_us": 1.2, "mcl_resample_particle_us": 0.4,
            "mcl_kld_particle_us": 0.5, "mcl_mean_particle_us": 0.3,
            "icp_point_iter_us": 2.9, "slam_scan_point_us": 0.5, "ekf_range_us": 50.0,
            "apriltag_us_per_dec_px": 2.7, "apriltag_us_per_px": 0.02, "apriltag_detection_ms": 2.0,
            "coverage_point_us": 0.4,
            "tx_msg_us": 150.0, "tx_byte_us": 1.0, "rx_msg_us": 100.0, "rx_byte_us": 0.5,
            "radio_frame_us": 60.0, "map_cell_us": 0.05,
            "mavlink_util": 0.01, "base_util": 0.03,
            "psram_factor_random": 1.6, "psram_factor_stream": 1.15,
        },
    },
}


class Cfg(dict):
    """dict with attribute access (cfg.nav.speed)."""

    def __getattr__(self, k):
        try:
            return self[k]
        except KeyError as e:
            raise AttributeError(k) from e

    def __setattr__(self, k, v):
        self[k] = v

    def __deepcopy__(self, memo):
        return Cfg({k: copy.deepcopy(v, memo) for k, v in self.items()})


def _wrap(d):
    if isinstance(d, dict):
        return Cfg({k: _wrap(v) for k, v in d.items()})
    if isinstance(d, list):
        return [_wrap(v) for v in d]
    return d


def _unwrap(d):
    if isinstance(d, dict):
        return {k: _unwrap(v) for k, v in d.items()}
    if isinstance(d, list):
        return [_unwrap(v) for v in d]
    return d


FREEFORM = {"strategy.params"}   # keys not checked here but against the strategy's PARAMS (make_config)

# Settings that take one of a few words.
_LOC = ("odom", "nanoslam", "mcl", "amcl", "icp_map", "uwb_ekf",
        "fw_heading", "fw_mcl", "fw_amcl", "fw_icp", "fw_ndt")
CHOICES = {
    "arena.perimeter_mode": ("as_drawn", "full"),
    "arena.unknown_wall_angles": ("axis", "any"),
    "arena.marker.tag_faces": ("top", "sides", "both"),
    "tilt.floor_detect": ("pass", "block", "grazing", "full"),
    "loc.method": _LOC + ("hybrid",), "loc.hybrid_known": _LOC, "loc.hybrid_unknown": _LOC,
    "nanoslam.on_full": ("stop", "submap"),
    "map.column": ("firmware", "any_row"),
    "comms.protocol": ("espnow", "espnow_mesh", "wifi_ap", "none"),
    "comms.model": ("packet", "analytic"),
    "avoid.inter_drone": ("none", "repulsive", "bvc"),
    "tasks.allocation": ("auction", "nearest", "finder_lands", "central"),
    "tasks.landing_mode": ("visual", "blind"),
    "tasks.extinguish_policy": ("needed", "all"),
    "tasks.report_count_mode": ("claimed", "visual"),
}
# Settings whose default is None: what else they may be.
OPTIONAL = {"arena_seed": 0, "px4.params_file": "", "strategy.path": "", "strategy.search_radius_m": 0.0,
            "tilt.ceiling_height": 0.0, "tilt.floor_grazing": False, "comms.cw_min": 0}
UNUSED = ("arena.prior_error_report", "px4.MPC_ACC_HOR", "tof.self_hit_range", "map.plan_res", "strategy.explorer_group",
          "strategy.search_radius_m", "strategy.end_when_done_cov", "strategy.wf_side")


class ConfigError(KeyError, ValueError):
    """A setting that doesn't exist or can't have that value."""

    def __str__(self):
        return str(self.args[0]) if self.args else ""


def _all_keys(d=None, prefix=""):
    out = []
    for k, v in (DEFAULTS if d is None else d).items():
        out.append(prefix + k)
        if isinstance(v, dict):
            out += _all_keys(v, prefix + k + ".")
    return out


def _unknown(key):
    keys = _all_keys()
    last = key.rsplit(".", 1)[-1]
    near = [k for k in keys if k.rsplit(".", 1)[-1] == last] or difflib.get_close_matches(key, keys, 3, 0.7)
    return ConfigError(f"unknown config key '{key}'" + (f" (did you mean {' or '.join(near[:3])}?)" if near else ""))


def check_value(key, v, default):
    """v as the setting `key` should hold it, or a ConfigError that says what it takes."""
    def no(what):
        return ConfigError(f"{key} must be {what}, not {v!r}")
    if key in FREEFORM:
        if not isinstance(v, dict):
            raise no("a set of named parameters")
        return v
    if default is None:
        if v is None:
            return None
        default = OPTIONAL.get(key)
    if key in CHOICES:
        v = "none" if v is None and "none" in CHOICES[key] else v      # parse_value reads none as None
        if v not in CHOICES[key]:
            raise no("one of " + ", ".join(CHOICES[key]))
        return v
    if isinstance(default, dict):
        if not isinstance(v, dict):
            raise ConfigError(f"{key} is a group of settings, so it can't be {v!r}; set one of them, "
                              f"like {key}.{next(iter(default), 'name')}")
        return {k: check_value(f"{key}.{k}", x, default[k]) for k, x in v.items()}
    if isinstance(default, bool):
        word = {"yes": True, "on": True, "true": True, "no": False, "off": False, "false": False}
        if isinstance(v, str) and v.lower() in word:
            return word[v.lower()]
        if isinstance(v, bool) or v in (0, 1):
            return bool(v)
        raise no("true or false")

    def number(x):
        return isinstance(x, numbers.Real) and not isinstance(x, bool) and x == x
    if isinstance(default, (int, float)):
        if not number(v):
            raise no("a number")
        return v
    if isinstance(default, str):
        if not isinstance(v, str):
            raise no("text")
        return v
    if isinstance(default, list):
        def fits(x, d):
            return isinstance(x, (list, tuple)) and all(fits(y, d[0]) for y in x) if isinstance(d, list) else number(x)
        if not fits(v, default):
            raise no(f"a list like {default}")
        if len(default) == 2 and key.split(".")[0] in ("arena", "odom") and (len(v) != 2 or v[0] > v[1]):
            raise no("[lowest, highest]")
    return v


def _check(cfg):
    for k, d in DEFAULTS.items():
        cfg[k] = check_value(k, cfg[k], d)
    for k in UNUSED:
        if get_dotted(cfg, k) != get_dotted(DEFAULTS, k):
            warnings.warn(f"the setting {k} has no effect in this simulator", stacklevel=3)
    return cfg


def deep_merge(base: dict, upd: dict, path: str = "") -> dict:
    for k, v in upd.items():
        p = f"{path}.{k}" if path else k
        if path in FREEFORM:
            base[k] = copy.deepcopy(v)
            continue
        if k not in base:
            raise _unknown(p)
        if isinstance(base[k], dict) and isinstance(v, dict):
            deep_merge(base[k], v, p)
        elif isinstance(base[k], dict):
            check_value(p, v, base[k])           # says that p is a group of settings
        else:
            base[k] = copy.deepcopy(v)
    return base


def parse_value(s: str):
    s = s.strip()
    low = s.lower()
    if low in ("true", "false"):
        return low == "true"
    if low in ("none", "null"):
        return None
    try:
        return json.loads(s)
    except Exception:
        pass
    try:
        return float(s)
    except ValueError:
        return s


def set_dotted(cfg: dict, key: str, value):
    parts = key.split(".")
    d = cfg
    for n, p in enumerate(parts[:-1]):
        if ".".join(parts[:n]) in FREEFORM and p not in d:
            d[p] = {}
        if p not in d or not isinstance(d[p], dict):
            raise _unknown(key)
        d = d[p]
    if parts[-1] not in d and ".".join(parts[:-1]) not in FREEFORM:
        raise _unknown(key)
    if isinstance(d.get(parts[-1]), dict) and key not in FREEFORM:
        if not isinstance(value, dict):
            check_value(key, value, d[parts[-1]])
        deep_merge(d[parts[-1]], value, key)
        return
    d[parts[-1]] = value


def get_dotted(cfg: dict, key: str):
    d = cfg
    for p in key.split("."):
        d = d[p]
    return d


def _strip_comments(d):
    if isinstance(d, dict):
        return {k: _strip_comments(v) for k, v in d.items() if not str(k).startswith("_")}
    return d


def load_file(path: str) -> dict:
    with open(path) as f:
        txt = f.read()
    if path.endswith((".yaml", ".yml")):
        import yaml  # optional dependency
        return _strip_comments(yaml.safe_load(txt) or {})
    return _strip_comments(json.loads(txt))


def read_px4_params(path: str) -> dict:
    """Read a QGroundControl .params file (tab separated: vehicle comp name value type)."""
    out = {}
    with open(path) as f:
        for line in f:
            if not line.strip() or line.startswith("#"):
                continue
            parts = line.split()
            if len(parts) >= 4:
                try:
                    out[parts[2]] = float(parts[3])
                except ValueError:
                    pass
    return out


def make_config(files: list[str] | None = None, overrides: dict | None = None,
                sets: list[str] | None = None, strategy_defaults: bool = True) -> Cfg:
    """DEFAULTS <- the strategy file's CONFIG <- config files <- overrides <- sets."""
    cfg = _build(copy.deepcopy(DEFAULTS), files, overrides, sets)
    if strategy_defaults:
        from .strategy_api import resolve_path, strategy_info
        path = resolve_path(_wrap(cfg))
        info = strategy_info(path) if path is not None else None
        extra = sorted(set(cfg["strategy"]["params"]) - set(info.params)) if info is not None else []
        if extra:
            raise ConfigError(f"strategy '{info.name}' has no parameter {', '.join(map(repr, extra))}; its PARAMS are "
                              f"{', '.join(info.params) or 'empty'}")
        sc = info.CONFIG if info is not None else {}
        if sc:
            base = copy.deepcopy(DEFAULTS)
            for k, v in sc.items():
                if "." in k:
                    set_dotted(base, k, copy.deepcopy(v))
                else:
                    deep_merge(base, {k: v})
            cfg = _build(base, files, overrides, sets)
    pf = cfg["px4"].get("params_file")
    if pf:
        if not os.path.exists(pf):
            raise ConfigError(f"px4.params_file: there is no file {pf}")
        params = read_px4_params(pf)
        for k in list(cfg["px4"].keys()):
            if k in params:
                cfg["px4"][k] = params[k]
    if cfg.get("arena_seed") is None:
        cfg["arena_seed"] = cfg["seed"]
    return _wrap(cfg)


def _build(cfg, files, overrides, sets):
    for f in files or []:
        deep_merge(cfg, load_file(f))
    if overrides:
        for k, v in overrides.items():
            if "." in k:
                set_dotted(cfg, k, v)
            else:
                deep_merge(cfg, {k: v})
    for s in sets or []:
        k, eq, v = s.partition("=")
        if not eq:
            raise ConfigError(f"--set takes KEY=VALUE, not {s!r}")
        set_dotted(cfg, k.strip(), parse_value(v))
    return _check(cfg)


def to_plain(cfg) -> dict:
    return _unwrap(cfg)


def deg(x):
    return math.radians(x)
