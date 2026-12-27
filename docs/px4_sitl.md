# PX4 SITL mode

The fast sim flies every drone with its own copy of a PX4-like cascade. This mode instead runs the
real PX4 firmware, one process per drone, on the sim's quad physics and sensors. PX4's own EKF2,
position controller, commander and failsafe logic then decide what the drone does. Use it to check
failsafes such as S-1 on a few drones. It is not a replacement for `mc`/`record`: a run is one
PX4 process per drone in lockstep, about 2x faster than real time with 3 drones and about real time
with 5 on a 4-core machine.

The fast sim, its configs and the 36 metrics are untouched; nothing outside `safmc_sim/px4sitl/`
imports this mode.

## Setup (once)

```
python -m safmc_sim.px4sitl setup
```

One command does everything. It first lists what it will download, where it will put it and what is
already there, and does nothing until you answer `y`:

1. gets PX4 v1.16.0 (the version on drone 6) from PX4's official repository;
2. applies the one fix in `px4_patches/`;
3. makes a separate Python environment with PX4's build packages, pymavlink and pyulog;
4. builds PX4 for SITL and remembers where it is.

It takes a few minutes, downloads about 0.5 GB and uses about 2 GB, all in `~/.safmc`. The simulator's own
Python packages don't change. If git, cmake, ninja or a C++ compiler is missing, it names them and asks
before it installs them. You can run it again at any time: it skips what is done and carries on from where
it stopped. To undo it, delete `~/.safmc`.

If you skip this step, the first `run` or `suite` offers to do it.

| option | what it does |
|---|---|
| `--dry-run` | only says what it would do |
| `--yes` | downloads and builds without asking (still never installs system tools by itself) |
| `--dir FOLDER` | puts PX4 somewhere else |

**Where it has been tried.** From an empty folder on Ubuntu 24.04 (x86-64). The Mac path follows PX4's own
v1.16 guide but **has not been tried on a Mac**. If the build fails on Apple silicon, PX4's guide says to
[open the Terminal with Rosetta](https://docs.px4.io/v1.16/en/dev_setup/dev_env_mac) and run it there. On
Windows, use WSL2.

**Your own PX4 build.** Set `PX4_DIR` to its folder (or pass `--px4`), apply `px4_patches/*.patch`, and
install `requirements-sitl.txt` in the simulator's Python. It wins over the one `setup` made.

**Why not a ready-made PX4?** PX4 publishes ready-built SITL packages and Docker images only for versions
newer than v1.16.0. Drone 6 flies v1.16.0 and needs the fix below, so a ready-made one would test other
firmware.

Why the patch: stock v1.16.0 never starts optical flow fusion when `EKF2_HGT_REF=2` (range
height) and there is no GPS, so a flow-only drone has no position and PX4 refuses Offboard. PX4
fixed this upstream in commit 75f9a32 on `release/1.16` (issue 25248). The team's firmware carries
its own fix for the same thing; the upstream one stands in for it here.

## Commands

```
python -m safmc_sim.px4sitl setup                       # once: get and build PX4
python -m safmc_sim.px4sitl check                       # PX4 build, flow fix, pymavlink
python -m safmc_sim.px4sitl list                        # scenarios
python -m safmc_sim.px4sitl run --scenario s1_force_disarm --drones 3
python -m safmc_sim.px4sitl run --scenario s1_router_off --param NAV_DLL_ACT=6 --param COM_DL_LOSS_T=5
python -m safmc_sim.px4sitl suite --drones 3            # every scenario below, about 5 min
```

Each run writes `results/px4sitl/<time>_<scenario>/`:

- `report.md`: PX4 against the sim's own controller, per drone: motors off after, on the floor
  after, drift, PX4 modes and messages, and the step response.
- `summary.json`, `sim_compare.json`, `trace.csv` (20 Hz truth, PX4's estimate, mode, thrust,
  armed), `events.jsonl` (commands, PX4 status text, mode changes).
- `px4_<i>/px4.log` and PX4's own `.ulg` logs (Flight Review, pyulog).

`--no-compare` skips the matching fast-sim run. `--config`/`--set` change the sim side
(drag, turbulence, odometry errors) the same way as the main CLI. `pytest` runs the physics and
frame tests without PX4; `PX4_SITL_TEST=1 pytest tests/test_px4sitl.py` also flies one drone.

## What is wired to what

```
sim quad physics (safmc_sim/px4sitl/quad.py, 250 Hz)
  HIL_SENSOR (IMU, baro), DISTANCE_SENSOR (ToF down), HIL_OPTICAL_FLOW, RC_CHANNELS
      --TCP 4560+i, lockstep-->  PX4 SITL (bin/px4 -i i, airframe 10016_none_iris)
  <--HIL_ACTUATOR_CONTROLS (4 motors)--
ESP32 stand-in (runner.EspBrain)  --UDP 14580+i-->  PX4 MAVLink "Onboard" port
  20 Hz SET_POSITION_TARGET_LOCAL_NED, 1 Hz heartbeat, arm, mode, forced disarm,
  and the laptop's GCS heartbeat relayed while the router is up
```

PX4 gets drone 6's parameters: `safmc_sim/px4sitl/params/drone6_v1.16.0_flow_only.params`, 594
values taken from drone 6's 17 Dec flow-only flight log (EKF2, MPC, MC rate/attitude, COM_/NAV_
failsafes, CA rotor geometry, flow sensor, RC mapping). SITL's startup scripts overwrite some of
them with `param set-default`, so the runner sets those 56 again over MAVLink and then reads back
every parameter; each report states "0 differ". Re-extract from another log with
`python -c "from safmc_sim.px4sitl.params import *; extract_from_ulog('log.ulg', 'out.params', 'note')"` (needs pyulog).

## Scenarios

| scenario | what happens | what it checks |
|---|---|---|
| `step` | take off, hover, 1.5 m move | PX4's position controller against the sim's |
| `s1_router_off` | router off, ESP keeps flying its last setpoint | today's behaviour |
| `s1_router_off_esp_bridge` | router off, ESP stops sending setpoints | PX4 offboard loss |
| `s1_force_disarm` | ESP sees the laptop link drop (0.5 s) and sends a forced disarm | proposed S-1 fix |
| `s1_px4_dll_disarm` | `NAV_DLL_ACT=6`, `COM_DL_LOSS_T=5` | PX4-only S-1 fix |
| `s7_esp_freeze` | one ESP stops (no setpoints, no heartbeat), RC on | S-7 |
| `s7_esp_freeze_no_rc` | same with no RC transmitter | S-7 without RC |
| `flow_loss` / `flow_loss_long` | flow quality 0 for 3 s / 10 s on one drone | dead reckoning |
| `battery` | one drone's simulated battery runs down in 40 s | low-battery failsafe |
| `kill` | RC kill switch (channel 7) on one drone | S-2 |
| `rc_loss` | one RC receiver stops sending | RC-loss failsafe |

## Results (3 drones, seed 0, 18 Dec 2026)

| scenario | PX4 | sim's own controller |
|---|---|---|
| S-1, ESP keeps flying | no failsafe: all keep hovering in Offboard | same |
| S-1, ESP stops setpoints | Offboard lost after 1 s, then Position mode; holds within 9 cm | keeps flying (not modelled) |
| S-1, ESP forced disarm | motors off 0.6 s after router off, on the floor at 0.84 s (falls 0.5 m at about 2.8 m/s), drift under 8 cm; same with 5 drones | not modelled |
| S-1, `NAV_DLL_ACT=6` | motors off 6.8 s after, PX4's 5 s minimum plus the heartbeat gap | not modelled |
| S-7, RC on | Offboard lost after 1 s, Position mode, holds within 4 cm | not modelled |
| S-7, no RC | Position mode cannot run, PX4 descends: on the floor 2.6 s, auto-disarm 9 s | not modelled |
| flow loss 3 s | keeps flying on dead reckoning, drift 1 cm, no failsafe | lands after 1.5 s (on the floor 2.2 s, drift 0.65 m) |
| flow loss 10 s | dead reckoning for 5 s (`EKF2_NOAID_TOUT`), then Altitude mode and drifts about 1.7 m; when flow returns it goes back to Offboard but its position is about 1 m off | lands after 1.5 s |
| battery | warns at low and critical, never lands (`COM_LOW_BAT_ACT 0`) | lands at 8 % |
| kill switch | motors off 0.12 s, on the floor 0.36 s | not modelled |
| RC loss | flight termination after `COM_RC_LOSS_T` 0.5 s: motors off 0.7 s, on the floor 0.95 s | not modelled |

**Flown again on 27 Dec 2026**, once with a full PX4 clone and once with the copy `setup` makes: every
scenario ended the same way, with the same modes and failsafes and the times above within 0.3 s. Drift is
not repeatable to the centimetre, even with the same seed, because PX4 runs as a separate process: over
four runs the 3 s flow loss drifted 2 to 12 cm, and over three runs the 10 s one drifted 0.6 to 1.0 m.

Step response (1.5 m, three drones): PX4 reaches 90 % in 2.3-2.4 s with 2-12 cm overshoot and peaks
at 0.80-0.86 m/s; the sim's cascade takes 2.27 s with 4-16 cm and 0.79-0.84 m/s. PX4's estimate
reads 4-5 cm long after the move (2 % flow over-read with `SENS_FLOW_SCALE`).

How PX4 differs from the sim's controller:

- PX4 has failsafes the sim does not model at all: offboard loss to Position mode, the RC-loss
  termination, the kill switch, data-link loss and the descent when no mode is usable.
- On flow loss PX4 keeps flying for 5 s and then hands over to Altitude mode; the sim lands after
  1.5 s. A long dropout in PX4 leaves the drone about 1 m off its believed position.
- On low battery drone 6's params only warn; the sim lands at 8 %.
- With drone 6's params, losing the RC receiver in Offboard terminates the flight:
  `NAV_RCL_ACT 5` with `COM_RCL_EXCEPT 0`. `CBRK_FLIGHTTERM` only blocks the failure detector's
  termination, not this one.

## Assumptions

- Airframe: PX4's `none_iris` SITL airframe with drone 6's parameters on top. Drone 8's parameters
  are not in the repo; it is assumed to match drone 6.
- Physics: mass 0.40 kg, rotor arm 0.08 m on the `CA_ROTOR` layout, inertia (1.6, 1.6, 3.0) g m²,
  motor time constant 20 ms, prop drag-torque ratio 0.015 m, linear drag 0.35/s (sim's
  `drone.drag`), turbulence 0.12 m/s² (sim's `drone.turbulence_acc`), thrust scaled so
  `MPC_THR_HOVER` 0.13 hovers. None of these is measured.
- Sensors: gyro bias as the sim's `odom.gyro_bias_sigma_dps`, flow over-reads 2 %, flow noise
  0.01 rad/s, ToF noise 5 mm and 3 cm above the floor, flow valid at any height; no compass, GPS
  or external vision (`EKF2_EV_CTRL 0`). Drones start exactly where placed.
- ESP32: arms in Offboard, sends 20 Hz position setpoints and a 1 Hz heartbeat, and relays the
  laptop's GCS heartbeat while the router is up. In `force_disarm` it notices the router drop after
  0.5 s. This is a model of the ESP behaviour each scenario names, not the ESP firmware.
- RC: a transmitter is on with sticks centred and the mode switch on slot 4. RC loss means the
  receiver stops sending; a receiver set to hold its last values would behave differently.
- Battery: PX4's simulated battery drains linearly while armed; the sim's drains while airborne.
- Each drone talks to its own PX4; there is no radio model between them in this mode.

## Layout

- `safmc_sim/px4sitl/quad.py`: rigid-body quad, motors and sensors (NED, FRD).
- `bridge.py`: MAVLink links, PX4 process, lockstep stepping, sim-frame to PX4-frame conversion.
- `runner.py`: scenarios, the ESP stand-in, recording and outcome measures.
- `compare.py`: the same timeline on the fast sim's `dynamics.Swarm`.
- `report.py`, `params.py`, `__main__.py`.
- `install.py`: the `setup` command, and finding the PX4 it made.
- `px4_patches/`: the EKF2 fix.
