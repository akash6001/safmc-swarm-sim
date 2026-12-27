# How well the simulator matches real flights

```
python -m safmc_sim validate            # about 18 minutes on 4 cores
python -m safmc_sim validate --quick    # a short version
```

This runs every check below and writes `results/validation/<date>_<time>/report.md`. It also refits the drone
model and rewrites `configs/fitted/l1.yaml`; add `--no-refit` to leave that file alone. Past reports are in
[validation/reports/](../validation/reports/).

## The result on 27 Dec 2026

23 checks pass, 6 fail and 1 is unclear. Of the six comparisons with flights kept out of the fit, 4 hold, 1 is a
known gap (the T2 runaway below) and 1 is off (drone 8's rectangle).

| Check | What it compares | Result |
|---|---|---|
| Simulator rules | the booklet's two scoring examples (22 and 18 points), no flying through walls, no flat batteries in the air, height, run time, take-off groups, same seed gives the same result | all 9 pass |
| Lab rectangle | landing error and map matching, against drone 8's logbook from 3-4 Dec | 3 of 4 pass |
| Flight replay | landing error of each Vicon test group, flown again in a copy of that room | 11 of 17 pass, 5 fail, 1 unclear |
| Flights kept out of the fit | four real flights, compared with the range of simulated ones | 4 of 6 comparisons hold |

The lab check that fails is how often a new scan is accepted as matching the last one: 73 % in the simulator
against 50-70 %.

### Flight replay, by method

A group passes if the simulator's median landing error is within 8 cm, or 40 %, of the real one. *T1*, *T2* and
*T3* are the test targets. *Unclear* means there are too few real flights to tell.

| Method the drone used | Passes | Doesn't |
|---|---|---|
| Optical flow only | T1 (twice), T3 | T2 unclear: 0.26 m simulated, 0.14 m real |
| Wall heading (`fw_heading`) | T1, T2, T3 | |
| MCL, accurate map (`fw_mcl`) | T1 | T2, T3: the simulator lands closer than the real drone |
| MCL, SLAM map (`fw_mcl`) | T3 | T1: too far off. T2: the real runaways are missing |
| AMCL, SLAM map (`fw_amcl`) | T1 | T3: too far off |
| NDT, SLAM map (`fw_ndt`) | T1, T3 | |

Most groups have only 2 to 6 real flights. ICP isn't judged, because the drone flew it twice and accepted no fix.

## The drones' own localisation code

`fw_heading`, `fw_mcl`, `fw_amcl`, `fw_icp` and `fw_ndt` copy the ESP32 code flown on 17-18 Dec
(`urex-nanoslam`, branch `localisation-tests`), including how PX4 follows the position fixes. The simulator's
simpler versions (`mcl`, `amcl`, `icp_map`) are still the default. To use the drones' version, put this in a
swarm config:

```
loc:
  hybrid_known: fw_amcl
```

## The drone model

The drone's errors (flow scale, heading, placement and hover wobble) are fitted from the Vicon flights and saved
in `configs/fitted/l1.yaml`. Each simulated drone draws its own values. All the fitted flights come from drone 6,
so the spread between drones is widened as a guess until another drone's logs are added.

To rebuild the data from raw logs: `python -m safmc_sim flights build --vicon DIR --ulog DIR`.

## Known gaps

**Don't rely on the simulator for these:**

- **MCL and AMCL along a single wall.** On 18 Dec both flew 3-4 m past T2, because the position fix stuck
  1.5-1.7 m along the wall. The simulated version doesn't stick. The raw distance scans of runs 26, 29 and 36
  are needed to find out why.
- **Long legs on optical flow alone.** Drone 8's 15 Dec rectangle drifted 0.98 m in 166 s, where the simulator
  drifts 0.06-0.39 m.
- **Radio range in the venue.** Messages are simulated one by one, but the flight logs hold no radio data, so the
  channel settings come from the literature or are guesses ([radio.md](radio.md) lists them).

**What limits the numbers:**

- **Mostly one drone.** Drone 6 flew every fitted flight. Drone 8 has three Vicon flights, all kept out of the fit.
  Calibrate `SENS_FLOW_SCALE` on every drone: the error crosses zero near 0.886 on drone 6. The Vicon room is gone,
  so use tape: fly a marked 5 m course forward and sideways with PX4 logging on, and measure each landing.
- **The venue is unknown.** Radio walls, 2.4 GHz traffic and floor texture can't be measured before the
  competition. Compare strategies on `venue_stress.yaml` too, and pick one that keeps its lead on both. On ten
  fields on 27 Dec, `zone_split` scored about the same on both (18.6 and 18.8), but 0.8 drones a mission crashed in
  the harsh venue, and none on the default.
- **The floor in the distance readings.** Drone 8's recordings show no floor at all, and why isn't known. A matte
  competition floor could differ. The effect on maps should be small, because the map only uses rows 2-5 of the
  sensor, at least two of them within 10 cm of each other, up to 2.5 m
  ([report](../validation/reports/2026-12-19_tof_floor.md),
  [map rule](../validation/reports/2026-12-25_tof_map_column.md)).
- **Simplified flying.** Every drone flies level at one height, which is the team's plan too. Markers always decode
  once they are large and sharp enough. A lost drone on the S-1 failsafe isn't simulated.
- **Battery.** From the PX4 logs a drone reaches the critical level after about 562 s, so most land shortly before the
  10-minute limit ([model.md](model.md#hover-endurance)).

**Still to decide:** the camera angle and the marker design. The validation report ends with every value that is
still a guess.
