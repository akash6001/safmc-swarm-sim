# SAFMC 2027 Category Swarm simulator

A simulator of the SAFMC 2027 Category Swarm search-and-rescue mission, built around the team's
hardware: ESP32-S3, PX4 optical-flow odometry, a ring of eight VL53L5CX ToF sensors, an OV2640
AprilTag camera and the onboard NanoSLAM. Use it to compare swarm strategies and settings before
flight tests.

Every run is scored by the booklet's rules (Section 3.4) from the *true* final state of the field.
That shows the cost of each error: a drone that thinks it landed 0.8 m from a victim but is really
1.1 m away scores nothing.

How each part is modelled, the lab calibration, the limitations and the references are in
[docs/model.md](docs/model.md).

## Quick start

```
pip install -r requirements.txt          # Python >= 3.10; only numpy and scipy are required
python -m pytest tests/                   # unit and smoke tests, about 2 minutes

python -m safmc_sim strategy list
python -m safmc_sim record --strategy zone_split --swarm configs/swarm/quick.yaml
python -m safmc_sim review latest         # metric table and flags for the newest run
```

Open `replay.html` in any seed folder of the run to watch it.

## The workflow: strategy, swarm config, record, review

**Words.** What you design is a *strategy*. Each drone runs it as a small *state machine* (states
such as TRANSIT, SEARCH_ZONE, JOIN, LAND), so "state machine" is the right word for the per-drone
logic. The whole setup you test (strategy, localisation method such as NanoSLAM mapping with ICP
localisation, radio protocol, swarm size) is a *configuration*. The strategy lives in
`strategies/<name>/`; everything else lives in a swarm config file.

```
# 1. strategy: describe the state machine in Markdown, then write strategy.py and check it
python -m safmc_sim strategy new shared_zones --spec my_ideas/shared_zones.md
python -m safmc_sim strategy check shared_zones          # static check + 90 s smoke mission

# 2. swarm config: pick or write one in configs/swarm/

# 3. record: every seed's score, events, trajectories, radio packets (with losses), ToF hits
python -m safmc_sim record --strategy shared_zones --swarm configs/swarm/nanoslam_icp.yaml --seeds 0-19
python -m safmc_sim results                              # dated folders, newest first

# 4. review, any time later
python -m safmc_sim review latest --baseline latest~1    # fixed metrics, flags, paired comparison
python -m safmc_sim compare latest~1 latest              # B minus A with 95 % CIs
```

1. **Strategy.** `spec.md` is your description; `strategy.py` implements the hooks in
   `safmc_sim/strategy_api.py` (setup, roles, search, may_land, on_detect, on_message, ...).
   A strategy only sees what a real drone would know: its estimated pose, its own map and the
   messages it received. `strategy check` rejects code that reads simulator truth or imports
   anything outside the allowed list. Read a new strategy before trusting its results.
   Examples: `zone_split`, `frontier_shared`, `frontier_individual`, `explorer_lander`
   (see [strategies/README.md](strategies/README.md)).
2. **Swarm config.** YAML with any section of `safmc_sim/config.py`, plus `name`, `description`
   and `run` (seeds, record level, workers). `default.yaml` is 15 drones, `nanoslam_icp.yaml` uses
   NanoSLAM mapping with ICP to the shared map, `venue_stress.yaml` is the default swarm in a
   harsh venue (see below), and `quick.yaml` is a short smoke run. To use the
   drone error model fitted from the flight tests, copy the sections of `configs/fitted/l1.yaml`
   into your swarm file. Any single value can also be set with `--set key=value`.
3. **Records.** `results/<date>/<time>_<strategy>__<swarm>[_tag]/` holds the manifest (git
   commit, strategy hash, command line), copies of the strategy and the swarm file, the resolved
   config, `runs.csv`, `metrics.json` and one folder per seed: `events.jsonl`, `trajectory.npz`,
   `packets.csv.gz` (every radio transmission, who got it and who lost it), `loc_err.csv`,
   `tof.npz` (with `--record full`) and `replay.html`. `results/` is not committed.
4. **Review.** `review.md` and `review.json` in the same folder. The numbers are always the same
   36 metrics (`safmc_sim/metrics.py`, versioned), so any two reviews can be compared. The written
   part always has the same five sections: what happened, where points were lost, failure modes,
   what to try next, and how sure this is. A written review is attached with
   `--write-up FILE` and survives re-running `review` with another baseline.

**How many seeds.** Scores vary a lot from arena to arena. Compare configurations on the same
seeds (`compare` pairs them) and use 20 or more. The validation report says how many seeds a
1-point difference needs.

### Claude Code skills (no API key)

Open the repo in Claude Code and two project skills in `.claude/skills/` load by themselves:

| Skill | What it does |
|---|---|
| `/write-strategy` | turns your state-machine description into `strategies/<name>/`, runs `strategy check` until it passes, then a quick recorded run |
| `/review-run` | runs `review` on a results folder (optionally against a baseline), reads the run data and attaches a written review in the five sections |

For example: "/write-strategy two explorers map the unknown area while the rest wait at the
door, then ..." or "/review-run latest against latest~1". The skills only call the command line,
so the results are the same whoever runs them.

**Optional: the Claude API.** `strategy new NAME --spec f.md --ai` and `review --ai` do the same
jobs through the API, for scripts and batch runs. They need `pip install anthropic` and
`ant auth login` (or `ANTHROPIC_API_KEY`). The model is set with `SAFMC_AI_MODEL` and the effort
with `SAFMC_AI_EFFORT`. Nothing else needs it.

### Other commands

```
python -m safmc_sim run --seed 3 --replay out/run3.html      # one mission with the built-in behaviours
python -m safmc_sim mc --seeds 0-19 --workers 8               # Monte Carlo over seeds
python -m safmc_sim sweep --grid swarm.n_drones=10,15,20,25 --grid nav.speed=0.3,0.5 --seeds 0-9
python -m safmc_sim optimise --space nav.speed=0.25:0.9 --space avoid.d_stop=0.2:0.6 --budget 27
python -m safmc_sim arena --seed 4 --png arena.png            # preview a random play field
python -m safmc_sim show-config                               # every parameter, its default and source
python -m safmc_sim compute --strategy zone_split --seeds 0-1  # ESP32 load, drops and latency per task
```

Every drone's ESP32-S3 is simulated: localisation, planning, mapping, messages, AprilTag and
NanoSLAM share its two cores, and work that doesn't fit makes the drone skip frames or act late
(see docs/model.md, "Onboard compute"). `compute` shows where each strategy stands and which
timings are worth measuring on the drone.

A 10-minute, 25-drone mission takes about 80-95 s of CPU on one core. Use `--workers` to run
seeds in parallel and `--fast` for lighter sensor rates while exploring. Confirm results at the
default rates.

### PX4 SITL for failsafe tests

`python -m safmc_sim.px4sitl suite --drones 3` flies 1-5 drones on the real PX4 v1.16.0 firmware
with drone 6's parameters, through S-1, S-7, flow loss, low battery, kill switch and RC loss, and
compares each with the sim's own controller. It needs a PX4 SITL build and `requirements-sitl.txt`;
setup, scenarios and results are in [docs/px4_sitl.md](docs/px4_sitl.md).

## Validation

`python -m safmc_sim validate [--quick]` writes `results/validation/<date>_<time>/report.md`.
The latest full report is kept in [validation/reports/](validation/reports/).

1. **Simulator checks.** The booklet's two worked scoring examples (22 and 18 points), and full
   missions with a probe that fails a run if a drone passes through a wall, runs its battery
   flat in the air, is set to fly above 1.4 m, overruns 10 minutes or breaks the take-off group
   rules. The same seed must give the same result twice.
2. **Lab rectangle.** Drone 8's landing errors and ICP acceptance from the 3-4 Dec logbook.
3. **Drone model fitted from the flight tests** (`safmc_sim/validation/fit.py`, written to
   `configs/fitted/l1.yaml`): flow scale per axis, heading and placement error, and hover noise
   (turbulence and flow velocity noise, fitted by simulating the first hover). Each simulated
   drone draws its own values, so the sim models a fleet. The fitted flights all come from one
   drone (drone 6), so the fleet spreads are widened and flagged until another drone's logs are
   added.
4. **Flight replay.** Each Vicon test block is flown in a copy of the Vicon room with the localisation
   the drone ran (`fw_*`, below), on the map file that was flashed to it. The sim's median landing
   error must be within max(8 cm, 40 %) of the real one. A group outside that with too few flights to
   rule out chance is marked "unclear".
5. **Hold-out flights.** Four flights set aside in the flight summary (18 Dec run10, run35 and
   run65, and drone 8's 15 Dec rectangle) are used in no fit and no replay. Each is flown in the
   sim and its real result is placed in the simulated distribution.
6. **Statistics and assumptions.** Score spread over seeds, seeds needed for a paired
   comparison, and every config value still marked [assume].

The flight data in `validation/data/` is rebuilt from the raw Vicon folders and PX4 logs with
`python -m safmc_sim flights build --vicon DIR --ulog DIR` (needs `pyulog` and `pandas`). Drones
are identified by the flight controller's hardware ID in each log and the Vicon body name, not
by labels. `python -m safmc_sim flights battery --ulog DIR` estimates hover endurance from the
same PX4 logs.

### The drones' own localisation (`fw_*`)

`fw_heading`, `fw_mcl`, `fw_amcl`, `fw_icp` and `fw_ndt` follow the ESP32 code flown on 17-18 Dec
(`urex-nanoslam`, branch `localisation-tests`), including how PX4's estimate follows the fixes. `mcl`,
`amcl` and `icp_map` are the simulator's own simpler versions and stay the default. To use the drones'
version in a swarm config:

```
loc:
  hybrid_known: fw_amcl
```

Against the Vicon flights on 25 Dec (40 simulated flights per group), 11 of 17 groups pass, 5 fail and
1 is unclear:

| Method | Passes | Fails |
|---|---|---|
| Flow only | T1 (tuning flights), T1, T3 | T2 is unclear |
| `fw_heading` | T1, T2, T3 | |
| `fw_mcl`, accurate map | T1 | T2, T3: the sim lands closer than the real drone |
| `fw_mcl`, SLAM map | T3 | T1: the sim lands too far off. T2: the real runaways are missing |
| `fw_amcl`, SLAM map | T1 | T3: the sim lands too far off |
| `fw_ndt`, SLAM map | T1, T3 | |

`fw_icp` is not judged: ICP was flown twice and no fix was accepted. Most groups have 2 to 6 real
flights. The last full report was run before the `fw_*` methods were added.

## Repository layout

```
safmc_sim/            the simulator
  config.py           every parameter with its default and source tag
  arena.py dynamics.py sensors.py mapping.py comms.py radio.py planning.py agent.py sim.py scoring.py
  loc/                localisation: odometry, NanoSLAM, MCL, AMCL, ICP to map, UWB, wall heading;
                      firmware.py is the drones' own code (fw_*)
  strategy_api.py workflow.py recorder.py metrics.py review.py writer.py ai.py replay.py stats.py
  compute.py          onboard ESP32-S3 compute budget (tasks, costs, memory plan)
  experiment.py calibrate.py __main__.py
  validation/         flight data pipeline, model fit, flight replay, hold-out flights, report
  px4sitl/            PX4 SITL mode: quad physics, MAVLink bridge, failsafe scenarios
strategies/           one folder per strategy (spec.md + strategy.py); _template to copy
configs/swarm/        swarm configs for record
configs/fitted/       drone error model fitted from the flight tests
configs/*.json        presets for run: drone8_px4 (PX4 params file), uwb_anchors (hypothetical UWB)
validation/data/      processed flight data, hold-out traces, hover table, map files flown (maps/)
validation/reports/   committed validation reports
experiments/          compare_localisation.py (built-in behaviours, common random numbers)
docs/model.md         how everything is modelled, lab calibration, limitations, references
docs/px4_sitl.md      PX4 SITL setup, scenarios and results
docs/radio.md         the per-packet radio model, its checks and which settings are guesses
px4_patches/          PX4 build script and the EKF2 flow-start patch for SITL
.claude/skills/       Claude Code skills: write-strategy, review-run
tests/                scoring, components, smoke, workflow, validation, px4sitl, compute, radio, tilt, firmware localisation
```

## Known gaps

- **Still to decide.** The camera pitch and the marker design. The validation report lists
  every value still marked [assume].
- **Can't be measured before the competition.** The venue's radio walls, its 2.4 GHz
  congestion and its floor texture stay as guesses. Compare strategies on
  `configs/swarm/venue_stress.yaml` as well as on the default: it doubles the wall loss
  (8 dB), raises interference to -85 dBm, gives other traffic 35 % of the airtime and makes
  5 % of the floor poor for optical flow. Pick the strategy that keeps its lead under both. In
  a first check on two seeds, `zone_split` dropped from 14-15 points to 4-8; the radio settings
  alone cost about 4 points and the floor most of the rest. Hover endurance is now measured
  from the PX4 battery logs: a drone reaches PX4's critical level after about 562 s, so most
  drones land shortly before the 10-minute limit (see docs/model.md, "Hover endurance").
- **Mostly one drone.** Drone 6 (Vicon body `safmc_drone2`) flew every fitted flight. Drone 8
  (`safmc_drone1`) has only three Vicon flights, and all three are held out for testing. Its
  15 Dec rectangle shows no extra sideways flow error, so the per-axis split may be drone 6's
  own. Calibrate `SENS_FLOW_SCALE` on each drone: the error crosses zero near 0.886. The Vicon
  room is no longer available, so further flights are measured by tape: fly a marked 5 m
  course forward and sideways with PX4 logging on and measure each landing's offset from the
  target. That gives a drone's flow scale per axis and its landing spread, not its hover drift.
- **Radio not measured.** Radio loss is simulated frame by frame, with bursts (Todo W-3), but the
  flight logs hold no radio data, so its channel settings are literature values and guesses
  (docs/radio.md lists which).
- **T2 runaways not reproduced.** On 18 Dec, MCL and AMCL on the SLAM map flew 3-4 m past T2: the logs
  show the fix sticking 1.5-1.7 m along the wall behind the start box. The simulated filter does not
  stick there, so don't use the sim to judge how safe MCL or AMCL is along a single wall. The raw ToF
  scans of runs 26, 29 and 36 are needed to find out why.
- **Not modelled yet.** The S-1 failsafe as a lost drone (on hold).
- **Known differences from the real flights.** The sim accepts sequential ICP matches more often
  than the lab rectangle did (73 % against 55-65 %). The lab had people and furniture, which the
  arena will not, so the arena may sit closer to the sim. Drone 8's 15 Dec rectangle drifted
  0.98 m over 166 s of flow-only flight, where the sim drifts 0.06-0.39 m, so long flow-only legs
  are optimistic. Flow-only flights to T2 land worse in the sim than in reality (0.26 m against
  0.14 m), but six real flights are too few to rule out chance.
- **Simplifications.** Flight is planar at one height, which matches the plan to fly every drone
  at the same height to avoid each other's downwash. Markers always decode once the pixel and blur
  limits are met.
- **ToF floor.** Drone 8's recorded 8x8 frames hold no floor return in any row, so in the sim the
  floor sends nothing back and doesn't hide the wall behind it. Why the real floor is silent is not
  known (a shiny floor or sensors pitched up would both fit), so a matte competition floor could
  differ. The effect should be small, because the map uses the drone's own column rule: rows 2-5
  only, at least two of them within 10 cm of each other, nothing past 2.5 m. Only the lowest of
  those rows meets the floor near that range (about 3.3 m out when level, closer when tilted), so
  the floor alone can't draw a wall. `map.column: any_row` gives the looser map used before 25 Dec.
  Localisation in the sim still takes the median of whichever of rows 2-5 return within 2.5 m. See
  validation/reports/2026-12-19_tof_floor.md and validation/reports/2026-12-25_tof_map_column.md.
