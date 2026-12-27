# SAFMC 2027 swarm simulator

Try out search-and-rescue strategies for the SAFMC 2027 Category Swarm on your computer before you fly them.
The simulator builds a random play field, flies the whole swarm through a 10-minute mission and scores it by
the booklet's rules.

The drones in it have the team's hardware and its flaws: position drift, short-range distance sensors, a
narrow camera, lost radio messages and a small onboard computer.

## How it works

<!-- same diagram as docs/architecture.md, section 1 -->
```mermaid
flowchart TB
  CFG["Settings<br/>config.py, configs/,<br/>strategies/"]:::tool
  ARENA["Arena<br/>arena.py"]:::truth
  PHYS["Physics and PX4<br/>dynamics.py"]:::truth
  SENS["Sensors<br/>sensors.py"]:::truth
  LOC["Localisation<br/>loc/"]:::drone
  MAP["Maps<br/>mapping.py"]:::drone
  BRAIN["Mission logic<br/>and your strategy<br/>agent.py, strategies/"]:::drone
  PLAN["Path planning<br/>planning.py"]:::drone
  RADIO["Radio<br/>radio.py"]:::truth
  SCORE["Score and records<br/>scoring.py,<br/>recorder.py"]:::tool
  CFG -->|"settings and seed"| ARENA
  ARENA -->|"walls, markers"| SENS
  PHYS -->|"true poses"| SENS
  SENS -->|"distances, 15 Hz"| LOC
  SENS -->|"distances, 5 Hz"| MAP
  LOC -->|"estimated pose"| MAP
  MAP -->|"known walls"| PLAN
  PLAN -->|"path"| BRAIN
  RADIO <-->|"messages"| BRAIN
  BRAIN -->|"where to fly, 5 Hz"| PHYS
  PHYS -->|"final true positions"| SCORE
  classDef truth fill:#ffe0c2,stroke:#b45309,color:#1f1300
  classDef drone fill:#d6e6ff,stroke:#1d4ed8,color:#06163a
  classDef tool fill:#e5e7eb,stroke:#4b5563,color:#111827
```

- **Orange knows the truth:** real walls, real positions, which radio messages got lost.
- **Blue is what one drone believes.** Every drone has its own copy, and it can be wrong.
- **Grey is yours:** the settings you choose and the results you read.

The score uses where drones *really* landed. A drone that thinks it is 0.8 m from a victim but is really
1.1 m away scores nothing.

[**The detailed diagrams**](docs/architecture.md) open up each box: what goes in, what comes out, how often,
and which function does it.

## Install and fly a first mission

You need Python 3.10 or newer. In the repository folder:

```
pip install -r requirements.txt
python -m safmc_sim record --strategy zone_split --swarm configs/swarm/quick.yaml
python -m safmc_sim review latest
```

This flies 10 drones for a short, 3-minute mission on three different fields, in about a minute. Then open
`replay.html` in one of the `seed` folders under `results/` to watch it.

## Read the result

| You see | It means |
|---|---|
| `score` | Points by the booklet's rules. A victim is worth 2 or 4, and more if the drones cover both comms terminals. |
| `score_frac` | The score divided by the most that field allows. |
| `report_points` | Points for drones waiting in the box that matches the number of victims rescued, minus 4 for each drone in a wrong box. |
| `crashed` | Drones that hit a wall, a pillar or each other. |
| `coverage_unknown` | How much of the unknown area the swarm searched, from 0 to 1. |
| `loc_err_mean_m` | How far drones were from where they thought they were, on average, in metres. |
| `run_time_s` | When the mission ended. It only breaks ties. |

A *seed* is the number that fixes all the randomness: the same seed gives the same field and the same result.

**One mission proves little.** Scores swing by several points from field to field, so compare two strategies on the
same 20 seeds or more:

```
python -m safmc_sim record --strategy zone_split --swarm configs/swarm/default.yaml --seeds 0-19
python -m safmc_sim record --strategy frontier_shared --swarm configs/swarm/default.yaml --seeds 0-19
python -m safmc_sim compare latest~1 latest
```

If the 95 % range that `compare` prints includes 0, the runs don't show which one is better.

A full 15-drone mission takes about 2 minutes on one processor core. Add `--workers 4` to fly four fields at once.

## How far to trust it

**Good for** comparing strategies and settings with each other. **Not good for** predicting the points you will
score on the day.

On 27 Dec 2026 we flew the 17 groups of real Vicon test flights again in the simulator. The landing error matched
in 11 groups, didn't in 5, and 1 had too few real flights to tell. Be careful with these:

- **Radio:** the real drones' radio was never measured, and the venue's walls and Wi-Fi traffic are unknown.
- **Following a single wall with MCL or AMCL:** real drones flew 3-4 m past the target, and the simulator doesn't
  show that.
- **Long legs on optical flow alone:** real drift was larger than the simulator's.
- **One drone:** nearly all the flight data comes from drone 6.

So also try your strategy with `--swarm configs/swarm/venue_stress.yaml`, a harsher venue.

Details and known gaps are in [docs/validation.md](docs/validation.md).

## Write your own strategy

```
python -m safmc_sim strategy new my_idea
python -m safmc_sim strategy check my_idea
```

This makes `strategies/my_idea/`. Describe the idea in `spec.md`, then change the functions in `strategy.py`
that decide where to search, when to land and what to tell the others. [strategies/README.md](strategies/README.md)
lists the four ready-made strategies to learn from.

A strategy should use only what a real drone knows: its estimated position, its own map and the messages it
got. `strategy check` catches common slips, but not every way of peeking at the truth, so read a strategy
before you trust its score.

In Claude Code, `/write-strategy` writes one from your description and `/review-run` explains a result.

## Fly the real PX4 firmware

This mode runs PX4 itself, the drones' flight controller software, on 1 to 5 simulated drones. Use it to
check failsafes such as a lost radio link, a frozen ESP32 or a low battery. The normal simulator doesn't need it.

```
python -m safmc_sim.px4sitl setup            # once
python -m safmc_sim.px4sitl suite --drones 3 # all 12 failsafe scenarios, about 5 minutes
```

`setup` says what it will download and asks before it starts. It takes a few minutes and about 2 GB. It is tested
on Linux; the Mac path is written but not yet tried on a Mac.

What each scenario does and what we found is in [docs/px4_sitl.md](docs/px4_sitl.md).

## Where things are

| Folder or page | What it holds |
|---|---|
| `safmc_sim/` | the simulator |
| `strategies/` | one folder for each strategy |
| `configs/swarm/` | swarm settings: how many drones, which localisation, which radio |
| `validation/` | processed flight data and past reports |
| `tests/` | run them with `python -m pytest tests/` (about 3 minutes) |
| [docs/architecture.md](docs/architecture.md) | block diagrams of every part |
| [docs/usage.md](docs/usage.md) | every command, settings files, what a saved run holds |
| [docs/model.md](docs/model.md) | how each part is modelled, and where its numbers come from |
| [docs/radio.md](docs/radio.md) | the radio model |
| [docs/validation.md](docs/validation.md) | checks against real flights, and known gaps |
| [docs/px4_sitl.md](docs/px4_sitl.md) | flying real PX4 |
