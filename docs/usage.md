# Using the simulator

The commands, settings files and results in more detail than the [README](../README.md).

**Words.** A *strategy* is what each drone decides: where to search, when to land, what to tell the others.
It runs as a small *state machine*, a set of named states such as TRANSIT, SEARCH_ZONE and LAND. A *swarm
config* is everything else: how many drones, which localisation method, which radio settings.

## The workflow

```
# 1. describe your idea, write strategy.py, check it
python -m safmc_sim strategy new my_idea --spec my_idea.md
python -m safmc_sim strategy check my_idea                # looks for mistakes, then flies 90 s

# 2. fly it on 20 arenas and keep everything
python -m safmc_sim record --strategy my_idea --swarm configs/swarm/default.yaml --seeds 0-19
python -m safmc_sim results                               # saved runs, newest first

# 3. read the result, or compare it with the run before
python -m safmc_sim review latest --baseline latest~1
python -m safmc_sim compare latest~1 latest               # second minus first, with 95 % ranges
```

`latest` is the newest run and `latest~1` the one before it.

## Swarm configs

One YAML file in `configs/swarm/` holds the settings that differ from the defaults in
`safmc_sim/config.py`, plus `name`, `description` and `run` (seeds, record level, workers).

| File | What it is |
|---|---|
| `default.yaml` | 15 drones, the usual settings |
| `quick.yaml` | a short try-out: fewer drones, less time |
| `venue_stress.yaml` | the default swarm in a harsh venue: weak radio, busy 2.4 GHz, some bad floor |
| `nanoslam_icp.yaml` | NanoSLAM maps, with ICP to the shared map |

Any single value can be set with `--set key=value`. A misspelt name or a value of the wrong kind stops the
command with a message that says what fits. To use the drone errors measured in the flight tests, copy the sections of
`configs/fitted/l1.yaml` into your file.

## What a saved run holds

`record` writes `results/<date>/<time>_<strategy>__<swarm>/`, which is not committed:

| File | What it holds |
|---|---|
| `replay.html` (one per seed) | the mission to watch in a browser |
| `runs.csv`, `metrics.json` | the score and metrics of every seed |
| `review.md` | written by `review`: 36 fixed metrics, warnings and, if you add one, a written review |
| `events.jsonl`, `trajectory.npz` (per seed) | what happened and when, and where every drone was |
| `packets.csv.gz` (per seed) | every radio message, who got it and who lost it |
| `loc_err.csv`, `tof.npz` (per seed) | position errors, and distance readings with `--record full` |
| manifest, copies of the strategy and settings | what you need to repeat the run |

The 36 metrics are always the same (`safmc_sim/metrics.py`), so any two reviews can be compared. Attach your
own written review with `review RUN --write-up FILE`.

## Claude Code skills (no API key needed)

Open the repo in Claude Code and two project skills in `.claude/skills/` load by themselves:

| Skill | What it does |
|---|---|
| `/write-strategy` | turns your state-machine description into `strategies/<name>/`, runs `strategy check` until it passes, then a quick recorded run |
| `/review-run` | runs `review` on a results folder (optionally against a baseline), reads the run data and attaches a written review in the five sections |

For example: "/write-strategy two explorers map the unknown area while the rest wait at the door" or
"/review-run latest against latest~1".

**Optional: the Claude API.** `strategy new NAME --spec f.md --ai` and `review --ai` do the same
jobs through the API, for scripts and batch runs. They need `pip install anthropic` and
`ant auth login` (or `ANTHROPIC_API_KEY`). The model is set with `SAFMC_AI_MODEL` and the effort
with `SAFMC_AI_EFFORT`. Nothing else needs it.

## Every command

| Command (after `python -m safmc_sim`) | What it does |
|---|---|
| `strategy list` / `new NAME` / `check NAME` | list, start or check strategies |
| `record --strategy S --swarm FILE --seeds 0-19` | fly and save everything |
| `results`, `metrics RUN`, `review RUN`, `compare RUN RUN` | read saved runs |
| `run --seed 3 --replay out/run3.html` | one mission, with the built-in behaviour |
| `mc --seeds 0-19 --workers 8` | many missions, with score statistics only |
| `sweep --grid swarm.n_drones=10,15,20 --seeds 0-9` | every combination of the values you list |
| `optimise --space nav.speed=0.25:0.9 --budget 27` | search a range for the best value |
| `arena --seed 4 --png arena.png` | draw a random play field (needs matplotlib) |
| `show-config` | print every setting and its value; what each one means is in `safmc_sim/config.py` |
| `compute --strategy zone_split --seeds 0-1` | how busy each drone's ESP32 is |
| `calibrate` | the lab rectangle test on its own |
| `validate [--quick]` | all checks against real flights (about 18 minutes, or a short version) |
| `flights build` / `flights battery` | rebuild the flight data from raw logs (needs `pyulog`, `pandas`) |
| `python -m safmc_sim.px4sitl` | fly real PX4, see [px4_sitl.md](px4_sitl.md) |

`RUN` is a results folder, `latest` or `latest~1`. Add `--help` to any command for its options, `--workers N`
to fly several seeds at once, and `--fast` for a rougher, quicker simulation while you explore.
