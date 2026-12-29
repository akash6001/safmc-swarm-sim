# Strategies

One folder per strategy:

    strategies/<name>/
        spec.md          the state machine in plain words
        strategy.py      the implementation (one Strategy subclass)
        generation.json  only for strategies written with `--ai`: model, attempts, check results

| name | idea |
|---|---|
| `frontier_shared` | coverage frontier on the merged team map, avoiding teammates' goals |
| `frontier_individual` | same, but each drone uses only its own map (no sharing) |
| `zone_split` | known and unknown areas cut into zones before take-off; each drone searches its zone, then joins the shared frontier |
| `explorer_lander` | explorers only search; landers wait near the doorway and take landing tasks |
| `_template` | starting point to copy |

Start a new one from the template (with your spec, or the spec template), write
`strategy.py`, then check it:

    python -m safmc_sim strategy new my_idea --spec my_idea.md
    python -m safmc_sim strategy check my_idea

In Claude Code, `/write-strategy` does all three from a description (see `.claude/skills/`).

Each drone runs its own copy of `strategy.py`, in a process away from the simulator: `self` is private to one
drone, and `drone.broadcast` is the only way to tell a teammate something. `run`, `record` and the other
commands refuse a file that fails the check.

The API (hooks, DroneAPI, World) is documented at the top of `safmc_sim/strategy_api.py`.
A good spec names the states, what moves a drone from one state to the next, what each
drone tells its teammates, and the parameters you want to tune.
