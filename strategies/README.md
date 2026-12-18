# Strategies

One folder per strategy:

    strategies/<name>/
        spec.md          the state machine in plain words (what the AI writer reads)
        strategy.py      the implementation (one Strategy subclass)
        generation.json  only for AI-written strategies: model, attempts, check results

| name | idea |
|---|---|
| `frontier_shared` | coverage frontier on the merged team map, avoiding teammates' goals |
| `frontier_individual` | same, but each drone uses only its own map (no sharing) |
| `zone_split` | known and unknown areas cut into zones before take-off; each drone searches its zone, then joins the shared frontier |
| `explorer_lander` | explorers only search; landers wait near the doorway and take landing tasks |
| `_template` | starting point to copy |

Write a new one by hand (copy `_template`) or from a spec:

    python -m safmc_sim strategy new my_idea --spec my_idea.md
    python -m safmc_sim strategy check my_idea

The API (hooks, DroneAPI, World) is documented at the top of `safmc_sim/strategy_api.py`.
A good spec names the states, what moves a drone from one state to the next, what each
drone tells its teammates, and the parameters you want to tune.
