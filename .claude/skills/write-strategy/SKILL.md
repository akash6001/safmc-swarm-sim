---
name: write-strategy
description: Turn a state-machine description into a SAFMC simulator strategy in strategies/NAME/, then check it and test-fly it. Use when asked to write, implement or turn an idea or spec into a new strategy.
---

# Write a strategy from a spec

1. **Name and spec.** Pick a short name (lower case, digits, `_`). If the user gave a spec
   file, use it; otherwise write their description into a spec file first.
   `python -m safmc_sim strategy new <name> [--spec <file>]`
   creates `strategies/<name>/` with `spec.md` and a template `strategy.py`. If `spec.md` is
   still the template, fill it in from what the user said: roles, states, transitions with
   timeouts, what drones tell each other, what happens on lost messages or a lost fix, and
   parameters with defaults. Ask the user only about choices the description leaves open
   that would change behaviour; otherwise pick a sensible default and note it in `spec.md`.
2. **Learn the API.** Read the docstring at the top of `safmc_sim/strategy_api.py`,
   `strategies/README.md`, and one worked example: `strategies/zone_split/` (spec and code).
3. **Write** `strategies/<name>/strategy.py`:
   - one `Strategy` subclass with `name = "<name>"` and a one-line `description`;
   - only the DroneAPI and World methods the API documents; never import or touch simulator
     internals (the check rejects it);
   - allowed imports: math, numpy, collections, dataclasses, typing, itertools, functools,
     heapq, enum, and `from safmc_sim.strategy_api import Strategy`; no numpy.random (use
     `drone.rng`) and no file access;
   - each drone runs its own copy, so nothing on `self`, the class or the module reaches a
     teammate: use `drone.broadcast`. `assign_roles`, `takeoff_groups` and `setup` run on
     every drone and must give the same answer everywhere;
   - `CONFIG` may set behaviour (map, nav, avoid, tasks, localisation, radio protocol), not the
     world, sensors or seeds;
   - state in `drone.memory`; set `drone.state` to a short UPPER_CASE state name
     every tick, matching the states in `spec.md`, so runs can be reviewed;
   - tunable numbers in `PARAMS`.
4. **Check.** `python -m safmc_sim strategy check <name>` runs the static check and a 90 s
   smoke mission. Fix and re-run until it prints `OK` (stop after a few tries and report
   what still fails).
5. **Try it.**
   `python -m safmc_sim record --strategy <name> --swarm configs/swarm/quick.yaml`
   and give the user the score line and the results folder. Suggest a full run
   (`configs/swarm/default.yaml`, 20 seeds) and `/review-run` against a baseline before
   drawing conclusions.
