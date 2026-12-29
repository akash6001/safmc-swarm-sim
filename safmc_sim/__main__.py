"""Command line interface.

  python -m safmc_sim run       [--config f.json] [--set k=v ...] [--seed 3] [--replay out.html]
  python -m safmc_sim mc        --seeds 0-19 [--workers 8] [--out results/mc.csv]
  python -m safmc_sim sweep     --grid swarm.n_drones=10,15,20,25 --grid nav.speed=0.3,0.5,0.8 --seeds 0-9
  python -m safmc_sim optimise  --space nav.speed=0.2:1.0 --space avoid.d_stop=0.2:0.6 --space tasks.allocation=[auction,nearest]
  python -m safmc_sim calibrate [--method nanoslam] [--n 20]
  python -m safmc_sim arena     --seed 3 --png arena.png
  python -m safmc_sim show-config

Workflow (see README "Simulation workflow")
  python -m safmc_sim strategy list | check NAME | new NAME [--spec spec.md] [--ai] [--force]
  python -m safmc_sim record   --strategy NAME --swarm configs/swarm/default.yaml [--seeds 0-19] [--tag t]
  python -m safmc_sim results  [-n 20]
  python -m safmc_sim metrics  latest
  python -m safmc_sim compare  latest~1 latest
  python -m safmc_sim review   latest [--baseline latest~1] [--write-up FILE | --ai]
  python -m safmc_sim validate [--quick] [--tag t]
  python -m safmc_sim flights  build --vicon DIR --ulog DIR [--out validation/data]
  python -m safmc_sim flights  battery --ulog DIR      (hover endurance from PX4 battery logs)
  python -m safmc_sim compute  [--swarm configs/swarm/default.yaml] [--strategy NAME ...] [--seeds 0-1] [--compare]
"""
from __future__ import annotations

import argparse
import json
import sys

from .config import ConfigError, make_config, parse_value, to_plain


def _seeds(s):
    from .workflow import parse_seeds
    return parse_seeds(s)


def _overrides(sets):
    ov = {}
    for s in sets or []:
        k, eq, v = s.partition("=")
        if not eq:
            raise ConfigError(f"--set takes KEY=VALUE, not {s!r}")
        ov[k.strip()] = parse_value(v)
    return ov


def main(argv=None):
    """Runs one command. Mistakes in the settings or the strategy end in one clear message."""
    from .strategy_api import StrategyError, StrategyMissing, StrategyRejected
    try:
        return _main(argv)
    except (ConfigError, StrategyMissing, StrategyRejected, StrategyError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 1


def _main(argv=None):
    ap = argparse.ArgumentParser(prog="safmc_sim", description="SAFMC 2027 swarm search-and-rescue simulator")
    sub = ap.add_subparsers(dest="cmd", required=True)

    def common(p):
        p.add_argument("--config", action="append", default=[], help="JSON/YAML config file(s), applied in order")
        p.add_argument("--set", action="append", default=[], metavar="KEY=VALUE", help="override, e.g. nav.speed=0.6")
        p.add_argument("--fast", action="store_true", help="lighter sensor rates for quick sweeps")
        p.add_argument("--workers", type=int, default=None)

    p = sub.add_parser("run")
    common(p)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--replay", default=None, help="write an HTML replay to this path")
    p = sub.add_parser("mc")
    common(p)
    p.add_argument("--seeds", default="0-9")
    p.add_argument("--out", default=None)
    p = sub.add_parser("sweep")
    common(p)
    p.add_argument("--grid", action="append", default=[], metavar="KEY=v1,v2,...")
    p.add_argument("--seeds", default="0-9")
    p.add_argument("--out", default=None)
    p = sub.add_parser("optimise")
    common(p)
    p.add_argument("--space", action="append", default=[], metavar="KEY=lo:hi | KEY=lo:hi:int | KEY=[a,b]")
    p.add_argument("--budget", type=int, default=27)
    p.add_argument("--seeds0", type=int, default=3)
    p.add_argument("--objective", default="best_of_two", choices=["best_of_two", "mean"])
    p.add_argument("--out", default=None)
    p = sub.add_parser("calibrate")
    common(p)
    p.add_argument("--method", default="nanoslam")
    p.add_argument("--n", type=int, default=20)
    p = sub.add_parser("arena")
    common(p)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--png", default="arena.png")
    p = sub.add_parser("show-config")
    common(p)
    # ---- workflow commands
    p = sub.add_parser("strategy", help="list, check or start strategies")
    p.add_argument("action", choices=["list", "check", "new"])
    p.add_argument("name", nargs="?")
    p.add_argument("--spec", help="spec file (Markdown) for `new`")
    p.add_argument("--ai", action="store_true", help="write strategy.py with the Claude API (needs a key)")
    p.add_argument("--retries", type=int, default=2, help="with --ai: fix attempts after a failed check")
    p.add_argument("--force", action="store_true")
    p = sub.add_parser("record", help="run a strategy under a swarm config and record dated results")
    p.add_argument("--strategy", default=None)
    p.add_argument("--swarm", default=None, help="swarm config YAML (default: configs/swarm/default.yaml)")
    p.add_argument("--seeds", default=None)
    p.add_argument("--workers", type=int, default=None)
    p.add_argument("--record", dest="level", choices=["summary", "light", "full"], default=None)
    p.add_argument("--tag", default="")
    p.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    p.add_argument("--fast", action="store_true", default=None)
    p = sub.add_parser("results", help="list recorded result folders, newest first")
    p.add_argument("-n", type=int, default=20)
    p = sub.add_parser("metrics", help="print the fixed metric table of a results folder")
    p.add_argument("folder", nargs="?", default="latest")
    p = sub.add_parser("compare", help="paired comparison of two results folders (B minus A)")
    p.add_argument("a")
    p.add_argument("b")
    p = sub.add_parser("review", help="metric tables, flags and written review of a results folder")
    p.add_argument("folder", nargs="?", default="latest")
    p.add_argument("--baseline", default=None)
    p.add_argument("--write-up", default=None, metavar="FILE",
                   help="attach a written review (the five fixed sections), e.g. from the review-run skill")
    p.add_argument("--ai", action="store_true", help="write the review with the Claude API (needs a key)")
    p = sub.add_parser("validate", help="run the validation program and write a dated report")
    p.add_argument("--quick", action="store_true")
    p.add_argument("--tag", default="")
    p.add_argument("--workers", type=int, default=None)
    p.add_argument("--config", action="append", default=[])
    p.add_argument("--no-refit", action="store_true", help="do not rewrite configs/fitted/l1.yaml")
    p = sub.add_parser("flights", help="rebuild validation/data from raw Vicon and PX4 logs")
    p.add_argument("action", choices=["build", "battery"])
    p.add_argument("--vicon", default=None, help="Vicon folder (build only)")
    p.add_argument("--ulog", required=True)
    p.add_argument("--out", default=None)
    p = sub.add_parser("compute", help="onboard ESP32 compute budget: per-task load, drops, latency, memory")
    p.add_argument("--swarm", default=None, help="swarm config YAML (default: configs/swarm/default.yaml)")
    p.add_argument("--strategy", action="append", default=[], help="strategy to fly (repeat for several)")
    p.add_argument("--seeds", default="0")
    p.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    p.add_argument("--time", type=float, default=None, help="stop each run after this many seconds")
    p.add_argument("--workers", type=int, default=None)
    p.add_argument("--compare", action="store_true", help="also fly with unlimited compute and show the mission results")
    p.add_argument("--static", action="store_true", help="static estimate and memory plan only (no runs)")
    a = ap.parse_args(argv)
    if a.cmd == "compute":
        return _compute(a)
    if a.cmd in ("strategy", "record", "results", "metrics", "compare", "review", "validate", "flights"):
        return _workflow(a)

    ov = _overrides(a.set)
    if getattr(a, "fast", False):
        ov.setdefault("sim.tof_hz", 7.5)
        ov.setdefault("sim.decision_hz", 4.0)
        ov.setdefault("sim.comms_hz", 10.0)

    if a.cmd == "show-config":
        print(json.dumps(to_plain(make_config(a.config, overrides=ov)), indent=2))
        return 0
    if a.cmd == "arena":
        from . import arena as AR
        ov["seed"] = a.seed
        cfg = make_config(a.config, overrides=ov)
        ar = AR.generate(cfg)
        AR.render_png(ar, a.png)
        print(AR.describe(ar))
        print(f"wrote {a.png}")
        return 0
    if a.cmd == "calibrate":
        from .calibrate import run_calibration
        run_calibration(make_config(a.config, overrides=ov), n=a.n, method=a.method)
        return 0
    if a.cmd == "run":
        from .experiment import run_one
        r = run_one((a.config, ov, a.seed, a.replay))
        print(json.dumps(r, indent=1))
        if a.replay:
            print(f"replay written to {a.replay}")
        return 0
    from . import experiment as E
    if a.cmd == "mc":
        rows = E.run_many(a.config, ov, _seeds(a.seeds), a.workers)
        if a.out:
            E.write_csv(rows, a.out)
        print(json.dumps(E.summarise(rows), indent=1))
        return 0
    if a.cmd == "sweep":
        grid = E.parse_grid(a.grid)
        rows, table = E.sweep(a.config, ov, grid, _seeds(a.seeds), a.workers, a.out)
        E.print_table(table, list(grid))
        return 0
    if a.cmd == "optimise":
        space = {}
        for s in a.space:
            k, v = s.split("=", 1)
            v = v.strip()
            if v.startswith("["):
                space[k] = [parse_value(x) for x in v.strip("[]").split(",")]
            else:
                parts = v.split(":")
                space[k] = (float(parts[0]), float(parts[1]), "int") if len(parts) == 3 else (float(parts[0]), float(parts[1]))
        best, summ, hist = E.optimise(a.config, ov, space, a.budget, a.seeds0, a.workers, objective=a.objective, out_csv=a.out)
        print("best configuration:", json.dumps({k: best[k] for k in space}))
        print(json.dumps(summ, indent=1))
        return 0
    return 1


def _compute(a):
    import os
    from . import compute as C
    from .workflow import REPO_ROOT, load_swarm
    sw = a.swarm or os.path.join(REPO_ROOT, "configs", "swarm", "default.yaml")
    sets = _overrides(a.set)
    runs = None
    if a.static:
        _, _, _, ov = load_swarm(sw)
        ov.update(sets)
        cfg = make_config(None, overrides=ov)
    else:
        cfg, runs = C.run_budget(sw, a.strategy or None, _seeds(a.seeds), sets, a.time, a.workers, a.compare)
    print(C.format_report(cfg, runs=runs))
    return 0


def _workflow(a):
    import os
    from . import workflow as W
    if a.cmd == "strategy":
        from . import strategy_api as SA
        if a.action == "list":
            for d in sorted(SA.STRATEGIES_DIR.iterdir()):
                f = d / "strategy.py"
                if d.name.startswith((".", "_")) or not f.exists():
                    continue
                try:
                    desc = SA.strategy_info(f).description
                except Exception as e:  # noqa: BLE001
                    desc = f"(cannot fly: {type(e).__name__}; run `strategy check {d.name}`)"
                print(f"{d.name:24s} {desc}")
            print("built-in:", ", ".join(SA.BUILTIN))
            return 0
        if not a.name:
            print("give a strategy name")
            return 2
        if a.action == "check":
            from .writer import check
            ok, msg = check(a.name)
            print(("OK: " if ok else "FAILED: ") + msg)
            return 0 if ok else 1
        spec = open(a.spec).read() if a.spec else None
        if not a.ai:
            from .writer import scaffold
            try:
                d = scaffold(a.name, spec, force=a.force)
            except (FileExistsError, ValueError) as e:
                print(f"error: {e}")
                return 1
            print(f"created {d}/ (spec.md, strategy.py from the template).\n"
                  f"Next: write strategy.py (in Claude Code: /write-strategy {a.name}), "
                  f"then `python -m safmc_sim strategy check {a.name}`.")
            return 0
        if spec is None:
            print("--spec FILE is required with --ai")
            return 2
        from .ai import AIError
        from .writer import generate
        try:
            d, ok, msg = generate(a.name, spec, retries=a.retries, force=a.force)
        except (AIError, FileExistsError, ValueError) as e:
            print(f"error: {e}")
            return 1
        print(f"{'wrote' if ok else 'wrote (still failing checks)'} {d / 'strategy.py'}. Read it before trusting results.")
        return 0 if ok else 1
    if a.cmd == "record":
        sw = a.swarm or os.path.join(W.REPO_ROOT, "configs", "swarm", "default.yaml")
        folder = W.record(strategy=a.strategy, swarm=sw, seeds=a.seeds, workers=a.workers, level=a.level, tag=a.tag,
                          sets=_overrides(a.set), fast=a.fast, argv=sys.argv)
        print(f"results: {folder}")
        return 0
    if a.cmd == "results":
        import json as _json
        for path, man in W.list_results(n=a.n):
            sc = ""
            mp = os.path.join(path, "metrics.json")
            if os.path.exists(mp):
                d = _json.load(open(mp))["metrics"].get("score", {})
                sc = f"{d.get('mean', 0):.1f}" if d.get("n") else ""
            rv = "reviewed" if os.path.exists(os.path.join(path, "review.md")) else ""
            print(f"{os.path.relpath(path, W.RESULTS_DIR):55s} score {sc:>5s}  seeds {man.get('seeds', '')}  {rv}")
        return 0
    from . import metrics as M
    if a.cmd == "metrics":
        f = W.resolve_results(a.folder)
        print(f)
        print(M.metrics_table(M.compute_metrics(f)))
        return 0
    if a.cmd == "compare":
        fa, fb = W.resolve_results(a.a), W.resolve_results(a.b)
        c = M.compare(fa, fb)
        print(f"A: {fa}\nB: {fb}\npaired on {len(c['shared_seeds'])} shared seeds")
        print(M.compare_table(c))
        return 0
    if a.cmd == "review":
        from .review import review
        f = W.resolve_results(a.folder)
        base = W.resolve_results(a.baseline) if a.baseline else None
        wu = None
        if a.write_up:
            wp = a.write_up if os.path.exists(a.write_up) else os.path.join(f, a.write_up)
            wu = open(wp).read()
        try:
            path, out = review(f, baseline=base, use_ai=a.ai, write_up=wu)
        except ValueError as e:
            print(f"error: {e}")
            return 1
        print(open(path).read())
        print(f"written to {path}")
        if not out.get("qualitative"):
            print(f"No written review yet. Context for the writer: {os.path.join(f, 'review_context.md')}")
        return 0
    if a.cmd == "validate":
        from .validation.runner import validate
        d, rep = validate(quick=a.quick, tag=a.tag, workers=a.workers, files=a.config or None, refit=not a.no_refit)
        print(open(os.path.join(d, "report.md")).read())
        print(f"written to {d}")
        return 0
    if a.cmd == "flights" and a.action == "battery":
        from .validation import battery as B
        print(B.report(B.fit(B.packs(a.ulog))))
        return 0
    if a.cmd == "flights":
        if not a.vicon:
            ap.error("flights build needs --vicon")
        from .validation.flightlog import build
        out = a.out or os.path.join(W.REPO_ROOT, "validation", "data")
        build(a.vicon, a.ulog, out)
        print(f"wrote {out}")
        return 0
    return 1


if __name__ == "__main__":
    sys.exit(main())
