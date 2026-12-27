"""PX4 SITL mode: real PX4 on the sim's physics, for failsafe checks on a few drones.

  python -m safmc_sim.px4sitl setup                 once: get and build PX4 (says what it will do, then asks)
  python -m safmc_sim.px4sitl check
  python -m safmc_sim.px4sitl list
  python -m safmc_sim.px4sitl run   --scenario s1_force_disarm [--drones 3] [--seed 0] [--out DIR]
                                    [--param NAV_DLL_ACT=6 ...] [--no-compare]
  python -m safmc_sim.px4sitl suite [--drones 3] [--out DIR]

`setup` does everything the other commands need (see docs/px4_sitl.md). To use a PX4 build of your own
instead, set PX4_DIR to its PX4-Autopilot folder and install requirements-sitl.txt.
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time

from ..config import make_config, parse_value
from . import install as IN
from . import params as PP


def _check(build):
    out = {}
    out["px4_build"] = build
    if build:
        src = os.path.dirname(os.path.dirname(build))
        if os.path.exists(os.path.join(src, IN.FLOW_FILE)):
            out["flow_start_fix"] = IN.patched(src)
        try:
            v = subprocess.run(["git", "-C", src, "describe", "--tags", "--always", "--dirty"], capture_output=True, text=True, timeout=10)
            out["px4_version"] = v.stdout.strip()
        except (OSError, subprocess.SubprocessError):
            pass
    out["pymavlink"] = IN.has_pymavlink()
    out["overlay"] = PP.DEFAULT_OVERLAY
    return out


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv[:1] != ["setup"] and not {"-h", "--help"} & set(argv):
        # these need pymavlink; `setup` keeps it in its own Python, away from the simulator's
        rc = IN.rerun_in_px4_python(argv)
        if rc is not None:
            return rc
        if not IN.has_pymavlink() and argv[:1] != ["check"]:
            if IN.find_px4():
                print("pymavlink is missing. Install it with: pip install -r requirements-sitl.txt", file=sys.stderr)
                return 2
            print(IN.NOT_SET_UP, file=sys.stderr)
            # someone is there to answer: offer the setup now, then go on with their command
            if not (sys.stdin.isatty() and argv[:1] in (["run"], ["suite"])) or IN.setup() != 0:
                return 2
            rc = IN.rerun_in_px4_python(argv)
            if rc is not None:
                return rc
    scenarios = []
    if IN.has_pymavlink():
        from .runner import SCENARIOS, SUITE, run_scenario
        scenarios = sorted(SCENARIOS)
    ap = argparse.ArgumentParser(prog="python -m safmc_sim.px4sitl", description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("setup", help="get, patch and build PX4 (says what it will do, then asks)")
    p.add_argument("--dir", default=None, help="where to put it (default ~/.safmc/px4)")
    p.add_argument("--yes", action="store_true", help="don't ask before downloading and building")
    p.add_argument("--dry-run", action="store_true", help="only say what it would do")
    sub.add_parser("check", help="find the PX4 build and check its version and the flow-start fix")
    sub.add_parser("list", help="list scenarios")
    for name in ("run", "suite"):
        p = sub.add_parser(name)
        if name == "run":
            p.add_argument("--scenario", required=True, choices=scenarios or None)
        p.add_argument("--drones", type=int, default=3, help="1-5 (one PX4 process each)")
        p.add_argument("--seed", type=int, default=0)
        p.add_argument("--out", default=None, help="results folder (default results/px4sitl/<time>_<scenario>)")
        p.add_argument("--px4", default=None, help="PX4-Autopilot tree or its build/px4_sitl_default")
        p.add_argument("--overlay", default=PP.DEFAULT_OVERLAY, help="PX4 params overlay (.params)")
        p.add_argument("--param", action="append", default=[], metavar="NAME=VALUE", help="extra PX4 param for every drone")
        p.add_argument("--config", action="append", default=[], help="sim config file(s) for drag, turbulence, odom errors")
        p.add_argument("--set", action="append", default=[], metavar="KEY=VALUE", help="sim config override")
        p.add_argument("--no-compare", action="store_true", help="skip the run on the sim's own controller")
        p.add_argument("--alt", type=float, default=None, help="flight altitude (default drone.flight_alt)")
    a = ap.parse_args(argv)

    if a.cmd == "setup":
        return IN.setup(a.dir, yes=a.yes, dry_run=a.dry_run)
    if a.cmd == "list":
        for k in sorted(SCENARIOS):
            mark = "*" if k in SUITE else " "
            print(f"{mark} {k:28s} {SCENARIOS[k].title}")
        print("\n* = in `suite`")
        return 0
    if a.cmd == "check":
        r = _check(IN.find_px4())
        print(json.dumps(r, indent=1))
        ok = r["px4_build"] and r["pymavlink"]
        if r.get("flow_start_fix") is False:
            print("WARNING: this PX4 lacks the EKF2 flow-start fix; with EKF2_HGT_REF=2 flow never starts. "
                  "Apply px4_patches/*.patch to it, or run `python -m safmc_sim.px4sitl setup`.")
        if not ok:
            print(IN.NOT_SET_UP)
        return 0 if ok else 1

    build = IN.find_px4(a.px4)
    if build is None:
        print(IN.NOT_SET_UP, file=sys.stderr)
        return 2
    if not 1 <= a.drones <= 5:
        print("--drones must be 1-5", file=sys.stderr)
        return 2
    sets = list(a.set)
    cfg = make_config(a.config, sets=sets, strategy_defaults=False)
    extra = {}
    for s in a.param:
        k, v = s.split("=", 1)
        v = parse_value(v)
        extra[k.strip()] = int(v) if isinstance(v, int) else float(v)
    alt = a.alt if a.alt is not None else float(cfg.drone.flight_alt)
    names = [a.scenario] if a.cmd == "run" else SUITE
    stamp = time.strftime("%Y%m%d-%H%M%S")
    base = a.out or os.path.join("results", "px4sitl", f"{stamp}_{a.scenario if a.cmd == 'run' else 'suite'}")
    lines = []
    for name in names:
        sc = SCENARIOS[name]
        out = base if a.cmd == "run" else os.path.join(base, name)
        print(f"[{name}] {sc.title} ({a.drones} drones) -> {out}", flush=True)
        summary, rec = run_scenario(sc, n=a.drones, seed=a.seed, out_dir=out, build=build, overlay=a.overlay,
                                    alt=alt, cfg=cfg, extra_params=extra, return_recorder=True)
        sim = sim_rec = None
        if not a.no_compare:
            from .compare import battery_drain_for, run_sim
            sim, sim_rec = run_sim(sc, cfg, n=a.drones, seed=a.seed, battery_drain_s=battery_drain_for(sc))
        from .report import write_report
        txt = write_report(out, summary, sim, rec, sim_rec, sc)
        print(txt, flush=True)
        lines.append(txt)
    if a.cmd == "suite":
        with open(os.path.join(base, "report.md"), "w") as f:
            f.write("\n\n".join(lines) + "\n")
        print(f"\nSuite report: {os.path.join(base, 'report.md')}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
