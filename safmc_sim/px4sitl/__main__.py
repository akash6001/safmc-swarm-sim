"""PX4 SITL mode: real PX4 on the sim's physics, for failsafe checks on a few drones.

  python -m safmc_sim.px4sitl check
  python -m safmc_sim.px4sitl list
  python -m safmc_sim.px4sitl run   --scenario s1_force_disarm [--drones 3] [--seed 0] [--out DIR]
                                    [--param NAV_DLL_ACT=6 ...] [--no-compare]
  python -m safmc_sim.px4sitl suite [--drones 3] [--out DIR]

Needs a PX4 SITL build (see docs/px4_sitl.md): set PX4_DIR to the PX4-Autopilot tree, or
PX4_SITL_BUILD to its build/px4_sitl_default. Needs pymavlink (requirements-sitl.txt).
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time

from ..config import make_config, parse_value
from . import params as PP
from .bridge import find_px4
from .runner import SCENARIOS, SUITE, run_scenario

PATCH_MARK = "(_height_sensor_ref == HeightSensor::RANGE))\n\t\t\t\t&& isTimedOut"


def _check(build):
    out = {}
    out["px4_build"] = build
    if build:
        src = os.path.dirname(os.path.dirname(build))
        f = os.path.join(src, "src/modules/ekf2/EKF/aid_sources/optical_flow/optical_flow_control.cpp")
        if os.path.exists(f):
            txt = open(f).read()
            out["flow_start_fix"] = "(isTerrainEstimateValid() || isHorizontalAidingActive() || (_height_sensor_ref == HeightSensor::RANGE))" in txt
        try:
            v = subprocess.run(["git", "-C", src, "describe", "--tags", "--always", "--dirty"], capture_output=True, text=True, timeout=10)
            out["px4_version"] = v.stdout.strip()
        except (OSError, subprocess.SubprocessError):
            pass
    try:
        import pymavlink  # noqa: F401
        out["pymavlink"] = True
    except ImportError:
        out["pymavlink"] = False
    out["overlay"] = PP.DEFAULT_OVERLAY
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m safmc_sim.px4sitl", description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("check", help="find the PX4 build and check its version and the flow-start fix")
    sub.add_parser("list", help="list scenarios")
    for name in ("run", "suite"):
        p = sub.add_parser(name)
        if name == "run":
            p.add_argument("--scenario", required=True, choices=sorted(SCENARIOS))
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

    if a.cmd == "list":
        for k in sorted(SCENARIOS):
            mark = "*" if k in SUITE else " "
            print(f"{mark} {k:28s} {SCENARIOS[k].title}")
        print("\n* = in `suite`")
        return 0
    if a.cmd == "check":
        r = _check(find_px4())
        print(json.dumps(r, indent=1))
        ok = r["px4_build"] and r["pymavlink"]
        if r.get("flow_start_fix") is False:
            print("WARNING: PX4 lacks the EKF2 flow-start fix; with EKF2_HGT_REF=2 flow never starts. "
                  "Apply safmc_sim/px4sitl/px4_patches/*.patch (docs/px4_sitl.md).")
        return 0 if ok else 1

    build = find_px4(a.px4)
    if build is None:
        print("PX4 SITL build not found. Build it (docs/px4_sitl.md) and set PX4_DIR.", file=sys.stderr)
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
