"""`python -m safmc_sim validate`: run every check and write a dated report.

Sections
  1 Simulator checks     booklet scoring examples, full missions with a probe (walls, altitude,
                         battery, run time, take-off groups, score range, determinism)
  2 Lab rectangle        drone 8 logbook (3-4 Dec): landing errors and ICP acceptance bands
  3 Fitted drone model   flow scale, heading, placement and hover noise fitted from the L-1 flights, hold-out
                         checks, and which parameters rest on a single drone
  4 Flight replay        each real L-1 block flown in the sim, landing error vs Vicon
  4b Hold-out flights    flights kept out of the fit and replay (validation/holdout.py)
  5 Statistics           score spread over seeds and how many seeds a comparison needs
  6 Unmeasured           every config value still marked [assume]

Output: results/validation/<YYYY-MM-DD_HHMMSS>[_tag]/report.md, report.json, replay.csv
"""
from __future__ import annotations

import csv
import datetime as dt
import json
import math
import os
import re
import time

import numpy as np

from ..config import make_config
from . import checks as C
from . import fit as F
from . import holdout as HO
from . import l1_replay as R

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DATA = os.path.join(ROOT, "validation", "data")


def assumptions():
    """Config values marked [assume] in config.py, as (dotted key, comment)."""
    path = os.path.join(ROOT, "safmc_sim", "config.py")
    out, section = [], None
    for line in open(path):
        m = re.match(r'^    "(\w+)": \{', line)
        if m:
            section = m.group(1)
        if "[assume" not in line:
            continue
        keys = re.findall(r'"(\w+)":', line)
        note = line.split("#", 1)[1].strip() if "#" in line else ""
        for k in keys or [""]:
            out.append((f"{section}.{k}" if section and k else (section or k), note))
    return [a for a in out if a[0]]


def _seeds_needed(sd, diff=1.0, paired_rho=0.5):
    """Paired seeds needed to detect a true difference of `diff` points (two-sided 5 % test, 80 %
    power), the same rule as stats.paired. sd is the score spread of one configuration."""
    if not np.isfinite(sd) or sd <= 0:
        return 0
    sd_diff = sd * math.sqrt(2 * (1 - paired_rho))
    return int(math.ceil(((1.96 + 0.84) * sd_diff / diff) ** 2))


def validate(quick=False, out_root=None, tag="", workers=None, files=None, refit=True, log=print):
    t0 = time.time()
    stamp = dt.datetime.now().strftime("%Y-%m-%d_%H%M%S") + (f"_{tag}" if tag else "")
    out_dir = os.path.join(out_root or os.path.join(ROOT, "results", "validation"), stamp)
    os.makedirs(out_dir, exist_ok=True)
    rep = dict(created=stamp, quick=quick, config_files=files or [], sections={})

    log("1/5 simulator checks")
    ov = {}
    if quick:
        from ..workflow import FAST, load_swarm
        ov = dict(load_swarm(os.path.join(ROOT, "configs", "swarm", "quick.yaml"))[3])
        ov.update(FAST)
    seeds = (0, 1) if quick else (0, 1, 2, 3)
    chk = C.booklet_examples()
    mc, rows = C.run_checks(files, overrides=ov, seeds=seeds, workers=workers)
    rep["sections"]["checks"] = chk + mc

    log("2/5 lab rectangle")
    rep["sections"]["lab"] = C.lab_checks(files, n=6 if quick else 20)

    log("3/5 fitted drone model")
    fit = F.fit(DATA)
    raw = F.fit(DATA, fleet_factor=1.0)
    mk = lambda ov: make_config(files, overrides=ov)
    F.fit_hover(raw, DATA, mk, n_seeds=10 if quick else 20)
    for k in ("drone.turbulence_acc", "odom.vel_noise"):      # noise terms: no fleet widening
        if k in raw["params"]:
            fit["params"][k] = raw["params"][k]
    fit["notes"] += [n for n in raw["notes"] if n.startswith("Hover noise")]
    if refit:
        F.write(fit, os.path.join(DATA, "l1_fit.json"), os.path.join(ROOT, "configs", "fitted", "l1.yaml"))
    rep["sections"]["fit"] = fit

    log("4/5 flight replay vs Vicon, and the hold-out flights")
    cfg = make_config(files, overrides=F.overrides(raw))
    rp = R.compare(cfg, DATA, n_seeds=12 if quick else 40)
    rep["sections"]["replay"] = rp
    cfg_fleet = make_config(files, overrides=F.overrides(fit))
    ho, ho_real = HO.run(cfg, DATA, n_seeds=12 if quick else 40, cfg_fleet=cfg_fleet)
    rep["sections"]["holdout"] = ho
    rep["sections"]["holdout_rect_real"] = ho_real
    with open(os.path.join(out_dir, "replay.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rp[0].keys()))
        w.writeheader()
        w.writerows(rp)

    log("5/5 statistics")
    sc = np.array([r["score"] for r in rows], float)
    sd = float(sc.std(ddof=1)) if len(sc) > 1 else float("nan")
    rep["sections"]["stats"] = dict(n_seeds=len(sc), score_mean=float(sc.mean()), score_sd=sd,
                                    seeds_for_1pt=_seeds_needed(sd, 1.0), seeds_for_2pt=_seeds_needed(sd, 2.0),
                                    note="80 % power, paired on common seeds, correlation 0.5 assumed")
    rep["sections"]["assumptions"] = [dict(key=k, note=n) for k, n in assumptions()]
    rep["wall_time_s"] = round(time.time() - t0, 1)
    json.dump(rep, open(os.path.join(out_dir, "report.json"), "w"), indent=1, default=float)
    open(os.path.join(out_dir, "report.md"), "w").write(render(rep))
    return out_dir, rep


def _status_counts(items):
    c = {}
    for x in items:
        c[x["status"]] = c.get(x["status"], 0) + 1
    return ", ".join(f"{v} {k}" for k, v in sorted(c.items()))


def render(rep):
    S = rep["sections"]
    L = [f"# Validation report {rep['created']}", ""]
    allc = S["checks"] + S["lab"] + S["replay"] + [h for h in S.get("holdout", []) if h["status"] != "not judged"]
    L += [f"Mode: {'quick' if rep['quick'] else 'full'}. Took {rep['wall_time_s']:.0f} s. "
          f"Overall: {_status_counts(allc)}.", ""]
    L += ["## 1. Simulator checks", "", "| Check | Result | Detail |", "|---|---|---|"]
    L += [f"| {c['name']} | {c['status']} | {c['detail']} |" for c in S["checks"]]
    L += ["", "## 2. Lab rectangle (drone 8 logbook, 3-4 Dec)", "", "| Check | Result | Detail |", "|---|---|---|"]
    L += [f"| {c['name']} | {c['status']} | {c['detail']} |" for c in S["lab"]]
    fit = S["fit"]
    L += ["", "## 3. Drone model fitted from the L-1 flights (17-18 Dec)", "",
          f"Flight controllers in the data: {', '.join(fit['flight_controllers'])}. "
          + ("All parameters rest on one drone, so the fleet values below have their spreads widened "
             f"by {fit['fleet_factor']}x. Add logs from a second drone to replace this guess." if fit["n_flight_controllers"] < 2 else ""),
          "", "| Parameter | Fleet value | One-drone value | Flights | Single drone | How |", "|---|---|---|---|---|---|"]
    for k, v in fit["params"].items():
        if k.startswith("_"):
            continue
        L.append(f"| {k} | {v['value']} | {v.get('raw', v['value'])} | {v.get('from_flights', '')} | "
                 f"{'yes' if v.get('single_drone') else 'no'} | {v['how']} |")
    L += ["", "Measured but not used as sim parameters:", ""]
    for k, v in fit["params"].items():
        if k.startswith("_"):
            val = v["value"]
            if isinstance(val, dict) and "median" in val:
                val = f"median {val['median']}, p10-p90 {val['p10']}-{val['p90']} (n={val['n']})"
            L.append(f"- {k[1:]}: {val}. {v['how']}.")
    L += ["", "Hold-out checks (fit on one set, test on the other; 'shifts' means |z| >= 2):", ""]
    for h in fit["holdout"]:
        L.append(f"- {h['param']}: {h['status']}" + (f" (train {h['train_mean']}, test {h['test_mean']}, z {h['z']})" if "z" in h else ""))
    if fit["notes"]:
        L += [""] + [f"- {n}" for n in fit["notes"]]
    L += ["", "## 4. Flight replay vs Vicon", "",
          f"Each block flown in the sim with the one-drone values; pass if the median landing error is within "
          f"max({R.TOL_ABS * 100:.0f} cm, {R.TOL_REL * 100:.0f} %) of the real one, or, with 3 real flights or fewer, "
          "if the real median falls in the middle half of the sim flights. 'unclear': outside that, but too few "
          "flights to tell the difference from chance (Mann-Whitney p >= 0.05). Blocks 1 and 3a flew the same "
          "setup and are judged together. Methods named fw_* are the drone's own localisation code.", "",
          "| Block | Method (sim) | Cross | Real n | Real median | Sim median | Sim p90 | Runaways | Result |", "|---|---|---|---|---|---|---|---|---|"]
    for r in S["replay"]:
        L.append(f"| {r['block']} | {r['method']} ({r['sim_method']}) | {r['target']} | {r['n_real']} | {r['real_median_m']:.2f} | "
                 f"{r['sim_median_m']:.2f} | {r['sim_p90_m']:.2f} | {r['runaways_real']} | {r['status']} |")
    L += ["", "Not reproduced: the T2 runaways of MCL and AMCL on the SLAM map (blocks 4, 5 and 8). The fixes, their "
          "timing and PX4's response match the logs, but the simulated filter does not stick at 1.5-1.7 m along "
          "the wall. The scans the drone recorded on those runs are needed to see why.", ""]

    if S.get("holdout"):
        rr = S.get("holdout_rect_real", {})
        L += ["## 4b. Hold-out flights", "",
              "Flights the flight summary set aside (validation/data/holdout/): none of them is used in the fit or the "
              f"replay. Each is flown in the sim with the fitted model; the real value holds if it falls between the "
              f"{HO.P_LO:.0f}th and {HO.P_HI:.0f}th percentile of the simulated flights.", "",
              "| Check | Real | Sim median | Sim 5-95 % | Percentile | Result |", "|---|---|---|---|---|---|"]
        for h in S["holdout"]:
            L.append(f"| {h['name']} | {h['real']} | {h['sim_median']} | {h['sim_p5_p95'][0]} to {h['sim_p5_p95'][1]} | "
                     f"{h['percentile']} | {h['status']} |")
        notes = [h["note"] for h in S["holdout"] if h.get("note")]
        if rr:
            L += ["", f"15 Dec rectangle as flown (Vicon stops): legs {rr.get('legs')} m against 5.5 / 7.5 / 5.5 / 7.5 commanded; "
                      f"forward scale error {rr['fwd']:+.3f}, sideways {rr['side']:+.3f}."]
        L += [""] + [f"- {n}" for n in notes] + [""]
    st = S["stats"]
    L += ["## 5. Statistics", "",
          f"Score over {st['n_seeds']} seeds: mean {st['score_mean']:.1f}, sd {st['score_sd']:.1f}. "
          f"Detecting a true 1-point difference between two configurations (paired seeds, 80 % power) needs about "
          f"{st['seeds_for_1pt']} seeds; 2 points, about {st['seeds_for_2pt']}. This assumes the two scores correlate at 0.5; "
          "`compare` works the number out from the measured differences.", ""]
    L += ["## 6. Unmeasured assumptions", "", "Config values still marked [assume]; measure these on the real drone or venue:", ""]
    L += [f"- `{a['key']}`: {a['note']}" for a in S["assumptions"]]
    return "\n".join(L) + "\n"
