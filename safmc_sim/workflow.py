"""Record simulation runs into dated result folders.

  python -m safmc_sim record --strategy zone_split --swarm configs/swarm/default.yaml

writes

  results/<YYYY-MM-DD>/<HHMMSS>_<strategy>__<swarm>[_<tag>]/
      manifest.json        when, git commit, strategy file hash, seeds, command line
      strategy/            copy of the strategy.py and spec.md that were run
      swarm.yaml           copy of the swarm config file
      resolved_config.json the full config used (seed fields show the first seed)
      runs.csv             one row per seed (all scalar results)
      metrics.json         the fixed metric set (see metrics.py), computed from the records
      seed_000/ ...        per-seed records (see recorder.py)

A swarm config file is YAML (or JSON).  Every top-level key except the three
below is a config section, exactly as in safmc_sim/config.py:

  name: default              # used in the folder name (default: file name)
  description: ...           # free text, copied to the manifest
  run:                       # how to run, not what to simulate
    seeds: 0-9
    workers: 0               # 0 = all cores but one
    record: light            # summary | light | full (full adds ToF scans)
    fast: false              # lighter sensor rates for quick looks
"""
from __future__ import annotations

import csv
import datetime as dt
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import time
from concurrent.futures import ProcessPoolExecutor

from .config import ConfigError, load_file, make_config, to_plain

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESULTS_DIR = os.environ.get("SAFMC_RESULTS", os.path.join(REPO_ROOT, "results"))
WORKFLOW_KEYS = ("name", "description", "run")
RUN_DEFAULTS = {"seeds": "0-9", "workers": 0, "record": "light", "fast": False}
FAST = {"sim.tof_hz": 7.5, "sim.decision_hz": 4.0, "sim.comms_hz": 10.0}


def parse_seeds(s):
    """'0-9', '3', '0,4,7-9', a number or a list -> list of seeds."""
    if isinstance(s, int):
        return [s]
    if isinstance(s, (list, tuple)):
        return [int(x) for x in s]
    out = []
    for part in str(s).split(","):
        m = re.fullmatch(r"\s*(\d+)\s*(?:-\s*(\d+)\s*)?", part)
        if not m or (m[2] and int(m[2]) < int(m[1])):
            raise ConfigError(f"seeds must look like 0-9 or 0,4,7-9, not {s!r}")
        out += range(int(m[1]), int(m[2] or m[1]) + 1)
    return out


def _flatten(d, prefix=""):
    out = {}
    for k, v in d.items():
        key = f"{prefix}{k}"
        if isinstance(v, dict) and key != "strategy.params":
            out.update(_flatten(v, key + "."))
        else:
            out[key] = v
    return out


def load_swarm(path):
    """Returns (name, description, run options, config overrides as dotted keys)."""
    raw = load_file(path) if path else {}
    name = str(raw.get("name") or (os.path.splitext(os.path.basename(path))[0] if path else "default"))
    run = dict(RUN_DEFAULTS)
    run.update(raw.get("run") or {})
    for k in run:
        if k not in RUN_DEFAULTS:
            raise ConfigError(f"{path}: unknown key '{k}' under run (it takes {', '.join(RUN_DEFAULTS)})")
    if run["record"] not in ("summary", "light", "full"):
        raise ConfigError(f"{path}: run.record must be summary, light or full, not {run['record']!r}")
    if not isinstance(run["fast"], bool):
        raise ConfigError(f"{path}: run.fast must be true or false, not {run['fast']!r}")
    sections = {k: v for k, v in raw.items() if k not in WORKFLOW_KEYS}
    ov = {}
    for k, v in sections.items():
        if isinstance(v, dict):
            ov.update(_flatten(v, k + "."))
        else:
            ov[k] = v
    return name, raw.get("description", ""), run, ov


def git_info():
    def g(*a):
        try:
            return subprocess.run(["git", "-C", REPO_ROOT, *a], capture_output=True, text=True, timeout=10).stdout.strip()
        except Exception:
            return ""
    return {"commit": g("rev-parse", "HEAD"), "branch": g("rev-parse", "--abbrev-ref", "HEAD"),
            "dirty": bool(g("status", "--porcelain", "--untracked-files=no"))}


def _sha(path):
    if not path or not os.path.exists(path):
        return None
    with open(path, "rb") as f:
        return hashlib.sha256(f.read()).hexdigest()[:16]


def _safe(s):
    return "".join(c if c.isalnum() or c in "-_" else "-" for c in str(s))[:40]


def run_seed(job):
    """job = (overrides, seed, level, folder). Runs one seed and writes its records."""
    overrides, seed, level, folder = job
    from .recorder import Recorder
    from .sim import Simulation
    ov = dict(overrides)
    ov["seed"] = seed
    if ov.get("arena_seed") is None:
        ov["arena_seed"] = seed
    if level != "summary":
        ov["sim.record_replay"] = True
    cfg = make_config(None, overrides=ov)
    sim = Simulation(cfg)
    rec = Recorder(level)
    rec.attach(sim)
    res = sim.run()
    rec.write(folder, res, to_plain(cfg), html=level != "summary")
    flat = {k: v for k, v in res.items() if not isinstance(v, (dict, list))}
    flat["crash_reasons"] = json.dumps(res.get("crash_reasons", {}))
    return flat


def record(strategy=None, swarm=None, seeds=None, workers=None, level=None, tag="", sets=None,
           fast=None, results_dir=None, progress=True, argv=None):
    """Run a strategy under a swarm config over several seeds and record everything.

    Returns the path of the new results folder."""
    from .strategy_api import resolve_path
    name, desc, run, ov = load_swarm(swarm)
    if strategy:
        ov["strategy.name"] = strategy
    for k, v in (sets or {}).items():
        ov[k] = v
    if fast if fast is not None else run.get("fast"):
        for k, v in FAST.items():
            ov.setdefault(k, v)
    seeds = parse_seeds(seeds if seeds is not None else run["seeds"])
    level = level or run["record"]
    workers = workers if workers is not None else int(run.get("workers") or 0)
    workers = workers or max(1, (os.cpu_count() or 2) - 1)

    cfg0 = make_config(None, overrides=dict(ov, seed=seeds[0]))
    strat_name = cfg0.strategy.name
    spath = resolve_path(cfg0)

    now = dt.datetime.now().astimezone()
    root = results_dir or RESULTS_DIR
    folder = os.path.join(root, now.strftime("%Y-%m-%d"),
                          f"{now.strftime('%H%M%S')}_{_safe(strat_name)}__{_safe(name)}" + (f"_{_safe(tag)}" if tag else ""))
    os.makedirs(folder, exist_ok=False)
    if spath:
        os.makedirs(os.path.join(folder, "strategy"))
        shutil.copy(spath, os.path.join(folder, "strategy", "strategy.py"))
        spec = os.path.join(os.path.dirname(spath), "spec.md")
        if os.path.exists(spec):
            shutil.copy(spec, os.path.join(folder, "strategy", "spec.md"))
    if swarm:
        shutil.copy(swarm, os.path.join(folder, "swarm" + os.path.splitext(swarm)[1]))
    with open(os.path.join(folder, "resolved_config.json"), "w") as f:
        json.dump(to_plain(cfg0), f, indent=1, sort_keys=True)
    manifest = {
        "created": now.isoformat(timespec="seconds"),
        "strategy": strat_name, "strategy_path": os.path.relpath(spath, REPO_ROOT) if spath else "built-in",
        "strategy_sha": _sha(spath), "swarm": name, "swarm_file": swarm, "description": desc,
        "seeds": seeds, "record": level, "tag": tag, "overrides": ov,
        "git": git_info(), "python": sys.version.split()[0],
        "command": " ".join(argv) if argv else None,
    }
    with open(os.path.join(folder, "manifest.json"), "w") as f:
        json.dump(manifest, f, indent=1, default=str)

    jobs = [(ov, s, level, os.path.join(folder, f"seed_{s:03d}")) for s in seeds]
    rows = []
    t0 = time.time()
    if progress:
        print(f"recording {strat_name} x {name}: {len(seeds)} seeds, {workers} workers -> {folder}")
    if workers == 1 or len(jobs) == 1:
        it = map(run_seed, jobs)
        for r in it:
            rows.append(r)
            if progress:
                print(f"  seed {r['seed']}: score {r['score']}  ({time.time() - t0:.0f}s)")
    else:
        with ProcessPoolExecutor(max_workers=min(workers, len(jobs))) as ex:
            for r in ex.map(run_seed, jobs):
                rows.append(r)
                if progress:
                    print(f"  seed {r['seed']}: score {r['score']}  ({time.time() - t0:.0f}s)")
    write_rows(rows, os.path.join(folder, "runs.csv"))
    from .metrics import compute_metrics
    m = compute_metrics(folder)
    with open(os.path.join(folder, "metrics.json"), "w") as f:
        json.dump(m, f, indent=1)
    manifest["wall_time_s"] = round(time.time() - t0, 1)
    with open(os.path.join(folder, "manifest.json"), "w") as f:
        json.dump(manifest, f, indent=1, default=str)
    return folder


def write_rows(rows, path):
    keys = []
    for r in rows:
        for k in r:
            if k not in keys:
                keys.append(k)
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in sorted(rows, key=lambda r: r["seed"]):
            w.writerow(r)


def list_results(results_dir=None, n=20):
    """Newest result folders first: (path, manifest)."""
    root = results_dir or RESULTS_DIR
    out = []
    if not os.path.isdir(root):
        return out
    for day in sorted(os.listdir(root), reverse=True):
        dpath = os.path.join(root, day)
        if not os.path.isdir(dpath) or not day[:4].isdigit():
            continue
        for run in sorted(os.listdir(dpath), reverse=True):
            mp = os.path.join(dpath, run, "manifest.json")
            if os.path.exists(mp):
                with open(mp) as f:
                    out.append((os.path.join(dpath, run), json.load(f)))
            if len(out) >= n:
                return out
    return out


def resolve_results(arg, results_dir=None):
    """A results folder path, or 'latest', or 'latest~1' (one before)."""
    if arg and os.path.isdir(arg):
        return os.path.abspath(arg)
    if arg is None or arg.startswith("latest"):
        k = int(arg.split("~")[1]) if arg and "~" in arg else 0
        lst = list_results(results_dir, n=k + 1)
        if len(lst) <= k:
            raise FileNotFoundError("no recorded results yet; run `python -m safmc_sim record` first")
        return lst[k][0]
    root = results_dir or RESULTS_DIR
    cands = [p for p, _ in list_results(root, n=10000) if os.path.basename(p).find(arg) >= 0]
    if len(cands) == 1:
        return cands[0]
    raise FileNotFoundError(f"results folder '{arg}' not found" + (f" ({len(cands)} matches)" if cands else ""))
