"""The fixed metric set used by every review and comparison.

Each metric is computed per seed from the recorded files, then summarised over
seeds (mean, 95% interval, median, min, max).  The list is defined once, here,
so every review reports the same numbers in the same order with the same
meaning.  Change it only by adding metrics and bumping METRICS_VERSION; never
change what an existing id means.

A metric whose input was not recorded (for example ToF metrics in a "light"
recording) is reported as unmeasured, never as zero.
"""
from __future__ import annotations

import csv
import gzip
import json
import os
from dataclasses import dataclass
from typing import Callable

import numpy as np

from . import stats

METRICS_VERSION = 1


class SeedRecord:
    """Lazy access to one seed folder written by recorder.py."""

    def __init__(self, folder):
        self.folder = folder
        self._cache = {}

    def _load(self, key, fn):
        if key not in self._cache:
            self._cache[key] = fn()
        return self._cache[key]

    def _path(self, name):
        p = os.path.join(self.folder, name)
        return p if os.path.exists(p) else None

    @property
    def summary(self):
        def f():
            with open(os.path.join(self.folder, "summary.json")) as fh:
                return json.load(fh)
        return self._load("summary", f)

    @property
    def config(self):
        def f():
            p = self._path("config.json")
            if not p:
                return {}
            with open(p) as fh:
                return json.load(fh)
        return self._load("config", f)

    @property
    def events(self):
        def f():
            p = self._path("events.jsonl")
            if not p:
                return []
            with open(p) as fh:
                return [json.loads(line) for line in fh if line.strip()]
        return self._load("events", f)

    @property
    def packets(self):
        """dict of numpy arrays, or None if not recorded."""
        def f():
            p = self._path("packets.csv.gz")
            if not p:
                return None
            with gzip.open(p, "rt") as fh:
                rows = list(csv.reader(fh))[1:]
            if not rows:
                return {"t": np.zeros(0), "src": np.zeros(0, int), "kind": np.zeros(0, str),
                        "size": np.zeros(0, int), "n_rx": np.zeros(0, int), "n_ok": np.zeros(0, int),
                        "event": np.zeros(0, str)}
            c = list(zip(*rows))
            return {"t": np.array(c[0], float), "src": np.array(c[1], int), "kind": np.array(c[2]),
                    "size": np.array(c[3], int), "n_rx": np.array(c[4], int), "n_ok": np.array(c[5], int),
                    "event": np.array(c[6])}
        return self._load("packets", f)

    @property
    def traj(self):
        def f():
            p = self._path("trajectory.npz")
            return dict(np.load(p)) if p else None
        return self._load("traj", f)

    @property
    def tof(self):
        def f():
            p = self._path("tof.npz")
            return dict(np.load(p)) if p else None
        return self._load("tof", f)

    @property
    def loc_err(self):
        def f():
            p = self._path("loc_err.csv")
            if not p:
                return None
            a = np.loadtxt(p, delimiter=",", skiprows=1, ndmin=2)
            return a if a.size else np.zeros((0, 3))
        return self._load("loc_err", f)


@dataclass(frozen=True)
class Metric:
    id: str
    group: str
    unit: str
    higher_is_better: bool | None      # None = context only, no better/worse
    description: str
    fn: Callable[[SeedRecord], float | None]


def _s(key, scale=1.0, missing=-1):
    def f(r):
        v = r.summary.get(key)
        if v is None or v == missing:
            return None
        return float(v) * scale
    return f


def _ratio(num, den):
    def f(r):
        d = r.summary.get(den)
        return None if not d else float(r.summary.get(num, 0)) / float(d)
    return f


def _n_drones(r):
    return int(r.config.get("swarm", {}).get("n_drones", 0)) or None


def _crash_frac(r):
    n = _n_drones(r)
    return None if not n else r.summary.get("crashed", 0) / n


def _rescued(r):
    s = r.summary
    return float(s.get("regular_rescued", 0) + s.get("bonus_rescued", 0))


def _report_ok(r):
    s = r.summary
    if s.get("reported_count", -1) == -1:
        return 0.0
    return 1.0 if s.get("report_points", 0) > 0 else 0.0


def _land_ok_frac(r):
    s = r.summary
    n = s.get("task_landings", 0)
    return None if not n else s.get("task_landings_ok", 0) / n


def _pkt_delivery(r):
    p = r.packets
    if p is None:
        return None
    tx = p["event"] == "tx"
    n = p["n_rx"][tx].sum()
    return None if n == 0 else float(p["n_ok"][tx].sum() / n)


def _pkt_delivery_kind(kind):
    def f(r):
        p = r.packets
        if p is None:
            return None
        m = (p["event"] == "tx") & (p["kind"] == kind)
        n = p["n_rx"][m].sum()
        return None if n == 0 else float(p["n_ok"][m].sum() / n)
    return f


def _queue_drops_per_min(r):
    p = r.packets
    if p is None:
        return None
    rt = r.summary.get("run_time_s") or 0
    n = _n_drones(r)
    if not rt or not n:
        return None
    return float((p["event"] == "queue_drop").sum()) / (n * rt / 60.0)


def _beacon_gap_p95(r):
    """95th percentile over drones of the longest time a drone's beacons reached nobody."""
    p = r.packets
    if p is None:
        return None
    m = (p["event"] == "tx") & (p["kind"] == "beacon")
    if not m.any():
        return None
    gaps = []
    for s in np.unique(p["src"][m]):
        k = m & (p["src"] == s)
        t = p["t"][k]
        ok = p["n_ok"][k] > 0
        if len(t) < 2:
            continue
        g, last = 0.0, t[0]
        for ti, oi in zip(t, ok):
            if oi:
                g = max(g, ti - last)
                last = ti
        g = max(g, t[-1] - last)
        gaps.append(g)
    return float(np.percentile(gaps, 95)) if gaps else None


def _loc_err_final(r):
    """Mean over drones of the localisation error at each drone's last airborne sample."""
    a = r.loc_err
    if a is None or len(a) == 0:
        return None
    last = {}
    for t, i, e in a:
        last[int(i)] = e
    return float(np.mean(list(last.values())))


def _loc_err_max(r):
    a = r.loc_err
    return None if a is None or len(a) == 0 else float(a[:, 2].max())


def _loc_err_frac_over(th):
    def f(r):
        a = r.loc_err
        return None if a is None or len(a) == 0 else float((a[:, 2] > th).mean())
    return f


def _tof_valid(r):
    t = r.tof
    if t is None:
        return None
    return float(np.isfinite(t["med"]).mean())


def _tof_hit_shift(r):
    """Median ToF range error vs the true wall distance is not recorded; we report how far the
    estimated pose moves each recorded wall hit (median, metres) instead: |hit(est) - hit(true)|."""
    t = r.tof
    if t is None or len(t["t"]) == 0:
        return None
    med = t["med"]
    ang = t["beam_ang"][None, :]
    org = t["beam_origin"]

    def hits(pose):
        c, s = np.cos(pose[:, 2:3]), np.sin(pose[:, 2:3])
        ox = pose[:, 0:1] + c * org[None, :, 0] - s * org[None, :, 1]
        oy = pose[:, 1:2] + s * org[None, :, 0] + c * org[None, :, 1]
        a = pose[:, 2:3] + ang
        return ox + med * np.cos(a), oy + med * np.sin(a)
    xt, yt = hits(t["true_pose"])
    xe, ye = hits(t["est_pose"])
    d = np.hypot(xt - xe, yt - ye)
    d = d[np.isfinite(d)]
    return float(np.median(d)) if len(d) else None


def _airborne_frac(r):
    tr = r.traj
    if tr is None:
        return None
    ph = tr["phase"]
    names = [str(x) for x in tr["phase_names"]]
    air = names.index("air") if "air" in names else 2
    return float((ph == air).mean())


def _time_to_first_rescue(r):
    t0 = None
    for e in r.events:
        if e["kind"] == "run_start":
            t0 = e["t"]
            break
    if t0 is None:
        return None
    for e in r.events:
        if e["kind"] == "landed" and e["data"]:
            return float(e["t"] - t0)
    return None


METRICS: list[Metric] = [
    # --- outcome (booklet scoring)
    Metric("score", "outcome", "points", True, "Booklet score of the run", _s("score")),
    Metric("score_frac", "outcome", "fraction", True, "Score divided by the most points available in that arena",
           _ratio("score", "max_possible")),
    Metric("rescue_points", "outcome", "points", True, "Points from victims rescued and fires put out", _s("rescue_points")),
    Metric("report_points", "outcome", "points", True, "Points from the reporting drones", _s("report_points")),
    Metric("comms_link", "outcome", "0/1", True, "Comms link task done", _s("comms_link")),
    Metric("victims_rescued", "outcome", "count", True, "Regular plus bonus victims rescued", _rescued),
    Metric("fires_extinguished", "outcome", "count", True, "Fires put out", _s("fires_extinguished")),
    Metric("report_correct", "outcome", "0/1", True, "Reporters ended in the zone for the true count", _report_ok),
    # --- search
    Metric("victims_found_frac", "search", "fraction", True, "Victims seen by any drone / victims in arena",
           _ratio("found_victims", "victims_total")),
    Metric("coverage", "search", "fraction", True, "Searchable floor seen by a camera (truth)", _s("coverage")),
    Metric("coverage_unknown", "search", "fraction", True, "Unknown-area floor seen by a camera (truth)", _s("coverage_unknown")),
    Metric("first_detect_s", "search", "s", False, "Time from run start to the first target detection", _s("first_detect_s")),
    Metric("first_rescue_landing_s", "search", "s", False, "Time from run start to the first task landing", _time_to_first_rescue),
    # --- safety
    Metric("crashed", "safety", "count", False, "Drones crashed", _s("crashed")),
    Metric("crash_frac", "safety", "fraction", False, "Crashed drones / drones", _crash_frac),
    Metric("battery_landings", "safety", "count", False, "Drones that landed on low battery", _s("battery_landings")),
    Metric("airborne_frac", "safety", "fraction", None, "Fraction of drone-time spent airborne (recorded window)", _airborne_frac),
    # --- localisation and landing
    Metric("loc_err_mean_m", "localisation", "m", False, "Mean position error, airborne drones, 1 Hz", _s("loc_err_mean_m")),
    Metric("loc_err_p95_m", "localisation", "m", False, "95th percentile position error", _s("loc_err_p95_m")),
    Metric("loc_err_max_m", "localisation", "m", False, "Largest position error seen", _loc_err_max),
    Metric("loc_err_final_m", "localisation", "m", False, "Mean over drones of the error at their last airborne sample", _loc_err_final),
    Metric("loc_err_frac_over_0p5m", "localisation", "fraction", False, "Fraction of samples with error above 0.5 m", _loc_err_frac_over(0.5)),
    Metric("land_target_err_m", "localisation", "m", False, "Mean distance from task landings to their targets", _s("land_target_err_m")),
    Metric("task_landing_ok_frac", "localisation", "fraction", True, "Task landings within 1 m and in sight of the target", _land_ok_frac),
    Metric("slam_seq_accept", "localisation", "fraction", None, "NanoSLAM sequential ICP acceptance (real drone 8: 0.55-0.65)", _s("slam_seq_accept")),
    Metric("slam_loop_accept", "localisation", "fraction", None, "NanoSLAM loop-closure acceptance (real drone 8: 0.45-0.55)", _s("slam_loop_accept")),
    # --- comms
    Metric("pkt_delivery", "comms", "fraction", True, "Packets received / packets that could have been received", _pkt_delivery),
    Metric("beacon_delivery", "comms", "fraction", True, "Same, beacons only", _pkt_delivery_kind("beacon")),
    Metric("beacon_gap_p95_s", "comms", "s", False, "95th pct over drones of the longest time a drone's beacons reached nobody", _beacon_gap_p95),
    Metric("queue_drops_per_drone_min", "comms", "1/min", False, "Messages dropped from full send queues", _queue_drops_per_min),
    Metric("comms_latency_ms", "comms", "ms", False, "Mean delivery latency", _s("comms_latency_ms")),
    Metric("comms_airtime_frac", "comms", "fraction", False, "Fraction of time the channel carried our packets", _s("comms_airtime_frac")),
    # --- sensing
    Metric("tof_valid_frac", "sensing", "fraction", None, "ToF beams that returned a range (full recordings only)", _tof_valid),
    Metric("tof_hit_shift_m", "sensing", "m", False, "Median shift of ToF wall hits caused by pose error (full recordings only)", _tof_hit_shift),
    # --- time
    Metric("run_time_s", "time", "s", None, "Run time as scored", _s("run_time_s")),
    Metric("wall_time_s", "time", "s", None, "Computer time to simulate the run", _s("wall_time_s")),
]

METRIC_BY_ID = {m.id: m for m in METRICS}


def seed_folders(folder):
    return sorted(os.path.join(folder, d) for d in os.listdir(folder)
                  if d.startswith("seed_") and os.path.exists(os.path.join(folder, d, "summary.json")))


def per_seed(folder):
    """{metric id: {seed: value}} for every metric."""
    out = {m.id: {} for m in METRICS}
    for sf in seed_folders(folder):
        r = SeedRecord(sf)
        seed = int(r.summary.get("seed", os.path.basename(sf)[5:]))
        for m in METRICS:
            try:
                v = m.fn(r)
            except Exception:
                v = None
            out[m.id][seed] = None if v is None or not np.isfinite(v) else float(v)
    return out


def compute_metrics(folder):
    ps = per_seed(folder)
    seeds = sorted({s for d in ps.values() for s in d})
    res = {"metrics_version": METRICS_VERSION, "seeds": seeds, "metrics": {}}
    for m in METRICS:
        vals = [v for v in ps[m.id].values() if v is not None]
        d = stats.describe(vals) if vals else {"n": 0}
        d.update({"group": m.group, "unit": m.unit, "higher_is_better": m.higher_is_better,
                  "description": m.description})
        if not vals:
            d["unmeasured"] = True
        res["metrics"][m.id] = d
    sc = [v for v in ps["score"].values() if v is not None]
    if len(sc) >= 2:
        import itertools
        res["score_best_of_two"] = round(float(np.mean([max(a, b) for a, b in itertools.combinations(sc, 2)])), 3)
    res["per_seed"] = ps
    return res


def compare(folder_a, folder_b):
    """Paired comparison of every metric, B minus A, on shared seeds."""
    pa, pb = per_seed(folder_a), per_seed(folder_b)
    out = {"metrics_version": METRICS_VERSION, "a": folder_a, "b": folder_b, "metrics": {}}
    for m in METRICS:
        d = stats.paired(pa[m.id], pb[m.id], higher_is_better=m.higher_is_better is not False)
        if m.higher_is_better is None:
            d.pop("verdict", None)
            d.pop("b_wins", None)
            d.pop("b_losses", None)
            d.pop("ties", None)
        d.update({"group": m.group, "unit": m.unit})
        out["metrics"][m.id] = d
    out["shared_seeds"] = sorted(set(pa["score"]) & set(pb["score"]))
    return out


def metrics_table(metrics_json, fmt="md"):
    """Markdown table of a metrics.json, in the fixed order."""
    lines = ["| group | metric | mean ± 95% | median | min–max | n | unit |", "|---|---|---|---|---|---|---|"]
    for m in METRICS:
        d = metrics_json["metrics"].get(m.id, {})
        if d.get("unmeasured") or not d.get("n"):
            lines.append(f"| {m.group} | {m.id} | unmeasured | | | 0 | {m.unit} |")
            continue
        ci = f" ± {d['ci95']:.3g}" if d.get("ci95") is not None else ""
        lines.append(f"| {m.group} | {m.id} | {d['mean']:.3g}{ci} | {d['median']:.3g} | "
                     f"{d['min']:.3g}–{d['max']:.3g} | {d['n']} | {m.unit} |")
    return "\n".join(lines)


def compare_table(cmp_json):
    lines = ["| metric | A mean | B mean | B − A (95%) | B wins/ties/losses | Wilcoxon p | verdict |",
             "|---|---|---|---|---|---|---|"]
    for m in METRICS:
        d = cmp_json["metrics"].get(m.id, {})
        if not d.get("n"):
            lines.append(f"| {m.id} | unmeasured | | | | | |")
            continue
        ci = f" ± {d['diff_ci95']:.3g}" if d.get("diff_ci95") is not None else ""
        wtl = f"{d['b_wins']}/{d['ties']}/{d['b_losses']}" if "b_wins" in d else ""
        p = d.get("wilcoxon_p")
        lines.append(f"| {m.id} | {d['a_mean']:.3g} | {d['b_mean']:.3g} | {d['diff_mean']:+.3g}{ci} | {wtl} | "
                     f"{'' if p is None else f'{p:.3g}'} | {d.get('verdict', '')} |")
    return "\n".join(lines)
