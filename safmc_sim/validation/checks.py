"""Sanity checks on the simulator itself (no flight data needed).

booklet_examples   the two worked scoring examples in booklet section 3.4 must score 22 and 18
run_checks         fly a few full missions with a probe attached and check that no drone passed
                   through a wall or ran its battery flat in the air, that the set flight height is
                   within the limit (the sim holds height exactly, so only the setting can break it),
                   that the run kept to 10 min, that take-offs form at most 2 groups no more than
                   10 s wide, that the score is between 0 and the arena's maximum, and that the same
                   seed gives the same result twice
lab_checks         the drone 8 lab rectangle (3-4 Dec logbook): PX4 and NanoSLAM landing errors and
                   ICP acceptance rates must fall in the ranges the logbook records
"""
from __future__ import annotations

import numpy as np

from .. import geometry as G
from ..config import make_config
from ..dynamics import AIR, CRASHED


def _check(name, ok, detail, kind="check"):
    return dict(name=name, status="pass" if ok else "fail", detail=detail, kind=kind)


# ---------------------------------------------------------------------- booklet scoring examples
class _FakeSwarm:
    def __init__(self, P):
        from ..dynamics import LANDED
        self.p = np.asarray(P, float)
        self.phase = np.full(len(P), LANDED)
        self.on_drone = np.zeros(len(P), bool)


def _example_arena(targets):
    from ..arena import Arena, _zones
    a = Arena(W=18, H=18, y_band=5, y_unknown=11.5, x_known=11, door=(2, 4), walls=[], nets=[],
              pillars=np.zeros((0, 4)), targets=targets, zones=_zones(), prior_walls=[],
              marker={"footprint": 0.3, "height": 0.3, "tag_size": 0.2, "tag_faces": "top"},
              pillar_base_h=0.15, wall_h=2.0)
    return a.finalize()


def booklet_examples():
    from ..arena import Target
    from ..scoring import score
    T = lambda i, tp, x, y: Target(i, tp, x, y, 100 + i)
    cfg = make_config()
    tg1 = [T(0, "regular", 2, 6), T(1, "regular", 4, 6), T(2, "bonus", 6, 13), T(3, "bonus", 8, 13),
           T(4, "bonus", 14, 15), T(5, "fire", 15, 15.5), T(6, "comms", 3, 14), T(7, "comms", 10, 16)]
    d1 = [[2.5, 6], [4.5, 6], [6.5, 13], [8.5, 13], [13.6, 15], [3.5, 14], [10.5, 16], [16.0, 9.75], [15.6, 9.4]]
    r1 = score(_example_arena(tg1), _FakeSwarm(d1), cfg)
    tg2 = [T(0, "regular", 2, 6), T(1, "regular", 4, 6), T(2, "bonus", 6, 13), T(3, "bonus", 8, 13),
           T(6, "comms", 3, 14), T(7, "comms", 10, 16)]
    d2 = [[2.5, 6], [4.5, 6], [6.5, 13], [8.5, 13], [3.5, 14], [10.5, 16], [13.0, 6.75], [16.0, 9.75]]
    r2 = score(_example_arena(tg2), _FakeSwarm(d2), cfg)
    return [_check("booklet example 1 scores 22", r1["score"] == 22, f"scored {r1['score']}"),
            _check("booklet example 2 scores 18 (report floored at 0)", r2["score"] == 18 and r2["report_points"] == 0,
                   f"scored {r2['score']}, report {r2['report_points']}")]


# ---------------------------------------------------------------------- full-mission probe
class Probe:
    """Attached in place of the recorder: watches true states every sim step."""

    def __init__(self, sim):
        self.sim = sim
        sw = sim.swarm
        self.prev = sw.p[:, :2].copy()
        self.wall_cross = []
        self.max_z = 0.0

    def want_tof(self, t):
        return False

    def tof(self, *a):
        pass

    def packet(self, *a, **k):
        pass

    def step(self, t):
        sw = self.sim.swarm
        P = sw.p[:, :2]
        segs = self.sim.arena.wall_segs
        # a crash scatters the wreck by about 0.1 m, which can put it past the wall it hit: a drone
        # that has crashed was stopped by the wall, so it is not a crossing
        moved = np.nonzero((np.linalg.norm(P - self.prev, axis=1) > 1e-6) & (sw.phase != CRASHED))[0]
        if len(moved) and len(segs):
            hit = G.segments_cross_any(self.prev[moved], P[moved], segs)
            for i in moved[np.asarray(hit, bool)]:
                self.wall_cross.append((round(t, 2), int(i)))
        air = sw.phase == AIR
        if air.any():
            self.max_z = max(self.max_z, float(np.max(sw.z[air])))
        self.prev = P.copy()


def _takeoff_groups(times, gap=10.0):
    t = np.sort(np.asarray(times, float))
    groups = [[t[0]]] if len(t) else []
    for x in t[1:]:
        if x - groups[-1][0] > gap:
            groups.append([x])
        else:
            groups[-1].append(x)
    return groups


def _mission(job):
    """One full mission with the probe attached (top-level so it can run in a worker process)."""
    files, overrides, seed = job
    from ..scoring import _max_possible
    from ..sim import Simulation
    ov = dict(overrides or {})
    ov.update(seed=seed, arena_seed=seed)
    sim = Simulation(make_config(files, overrides=ov))
    pr = Probe(sim)
    sim.recorder = pr
    res = sim.run()
    g = _takeoff_groups(sim.takeoff_at)
    return dict(seed=seed, wall=pr.wall_cross, max_z=pr.max_z, flight_alt=float(sim.cfg.drone.flight_alt),
                batt=[i for i, why in enumerate(sim.swarm.crash_reason) if why == "battery empty"],
                time=float(res["run_time_s"]), groups=len(g), spread=max((max(x) - min(x) for x in g), default=0.0),
                score=float(res["score"]), max_score=float(_max_possible(sim.arena)),
                key=[res.get(k) for k in ("score", "run_time_s", "coverage", "crashed")])


def run_checks(files=None, overrides=None, seeds=(0, 1, 2), z_max=1.4, t_max=600.0, workers=None):
    """Returns (checks, per-seed rows). The first seed is flown twice to check determinism."""
    from concurrent.futures import ProcessPoolExecutor
    jobs = [(files, overrides, s) for s in list(seeds) + [seeds[0]]]
    if workers == 1:
        rows = [_mission(j) for j in jobs]
    else:
        with ProcessPoolExecutor(max_workers=workers) as ex:
            rows = list(ex.map(_mission, jobs))
    again, rows = rows[-1], rows[:-1]
    n = len(rows)
    wall = [(r["seed"],) + w for r in rows for w in r["wall"]]
    out = [_check("no drone passes through a wall", not wall,
                  f"{len(wall)} crossings in {n} runs" + (f", first: seed {wall[0][0]} drone {wall[0][2]} at {wall[0][1]} s" if wall else "")),
           _check(f"set flight height is at or below {z_max} m",
                  max(max(r["flight_alt"], r["max_z"]) for r in rows) <= z_max,
                  f"set to {rows[0]['flight_alt']:.2f} m, highest flown {max(r['max_z'] for r in rows):.2f} m"),
           _check("no drone runs its battery flat in the air", not any(r["batt"] for r in rows),
                  f"{sum(len(r['batt']) for r in rows)} drones in {n} runs"),
           _check(f"run time at most {t_max:.0f} s", max(r["time"] for r in rows) <= t_max + 1e-6,
                  f"longest {max(r['time'] for r in rows):.0f} s"),
           _check("at most 2 take-off groups, each within 10 s",
                  max(r["groups"] for r in rows) <= 2 and max(r["spread"] for r in rows) <= 10.0,
                  f"most groups {max(r['groups'] for r in rows)}, widest {max(r['spread'] for r in rows):.1f} s")]
    bad = [r for r in rows if not (0 <= r["score"] <= r["max_score"])]
    out.append(_check("score between 0 and the arena maximum", not bad,
                      ", ".join(f"seed {r['seed']}: {r['score']:g}/{r['max_score']:g}" for r in rows)))
    out.append(_check("same seed gives the same result", again["key"] == rows[0]["key"],
                      f"seed {rows[0]['seed']}: {rows[0]['key']} vs {again['key']}"))
    return out, rows


# ---------------------------------------------------------------------- drone 8 lab rectangle
LAB_BANDS = {  # logbook 3-4 Dec 2026, drone 8
    "px4_median_cm": (5.0, 31.0),
    "nanoslam_median_cm": (1.0, 8.0),
    "seq_accept": (0.50, 0.70),
    "loop_accept": (0.40, 0.85),
}


def lab_checks(files=None, n=12):
    from ..calibrate import run_calibration
    summ, _ = run_calibration(make_config(files), n=n, method="nanoslam", verbose=False)
    out = []
    for k, (lo, hi) in LAB_BANDS.items():
        v = summ.get(k)
        if v is None:
            continue
        scale = 100 if k.endswith("accept") else 1
        unit = " %" if scale == 100 else " cm"
        out.append(_check(f"lab rectangle: {k.replace('_', ' ')} in {lo * scale:g}-{hi * scale:g}{unit}",
                          lo <= v <= hi, f"sim {v * scale:.1f}{unit} over {n} flights", kind="real"))
    return out
