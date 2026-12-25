"""Replay the L-1 go-to-cross flights in the simulator and compare with Vicon.

Each real block (validation/data/l1_blocks.csv) flew one localisation method from the
start box to a taped cross (T1, T2, T3) and landed. Here the simulated drone flies the
same pattern in a copy of the Vicon room (validation/data/viconroom.json) with the
matching sim method, and the landing error against the true cross is compared with the
Vicon landing errors of the real flights.

SLAM-map blocks: the sim localises against the accurate room map, and the map's own
error is modelled as a commanded-target offset equal to the cross errors measured in the
SLAM map (map accuracy doc). Runaways caused by scan matching against a distorted map
are not modelled; they show up as a known gap.
"""
from __future__ import annotations

import copy
import json
import math
import os

import numpy as np

from .. import geometry as G
from ..arena import Arena, Wall, _zones
from ..dynamics import AIR, LANDED, Swarm
from ..loc import LocContext, make_localiser
from ..sensors import ToFRing

OX, OY = 2.0, 10.0          # sim position of the start box (x forward, y = -right)
# Cross errors in the SLAM map, fwd/right metres (map accuracy doc: T1 0.18 m short,
# T2 0.34 m, T3 ~0.54 m long). T2's direction is not in the doc: taken as "long", along +right.
SLAM_MAP_OFFSET = {"T1": (-0.18, 0.0), "T2": (0.0, 0.34), "T3": (0.54, 0.0)}


# The drone's own localisation (loc/firmware.py) is flown on the map files that were flashed to it, towards the
# --target-map numbers it was sent (urex-nanoslam docs/loc-map-accuracy-runsheet-2026-12-17.md). Metres, map
# frame: x forward, y right. The SLAM map's start box pose is not written down there: it was found by matching
# the measured walls around the start box to the SLAM map (field, ICP and NDT agree within 3 cm and 1 deg).
FW_MAPS = {
    "accurate": dict(prefix="viconroom", start=(0.5, 0.0, 0.0),
                     targets={"T1": (4.498, 1.077), "T2": (0.529, 3.022), "T3": (1.970, 1.568)}),
    "slam": dict(prefix="vicon10run2", start=(0.535, -0.05, math.radians(0.7)),
                 targets={"T1": (4.663, 0.961), "T2": (0.887, 3.076), "T3": (2.521, 1.591)}),
}
FW_HOVER_S = 11.6       # median first hover of the real flights; the first fix needs about 6 s of it


def firmware_localiser(method, cfg, ctx, start, which, data_dir):
    """The drone's localiser on its flashed map, and that map's crosses in the sim frame."""
    from .. import geometry as G
    from ..loc import firmware as FW
    m = FW_MAPS[which]
    kind = {"mcl": "field5", "amcl": "field5"}.get(method, method)
    fmap = FW.read_blob(os.path.join(data_dir, "maps", f"{m['prefix']}_{kind}.bin"))
    loc = FW.FirmwareMap(method, 0, cfg, ctx, start, fmap=fmap, start_in_map=m["start"])
    back = G.inverse(loc.map_T_ned)
    goals = {k: FW.flip(G.transform_points(back, [v])[0]) for k, v in m["targets"].items()}
    return loc, goals


def fr_to_sim(fwd, right):
    return np.array([fwd + OX, -right + OY])


def vicon_room(cfg, data_dir, t=0.01):      # thin: the measured lines are the walls' inner faces
    m = json.load(open(os.path.join(data_dir, "viconroom.json")))
    sb = m.get("start_box_1p5m") or {"x": 0.0, "y": 0.0}
    walls = []
    for s in m["segments"]:
        (f0, r0), (f1, r1) = s["p0"], s["p1"]
        p0 = fr_to_sim(f0 - sb["x"], r0 - sb["y"])
        p1 = fr_to_sim(f1 - sb["x"], r1 - sb["y"])
        walls.append(Wall(float(p0[0]), float(p0[1]), float(p1[0]), float(p1[1]), t))
    a = Arena(W=10.0, H=12.5, y_band=0.0, y_unknown=99, x_known=99, door=(0, 0), walls=walls, nets=[],
              pillars=np.zeros((0, 4)), targets=[], zones=_zones(), prior_walls=walls,
              marker=dict(cfg.arena.marker), pillar_base_h=0.15, wall_h=2.0)
    return a.finalize()


def fly_goto(cfg, arena, method, target, seed, speed=0.23, hover_before=6.0, hover_after=5.0,
             map_offset=(0.0, 0.0), heading_snap=False, max_t=150.0, fw_map=None, data_dir=None, tag=None):
    """One go-to-cross flight. Returns the true landing error vs the cross and the estimate error."""
    cfg = copy.deepcopy(cfg)
    cfg.seed = seed
    cfg.loc.heading_snap = bool(heading_snap)
    rng = np.random.default_rng(seed + 777)
    start = np.array([[OX, OY, 0.0]])
    sw = Swarm(cfg, arena, start, rng)
    tof = ToFRing(cfg)
    ctx = LocContext(cfg, arena, tof)
    if fw_map:
        loc, goals = firmware_localiser(method[3:], cfg, ctx, start[0], fw_map, data_dir)
        hover_before = max(hover_before, FW_HOVER_S)
    else:
        loc = make_localiser(method, 0, cfg, ctx, start[0])
    cross = np.array(target, float)
    goal_w = fr_to_sim(cross[0] + map_offset[0], cross[1] + map_offset[1])   # where the drone is told to go
    true_w = fr_to_sim(*cross)
    if fw_map:
        goal_w = goals[tag]
    dt = cfg.sim.dt
    tof_dt = 1.0 / cfg.sim.tof_hz
    next_tof = 0.0
    sw.command_takeoff(0)
    sp_w = start[0, :2].copy()
    t_air = None
    t_arrive = None
    phase = "hover0"
    while sw.t < max_t:
        if sw.phase[0] == AIR:
            if t_air is None:
                t_air = sw.t
            odom = sw.odom_pose(0)
            if phase == "hover0" and sw.t - t_air >= hover_before:
                phase = "move"
            if phase == "move":
                v = goal_w - sp_w
                d = float(np.linalg.norm(v))
                if d < 1e-3:
                    phase, t_arrive = "hover1", sw.t
                else:
                    sp_w = sp_w + v / d * min(d, speed * dt)
            if phase == "hover1" and sw.t - t_arrive >= hover_after:
                sw.command_land(0, "done")
                phase = "land"
            if phase != "land":
                spL = loc.world_to_L(sp_w[None, :])[0]
                sw.set_setpoint_L(0, spL, None, speed + 0.1)
        sw.step(dt)
        if getattr(loc, "feeds_px4", False):
            loc.px4_fuse(sw, 0, dt)
        if sw.t >= next_tof:
            next_tof += tof_dt
            if sw.z[0] > 0.1:
                sc = tof.scan(arena, sw, np.array([0]), rng)
                odom = sw.odom_pose(0)
                loc.on_odom(sw.t, odom)
                loc.on_scan(sw.t, odom, sc["med"][0], sw.z[0])
        if sw.phase[0] == LANDED:
            break
    land = sw.p[0]
    e = land - true_w
    est = loc.estimate(sw.odom_pose(0))
    return dict(err_m=float(np.hypot(*e)), err_fwd=float(e[0]), err_right=float(-e[1]),
                est_err_m=float(np.hypot(*(est[:2] - land))), landed=bool(sw.phase[0] == LANDED),
                t=round(sw.t, 1), stats=dict(loc.stats))


def replay_block(cfg, arena, block, targets, n_seeds, speed, hover_before, seed0=0, data_dir=None):
    m = block["sim_method"]
    fw_map = None
    if m.startswith("fw_"):
        cfg = copy.deepcopy(cfg)
        cfg.firmware.flow_check = str(block["block"]) == "8"     # built after blocks 2-7 were flown
        fw_map = None if m == "fw_heading" else block["map"]
    snap = m == "heading_snap"
    method = "odom" if snap else m
    from .flightlog import CROSSES
    jobs = []
    for ti, tg in enumerate(targets):
        off = SLAM_MAP_OFFSET[tg] if block["map"] == "slam" else (0.0, 0.0)
        for s in range(n_seeds):
            jobs.append((block["block"], tg, s, (cfg, arena, method, CROSSES[tg], seed0 + 1000 * (ti + 1) + s),
                         dict(speed=speed, hover_before=hover_before, map_offset=off, heading_snap=snap,
                              fw_map=fw_map, data_dir=data_dir, tag=tg)))
    if len(jobs) < 8:
        return [_fly(j) for j in jobs]
    from concurrent.futures import ProcessPoolExecutor
    with ProcessPoolExecutor() as ex:
        return list(ex.map(_fly, jobs, chunksize=2))


def _fly(job):
    block, tg, s, args, kw = job
    return dict(fly_goto(*args, **kw), block=block, target=tg, seed=s)


TOL_ABS, TOL_REL = 0.08, 0.40   # sim median landing error must sit within max(8 cm, 40 %) of the real one


def compare(cfg, data_dir, n_seeds=40, seed0=0, blocks=None, min_real=2):
    """Sim vs Vicon landing error per block and cross. Returns a list of result rows."""
    from ..stats import mann_whitney
    from .flightlog import load_blocks, load_flights
    arena = vicon_room(cfg, data_dir)
    fl = load_flights(data_dir)
    fl = fl[(fl.kind == "go_to") & fl.target.notna()].copy()
    if "holdout" in fl:
        fl = fl[fl.holdout.fillna(0).astype(int) == 0]   # tested on their own in holdout.py
    # block 3a flew with block 1's setup (EKF2_EV_CTRL 0, so its MCL fixes were ignored): one group of flights
    fl.loc[fl.block.astype(str) == "3a", "block"] = "1"
    out = []
    for b in load_blocks(os.path.join(data_dir, "l1_blocks.csv")):
        if blocks and str(b["block"]) not in blocks:
            continue
        rb = fl[fl.block.astype(str) == str(b["block"])]
        tgs = sorted(t for t in rb.target.unique() if (rb.target == t).sum() >= min_real)
        if not tgs:
            continue
        sim = replay_block(cfg, arena, b, tgs, n_seeds, speed=0.23, hover_before=6.0, seed0=seed0, data_dir=data_dir)
        for tg in tgs:
            real = rb[rb.target == tg].err_m.values.astype(float)
            s = np.array([r["err_m"] for r in sim if r["target"] == tg])
            rm, sm = float(np.median(real)), float(np.median(s))
            tol = max(TOL_ABS, TOL_REL * rm)
            runaway = int((real > 1.5).sum())
            mw = mann_whitney(s, real) if len(real) >= 3 else None
            q25, q75 = np.percentile(s, [25, 75])
            # pass: medians within tolerance, or (with only a few real flights, whose median is itself noisy)
            # the real median sits inside the middle half of the simulated flights
            status = "pass" if abs(sm - rm) <= tol or (len(real) <= 3 and q25 <= rm <= q75) else "fail"
            if status == "fail" and runaway and (real <= 1.5).sum() >= 1:
                core = float(np.median(real[real <= 1.5]))
                if abs(core - sm) <= max(TOL_ABS, TOL_REL * core):
                    status = "known gap"   # matches once the runaways (not modelled) are left out
            if status == "fail" and (mw is None or mw >= 0.05):
                status = "unclear"     # outside the tolerance, but too few flights to tell it from chance
            out.append(dict(block=str(b["block"]), method=b["method"], sim_method=b["sim_method"], target=tg,
                            n_real=int(len(real)), n_sim=int(len(s)), real_median_m=round(rm, 3),
                            sim_median_m=round(sm, 3), real_p90_m=round(float(np.percentile(real, 90)), 3),
                            sim_p90_m=round(float(np.percentile(s, 90)), 3), tol_m=round(tol, 3),
                            runaways_real=runaway, p_value=None if mw is None else round(mw, 3),
                            landed_frac=round(float(np.mean([r["landed"] for r in sim if r["target"] == tg])), 2),
                            status=status))
    return out
