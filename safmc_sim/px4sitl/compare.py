"""Run a SITL scenario's script on the sim's own controller (safmc_sim.dynamics.Swarm) for comparison.

Same start poses, same takeoff-then-events timeline, same targets. Link failures the sim does not
model (router off, ESP freeze, RC kill switch, RC loss) leave the sim drone flying its last
setpoint, which is what the fast mode assumes today.
"""
from __future__ import annotations

import math

import numpy as np

from .. import dynamics as D
from .runner import REC_HZ, Recorder, Scenario, outcomes, start_poses

NOT_MODELLED = {"router_off", "esp_freeze", "kill", "rc_loss"}


class _OpenArena:
    """An empty room: no walls, no poor-texture floor."""
    y_band = 1e9
    poor_floor = []

    def poor_floor_at(self, P):
        return np.zeros(len(P), bool)

    def ground_clearance(self, P):
        return np.full(len(P), 10.0)

    def wall_clearance(self, P):
        return np.full(len(P), 10.0)

    def in_field(self, P):
        return np.ones(len(P), bool)


class _Row:
    """Duck-typed stand-in so the SITL Recorder/outcomes code can read the sim's state."""


def run_sim(sc: Scenario, cfg, n=3, seed=0, battery_drain_s=None):
    rng = np.random.default_rng(seed)
    poses = start_poses(n)
    sw = D.Swarm(cfg, _OpenArena(), poses, rng)
    # same start, no hand-placement error (the SITL places drones exactly)
    sw.p = np.array([p[:2] for p in poses], float)
    sw.yaw = np.array([p[2] for p in poses], float)
    sw.dpsi[:] = 0.0
    drain = dict(battery_drain_s or {})
    for i, s in drain.items():
        if i < n:
            sw.endurance[i] = sw.energy[i] = s
    dt = float(cfg.sim.dt) if "sim" in cfg and "dt" in cfg.sim else 1 / 30
    rec = Recorder(None, n)
    for i in range(n):
        sw.command_takeoff(i)
    t_hover = None
    ev_queue = sorted(sc.events, key=lambda e: e.t)
    ev_done = []
    next_rec = 0.0
    while True:
        sw.step(dt)
        t = sw.t
        if t >= next_rec:
            next_rec += 1.0 / REC_HZ
            for i in range(n):
                rec.rows.append(_sim_row(sw, i, t))
        if t_hover is None:
            if np.all(sw.phase == D.AIR):
                t_hover = t + 2.0
            continue
        tr = t - t_hover
        while ev_queue and tr >= ev_queue[0].t:
            e = ev_queue.pop(0)
            ids = list(range(n)) if e.drones is None else [i for i in e.drones if i < n]
            for i in ids:
                if e.action == "goto":
                    rel = e.args.get("rel", (0, 0))
                    c, s = math.cos(poses[i][2]), math.sin(poses[i][2])
                    tgt = np.array(poses[i][:2]) + np.array([c * rel[1] + s * rel[0], s * rel[1] - c * rel[0]])
                    sw.set_setpoint_L(i, tgt)
                elif e.action == "flow_loss":
                    sw.dropout_until[i] = t + float(e.args.get("dur", 3.0))
                elif e.action == "land":
                    sw.command_land(i, "commanded")
                if e.action in NOT_MODELLED:
                    rec.event(t, i, "sim", f"{e.action}: not modelled, keeps flying its last setpoint")
            ev_done.append(dict(t=round(t, 3), t_rel=e.t, action=e.action, drones=ids))
        if tr >= sc.duration:
            break
    for i in range(n):
        if sw.land_reason[i]:
            rec.event(t, i, "sim", f"landed: {sw.land_reason[i]}")
    res = dict(scenario=sc.name, n=n, t_hover=round(t_hover, 3), outcome=outcomes(rec, ev_done, n, t_hover),
               land_reasons=list(sw.land_reason))
    for o in res["outcome"]:
        o["px4_msgs"] = [e["text"] for e in rec.events if e["drone"] == o["drone"]]
    return res, rec


def _sim_row(sw, i, t):
    air = sw.phase[i] in (D.TAKEOFF, D.AIR, D.LANDING)
    return dict(t=round(t, 3), drone=i, x=round(float(sw.p[i, 0]), 4), y=round(float(sw.p[i, 1]), 4),
                h=round(float(sw.z[i]), 4), yaw_deg=round(math.degrees(sw.yaw[i]), 2),
                vx=round(float(sw.v[i, 0]), 3), vy=round(float(sw.v[i, 1]), 3), vz=0.0,
                est_x=round(float(sw.pL[i, 0]), 4), est_y=round(float(sw.pL[i, 1]), 4), est_h=round(float(sw.z[i]), 4),
                thrust=1.0 if air else 0.0, armed=int(air), mode=D.PHASE_NAMES[sw.phase[i]],
                flow_ok=int(sw.flow_ok[i]), esp="", tilt_deg=0.0)


def battery_drain_for(sc: Scenario):
    """Per-drone hover seconds for the sim, matched to PX4's SIM_BAT_DRAIN."""
    out = {}
    for i, p in sc.px4_params_per.items():
        if "SIM_BAT_DRAIN" in p:
            out[int(i)] = float(p["SIM_BAT_DRAIN"])
    return out
