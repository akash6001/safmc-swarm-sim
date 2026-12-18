"""Record everything useful from one simulated run into a folder.

A recorder is attached to a Simulation before ``run()``.  The sim calls the
hooks below; the comms Network calls ``packet``.  ``write(folder)`` saves:

  summary.json      the results dict of the run (same keys as ``run_one``)
  config.json       the fully resolved config used for this seed
  arena.json        walls, prior map, zones, targets, start box (for analysis)
  events.jsonl      one JSON object per sim event (detect, landed, report, crash ...)
  trajectory.npz    per-drone time series at ``traj_hz``:
                      t (T,), p (T,N,2) true xy, z (T,N), yaw (T,N),
                      est (T,N,3) estimated x,y,yaw, phase (T,N), mode (T,N),
                      state (T,N) strategy state code, battery (T,N)
                    plus phase_names, mode_names, state_names, roles
  tof.npz           ToF scans at ``tof_hz``: t (K,), drone (K,), true_pose (K,3),
                    est_pose (K,3), med (K,64) firmware-median range in metres
                    (nan = no target), beam_ang (64,) body-frame beam angles,
                    beam_origin (64,2) body-frame beam origins
  packets.csv.gz    one row per radio transmission or queue drop:
                      t, src, kind, size_b, n_rx, n_ok, event
                    event is "tx" (n_ok of n_rx receivers got it) or "queue_drop"
  loc_err.csv       t, drone, err_m (1 Hz, airborne drones)
  replay.html       the existing self-contained HTML replay

Levels: "full" (everything), "light" (no ToF scans), "summary" (summary,
config, events only).
"""
from __future__ import annotations

import csv
import gzip
import json
import os

import numpy as np

from .agent import MODE_CODES
from .dynamics import PHASE_NAMES

LEVELS = ("summary", "light", "full")


def _jsonable(x):
    if isinstance(x, dict):
        return {str(k): _jsonable(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_jsonable(v) for v in x]
    if isinstance(x, np.ndarray):
        return x.tolist()
    if isinstance(x, (np.integer,)):
        return int(x)
    if isinstance(x, (np.floating,)):
        return float(x)
    if isinstance(x, (np.bool_,)):
        return bool(x)
    return x


class Recorder:
    def __init__(self, level="full", traj_hz=5.0, tof_hz=5.0):
        if level not in LEVELS:
            raise ValueError(f"record level must be one of {LEVELS}")
        self.level = level
        self.traj_dt = 1.0 / traj_hz
        self.tof_dt = 1.0 / tof_hz
        self._next_traj = 0.0
        self._next_tof = 0.0
        self.traj = {k: [] for k in ("t", "p", "z", "yaw", "est", "phase", "mode", "state", "battery")}
        self.state_names = {}
        self.tof_rows = {k: [] for k in ("t", "drone", "true_pose", "est_pose", "med")}
        self.packets = []
        self.sim = None

    # ------------------------------------------------------------------ hooks
    def attach(self, sim):
        self.sim = sim
        sim.recorder = self
        if self.level != "summary":
            sim.net.recorder = self

    def want_tof(self, t):
        if self.level != "full" or t < self._next_tof:
            return False
        self._next_tof = t + self.tof_dt
        return True

    def tof(self, t, idx, med):
        sw = self.sim.swarm
        for k, i in enumerate(idx):
            ag = self.sim.agents[i]
            self.tof_rows["t"].append(t)
            self.tof_rows["drone"].append(int(i))
            self.tof_rows["true_pose"].append((sw.p[i][0], sw.p[i][1], sw.yaw[i]))
            self.tof_rows["est_pose"].append(tuple(ag.est[:3]))
            self.tof_rows["med"].append(np.asarray(med[k], np.float32))

    def step(self, t):
        if self.level == "summary" or t < self._next_traj:
            return
        self._next_traj = t + self.traj_dt
        sim = self.sim
        sw = sim.swarm
        tr = self.traj
        tr["t"].append(t)
        tr["p"].append(sw.p[:, :2].astype(np.float32).copy())
        tr["z"].append(sw.z.astype(np.float32).copy())
        tr["yaw"].append(sw.yaw.astype(np.float32).copy())
        tr["est"].append(np.array([a.est[:3] for a in sim.agents], np.float32))
        tr["phase"].append(sw.phase.astype(np.int8).copy())
        tr["mode"].append(np.array([MODE_CODES.get(a.mode, -1) for a in sim.agents], np.int8))
        st = []
        for a in sim.agents:
            name = str(getattr(a.api, "state", "")) if getattr(a, "api", None) is not None else ""
            st.append(self.state_names.setdefault(name, len(self.state_names)))
        tr["state"].append(np.array(st, np.int16))
        tr["battery"].append(sw.battery_frac().astype(np.float32))

    def packet(self, t, src, kind, size, n_rx, n_ok, event="tx"):
        self.packets.append((round(float(t), 4), int(src), str(kind), int(size), int(n_rx), int(n_ok), event))

    # ------------------------------------------------------------------ output
    def write(self, folder, results, cfg_dict=None, html=True):
        os.makedirs(folder, exist_ok=True)
        sim = self.sim
        with open(os.path.join(folder, "summary.json"), "w") as f:
            json.dump(_jsonable(results), f, indent=1, sort_keys=True)
        if cfg_dict is not None:
            with open(os.path.join(folder, "config.json"), "w") as f:
                json.dump(_jsonable(cfg_dict), f, indent=1, sort_keys=True)
        with open(os.path.join(folder, "events.jsonl"), "w") as f:
            for (t, kind, i, data) in sim.events:
                f.write(json.dumps({"t": t, "kind": kind, "drone": i, "data": _jsonable(data)}) + "\n")
            for (t, i, reason, pos, ph) in sim.swarm.crash_log:
                f.write(json.dumps({"t": round(float(t), 2), "kind": "crash", "drone": int(i),
                                    "data": {"reason": reason, "pos": _jsonable(pos), "phase": _jsonable(ph)}}) + "\n")
        self._write_arena(folder)
        if self.level == "summary":
            return
        if self.traj["t"]:
            tr = {k: np.stack(v) if k != "t" else np.asarray(v) for k, v in self.traj.items()}
            names = sorted(self.state_names, key=self.state_names.get)
            np.savez_compressed(os.path.join(folder, "trajectory.npz"), **tr,
                                phase_names=np.array(PHASE_NAMES),
                                mode_names=np.array(sorted(MODE_CODES, key=MODE_CODES.get)),
                                state_names=np.array(names), roles=np.array(sim.roles))
        with gzip.open(os.path.join(folder, "packets.csv.gz"), "wt", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "src", "kind", "size_b", "n_rx", "n_ok", "event"])
            w.writerows(self.packets)
        with open(os.path.join(folder, "loc_err.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "drone", "err_m"])
            w.writerows((round(t, 2), i, round(e, 4)) for (t, i, e) in sim.loc_err)
        if self.level == "full" and self.tof_rows["t"]:
            r = self.tof_rows
            np.savez_compressed(os.path.join(folder, "tof.npz"),
                                t=np.asarray(r["t"], np.float32), drone=np.asarray(r["drone"], np.int16),
                                true_pose=np.asarray(r["true_pose"], np.float32),
                                est_pose=np.asarray(r["est_pose"], np.float32),
                                med=np.stack(r["med"]).astype(np.float32),
                                beam_ang=sim.tof.beam_ang.astype(np.float32),
                                beam_origin=sim.tof.origin_off.astype(np.float32))
        if html and sim.frames:
            from .replay import write_html
            write_html(sim, results, os.path.join(folder, "replay.html"),
                       title=f"{sim.cfg.strategy.name} seed {sim.cfg.seed}")

    def _write_arena(self, folder):
        a = self.sim.arena
        w = lambda ws: [[round(x.x0, 3), round(x.y0, 3), round(x.x1, 3), round(x.y1, 3), round(x.t, 3), x.kind] for x in ws]
        d = {"W": a.W, "H": a.H, "y_band": a.y_band, "y_unknown": a.y_unknown, "x_known": a.x_known,
             "door": _jsonable(a.door), "walls": w(a.walls), "prior_walls": w(a.prior_walls),
             "pillars": _jsonable(np.round(a.pillars, 3)), "zones": _jsonable(a.zones),
             "targets": [{"id": t.id, "type": t.type, "x": round(t.x, 3), "y": round(t.y, 3)} for t in a.targets],
             "roles": list(self.sim.roles)}
        with open(os.path.join(folder, "arena.json"), "w") as f:
            json.dump(d, f, indent=1)

