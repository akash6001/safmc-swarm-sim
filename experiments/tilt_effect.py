"""How much body tilt changes what the ToF ring sees.

    python experiments/tilt_effect.py [--n 20] [--out validation/reports/tilt_lab.json]

Flies the lab rectangle (calibrate.fly_rectangle: 4 x 2.5 m at 0.3 m/s, 0.5 m height, NanoSLAM) with
  level  : tilt.enabled = false (the old model)
  tilt   : the fitted model (acceleration tilt + residual noise + per-flight steady lean)
  no_trim: the same without the steady lean (in case that lean is IMU calibration bias, not real)
and reports the tilt the drone shows (to compare with the PX4 logs), how many ToF columns return the floor,
ICP acceptance and the NanoSLAM landing error. Every variant uses the same seeds; tilt has its own random
stream, so the rest of each flight is the same draw.
"""
from __future__ import annotations

import argparse
import copy
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from safmc_sim import calibrate  # noqa: E402
from safmc_sim import sensors as S  # noqa: E402
from safmc_sim.config import make_config  # noqa: E402
from safmc_sim.dynamics import AIR, Swarm  # noqa: E402

VARIANTS = {
    "level": {"tilt.enabled": False},
    "tilt": {},
    "no_trim": {"tilt.trim_sigma_deg": 0.0},
}


class _Probe:
    """Collects tilt of airborne drones each physics step and floor returns of each scan."""

    def __init__(self):
        self.tilt, self.dyn, self.floor_cols, self.cols, self.valid = [], [], 0, 0, 0
        self._step, self._scan = Swarm.step, S.ToFRing.scan

    def __enter__(self):
        probe = self

        def step(sw, dt):
            probe._step(sw, dt)
            a = sw.phase == AIR
            if a.any():
                idx = np.nonzero(a)[0]
                probe.tilt.append(sw.tilt_deg(idx))
                dyn = sw.acc[idx] / 9.81 + (np.tan(sw.tilt_noise[idx]) if sw.tilt_on else 0.0)
                probe.dyn.append(np.degrees(np.arctan(np.linalg.norm(dyn, axis=1))))

        def scan(ring, arena, swarm, idx, rng):
            out = probe._scan(ring, arena, swarm, idx, rng)
            if out is not None:
                ok = np.isfinite(out["med"]) & (out["med"] <= ring.cfg.tof.slam_cutoff)
                probe.cols += out["med"].size
                probe.valid += int(ok.sum())
                probe.floor_cols += int((ok & (out["floor_rows"] >= 2)).sum())
            return out

        Swarm.step, S.ToFRing.scan = step, scan
        return self

    def __exit__(self, *a):
        Swarm.step, S.ToFRing.scan = self._step, self._scan


def run(n=20, files=None):
    res = {}
    for name, sets in VARIANTS.items():
        cfg = make_config(files or None)
        for k, v in sets.items():
            sec, key = k.split(".")
            cfg[sec][key] = v
        with _Probe() as p:
            summ, rows = calibrate.run_calibration(copy.deepcopy(cfg), n=n, verbose=False)
        t, d = np.concatenate(p.tilt), np.concatenate(p.dyn)
        res[name] = {
            "tilt_deg_p50_p90_p99": [round(float(x), 2) for x in np.percentile(t, [50, 90, 99])],
            "dynamic_tilt_deg_p50_p90_p99": [round(float(x), 2) for x in np.percentile(d, [50, 90, 99])],
            "valid_columns_pct": round(100 * p.valid / max(p.cols, 1), 2),
            "floor_columns_pct": round(100 * p.floor_cols / max(p.cols, 1), 3),
            "seq_icp_accept": round(summ["seq_accept"], 3),
            "loop_accept": round(summ["loop_accept"], 3),
            "nanoslam_median_cm": round(summ["nanoslam_median_cm"], 2),
            "nanoslam_p90_cm": round(summ["nanoslam_p10_p90_cm"][1], 2),
            "px4_median_cm": round(summ["px4_median_cm"], 2),
        }
        print(name, json.dumps(res[name]))
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=20)
    ap.add_argument("--config", action="append", default=[], help="config file(s), e.g. configs/fitted/l1.yaml")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    r = run(a.n, a.config)
    if a.out:
        with open(a.out, "w") as f:
            json.dump(r, f, indent=2)
