"""What all 8 zone rows of the simulated ToF ring return, to compare with recorded 8x8 frames.

    python -m safmc_sim.validation.tof_rows [--n 6] [--set tilt.floor_detect=grazing] [--json out.json]

The missions only use rows 2-5, but the team's --record-tof captures (drone 8, ~0.49 m) hold all 64
zones, so this flies laps of a 4 x 5 m rectangle in the measured Vicon room
(validation/data/viconroom.json) at 0.3 m/s and 0.49 m with every row switched on, and reports the
same figures as the flight analysis:

  * zone_invalid      share of all 64 zones with no valid return (flight 8x8: 59.8 %)
  * col_none_any      share of columns with no return in any of the 8 rows (flight: 38.0 %)
  * col_none_mid      share of columns with no return in either middle row, rows 3-4 (flight: 49.5 %)
  * bottom_valid      valid share of the bottom row (row 7), all frames
  * bottom_valid_down valid share of the bottom row when that sensor is tipped >= 3.5 deg toward the
                      floor (flight: 12.8 %, against 34 % overall)
  * bottom_floor      share of bottom-row returns that are the floor (flight: none seen in 250k frames)
  * slam_none         share of firmware columns (median of rows 2-5) with nothing inside 2.5 m (flight: the
                      onboard localisation logs, data/flight_summary/per_flight.csv tof_column_noreturn_pct,
                      median 71 % over 80 flights in several rooms, 62-83 % by day and target)

The flight figures come from several rooms and this room is one of them, so compare patterns (which rows
return, and whether any return the floor) more than absolute shares.

Row r of 8 points at 22.5 - 5.625 (r + 0.5) deg, so the bottom row's centre is 19.7 deg below level and
meets the floor 1.45 m out at this height (zone 1.25-1.71 m); row 5, the lowest one the missions use,
is 8.4 deg down (floor 3.5 m out, ~2.7 m with 2 deg of tilt).
"""
from __future__ import annotations

import argparse
import copy
import json
import math
import os
import warnings

import numpy as np

from ..arena import Arena, Wall, _zones
from ..config import make_config, parse_value, set_dotted
from ..dynamics import AIR, Swarm
from ..sensors import ToFRing

ROOT = os.path.join(os.path.dirname(__file__), "..", "..")
FLIGHT = {"zone_invalid": 0.598, "col_none_any": 0.380, "col_none_mid": 0.495,
          "bottom_valid": 0.34, "bottom_valid_down": 0.128, "bottom_floor": 0.0,
          "slam_none": 0.71}
SHIFT = np.array([2.0, 2.5])        # arena coordinates must be positive


def vicon_room(cfg):
    with open(os.path.join(ROOT, "validation", "data", "viconroom.json")) as f:
        room = json.load(f)
    walls = [Wall(*(np.array(s["p0"]) + SHIFT), *(np.array(s["p1"]) + SHIFT), 0.05) for s in room["segments"]]
    a = Arena(W=10.0, H=12.0, y_band=0.0, y_unknown=99, x_known=99, door=(0, 0), walls=walls, nets=[],
              pillars=np.zeros((0, 4)), targets=[], zones=_zones(), prior_walls=walls,
              marker=dict(cfg.arena.marker), pillar_base_h=0.15, wall_h=2.0)
    sb = room["start_box_1p5m"]
    return a.finalize(), np.array([sb["x"], sb["y"]]) + SHIFT


def fly(cfg, seed, laps=2, speed=0.3, hold=3.0, alt=0.49):
    """Laps of a rectangle from the start box; yields (swarm, scan) every ToF frame while airborne."""
    cfg = copy.deepcopy(cfg)
    cfg.tof.rows_used = list(range(8))
    cfg.drone.flight_alt = alt
    cfg.seed = seed
    arena, s0 = vicon_room(cfg)
    rng = np.random.default_rng(seed + 777)
    yaw = rng.choice([0.0, math.pi / 2, math.pi, -math.pi / 2]) + rng.normal(0, 0.1)
    sw = Swarm(cfg, arena, np.array([[s0[0], s0[1], yaw]]), rng)
    ring = ToFRing(cfg)
    corners = [s0 + [4.0, 0.0], s0 + [4.0, 5.0], s0 + [0.0, 5.0], s0.copy()] * laps
    dt, tof_dt = cfg.sim.dt, 1 / cfg.sim.tof_hz
    sw.command_takeoff(0)
    t, next_tof, k, hold_until, sp, home = 0.0, 0.0, 0, None, None, None
    while t < 400 and k <= len(corners):
        if sw.phase[0] == AIR:
            if sp is None:                                   # corners are flown in the PX4 frame
                sp, hold_until = sw.pL[0, :2].copy(), t + hold
                home = sp.copy()
            if t >= hold_until:
                if k == len(corners):
                    break
                v = home + (corners[k] - s0) - sp
                d = float(np.linalg.norm(v))
                if d < 1e-3:
                    k += 1
                    hold_until = t + hold
                else:
                    sp = sp + v / d * min(d, speed * dt)
            sw.set_setpoint_L(0, sp, yaw, speed + 0.1)
        sw.step(dt)
        t = sw.t
        if t >= next_tof:
            next_tof += tof_dt
            if sw.phase[0] == AIR and abs(sw.z[0] - alt) < 0.05:
                yield sw, ring, ring.scan(arena, sw, np.array([0]), rng)


def measure(cfg, n=6):
    z_inv = z_all = c_any = c_mid = c_all = 0
    b_val = b_all = bd_val = bd_all = b_floor = 0
    row_val = np.zeros(8)
    s_none = 0
    tilts = []
    for seed in range(n):
        for sw, ring, sc in fly(cfg, seed):
            rows = sc["rows"][0]                                  # (64 columns, 8 rows)
            ok = np.isfinite(rows) & (rows >= 0.1)
            z_inv += int((~ok).sum())
            z_all += ok.size
            c_any += int((~ok.any(axis=1)).sum())
            c_mid += int((~ok[:, 3:5].any(axis=1)).sum())
            c_all += ok.shape[0]
            row_val += ok.sum(axis=0)
            mid = np.where(ok[:, 2:6], rows[:, 2:6], np.nan)
            with warnings.catch_warnings():
                warnings.simplefilter("ignore", RuntimeWarning)      # all-NaN columns
                med = np.nanmedian(mid, axis=1)
            s_none += int((~(med <= cfg.tof.slam_cutoff)).sum())
            bot = ok[:, 7]
            b_val += int(bot.sum())
            b_all += bot.size
            b_floor += int((sc["kind"][0, :, 7] >= 3).sum())
            # how far each sensor's axis is tipped toward the floor
            lean = sw.lean(np.array([0]))[0]
            th = math.atan(float(np.linalg.norm(lean)))
            phi = math.atan2(lean[1], lean[0])
            ang = sw.yaw[0] + ring.beam_ang
            down = np.degrees(np.arcsin(np.sin(th) * np.cos(ang - phi)))
            tilts.append(math.degrees(th))
            m = down >= 3.5
            bd_val += int(bot[m].sum())
            bd_all += int(m.sum())
    t = np.array(tilts)
    return {"frames": len(t), "tilt_p50_p90_p99": [round(float(np.percentile(t, q)), 2) for q in (50, 90, 99)],
            "zone_invalid": z_inv / z_all, "col_none_any": c_any / c_all, "col_none_mid": c_mid / c_all,
            "bottom_valid": b_val / b_all, "bottom_valid_down": bd_val / max(bd_all, 1),
            "bottom_down_columns": bd_all, "row_valid": [round(float(v), 3) for v in row_val / max(c_all, 1)], "bottom_floor": b_floor / max(b_val, 1),
            "slam_none": s_none / max(c_all, 1)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--n", type=int, default=6)
    ap.add_argument("--config", action="append")
    ap.add_argument("--set", action="append", default=[])
    ap.add_argument("--json")
    a = ap.parse_args(argv)
    cfg = make_config(a.config, sets=a.set)
    res = measure(cfg, a.n)
    print(f"frames {res['frames']}, tilt p50/p90/p99 {res['tilt_p50_p90_p99']} deg")
    for k, v in FLIGHT.items():
        extra = f" ({res['bottom_down_columns']} columns)" if k == "bottom_valid_down" else ""
        print(f"  {k:18s} sim {100 * res[k]:5.1f} %   flight {100 * v:5.1f} %{extra}")
    print("  valid share by row 0-7:", " ".join(f"{100 * v:.0f}" for v in res["row_valid"]))
    if a.json:
        with open(a.json, "w") as f:
            json.dump(res, f, indent=1)
    return res


if __name__ == "__main__":
    main()
