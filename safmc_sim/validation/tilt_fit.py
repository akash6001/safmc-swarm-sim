"""Fit the body-tilt model (config section `tilt`) from PX4 logs.

    python -m safmc_sim.validation.tilt_fit --ulog path/to/px4-logs [--ulog more/logs] \
        [--out validation/data/tilt_fit.json]

For every log with an airborne span (land detector says not landed, height 0.3-1.5 m) it compares, at 20 Hz:
  * the attitude (vehicle_attitude), turned into the horizontal acceleration its thrust makes:
    a_att = g * tan(tilt) along the lean direction;
  * the position controller's acceleration setpoint (vehicle_local_position_setpoint.acceleration).
The simulator tilts the ring by atan(a/g) of its own (lagged) PX4 acceleration, so what is fitted here is
  * noise_deg, noise_tau: rms and correlation time of a_att minus the setpoint (per axis, flight mean removed);
  * trim_sigma_deg: spread of each flight's mean body roll and pitch (a steady lean that changes per flight);
and, for checking the simulator, the tilt percentiles with and without that steady lean.
No pyulog needed (uses ulog_lite).
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import os

import numpy as np

from .ulog_lite import read_ulog

GRAV = 9.81
TOPICS = {"vehicle_attitude", "vehicle_local_position", "vehicle_local_position_setpoint", "vehicle_land_detected"}


def _body_z(w, x, y, z):
    """Body z axis (down) in NED from quaternion arrays."""
    return np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])


def flight_series(path, dt=0.05):
    """Airborne 20 Hz series of one log, or None. Keys: t, a_att (2,n), a_sp (2,n), v (2,n), roll, pitch, h."""
    L = read_ulog(path, topics=TOPICS)
    att, lp = L.topic("vehicle_attitude"), L.topic("vehicle_local_position")
    sp, ld = L.topic("vehicle_local_position_setpoint"), L.topic("vehicle_land_detected")
    if att is None or lp is None or sp is None or ld is None:
        return None
    ta = att["timestamp"] / 1e6
    t = np.arange(ta[0], ta[-1], dt)
    ldt = ld["timestamp"] / 1e6
    k = np.searchsorted(ldt, t, side="right") - 1
    landed = np.where(k >= 0, ld["landed"][np.clip(k, 0, None)], 1).astype(bool)
    tl = lp["timestamp"] / 1e6
    h = -np.interp(t, tl, lp["z"])
    m = (~landed) & (h > 0.3) & (h < 1.5)
    if m.sum() < int(10 / dt):
        return None
    q = np.stack([np.interp(t, ta, att[f"q[{i}]"]) for i in range(4)])
    q /= np.linalg.norm(q, axis=0)
    w, x, y, z = q
    Z = _body_z(w, x, y, z)
    a_att = GRAV * (-Z[:2]) / Z[2]
    ts = sp["timestamp"] / 1e6
    a_sp = np.stack([np.interp(t, ts, sp[f"acceleration[{i}]"]) for i in range(2)])
    v = np.stack([np.interp(t, tl, lp["vx"]), np.interp(t, tl, lp["vy"])])
    roll = np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    pitch = np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)))
    return {"t": t[m], "a_att": a_att[:, m], "a_sp": a_sp[:, m], "v": v[:, m], "roll": roll[m],
            "pitch": pitch[m], "h": h[m], "sys_uuid": str(L.info.get("sys_uuid", "")), "dt": dt}


def _tau_from_acf(r, dt, maxlag=60):
    r = r - r.mean()
    den = np.dot(r, r)
    for k in range(1, maxlag):
        if np.dot(r[:-k], r[k:]) / den < np.exp(-1):
            return k * dt
    return maxlag * dt


def fit(paths):
    rows, dyn, tot, resid_x, resid_y, taus = [], [], [], [], [], []
    for p in sorted(paths):
        s = flight_series(p)
        if s is None:
            continue
        a = s["a_att"]
        mu = a.mean(axis=1, keepdims=True)
        d_tilt = np.degrees(np.arctan(np.hypot(*(a - mu)) / GRAV))
        t_tilt = np.degrees(np.arctan(np.hypot(*a) / GRAV))
        r = a - s["a_sp"]
        r = r - r.mean(axis=1, keepdims=True)
        dyn.append(d_tilt)
        tot.append(t_tilt)
        resid_x.append(r[0])
        resid_y.append(r[1])
        taus.append(np.mean([_tau_from_acf(r[0], s["dt"]), _tau_from_acf(r[1], s["dt"])]))
        rows.append({"log": os.path.basename(p), "sys_uuid": s["sys_uuid"], "airborne_s": round(len(s["t"]) * s["dt"], 1),
                     "height_m": round(float(np.median(s["h"])), 3),
                     "speed_p95_mps": round(float(np.percentile(np.hypot(*s["v"]), 95)), 3),
                     "roll_mean_deg": round(float(s["roll"].mean()), 3), "pitch_mean_deg": round(float(s["pitch"].mean()), 3),
                     "tilt_p50_deg": round(float(np.percentile(t_tilt, 50)), 3),
                     "tilt_p90_deg": round(float(np.percentile(t_tilt, 90)), 3),
                     "tilt_p99_deg": round(float(np.percentile(t_tilt, 99)), 3),
                     "dyn_tilt_p90_deg": round(float(np.percentile(d_tilt, 90)), 3),
                     "resid_rms_deg": round(float(np.degrees(np.sqrt(np.mean(r ** 2)) / GRAV)), 3)})
    if not rows:
        raise SystemExit("no airborne flights found")
    dyn, tot = np.concatenate(dyn), np.concatenate(tot)
    rx, ry = np.concatenate(resid_x), np.concatenate(resid_y)
    roll_m = np.array([r["roll_mean_deg"] for r in rows])
    pitch_m = np.array([r["pitch_mean_deg"] for r in rows])
    out = {
        "n_flights": len(rows),
        "drones_sys_uuid": sorted({r["sys_uuid"] for r in rows}),
        "airborne_s": round(sum(r["airborne_s"] for r in rows), 1),
        "fitted": {
            "noise_deg": round(float(np.degrees(np.sqrt(0.5 * (rx.var() + ry.var())) / GRAV)), 3),
            "noise_tau": round(float(np.median(taus)), 3),
            "trim_sigma_deg": round(float(np.sqrt(0.5 * (roll_m.var() + pitch_m.var()))), 3),
        },
        "trim_mean_deg": {"roll": round(float(roll_m.mean()), 3), "pitch": round(float(pitch_m.mean()), 3)},
        "tilt_deg_percentiles": {"p50": round(float(np.percentile(tot, 50)), 3), "p90": round(float(np.percentile(tot, 90)), 3),
                                 "p99": round(float(np.percentile(tot, 99)), 3)},
        "dynamic_tilt_deg_percentiles": {"p50": round(float(np.percentile(dyn, 50)), 3), "p90": round(float(np.percentile(dyn, 90)), 3),
                                         "p99": round(float(np.percentile(dyn, 99)), 3)},
        "notes": "tilt = full attitude; dynamic = flight-mean lean removed. resid = attitude minus PX4 acceleration setpoint.",
    }
    return out, rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--ulog", action="append", required=True, help="folder with .ulg files (repeatable)")
    ap.add_argument("--out", default="validation/data/tilt_fit.json")
    a = ap.parse_args(argv)
    paths = [p for d in a.ulog for p in glob.glob(os.path.join(d, "**", "*.ulg"), recursive=True)]
    res, rows = fit(paths)
    os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
    with open(a.out, "w") as f:
        json.dump(res, f, indent=2)
    with open(os.path.splitext(a.out)[0] + "_flights.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(json.dumps(res, indent=2))


if __name__ == "__main__":
    main()
