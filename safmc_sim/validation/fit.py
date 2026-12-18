"""Fit the simulator's drone error models from the L-1 flights.

Every fitted number is a per-drone *distribution*: each simulated drone draws its own
value at spawn (dynamics.Swarm does this already for flow scale, gyro bias and hand
placement). The flights so far come from one flight controller, so they show how one
drone varies from flight to flight, not how drones differ from each other. To avoid
fitting the fleet to one airframe, every spread is widened by a fleet factor (default
sqrt(2): between-drone spread assumed equal to within-drone spread) and the parameter is
flagged `single_drone` until logs from more boards are added.

Hold-out: parameters are fitted on block 1 and checked on block 3a (both flow only), and
the fitted model is checked on the other day where that day has comparable flights.
"""
from __future__ import annotations

import json
import math
import os

import numpy as np

from .flightlog import load_flights, load_tracks

FLEET_FACTOR = math.sqrt(2.0)


def _final_hover(a):
    """Median (fwd, right) over the last ~2 s of the final hover, before descent starts.
    Taken before touchdown because the flow estimate drifts once the drone is near the floor."""
    if a is None or len(a) < 20:
        return None
    air = np.where(np.abs(a[:, 3]) > 0.25)[0]
    if len(air) < 20:
        return None
    e = air[-1]
    seg = a[max(e - 15, 0):e - 3]
    return float(np.median(seg[:, 1])), float(np.median(seg[:, 2]))


def _per_flight(f, tracks=None):
    """Per go-to flight: flow scale error, heading error and estimate error at the final hover
    (PX4 estimate vs Vicon), from the 5 Hz tracks. Falls back to the touchdown values."""
    f = f[(f.kind == "go_to")].copy()
    tf, tr = f.fwd.values.astype(float).copy(), f.right.values.astype(float).copy()
    ef, er = f.ekf_fwd.values.astype(float).copy(), f.ekf_right.values.astype(float).copy()
    src = np.array(["touchdown"] * len(f), dtype=object)
    if tracks is not None:
        for i, k in enumerate(f.flight_id.values):
            v, p = _final_hover(tracks.get(f"vicon_{int(k)}")), _final_hover(tracks.get(f"px4_{int(k)}"))
            if v and p:
                (tf[i], tr[i]), (ef[i], er[i]), src[i] = v, p, "final_hover"
    l2 = tf ** 2 + tr ** 2
    f["scale_err"] = (ef * tf + er * tr) / l2 - 1
    f["heading_err_deg"] = np.degrees(np.arctan2(tf * er - tr * ef, tf * ef + tr * er))
    f["est_err_m"] = np.hypot(ef - tf, er - tr)
    f["fit_point"] = src
    return f


def _motion(tracks, k):
    """cruise speed, hover before moving, hover after arriving (s) from the 5 Hz Vicon track."""
    a = tracks.get(f"vicon_{k}")
    if a is None or len(a) < 20:
        return None
    t, x, y, z = a[:, 0], a[:, 1], a[:, 2], a[:, 3]
    # 1 s central differences on 5 Hz data keep Vicon jitter out of the speed
    sp = np.full(len(t), np.nan)
    sp[5:-5] = np.hypot(x[10:] - x[:-10], y[10:] - y[:-10]) / (t[10:] - t[:-10])
    air = z > 0.25
    mv = (sp > 0.08) & air
    if mv.sum() < 5:
        return None
    tm = t[mv]
    t_air = t[air]
    return dict(speed=float(np.nanmedian(sp[mv])), hover_before=float(tm[0] - t_air[0]),
                hover_after=float(t_air[-1] - tm[-1]), move_s=float(tm[-1] - tm[0]))


def _desc(v):
    v = np.asarray(v, float)
    v = v[np.isfinite(v)]
    if not len(v):
        return dict(n=0)
    return dict(n=int(len(v)), mean=round(float(v.mean()), 4), sd=round(float(v.std(ddof=1)) if len(v) > 1 else 0.0, 4),
                median=round(float(np.median(v)), 4), p10=round(float(np.percentile(v, 10)), 4),
                p90=round(float(np.percentile(v, 90)), 4))


def _holdout(train, test, name):
    """Is the test mean inside the train mean's 95 % prediction band for a new sample mean?"""
    a, b = np.asarray(train, float), np.asarray(test, float)
    a, b = a[np.isfinite(a)], b[np.isfinite(b)]
    if len(a) < 3 or len(b) < 2:
        return dict(param=name, status="not enough flights", n_train=len(a), n_test=len(b))
    se = math.sqrt(a.var(ddof=1) / len(a) + a.var(ddof=1) / len(b))
    z = (b.mean() - a.mean()) / max(se, 1e-9)
    return dict(param=name, n_train=len(a), n_test=len(b), train_mean=round(float(a.mean()), 4),
                test_mean=round(float(b.mean()), 4), z=round(float(z), 2),
                status="holds" if abs(z) < 2 else "shifts")


def fit(data_dir, fleet_factor=FLEET_FACTOR):
    tracks = load_tracks(data_dir)
    f = _per_flight(load_flights(data_dir), tracks)
    fcs = sorted(x for x in f.fc.dropna().unique() if x)
    n_fc = len(fcs)
    single = n_fc < 2
    out = dict(source="validation/data (L-1 Vicon room, 17-18 Dec 2026)", flight_controllers=fcs,
               n_flight_controllers=n_fc, fleet_factor=round(fleet_factor, 3) if single else 1.0, params={},
               holdout=[], notes=[])
    ff = fleet_factor if single else 1.0
    flow = f[(f.method == "flow_only") & (f.flow_scale == 0.90) & f.log.notna()]
    b1, b3a = flow[flow.block.astype(str) == "1"], flow[flow.block.astype(str) == "3a"]
    # --- optical-flow distance scale (sim: measured = (1 + scale) * true)
    s = _desc(flow.scale_err)
    out["params"]["odom.scale_mean"] = dict(value=s["mean"], from_flights=s["n"], single_drone=single,
                                            how="mean along-track (PX4 estimate / Vicon) - 1 at the final hover, flow-only blocks, SENS_FLOW_SCALE 0.90")
    out["params"]["odom.scale_sigma"] = dict(value=round(s["sd"] * ff, 4), raw=s["sd"], from_flights=s["n"], single_drone=single,
                                             how="sd of the same, times the fleet factor")
    out["holdout"].append(_holdout(b1.scale_err, b3a.scale_err, "odom.scale_mean"))
    # --- heading error at the final hover (hand placement + EKF yaw at takeoff + gyro drift)
    h = _desc(flow.heading_err_deg)
    # hand placement: spread of the Vicon yaw at rest before takeoff; ~180 deg flips are marker swaps
    y0 = f.start_yaw_deg.dropna().values
    y0 = ((y0 - np.median(y0)) + 180) % 360 - 180
    y0 = y0[np.abs(y0) < 30]
    plc = float(np.std(y0, ddof=1)) if len(y0) > 2 else float("nan")
    air_s = float(np.median(flow.air_s)) if len(flow) else 35.0
    hsd, hbias = h.get("sd", float("nan")), h.get("mean", 0.0)
    resid = math.sqrt(max(hsd ** 2 - plc ** 2, 0.0))
    # The heading error's spread is no bigger than the hand-placement spread, so it is all placement;
    # the steady bias (tape, marker axis or habit when placing) is kept as part of the placement error,
    # since the same habit can happen at the competition. Fleet widening applies to the spread only.
    plc_fleet = math.sqrt(hbias ** 2 + (max(hsd, plc) * ff) ** 2)
    out["params"]["drone.placement_yaw_sigma_deg"] = dict(
        value=round(plc_fleet, 3), raw=round(math.sqrt(hbias ** 2 + max(hsd, plc) ** 2), 3), from_flights=h["n"],
        single_drone=single, how="rms heading error at the final hover (bias + spread); spread matches the "
                                  f"Vicon yaw-at-rest spread of {plc:.1f} deg from {len(y0)} takeoffs")
    if resid / max(air_s, 1.0) < 0.03:
        out["notes"].append(f"Heading drift is not measurable in these {air_s:.0f} s flights (spread left after "
                            f"placement: {resid:.1f} deg). odom.gyro_bias_sigma_dps keeps its prior value.")
    else:
        out["params"]["odom.gyro_bias_sigma_dps"] = dict(value=round(resid / air_s * ff, 4), raw=round(resid / air_s, 4),
                                                         from_flights=h["n"], single_drone=single,
                                                         how="heading spread not explained by placement / flight time")
    out["params"]["_heading_err_deg"] = dict(value=h, context_only=True,
                                             how="PX4 heading vs Vicon direction flown at the final hover, flow-only blocks")
    if abs(hbias) > 2 * hsd / math.sqrt(max(h.get("n", 1), 1)):
        out["notes"].append(f"Heading error has a steady bias of {hbias:+.1f} deg. It may be the start box tape, the "
                            "Vicon object axis, or how the drone is placed; it is kept inside the placement error.")
    # per-axis flow scale: forward (T1) vs sideways (T2)
    fw, sd_ = flow[flow.target == "T1"].scale_err, flow[flow.target == "T2"].scale_err
    if len(fw) >= 3 and len(sd_) >= 3:
        out["params"]["_flow_scale_by_axis"] = dict(value=dict(forward=_desc(fw), sideways=_desc(sd_)), context_only=True,
                                                    how="scale error on T1 (straight ahead) vs T2 (straight right)")
        if abs(fw.mean() - sd_.mean()) > 2 * math.sqrt(fw.var() / len(fw) + sd_.var() / len(sd_)):
            out["notes"].append(f"Flow scale differs by axis: forward {fw.mean():+.3f}, sideways {sd_.mean():+.3f}. "
                                "The sim uses one scale for both axes, so it averages them.")
    out["holdout"].append(_holdout(b1.heading_err_deg, b3a.heading_err_deg, "heading_err_deg"))
    # --- motion profile of the test flights (for the replay, not the competition)
    mo = [(_motion(tracks, int(k)), r) for k, r in zip(f.flight_id, f.itertuples())]
    mo = [(m, r) for m, r in mo if m]
    for key in ("speed", "hover_before", "hover_after"):
        d = _desc([m[key] for m, _ in mo])
        out["params"][f"_flight.{key}"] = dict(value=d, context_only=True, from_flights=d.get("n", 0),
                                              how="5 Hz Vicon track, 1 s differences; profile of the L-1 test flights")
    out["holdout"].append(_holdout([m["speed"] for m, r in mo if r.day == "2026-12-17"],
                                   [m["speed"] for m, r in mo if r.day == "2026-12-18"], "flight.speed (17 Dec -> 18 Dec)"))
    # --- landing touchdown scatter: Vicon landing vs where PX4 thought it landed, after removing the
    #     flight-long drift, is not separable with one estimate per flight; report est error instead
    out["params"]["_est_err_flow_only_m"] = dict(value=_desc(flow.est_err_m), context_only=True,
                                                 how="|PX4 estimate - Vicon| at the final hover, flow-only blocks")
    # downward range sensor
    import pandas as pd
    lp = os.path.join(data_dir, "l1_logs.csv")
    if os.path.exists(lp):
        lg = pd.read_csv(lp)
        out["params"]["_range_hf_sd_m"] = dict(value=_desc(lg.range_hf_sd.clip(upper=0.2)), context_only=True,
                                               how="downward rangefinder sample-to-sample noise at hover")
        out["params"]["_flow_innovation_m_s"] = dict(value=_desc(lg.flow_inn_med), context_only=True,
                                                     how="median |optical-flow innovation| per flight (EKF2)")
    return out


def overrides(fitres):
    """Config overrides (dotted keys) for the sim: only real model parameters."""
    return {k: v["value"] for k, v in fitres["params"].items() if not k.startswith("_") and v.get("value") is not None
            and np.isfinite(v["value"])}


def write(fitres, path_json, path_yaml=None):
    os.makedirs(os.path.dirname(path_json) or ".", exist_ok=True)
    json.dump(fitres, open(path_json, "w"), indent=1, default=float)
    if path_yaml:
        ov = overrides(fitres)
        lines = ["# Drone error models fitted from the L-1 Vicon flights (python -m safmc_sim validate --refit).",
                 f"# Flight controllers in the data: {', '.join(fitres['flight_controllers']) or 'none'}."
                 + (" Spreads are widened for the fleet; see validation report." if fitres["n_flight_controllers"] < 2 else ""),
                 "# Use with:  --config configs/fitted/l1.yaml"]
        nest = {}
        for k, v in ov.items():
            a, b = k.split(".")
            nest.setdefault(a, {})[b] = round(float(v), 4)
        for a, d in nest.items():
            lines.append(f"{a}:")
            for b, v in d.items():
                lines.append(f"  {b}: {v}")
        open(path_yaml, "w").write("\n".join(lines) + "\n")
    return path_json
