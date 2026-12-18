"""Hover endurance from PX4 logs.

Reads battery_status and vehicle_land_detected from every .ulg under a folder, groups the
logs into packs (one power-up of the flight controller = one pack; discharged_mah keeps
counting across the logs of that power-up), and fits a single LiPo model to all airborne
samples:

    V_cell = OCV(SoC0_pack - charge_used / capacity) - R * I

OCV is a standard LiPo open-circuit curve. The fit gives the usable capacity and the cell
resistance. PX4 here estimates `remaining` from voltage only (BAT1_CAPACITY = -1), so its
critical-battery failsafe (BAT_CRIT_THR) fires at a fixed load-compensated cell voltage. The
hover endurance is the time at the measured flight current from a pack charged as the team
charges them (the median starting SoC) to that voltage.

    python -m safmc_sim flights battery --ulog DIR
"""
import glob
import os
import re

import numpy as np

SOC = np.arange(0, 101, 5) / 100
OCV = np.array([3.27, 3.61, 3.69, 3.71, 3.73, 3.75, 3.77, 3.79, 3.80, 3.82, 3.84, 3.85, 3.87,
                3.91, 3.95, 3.98, 4.02, 4.08, 4.11, 4.15, 4.20])


def ocv(s):
    return np.interp(s, SOC, OCV)


def _read(path):
    from pyulog import ULog
    u = ULog(path, ["battery_status", "vehicle_land_detected"])
    d = {x.name: x for x in u.data_list}
    if "battery_status" not in d or "vehicle_land_detected" not in d:
        return None
    b = d["battery_status"].data
    t = b["timestamp"] / 1e6
    L = d["vehicle_land_detected"].data
    idx = np.searchsorted(L["timestamp"] / 1e6, t, side="right") - 1
    air = (idx >= 0) & (L["landed"][np.clip(idx, 0, None)] == 0)
    k = np.floor(t - t[0]).astype(int)          # 1 s bins
    cnt = np.bincount(k)
    ok = cnt > 0

    def mean(x):
        return (np.bincount(k, x)[ok] / cnt[ok])
    p = u.initial_parameters
    n = int(m.group(1)) if (m := re.search(r"log_(\d+)", os.path.basename(path))) else 0
    return dict(n=n, boot=u.start_timestamp / 1e6, V=mean(b["voltage_v"]), I=mean(b["current_a"]),
                q=mean(b["discharged_mah"]), rem=mean(b["remaining"]), air=mean(air.astype(float)) > 0.99,
                cells=int(p.get("BAT1_N_CELLS", 3)), v_empty=p.get("BAT1_V_EMPTY", 3.5),
                v_full=p.get("BAT1_V_CHARGED", 4.2), crit=p.get("BAT_CRIT_THR", 0.07),
                low=p.get("BAT_LOW_THR", 0.15))


def packs(ulog_dir):
    logs = [r for f in glob.glob(os.path.join(ulog_dir, "**", "*.ulg"), recursive=True)
            if (r := _read(f)) is not None]
    logs.sort(key=lambda r: r["n"])
    out, cur = [], []
    for r in logs:
        if cur and r["boot"] > cur[-1]["boot"] and r["q"][0] >= cur[-1]["q"][-1] - 1:
            cur.append(r)
        else:
            if cur:
                out.append(cur)
            cur = [r]
    if cur:
        out.append(cur)
    return [c for c in out if sum(x["air"].sum() for x in c) > 60]


def fit(chains, n_boot=200, seed=0):
    from scipy.optimize import least_squares
    cells = chains[0][0]["cells"]
    V, I, Q, C, REM = [], [], [], [], []
    for ci, c in enumerate(chains):
        for r in c:
            m = r["air"]
            V += list(r["V"][m] / cells); I += list(r["I"][m]); Q += list(r["q"][m])
            C += [ci] * int(m.sum()); REM += list(r["rem"][m])
    V, I, Q, C, REM = map(np.array, (V, I, Q, C, REM))
    nc = len(chains)
    lo, hi = [300, 0] + [0.05] * nc, [10000, 0.05] + [1.0] * nc

    def solve(idx, cmap, x0):
        def res(p):
            return ocv(p[2:][cmap] - Q[idx] / p[0]) - p[1] * I[idx] - V[idx]
        return least_squares(res, x0, bounds=(lo, hi))
    allidx = np.arange(len(V))
    s = solve(allidx, C, np.r_[2500, 0.005, np.full(nc, 0.9)])
    cap, R, s0 = s.x[0], s.x[1], s.x[2:]
    rng = np.random.default_rng(seed)
    caps = []
    for _ in range(n_boot):
        pick = rng.integers(0, nc, nc)
        idx = np.concatenate([np.where(C == p)[0] for p in pick])
        cmap = np.concatenate([np.full((C == p).sum(), j) for j, p in enumerate(pick)])
        caps.append(solve(idx, cmap, np.r_[cap, R, np.full(nc, 0.9)]).x[0])
    # how PX4's `remaining` responds to current (its own load compensation)
    v_empty, v_full = chains[0][0]["v_empty"], chains[0][0]["v_full"]
    span = v_full - v_empty
    kI = float(np.linalg.lstsq(I[:, None], REM * span + v_empty - V, rcond=None)[0][0])
    fresh = [s0[i] for i, c in enumerate(chains) if c[0]["V"][0] / cells > 4.15]
    return dict(capacity_mah=cap, capacity_p5_p95=np.percentile(caps, [5, 95]), r_cell=R,
                rms_mv=1000 * np.sqrt(np.mean(s.fun ** 2)), k_rem=kI, current_a=float(np.median(I)),
                current_mean_a=float(I.mean()), start_soc=float(np.median(fresh)) if fresh else float(np.median(s0)),
                n_packs=nc, n_flights=sum(len(c) for c in chains), airtime_s=int(len(V)),
                v_empty=v_empty, span=span, crit=chains[0][0]["crit"], low=chains[0][0]["low"],
                deepest_cell_v=float(V.min()), deepest_remaining=float(REM.min()), max_charge_mah=float(Q.max()))


def endurance_s(f, threshold, capacity=None, current=None):
    cap = f["capacity_mah"] if capacity is None else capacity
    i = f["current_a"] if current is None else current
    s = np.linspace(0, 1, 10001)
    rem = (ocv(s) - f["r_cell"] * i + f["k_rem"] * i - f["v_empty"]) / f["span"]
    s_thr = s[np.argmax(rem >= threshold)]
    return (f["start_soc"] - s_thr) * cap / 1000 / i * 3600, s_thr


def report(f):
    crit, s_crit = endurance_s(f, f["crit"])
    low, _ = endurance_s(f, f["low"])
    lo = endurance_s(f, f["crit"], capacity=f["capacity_p5_p95"][0])[0]
    hi = endurance_s(f, f["crit"], capacity=f["capacity_p5_p95"][1])[0]
    return (f"{f['n_flights']} flights on {f['n_packs']} packs, {f['airtime_s']} s airborne\n"
            f"capacity {f['capacity_mah']:.0f} mAh (5-95 % {f['capacity_p5_p95'][0]:.0f}-{f['capacity_p5_p95'][1]:.0f}), "
            f"cell resistance {f['r_cell'] * 1000:.1f} mOhm, fit rms {f['rms_mv']:.0f} mV/cell\n"
            f"flight current median {f['current_a']:.1f} A, start SoC {f['start_soc']:.2f}\n"
            f"time to PX4 critical ({f['crit']:.2f}, SoC {s_crit:.2f}): {crit:.0f} s (5-95 %: {lo:.0f}-{hi:.0f} s)\n"
            f"time to PX4 low ({f['low']:.2f}): {low:.0f} s\n"
            f"deepest point reached in flight: {f['deepest_cell_v']:.2f} V/cell, remaining {f['deepest_remaining']:.2f}, "
            f"{f['max_charge_mah']:.0f} mAh used")
