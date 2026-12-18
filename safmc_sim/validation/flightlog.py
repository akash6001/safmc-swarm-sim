"""Real flight data: Vicon sessions, PX4 ULogs, and the table that ties them together.

Inputs are the laptop's raw folders, read in place and never modified:
    VICON_DIR/<session>/vicon.csv (+ meta.json)    host_receive_ns, subject, occluded, x_m, y_m, z_m, rz_rad
    ULOG_DIR/**/log_NNN_*.ulg                      PX4 flight logs (needs `pip install pyulog`)

`build()` turns them into small derived files under validation/data/ that are
committed with the repo, so validation runs without the raw data:
    l1_flights.csv   one row per Vicon flight: start, landing, target, error, matched log, drone id
    l1_tracks.npz    Vicon truth and PX4 estimate per matched flight, resampled to 5 Hz
    l1_drone_ids.csv one row per PX4 log: hardware UUID, board, calibration, matched Vicon flight

Frames follow laptop/localisation/score_flight.py: forward = +Vicon x, right = -Vicon y,
both measured from where that flight took off. PX4's local frame is the same
forward/right frame (no compass, yaw 0 at takeoff), so its x/y compare directly.

Drone identity comes from the flight controller itself (ULog `sys_uuid`, the
STM32 unique ID), not from Vicon subject names or file labels, which have been
wrong before. It identifies the board: if a board moves to another frame, the
log follows the board.
"""
from __future__ import annotations

import csv
import datetime as dt
import glob
import json
import math
import os
import re

import numpy as np

SGT = dt.timezone(dt.timedelta(hours=8))
CROSSES = {"T1": (3.99, 1.05), "T2": (0.02, 3.00), "T3": (1.46, 1.54)}   # fwd, right from the start box [map accuracy doc]
AIR_Z = 0.25          # m above the Vicon origin counts as airborne (floor reads ~0.09-0.12)
RESAMPLE_HZ = 5.0


# ---------------------------------------------------------------- Vicon
def load_vicon(vicon_dir, subjects=None):
    """{subject: dict(t, x, y, z, yaw, session)} across every session, sorted by host time."""
    import pandas as pd
    out = {}
    for f in sorted(glob.glob(os.path.join(vicon_dir, "**", "vicon.csv"), recursive=True)):
        d = os.path.dirname(f)
        if "__MACOSX" in f or os.path.getsize(f) < 200:
            continue
        df = pd.read_csv(f, usecols=["host_receive_ns", "subject", "occluded", "x_m", "y_m", "z_m", "rz_rad"])
        df = df[df.occluded == 0]
        sess = os.path.basename(d)[:15]
        for s, g in df.groupby("subject"):
            if subjects and s not in subjects:
                continue
            g = g.drop_duplicates("host_receive_ns")
            out.setdefault(s, []).append((g.host_receive_ns.values / 1e9, g.x_m.values, g.y_m.values,
                                          g.z_m.values, g.rz_rad.values, np.full(len(g), sess, object)))
    res = {}
    for s, parts in out.items():
        a = [np.concatenate(c) for c in zip(*parts)]
        o = np.argsort(a[0], kind="stable")
        t, x, y, z, yaw, ss = (c[o] for c in a)
        keep = np.r_[True, np.diff(t) > 0]
        res[s] = dict(t=t[keep], x=x[keep], y=y[keep], z=z[keep], yaw=yaw[keep], session=ss[keep])
    return res


def segment_flights(tr, subject, min_air_s=5.0):
    """Split one subject's track into flights. Each flight is a dict; kind is
    'go_to' (a real test), 'hover' (took off and landed in place) or 'carry'
    (carried back by hand: high and short)."""
    t, x, y, z, yaw = tr["t"], tr["x"], tr["y"], tr["z"], tr["yaw"]
    air = z > AIR_Z
    n = len(t)
    flights = []
    i = 0
    while i < n:
        if not air[i]:
            i += 1
            continue
        j = i
        while j + 1 < n and t[j + 1] - t[j] < 3.0 and (air[j + 1] or (t[j + 1] - t[j] < 1.0 and z[j + 1] > 0.18)):
            j += 1
        dur = t[j] - t[i]
        if dur >= min_air_s:
            pre = np.nonzero((t < t[i]) & (t > t[i] - 10) & ~air)[0]
            post = np.nonzero((t > t[j]) & (t < t[j] + 10) & ~air)[0]
            if len(pre) and len(post):
                s0 = np.array([np.median(x[pre[-5:]]), np.median(y[pre[-5:]])])
                s1 = np.array([np.median(x[post[:5]]), np.median(y[post[:5]])])
                fwd, right = s1[0] - s0[0], -(s1[1] - s0[1])
                zmax = float(z[i:j + 1].max())
                kind = "carry" if (zmax > 0.9 or dur < 8) else ("hover" if math.hypot(fwd, right) < 0.6 else "go_to")
                seg = slice(i, j + 1)
                vx = np.gradient(x[seg], t[seg]) if j - i > 3 else np.zeros(1)
                vy = np.gradient(y[seg], t[seg]) if j - i > 3 else np.zeros(1)
                sp = np.hypot(vx, vy)
                mv = sp > 0.1
                flights.append(dict(
                    subject=subject, session=str(tr["session"][i]), kind=kind,
                    t_takeoff=float(t[i]), t_land=float(t[j]), air_s=round(float(dur), 2),
                    local_time=dt.datetime.fromtimestamp(t[i], SGT).strftime("%Y-%m-%d %H:%M:%S"),
                    start_x=float(s0[0]), start_y=float(s0[1]), land_x=float(s1[0]), land_y=float(s1[1]),
                    start_yaw_deg=round(math.degrees(float(yaw[pre[-1]])), 1),
                    land_yaw_deg=round(math.degrees(float(yaw[post[0]])), 1),
                    fwd=round(float(fwd), 3), right=round(float(right), 3), zmax=round(zmax, 3),
                    alt_med=round(float(np.median(z[seg])), 3),
                    speed_med=round(float(np.median(sp[mv])), 3) if mv.any() else float("nan"),
                    speed_p90=round(float(np.percentile(sp[mv], 90)), 3) if mv.any() else float("nan"),
                    max_gap_s=round(float(np.diff(t[seg]).max()) if j > i else 0.0, 2),
                    rate_hz=round((j - i) / max(dur, 1e-3), 1)))
        i = j + 1
    return flights


def label_targets(flights):
    for f in flights:
        if f["kind"] != "go_to":
            f.update(target="", err_fwd=float("nan"), err_right=float("nan"), err_m=float("nan"))
            continue
        d = np.array([f["fwd"], f["right"]])
        k = min(CROSSES, key=lambda c: np.hypot(*(d - CROSSES[c])))
        e = d - CROSSES[k]
        f.update(target=k, err_fwd=round(float(e[0]), 3), err_right=round(float(e[1]), 3),
                 err_m=round(float(np.hypot(*e)), 3))
    return flights


# ---------------------------------------------------------------- PX4 ULog
def _log_num(path):
    m = re.search(r"log_(\d+)", os.path.basename(path))
    return int(m.group(1)) if m else -1


def _log_time(path):
    m = re.search(r"(\d{4})-(\d{2})-(\d{2})-(\d{2})-(\d{2})-(\d{2})", os.path.basename(path))
    if not m:
        return None
    # PX4 names logs from its own clock; on these flights it matches Singapore local time
    return dt.datetime(*map(int, m.groups()), tzinfo=SGT).timestamp()


def read_ulog(path):
    """Summary + 5 Hz estimate track for one flight log."""
    from pyulog import ULog
    want = ["vehicle_local_position", "vehicle_land_detected", "trajectory_setpoint",
            "estimator_aid_src_optical_flow", "estimator_aid_src_ev_pos", "estimator_aid_src_ev_yaw",
            "distance_sensor", "vehicle_optical_flow", "estimator_sensor_bias"]
    u = ULog(path, want)
    D = {d.name: d.data for d in u.data_list if d.multi_id == 0}
    P = u.initial_parameters
    info = u.msg_info_dict
    rec = dict(log=_log_num(path), file=os.path.basename(path), log_time=_log_time(path),
               sys_uuid=str(info.get("sys_uuid", "")), board=str(info.get("ver_hw", "")),
               fw=str(info.get("ver_sw", ""))[:10],
               acc_id=int(P.get("CAL_ACC0_ID", 0)), gyro_id=int(P.get("CAL_GYRO0_ID", 0)),
               gyro_xoff=round(float(P.get("CAL_GYRO0_XOFF", 0.0)), 5),
               acc_xoff=round(float(P.get("CAL_ACC0_XOFF", 0.0)), 4),
               flow_scale=round(float(P.get("SENS_FLOW_SCALE", float("nan"))), 3),
               ev_ctrl=int(P.get("EKF2_EV_CTRL", -1)), of_ctrl=int(P.get("EKF2_OF_CTRL", -1)),
               mav_sys_id=int(P.get("MAV_SYS_ID", -1)))
    lp = D.get("vehicle_local_position")
    ld = D.get("vehicle_land_detected")
    track = None
    if lp is None or ld is None:
        rec["note"] = "no position or land detector topic"
        return rec, track
    t = lp["timestamp"] / 1e6
    x, y, z = lp["x"], lp["y"], lp["z"]
    lt, landed = ld["timestamp"] / 1e6, ld["landed"]
    air = np.nonzero(landed == 0)[0]
    if len(air) == 0:
        rec["note"] = "never airborne"
        return rec, track
    t_to, t_ld = lt[air[0]], lt[air[-1]]
    i0 = max(np.searchsorted(t, t_to) - 1, 0)
    i1 = min(np.searchsorted(t, t_ld), len(t) - 1)
    x0, y0 = x[i0], y[i0]
    # PX4's local frame is not aligned with the drone's nose at takeoff (no compass, yaw
    # starts wherever the EKF put it). The laptop rotated each mission by the takeoff
    # heading, so rotate PX4 positions back into the takeoff frame (x = nose, y = right).
    h0 = float(lp["heading"][i0]) if "heading" in lp else 0.0
    ch, shh = math.cos(h0), math.sin(h0)
    rot = lambda dx, dy: (ch * dx + shh * dy, -shh * dx + ch * dy)
    ef, er = rot(x[i1] - x0, y[i1] - y0)
    rec.update(air_s=round(float(t_ld - t_to), 2), ekf_fwd=round(float(ef), 3), ekf_right=round(float(er), 3),
               heading0_deg=round(math.degrees(h0), 2), t_takeoff_log=float(t_to), t_land_log=float(t_ld))
    ts = D.get("trajectory_setpoint")
    if ts is not None:
        sx, sy = ts["position[0]"], ts["position[1]"]
        ok = np.isfinite(sx) & np.isfinite(sy)
        if ok.any():
            k = np.argmax(np.hypot(sx[ok] - x0, sy[ok] - y0))
            sf, sr = rot(sx[ok][k] - x0, sy[ok][k] - y0)
            rec.update(sp_fwd=round(float(sf), 3), sp_right=round(float(sr), 3))
    for name, key in (("estimator_aid_src_optical_flow", "flow"), ("estimator_aid_src_ev_pos", "ev_pos")):
        a = D.get(name)
        if a is None:
            continue
        at = a["timestamp"] / 1e6
        m = (at > t_to) & (at < t_ld)
        if m.any():
            inn = np.hypot(a["innovation[0]"][m], a["innovation[1]"][m])
            rec[f"{key}_fused_frac"] = round(float(np.mean(a["fused"][m])), 3)
            rec[f"{key}_inn_med"] = round(float(np.nanmedian(inn)), 4)
            rec[f"{key}_rate_hz"] = round(float(m.sum() / max(at[m][-1] - at[m][0], 1e-3)), 2)
    evy = D.get("estimator_aid_src_ev_yaw")
    if evy is not None:
        at = evy["timestamp"] / 1e6
        m = (at > t_to) & (at < t_ld)
        if m.any():
            rec["ev_yaw_fused_frac"] = round(float(np.mean(evy["fused"][m])), 3)
            rec["ev_yaw_inn_med_deg"] = round(math.degrees(float(np.nanmedian(np.abs(evy["innovation"][m])))), 2)
    ds = D.get("distance_sensor")
    if ds is not None:
        st = ds["timestamp"] / 1e6
        m = (st > t_to + 3) & (st < t_ld - 1)
        if m.sum() > 10:
            r = ds["current_distance"][m]
            rec["range_med"] = round(float(np.median(r)), 3)
            rec["range_hf_sd"] = round(float(np.std(np.diff(r)) / math.sqrt(2)), 4)
    sb = D.get("estimator_sensor_bias")
    if sb is not None and "gyro_bias[2]" in sb:
        rec["gyro_bias_z_dps"] = round(math.degrees(float(sb["gyro_bias[2]"][-1])), 4)
    # 5 Hz estimate track from takeoff-2 s to landing+2 s, relative to the takeoff point
    tg = np.arange(t_to - 2.0, t_ld + 2.0, 1 / RESAMPLE_HZ)
    tf, trr = rot(np.interp(tg, t, x) - x0, np.interp(tg, t, y) - y0)
    track = np.column_stack([tg - t_to, tf, trr, -np.interp(tg, t, z)])
    return rec, track


def read_ulogs(ulog_dir, progress=None):
    paths = sorted(glob.glob(os.path.join(ulog_dir, "**", "*.ulg"), recursive=True), key=_log_num)
    recs, tracks = [], {}
    for p in paths:
        if "__MACOSX" in p:
            continue
        try:
            r, tr = read_ulog(p)
        except Exception as e:     # a corrupt log should not stop the rest
            r, tr = dict(log=_log_num(p), file=os.path.basename(p), note=f"unreadable: {e}"), None
        recs.append(r)
        if tr is not None:
            tracks[r["log"]] = tr
        if progress:
            progress(r)
    return recs, tracks


# ---------------------------------------------------------------- matching logs to Vicon flights
def _match_cost(log, fl, offset_s):
    if "air_s" not in log or fl["kind"] == "carry":
        return math.inf
    d = np.array([fl["fwd"], fl["right"]])
    cands = [np.array([log["ekf_fwd"], log["ekf_right"]])]
    if "sp_fwd" in log:
        cands.append(np.array([log["sp_fwd"], log["sp_right"]]))
    dpos = min(float(np.hypot(*(d - c))) for c in cands)
    dpos = min(dpos, 3.0)       # runaways: estimate and truth disagree by design
    dair = abs(log["air_s"] - fl["air_s"] - offset_s[1]) / 5.0
    if log.get("log_time") is not None:
        # dated logs: the clock decides; a runaway may land metres from where PX4 thinks
        dtt = abs(fl["t_takeoff"] - log["log_time"] - offset_s[0])
        return 0.1 * min(dpos, 1.0) + (0.0 if dtt < 30 else (6.0 if dtt > 120 else 3.0))
    return dpos + min(dair, 2.0)


def align(logs, flights, gap=1.6):
    """Order-preserving match of logs to flights (both sorted in time), Needleman-Wunsch style.
    Returns {log_number: (flight_index, cost)}."""
    logs = [l for l in logs if "air_s" in l]
    fl = [f for f in flights if f["kind"] != "carry"]
    idx = [k for k, f in enumerate(flights) if f["kind"] != "carry"]
    # clock and air-time offsets from the dated logs (first pass: nearest in time)
    offs = []
    for l in logs if fl else []:
        if l.get("log_time") is None:
            continue
        k = int(np.argmin([abs(f["t_takeoff"] - l["log_time"]) for f in fl]))
        offs.append((fl[k]["t_takeoff"] - l["log_time"], l["air_s"] - fl[k]["air_s"]))
    off = (float(np.median([o[0] for o in offs])), float(np.median([o[1] for o in offs]))) if offs else (0.0, 4.0)
    n, m = len(logs), len(fl)
    D = np.zeros((n + 1, m + 1))
    D[1:, 0] = np.arange(1, n + 1) * gap
    D[0, 1:] = np.arange(1, m + 1) * gap * 0.5    # Vicon flights without a log are common
    B = np.zeros((n + 1, m + 1), int)
    C = np.array([[_match_cost(l, f, off) for f in fl] for l in logs]) if n and m else np.zeros((n, m))
    for i in range(1, n + 1):
        for j in range(1, m + 1):
            opts = (D[i - 1, j - 1] + C[i - 1, j - 1], D[i - 1, j] + gap, D[i, j - 1] + gap * 0.5)
            B[i, j] = int(np.argmin(opts))
            D[i, j] = opts[B[i, j]]
    out = {}
    i, j = n, m
    while i > 0 and j > 0:
        b = B[i, j]
        if b == 0:
            if C[i - 1, j - 1] < 2.5:
                out[logs[i - 1]["log"]] = (idx[j - 1], round(float(C[i - 1, j - 1]), 3))
            i, j = i - 1, j - 1
        elif b == 1:
            i -= 1
        else:
            j -= 1
    return out, off


# ---------------------------------------------------------------- test blocks
def load_blocks(path):
    """Time windows (local time) -> method. See validation/data/l1_blocks.csv."""
    rows = []
    with open(path) as f:
        for r in csv.DictReader(l for l in f if not l.startswith("#")):
            r["t0"] = dt.datetime.strptime(r["start_local"], "%Y-%m-%d %H:%M").replace(tzinfo=SGT).timestamp()
            r["t1"] = dt.datetime.strptime(r["end_local"], "%Y-%m-%d %H:%M").replace(tzinfo=SGT).timestamp()
            rows.append(r)
    return rows


def block_of(t, blocks):
    for b in blocks:
        if b["t0"] <= t < b["t1"]:
            return b
    return None


# Vicon object -> drone number (hardware ID check in the flight summary: safmc_drone2 is drone 6's
# board ...0041003f, safmc_drone1 is drone 8's board ...003e0034)
VICON_DRONE = {"safmc_drone2": 6, "safmc_drone1": 8}
# Flights held out of every fit and every replay comparison, and tested on their own (validation/holdout.py).
# Chosen in the flight summary (data/flight_summary/holdout on the flight-summary branch), by local takeoff time.
HOLDOUT_TIMES = ("2026-12-18 13:07:51", "2026-12-18 14:28:44", "2026-12-18 17:43:12")


# ---------------------------------------------------------------- build the derived data set
def build(vicon_dir, ulog_dir, out_dir, blocks_path=None, progress=print):
    blocks_path = blocks_path or os.path.join(out_dir, "l1_blocks.csv")
    blocks = load_blocks(blocks_path) if os.path.exists(blocks_path) else []
    vic = load_vicon(vicon_dir)
    flights = []
    for s, tr in vic.items():
        if not s.startswith("safmc_"):        # warpinggate / warping6 are fixed props, HoneyBee-04 another team
            continue
        flights += segment_flights(tr, s)
    flights.sort(key=lambda f: f["t_takeoff"])
    label_targets(flights)
    logs, tracks = read_ulogs(ulog_dir, progress=lambda r: None) if ulog_dir else ([], {})
    match, off = align(logs, flights) if logs else ({}, (0.0, 0.0))
    uuids = sorted({l.get("sys_uuid", "") for l in logs if l.get("sys_uuid")})
    fc_name = {u: f"FC{k + 1}" for k, u in enumerate(uuids)}
    by_flight = {k: (lg, c) for lg, (k, c) in match.items()}
    logd = {l["log"]: l for l in logs}
    for k, f in enumerate(flights):
        f["flight_id"] = k
        b = block_of(f["t_takeoff"], blocks)
        f["block"] = b["block"] if b else ""
        f["method"] = b["method"] if b else ""
        lg, c = by_flight.get(k, (None, None))
        f["log"] = lg if lg is not None else ""
        f["match_cost"] = c if c is not None else ""
        l = logd.get(lg, {})
        f["fc"] = fc_name.get(l.get("sys_uuid", ""), "")
        for key in ("ekf_fwd", "ekf_right", "sp_fwd", "sp_right", "flow_scale", "ev_ctrl", "air_s", "heading0_deg"):
            f[f"log_{key}" if key == "air_s" else key] = l.get(key, "")
        f["day"] = f["local_time"][:10]
        f["drone"] = VICON_DRONE.get(f["subject"], "")
        f["holdout"] = int(f["local_time"] in HOLDOUT_TIMES)
    os.makedirs(out_dir, exist_ok=True)
    fcols = ["flight_id", "local_time", "day", "subject", "session", "kind", "block", "method", "target",
             "air_s", "fwd", "right", "err_fwd", "err_right", "err_m", "start_x", "start_y", "land_x", "land_y",
             "start_yaw_deg", "land_yaw_deg", "zmax", "alt_med", "speed_med", "speed_p90", "rate_hz", "max_gap_s",
             "log", "fc", "match_cost", "log_air_s", "ekf_fwd", "ekf_right", "sp_fwd", "sp_right", "heading0_deg", "flow_scale", "ev_ctrl", "drone", "holdout"]
    _write(os.path.join(out_dir, "l1_flights.csv"), flights, fcols)
    # one row per PX4 log, for checking drone identity by hand
    fl_of_log = {lg: k for lg, (k, c) in match.items()}
    idrows = []
    for l in logs:
        k = fl_of_log.get(l["log"])
        f = flights[k] if k is not None else {}
        idrows.append(dict(log=l["log"], file=l.get("file", ""), fc=fc_name.get(l.get("sys_uuid", ""), ""),
                           sys_uuid=l.get("sys_uuid", ""), board=l.get("board", ""), fw=l.get("fw", ""),
                           acc_cal_id=l.get("acc_id", ""), gyro_cal_id=l.get("gyro_id", ""),
                           gyro_xoff=l.get("gyro_xoff", ""), acc_xoff=l.get("acc_xoff", ""),
                           flow_scale=l.get("flow_scale", ""), ev_ctrl=l.get("ev_ctrl", ""),
                           mav_sys_id=l.get("mav_sys_id", ""),
                           vicon_flight=k if k is not None else "", vicon_time=f.get("local_time", ""),
                           vicon_session=f.get("session", ""), vicon_subject=f.get("subject", ""),
                           block=f.get("block", ""), target=f.get("target", ""), match_cost=match.get(l["log"], ("", ""))[1],
                           note=l.get("note", "")))
    _write(os.path.join(out_dir, "l1_drone_ids.csv"), idrows, list(idrows[0]) if idrows else ["log"])
    # every per-log number (estimator innovations, range noise, gyro bias...) for fitting
    keys = []
    for l in logs:
        keys += [k for k in l if k not in keys and k not in ("t_takeoff_log", "t_land_log")]
    for l in logs:
        k = fl_of_log.get(l["log"])
        l["vicon_flight"] = k if k is not None else ""
        l["fc"] = fc_name.get(l.get("sys_uuid", ""), "")
    _write(os.path.join(out_dir, "l1_logs.csv"), logs, keys + ["vicon_flight", "fc"])
    # tracks: Vicon truth (fwd/right/z from takeoff) and PX4 estimate, 5 Hz, takeoff-aligned
    arrs = {}
    tv = vic
    for k, f in enumerate(flights):
        if f["kind"] != "go_to":
            continue
        tr = tv[f["subject"]]
        tg = np.arange(f["t_takeoff"] - 2.0, f["t_land"] + 2.0, 1 / RESAMPLE_HZ)
        vx = np.interp(tg, tr["t"], tr["x"]) - f["start_x"]
        vy = -(np.interp(tg, tr["t"], tr["y"]) - f["start_y"])
        vz = np.interp(tg, tr["t"], tr["z"])
        arrs[f"vicon_{k}"] = np.column_stack([tg - f["t_takeoff"], vx, vy, vz]).astype(np.float32)
        if f["log"] != "" and f["log"] in tracks:
            arrs[f"px4_{k}"] = tracks[f["log"]].astype(np.float32)
    np.savez_compressed(os.path.join(out_dir, "l1_tracks.npz"), **arrs)
    summary = dict(flights=len(flights), go_to=sum(f["kind"] == "go_to" for f in flights),
                   logs=len(logs), matched=len(match), clock_offset_s=round(off[0], 1),
                   air_time_offset_s=round(off[1], 2), flight_controllers={fc_name[u]: u for u in uuids},
                   logs_per_fc={fc_name[u]: sum(l.get("sys_uuid") == u for l in logs) for u in uuids},
                   vicon_subjects={s: sum(f["subject"] == s and f["kind"] == "go_to" for f in flights)
                                   for s in sorted({f["subject"] for f in flights})})
    json.dump(summary, open(os.path.join(out_dir, "l1_build.json"), "w"), indent=1)
    if progress:
        progress(json.dumps(summary, indent=1))
    return summary


def _write(path, rows, cols):
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow({c: ("" if (isinstance(r.get(c), float) and math.isnan(r.get(c))) else r.get(c, "")) for c in cols})


def load_flights(data_dir):
    import pandas as pd
    return pd.read_csv(os.path.join(data_dir, "l1_flights.csv"))


def load_tracks(data_dir):
    p = os.path.join(data_dir, "l1_tracks.npz")
    return dict(np.load(p)) if os.path.exists(p) else {}
