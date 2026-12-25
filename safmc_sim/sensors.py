"""Sensor models: VL53L5CX ToF ring, AprilTag camera, optional UWB ranging.

ToF ring [urex 3.2.2, Fig D.2; ds DS13754]
  8 sensors every 45 deg, 8x8 zones over 45 x 45 deg, rows 2-5 (~ +-11 deg) used.
  Each zone is cast as a ray at the zone centre; a zone "sees" a low object only if
  the object covers >= 30 % of the zone's vertical span at that range (so the ring
  looks over a low marker when close and sees it from further away).
  Firmware SLAM column = median of valid rows 2-5, cut at 2.5 m ("no target").
  Map column (map.column "firmware") = the drone's scan_reduce_frame: at least map_min_rows of rows 2-5
  valid between min_valid and 2.5 m and all within row_spread of each other, else the column is dropped.
  Noise: std = a + b d, plus a footprint-spread term at grazing incidence (the zone is
  5.6 deg wide). Detection probability falls from p_max at 1.5 m to p_at_max at 3.5 m
  and with cos(incidence)^k. Netting returns with low probability.
  Tilt: the ring turns with the body. Each zone's elevation becomes
  asin(cos(th) sin(e) - sin(th) cos(e) cos(az - az_lean)), so zones on the side the drone leans
  toward point lower (floor hits move into range) and the opposite side points higher (ceiling, if
  set). The zone's horizontal direction is kept (error ~ th * sin(e), < 0.5 deg). The firmware does
  not correct for tilt: the SLAM column is still the median of the slant ranges.
  Floor (tilt.floor_detect): by default the floor neither returns nor hides the wall behind it.
  Drone 8's recorded 8x8 frames hold no floor return, even in the bottom row (19.7 deg down), which
  reads walls about as often as the middle rows [validation/reports/2026-12-19_tof_floor.md].

Camera (OV2640, 320x240, fx = 186.84 px) + AprilTag 36h11
  A tag is decoded when its foreshortened short side in pixels exceeds
  px_per_decimate * decimate + blur_gain * blur_px (fitted to the team's tag-range
  simulation numbers), it is inside the field of view, faces the camera and is in
  line of sight.
"""
from __future__ import annotations

import math

import numpy as np

from . import geometry as G
from .dynamics import AIR, LANDING, LANDED, CRASHED, TAKEOFF


class ToFRing:
    def __init__(self, cfg):
        c = cfg.tof
        self.cfg = cfg
        fov = math.radians(c.fov_deg)
        zone = fov / 8
        self.zone = zone
        sensor_ang = np.arange(8) * (2 * math.pi / 8)            # body frame, CCW from nose
        col = (-fov / 2 + zone * (np.arange(8) + 0.5))
        self.beam_ang = G.wrap((sensor_ang[:, None] + col[None, :]).ravel())   # (64,)
        self.beam_sensor = np.repeat(np.arange(8), 8)
        self.sensor_ang = sensor_ang
        rows = np.array(c.rows_used)
        self.row_elev = (fov / 2 - zone * (rows + 0.5))           # (4,) rad, + up
        self.nrows = len(rows)
        self.origin_off = c.ring_radius * np.column_stack([np.cos(sensor_ang), np.sin(sensor_ang)])[self.beam_sensor]

    def zone_elevations(self, swarm, idx, ang):
        """Elevation of each used zone's centre ray in the world frame: (n,64,R) rad.

        ang: (n,64) world azimuth of each zone column. Level ring when the swarm has no tilt.
        """
        n = len(idx)
        base = np.broadcast_to(self.row_elev, (n, 64, self.nrows))
        lean_fn = getattr(swarm, "lean", None)
        if lean_fn is None:
            return base
        lean = lean_fn(idx)
        mag = np.linalg.norm(lean, axis=1)
        if not np.any(mag > 0):
            return base
        th = np.arctan(mag)[:, None, None]
        phi = np.arctan2(lean[:, 1], lean[:, 0])
        c = np.cos(ang - phi[:, None])[:, :, None]
        e = self.row_elev[None, None, :]
        return np.arcsin(np.clip(np.cos(th) * np.sin(e) - np.sin(th) * np.cos(e) * c, -1, 1))

    def scan(self, arena, swarm, idx, rng):
        """Simulate one ring snapshot for drones idx.

        Returns dict with
          rows  (n,64,R) slant ranges per row (nan = no target)
          med   (n,64) firmware median (nan = no target), horizontal approx
          rowmin (n,64) min over rows (for obstacle avoidance)
        """
        c = self.cfg.tof
        n = len(idx)
        if n == 0:
            return None
        nb = 64
        yaw = swarm.yaw[idx]
        P = swarm.p[idx]
        zc = swarm.z[idx] + 0.028
        ang = yaw[:, None] + self.beam_ang[None, :]                     # (n,64)
        E = self.zone_elevations(swarm, idx, ang).reshape(-1, self.nrows)  # (n*64, R) rad, + up
        D = np.stack([np.cos(ang), np.sin(ang)], axis=-1).reshape(-1, 2)
        off = G.rotate(np.broadcast_to(self.origin_off, (n, nb, 2)), yaw[:, None])
        O = (P[:, None, :] + off).reshape(-1, 2)
        Rn = len(O)
        rmax = c.max_range + 0.2
        # ---- tall objects: wall faces + nets (pairs culled by drone-segment distance)
        t_tall = np.full(Rn, np.inf)
        seg_of = np.zeros(Rn, int)
        S = arena.tof_segs
        if len(S):
            dds = G.point_segment_dist(P, S)                              # (n,M)
            pd, ps = np.nonzero(dds < rmax)
            if len(pd):
                ray = (pd[:, None] * nb + np.arange(nb)[None, :]).ravel()
                sg = np.repeat(ps, nb)
                t = _ray_seg_pairs(O[ray], D[ray], S[sg])
                np.minimum.at(t_tall, ray, t)
                m = np.isfinite(t) & (t == t_tall[ray])
                seg_of[ray[m]] = sg[m]
        kind = np.where(np.isfinite(t_tall), arena.tof_seg_kind[seg_of] if len(S) else 0, 0)
        segdir = arena.tof_seg_dir[seg_of] if len(S) else np.zeros((Rn, 2))
        cos_inc = np.abs(D[:, 0] * segdir[:, 1] - D[:, 1] * segdir[:, 0])   # |d . n|
        if len(arena.pillar_circles):
            tp = G.ray_circles(O, D, arena.pillar_circles)
            jp = np.argmin(tp, axis=1)
            t_p = tp[np.arange(Rn), jp]
            closer = t_p < t_tall
            if np.any(closer):
                hit = O[closer] + t_p[closer, None] * D[closer]
                nrm = hit - arena.pillar_circles[jp[closer], :2]
                nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-9)
                cos_inc[closer] = np.abs(np.sum(nrm * D[closer], axis=1))
                kind[closer] = 0
                t_tall = np.where(closer, t_p, t_tall)
        # ---- non-tall objects: low objects + other drones (x,y,r,zbot,ztop)
        objs = [np.column_stack([arena.low_objs[:, :3], np.zeros(len(arena.low_objs)), arena.low_objs[:, 3]])] if len(arena.low_objs) else []
        others = np.nonzero(swarm.phase != 0)[0]
        if len(others):
            zb = swarm.z[others] - swarm.cfg.drone.body_height / 2
            zt = swarm.z[others] + swarm.cfg.drone.body_height / 2
            landed = (swarm.phase[others] == LANDED) | (swarm.phase[others] == CRASHED)
            zb = np.where(landed, 0.0, zb)
            zt = np.where(landed, swarm.cfg.drone.landed_height, zt)
            objs.append(np.column_stack([swarm.p[others], np.full(len(others), swarm.cfg.drone.radius * 0.8), zb, zt]))
            other_ids = others
        else:
            other_ids = np.zeros(0, int)
        nlow = len(arena.low_objs)
        Ob = np.vstack(objs) if objs else np.zeros((0, 5))
        rows = np.full((Rn, self.nrows), np.inf)
        hit_kind = np.zeros((Rn, self.nrows), int)   # 0 wall-like, 1 net, 2 object, 3 floor
        # tall hits apply to all rows
        rows[:] = t_tall[:, None]
        hit_kind[:] = kind[:, None]
        if len(Ob):
            dq = np.linalg.norm(P[:, None, :] - Ob[None, :, :2], axis=2) - Ob[None, :, 2]   # (n,Q)
            if len(other_ids):
                dq[:, nlow:][idx[:, None] == other_ids[None, :]] = np.inf             # own body
            pd, pq = np.nonzero(dq < rmax)
            if len(pd):
                ray = (pd[:, None] * nb + np.arange(nb)[None, :]).ravel()
                q = np.repeat(pq, nb)
                to = _ray_circle_pairs(O[ray], D[ray], Ob[q, :3])
                fin = np.isfinite(to)
                ray, q, to = ray[fin], q[fin], to[fin]
                zr = zc[ray // nb]
                hw = self.zone / 2
                for r in range(self.nrows):
                    e = E[ray, r]
                    lo = zr + to * np.tan(e - hw)
                    hi = zr + to * np.tan(e + hw)
                    ov = np.minimum(hi, Ob[q, 4]) - np.maximum(lo, Ob[q, 3])
                    frac = ov / np.maximum(hi - lo, 1e-6)
                    ok = frac >= 0.3
                    if not ok.any():
                        continue
                    col = np.full(Rn, np.inf)
                    np.minimum.at(col, ray[ok], to[ok])
                    better = col < rows[:, r]
                    rows[better, r] = col[better]
                    hit_kind[better, r] = 2
        # floor and ceiling (zone centre ray); t is horizontal distance
        zc_r = np.repeat(zc, nb)
        ceil = (self.cfg.get("tilt") or {}).get("ceiling_height")
        fmode = floor_detect_mode(self.cfg)
        with np.errstate(divide="ignore"):
            for r in range(self.nrows):
                e = E[:, r]
                if fmode != "pass":      # "pass": the floor neither returns nor hides what is behind it
                    down = e < -1e-6
                    tf = np.where(down, zc_r / np.tan(np.where(down, -e, 1.0)), np.inf)
                    better = tf < rows[:, r]
                    rows[better, r] = tf[better]
                    hit_kind[better, r] = 3
                if ceil is not None:
                    up = e > 1e-6
                    tc = np.where(up, np.maximum(ceil - zc_r, 0.0) / np.tan(np.where(up, e, 1.0)), np.inf)
                    better = tc < rows[:, r]
                    rows[better, r] = tc[better]
                    hit_kind[better, r] = 4
        # ---- detection + noise on slant range
        slant = rows / np.cos(E)
        d = slant
        pmax, p0 = c.p_max, c.p_at_max
        ramp = np.clip((d - c.p_full_range) / max(c.max_range - c.p_full_range, 1e-6), 0, 1)
        pdet = pmax - (pmax - p0) * ramp
        ci = np.broadcast_to(np.clip(cos_inc, 0.05, 1.0)[:, None], hit_kind.shape)
        # floor and ceiling hits: a "grazing" floor and the ceiling (no flight data) follow the wall grazing law,
        # incidence from |sin e|; "full" detects both like a wall seen head-on; a "block" floor never returns
        graze = hit_kind <= 1
        if fmode != "full":
            graze = graze | (hit_kind == 4)
        if fmode == "grazing":
            graze = graze | (hit_kind == 3)
        ci = np.where(graze & (hit_kind >= 3), np.clip(np.abs(np.sin(E)), 0.05, 1.0), ci)
        pdet = np.where(graze, pdet * ci ** c.grazing_exp, pdet)
        if fmode == "block":
            pdet = np.where(hit_kind == 3, 0.0, pdet)
        pdet = np.where(hit_kind == 1, pdet * self.cfg.arena.net_detect_prob, pdet)
        pdet = np.where(np.isfinite(d) & (d <= c.max_range), pdet, 0.0)
        det = rng.random(pdet.shape) < pdet
        # grazing spread: zone footprint along an inclined wall
        tan_inc = np.sqrt(np.maximum(1 - ci ** 2, 0)) / ci
        dfin = np.where(np.isfinite(d), d, 0.0)
        spread = np.where(graze, np.minimum(dfin * tan_inc * self.zone / 2, 0.5), 0.0)
        sigma = c.noise_a + c.noise_b * np.where(np.isfinite(d), d, 0) + spread / 2
        eps = rng.normal(size=d.shape)
        meas = np.where(det, d - spread / 2 + sigma * eps, np.nan)
        # the footprint term is the same for every row of a column on a vertical wall, so the row agreement
        # test sees only the range noise (and the full error of outliers)
        agree = np.where(det, d - spread / 2 + (c.noise_a + c.noise_b * dfin) * eps, np.nan)
        out = rng.random(d.shape) < c.outlier_p
        meas = np.where(out, rng.uniform(0.1, c.max_range, d.shape), meas)
        agree = np.where(out, meas, agree)
        agree = np.where(meas > c.max_range, np.nan, agree)
        meas = np.where(meas > c.max_range, np.nan, meas)
        rows_m = meas.reshape(n, nb, self.nrows)
        med, rmin = _nan_median_min(rows_m)
        col, clear = firmware_columns(rows_m, agree.reshape(rows_m.shape), c)
        kind = np.where(np.isfinite(meas) & ~out, hit_kind, -1).reshape(n, nb, self.nrows)
        floor_rows = np.sum(kind >= 3, axis=-1)
        # kind: what each returned row hit (0 wall/pillar, 1 net, 2 low object or drone, 3 floor, 4 ceiling, -1 none
        # or outlier); floor_rows: rows per column that returned the floor or ceiling
        return {"rows": rows_m, "med": med, "rowmin": rmin, "t": swarm.t, "idx": idx,
                "kind": kind, "floor_rows": floor_rows, "map": col, "map_clear": clear}


def firmware_columns(rows, agree, tof):
    """The drone's column rule (urex-nanoslam components/nanoslam/scan.c, scan_reduce_frame).

    rows: (..., R) ranges of the centre rows, nan = no target. agree: the ranges used for the row
    agreement test. Returns (range or nan, clear): clear marks columns where enough rows saw nothing
    within the cut and none saw a hit. A column that is neither tells the map nothing.
    """
    hit = np.isfinite(rows) & (rows >= tof.min_valid) & (rows <= tof.slam_cutoff)
    beyond = ~np.isfinite(rows) | (rows > tof.slam_cutoff)
    n = hit.sum(axis=-1)
    hi = np.where(hit, agree, -np.inf).max(axis=-1)
    lo = np.where(hit, agree, np.inf).min(axis=-1)
    ok = (n >= tof.map_min_rows) & (hi - lo <= tof.row_spread)
    med, _ = _nan_median_min(np.where(hit, rows, np.nan))
    return np.where(ok, med, np.nan), (n == 0) & (beyond.sum(axis=-1) >= tof.map_min_rows)


FLOOR_DETECT_MODES = ("pass", "block", "grazing", "full")


def floor_detect_mode(cfg):
    """tilt.floor_detect: pass (default, fits the flight data), block, grazing or full (see config.py).

    The older boolean tilt.floor_grazing is still read when a config sets it and leaves floor_detect at its
    default: true -> grazing, false -> full.
    """
    t = cfg.get("tilt") or {}
    mode = t.get("floor_detect") or "pass"
    legacy = t.get("floor_grazing")
    if legacy is not None and mode == "pass":
        mode = "grazing" if legacy else "full"
    if mode not in FLOOR_DETECT_MODES:
        raise ValueError(f"tilt.floor_detect must be one of {FLOOR_DETECT_MODES}, not {mode!r}")
    return mode


def _nan_median_min(x):
    """Median and min over the last axis ignoring NaN (fast for small last axis)."""
    s = np.sort(x, axis=-1)                      # NaN sorted last
    k = np.sum(~np.isnan(x), axis=-1)
    lo = np.clip((k - 1) // 2, 0, x.shape[-1] - 1)
    hi = np.clip(k // 2, 0, x.shape[-1] - 1)
    a = np.take_along_axis(s, lo[..., None], -1)[..., 0]
    b = np.take_along_axis(s, hi[..., None], -1)[..., 0]
    med = np.where(k > 0, 0.5 * (a + b), np.nan)
    mn = np.where(k > 0, s[..., 0], np.nan)
    return med, mn


def _ray_seg_pairs(O, D, S):
    """Elementwise ray/segment intersection for paired arrays (K,2),(K,2),(K,4)."""
    E = S[:, 2:4] - S[:, 0:2]
    w = S[:, 0:2] - O
    denom = D[:, 0] * E[:, 1] - D[:, 1] * E[:, 0]
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (w[:, 0] * E[:, 1] - w[:, 1] * E[:, 0]) / denom
        u = (w[:, 0] * D[:, 1] - w[:, 1] * D[:, 0]) / denom
    ok = (np.abs(denom) > 1e-12) & (t > 1e-6) & (u >= 0) & (u <= 1)
    return np.where(ok, t, np.inf)


def _ray_circle_pairs(O, D, C):
    oc = O - C[:, 0:2]
    b = np.sum(oc * D, axis=1)
    cc = np.sum(oc * oc, axis=1) - C[:, 2] ** 2
    disc = b * b - cc
    sq = np.sqrt(np.maximum(disc, 0))
    t1 = -b - sq
    t2 = -b + sq
    t = np.where(t1 > 1e-6, t1, np.where(t2 > 1e-6, 1e-6, np.inf))
    return np.where(disc >= 0, t, np.inf)


class Camera:
    """Forward camera pitched down; AprilTag detection model."""

    def __init__(self, cfg, arena):
        c = cfg.camera
        self.cfg = cfg
        self.hfov = 2 * math.atan(c.width / 2 / c.fx)
        self.vfov = 2 * math.atan(c.height / 2 / c.fy)
        self.px_th = c.px_per_decimate * c.decimate
        self.faces = self._tag_faces(arena)

    def _tag_faces(self, arena):
        m = arena.marker
        s = m["tag_size"]
        h = m["height"]
        fp = m["footprint"]
        faces = []   # target_id, cx, cy, cz, nx, ny, nz, u1(3), u2(3)
        for t in arena.targets:
            if m["tag_faces"] in ("top", "both"):
                faces.append([t.id, t.x, t.y, h, 0, 0, 1, 1, 0, 0, 0, 1, 0])
            if m["tag_faces"] in ("sides", "both"):
                zc = max(h / 2, s / 2 + 0.02)
                for nx, ny in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    faces.append([t.id, t.x + nx * fp / 2, t.y + ny * fp / 2, zc, nx, ny, 0, -ny, nx, 0, 0, 0, 1])
        return np.array(faces, float) if faces else np.zeros((0, 13))

    def footprint_radius(self, speed=0.0, alt=None):
        """Horizontal distance band (near, far) on the floor where a top tag decodes."""
        c = self.cfg.camera
        alt = self.cfg.drone.flight_alt if alt is None else alt
        zrel = alt - self.cfg.arena.marker["height"]
        s = self.cfg.arena.marker["tag_size"]
        pitch = math.radians(c.pitch_deg)
        best = (0.0, 0.0)
        xs = np.linspace(0.02, 3.0, 300)
        ok = []
        for x in xs:
            r = math.hypot(x, zrel)
            # view elevation angle below horizontal
            el = math.atan2(zrel, x)
            if abs(el - pitch) > self.vfov / 2 - 0.05:
                ok.append(False)
                continue
            cosn = zrel / r                      # angle to tag normal (up)
            px_short = c.fx * s * cosn / r
            blur = c.fx * speed * c.exposure_s / r
            ok.append(px_short >= self.px_th + c.blur_gain * blur)
        ok = np.array(ok)
        if ok.any():
            best = (float(xs[ok].min()), float(xs[ok].max()))
        return best

    def detect(self, arena, swarm, idx, rng):
        """Return list of (drone_i, target_id, rel_xy_body (2,), range)."""
        c = self.cfg.camera
        F = self.faces
        if len(F) == 0 or len(idx) == 0:
            return []
        out = []
        pitch = math.radians(c.pitch_deg)
        for i in idx:
            if swarm.phase[i] not in (AIR, LANDING, TAKEOFF) or swarm.z[i] < 0.2:
                continue
            yaw = swarm.yaw[i]
            cam = np.array([swarm.p[i, 0] + 0.05 * math.cos(yaw), swarm.p[i, 1] + 0.05 * math.sin(yaw), swarm.z[i]])
            fwd = np.array([math.cos(pitch) * math.cos(yaw), math.cos(pitch) * math.sin(yaw), -math.sin(pitch)])
            right = np.array([math.sin(yaw), -math.cos(yaw), 0.0])
            down = np.cross(fwd, right)
            dvec = F[:, 1:4] - cam
            r = np.linalg.norm(dvec, axis=1)
            near = r < c.max_range
            if not near.any():
                continue
            dn = dvec / r[:, None]
            zf = dvec @ fwd
            xi = np.arctan2(dvec @ right, zf)
            yi = np.arctan2(dvec @ down, zf)
            s = arena.marker["tag_size"]
            half_ang = np.arctan2(s / 2, r)
            infov = (zf > 0) & (np.abs(xi) < self.hfov / 2 - half_ang) & (np.abs(yi) < self.vfov / 2 - half_ang)
            facing = np.sum(F[:, 4:7] * (-dvec), axis=1) > 0
            u1 = F[:, 7:10]
            u2 = F[:, 10:13]
            p1 = np.sqrt(np.maximum(1 - np.sum(u1 * dn, axis=1) ** 2, 0))
            p2 = np.sqrt(np.maximum(1 - np.sum(u2 * dn, axis=1) ** 2, 0))
            px_short = c.fx * s * np.minimum(p1, p2) / r
            v3 = np.array([swarm.v[i, 0], swarm.v[i, 1], 0.0])
            vperp = np.linalg.norm(v3[None, :] - (dn @ v3)[:, None] * dn, axis=1)
            blur = c.fx * vperp * c.exposure_s / r
            th = self.px_th + c.blur_gain * blur
            cand = near & infov & facing & (px_short > th - 3)
            if not cand.any():
                continue
            k = np.nonzero(cand)[0]
            los = arena.los(np.repeat(swarm.p[i][None], len(k), 0), F[k, 1:3])
            p = c.p_detect_max / (1 + np.exp(-(px_short[k] - th[k]) / 1.0))
            hit = los & (rng.random(len(k)) < p)
            seen = set()
            for kk in k[hit]:
                tid = int(F[kk, 0])
                if tid in seen:
                    continue
                seen.add(tid)
                t = arena.targets[tid]
                rel_w = np.array([t.x, t.y]) - swarm.p[i]
                rng_h = float(np.linalg.norm(rel_w))
                rel_b = G.rotate(rel_w, -yaw)
                rel_b = rel_b + rng.normal(0, c.rel_noise_a + c.rel_noise_b * rng_h, 2)
                out.append((int(i), tid, rel_b, rng_h))
        return out


class UWB:
    def __init__(self, cfg):
        self.cfg = cfg
        self.anchors = np.array(cfg.uwb.anchors, float) if cfg.uwb.anchors else np.zeros((0, 3))
        self.rr = 0

    def measure(self, arena, swarm, i, landed_anchor_info, rng):
        """Ranges for drone i to static anchors + landed drones.

        landed_anchor_info: list of (drone_j, est_xy) for landed drones advertising themselves.
        Returns list of (anchor_xyz_believed (3,), range, sigma).
        """
        u = self.cfg.uwb
        out = []
        pos3 = np.array([swarm.p[i, 0], swarm.p[i, 1], swarm.z[i]])
        anchors_true = [(a, a, u.sigma_los) for a in self.anchors]
        if u.landed_drones_as_anchors:
            for j, est in landed_anchor_info:
                if j == i:
                    continue
                tru = np.array([swarm.p[j, 0], swarm.p[j, 1], 0.05])
                bel = np.array([est[0], est[1], 0.05])
                anchors_true.append((tru, bel, math.hypot(u.sigma_los, u.landed_anchor_extra_sigma)))
        for tru, bel, sig in anchors_true:
            d = float(np.linalg.norm(pos3 - tru))
            if d > u.max_range:
                continue
            nw = int(arena.walls_crossed(pos3[None, :2], np.asarray(tru)[None, :2])[0])
            if nw and rng.random() < 1 - (1 - u.nlos_drop_p) ** nw:
                continue
            bias = sum(rng.exponential(u.nlos_bias_per_wall) for _ in range(nw))
            noise = rng.normal(0, sig + (u.nlos_sigma if nw else 0.0))
            out.append((np.asarray(bel, float), d + bias + noise, sig))
        return out
