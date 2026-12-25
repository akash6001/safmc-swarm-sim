"""The localisation the drones actually flew in the Vicon room (17-18 Dec 2026).

Python version of the ESP32 code in urex-nanoslam, branch localisation-tests, commit fc632ac:
  components/localisation  mcl.c, ndt.c, icp_map.c, loc_init.c, loc_gate.c, wall_heading.c, head_logic.c
  main/loc_task.c          scan timing, first fix in the hover, the vision stream sent to PX4
Constants are the firmware's, not fitted here. tests/test_firmware_loc.py compares the matchers with the
compiled C code when it is available.

What differs from the simulator's own mcl / amcl / icp_map (mcl.py, others.py):
  * a scan is 5 ring snapshots over 400 ms, and there is one match per scan;
  * the first fix comes from 5 scans stacked in the first hover, 3 s after it settles;
  * matches pass a gate (0.3 m / 10 deg from the guess) before they are used;
  * accepted fixes are streamed to PX4 and pull its own estimate (px4_fuse). The odometry the particle
    filter predicts with is that same estimate, so a filter that sticks along a wall drags PX4 back, which
    makes the filter stick more. That loop caused the 18 Dec runaways at T2.

Frames: the firmware works in north-east-down with clockwise yaw. Here that is the sim frame with y and yaw
negated ("ned"), and the map may sit at any pose in it (map_T_ned).
"""
from __future__ import annotations

import math
import struct
from collections import deque
from dataclasses import dataclass, field as dfield

import numpy as np
from scipy.spatial import cKDTree

from .. import geometry as G
from .base import Localiser

SCAN_S, FRAMES = 0.4, 5
MIN_POINTS, MAX_POINTS = 12, 320
MIN_RANGE, MAX_RANGE = 0.30, 2.5
NDT_SHIFT = np.array([[0, 0], [.5, 0], [0, .5], [.5, .5]])
D2R = math.pi / 180


def flip(p):
    """sim (x, y, yaw) <-> north-east-down (x, y, yaw)."""
    p = np.asarray(p, float)
    return p * np.array([1.0, -1.0, -1.0]) if p.shape[-1] == 3 else p * np.array([1.0, -1.0])


# ------------------------------------------------------------------------------------------ maps
_HDR = struct.Struct("<4sHHfffHHIfII")


@dataclass
class FwMap:
    kind: str                 # ndt | icp | field
    res: float
    x0: float
    y0: float
    w: int
    h: int
    cells: np.ndarray = None  # ndt (n,5) mean_x, mean_y, info_xx, info_xy, info_yy
    grids: np.ndarray = None  # ndt (4,h,w) index or -1
    points: np.ndarray = None # icp (n,4) x, y, normal
    field: np.ndarray = None  # field (h,w) 0..1
    tree: object = None


def read_blob(path):
    """Read a LOCM map file as flashed to the drone (laptop/localisation/map_blob.py)."""
    b = open(path, "rb").read()
    magic, ver, kind, res, x0, y0, w, h, n, _, plen, _ = _HDR.unpack_from(b)
    p = b[_HDR.size:]
    if magic != b"LOCM" or ver != 1 or plen != len(p):
        raise ValueError(f"{path}: not a version-1 LOCM map")
    m = FwMap({1: "ndt", 2: "icp", 3: "field"}[kind], res, x0, y0, w, h)
    if kind == 1:
        m.cells = np.frombuffer(p, "<f4", n * 5).reshape(n, 5).astype(float)
        m.grids = np.frombuffer(p, "<i2", 4 * w * h, n * 20).reshape(4, h, w).astype(int)
    elif kind == 2:
        m.points = np.frombuffer(p, "<f4", n * 4).reshape(n, 4).astype(float)
        m.tree = cKDTree(m.points[:, :2])
    else:
        m.field = np.frombuffer(p, np.uint8, w * h).reshape(h, w) / 255.0
    return m


def wall_points(walls, step=0.03):
    """Points along both faces of the prior walls, in ned."""
    out = []
    for w in walls:
        a, b = np.array([w.x0, w.y0]), np.array([w.x1, w.y1])
        L = float(np.linalg.norm(b - a))
        u = (b - a) / max(L, 1e-9)
        nrm = np.array([-u[1], u[0]]) * w.t / 2
        s = np.arange(0, L + step / 2, step)[:, None] * u
        out += [a + s + nrm, a + s - nrm]
    return flip(np.vstack(out))


def build_map(kind, pts):
    """Map from points, with the laptop tools' settings (0.5 m NDT cells, 0.05 m field)."""
    lo, hi = pts.min(0), pts.max(0)
    if kind == "field":
        res, sigma, margin = 0.05, 0.1, 0.5
        org = np.floor(lo / res) * res - margin
        w, h = (np.ceil((hi - org + margin) / res)).astype(int) + 1
        gx, gy = np.meshgrid(org[0] + (np.arange(w) + .5) * res, org[1] + (np.arange(h) + .5) * res)
        d, _ = cKDTree(pts).query(np.c_[gx.ravel(), gy.ravel()])
        v = np.where(d < margin, np.round(255 * np.exp(-.5 * (d / sigma) ** 2)), 0) / 255
        return FwMap("field", res, org[0], org[1], int(w), int(h), field=v.reshape(h, w))
    tree = cKDTree(pts)
    if kind == "icp":
        rows = []
        for p in pts:
            q = pts[tree.query_ball_point(p, 0.35)]
            ev, V = np.linalg.eigh(np.cov(q.T)) if len(q) >= 4 else (np.array([1., 1.]), np.eye(2))
            rows.append([*p, *(V[:, 0] if ev[1] > 1e-8 and ev[0] < 0.2 * ev[1] else (0, 0))])
        rows = np.array(rows)
        return FwMap("icp", 0.25, *lo, 0, 0, points=rows, tree=cKDTree(rows[:, :2]))
    res = 0.5
    org = (np.floor(lo / res) - 1) * res
    w, h = (np.floor((hi - org) / res).astype(int) + 2)
    cells, grids = [], np.full((4, h, w), -1)
    for k, sh in enumerate(NDT_SHIFT):
        ij = np.floor((pts - org - sh * res) / res).astype(int)
        for key in np.unique(ij, axis=0):
            q = pts[(ij == key).all(1)]
            if len(q) < 4 or (key < 0).any():
                continue
            ev, V = np.linalg.eigh(np.cov(q.T))
            ev = np.maximum(ev, max(0.02 * ev[1], 0.02 ** 2))       # keep thin walls invertible
            I = V @ np.diag(1 / ev) @ V.T
            grids[k, key[1], key[0]] = len(cells)
            cells.append([*q.mean(0), I[0, 0], I[0, 1], I[1, 1]])
    return FwMap("ndt", res, org[0], org[1], int(w), int(h), cells=np.array(cells), grids=grids)


# ------------------------------------------------------------------------------------- matchers
@dataclass
class Match:
    pose: np.ndarray
    status: str = "ok"
    score: float = 0.0
    cov: np.ndarray = dfield(default_factory=lambda: np.eye(3))

    @property
    def accept(self):
        return self.status == "ok"


def _finish_cov(c):
    c = 0.5 * (c + c.T)
    k = np.arange(3)
    c[k, k] = np.maximum(np.nan_to_num(c[k, k]), [0.03 ** 2, 0.03 ** 2, 0.0175 ** 2])
    return c


def _gn_step(pose, d):
    n = math.hypot(d[0], d[1])
    if n > 0.10:
        d[:2] *= 0.10 / n
    d[2] = min(max(d[2], -0.05), 0.05)
    pose[:2] += d[:2]
    pose[2] = float(G.wrap(pose[2] + d[2]))
    return math.hypot(d[0], d[1]) < 1e-4 and abs(d[2]) < 1e-4


def _cond2(H):
    ev = np.linalg.eigvalsh(H[:2, :2])
    return ev[0] / ev[1] if ev[1] > 0 else 0.0


def _cells_at(m, W):
    """For points W (n,2): (point index, cell index) of every shifted cell that contains one."""
    pi, ci = [], []
    for k in range(4):
        ij = np.floor((W - [m.x0, m.y0]) / m.res - NDT_SHIFT[k]).astype(int)
        ok = np.nonzero((ij >= 0).all(1) & (ij[:, 0] < m.w) & (ij[:, 1] < m.h))[0]
        c = m.grids[k, ij[ok, 1], ij[ok, 0]]
        pi.append(ok[c >= 0])
        ci.append(c[c >= 0])
    return np.concatenate(pi), np.concatenate(ci)


def ndt_match(m, B, guess):
    out = Match(np.array(guess, float))
    n = len(B)
    if n < MIN_POINTS:
        out.status = "too_few_points"
        return out
    pose, H, conv = out.pose, None, False

    def world():
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return np.column_stack([pose[0] + c * B[:, 0] - s * B[:, 1], pose[1] + s * B[:, 0] + c * B[:, 1]]), c, s

    def maha(W, p, c):
        q = W[p] - m.cells[c, :2]
        I = m.cells[c, 2:]
        return q, I, q[:, 0] ** 2 * I[:, 0] + 2 * q[:, 0] * q[:, 1] * I[:, 1] + q[:, 1] ** 2 * I[:, 2]

    for _ in range(30):
        W, c, s = world()
        p, ci = _cells_at(m, W)
        if len(np.unique(p)) < 3:
            H = None
            break
        q, I, d2 = maha(W, p, ci)
        w = np.exp(-0.5 * d2)
        w[w < 1e-6] = 0
        J = np.zeros((len(p), 2, 3))
        J[:, 0, 0] = J[:, 1, 1] = 1
        J[:, 0, 2] = -s * B[p, 0] - c * B[p, 1]
        J[:, 1, 2] = c * B[p, 0] - s * B[p, 1]
        M = np.stack([np.stack([I[:, 0], I[:, 1]], -1), np.stack([I[:, 1], I[:, 2]], -1)], 1)
        JtI = np.einsum("nki,nkj->nij", J, M) * w[:, None, None]
        H = np.einsum("nik,nkj->ij", JtI, J)
        g = np.einsum("nik,nk->i", JtI, q)
        if _gn_step(pose, -np.linalg.solve(H + 1e-6 * np.eye(3), g)):
            conv = True
            break
    W, _, _ = world()
    p, ci = _cells_at(m, W)
    inl = len(np.unique(p[maha(W, p, ci)[2] < 9.21])) if len(p) else 0
    out.score = inl / n
    if H is not None and abs(np.linalg.det(H)) > 1e-30:
        out.cov = np.linalg.inv(H) / max(out.score, 0.05)
    out.cov = _finish_cov(out.cov)
    out.status = ("low_overlap" if inl < 0.5 * n else "not_converged" if not conv else
                  "unobservable" if H is None or _cond2(H) < 0.1 else "ok")
    return out


def icp_match(m, B, guess):
    out = Match(np.array(guess, float))
    n = len(B)
    if n < MIN_POINTS:
        out.status = "too_few_points"
        return out
    pose, H, conv, s2 = out.pose, None, False, 1.0

    def assoc():
        c, s = math.cos(pose[2]), math.sin(pose[2])
        W = np.column_stack([pose[0] + c * B[:, 0] - s * B[:, 1], pose[1] + s * B[:, 0] + c * B[:, 1]])
        d, k = m.tree.query(W, distance_upper_bound=0.25)
        ok = np.isfinite(d)
        ok[ok] = np.any(m.points[k[ok], 2:] != 0, axis=1)
        N = m.points[k[ok], 2:]
        return ok, N, np.sum(N * (W[ok] - m.points[k[ok], :2]), axis=1), c, s

    for _ in range(30):
        ok, N, e, c, s = assoc()
        if len(e) < 3:
            H = None
            break
        use = np.abs(e) <= np.quantile(np.abs(e), 0.9)
        b, N, e = B[ok][use], N[use], e[use]
        J = np.column_stack([N, N[:, 0] * (-s * b[:, 0] - c * b[:, 1]) + N[:, 1] * (c * b[:, 0] - s * b[:, 1])])
        H = J.T @ J
        s2 = float(e @ e) / (len(e) - 3) if len(e) > 3 else 1.0
        if abs(np.linalg.det(H)) < 1e-30:
            H = None
            break
        if _gn_step(pose, -np.linalg.solve(H, J.T @ e)):
            conv = True
            break
    inl = int(np.sum(np.abs(assoc()[2]) <= 0.10))
    out.score = inl / n
    if H is not None:
        out.cov = np.linalg.inv(H) * s2
    out.cov = _finish_cov(out.cov)
    out.status = ("low_overlap" if inl < 0.5 * n else "not_converged" if not conv else
                  "unobservable" if H is None or _cond2(H) < 1e-3 else "ok")
    return out


class Particles:
    """mcl.c: 200 particles, or 50-400 with KLD sampling and random injection (AMCL)."""

    def __init__(self, m, adaptive, rng):
        self.m, self.adaptive, self.rng = m, adaptive, rng
        self.P = np.zeros((0, 3))
        self.slow = self.fast = 0.0
        self.est = np.zeros(3)

    def reset(self, start, sxy, syaw):
        n = 400 if self.adaptive else 200
        self.P = np.asarray(start) + self.rng.normal(size=(n, 3)) * [sxy, sxy, syaw]
        self.slow = self.fast = 0.0
        self.est = np.array(start, float)

    def field(self, P, B):
        """(n, m) map value under each beam end for each particle."""
        c, s = np.cos(P[:, 2])[:, None], np.sin(P[:, 2])[:, None]
        X = P[:, :1] + c * B[None, :, 0] - s * B[None, :, 1]
        Y = P[:, 1:2] + s * B[None, :, 0] + c * B[None, :, 1]
        i = np.floor((X - self.m.x0) / self.m.res).astype(int)
        j = np.floor((Y - self.m.y0) / self.m.res).astype(int)
        ok = (i >= 0) & (j >= 0) & (i < self.m.w) & (j < self.m.h)
        return np.where(ok, self.m.field[np.where(ok, j, 0), np.where(ok, i, 0)], 0.0)

    def step(self, B, delta):
        sxy = 0.05 + 0.1 * math.hypot(delta[0], delta[1])
        syaw = 0.035 + 0.1 * abs(delta[2])
        self.P = G.compose(self.P, np.asarray(delta) + self.rng.normal(size=self.P.shape) * [sxy, sxy, syaw])
        n = len(B)
        if n < MIN_POINTS:
            return Match(self.est.copy(), "too_few_points")
        k = min(n, 60)
        B = B[(np.arange(k) * n) // k]
        ll = np.log(0.95 * self.field(self.P, B) + 0.05).mean(1)
        w = np.exp(10.0 * (ll - ll.max()))
        w /= w.sum()
        yaw = math.atan2(w @ np.sin(self.P[:, 2]), w @ np.cos(self.P[:, 2]))
        self.est = np.array([w @ self.P[:, 0], w @ self.P[:, 1], yaw])
        D = self.P - self.est
        D[:, 2] = G.wrap(D[:, 2])
        cov = (w[:, None] * D).T @ D
        spread = math.sqrt(cov[0, 0] + cov[1, 1])
        score = float(self.field(self.est[None], B).mean())
        inject = 0.0
        if self.adaptive:
            a = float(np.exp(ll).mean())
            self.slow = a if self.slow == 0 else self.slow + 0.05 * (a - self.slow)
            self.fast = a if self.fast == 0 else self.fast + 0.5 * (a - self.fast)
            if self.fast < 0.5 * self.slow:
                inject = max(0.0, 1 - self.fast / self.slow)
        if self.adaptive or 1.0 / np.sum(w * w) < 0.5 * len(w):
            self._resample(w, inject)
        st = "spread" if spread > 0.15 else "low_overlap" if score < 0.30 else "ok"
        return Match(self.est.copy(), st, score, _finish_cov(cov))

    def _resample(self, w, inject):
        N = 400 if self.adaptive else len(self.P)
        u = (self.rng.random() + np.arange(N)) / N
        Q = self.P[np.minimum(np.searchsorted(np.cumsum(w), u), len(w) - 1)].copy()
        if self.adaptive:
            r = self.rng.random(N) < inject
            Q[r] = self.est + (2 * self.rng.random((r.sum(), 3)) - 1) * [0.5, 0.5, 0.26]
            key = np.column_stack([np.floor(Q[:, :2] / 0.20), np.floor((G.wrap(Q[:, 2]) + math.pi) / 0.1745)])
            first = np.zeros(N, int)
            first[np.unique(key, axis=0, return_index=True)[1]] = 1
            k = np.cumsum(first)
            a = 2.0 / (9.0 * np.maximum(k - 1, 1))
            need = np.where(k <= 1, 50, np.ceil((k - 1) / 0.1 * (1 - a + np.sqrt(a) * 2.33) ** 3))
            stop = np.nonzero(np.arange(1, N + 1) >= np.clip(need, 50, 400))[0]
            Q = Q[:stop[0] + 1] if len(stop) else Q
        self.P = Q


# ----------------------------------------------------------------------------------------- gate
class Gate:
    """loc_gate.c. flow_check: the test against flow-only odometry added after the 18 Dec block flights."""

    def __init__(self, map_T_odom, t, flow_check):
        self.T, self.flow_check = np.array(map_T_odom, float), flow_check
        self.last_ok, self.need, self.good, self.rej_row = t, 1, 0, 0
        self.sending, self.anchor = False, None
        self.accepted = self.rejected = self.sent = 0

    def guess(self, odom):
        return G.compose(self.T, odom)

    def update(self, odom, raw, path, r, t):
        guess = self.guess(odom)
        if self.anchor is None:
            self.anchor = (G.compose(guess, G.inverse(raw)), path, t)
        ok = r.accept
        if ok:
            ok = (math.hypot(*(r.pose[:2] - guess[:2])) <= 0.3 and abs(float(G.wrap(r.pose[2] - guess[2]))) <= 0.1745)
        if ok and self.flow_check:
            A, path0, t0 = self.anchor
            pred = G.compose(A, raw)
            ok = (math.hypot(*(r.pose[:2] - pred[:2])) <= 0.3 + 0.15 * (path - path0)
                  and abs(float(G.wrap(r.pose[2] - pred[2]))) <= 0.0873 + 0.00349 * (t - t0))
        stale = t - self.last_ok > 2.0
        if stale and (not ok or self.sending):
            self.sending, self.good, self.need = False, 0, 2
        if not ok:
            self.rejected += 1
            self.rej_row += 1
            self.good = 0
            return False
        self.accepted += 1
        self.rej_row, self.last_ok = 0, t
        self.T = G.compose(r.pose, G.inverse(odom))
        self.good += 1
        self.sending = self.sending or self.good >= self.need
        self.sent += self.sending
        return self.sending


# --------------------------------------------------------------------------------- PX4's estimate
class Ekf2Vision:
    """How much PX4's EKF2 believes the vision stream: one Kalman gain for position, one for heading.

    The growth rates are read from 14 PX4 logs of the 18 Dec map flights (128-164, estimator_aid_src_ev_pos and
    _ev_yaw): in steady state EKF2 held a position variance of 0.0018 m2 and a heading variance of 0.00035 rad2
    against samples of 0.10 m2 and 0.1024 rad2 at 25 Hz, so Q = P^2 / (R / 25). A 0.5 m disagreement therefore
    moves PX4 by about 0.2 m/s, which is the speed the drones fly at.
    Both start at the vision noise, because EKF2 resets to the first vision sample."""

    Q_POS, Q_YAW = 0.0018 ** 2 / (0.10 / 25), 0.00035 ** 2 / (0.1024 / 25)

    def __init__(self, eva_noise):
        self.eva = eva_noise
        self.pp = self.py = None

    def gains(self, r_pos, r_yaw, dt, hz=25.0):
        r_yaw = max(r_yaw, self.eva ** 2)
        if self.py is None:
            self.pp, self.py = r_pos, r_yaw
        out = []
        for p, q, r in ((self.pp, self.Q_POS, r_pos), (self.py, self.Q_YAW, r_yaw)):
            r = r / (hz * dt)                   # several samples per sim step count as one better one
            p = p + q * dt
            k = p / (p + r)
            out.append((k, (1 - k) * p))
        (kp, self.pp), (ky, self.py) = out
        return kp, ky


class _FeedsPx4(Localiser):
    """Shared: snapshot buffer, flow-only odometry, and the correction of PX4's own estimate."""

    feeds_px4 = True

    def __init__(self, i, cfg, ctx):
        super().__init__(i, cfg, ctx)
        self.raw = np.zeros(3)          # odometry without any vision correction, ned
        self.path = 0.0
        self._prev = None
        self.corr = np.zeros(3)

    def _track(self, odom_ned):
        if self._prev is not None:
            d = G.between(self._prev, odom_ned)
            self.raw = G.compose(self.raw, d)
            self.path += math.hypot(d[0], d[1])
        else:
            self.raw = np.array(odom_ned, float)
        self._prev = np.array(odom_ned, float)

    def _apply(self, sw, i, dxy_ned, dyaw_ned):
        d = flip([dxy_ned[0], dxy_ned[1], dyaw_ned])
        sw.pL[i] += d[:2]
        sw.yawL[i] = float(G.wrap(sw.yawL[i] + d[2]))
        sw.dpsi[i] = float(G.wrap(sw.dpsi[i] + d[2]))    # the estimate moves, the drone does not (yet)
        self._prev = flip(sw.odom_pose(i))


# ---------------------------------------------------------------------------------- map methods
class FirmwareMap(_FeedsPx4):
    """fw_mcl | fw_amcl | fw_icp | fw_ndt: loc_task.c around one matcher."""

    def __init__(self, method, i, cfg, ctx, init_pose, fmap=None, start_in_map=None):
        super().__init__(i, cfg, ctx)
        f = cfg.firmware
        self.name, self.method = "fw_" + method, method
        self.rng = np.random.default_rng((cfg.seed * 7919 + i * 104729 + 17) % (2 ** 32))
        self.map = fmap if fmap is not None else ctx.firmware_map(method)
        self.start = np.array(start_in_map if start_in_map is not None else flip(init_pose), float)
        # sim world <-> map: the start box is at init_pose in one and at self.start in the other
        self.map_T_ned = G.compose(self.start, G.inverse(flip(init_pose)))
        self.pf = Particles(self.map, method == "amcl", self.rng) if method in ("mcl", "amcl") else None
        self.flow_check = bool(f.flow_check)
        self.ekf = Ekf2Vision(f.eva_noise)
        self.gate = None
        self.snaps = deque(maxlen=int(math.ceil(SCAN_S * cfg.sim.tof_hz)) + 1)
        self.next_scan = None
        self.air_since = None
        self.stack = []
        self.prev_scan_odom = None
        self.odom_at_arm = None
        self.fix = None
        self.stats.update(init="none", sent=0)

    # ---- scan
    def _body(self, odom):
        """Five snapshots over the last 400 ms as body points (ned: x forward, y right) at `odom`."""
        s = list(self.snaps)
        pick = s if len(s) <= FRAMES else [s[k] for k in np.linspace(len(s) - 1 - (len(s) - 1) * 0.8, len(s) - 1, FRAMES).round().astype(int)]
        out = [G.transform_points(G.between(odom, o), pts) for o, pts in pick if len(pts)]
        return np.vstack(out)[:MAX_POINTS] if out else np.zeros((0, 2))

    def _match(self, B, guess, delta):
        self.work["pf_beam" if self.pf else "beam"] += len(B) * (min(60, len(B)) if self.pf else 30)
        if self.pf:
            return self.pf.step(B, delta)
        return (ndt_match if self.method == "ndt" else icp_match)(self.map, B, guess)

    def _init_search(self, odom):
        """loc_init.c on the 5 stacked scans, around the start box moved by odometry since arming."""
        pts = []
        for o, B in self.stack:
            room = MAX_POINTS // FRAMES
            step = max(1, math.ceil(len(B) / room))
            pts.append(G.transform_points(G.between(odom, o), B[::step]) if len(B) else np.zeros((0, 2)))
        B = np.vstack(pts)
        prior = G.compose(self.start, G.between(self.odom_at_arm, odom))
        if self.pf:
            self.pf.reset(prior, 0.25, 10 * D2R)
            for _ in range(10):
                r = self.pf.step(B, np.zeros(3))
            return r if r.accept else None
        xy = [0.0] if self.method == "ndt" else np.arange(-2, 3) * 0.2
        ya = np.arange(-2, 3) if self.method == "ndt" else np.arange(-4, 5)
        best = None
        for a in ya:
            for dx in xy:
                for dy in xy:
                    r = self._match(B, prior + [dx, dy, a * 2.5 * D2R], None)
                    if r.accept and (best is None or r.score > best.score):
                        best = r
        return best

    def on_scan(self, t, odom, med, alt):
        o = flip(odom)
        ok = np.isfinite(med) & (med >= MIN_RANGE) & (med <= MAX_RANGE)
        a = self.ctx.beam_ang[ok]
        pts = self.ctx.beam_origin[ok] + med[ok, None] * np.column_stack([np.cos(a), np.sin(a)])
        self.snaps.append((o, flip(pts) if len(pts) else np.zeros((0, 2))))
        if self.odom_at_arm is None:
            self.odom_at_arm, self.next_scan = o, t + SCAN_S
        if alt >= self.cfg.drone.flight_alt - 0.05:
            self.air_since = t if self.air_since is None else self.air_since
        if t < self.next_scan - 1e-6:
            return
        self.next_scan = t + SCAN_S
        delta = G.between(self.prev_scan_odom, o) if self.prev_scan_odom is not None else np.zeros(3)
        self.prev_scan_odom = o
        B = self._body(o)
        if self.gate is None:
            if self.air_since is None or t - self.air_since < 3.0:
                return
            self.stack.append((o, B))
            if len(self.stack) < FRAMES:
                return
            r = self._init_search(o)
            self.stack = []
            self.stats["init"] = "ok" if r else "failed"
            if r:
                self.gate = Gate(G.compose(r.pose, G.inverse(o)), t, self.flow_check)
            return
        r = self._match(B, self.gate.guess(o), delta)
        send = self.gate.update(o, self.raw, self.path, r, t)
        self.stats["updates" if send else "rejects"] += 1
        self.stats["last"] = r.status
        if self.pf and self.gate.rej_row and self.gate.rej_row % self.RESEED_AFTER == 0:
            self.pf.reset(self.gate.guess(o), 0.15, 0.0524)
        if send:
            self.stats["sent"] += 1
            self.fix = (r.pose.copy(), self.raw.copy(), t, r.cov)

    RESEED_AFTER = 5

    # ---- PX4
    def px4_fuse(self, sw, i, dt):
        """The 25 Hz vision stream: the last fix carried forward on flow and gyro, fused by EKF2."""
        self._track(flip(sw.odom_pose(i)))
        if self.fix is None or not sw.airborne[i]:
            return
        pose, raw0, t0, cov = self.fix
        age = sw.t - t0
        if age > 10.0:
            return
        ev = G.compose(pose, G.between(raw0, self.raw))
        odom = self._prev
        if self.ekf.py is None:                     # first sample: EKF2 takes the map frame
            self._set_map_T_L(G.compose(ev, G.inverse(odom)))
        kp, ky = self.ekf.gains(10 * max(cov[0, 0], cov[1, 1], 0.01) + (0.05 * age) ** 2,
                                10 * max(cov[2, 2], 0.035 ** 2) + (0.01 * age) ** 2, dt)
        now = G.compose(self.map_T_L, odom)
        e = ev - now
        c, s = math.cos(self.map_T_L[2]), math.sin(self.map_T_L[2])
        dx, dy = kp * e[0], kp * e[1]
        self._apply(sw, i, (c * dx + s * dy, -s * dx + c * dy), ky * float(G.wrap(e[2])))

    # ---- frames: PX4's pose in the map is map_T_L (+) odom; behaviour code sees it in the sim world
    map_T_L = None

    def _set_map_T_L(self, T):
        self.map_T_L = T
        w = G.compose(G.inverse(self.map_T_ned), T)
        self.T = flip(w)

    def set_estimate(self, est, odom):
        super().set_estimate(est, odom)
        if self.map_T_L is not None:
            self.map_T_L = G.compose(self.map_T_ned, flip(self.T))
        if self.gate is not None:                   # hybrid hands over: start again from that pose
            o = flip(odom)
            self.gate.T = G.compose(self.map_T_ned, flip(self.T))
            self.gate.anchor, self.fix = None, None
            if self.pf:
                self.pf.reset(self.gate.guess(o), 0.15, 0.0524)


# --------------------------------------------------------------------------------- wall heading
def wall_segment(rng, ang):
    """wh_segment(): direction [deg, clockwise, mod 180] of a straight wall in one sensor's 8 columns, or None.
    rng: 8 radial column ranges; ang: their angle from the sensor axis, clockwise."""
    ok = np.isfinite(rng) & (rng >= 0.3) & (rng <= 2.5)
    if ok.sum() < 5:
        return None
    p = np.column_stack([rng[ok] * np.cos(ang[ok]) + 0.037, rng[ok] * np.sin(ang[ok])])
    best, n = None, len(p)
    for i in range(n):
        for j in range(i + 1, n):
            d = p[j] - p[i]
            L = math.hypot(*d)
            if L < 0.05:
                continue
            m = np.abs((p - p[i]) @ np.array([-d[1], d[0]]) / L) < 0.03
            if best is None or m.sum() > best.sum():
                best = m
    if best is None or best.sum() < 5:
        return None
    q = p[best] - p[best].mean(0)
    ev, V = np.linalg.eigh(q.T @ q)
    if math.sqrt(max(ev[0], 0) / len(q)) > 0.02 or np.ptp(q @ V[:, 1]) < 0.3:
        return None
    return math.degrees(math.atan2(V[1, 1], V[0, 1])) % 180


def _w180(a):
    return (a + 90) % 180 - 90


class FirmwareHeading(_FeedsPx4):
    """fw_heading: wall_heading.c + head_logic.c. Walls seen in the first hover become heading references;
    later walls pull a gyro-integrated heading towards them, and PX4 fuses that heading only."""

    name = "fw_heading"

    def __init__(self, i, cfg, ctx):
        super().__init__(i, cfg, ctx)
        self.ekf = Ekf2Vision(cfg.firmware.eva_noise_heading)
        self.psi = None                     # gyro heading, deg clockwise
        self.clusters, self.refs = [], []
        self.c = self.rate = 0.0
        self.air_since, self.home = None, None
        self.running = False
        self.t_last = self.t_match = None

    def on_scan(self, t, odom, med, alt):
        if alt < self.cfg.drone.flight_alt - 0.05:
            if self.running:
                self.refs = []              # landing: nothing more is used or sent
            return
        if self.air_since is None:
            self.air_since, self.home = t, np.array(odom[:2])
        if not self.running and np.linalg.norm(odom[:2] - self.home) > 0.15 and t - self.air_since > 1.0:
            self._finish(t)
        psi = math.degrees(self.raw[2])
        half = self.ctx.beam_ang.reshape(8, 8)
        for k in range(8):
            axis = math.atan2(np.sin(half[k]).mean(), np.cos(half[k]).mean())
            d = wall_segment(med[k * 8:k * 8 + 8], -np.asarray(G.wrap(half[k] - axis)))
            if d is None:
                continue
            d = d - math.degrees(axis) + psi
            if not self.running:
                if t - self.air_since >= 0.5:
                    self._seed(d)
            elif self.refs:
                self._observe(t, d)

    def _seed(self, d):
        s, c = math.sin(2 * d * D2R), math.cos(2 * d * D2R)
        for cl in self.clusters:
            if abs(_w180(d - 0.5 * math.degrees(math.atan2(cl[0], cl[1])))) < 8:
                cl[0] += s
                cl[1] += c
                cl[2] += 1
                return
        if len(self.clusters) < 16:
            self.clusters.append([s, c, 1])

    def _finish(self, t):
        self.running, self.t_last, self.t_match = True, t, None
        cl = sorted(self.clusters, key=lambda x: -x[2])
        need = max(10, 0.2 * cl[0][2]) if cl else 0
        for s, c, n in cl:
            mu = 0.5 * math.degrees(math.atan2(s, c))
            if n >= need and len(self.refs) < 4 and all(abs(_w180(mu - r)) >= 20 for r in self.refs):
                self.refs.append(mu)

    def _observe(self, t, d):
        dt = t - self.t_last
        if dt > 0:
            if self.t_match is not None and t - self.t_match > 2:
                self.rate *= math.exp(-dt / 5)
            self.c += self.rate * dt
            self.t_last = t
        e = min((_w180(r - d - self.c) for r in self.refs), key=abs)
        if abs(e) > 6:
            return
        e = min(max(e, -3), 3)
        self.c += 0.01 * e
        self.rate = min(max(self.rate + 0.0002 * e, -0.3), 0.3)
        self.t_match = t
        self.stats["updates"] += 1

    def px4_fuse(self, sw, i, dt):
        self._track(flip(sw.odom_pose(i)))
        if not self.refs or self.t_match is None or sw.t - self.t_match > 2 or not sw.airborne[i]:
            return
        _, ky = self.ekf.gains(1.0, self.ekf.eva ** 2, dt)
        self._apply(sw, i, (0.0, 0.0), ky * float(G.wrap(self.raw[2] + self.c * D2R - self._prev[2])))
