"""Localiser interface.

All methods estimate the drone's world pose as  est = T (+) odom,  where odom is the
PX4 EKF2 pose in its local frame L (L == the *assumed* start frame) and T is the
method's current correction. Behaviour code plans in the world frame and converts
setpoints into PX4's frame with T^-1, exactly like the ESP32 would.
"""
from __future__ import annotations

import math
from collections import Counter

import numpy as np

from .. import geometry as G
from . import manhattan


class Localiser:
    name = "odom"

    def __init__(self, i, cfg, ctx):
        self.i = i
        self.cfg = cfg
        self.ctx = ctx
        self.T = np.zeros(3)
        self.last_odom = None
        self.stats = {"updates": 0, "rejects": 0}
        self.work = Counter()              # work units for the onboard compute model (compute.py)
        self.cpu = None                    # DroneCPU when compute.enabled
        self.snap = manhattan.HeadingSnap(cfg) if cfg.loc.heading_snap else None

    # ------------------------------------------------------------------ API
    def on_odom(self, t, odom):
        self.last_odom = odom

    def on_scan(self, t, odom, med, alt):
        """med: (64,) firmware median ranges, nan = no target (body frame beams)."""
        if self.snap is not None and alt > 0.25:
            self.work["beam"] += 64
            est = self.estimate(odom)
            err = self.snap.error(med, self.ctx.beam_ang, est[2])
            if err is not None:
                self.apply_heading_correction(self.cfg.loc.snap_gain * err, odom)

    def on_uwb(self, t, odom, meas, z):
        pass

    def on_keyframe_msg(self, msg, odom):
        pass

    def estimate(self, odom):
        return G.compose(self.T, odom)

    def set_estimate(self, est, odom):
        self.T = G.compose(est, G.inverse(odom))

    def apply_heading_correction(self, dth, odom):
        est = self.estimate(odom)
        est = np.array([est[0], est[1], G.wrap(est[2] + dth)])
        self.set_estimate(est, odom)

    def world_to_L(self, P):
        """Convert world points (N,2) into PX4 local-frame points."""
        return G.transform_points(G.inverse(self.T), np.atleast_2d(P))

    def uncertainty(self):
        return float("nan")


class OdomOnly(Localiser):
    name = "odom"


def take_work(loc):
    """Work units counted by a localiser (and a hybrid's two children) since the last call."""
    w = Counter(loc.work)
    loc.work.clear()
    for ch in (getattr(loc, "known", None), getattr(loc, "unknown", None)):
        if ch is not None:
            w.update(ch.work)
            ch.work.clear()
    return w


def set_cpu(loc, cpu):
    loc.cpu = cpu
    for ch in (getattr(loc, "known", None), getattr(loc, "unknown", None)):
        if ch is not None:
            ch.cpu = cpu


class Published:
    """What the rest of the flight code sees when localisation runs as a scheduled job.

    The wrapped localiser does its work when its job starts on the CPU; the pose it
    produced only reaches the planner / setpoints when the job finishes (publish()).
    Every localiser's estimate is a rigid correction C applied to the odometry pose
    (estimate(odom) = C . odom), so publishing just latches C; between publishes the
    drone dead-reckons on odometry with the last published correction.
    """

    def __init__(self, inner):
        self.inner = inner
        self.publish()

    def publish(self):
        self.C = np.asarray(self.inner.estimate(np.zeros(3)), float).copy()

    def estimate(self, odom):
        return G.compose(self.C, odom)

    def world_to_L(self, P):
        return G.transform_points(G.inverse(self.C), np.atleast_2d(P))

    def set_estimate(self, est, odom):
        self.inner.set_estimate(est, odom)
        self.publish()

    def __getattr__(self, name):
        if name == "inner":
            raise AttributeError(name)
        return getattr(self.inner, name)
