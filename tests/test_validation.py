"""Validation program: sanity checks, flight log tools, fit and replay (on the repo data)."""
import os

import numpy as np
import pytest

from safmc_sim.validation import checks as C

DATA = os.path.join(os.path.dirname(os.path.dirname(__file__)), "validation", "data")
has_data = os.path.exists(os.path.join(DATA, "l1_flights.csv"))


def test_booklet_examples_pass():
    assert all(c["status"] == "pass" for c in C.booklet_examples())


def test_takeoff_groups():
    g = C._takeoff_groups([0, 2, 6, 30, 33])
    assert len(g) == 2 and max(g[0]) - min(g[0]) == 6


def test_probe_ignores_crash_scatter_but_catches_crossing():
    from types import SimpleNamespace as NS
    from safmc_sim.dynamics import AIR, CRASHED
    for phase, n in ((CRASHED, 0), (AIR, 1)):
        sw = NS(p=np.array([[0.95, 0.5]]), z=np.array([0.5]), phase=np.array([AIR]))
        pr = C.Probe(NS(swarm=sw, arena=NS(wall_segs=np.array([[1.0, 0.0, 1.0, 1.0]]))))
        sw.p, sw.phase = np.array([[1.05, 0.5]]), np.array([phase])
        pr.step(1.0)
        assert len(pr.wall_cross) == n


def test_seeds_needed_uses_80pct_power():
    from safmc_sim.validation.runner import _seeds_needed
    assert _seeds_needed(3.0, 1.0) == 71     # (2.8 * 3 / 1) ** 2 = 70.56


def test_assumptions_listed():
    from safmc_sim.validation.runner import _seeds_needed, assumptions
    keys = [k for k, _ in assumptions()]
    assert "drone.radius" in keys and "drone.hover_endurance_s" not in keys
    assert _seeds_needed(3.0, 1.0) > _seeds_needed(3.0, 2.0) > 0


def test_segment_flights_synthetic():
    from safmc_sim.validation.flightlog import segment_flights
    t = np.arange(0, 60, 0.01)
    z = np.where((t > 10) & (t < 45), 0.5, 0.02)
    x = np.clip((t - 18) * 0.25, 0, 4.0)
    tr = dict(t=t + 1.8e9, x=x, y=np.zeros_like(t), z=z, yaw=np.zeros_like(t), session=np.array(["s"] * len(t)))
    fl = segment_flights(tr, "safmc_drone2")
    assert len(fl) == 1 and fl[0]["kind"] == "go_to"
    assert abs(fl[0]["fwd"] - 4.0) < 0.05 and abs(fl[0]["air_s"] - 35) < 1


@pytest.mark.skipif(not has_data, reason="no flight data")
def test_fit_flags_single_drone_and_holds_out():
    from safmc_sim.validation import fit as F
    r = F.fit(DATA)
    assert r["n_flight_controllers"] == 1
    assert all(v["single_drone"] for k, v in r["params"].items() if not k.startswith("_"))
    ov = F.overrides(r)
    # forward scale near zero at SENS_FLOW_SCALE 0.90; drone 6 over-reads sideways by a few per cent more
    assert -0.03 < ov["odom.scale_mean"] < 0.06 and ov["odom.scale_sigma"] > F.fit(DATA, 1.0)["params"]["odom.scale_sigma"]["value"]
    assert 0.0 < ov["odom.scale_side_mean"] < 0.12
    assert all(h["status"] in ("holds", "shifts", "not enough flights") for h in r["holdout"])


@pytest.mark.skipif(not has_data, reason="no flight data")
def test_replay_one_flight_lands_near_cross():
    from safmc_sim.config import make_config
    from safmc_sim.validation import l1_replay as R
    from safmc_sim.validation.flightlog import CROSSES
    cfg = make_config()
    r = R.fly_goto(cfg, R.vicon_room(cfg, DATA), "mcl", CROSSES["T1"], seed=3)
    assert r["landed"] and r["err_m"] < 0.8


@pytest.mark.skipif(not has_data, reason="no flight data")
def test_holdout_flights_kept_out_and_rectangle_read():
    from safmc_sim.validation import holdout as H
    from safmc_sim.validation.flightlog import load_flights
    fl = load_flights(DATA)
    assert set(fl[fl.holdout == 1].flight_id) == {39, 63, 82}
    r = H.real_rectangle(DATA)
    assert r["n_stops"] == 4 and 0.8 < r["closure_m"] < 1.2
    assert 0.08 < r["fwd"] < 0.14 and 0.08 < r["side"] < 0.14


def test_battery_endurance_synthetic():
    from safmc_sim.validation import battery as B
    # a 2700 mAh pack flown at 14 A from SoC 0.9, sampled every second
    cap, R, I = 2700.0, 0.004, 14.0
    t = np.arange(0, 400)
    q = I * t / 3.6
    s = 0.9 - q / cap
    V = 3 * (B.ocv(s) - R * I)
    rec = dict(n=1, boot=1.0, V=V, I=np.full_like(V, I), q=q, rem=(V / 3 - 3.5) / 0.85,
               air=np.ones(len(V), bool), cells=3, v_empty=3.5, v_full=4.35, crit=0.07, low=0.15)
    rec["V"][0] = 3 * 4.2   # marks a freshly charged pack
    f = B.fit([[rec]], n_boot=5)
    assert abs(f["capacity_mah"] - cap) / cap < 0.1
    e, _ = B.endurance_s(f, 0.07)
    assert 500 < e < 700
