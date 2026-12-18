"""PX4 SITL mode. Physics and param tests run anywhere; the flight test needs a PX4 build.

The flight test is opt-in (PX4_SITL_TEST=1) because it runs real time with PX4 processes.
"""
import math
import os

import numpy as np
import pytest

from safmc_sim.px4sitl import params as PP
from safmc_sim.px4sitl.quad import Quad, QuadParams


def _quad(seed=0, **kw):
    P = PP.read_overlay(PP.DEFAULT_OVERLAY)
    return Quad(QuadParams.from_overlay(P, turbulence_acc=0.0, **kw), np.random.default_rng(seed))


def test_overlay_has_team_settings():
    P = PP.read_overlay(PP.DEFAULT_OVERLAY)
    assert P["EKF2_HGT_REF"] == 2 and P["EKF2_OF_CTRL"] == 1 and P["EKF2_EV_CTRL"] == 0
    assert P["RC_CHAN_CNT"] > 0          # else PX4 treats manual control as invalid
    assert P["CA_ROTOR_COUNT"] == 4
    assert not any(k.endswith("_ID") for k in P)
    env = PP.env_for(P)
    assert env["PX4_PARAM_EKF2_HGT_REF"] == "2"


def test_hover_thrust_holds_height():
    q = _quad()
    q.place(1.0, 1.0, 0.0)
    q.armed = True
    for _ in range(int(1.0 / 0.004)):            # spin up and climb a little
        q.step(0.004, [0.2] * 4)
    h0, v0 = q.height, -q.v[2]
    for _ in range(int(0.5 / 0.004)):
        q.step(0.004, [q.prm.thr_hover] * 4)
    assert h0 > 0.05
    # at hover thrust, vertical acceleration is only drag: speed decays, does not grow
    assert abs(-q.v[2]) <= abs(v0) + 1e-3
    assert q.tilt_deg() < 1.0


def test_yaw_torque_sign_and_disarm():
    q = _quad()
    q.place(0.0, 0.0, 0.0)
    q.armed = True
    for _ in range(200):
        q.step(0.004, [0.3, 0.3, 0.1, 0.1])     # rotors 0,1 (KM>0) stronger
    assert abs(q.w[2]) > 0.1
    q.armed = False
    for _ in range(300):
        q.step(0.004, [0.5] * 4)
    assert q.height < 0.05 or q.on_ground


def test_place_maps_sim_frame_to_ned():
    q = _quad()
    q.place(2.0, 3.0, math.pi / 2)
    x, y, yaw = q.sim_pose()
    assert (x, y) == pytest.approx((2.0, 3.0))
    assert yaw == pytest.approx(math.pi / 2)
    assert q.p[1] == pytest.approx(-3.0)


def test_local_frame_round_trip():
    bridge = pytest.importorskip("safmc_sim.px4sitl.bridge", reason="needs pymavlink")
    d = bridge.Drone.__new__(bridge.Drone)
    d.start = np.array([1.0, 0.6, math.pi / 2])
    (xn, yn), yaw_l = d.to_local([1.0, 2.1], yaw=math.pi / 2)
    assert (xn, yn) == pytest.approx((1.5, 0.0))     # 1.5 m "up" in the sim is straight ahead
    assert yaw_l == pytest.approx(0.0)
    assert d.from_local(xn, yn) == pytest.approx([1.0, 2.1])
    (xn, yn) = d.to_local([0.0, 0.6])                 # 1 m sim -x is to the drone's left: NED y < 0
    assert yn == pytest.approx(-1.0) and xn == pytest.approx(0.0, abs=1e-9)


@pytest.mark.skipif(os.environ.get("PX4_SITL_TEST") != "1", reason="set PX4_SITL_TEST=1 (needs a PX4 build)")
def test_sitl_step_flight(tmp_path):
    pytest.importorskip("pymavlink")
    from safmc_sim.config import make_config
    from safmc_sim.px4sitl.bridge import find_px4
    from safmc_sim.px4sitl.runner import SCENARIOS, run_scenario
    build = find_px4()
    if not build:
        pytest.skip("no PX4 SITL build found")
    s = run_scenario(SCENARIOS["step"], n=1, out_dir=str(tmp_path), build=build,
                     cfg=make_config(strategy_defaults=False))
    assert s["params_check"]["differ"] == [] and s["params_check"]["not_applied"] == []
    st = s["outcome"][0]["step"]
    assert 1.3 < st["move_m"] < 1.7 and st["overshoot_cm"] < 20
