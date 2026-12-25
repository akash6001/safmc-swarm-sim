"""The drones' own localisation (loc/firmware.py) against outputs of the compiled ESP32 code.

firmware_match_vectors.json: ndt.c and icp_map.c (urex-nanoslam fc632ac, built with gcc) on the 10 Dec SLAM map."""
import json
import math
import os

import numpy as np
import pytest

from safmc_sim import geometry as G
from safmc_sim.config import make_config
from safmc_sim.loc import firmware as FW

HERE = os.path.dirname(__file__)
DATA = os.path.join(os.path.dirname(HERE), "validation", "data")
MAPS = os.path.join(DATA, "maps")


def test_matchers_equal_the_firmware():
    for v in json.load(open(os.path.join(HERE, "firmware_match_vectors.json"))):
        m = FW.read_blob(os.path.join(MAPS, f"vicon10run2_{v['method']}.bin"))
        r = (FW.ndt_match if v["method"] == "ndt" else FW.icp_match)(m, np.array(v["scan"]), v["guess"])
        assert r.status == v["status"]
        assert np.allclose(r.pose, v["pose"], atol=2e-4) and abs(r.score - v["score"]) < 1e-3


def test_built_maps_equal_the_flashed_ones():
    pts = FW.read_blob(os.path.join(MAPS, "viconroom_icp.bin")).points
    n0, n1 = FW.read_blob(os.path.join(MAPS, "viconroom_ndt.bin")), FW.build_map("ndt", pts[:, :2])
    assert len(n0.cells) == len(n1.cells)
    f0, f1 = FW.read_blob(os.path.join(MAPS, "viconroom_field5.bin")), FW.build_map("field", pts[:, :2])
    look = lambda m, p: m.field[int((p[1] - m.y0) // m.res), int((p[0] - m.x0) // m.res)]
    assert all(abs(look(f0, p) - look(f1, p)) < 0.02 for p in pts[::50, :2])


@pytest.mark.parametrize("adaptive", [False, True])
def test_particles_track(adaptive):
    icp = FW.read_blob(os.path.join(MAPS, "viconroom_icp.bin")).points[:, :2]
    rng = np.random.default_rng(3)
    pf = FW.Particles(FW.read_blob(os.path.join(MAPS, "viconroom_field5.bin")), adaptive, rng)
    p = np.array([0.5, 0.0, 0.0])
    pf.reset(p + [0.1, -0.1, 0.05], 0.15, 0.05)
    for _ in range(20):
        p = G.compose(p, [0.02, 0.0, 0.0])
        B = G.transform_points(G.inverse(p), icp)
        r = pf.step(B[np.hypot(*B.T) < 2.5][::2], [0.02, 0.0, 0.0])
    assert r.accept and np.hypot(*(r.pose[:2] - p[:2])) < 0.08
    assert 50 <= len(pf.P) <= 400


def test_gate_flow_check_stops_a_slow_drag():
    """Fixes that each move the guess by 0.1 m pass the jump gate, but not the flow check."""
    for check, most in ((False, 40), (True, 8)):
        g = FW.Gate(np.zeros(3), 0.0, check)
        n = 0
        for k in range(40):
            odom = np.zeros(3)
            fix = FW.Match(g.guess(odom) + [0.1, 0, 0])
            n += g.update(odom, odom, 0.0, fix, 0.4 * (k + 1))
        assert (n == most) if not check else (n <= most)


def test_wall_segment_direction():
    ang = np.radians(np.arange(8) * 5.625 - 19.6875)
    for tilt in (0.0, 10.0):                        # wall 1.5 m ahead, turned by tilt
        n = np.array([math.cos(math.radians(tilt)), math.sin(math.radians(tilt))])
        r = 1.5 / (np.cos(ang) * n[0] + np.sin(ang) * n[1])
        assert abs(FW._w180(FW.wall_segment(r, ang) - 90 - tilt)) < 1.0


@pytest.mark.parametrize("method", ["fw_heading", "fw_mcl", "fw_amcl", "fw_ndt"])
def test_replay_flight(method):
    from safmc_sim.validation import l1_replay as R
    cfg = make_config()
    b = dict(block="3", sim_method=method, map="accurate")
    r = R.replay_block(cfg, R.vicon_room(cfg, DATA), b, ["T2"], 1, 0.23, 6.0, seed0=4, data_dir=DATA)[0]
    assert r["landed"] and r["err_m"] < 0.9 and r["stats"]["updates"] > 10


def test_swarm_mission_with_firmware_amcl():
    from safmc_sim.sim import Simulation
    cfg = make_config(overrides={"loc.method": "hybrid", "loc.hybrid_known": "fw_amcl", "swarm.n_drones": 4, "seed": 1})
    s = Simulation(cfg)
    s.run(max_t=60)
    assert max(a.loc.known.stats["sent"] if hasattr(a.loc, "known") else a.loc.inner.known.stats["sent"]
               for a in s.agents) > 0
