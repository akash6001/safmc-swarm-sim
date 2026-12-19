"""Body tilt of the ToF ring (config section `tilt`) and the ULog reader used to fit it."""
import json
import math
import os
import struct

import numpy as np
import pytest

from safmc_sim import geometry as G
from safmc_sim.arena import Arena, Wall, _zones
from safmc_sim.config import make_config
from safmc_sim.dynamics import AIR, Swarm
from safmc_sim.sensors import ToFRing
from safmc_sim.validation.ulog_lite import read_ulog

ROOT = os.path.join(os.path.dirname(__file__), "..")


def _open_arena(cfg):
    a = Arena(W=20.0, H=20.0, y_band=0.0, y_unknown=99, x_known=99, door=(0, 0), walls=[], nets=[],
              pillars=np.zeros((0, 4)), targets=[], zones=_zones(), prior_walls=[],
              marker=dict(cfg.arena.marker), pillar_base_h=0.15, wall_h=2.0)
    return a.finalize()


def _hovering(cfg, acc=(0.0, 0.0), yaw=0.0):
    arena = _open_arena(cfg)
    sw = Swarm(cfg, arena, np.array([[10.0, 10.0, yaw]]), np.random.default_rng(1))
    sw.phase[:] = AIR
    sw.yaw[:] = yaw                      # drop the hand-placement error
    sw.z[:] = cfg.drone.flight_alt
    sw.acc[:] = acc
    return arena, sw


def _cfg(**tilt):
    cfg = make_config()
    cfg.tilt.noise_deg = 0.0
    cfg.tilt.trim_sigma_deg = 0.0
    for k, v in tilt.items():
        cfg.tilt[k] = v
    return cfg


def test_fitted_values_match_config():
    with open(os.path.join(ROOT, "validation", "data", "tilt_fit.json")) as f:
        fit = json.load(f)["fitted"]
    c = make_config().tilt
    assert c.noise_deg == pytest.approx(fit["noise_deg"], abs=0.01)
    assert c.noise_tau == pytest.approx(fit["noise_tau"], abs=0.01)
    assert c.trim_sigma_deg == pytest.approx(fit["trim_sigma_deg"], abs=0.01)


def test_level_when_disabled():
    cfg = _cfg(enabled=False)
    _, sw = _hovering(cfg, acc=(2.0, 0.0))
    ring = ToFRing(cfg)
    ang = sw.yaw[:, None] + ring.beam_ang[None, :]
    E = ring.zone_elevations(sw, np.array([0]), ang)
    assert np.allclose(E, ring.row_elev[None, None, :])
    assert sw.tilt_deg()[0] == 0.0


def test_accelerating_forward_tips_front_zones_down():
    g = 9.81
    a = g * math.tan(math.radians(5.0))
    cfg = _cfg()
    _, sw = _hovering(cfg, acc=(a, 0.0), yaw=0.0)
    assert sw.tilt_deg()[0] == pytest.approx(5.0, abs=1e-6)
    ring = ToFRing(cfg)
    ang = sw.yaw[:, None] + ring.beam_ang[None, :]
    E = np.degrees(ring.zone_elevations(sw, np.array([0]), ang))[0]       # (64, R)
    e0 = np.degrees(ring.row_elev)
    front = np.argmin(np.abs(G.wrap(ring.beam_ang - math.radians(2.8))))   # column nearest the nose
    back = np.argmin(np.abs(G.wrap(ring.beam_ang - math.pi - math.radians(2.8))))
    side = np.argmin(np.abs(G.wrap(ring.beam_ang - math.pi / 2 - math.radians(2.8))))
    assert np.allclose(E[front], e0 - 5.0, atol=0.1)
    assert np.allclose(E[back], e0 + 5.0, atol=0.1)
    assert np.allclose(E[side], e0, atol=0.3)


def test_trim_turns_with_yaw():
    cfg = _cfg(trim_sigma_deg=1.0)
    _, sw = _hovering(cfg, yaw=0.0)
    l0 = sw.lean([0])[0].copy()
    sw.yaw[:] = math.pi / 2
    l1 = sw.lean([0])[0]
    assert np.allclose(l1, G.rotate(l0, math.pi / 2), atol=1e-12)


def _floor_returns(cfg, tilt_deg, ceiling=None):
    cfg.tilt.ceiling_height = ceiling
    a = 9.81 * math.tan(math.radians(tilt_deg))
    arena, sw = _hovering(cfg, acc=(a, 0.0))
    ring = ToFRing(cfg)
    cfg.tof.outlier_p = 0.0
    sc = ring.scan(arena, sw, np.array([0]), np.random.default_rng(0))
    return sc


def test_tilt_brings_floor_into_range():
    # geometry check with a floor that returns (the default "pass" floor never does)
    cfg = _cfg(floor_detect="grazing")
    level = _floor_returns(cfg, 0.0)
    tilted = _floor_returns(_cfg(floor_detect="grazing"), 8.0)
    # level at 0.5 m: lowest used row (-8.4 deg) meets the floor ~3.6 m out, the median row pair never
    assert np.all(np.isnan(level["med"]) | (level["med"] > cfg.tof.slam_cutoff))
    # tipped 8 deg forward: the front columns see the floor well inside the SLAM cut-off
    ring = ToFRing(cfg)
    front = np.abs(G.wrap(ring.beam_ang)) < math.radians(30)
    lowest = tilted["rows"][0, front, -1]
    assert np.nanmedian(lowest) < 2.2
    assert tilted["floor_rows"][0, front].sum() > level["floor_rows"][0, front].sum()
    back = np.abs(G.wrap(ring.beam_ang - math.pi)) < math.radians(30)
    assert tilted["floor_rows"][0, back].sum() == 0


def test_ceiling_returns_when_set():
    cfg = _cfg()
    sc = _floor_returns(cfg, 6.0, ceiling=0.9)
    ring = ToFRing(cfg)
    back = np.abs(G.wrap(ring.beam_ang - math.pi)) < math.radians(30)
    top = sc["rows"][0, back, 0]                 # highest row, tipped up at the back
    assert np.nanmedian(top) < 3.0
    none = _floor_returns(_cfg(), 6.0, ceiling=None)
    assert np.all(np.isnan(none["rows"][0, back, 0]))


def test_floor_grazing_lowers_floor_detection():
    # the floor is hit at a few degrees of incidence, so with "grazing" it is detected like a wall seen edge-on
    def count(grazing):
        n = 0
        for s in range(20):
            cfg = _cfg(floor_detect="grazing" if grazing else "full")
            a = 9.81 * math.tan(math.radians(4.0))
            arena, sw = _hovering(cfg, acc=(a, 0.0))
            cfg.tof.outlier_p = 0.0
            sc = ToFRing(cfg).scan(arena, sw, np.array([0]), np.random.default_rng(s))
            n += int(sc["floor_rows"].sum())
        return n
    full, graze = count(False), count(True)
    assert full > 0
    assert graze < 0.7 * full


def test_tilt_has_its_own_random_stream():
    """Turning tilt on must not change the dynamics' random draws (paired comparisons)."""
    out = []
    for on in (False, True):
        cfg = make_config()
        cfg.tilt.enabled = on
        arena = _open_arena(cfg)
        sw = Swarm(cfg, arena, np.array([[5.0, 5.0, 0.0], [8.0, 5.0, 1.0]]), np.random.default_rng(7))
        for i in range(2):
            sw.command_takeoff(i)
        for _ in range(300):
            sw.set_setpoint_L(0, np.array([7.0, 6.0]))
            sw.step(1 / 30)
        out.append((sw.p.copy(), sw.pL.copy(), sw.yaw.copy()))
    for a, b in zip(*out):
        assert np.array_equal(a, b)


def _ulog_bytes():
    def msg(t, body):
        return struct.pack("<HB", len(body), ord(t)) + body
    out = b"ULog\x01\x12\x35\x01" + struct.pack("<Q", 0)
    out += msg("F", b"demo:uint64_t timestamp;float x;float[2] v;uint8_t[3] _padding0")
    out += msg("A", struct.pack("<BH", 0, 5) + b"demo")
    key = b"float MPC_TILTMAX_AIR"
    out += msg("P", bytes([len(key)]) + key + struct.pack("<f", 45.0))
    for i in (2, 1):
        out += msg("D", struct.pack("<H", 5) + struct.pack("<Qfff", i * 1000, i * 1.5, i, -i))
    return out


def test_ulog_lite_reads_topics_and_params(tmp_path):
    p = tmp_path / "x.ulg"
    p.write_bytes(_ulog_bytes())
    log = read_ulog(str(p))
    d = log.topic("demo")
    assert list(d["timestamp"]) == [1000, 2000]          # sorted by time
    assert np.allclose(d["x"], [1.5, 3.0])
    assert np.allclose(d["v[1]"], [-1, -2])
    assert log.params["MPC_TILTMAX_AIR"] == pytest.approx(45.0)


# ---- floor model from the flight data (validation/reports/2026-12-19_tof_floor.md)

def test_row_elevations_match_the_real_ring():
    """45 deg over 8 rows: the real bottom row points 19.7 deg down and meets the floor ~1.45 m out at 0.49 m;
    the lowest row the firmware uses (row 5) points 8.4 deg down."""
    cfg = make_config()
    cfg.tof.rows_used = list(range(8))
    e = np.degrees(ToFRing(cfg).row_elev)
    assert np.allclose(e, [19.69, 14.06, 8.44, 2.81, -2.81, -8.44, -14.06, -19.69], atol=0.01)
    h = 0.49 + 0.028
    assert h / math.tan(math.radians(-e[7])) == pytest.approx(1.45, abs=0.02)
    assert h / math.tan(math.radians(-e[5])) == pytest.approx(3.49, abs=0.02)
    assert np.allclose(np.degrees(ToFRing(make_config()).row_elev), e[2:6])     # default rows 2-5


def _walled(cfg, wall_x, tilt_deg, rows=tuple(range(8))):
    """Hovering drone tipped tilt_deg toward a wall wall_x metres in front of it."""
    a = Arena(W=20.0, H=20.0, y_band=0.0, y_unknown=99, x_known=99, door=(0, 0),
              walls=[Wall(10.0 + wall_x, 0.5, 10.0 + wall_x, 19.5, 0.05)], nets=[],
              pillars=np.zeros((0, 4)), targets=[], zones=_zones(), prior_walls=[],
              marker=dict(cfg.arena.marker), pillar_base_h=0.15, wall_h=2.0).finalize()
    sw = Swarm(cfg, a, np.array([[10.0, 10.0, 0.0]]), np.random.default_rng(1))
    sw.phase[:] = AIR
    sw.yaw[:] = 0.0
    sw.z[:] = 0.49
    sw.acc[:] = (9.81 * math.tan(math.radians(tilt_deg)), 0.0)
    cfg.tof.outlier_p = 0.0
    cfg.tof.rows_used = list(rows)
    ring = ToFRing(cfg)
    front = np.abs(G.wrap(ring.beam_ang)) < math.radians(20)
    return ring, a, sw, front


def test_default_floor_neither_returns_nor_hides_the_wall():
    """Flights: no floor returns, and the bottom row reads walls like the middle rows."""
    cfg = _cfg()
    assert cfg.tilt.floor_detect == "pass"
    ring, arena, sw, front = _walled(cfg, 2.5, 4.0)    # bottom row now 23.7 deg down: floor 1.2 m, wall 2.5 m
    kinds, bottom = [], []
    for s in range(20):
        sc = ring.scan(arena, sw, np.array([0]), np.random.default_rng(s))
        kinds.append(sc["kind"][0])
        bottom.append(sc["rows"][0, front, 7])
    kinds, bottom = np.array(kinds), np.array(bottom)
    assert not np.any(kinds >= 3)
    ok = np.isfinite(bottom)
    assert ok.mean() > 0.5
    # slant range to the wall, not the floor 1.2 m out
    assert np.all(bottom[ok] > 2.3)


def test_block_floor_hides_the_wall_without_returning():
    cfg = _cfg(floor_detect="block")
    ring, arena, sw, front = _walled(cfg, 2.5, 4.0)
    for s in range(10):
        sc = ring.scan(arena, sw, np.array([0]), np.random.default_rng(s))
        assert not np.any(sc["kind"] >= 3)
        assert np.all(np.isnan(sc["rows"][0, front, 7]))              # floor first: nothing comes back
        assert np.isfinite(sc["rows"][0, front, 3]).any()            # middle row still sees the wall


def test_grazing_floor_returns_where_the_flights_saw_none():
    """The 18 Dec model: the bottom row returns the floor in about half its frames; the flights in none."""
    cfg = _cfg(floor_detect="grazing")
    ring, arena, sw, front = _walled(cfg, 3.0, 0.0)
    n = 0
    for s in range(20):
        sc = ring.scan(arena, sw, np.array([0]), np.random.default_rng(s))
        n += int((sc["kind"][0, front, 7] == 3).sum())
    assert n > 0.3 * 20 * front.sum()


def test_legacy_floor_grazing_switch_and_bad_mode():
    from safmc_sim.sensors import floor_detect_mode
    assert floor_detect_mode(_cfg(floor_grazing=True)) == "grazing"
    assert floor_detect_mode(_cfg(floor_grazing=False)) == "full"
    assert floor_detect_mode(_cfg(floor_detect="block", floor_grazing=True)) == "block"
    with pytest.raises(ValueError):
        floor_detect_mode(_cfg(floor_detect="mirror"))


def test_tilt_does_not_change_the_slam_column_much_with_the_default_floor():
    """With a pass floor, 4 deg of tilt toward a 2.5 m wall leaves the firmware median within a few cm."""
    meds = {}
    for tilt in (0.0, 4.0):
        ring, arena, sw, front = _walled(_cfg(), 2.0, tilt, rows=(2, 3, 4, 5))
        m = [ring.scan(arena, sw, np.array([0]), np.random.default_rng(s))["med"][0, front] for s in range(20)]
        meds[tilt] = np.nanmedian(np.array(m))
    assert abs(meds[4.0] - meds[0.0]) < 0.05


def test_tof_rows_validation_runs():
    from safmc_sim.validation import tof_rows
    res = tof_rows.measure(make_config(), n=1)
    assert res["bottom_floor"] == 0.0
    rv = res["row_valid"]
    assert rv[7] > 0.7 * np.mean(rv[3:5])           # bottom row returns about as often as the middle rows
