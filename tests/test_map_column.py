"""The map's ToF column rule against the drone's scan_reduce_frame (urex-nanoslam scan.c)."""
import numpy as np
import pytest

from safmc_sim.config import make_config
from safmc_sim.mapping import OccGrid
from safmc_sim.sensors import ToFRing, firmware_columns
from test_tilt import _cfg, _hovering

NAN = np.nan


@pytest.mark.parametrize("rows, value, clear", [
    ([1.00, 1.01, 1.02, 1.03], 1.015, False),     # the firmware's own unit test, column 0
    ([1.00, 1.01, 1.02, NAN], 1.01, False),       # three rows: middle one
    ([1.00, 1.01, 1.02, 1.20], NAN, False),       # spread over 100 mm: dropped, not free
    ([NAN, NAN, NAN, 2.40], NAN, False),          # one row alone (what a floor hit looks like)
    ([NAN, NAN, NAN, NAN], NAN, True),            # nothing: free out to 2.5 m
    ([2.60, 2.70, 3.10, NAN], NAN, True),         # hits beyond the cut count as nothing
    ([NAN, NAN, 2.45, 2.46], 2.455, False),
    ([0.20, 0.20, 0.20, 0.20], NAN, False),       # too close: neither
])
def test_column_rule(rows, value, clear):
    r = np.array([rows])
    m, c = firmware_columns(r, r, make_config().tof)
    assert (np.isnan(m[0]) and np.isnan(value)) or m[0] == pytest.approx(value)
    assert bool(c[0]) is clear


def test_dropped_column_leaves_map_alone():
    g = OccGrid(5.0, 5.0, 0.1, make_config())
    g.update((2.0, 2.0, 0.0), np.array([0.0]), np.array([NAN]), np.array([0.0]))
    assert not g.L.any()
    g.update((2.0, 2.0, 0.0), np.array([0.0]), np.array([NAN]), np.array([2.5]))
    assert (g.L < 0).any() and not (g.L > 0).any()


def test_floor_alone_never_makes_a_wall():
    # even a floor that returns every time only shows in the lowest centre row, so no column gets two rows
    cfg = _cfg(floor_detect="full")
    cfg.tof.outlier_p = 0.0
    arena, sw = _hovering(cfg, acc=(9.81 * np.tan(np.radians(5.0)), 0.0))
    ring = ToFRing(cfg)
    old = new = 0
    for seed in range(20):
        sc = ring.scan(arena, sw, np.array([0]), np.random.default_rng(seed))
        old += int(np.isfinite(sc["med"]).sum())
        new += int(np.isfinite(sc["map"]).sum())
    assert old > 100 and new == 0
