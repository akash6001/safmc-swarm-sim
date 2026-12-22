"""Planner reachability, shared-map merging, zone splitting, is_free and drone contact."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from safmc_sim.config import make_config
from safmc_sim.dynamics import AIR, Swarm
from safmc_sim.mapping import FREE, OCC, UNKNOWN, Knowledge
from safmc_sim.planning import GridPlanner
from safmc_sim.strategy_api import DroneAPI, World


def _planner(state, infl=2):
    ny, nx = state.shape
    P = GridPlanner(ny, nx, 0.2, 0.0, 0.0)
    cost, blocked = P.cost_map(state, infl, 2.0)
    occ = state == OCC
    return P, cost, blocked, occ


def _plan(state, start, goal, infl=2):
    P, cost, blocked, occ = _planner(state, infl)
    dist, pred = P.distances(cost, np.array(start), occ=occ)
    return P, P.path_to(pred, np.array(goal), np.array(start), blocked, dist=dist, occ=occ), occ


def _crosses_occ(P, path, occ):
    for a, b in zip(path[:-1], path[1:]):
        for s in np.linspace(0, 1, 20):
            q = a + s * (b - a)
            if occ[P.cell(q)]:
                return True
    return False


def test_goal_walled_off_is_unreachable():
    st = np.full((50, 50), FREE, np.int8)
    st[20:31, 20] = OCC
    st[20:31, 30] = OCC
    st[20, 20:31] = OCC
    st[30, 20:31] = OCC          # closed box, goal inside
    P, path, occ = _plan(st, (1.0, 1.0), (5.0, 5.0))
    assert path is None


def test_path_never_crosses_walls():
    st = np.full((50, 50), FREE, np.int8)
    st[25, 0:45] = OCC          # wall with a gap at the right end
    P, path, occ = _plan(st, (2.0, 2.0), (2.0, 8.0))
    assert path is not None
    assert not _crosses_occ(P, path, occ)
    assert max(p[0] for p in path) > 8.5        # went round through the gap


def test_goal_inside_inflation_band_is_reachable():
    st = np.full((50, 50), FREE, np.int8)
    st[:, 30] = OCC                              # wall at x = 6.0-6.2 m
    P, path, occ = _plan(st, (1.0, 5.0), (5.75, 5.0), infl=3)   # 0.25 m from the wall
    assert path is not None
    assert np.allclose(path[-1], (5.75, 5.0))
    assert not _crosses_occ(P, path, occ)


def test_distances_use_the_callers_mask():
    st_a = np.full((30, 30), FREE, np.int8)
    st_a[10, 8:20] = OCC
    st_b = np.full((30, 30), FREE, np.int8)
    P = GridPlanner(30, 30, 0.2, 0.0, 0.0)
    cost_a, _ = P.cost_map(st_a, 2, 2.0)
    P.cost_map(st_b, 2, 2.0)                    # another drone's cost map, built later
    start = np.array([2.9, 2.5])                # inside drone A's inflation band, two cells off the wall
    d, _ = P.distances(cost_a, start, occ=st_a == OCC)
    # the occupied cells next to the start stay closed for drone A
    assert not np.isfinite(d[10, 14])


def test_teammate_phantom_wall_is_cleared_by_other_reports():
    kn = Knowledge(4.0, 4.0, 0.2)
    c = np.array([kn.cell(np.array([[2.0, 2.0]]))[0][0] * kn.nx + kn.cell(np.array([[2.0, 2.0]]))[1][0]], np.int32)
    e = np.zeros(0, np.int32)
    kn.merge_delta(e, c, e)                     # one teammate says wall
    assert kn.state.ravel()[c[0]] == OCC
    kn.merge_delta(c, e, e)                     # a second says free: tie, still a wall
    assert kn.state.ravel()[c[0]] == OCC
    kn.merge_delta(c, e, e)                     # a third says free: cleared
    assert kn.state.ravel()[c[0]] == FREE


def test_own_observation_beats_teammates():
    kn = Knowledge(4.0, 4.0, 0.2)
    i, j = kn.cell(np.array([[2.0, 2.0]]))
    kn.own[i[0], j[0]] = True
    kn.state[i[0], j[0]] = FREE
    c = np.array([i[0] * kn.nx + j[0]], np.int32)
    e = np.zeros(0, np.int32)
    for _ in range(3):
        kn.merge_delta(e, c, e)
    assert kn.state[i[0], j[0]] == FREE


@pytest.mark.parametrize("n", range(1, 26))
@pytest.mark.parametrize("rect", [(0.0, 4.0, 11.0, 10.5), (0.0, 10.5, 18.0, 17.0), (0, 0, 3, 9)])
def test_grid_split_covers_the_rectangle(n, rect):
    cells = World.grid_split(rect, n)
    assert len(cells) == n
    area = sum((c[2] - c[0]) * (c[3] - c[1]) for c in cells)
    assert area == pytest.approx((rect[2] - rect[0]) * (rect[3] - rect[1]))
    for c in cells:
        assert rect[0] - 1e-9 <= c[0] < c[2] <= rect[2] + 1e-9
        assert rect[1] - 1e-9 <= c[1] < c[3] <= rect[3] + 1e-9


def test_is_free_means_known_free_floor():
    kn = Knowledge(4.0, 4.0, 0.2)
    kn.state[:] = UNKNOWN
    kn.state[kn.cell(np.array([[1.0, 1.0]]))] = FREE
    kn.state[kn.cell(np.array([[3.0, 3.0]]))] = OCC
    agent = SimpleNamespace(kn=kn, cfg=SimpleNamespace(seed=0), i=0)
    api = DroneAPI(agent)
    assert api.is_free((1.0, 1.0)) is True
    assert api.is_free((2.0, 2.0)) is False     # unknown
    assert api.is_free((3.0, 3.0)) is False     # wall


def test_contact_crash_is_rolled_once_per_contact():
    cfg = make_config(overrides={"drone.crash_on_contact_p": 0.5})
    crashes, trials = 0, 300
    for k in range(trials):
        sw = SimpleNamespace(cfg=cfg, rng=np.random.default_rng(k), _contact_pairs=set(),
                             arena=SimpleNamespace(wall_clearance=lambda P: np.full(len(P), 5.0),
                                                   in_field=lambda P: np.ones(len(P), bool)),
                             airborne=np.ones(2, bool), z=np.full(2, 0.5),
                             p=np.array([[5.0, 5.0], [5.2, 5.0]]), down=[])
        sw.crash = lambda i, reason, sw=sw: sw.down.append(i)
        for _ in range(30):                     # 1 s of overlap at 30 Hz
            Swarm._collisions(sw)
            if sw.down:
                break
        crashes += bool(sw.down)
    assert 0.4 < crashes / trials < 0.6


def test_relaxed_cost_squeezes_through_band_but_not_walls():
    st = np.full((50, 50), FREE, np.int8)
    st[25, :] = OCC
    st[25, 24:27] = FREE                        # 0.6 m gap: narrower than the inflated clearance
    P, cost, blocked, occ = _planner(st, infl=3)
    start, goal = np.array([5.0, 2.0]), np.array([5.0, 8.0])
    dist, pred = P.distances(cost, start, occ=occ)
    assert P.path_to(pred, goal, start, blocked, dist=dist, occ=occ) is None
    rc = P.relaxed_cost(cost, occ)
    rdist, rpred = P.distances(rc, start, occ=occ)
    path = P.path_to(rpred, goal, start, occ, dist=rdist, occ=occ)
    assert path is not None and not _crosses_occ(P, path, occ)
    st[25, 24:27] = OCC                         # gap closed: still unreachable
    P, cost, blocked, occ = _planner(st, infl=3)
    rdist, rpred = P.distances(P.relaxed_cost(cost, occ), start, occ=occ)
    assert P.path_to(rpred, goal, start, occ, dist=rdist, occ=occ) is None
