"""Plug-in strategies: the interface every file in strategies/ implements.

Terminology
-----------
A *strategy* is how the swarm behaves: which roles the drones get, how each drone
searches, when it may take a landing task, and what it tells its teammates. Each
drone runs it as a small *state machine* (states such as SEARCH_ZONE, WAIT_FOR_TASK,
GOTO, LAND), so "state machine" is the right word for the per-drone logic. The full
setup you test (strategy + localisation method + comms protocol + swarm size) is
called a *configuration* here; the localisation and comms parts live in the swarm
config file, or in the strategy's CONFIG when the strategy depends on them.

Writing a strategy
------------------
Make a folder strategies/<name>/ with:
  spec.md      the plain-language description of the state machine (input to the AI writer)
  strategy.py  a module that defines exactly one subclass of Strategy, named Strategy
               or any name ending in "Strategy"

    from safmc_sim.strategy_api import Strategy

    class ZoneSplitStrategy(Strategy):
        name = "zone_split"
        description = "Each drone searches its own zone, then joins the shared frontier."
        PARAMS = {"n_zones": 6}                # defaults; override with strategy.params.n_zones
        CONFIG = {"map.share": True}          # config this strategy needs (the swarm config can override)

        def setup(self, world):               # once, before take-off; world = what the team knows
            self.zones = world.split_rect(world.search_rect, self.params["n_zones"])

        def search(self, drone, t):           # called ~5 Hz while the drone is free to search
            ...

Only use what a real drone would know. Every hook receives a DroneAPI (`drone`) and,
in setup, a World. Neither gives access to the true arena, true poses or targets that
were not detected: the static check (`python -m safmc_sim strategy check <name>`)
rejects attribute access to sim, swarm, arena, net and to private names, and imports
other than the allowed modules.

Hooks (all optional; the defaults reproduce the built-in behaviour)
-------------------------------------------------------------------
  setup(world)                          once before take-off
  assign_roles(world) -> list[str]      one role per drone: "explorer" | "searcher" | "reporter"
                                        | any custom role name. Reporters never take landing tasks
                                        and report the victim count at tasks.report_time_s.
  takeoff_groups(world) -> list[int]    optional: group 1 or 2 per drone (booklet: at most 2 groups)
  on_decide(drone, t) -> bool           called every decision tick while airborne, before the default
                                        logic (after the battery/deadline check). Return True to take
                                        over the tick (you then must command the drone yourself).
  search(drone, t)                      what a free drone does (default: built-in search)
  may_land(drone, t) -> bool | None     may this drone take a landing task now? None = default rule
  on_detect(drone, tid, kind, pos, t)   this drone confirmed a new marker (kind: regular|bonus|fire|comms)
  on_message(drone, kind, payload, origin, t)  a custom message arrived (see drone.broadcast)
  on_landed(drone, t)                   this drone landed

DroneAPI (what one drone knows and can do)
------------------------------------------
  drone.id, drone.role, drone.n_drones, drone.t
  drone.pose            estimated (x, y, yaw) in the arena frame [m, rad] (its localisation estimate)
  drone.state           free-form state name; set it, it is recorded for the review
  drone.memory          dict, private per-drone storage for your state machine
  drone.params          the strategy parameters (PARAMS updated with strategy.params)
  drone.rng             numpy Generator for this drone (use it instead of random)
  drone.battery_left_s  estimated seconds of flight left before the battery failsafe
  drone.time_left_s     seconds until the 10-minute limit
  drone.neighbours()    {id: {"pos", "mode", "goal", "age_s"}} from received beacons
  drone.targets()       {tid: {"type", "pos", "n"}} markers known to this drone (own + received)
  drone.landed_teammates()  {id: (pos, [target ids covered])}
  drone.has_task        True while the drone is busy with a landing task
  drone.searched_fraction(rect=None)   share of searchable floor this drone believes searched
  drone.frontier_goal(rect=None, shared=True) -> (x, y) | None
                        best unsearched spot by gain / travel cost; rect limits the search area;
                        shared=False ignores teammates' goals (individual frontier)
  drone.is_free(p)      True if the drone's map (its own plus teammates' shared cells) says p is
                        free floor (False for a wall or for unknown space)
  Commands (call at most one per tick):
  drone.fly_to(p, speed=None) -> bool   plan around known walls and fly; False if unreachable
  drone.coverage(region="all"|"known"|"unknown"|rect)   built-in coverage-frontier search
  drone.follow_lanes(rect=None, spacing=None) -> bool   boustrophedon lanes; False when finished
  drone.wall_follow()                   mapless wall following
  drone.hold()                          hover in place
  drone.land(reason="strategy")         land here (counts for nothing unless near a target)
  drone.default_search()                the configured built-in search
  drone.broadcast(kind, payload, size_bytes)  send a custom message over the simulated radio
                                        (subject to loss and airtime); payload: dict of plain values

World (what the team knows before take-off)
-------------------------------------------
  world.n_drones, world.W, world.H         field size (18 x 18)
  world.start_rect, world.known_rect, world.vra_rect, world.unknown_rect, world.search_rect
                                           rectangles (x0, y0, x1, y1) of the booklet areas
  world.doorway                            nominal doorway centre (x, y) from the booklet diagram
  world.params, world.cfg                  strategy parameters and the full (read-only) config
  world.split_rect(rect, n, axis="x")      n equal strips of a rectangle
  world.grid_split(rect, n)                about n near-square cells covering a rectangle
"""
from __future__ import annotations

import ast
import hashlib
import importlib.util
import math
import os
import sys
from pathlib import Path

import numpy as np

from .mapping import FREE

ROLES = ("explorer", "searcher", "reporter")
ALLOWED_IMPORTS = {"math", "numpy", "collections", "dataclasses", "typing", "itertools", "functools", "heapq",
                   "enum", "safmc_sim.strategy_api", "__future__"}
FORBIDDEN_ATTRS = {"sim", "swarm", "arena", "net", "truth_kn", "agents", "_agent", "_sim"}
FORBIDDEN_NAMES = {"open", "exec", "eval", "compile", "__import__", "globals", "locals", "vars", "input",
                   "breakpoint", "setattr", "delattr", "memoryview"}
REPO_ROOT = Path(__file__).resolve().parent.parent
STRATEGIES_DIR = Path(os.environ.get("SAFMC_STRATEGIES", REPO_ROOT / "strategies"))
BUILTIN = ("hybrid", "frontier", "sweep", "wallfollow")


class Strategy:
    """Base class. Subclass it and override the hooks you need."""
    name = "base"
    description = ""
    PARAMS: dict = {}
    CONFIG: dict = {}

    def __init__(self, params=None):
        self.params = dict(self.PARAMS)
        self.params.update(params or {})

    # --- hooks (defaults = built-in behaviour)
    def setup(self, world):
        pass

    def assign_roles(self, world):
        return None

    def takeoff_groups(self, world):
        return None

    def on_decide(self, drone, t):
        return False

    def search(self, drone, t):
        drone.default_search()

    def may_land(self, drone, t):
        return None

    def on_detect(self, drone, tid, kind, pos, t):
        pass

    def on_message(self, drone, kind, payload, origin, t):
        pass

    def on_landed(self, drone, t):
        pass


# ----------------------------------------------------------------------------- views
class World:
    """Read-only view of what the team knows before take-off (booklet layout, no truth)."""

    def __init__(self, sim, params):
        a = sim.arena
        self._a = a
        self.cfg = sim.cfg
        self.params = params
        self.n_drones = sim.N
        self.W, self.H = float(a.W), float(a.H)
        self.start_rect = (0.0, 0.0, self.W, float(a.y_band))
        self.known_rect = (0.0, float(a.y_band), float(a.x_known), float(a.y_unknown))
        self.vra_rect = (float(a.x_known), float(a.y_band), self.W, float(a.y_unknown))
        self.unknown_rect = (0.0, float(a.y_unknown), self.W, self.H)
        self.search_rect = (0.0, float(a.y_band), self.W, self.H)
        # nominal doorway from the booklet diagram (the real one is jittered and unknown)
        dc = self.cfg.arena.doorway_center_x
        self.doorway = (float(np.mean(dc)) if isinstance(dc, (list, tuple)) else float(dc), float(a.y_unknown))

    @staticmethod
    def split_rect(rect, n, axis="x"):
        x0, y0, x1, y1 = rect
        n = max(1, int(n))
        out = []
        for k in range(n):
            if axis == "x":
                w = (x1 - x0) / n
                out.append((x0 + k * w, y0, x0 + (k + 1) * w, y1))
            else:
                h = (y1 - y0) / n
                out.append((x0, y0 + k * h, x1, y0 + (k + 1) * h))
        return out

    @staticmethod
    def grid_split(rect, n):
        x0, y0, x1, y1 = rect
        n = max(1, int(n))
        w, h = x1 - x0, y1 - y0
        nx = max(1, min(n, int(round(math.sqrt(n * w / max(h, 1e-6))))))
        ny = max(1, int(math.ceil(n / nx)))
        cells = []
        for j in range(ny):
            # the last row takes the cells left over, stretched across the full width,
            # so the n cells always cover the whole rectangle
            k = nx if j < ny - 1 else n - nx * (ny - 1)
            for i in range(k):
                cells.append((x0 + i * w / k, y0 + j * h / ny, x0 + (i + 1) * w / k, y0 + (j + 1) * h / ny))
        return cells


class DroneAPI:
    """What one drone's strategy code may see and do. Wraps the simulator's Agent."""

    def __init__(self, agent):
        self._agent = agent
        self.memory = {}
        self.state = "init"
        ss = np.random.SeedSequence([int(agent.cfg.seed) + 7, int(agent.i)])
        self.rng = np.random.default_rng(ss)

    # ---- facts
    @property
    def id(self):
        return self._agent.i

    @property
    def role(self):
        return self._agent.role

    @property
    def n_drones(self):
        return self._agent.sim.N

    @property
    def t(self):
        return self._agent.sim.t

    @property
    def pose(self):
        return tuple(float(x) for x in self._agent.est)

    @property
    def params(self):
        return self._agent.sim.strategy.params

    @property
    def battery_left_s(self):
        a = self._agent
        sw = a.sim.swarm
        return float(sw.energy[a.i] - a.cfg.drone.battery_land_frac * sw.endurance[a.i])

    @property
    def time_left_s(self):
        return float(self._agent.sim.t_deadline - self._agent.sim.t)

    @property
    def has_task(self):
        return self._agent.task is not None or self._agent.mode in ("approach", "landing")

    def neighbours(self):
        t = self._agent.sim.t
        return {j: {"pos": tuple(np.asarray(n["pos"], float)), "mode": n["mode"],
                    "goal": None if n["goal"] is None else tuple(np.asarray(n["goal"], float)), "age_s": t - n["t"]}
                for j, n in self._agent.nbr.items()}

    def targets(self):
        return {tid: {"type": d["type"], "pos": tuple(np.asarray(d["pos"], float)), "n": d["n"]}
                for tid, d in self._agent.targets.items()}

    def landed_teammates(self):
        return {j: (tuple(np.asarray(p, float)), list(c)) for j, (p, c, _) in self._agent.landed.items()}

    def searched_fraction(self, rect=None):
        a = self._agent
        kn = a.kn
        m = a._region_mask(rect if rect is not None else "all") & (kn.state != 2)
        a.work["grid"] += 3 * kn.state.size
        return float(kn.searched[m].mean()) if m.any() else 1.0

    def frontier_goal(self, rect=None, shared=True):
        a = self._agent
        g = a._pick_cov_goal(a.sim.t, rect if rect is not None else "all", shared=shared)
        return None if g is None else (float(g[0]), float(g[1]))

    def is_free(self, p):
        a = self._agent
        i, j = a.kn.cell(np.asarray(p, float)[None])
        return int(a.kn.state[i[0], j[0]]) == FREE

    # ---- commands
    def fly_to(self, p, speed=None):
        a = self._agent
        return bool(a._fly_to(np.asarray(p, float), a.sim.t, speed or a.cfg.nav.speed))

    def coverage(self, region="all"):
        self._agent._coverage(self._agent.sim.t, region)

    def follow_lanes(self, rect=None, spacing=None):
        a = self._agent
        if rect is not None and (getattr(a, "_lane_rect", None) != tuple(rect)):
            sp = spacing or getattr(a.sim, "lane_spacing", None) or max(
                0.4, a.cfg.strategy.lane_factor * 2 * a.sim.footprint.half_width(a.cfg.nav.speed))
            a.make_lanes(tuple(rect), sp)
            a._lane_rect = tuple(rect)
        if not a.lanes or a.lane_k >= len(a.lanes):
            return False
        wp = a.lanes[a.lane_k]
        if np.linalg.norm(a.est[:2] - wp) < a.cfg.nav.goal_tol + 0.1:
            a.lane_k += 1
            a.path = None
            return a.lane_k < len(a.lanes)
        if not a._fly_to(wp, a.sim.t, a.cfg.nav.speed):
            a.lane_k += 1
            a.path = None
        return True

    def wall_follow(self):
        self._agent._wallfollow(self._agent.sim.t)

    def hold(self):
        self._agent._hold(self._agent.sim.t)

    def land(self, reason="strategy"):
        self._agent._land(self._agent.sim.t, reason)

    def default_search(self):
        self._agent._builtin_search(self._agent.sim.t)

    def broadcast(self, kind, payload, size_bytes=24):
        if kind in ("beacon", "target", "bid", "lock", "landed", "map", "keyframe", "assign"):
            raise ValueError(f"'{kind}' is a built-in message kind; pick another name")
        self._agent.send("x:" + str(kind), {"_payload": dict(payload)}, int(size_bytes), t=self._agent.sim.t)


# ----------------------------------------------------------------------------- loading
def strategy_dir(name):
    return STRATEGIES_DIR / name


def resolve_path(cfg):
    st = cfg.strategy
    if st.get("path"):
        return Path(st.path)
    p = strategy_dir(st.name) / "strategy.py"
    if p.exists():
        return p
    if st.name in BUILTIN:
        return None
    raise FileNotFoundError(f"strategy '{st.name}' is not built in and {p} does not exist")


def _load_module(path):
    path = Path(path).resolve()
    key = "safmc_strategy_" + hashlib.sha1(str(path).encode()).hexdigest()[:10]
    spec = importlib.util.spec_from_file_location(key, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[key] = mod
    spec.loader.exec_module(mod)
    return mod


def strategy_class(path):
    mod = _load_module(path)
    cands = [v for k, v in vars(mod).items() if isinstance(v, type) and issubclass(v, Strategy) and v is not Strategy
             and (k == "Strategy" or k.endswith("Strategy")) and v.__module__ == mod.__name__]
    if len(cands) != 1:
        raise ValueError(f"{path}: expected exactly one Strategy subclass, found {len(cands)}")
    return cands[0]


def strategy_config(path):
    """CONFIG overrides that a strategy file declares (applied before the swarm config)."""
    if path is None:
        return {}
    return dict(strategy_class(path).CONFIG)


def make_strategy(cfg):
    path = resolve_path(cfg)
    if path is None:
        return None, None
    cls = strategy_class(path)
    return cls(dict(cfg.strategy.get("params") or {})), path


def file_sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()[:16] if path else None


# ----------------------------------------------------------------------------- static check
def static_check(path):
    """Lint a strategy file. Returns a list of problems (empty = OK).

    This is a guard against accidental cheating (reading the true arena) and obvious
    misuse, not a security sandbox: read any AI-written strategy before running it."""
    src = Path(path).read_text()
    probs = []
    try:
        tree = ast.parse(src)
    except SyntaxError as e:
        return [f"syntax error line {e.lineno}: {e.msg}"]
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for n in node.names:
                if n.name.split(".")[0] not in ALLOWED_IMPORTS and n.name not in ALLOWED_IMPORTS:
                    probs.append(f"line {node.lineno}: import '{n.name}' is not allowed")
        elif isinstance(node, ast.ImportFrom):
            mod = node.module or ""
            if mod not in ALLOWED_IMPORTS and mod.split(".")[0] not in ALLOWED_IMPORTS - {"safmc_sim"}:
                probs.append(f"line {node.lineno}: 'from {mod} import' is not allowed")
        elif isinstance(node, ast.Attribute):
            if node.attr in FORBIDDEN_ATTRS:
                probs.append(f"line {node.lineno}: '.{node.attr}' reaches simulator truth; use the DroneAPI/World")
            elif node.attr.startswith("_") and not (isinstance(node.value, ast.Name) and node.value.id in ("self", "cls")) \
                    and not (node.attr.startswith("__") and node.attr.endswith("__") and node.attr in ("__init__",)):
                probs.append(f"line {node.lineno}: private attribute '.{node.attr}' is not allowed")
        elif isinstance(node, ast.Name) and node.id in FORBIDDEN_NAMES:
            probs.append(f"line {node.lineno}: '{node.id}' is not allowed")
    if probs:   # never import (and so run) a file that failed the checks above
        return probs
    try:
        cls = strategy_class(path)
        roles_ok = isinstance(cls.PARAMS, dict) and isinstance(cls.CONFIG, dict)
        if not roles_ok:
            probs.append("PARAMS and CONFIG must be dicts")
    except Exception as e:  # noqa: BLE001
        probs.append(f"cannot load: {type(e).__name__}: {e}")
    return probs
