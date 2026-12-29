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

        def setup(self, world):               # once per drone, before take-off; world = what the team knows
            self.zones = world.split_rect(world.search_rect, self.params["n_zones"])

        def search(self, drone, t):           # called ~5 Hz while the drone is free to search
            ...

A strategy knows only what a real drone would know. Every hook receives a DroneAPI
(`drone`) or, before take-off, a World. Both hold copies of plain values, and strategy code
runs in a process of its own (strategy_worker.py), so the true arena, true poses and
targets that were not detected are out of reach. Two rules follow:

  * Each drone runs its own copy of the strategy. `self`, class attributes and module
    globals are private to that drone; the only way to tell a teammate something is
    drone.broadcast. assign_roles, takeoff_groups and setup run on every drone and must
    come to the same answer everywhere, so make no random choices in them.
  * Every command (run, record, mc, ...) applies the static check first and refuses a file
    that fails it. `python -m safmc_sim strategy check <name>` shows the problems. It allows
    imports of math, numpy, collections, dataclasses, typing, itertools, functools, heapq,
    enum and `from safmc_sim.strategy_api import Strategy`; it rejects private names, file
    access, numpy.random (use drone.rng) and Python's ways of looking behind objects.

CONFIG may set how the drones behave (map, nav, avoid, tasks, strategy, the localisation and
the radio protocol), not the world they fly in (arena, seeds, sensors, physics): see
CONFIG_ALLOWED. Put those in the swarm config, where every strategy gets the same.

Hooks (all optional; the defaults reproduce the built-in behaviour)
-------------------------------------------------------------------
  setup(world)                          once per drone before take-off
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
                                        (subject to loss and airtime); payload: dict of plain values.
                                        size_bytes is the airtime you pay for: give the size on
                                        the drones (at least 2 bytes per decimal number)

World (what the team knows before take-off)
-------------------------------------------
  world.n_drones, world.W, world.H         field size (18 x 18)
  world.start_rect, world.known_rect, world.vra_rect, world.unknown_rect, world.search_rect
                                           rectangles (x0, y0, x1, y1) of the booklet areas
  world.doorway                            nominal doorway centre (x, y) from the booklet diagram
  world.params, world.cfg                  strategy parameters and a read-only copy of the config
                                           (without the seeds)
  world.split_rect(rect, n, axis="x")      n equal strips of a rectangle
  world.grid_split(rect, n)                about n near-square cells covering a rectangle
"""
from __future__ import annotations

import ast
import hashlib
import importlib
import os
import subprocess
import sys
import types
import warnings
import weakref
from pathlib import Path

import numpy as np

from .mapping import FREE
from .strategy_worker import (ALLOWED_IMPORTS, ALLOWED_SUBMODULES, API_NAMES, HOOKS, ROLES, SAFE_BUILTINS,  # noqa: F401
                              Strategy, World, plain, read_msg, unplain, write_msg)

REPO_ROOT = Path(__file__).resolve().parent.parent
STRATEGIES_DIR = Path(os.environ.get("SAFMC_STRATEGIES", REPO_ROOT / "strategies"))
BUILTIN = ("hybrid", "frontier", "sweep", "wallfollow")

# What a strategy's CONFIG may set: whole sections, or single keys of a section.
CONFIG_ALLOWED = {
    "strategy": None, "nav": None, "avoid": None, "tasks": None, "map": None,
    "loc": None, "nanoslam": None, "mcl": None, "amcl": None, "icp_map": None, "uwb_ekf": None,
    "comms": {"protocol", "beacon_hz", "mesh_ttl", "mesh_jitter_s", "msg_repeats", "retries"},
    "swarm": {"group2_frac", "group2_time_s", "takeoff_spread_s"},
}


class StrategyMissing(FileNotFoundError):
    """There is no strategy of that name."""


class StrategyRejected(ValueError):
    """The strategy file fails the static check, so it is not run."""


class StrategyError(RuntimeError):
    """The strategy raised an error (or its process ended) during a mission."""


# ----------------------------------------------------------------------------- simulator side
def world_facts(sim):
    """What the team knows before take-off, as plain values (see World)."""
    a = sim.arena
    cfg = plain(sim.cfg)
    for k in ("seed", "arena_seed"):       # with a seed a strategy could rebuild the arena
        cfg.pop(k, None)
    W, H = float(a.W), float(a.H)
    y_band, y_unk, x_known = float(a.y_band), float(a.y_unknown), float(a.x_known)
    # nominal doorway from the booklet diagram (the real one is jittered and unknown)
    dc = sim.cfg.arena.doorway_center_x
    return {
        "cfg": cfg, "n_drones": int(sim.N), "W": W, "H": H,
        "start_rect": (0.0, 0.0, W, y_band),
        "known_rect": (0.0, y_band, x_known, y_unk),
        "vra_rect": (x_known, y_band, W, y_unk),
        "unknown_rect": (0.0, y_unk, W, H),
        "search_rect": (0.0, y_band, W, H),
        "doorway": (float(np.mean(dc)) if isinstance(dc, (list, tuple)) else float(dc), y_unk),
    }


class DroneAPI:
    """What one drone's strategy may see and do, answered by the simulator's Agent.

    This object stays in the simulator. The strategy holds its counterpart in
    strategy_worker.py, which can only ask for the operations in OPS."""

    OPS = frozenset(("neighbours", "targets", "landed_teammates", "searched_fraction", "frontier_goal", "is_free",
                     "fly_to", "coverage", "follow_lanes", "wall_follow", "hold", "land", "default_search",
                     "broadcast"))

    def __init__(self, agent):
        self._agent = agent
        self.state = "init"         # the strategy's free-form state name, recorded for the review

    def facts(self):
        """The drone's own facts, sent along with every hook call."""
        return {"id": int(self.id), "role": str(self.role), "n_drones": int(self.n_drones), "t": float(self.t),
                "pose": self.pose, "battery_left_s": self.battery_left_s, "time_left_s": self.time_left_s,
                "has_task": bool(self.has_task)}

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
        least = max(1, _least_bytes(list(payload.values())))
        if size_bytes < least:
            raise ValueError(f"this payload can't fit in size_bytes={size_bytes}; it needs at least {least}")
        self._agent.send("x:" + str(kind), {"_payload": dict(payload)}, int(size_bytes), t=self._agent.sim.t)


def _least_bytes(x):
    """A lower bound on what x takes on the radio, so nobody sends a map for the price of a byte."""
    if isinstance(x, (str, bytes)):
        return len(x)
    if isinstance(x, np.ndarray):
        return x.size * min(2, x.itemsize)
    if isinstance(x, dict):
        return sum(_least_bytes(v) for v in x.values()) + sum(_least_bytes(k) for k in x if not isinstance(k, str))
    if isinstance(x, (list, tuple, set, frozenset)):
        return sum(_least_bytes(v) for v in x)
    if isinstance(x, float):
        return 2                                    # a position to the centimetre
    return max(1, (x.bit_length() + 7) // 8) if isinstance(x, int) and not isinstance(x, bool) else 0


class StrategyProcess:
    """Runs a strategy file in its own process (strategy_worker.py) and passes the hooks on.

    The hooks have the same arguments as Strategy's; `api` is the drone's DroneAPI above."""

    def __init__(self, source, path):
        self.path = str(path)
        self._source = source
        self.hooks = frozenset(HOOKS)
        env = dict(os.environ, PYTHONHASHSEED="0")
        for v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "VECLIB_MAXIMUM_THREADS"):
            env[v] = "1"
        worker = Path(__file__).resolve().parent / "strategy_worker.py"
        self._proc = subprocess.Popen([sys.executable, str(worker)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, env=env)
        self.close = weakref.finalize(self, _stop, self._proc)

    def _call(self, *msg, api=None):
        """Send one message and serve the drone's requests until the answer comes."""
        p, cause = self._proc, None
        try:
            write_msg(p.stdin, msg)
            while True:
                r = read_msg(p.stdout)
                if r is None:
                    raise StrategyError(f"{self.path}: the strategy's process ended")
                if r[0] == "ret":
                    return r[1]
                if r[0] == "err":
                    raise StrategyError(f"error in {self.path}\n{r[1]}") from cause
                op = r[1]
                try:
                    if api is None or op not in api.OPS:
                        raise ValueError(f"'{op}' is not available here")
                    ans = ("val", plain(getattr(api, op)(*unplain(r[2]))), bool(api.has_task))
                except Exception as e:  # noqa: BLE001  (raised again inside the strategy)
                    cause = e
                    ans = ("exc", type(e).__name__, str(e))
                write_msg(p.stdin, ans)
        except (BrokenPipeError, ValueError) as e:
            if isinstance(e, ValueError) and not p.stdin.closed:
                raise
            raise StrategyError(f"{self.path}: the strategy's process is no longer running") from e

    def info(self):
        return unplain(self._call("info", self._source, self.path))

    # --- before take-off: every drone's copy runs these
    def start(self, params, world, rng_states):
        self._call("start", self._source, self.path, plain(params), plain(world), rng_states)

    def assign_roles(self):
        return self._call("before_takeoff", "assign_roles")

    def takeoff_groups(self):
        return self._call("before_takeoff", "takeoff_groups")

    def setup(self):
        self.hooks = frozenset(self._call("before_takeoff", "setup"))

    # --- during the mission: a hook the strategy doesn't define costs nothing
    def _hook(self, name, api, *args):
        r, api.state = self._call("hook", int(api.id), name, plain(args), api.facts(), api=api)
        return r

    def on_decide(self, api, t):
        return "on_decide" in self.hooks and self._hook("on_decide", api, t)

    def search(self, api, t):
        if "search" in self.hooks:
            self._hook("search", api, t)
        else:
            api.default_search()

    def may_land(self, api, t):
        return self._hook("may_land", api, t) if "may_land" in self.hooks else None

    def on_detect(self, api, tid, kind, pos, t):
        if "on_detect" in self.hooks:
            self._hook("on_detect", api, tid, kind, pos, t)

    def on_message(self, api, kind, payload, origin, t):
        if "on_message" in self.hooks:
            self._hook("on_message", api, kind, payload, origin, t)

    def on_landed(self, api, t):
        if "on_landed" in self.hooks:
            self._hook("on_landed", api, t)


def _stop(proc):
    for f in (proc.stdin, proc.stdout):
        try:
            f.close()
        except OSError:
            pass
    try:
        proc.wait(0.5)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()


def drone_rng_state(seed, i):
    """State of drone i's random stream. The strategy gets the state, not the seed behind it."""
    return plain(np.random.PCG64(np.random.SeedSequence([int(seed) + 7, int(i)])).state)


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
    raise StrategyMissing(f"strategy '{st.name}' is not built in and {p} does not exist")


_checked = {}       # (path, source hash) -> (problems, info); a file is checked again once it changes


def _check(path):
    path = Path(path).resolve()
    source = path.read_text(encoding="utf-8")
    key = (str(path), hashlib.sha256(source.encode()).hexdigest())
    if key not in _checked:
        probs, info = lint(source), None
        if not probs:                # never run a file that failed the checks above
            p = StrategyProcess(source, path)
            try:
                info = p.info()
                probs = config_problems(info["CONFIG"])
            except StrategyError as e:
                probs = [f"cannot load: {str(e).strip()}"]
            finally:
                p.close()
        _checked[key] = (probs, info)
    return source, *_checked[key]


def load_checked(path):
    """(source, info) of a strategy file that passes the static check; StrategyRejected if not."""
    source, probs, info = _check(path)
    if probs:
        raise StrategyRejected(f"{path} fails the strategy check, so it was not run:\n  " + "\n  ".join(probs))
    return source, info


def strategy_info(path):
    """name, description, CONFIG and params (the names in PARAMS) of a strategy file."""
    return types.SimpleNamespace(**load_checked(path)[1])


def make_strategy(cfg):
    path = resolve_path(cfg)
    if path is None:
        return None, None
    return StrategyProcess(load_checked(path)[0], path), path


def file_sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()[:16] if path else None


# ----------------------------------------------------------------------------- static check
FORBIDDEN_ATTRS = {"sim", "swarm", "arena", "net", "truth_kn", "agents"}
# ways from a harmless object to Python's internals, to files or to raw memory
INTERNAL_ATTRS = {"gi_frame", "gi_code", "cr_frame", "cr_code", "ag_frame", "ag_code", "tb_frame", "tb_next", "f_back",
                  "f_globals", "f_locals", "f_builtins", "f_code", "with_traceback", "mro", "format_map", "tofile",
                  "dump", "ctypes", "seed_seq", "bit_generator"}
MODULE_DENIED = {
    "numpy": {"load", "save", "savez", "savez_compressed", "loadtxt", "savetxt", "genfromtxt", "fromfile", "fromregex",
              "memmap", "seterrcall", "geterrcall", "set_printoptions", "get_printoptions", "info", "test",
              "show_config", "show_runtime", "get_include"},
    "typing": {"get_type_hints", "ForwardRef", "evaluate_forward_ref"},
}
METHOD_DUNDERS = {"__init__", "__post_init__"}


def static_check(path):
    """Lint a strategy file. Returns a list of problems (empty = OK).

    Truth stays out of reach because strategies run in their own process; this check stops
    what a process boundary can't, such as reading files or guessing seeds, and tells an
    honest author early. Every command that flies a strategy applies it."""
    return list(_check(path)[1])


def config_problems(config):
    out = []
    for k, v in config.items():
        keys = [k] if "." in k or not isinstance(v, dict) else [f"{k}.{x}" for x in v]
        for key in keys:
            sec, _, rest = key.partition(".")
            ok = CONFIG_ALLOWED.get(sec, ())
            if ok is not None and rest.split(".")[0] not in ok:
                out.append(f"CONFIG may not set '{key}': it changes the world or the hardware, not the strategy. "
                           "Put it in the swarm config, so every strategy flies under the same conditions")
    return out


def lint(source):
    """Problems visible in the source text alone; nothing is run."""
    try:
        tree = ast.parse(source)
    except (SyntaxError, ValueError) as e:
        return [f"syntax error line {getattr(e, 'lineno', '?')}: {getattr(e, 'msg', e)}"]
    v = _Lint()
    v.collect(tree)
    v.visit(tree)
    return [f"line {n}: {msg}" for n, msg in sorted(v.probs)]


class _Lint(ast.NodeVisitor):
    def __init__(self):
        self.probs = set()
        self.modules = {}           # local name -> module it was imported as
        self.names = set()          # every name the file defines
        self.scopes = []            # enclosing (kind, name of the method's own-object parameter)

    def bad(self, node, msg):
        self.probs.add((node.lineno, msg))

    # ---- names and imports first, so use before definition is fine
    def collect(self, tree):
        for n in ast.walk(tree):
            if isinstance(n, ast.Import):
                for a in n.names:
                    if a.name not in ALLOWED_IMPORTS | ALLOWED_SUBMODULES:
                        self.bad(n, f"import '{a.name}' is not allowed")
                    elif a.name.startswith("safmc_sim"):
                        self.bad(n, "write 'from safmc_sim.strategy_api import Strategy'")
                    else:
                        self.modules[a.asname or a.name.split(".")[0]] = a.name if a.asname else a.name.split(".")[0]
            elif isinstance(n, ast.ImportFrom):
                mod = n.module or ""
                if n.level or mod not in ALLOWED_IMPORTS | ALLOWED_SUBMODULES:
                    self.bad(n, f"'from {'.' * n.level}{mod} import' is not allowed")
                    continue
                for a in n.names:
                    if mod == "safmc_sim.strategy_api":
                        if a.name not in API_NAMES:
                            self.bad(n, f"strategy_api offers {', '.join(API_NAMES)}, not '{a.name}'")
                    elif a.name == "*":
                        self.bad(n, f"import the names you need from {mod}, not *")
                    elif mod != "__future__":
                        sub = self.member(n, mod, a.name)
                        if sub:
                            self.modules[a.asname or a.name] = sub
                    self.names.add(a.asname or a.name)
            elif isinstance(n, ast.Name) and not isinstance(n.ctx, ast.Load):
                self.names.add(n.id)
            elif isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                self.names.add(n.name)
            elif isinstance(n, ast.arg):
                self.names.add(n.arg)
            elif isinstance(n, (ast.ExceptHandler, ast.MatchAs, ast.MatchStar)) and n.name:
                self.names.add(n.name)
            elif isinstance(n, ast.MatchMapping) and n.rest:
                self.names.add(n.rest)
        for n in self.names & set(self.modules):
            if n in self.modules and any(isinstance(x, ast.Name) and x.id == n and not isinstance(x.ctx, ast.Load)
                                         for x in ast.walk(tree)):
                self.probs.add((1, f"'{n}' is a module here; don't assign to it"))

    def member(self, node, mod, name):
        """Checks module attribute mod.name. Returns the full name if it is an allowed submodule."""
        full = f"{mod}.{name}"
        if full in ALLOWED_SUBMODULES:
            return full
        if full == "numpy.random":
            self.bad(node, "numpy.random is not allowed: use drone.rng, which makes runs repeatable")
        elif name in MODULE_DENIED.get(mod.split(".")[0], ()):
            self.bad(node, f"'{full}' is not allowed")
        else:
            with warnings.catch_warnings():
                warnings.simplefilter("ignore")
                try:
                    obj = getattr(importlib.import_module(mod), name, None)
                except Exception:  # noqa: BLE001
                    obj = None
            if isinstance(obj, types.ModuleType):
                self.bad(node, f"'{full}' leads to another module and is not allowed")
        return None

    def module_of(self, node):
        """Full module name when node is a module (np, np.linalg), else None."""
        if isinstance(node, ast.Name):
            return self.modules.get(node.id)
        if isinstance(node, ast.Attribute):
            m = self.module_of(node.value)
            if m and f"{m}.{node.attr}" in ALLOWED_SUBMODULES:
                return f"{m}.{node.attr}"
        return None

    # ---- the walk
    def visit_ClassDef(self, node):
        self.scopes.append(("class", None))
        self.generic_visit(node)
        self.scopes.pop()

    def visit_FunctionDef(self, node):
        args = node.args.posonlyargs + node.args.args
        own = None
        if self.scopes and self.scopes[-1][0] == "class" and args and args[0].arg in ("self", "cls") \
                and not any(isinstance(d, ast.Name) and d.id == "staticmethod" for d in node.decorator_list):
            own = args[0].arg
        self.function(node, own)

    visit_AsyncFunctionDef = visit_FunctionDef

    def visit_Lambda(self, node):
        self.function(node, None)

    def function(self, node, own):
        a = node.args
        names = {x.arg for x in a.posonlyargs + a.args + a.kwonlyargs + [y for y in (a.vararg, a.kwarg) if y]}
        if own is None:            # an inner function still sees the method's self, unless it renames it
            outer = self.scopes[-1][1] if self.scopes and self.scopes[-1][0] == "function" else None
            own = outer if outer not in names else None
        self.scopes.append(("function", own))
        self.generic_visit(node)
        self.scopes.pop()

    def attr(self, node, name, own=False):
        if name in FORBIDDEN_ATTRS:
            self.bad(node, f"'.{name}' reaches simulator truth; use the DroneAPI/World")
        elif name in INTERNAL_ATTRS:
            self.bad(node, f"'.{name}' is not allowed")
        elif name.startswith("_") and name not in METHOD_DUNDERS and not (own and not name.endswith("__")):
            self.bad(node, f"private attribute '.{name}' is not allowed")

    def visit_Attribute(self, node):
        own = isinstance(node.value, ast.Name) and self.scopes and node.value.id == self.scopes[-1][1]
        self.attr(node, node.attr, own)
        if self.module_of(node):            # np.linalg on its own; np.linalg.norm never gets here
            self.bad(node, f"use '{self.module_of(node)}' only as {self.module_of(node)}.<name>")
            return
        mod = self.module_of(node.value)
        if mod:
            if not isinstance(node.ctx, ast.Load):
                self.bad(node, f"changing '{mod}' is not allowed")
            elif not node.attr.startswith("_"):
                self.member(node, mod, node.attr)
            return
        if node.attr == "format":
            v = node.value
            if not (isinstance(v, ast.Constant) and isinstance(v.value, str) and "._" not in v.value and "[_" not in v.value):
                self.bad(node, "'.format' is only allowed on a literal text; use an f-string")
        self.visit(node.value)

    def visit_Name(self, node):
        if not isinstance(node.ctx, ast.Load):
            if self.scopes and node.id == self.scopes[-1][1]:
                self.bad(node, f"'{node.id}' can't be replaced")
        elif node.id in self.modules:       # visit_Attribute handles np.something
            self.bad(node, f"use '{node.id}' only as {node.id}.<name>")
        elif node.id not in self.names and (node.id not in SAFE_BUILTINS or node.id in ("getattr", "hasattr", "type")):
            self.bad(node, f"'{node.id}' is not allowed (or not defined)")

    def visit_Call(self, node):
        f = node.func
        if isinstance(f, ast.Name) and f.id not in self.names and not node.keywords:
            if f.id == "type" and len(node.args) == 1:
                return self.visit(node.args[0])
            if f.id in ("getattr", "hasattr") and len(node.args) >= 2:
                k = node.args[1]
                if isinstance(k, ast.Constant) and isinstance(k.value, str):
                    a = node.args[0]
                    self.attr(node, k.value, isinstance(a, ast.Name) and bool(self.scopes) and a.id == self.scopes[-1][1])
                    if k.value == "format":
                        self.bad(node, "'.format' is only allowed on a literal text; use an f-string")
                else:
                    self.bad(node, f"{f.id} needs a fixed name in quotes")
                for x in node.args:
                    self.visit(x)
                return None
        return self.generic_visit(node)

    def visit_MatchClass(self, node):
        for k in node.kwd_attrs:
            self.attr(node, k)
        self.generic_visit(node)
