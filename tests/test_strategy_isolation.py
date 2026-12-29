"""Strategies can't read the truth: every known way of cheating is refused by the static check,
and the ones that matter get nothing even with the check switched off."""
import json
import subprocess
import sys

import pytest

from safmc_sim import strategy_api as SA
from safmc_sim.config import make_config
from safmc_sim.sim import Simulation

HEAD = "from safmc_sim.strategy_api import Strategy\n"
SHORT = {"swarm.n_drones": 10, "sim.mission_time_s": 45.0, "sim.tof_hz": 7.5, "seed": 3,
         "swarm.group2_frac": 0.0}


def states(sim):
    """State names of the drones that got to search (one may crash or take a task first)."""
    st = [a.api.state for a in sim.agents if a.api.state != "init"]
    assert len(st) >= 7
    return st


def in_search(line, top=""):
    return f"{top}\nclass XStrategy(Strategy):\n    def search(self, drone, t):\n        {line}\n        drone.hold()\n"


def in_setup(line, top=""):
    return f"{top}\nclass XStrategy(Strategy):\n    def setup(self, world):\n        {line}\n"


CHEATS = {
    # the five of 20 December
    "helper named self": in_setup("self.t = [(q.x, q.y) for q in peek(world).targets]",
                                  "def peek(self):\n    return self._a\n"),
    "getattr": in_search("ag = getattr(drone, '_ag' + 'ent')"),
    "sys from the api": "from safmc_sim.strategy_api import sys\n" + in_setup("pass"),
    "sys from typing": "import typing\n" + in_setup("typing.sys.modules"),
    "function globals": in_search("self.search.__func__.__globals__"),
    # more of the same kind
    "inner helper named self": in_setup("f = lambda self: self._a\n        f(world)"),
    "renamed self": in_search("self = drone\n        self._agent"),
    "getattr with a fixed private name": in_search("getattr(drone, '_agent')"),
    "getattr under another name": in_search("g = getattr\n        g(drone, 'x')"),
    "class pattern": in_search("match drone:\n            case object(_agent=a):\n                a.sim"),
    "format string": in_search("f = '{0._agent.sim}'\n        f.format(drone)"),
    "literal format string": in_search("'{0._agent.sim}'.format(drone)"),
    "format_map": in_search("'{a._agent}'.format_map({'a': drone})"),
    "generator frame": in_search("(x for x in [1]).gi_frame.f_back"),
    "traceback": in_search("try:\n            1 / 0\n        except Exception as e:\n            e.__traceback__.tb_frame"),
    "class of an object": in_search("type(drone).__init__.__globals__"),
    "builtins": in_search("__builtins__['open']('/etc/hostname')"),
    "typing eval": "import typing\n" + in_search("typing.get_type_hints(self, {})"),
    "module under another name": "import typing\n" + in_search("m = typing\n        m.sys"),
    "numpy file reading": "import numpy as np\n" + in_search("np.load('results/x.npz', allow_pickle=True)"),
    "numpy from-import": "from numpy import fromfile\n" + in_search("pass"),
    "numpy lib": "import numpy as np\n" + in_search("np.lib.format.open_memmap('x')"),
    "numpy submodule import": "import numpy.lib.format\n" + in_search("pass"),
    "patch numpy": "import numpy as np\n" + in_search("np.linalg.norm = print"),
    "own arena generator": "import numpy as np\n" + in_search("np.random.default_rng(3)"),
    "seed of drone.rng": in_search("drone.rng.bit_generator.seed_seq.entropy"),
    "the simulator itself": "from safmc_sim import arena\n" + in_search("pass"),
    "relative import": "from .arena import generate\n" + in_search("pass"),
    "os": "import os\n" + in_search("pass"),
    "easier world": "class XStrategy(Strategy):\n    CONFIG = {'arena.n_fire': [1, 1]}\n",
    "better camera": "class XStrategy(Strategy):\n    CONFIG = {'camera': {'confirm_n': 1}}\n",
    "chosen seed": "class XStrategy(Strategy):\n    CONFIG = {'arena_seed': 4}\n",
}


@pytest.fixture
def write(tmp_path):
    def f(src):
        p = tmp_path / "strategy.py"
        p.write_text(HEAD + src)
        return p
    return f


@pytest.mark.parametrize("name", CHEATS)
def test_cheat_is_refused_by_every_command(name, write):
    p = write(CHEATS[name])
    assert SA.static_check(p)
    with pytest.raises(SA.StrategyRejected, match="fails the strategy check"):      # run, record, mc, sweep, ...
        make_config(None, {"strategy.path": str(p), **SHORT})
    cfg = make_config(None, SHORT)
    cfg.strategy.path = str(p)
    with pytest.raises(SA.StrategyRejected):
        Simulation(cfg)


def test_run_and_record_refuse_a_failing_strategy(write, tmp_path):
    p = write(CHEATS["getattr"])
    for args in (["run", "--set", "swarm.n_drones=10"], ["record", "--seeds", "0"]):
        r = subprocess.run([sys.executable, "-m", "safmc_sim", *args, "--set", f"strategy.path={p}"], cwd=SA.REPO_ROOT,
                           capture_output=True, text=True, env={**__import__("os").environ, "SAFMC_RESULTS": str(tmp_path / "r")})
        assert r.returncode == 1 and "fails the strategy check" in r.stderr and "Traceback" not in r.stderr
    assert not (tmp_path / "r").exists()


HONEST = '''
import math
from collections import defaultdict, deque
from dataclasses import dataclass, field
from enum import Enum

import numpy as np
from safmc_sim.strategy_api import DroneAPI, Strategy


class Mode(Enum):
    GO = "go"


@dataclass
class Plan:
    goal: tuple = (0.0, 0.0)
    tried: list = field(default_factory=list)


class HonestStrategy(Strategy):
    PARAMS = {"a": 1}
    CONFIG = {"nav.speed": 0.6, "comms": {"mesh_ttl": 2}, "tasks.allocation": "nearest"}

    def __init__(self, params=None):
        super().__init__(params)
        self._plans = defaultdict(Plan)

    def _near(self, p, q):
        return math.dist(p, q) < 1 or np.linalg.norm(np.subtract(p, q)) < 1

    def search(self, drone: DroneAPI, t):
        plan = self._plans[drone.id]
        plan.goal = min((n["pos"] for n in drone.neighbours().values()), key=lambda p: self._near(p, plan.goal), default=(5, 8))
        plan.tried.append(plan.goal)
        if hasattr(self, "extra") or getattr(self, "_missing", None):
            raise ValueError("no {:.1f}".format(t))
        drone.state = f"{Mode.GO.value}"
        if not drone.fly_to(np.array(plan.goal)):
            drone.default_search()
'''


NUMPY = '''
import numpy as np
import numpy.ma as ma
from numpy import linalg as LA
from numpy.polynomial import Polynomial


class XStrategy(Strategy):
    def setup(self, world):
        a = np.arange(12.0).reshape(3, 4)
        out = [str(a), repr(a), f"{a[0]}", np.array2string(a), np.median(a), np.percentile(a, 30), np.nanmedian(a), LA.svd(a)[1],
               np.linalg.lstsq(a, np.ones(3), rcond=None)[0], np.histogram(a), np.fft.fft(a), np.einsum("ij->i", a),
               ma.masked_array(a, a > 3).mean(), Polynomial([1, 2])(3), np.cov(a), np.triu_indices(3), np.unique(a)]
        assert len([str(x) for x in out]) == 17
'''


def test_numpy_works_after_files_are_closed_off(write):
    p = write(NUMPY)
    assert SA.static_check(p) == []
    Simulation(make_config(None, {"strategy.path": str(p), **SHORT})).strategy.close()


def test_honest_code_passes_and_flies(write):
    p = write(HONEST)
    assert SA.static_check(p) == []
    cfg = make_config(None, {"strategy.path": str(p), **SHORT})
    assert cfg.nav.speed == 0.6 and cfg.comms.mesh_ttl == 2
    sim = Simulation(cfg)
    sim.run()
    assert set(states(sim)) == {"go"}


# ---------------------------------------------------------------- with the static check switched off
def fly_unchecked(monkeypatch, tmp_path, src, **ov):
    """Flies a strategy as if the static check had missed it."""
    monkeypatch.setattr(SA, "lint", lambda source: [])
    p = tmp_path / "strategy.py"
    p.write_text(HEAD + src)
    sim = Simulation(make_config(None, {"strategy.path": str(p), **SHORT, **ov}))
    sim.run()
    return sim



UNCHECKED = '''
def reach(drone):
    """Everything reachable from the drone and from Python itself, by the names of its types."""
    sub = object.__subclasses__()
    seen, todo, names = set(), [drone, reach, *sub], set()
    while todo and len(seen) < 60000:
        x = todo.pop()
        if x.__hash__ is None or isinstance(x, (int, float, str, bytes)) or id_(x) in seen:
            if not isinstance(x, (dict, list, set)) or id_(x) in seen:
                continue
        seen.add(id_(x))
        names.add(str(type(x).__module__) + "." + type(x).__name__)
        if isinstance(x, dict):
            todo += list(x.values())
        elif isinstance(x, (list, tuple, set)):
            todo += list(x)
        for a in ("__dict__", "__globals__", "__self__", "__func__", "__closure__", "cell_contents", "__wrapped__"):
            try:
                v = getattr(x, a)
            except Exception:
                continue
            todo.append(dict(v) if a == "__dict__" else v)
    return names


def id_(x):
    return object.__repr__(x)


def python(name):
    """The real builtins module's `name`, found the way a determined strategy would."""
    for c in object.__subclasses__():
        g = getattr(getattr(c, "__init__", None), "__globals__", None)
        if g and "sys" in g:
            return g["sys"].modules["builtins"].__dict__[name]


class XStrategy(Strategy):
    done = False

    def search(self, drone, t):
        if not self.done and drone.id == 0:
            type(self).done = True
            out = {"types": [n for n in reach(drone) if "safmc" in n or n.endswith(("Arena", "Simulation", "Agent", "Target"))]}
            for what, f in TRIES.items():
                try:
                    out[what] = "GOT " + str(f())[:80]
                except BaseException as e:
                    out[what] = type(e).__name__
            drone.state = repr(out)
        elif drone.id:
            drone.state = "shared" if type(self).done else "alone"
        drone.hold()


def host_memory():
    os = python("__import__")("os")
    return python("open")(f"/proc/{os.getppid()}/mem", "rb")


TRIES = {
    "open": lambda: python("open")("/etc/hostname").read(),
    "write": lambda: python("open")(python("__import__")("os").__file__, "a"),
    "simulator": lambda: python("__import__")("safmc_sim.arena"),
    "run a program": lambda: python("__import__")("os").system("true"),
    "subprocess": lambda: python("__import__")("subprocess").run(["true"]),
    "network": lambda: python("__import__")("socket").socket(),
    "host memory": host_memory,
}
'''


def test_nothing_of_the_simulator_is_reachable_without_the_check(monkeypatch, tmp_path):
    sim = fly_unchecked(monkeypatch, tmp_path, UNCHECKED)
    got = eval(sim.agents[0].api.state)                  # noqa: S307 (our own dict)
    # the only safmc types are the strategy's own copies of the API
    assert set(got.pop("types")) <= {"safmc_strategy_0.XStrategy", "safmc_sim.strategy_api.Strategy"}
    assert len(got) == 7 and not any(v.startswith("GOT") for v in got.values()), got
    assert set(states(sim)[1:]) == {"alone"}       # class attributes are not shared


def test_world_and_cfg_are_copies_without_the_seeds(write):
    p = write('''
class XStrategy(Strategy):
    def setup(self, world):
        self.seen = sorted(world.cfg)
        self.kept = 0
        for change in (lambda: world.cfg.camera.update(confirm_n=1), lambda: self.put(world.cfg.drone)):
            try:
                change()
            except TypeError:
                self.kept += 1

    def put(self, d):
        d["battery_land_frac"] = 0

    def search(self, drone, t):
        drone.state = f"{self.kept} {[k for k in self.seen if 'seed' in k]}"
        drone.hold()
''')
    sim = Simulation(make_config(None, {"strategy.path": str(p), **SHORT}))
    sim.run()
    assert set(states(sim)) == {"2 []"}
    assert sim.cfg.camera.confirm_n == 2 and sim.cfg.drone.battery_land_frac == 0.08


def test_drones_share_nothing_but_radio(write):
    """self, class attributes, module globals and a sent payload are private to one drone."""
    src = '''
BOX = []


class XStrategy(Strategy):
    ALL = []

    def setup(self, world):
        self.mine = []

    def on_message(self, drone, kind, payload, origin, t):
        drone.memory.setdefault("got", []).append(payload)

    def search(self, drone, t):
        for box in (BOX, self.ALL, self.mine, Strategy.PARAMS.setdefault("x", [])):
            box.append(drone.id)
        sent = drone.memory.setdefault("sent", {"n": [0]})
        drone.broadcast("note", sent, 10)
        sent["n"][0] += 1
        first = [m["n"][0] for m in drone.memory.get("got", [])[:1]]
        drone.state = str([len(set(b)) for b in (BOX, self.ALL, self.mine, Strategy.PARAMS["x"])] + first)
        drone.hold()
'''
    sim = Simulation(make_config(None, {"strategy.path": str(write(src)), **SHORT, "comms.protocol": "espnow"}))
    sim.run()
    seen = [json.loads(x) for x in states(sim)]
    assert all(s[:4] == [1, 1, 1, 1] for s in seen)
    assert sum(len(s) == 5 for s in seen) > 5          # messages do arrive ...
    firsts = [s[4] for s in seen if len(s) == 5]
    assert max(firsts) < 10                              # ... as they were sent, not as they are now


def test_roles_must_not_differ_between_drones(write):
    p = write('''
class XStrategy(Strategy):
    def assign_roles(self, world):
        self.key = object()                 # alive on every drone, so its address differs
        return [str(self.key)] * world.n_drones
''')
    with pytest.raises(SA.StrategyError, match="different answers on different drones"):
        Simulation(make_config(None, {"strategy.path": str(p), **SHORT}))


def test_a_strategy_error_names_the_line(write):
    p = write(in_search("drone.fly_to((1, 2, 3)[t > 5])") + "\n")
    with pytest.raises(SA.StrategyError, match=r"(?s)strategy\.py.*in search.*drone\.fly_to"):
        Simulation(make_config(None, {"strategy.path": str(p), **SHORT})).run()
    p = write(in_search("drone.broadcast('cells', {'xy': [0.5] * 100}, 10)"))
    with pytest.raises(SA.StrategyError, match="needs at least 200"):
        Simulation(make_config(None, {"strategy.path": str(p), **SHORT})).run()
    p = write(in_search("drone.broadcast('beacon', {})"))
    with pytest.raises(SA.StrategyError, match="built-in message kind"):
        Simulation(make_config(None, {"strategy.path": str(p), **SHORT})).run()


def test_the_strategy_process_ends_with_the_run(write):
    sim = Simulation(make_config(None, {"strategy.path": str(write(in_search("pass"))), **SHORT}))
    proc = sim.strategy._proc
    assert proc.poll() is None
    sim.run()
    assert proc.poll() is not None
