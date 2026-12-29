"""Runs strategy code in a process of its own, away from the simulator's truth.

The simulator holds the true arena, targets and poses. Strategy code never runs in that
process: strategy_api.StrategyProcess starts this file as a second Python process, sends it
the source of strategy.py, and the two talk over a pipe. Only copies of plain values cross
it (numbers, text, lists, dicts, arrays), so there is no simulator object in here to reach,
whatever the strategy does in Python.

Inside this process
  * every drone gets its own copy of the strategy module and its own Strategy object, so
    `self`, class attributes and module globals are private to one drone, as on the real
    hardware; drones share data only through drone.broadcast;
  * the simulator package can't be imported, only the modules in ALLOWED_IMPORTS;
  * files, other programs and the network are closed off (an audit hook that can't be
    removed), so recorded arenas and the simulator's memory can't be read;
  * the seeds are not passed on, and drone.rng does not reveal them.

This file must not import anything from the simulator: it runs as a script.
"""
from __future__ import annotations

import builtins
import collections
import marshal
import math
import os
import struct
import sys

ALLOWED_IMPORTS = {"math", "numpy", "collections", "dataclasses", "typing", "itertools", "functools", "heapq",
                   "enum", "safmc_sim.strategy_api", "__future__"}
ALLOWED_SUBMODULES = {"collections.abc", "numpy.linalg", "numpy.fft", "numpy.ma", "numpy.polynomial"}
API_NAMES = ("Strategy", "World", "DroneAPI", "ROLES")       # all that strategy_api offers a strategy
ROLES = ("explorer", "searcher", "reporter")
# The builtins a strategy may use. Everything else (open, eval, getattr, globals, ...) does not
# exist in its module; the static check allows getattr/hasattr/type in their harmless forms.
SAFE_BUILTINS = {
    "abs", "all", "any", "ascii", "bin", "bool", "bytearray", "bytes", "callable", "chr", "classmethod", "complex",
    "dict", "divmod", "enumerate", "filter", "float", "format", "frozenset", "getattr", "hasattr", "hash", "hex",
    "int", "isinstance", "issubclass", "iter", "len", "list", "map", "max", "min", "next", "object", "oct", "ord",
    "pow", "print", "property", "range", "repr", "reversed", "round", "set", "slice", "sorted", "staticmethod",
    "str", "sum", "super", "tuple", "type", "zip", "None", "True", "False", "Ellipsis", "NotImplemented",
    "__build_class__", "__name__", "__doc__", "__debug__",
} | {n for n, v in vars(builtins).items() if isinstance(v, type) and issubclass(v, BaseException)}
HOOKS = ("on_decide", "search", "may_land", "on_detect", "on_message", "on_landed")


# ----------------------------------------------------------------------------- what a strategy sees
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


class ReadOnlyCfg(dict):
    """A copy of the config with attribute access (cfg.nav.speed) that can't be changed."""

    def __init__(self, d):
        super().__init__({k: ReadOnlyCfg(v) if isinstance(v, dict) else v for k, v in d.items()})

    def __getattr__(self, k):
        try:
            return self[k]
        except KeyError:
            raise AttributeError(f"no config setting '{k}' (seeds are hidden from strategies)") from None

    def _no(self, *a, **k):
        raise TypeError("world.cfg is read-only: put settings in the strategy's CONFIG or the swarm config")

    __setattr__ = __setitem__ = __delitem__ = __delattr__ = __ior__ = _no
    update = pop = popitem = clear = setdefault = _no


class World:
    """What the team knows before take-off (booklet layout, no truth). Plain values only."""

    def __init__(self, facts, params=None):
        for k, v in facts.items():
            setattr(self, k, ReadOnlyCfg(v) if k == "cfg" else v)
        self.params = {} if params is None else params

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
    """One drone as its strategy sees it. Facts are copies sent with each hook call; every
    other call is a request that the simulator answers (strategy_api.DroneAPI)."""

    def __init__(self, ask, params, rng):
        self._ask = ask
        self._facts = {}
        self.params = params
        self.rng = rng
        self.memory = {}
        self.state = "init"

    id = property(lambda s: s._facts["id"])
    role = property(lambda s: s._facts["role"])
    n_drones = property(lambda s: s._facts["n_drones"])
    t = property(lambda s: s._facts["t"])
    pose = property(lambda s: s._facts["pose"])
    battery_left_s = property(lambda s: s._facts["battery_left_s"])
    time_left_s = property(lambda s: s._facts["time_left_s"])
    has_task = property(lambda s: s._facts["has_task"])

    def _do(self, op, *args):
        value, self._facts["has_task"] = self._ask(op, args)
        return value

    def neighbours(self):
        return self._do("neighbours")

    def targets(self):
        return self._do("targets")

    def landed_teammates(self):
        return self._do("landed_teammates")

    def searched_fraction(self, rect=None):
        return self._do("searched_fraction", rect)

    def frontier_goal(self, rect=None, shared=True):
        return self._do("frontier_goal", rect, shared)

    def is_free(self, p):
        return self._do("is_free", p)

    def fly_to(self, p, speed=None):
        return self._do("fly_to", p, speed)

    def coverage(self, region="all"):
        self._do("coverage", region)

    def follow_lanes(self, rect=None, spacing=None):
        return self._do("follow_lanes", rect, spacing)

    def wall_follow(self):
        self._do("wall_follow")

    def hold(self):
        self._do("hold")

    def land(self, reason="strategy"):
        self._do("land", str(reason))

    def default_search(self):
        self._do("default_search")

    def broadcast(self, kind, payload, size_bytes=24):
        self._do("broadcast", str(kind), dict(payload), int(size_bytes))


# ----------------------------------------------------------------------------- the pipe
def plain(x):
    """A copy of x made of plain values only. Arrays become (Ellipsis, dtype, shape, bytes)."""
    if x is None or type(x) in (bool, int, float, str, bytes):
        return x
    if isinstance(x, dict):
        return {plain(k): plain(v) for k, v in x.items()}
    if isinstance(x, (list, collections.deque)):
        return [plain(v) for v in x]
    if isinstance(x, tuple):
        return tuple(plain(v) for v in x)
    if isinstance(x, (set, frozenset)):
        return type(x)(plain(v) for v in x) if type(x) in (set, frozenset) else {plain(v) for v in x}
    if isinstance(x, int):
        return int(x)
    if isinstance(x, float):
        return float(x)
    if isinstance(x, str):
        return str.__str__(x)
    if type(x).__module__ == "numpy":
        if hasattr(x, "shape") and x.dtype.kind in "biufU":
            return x.item() if x.shape == () else (Ellipsis, x.dtype.str, tuple(x.shape), x.tobytes())
    raise TypeError(f"only plain values (numbers, text, lists, tuples, dicts, arrays) can be passed, not {type(x).__name__}")


def unplain(x):
    if type(x) is tuple:
        if len(x) == 4 and x[0] is Ellipsis:
            import numpy as np
            return np.frombuffer(x[3], np.dtype(x[1])).reshape(x[2]).copy()
        return tuple(unplain(v) for v in x)
    if type(x) is list:
        return [unplain(v) for v in x]
    if type(x) is dict:
        return {k: unplain(v) for k, v in x.items()}
    return x


def write_msg(f, msg):
    b = marshal.dumps(msg)
    f.write(struct.pack("<I", len(b)) + b)
    f.flush()


def read_msg(f):
    """The next message, or None when the other side is gone."""
    head = f.read(4)
    if len(head) < 4:
        return None
    n = struct.unpack("<I", head)[0]
    b = f.read(n)
    return marshal.loads(b) if len(b) == n else None


# ----------------------------------------------------------------------------- the worker process
CLOSED_EVENTS = ("os.", "subprocess.", "socket.", "shutil.", "ctypes.", "gc.", "mmap.", "glob.", "tempfile.", "pty.",
                 "fcntl.", "signal.", "sqlite3.", "urllib.", "http.", "ftplib.", "smtplib.", "webbrowser.", "winreg.",
                 "_winapi.", "msvcrt.", "pickle.", "cpython.run_", "sys._current_frames", "sys.setprofile",
                 "sys.settrace", "pathlib.")


def close_off():
    """From here on this process can't open files (except library code it still has to import),
    start programs, use the network or look into memory. Audit hooks can't be removed."""
    import numpy
    sys.dont_write_bytecode = True
    realpath, sep = os.path.realpath, os.sep
    roots = tuple({realpath(os.path.dirname(m.__file__)) + sep for m in (os, numpy)})
    write = os.O_WRONLY | os.O_RDWR | os.O_CREAT | os.O_TRUNC | os.O_APPEND

    def library(p):
        return isinstance(p, str) and (realpath(p) + sep).startswith(roots)

    def hook(event, args):
        if event == "open":
            if library(args[0]) and not (args[2] or 0) & write:
                return
        elif event in ("os.listdir", "os.scandir") and args and library(args[0]):
            return
        elif not event.startswith(CLOSED_EVENTS):
            return
        raise PermissionError(f"a strategy can't use files, other programs or the network ({event})")
    sys.addaudithook(hook)


class Copy:
    """One drone's private copy of the strategy: module, class and object."""

    def __init__(self, code, key, params=None):
        import types
        api = types.ModuleType("safmc_sim.strategy_api")
        # a fresh base class per copy, so not even Strategy itself is shared between drones
        api.Strategy = type("Strategy", (), {k: (dict(v) if isinstance(v, dict) else v) for k, v in vars(Strategy).items()
                                             if k not in ("__dict__", "__weakref__")})
        api.World, api.DroneAPI, api.ROLES = World, DroneAPI, ROLES
        pkg = types.ModuleType("safmc_sim")
        pkg.strategy_api = api
        real_import = builtins.__import__

        def guarded(name, globals=None, locals=None, fromlist=(), level=0):
            if level == 0 and name == "safmc_sim.strategy_api":
                return api if fromlist else pkg
            # by package: numpy's C code imports parts of itself through here (str of an array)
            if level == 0 and name.split(".")[0] in ALLOWED_IMPORTS:
                return real_import(name, globals, locals, fromlist, 0)
            raise ImportError(f"a strategy can't import '{name}'")
        safe = {n: getattr(builtins, n) for n in SAFE_BUILTINS if hasattr(builtins, n)}
        safe["__import__"] = guarded
        mod = types.ModuleType(key)
        mod.__dict__["__builtins__"] = safe
        sys.modules[key] = mod              # dataclasses look their module up here
        exec(code, mod.__dict__)
        cands = [v for k, v in vars(mod).items() if isinstance(v, type) and issubclass(v, api.Strategy)
                 and v is not api.Strategy and (k == "Strategy" or k.endswith("Strategy")) and v.__module__ == key]
        if len(cands) != 1:
            raise ValueError(f"expected exactly one Strategy subclass, found {len(cands)}")
        self.cls = cands[0]
        self.base = api.Strategy
        self.obj = None if params is None else self.cls(params)
        self.world = self.drone = None

    def hooks(self):
        """The hooks this strategy defines (the simulator runs the defaults of the others itself)."""
        own = vars(self.obj)
        return [h for h in HOOKS if h in own or getattr(self.cls, h) is not getattr(self.base, h)]


class Worker:
    def __init__(self, inp, out):
        self.inp, self.out = inp, out
        self.copies = []

    def ask(self, op, args):
        write_msg(self.out, ("ask", op, plain(args)))
        r = read_msg(self.inp)
        if r is None:
            os._exit(0)
        if r[0] == "exc":
            raise {"ValueError": ValueError, "IndexError": IndexError}.get(r[1], TypeError)(r[2])
        return unplain(r[1]), r[2]

    def info(self, source, path):
        c = self.compile(source, path)
        cls = Copy(c, "safmc_strategy_info").cls
        if not isinstance(cls.PARAMS, dict) or not isinstance(cls.CONFIG, dict):
            raise ValueError("PARAMS and CONFIG must be dicts")
        return plain({"name": str(cls.name), "description": str(cls.description), "CONFIG": cls.CONFIG,
                      "params": [str(k) for k in cls.PARAMS]})

    @staticmethod
    def compile(source, path):
        import linecache
        linecache.cache[path] = (len(source), None, source.splitlines(True), path)      # for error messages
        return compile(source, path, "exec")

    def start(self, source, path, params, world, rngs):
        import numpy as np
        code = self.compile(source, path)
        for i, state in enumerate(rngs):
            c = Copy(code, f"safmc_strategy_{i}", unplain(params))
            bg = np.random.PCG64(0)
            bg.state = state                 # the drone's own random stream; the seed itself stays outside
            c.world = World(unplain(world), c.obj.params)
            c.drone = DroneAPI(self.ask, c.obj.params, np.random.Generator(bg))
            self.copies.append(c)

    def before_takeoff(self, hook):
        """assign_roles, takeoff_groups or setup, on every drone. All drones must agree."""
        import numpy as np
        answers = []
        for c in self.copies:
            a = getattr(c.obj, hook)(c.world)
            if hook == "assign_roles" and a is not None:
                a = [str(x) for x in a]
            elif hook == "takeoff_groups" and a is not None:
                a = np.asarray(a, int).tolist()
            answers.append(a)
        if hook == "setup":
            return self.copies[0].hooks() if self.copies else []
        if any(a != answers[0] for a in answers):
            raise ValueError(f"{hook} gave different answers on different drones: each drone runs its own copy, "
                             "so it must be a fixed rule (no random choices)")
        return answers[0] if answers else None

    def hook(self, i, hook, args, facts):
        c = self.copies[i]
        c.drone._facts = facts
        c.drone.params = c.obj.params
        r = getattr(c.obj, hook)(c.drone, *unplain(args))
        r = bool(r) if hook == "on_decide" else (None if r is None or hook != "may_land" else bool(r))
        return r, str(c.drone.state)

    def serve(self):
        import traceback
        run = {"info": self.info, "start": self.start, "before_takeoff": self.before_takeoff, "hook": self.hook}
        while True:
            msg = read_msg(self.inp)
            if msg is None:
                return
            try:
                r = run[msg[0]](*msg[1:])
            except Exception as e:  # noqa: BLE001
                tb = e.__traceback__
                while tb is not None and tb.tb_frame.f_code.co_filename == __file__:
                    tb = tb.tb_next            # start the report at the strategy's own line
                write_msg(self.out, ("err", "".join(traceback.format_exception(type(e), e, tb))))
            else:
                write_msg(self.out, ("ret", r))


def main():
    import signal
    import traceback  # noqa: F401  (loaded before files are closed off)
    import numpy  # noqa: F401
    import numpy.fft, numpy.linalg, numpy.ma, numpy.polynomial, numpy.random  # noqa: F401, E401
    import collections.abc, dataclasses, enum, functools, heapq, itertools, linecache, typing  # noqa: F401, E401
    signal.signal(signal.SIGINT, signal.SIG_IGN)      # Ctrl-C is the simulator's to handle
    inp = os.fdopen(os.dup(0), "rb")
    out = os.fdopen(os.dup(1), "wb")
    os.dup2(2, 1)                                     # a strategy's print() goes to the terminal, not the pipe
    os.close(0)
    sys.stdin = None
    sys.stdout = sys.stderr
    close_off()
    Worker(inp, out).serve()


if __name__ == "__main__":
    del sys.path[0]          # this folder: the simulator's own modules
    main()
