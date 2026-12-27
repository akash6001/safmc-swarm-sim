"""One-command setup of the PX4 SITL mode: `python -m safmc_sim.px4sitl setup`.

Gets PX4 v1.16.0, applies px4_patches/*.patch, makes a separate Python environment for PX4's build tools
and pymavlink, builds the SITL binary and remembers where everything is, so no PX4_DIR is needed. Every
step looks at what is already there first, so it is safe to run again after a stop or a failure. Nothing
in the simulator's own Python environment changes.

This module must import without pymavlink: it runs before anything is installed.
"""
from __future__ import annotations

import glob
import importlib.util
import json
import os
import platform
import shutil
import subprocess
import sys

VERSION = "v1.16.0"           # the firmware on drone 6
REPO = "https://github.com/PX4/PX4-Autopilot.git"
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
# the parts of PX4 a SITL build needs; the NuttX, Gazebo and board submodules are left out
SUBMODULES = [
    "src/modules/mavlink/mavlink", "src/drivers/gps/devices", "src/lib/crypto/monocypher",
    "src/lib/crypto/libtomcrypt", "src/lib/crypto/libtommath", "src/lib/events/libevents",
    "src/lib/heatshrink/heatshrink", "src/modules/uxrce_dds_client/Micro-XRCE-DDS-Client",
    "src/lib/cdrstream/cyclonedds", "src/lib/cdrstream/rosidl", "src/modules/zenoh/zenoh-pico"]
RUN_PACKAGES = ["pymavlink>=2.4.40", "pyulog>=1.0", "numpy>=1.24", "scipy>=1.10", "pyyaml>=6"]
FLOW_FILE = "src/modules/ekf2/EKF/aid_sources/optical_flow/optical_flow_control.cpp"
FLOW_FIX = "(isTerrainEstimateValid() || isHorizontalAidingActive() || (_height_sensor_ref == HeightSensor::RANGE))"
NOT_SET_UP = "PX4 isn't set up on this computer yet. To set it up, run: python -m safmc_sim.px4sitl setup"


class SetupError(RuntimeError):
    pass


# ---------------------------------------------------------------- where things are
def home() -> str:
    return os.environ.get("SAFMC_HOME") or os.path.join(os.path.expanduser("~"), ".safmc")


def _state_file():
    return os.path.join(home(), "px4.json")


def saved() -> dict:
    """What `setup` remembered: {"px4": PX4 source folder, "python": its Python}, or {}."""
    try:
        with open(_state_file()) as f:
            d = json.load(f)
        return d if isinstance(d, dict) else {}
    except (OSError, ValueError):
        return {}


def find_px4(px4_dir: str | None = None) -> str | None:
    """Path to the SITL build (.../build/px4_sitl_default), or None. A path given here or in
    PX4_SITL_BUILD / PX4_DIR wins over the one `setup` remembered."""
    for c in (px4_dir, os.environ.get("PX4_SITL_BUILD"), os.environ.get("PX4_DIR"), saved().get("px4"),
              os.path.expanduser("~/PX4-Autopilot")):
        if not c:
            continue
        for b in (c, os.path.join(c, "build", "px4_sitl_default")):
            if os.path.exists(os.path.join(b, "bin", "px4")) and os.path.isdir(os.path.join(b, "etc")):
                return os.path.abspath(b)
    return None


def has_pymavlink() -> bool:
    return importlib.util.find_spec("pymavlink") is not None


def rerun_in_px4_python(argv) -> int | None:
    """Run this command again with the Python that `setup` made, when this one has no pymavlink.
    Returns its exit code, or None when there is nothing to switch to."""
    py = saved().get("python")
    if has_pymavlink() or not py or not os.path.exists(py) or os.environ.get("SAFMC_PX4_RERUN"):
        return None
    env = dict(os.environ, SAFMC_PX4_RERUN="1")
    env["PYTHONPATH"] = os.pathsep.join(x for x in (ROOT, env.get("PYTHONPATH")) if x)
    return subprocess.run([py, "-m", "safmc_sim.px4sitl", *argv], env=env).returncode


# ---------------------------------------------------------------- checks
def patched(src: str) -> bool:
    try:
        with open(os.path.join(src, FLOW_FILE)) as f:
            return FLOW_FIX in f.read()
    except OSError:
        return False


def _venv_python(folder: str) -> str:
    return os.path.join(folder, "bin", "python")


def _venv_ready(py: str) -> bool:
    if not os.path.exists(py):
        return False
    code = "import pymavlink, pyulog, numpy, scipy, yaml, menuconfig, em, jinja2, jsonschema, genmsg"
    return subprocess.run([py, "-c", code], capture_output=True).returncode == 0


def missing_tools(system: str | None = None) -> tuple[list[str], str | None]:
    """System tools the build needs that are not on this computer, and the command that installs them."""
    system = system or platform.system()
    miss = [t for t in ("git", "cmake", "ninja", "make") if not shutil.which(t)]
    if not (shutil.which("c++") or shutil.which("g++") or shutil.which("clang++")):
        miss.append("c++")
    if system == "Linux" and importlib.util.find_spec("ensurepip") is None:
        miss.append("python3-venv")
    if not miss:
        return [], None
    if system == "Darwin":
        cmds = []
        if set(miss) & {"git", "make", "c++"}:
            cmds.append("xcode-select --install")
        brew = [t for t in miss if t in ("cmake", "ninja")]
        if brew:
            cmds.append("brew install " + " ".join(brew))
        return miss, " && ".join(cmds)
    pkg = {"ninja": "ninja-build", "c++": "g++", "make": "make"}
    if shutil.which("apt-get"):
        sudo = "" if hasattr(os, "geteuid") and os.geteuid() == 0 else "sudo "
        return miss, f"{sudo}apt-get install -y " + " ".join(pkg.get(t, t) for t in miss)
    return miss, None


# ---------------------------------------------------------------- the steps
def _run(cmd, cwd=None, env=None):
    print("  $ " + " ".join(cmd), flush=True)
    r = subprocess.run(cmd, cwd=cwd, env=env)
    if r.returncode:
        raise SetupError(f"this step failed: {' '.join(cmd)}\nFix what it says above, then run the same setup "
                         "command again. It carries on from here.")


def _git(src, *a) -> str:
    return subprocess.run(["git", "-C", src, *a], capture_output=True, text=True).stdout.strip()


def _source_state(src: str) -> str:
    """'missing', 'ready' (a clone at VERSION) or 'other' (something else is in the way)."""
    if not os.path.exists(src) or (os.path.isdir(src) and not os.listdir(src)):
        return "missing"
    if not os.path.exists(os.path.join(src, ".git")):
        return "other"
    head, tag = _git(src, "rev-parse", "HEAD"), _git(src, "rev-parse", f"{VERSION}^{{commit}}")
    return "ready" if head and head == tag else "other"


def _ask(question: str) -> bool:
    try:
        return input(question + " [y/N] ").strip().lower() in ("y", "yes")
    except EOFError:
        return False


def setup(folder: str | None = None, yes: bool = False, dry_run: bool = False, jobs: int | None = None) -> int:
    if platform.system() not in ("Linux", "Darwin"):
        print("PX4 SITL builds on Linux and macOS only. On Windows, use WSL2 (Ubuntu) and run this there.")
        return 2
    folder = os.path.abspath(os.path.expanduser(folder or os.path.join(home(), "px4")))
    src, venv = os.path.join(folder, "PX4-Autopilot"), os.path.join(folder, "venv")
    py, stamp = _venv_python(venv), os.path.join(folder, "built.txt")
    state = _source_state(src)
    built = os.path.exists(os.path.join(src, "build", "px4_sitl_default", "bin", "px4")) and os.path.exists(stamp)
    have = {"source": state == "ready", "patch": patched(src), "python": _venv_ready(py), "build": built}
    if all(have.values()):
        _remember(src, py)
        print(f"PX4 {VERSION} is already set up in {folder}. Nothing to do.")
        return 0
    miss, how = missing_tools()

    mark = lambda ok: "done " if ok else "to do"
    print(f"This sets up PX4 {VERSION}, for `python -m safmc_sim.px4sitl` only. The normal simulator doesn't need it.\n")
    print(f"Folder: {folder}   (about 2 GB when finished; about 0.5 GB to download)")
    print(f"  [{mark(have['source'])}] PX4 {VERSION} source, from {REPO}")
    print(f"  [{mark(have['patch'])}] one small fix to it, from px4_patches/")
    print(f"  [{mark(have['python'])}] a separate Python environment: PX4's build packages, pymavlink, pyulog, numpy, scipy")
    print(f"  [{mark(have['build'])}] the build (about 3 to 10 minutes)")
    print(f"It also writes {_state_file()}, so the simulator can find PX4.")
    print("To undo it all, delete that folder and that file.")
    if platform.system() == "Darwin":
        print("\nThis setup has not been tested on a Mac yet. PX4's own guide says to use a Terminal opened with Rosetta\n"
              "on Apple silicon if the build fails: https://docs.px4.io/v1.16/en/dev_setup/dev_env_mac")
    if miss:
        print(f"\nThese system tools are missing: {', '.join(miss)}")
        print(f"They can be installed with:\n  {how}" if how else "Install them with your system's package manager.")
    if dry_run:
        return 0
    if state == "other":
        print(f"\n{src} is there but isn't a plain copy of PX4 {VERSION}. Nothing was changed. Move it, or choose "
              "another place with --dir.", file=sys.stderr)
        return 2
    if miss:
        # system tools change the computer outside our folder, so they always get their own question
        if how and not yes and sys.stdin.isatty() and _ask("\nInstall these system tools now?"):
            if subprocess.run(how, shell=True).returncode:
                print("That didn't work. Install the tools yourself, then run setup again.", file=sys.stderr)
                return 1
            miss, _ = missing_tools()
        if miss:
            print("\nInstall the missing tools first, then run setup again. Nothing was downloaded.", file=sys.stderr)
            return 1
    if not yes and not (sys.stdin.isatty() and _ask("\nGo ahead?")):
        print("Nothing was changed. Run it again and answer y, or add --yes.")
        return 1

    try:
        os.makedirs(folder, exist_ok=True)
        if state == "missing":
            print("\n1/4 getting PX4")
            _run(["git", "clone", "--branch", VERSION, "--depth", "1", "--filter=blob:none", "-c",
                  "advice.detachedHead=false", REPO, src])
        _run(["git", "submodule", "update", "--init", "--depth", "1", "--jobs", "4", "--", *SUBMODULES], cwd=src)
        _run(["git", "submodule", "update", "--init", "--depth", "1", "--recursive"], cwd=os.path.join(src, SUBMODULES[0]))
        if not patched(src):
            print("\n2/4 applying the fix")
            for p in sorted(glob.glob(os.path.join(ROOT, "px4_patches", "*.patch"))):
                _run(["git", "apply", p], cwd=src)
            if not patched(src):
                raise SetupError(f"the fix did not apply to {src}")
            if os.path.exists(stamp):
                os.remove(stamp)          # built without the fix: build again
        if not _venv_ready(py):
            print("\n3/4 making the separate Python environment")
            if not os.path.exists(py):
                _run([sys.executable, "-m", "venv", venv])
            _run([py, "-m", "pip", "install", "--quiet", "--disable-pip-version-check", "-r",
                  os.path.join(src, "Tools", "setup", "requirements.txt"), *RUN_PACKAGES])
        print("\n4/4 building")
        env = dict(os.environ, GIT_SUBMODULES_ARE_EVIL="1")      # we left some submodules out on purpose
        env["PATH"] = os.path.dirname(py) + os.pathsep + env.get("PATH", "")
        env["VIRTUAL_ENV"] = venv
        _raise_open_files()
        _run(["make", "px4_sitl_default"] + ([f"-j{jobs}"] if jobs else []), cwd=src, env=env)
        with open(stamp, "w") as f:
            f.write(f"PX4 {VERSION} with px4_patches applied\n")
    except SetupError as e:
        print(f"\nSetup stopped: {e}", file=sys.stderr)
        return 1
    _remember(src, py)
    print(f"\nPX4 {VERSION} is ready. Try it with:\n  python -m safmc_sim.px4sitl run --scenario step --drones 1")
    return 0


def _raise_open_files(n=2048):
    """PX4's guide asks for this on macOS, where the default is too low for the linker."""
    try:
        import resource
        soft, hard = resource.getrlimit(resource.RLIMIT_NOFILE)
        if soft != resource.RLIM_INFINITY and soft < n:
            resource.setrlimit(resource.RLIMIT_NOFILE, (n if hard == resource.RLIM_INFINITY else min(n, hard), hard))
    except (ImportError, ValueError, OSError):
        pass


def _remember(src, py):
    d = {"px4": src, "python": py, "version": VERSION}
    if saved() != d:
        os.makedirs(home(), exist_ok=True)
        with open(_state_file(), "w") as f:
            json.dump(d, f, indent=1)
