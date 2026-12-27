"""The PX4 setup command, without downloading or building anything."""
import json
import os
import subprocess
import sys

import pytest

from safmc_sim.px4sitl import __main__ as cli
from safmc_sim.px4sitl import install as IN


@pytest.fixture
def clean(tmp_path, monkeypatch):
    """A computer without PX4: an empty home and none of the PX4 settings."""
    for k in ("PX4_DIR", "PX4_SITL_BUILD", "SAFMC_PX4_RERUN"):
        monkeypatch.delenv(k, raising=False)
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("SAFMC_HOME", str(tmp_path / "safmc"))
    monkeypatch.setattr(IN, "has_pymavlink", lambda: False)
    return tmp_path


def _fake_build(folder):
    b = folder / "build" / "px4_sitl_default"
    (b / "bin").mkdir(parents=True)
    (b / "etc").mkdir()
    (b / "bin" / "px4").write_text("")
    return b


def test_not_set_up_is_one_plain_line(clean, capsys):
    assert cli.main(["run", "--scenario", "step"]) == 2
    assert capsys.readouterr().err.strip() == IN.NOT_SET_UP


def test_check_says_not_set_up(clean, capsys):
    assert cli.main(["check"]) == 1
    assert IN.NOT_SET_UP in capsys.readouterr().out


@pytest.mark.parametrize("args", [["--dry-run"], []])
def test_setup_changes_nothing_without_a_yes(clean, args, monkeypatch, capsys):
    monkeypatch.setattr(sys, "stdin", open(os.devnull))       # nobody there to answer
    monkeypatch.setattr(IN, "_run", lambda *a, **k: pytest.fail("ran a step without a yes"))
    monkeypatch.setattr(IN, "missing_tools", lambda *a: ([], None))
    assert cli.main(["setup", *args]) == (0 if args else 1)
    assert "PX4 v1.16.0" in capsys.readouterr().out
    assert not (clean / "safmc").exists()


def test_yes_does_not_install_system_tools(clean, monkeypatch, capsys):
    monkeypatch.setattr(IN, "missing_tools", lambda *a: (["cmake"], "sudo apt-get install -y cmake"))
    monkeypatch.setattr(subprocess, "run", lambda *a, **k: pytest.fail("ran something"))
    assert IN.setup(yes=True) == 1
    assert "cmake" in capsys.readouterr().out


def test_missing_tools_by_system(monkeypatch):
    monkeypatch.setattr(IN.shutil, "which", lambda t: "/usr/bin/git" if t == "git" else None)
    miss, how = IN.missing_tools("Darwin")
    assert {"cmake", "ninja", "c++"} <= set(miss)
    assert how == "xcode-select --install && brew install cmake ninja"
    monkeypatch.setattr(IN.shutil, "which", lambda t: "/x" if t == "apt-get" else None)
    assert "ninja-build" in IN.missing_tools("Linux")[1]


def test_a_folder_that_is_not_px4_is_left_alone(clean, monkeypatch, capsys):
    monkeypatch.setattr(IN, "missing_tools", lambda *a: ([], None))
    src = clean / "p" / "PX4-Autopilot"
    src.mkdir(parents=True)
    (src / "mine.txt").write_text("keep")
    assert IN.setup(str(clean / "p"), yes=True) == 2
    assert (src / "mine.txt").read_text() == "keep"


def test_finds_the_remembered_build_and_px4_dir_wins(clean, monkeypatch):
    a, b = clean / "a", clean / "b"
    build = _fake_build(a)
    assert IN.find_px4() is None
    IN._remember(str(a), sys.executable)
    assert json.load(open(clean / "safmc" / "px4.json"))["px4"] == str(a)
    assert IN.find_px4() == str(build)
    monkeypatch.setenv("PX4_DIR", str(b))
    other = _fake_build(b)
    assert IN.find_px4() == str(other)


def test_a_broken_state_file_counts_as_not_set_up(clean):
    (clean / "safmc").mkdir()
    (clean / "safmc" / "px4.json").write_text("{oops")
    assert IN.saved() == {} and IN.find_px4() is None
