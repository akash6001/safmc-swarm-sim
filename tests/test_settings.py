"""Misspelt settings and wrong values are refused, with a message that says what to write."""
import subprocess
import sys

import pytest

from safmc_sim import strategy_api as SA
from safmc_sim.config import CHOICES, DEFAULTS, OPTIONAL, UNUSED, ConfigError, get_dotted, make_config
from safmc_sim.workflow import load_swarm, parse_seeds


@pytest.mark.parametrize("sets, says", [
    ("comms.protocl=none", "did you mean comms.protocol"),
    ("n_drones=12", "did you mean swarm.n_drones"),
    ("comms.protocol=wifi", "one of espnow, espnow_mesh, wifi_ap, none"),
    ("comms.protocol=5", "one of"),
    ("loc.method=truth", "one of"),
    ("nav=5", "group of settings"),
    ("arena.marker=0.3", "group of settings"),
    ("nav.speed=fast", "must be a number"),
    ("nav.speed=true", "must be a number"),
    ("nav.speed=none", "must be a number"),
    ("nav.speed=NaN", "must be a number"),
    ("map.share=maybe", "true or false"),
    ("arena.n_fire=3", "a list like"),
    ("arena.n_fire=[3, 1]", "lowest, highest"),
    ("arena.n_fire=[3, x]", "a list like"),
    ("px4.params_file=/nope.params", "there is no file /nope.params"),
    ("nav.speed", "KEY=VALUE"),
])
def test_wrong_setting_is_refused(sets, says):
    with pytest.raises(ConfigError, match=says):
        make_config(sets=[sets])


def test_none_switches_the_radio_off():
    assert make_config(sets=["comms.protocol=none"]).comms.protocol == "none"
    assert make_config(sets=["avoid.inter_drone=none"]).avoid.inter_drone == "none"
    assert make_config(overrides={"comms": {"protocol": None}}).comms.protocol == "none"


def test_right_values_are_kept():
    cfg = make_config(sets=["map.share=no", "swarm.n_drones=12", "nav.speed=1", "arena.n_fire=[1, 2]", "tilt.ceiling_height=3",
                            "compute.enabled=off", "uwb.anchors=[[0, 0, 1], [1, 1, 1], [2, 0, 1]]"],
                      overrides={"nav": {"goal_tol": 0.3}})
    assert cfg.map.share is False and cfg.compute.enabled is False and cfg.swarm.n_drones == 12
    assert cfg.nav.speed == 1 and cfg.nav.goal_tol == 0.3 and cfg.nav.transit_speed == DEFAULTS["nav"]["transit_speed"]
    assert make_config(overrides={"nav.speed": 0.6}).nav.speed == 0.6


def test_a_setting_that_does_nothing_warns():
    with pytest.warns(UserWarning, match="px4.MPC_ACC_HOR has no effect"):
        make_config(sets=["px4.MPC_ACC_HOR=1.0"])


def test_the_tables_match_the_defaults():
    for k, words in CHOICES.items():
        assert get_dotted(DEFAULTS, k) in words
    for k in OPTIONAL:
        assert get_dotted(DEFAULTS, k) is None
    for k in UNUSED:
        get_dotted(DEFAULTS, k)


def test_strategy_parameters_are_checked():
    ok = {"strategy.name": "zone_split", "strategy.params": {"n_zones": 6}}
    assert make_config(overrides=ok).strategy.params.n_zones == 6
    assert make_config(overrides={"strategy.name": "zone_split"}, sets=["strategy.params.n_zones=4"]).strategy.params.n_zones == 4
    with pytest.raises(ConfigError, match="no parameter 'n_zonez'; its PARAMS are n_zones, zone_done_frac"):
        make_config(overrides={"strategy.name": "zone_split", "strategy.params.n_zonez": 6})


def test_swarm_file_run_keys(tmp_path):
    f = tmp_path / "s.yaml"
    for text, says in (("run: {seed: 0-1}", "unknown key 'seed'"), ("run: {record: ful}", "summary, light or full"),
                       ("run: {fast: 3}", "true or false")):
        f.write_text(text)
        with pytest.raises(ConfigError, match=says):
            load_swarm(str(f))
    for g in (SA.REPO_ROOT / "configs" / "swarm").glob("*.yaml"):
        make_config(overrides=load_swarm(str(g))[3])


def test_seeds():
    assert parse_seeds("0-2, 5,7-7") == [0, 1, 2, 5, 7] and parse_seeds(3) == [3]
    for bad in ("5-2", "-1", "1-", "0..3", "", "a"):
        with pytest.raises(ConfigError, match="seeds must look like"):
            parse_seeds(bad)


def test_command_line_gives_one_message():
    r = subprocess.run([sys.executable, "-m", "safmc_sim", "mc", "--seeds", "0", "--set", "comms.protocl=none"], cwd=SA.REPO_ROOT,
                       capture_output=True, text=True)
    assert r.returncode == 1 and r.stderr.startswith("error: unknown config key 'comms.protocl'") and "Traceback" not in r.stderr
    r = subprocess.run([sys.executable, "-m", "safmc_sim", "record", "--strategy", "zone_spilt"], cwd=SA.REPO_ROOT,
                       capture_output=True, text=True)
    assert r.returncode == 1 and r.stderr.startswith("error: strategy 'zone_spilt' is not built in")
