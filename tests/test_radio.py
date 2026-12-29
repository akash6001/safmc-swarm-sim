"""Per-packet radio model (safmc_sim/radio.py) on small scenarios."""
import numpy as np
import pytest

from safmc_sim.comms import Network, make_network
from safmc_sim.config import make_config
from safmc_sim.radio import PacketNetwork
from safmc_sim.validation import radio_check as R


def test_model_selection():
    assert make_config(None, None, [], strategy_defaults=False).comms.model == "packet"
    net, _, _ = R.make_net([[0, 0], [1, 0]], model="packet")
    assert isinstance(net, PacketNetwork)
    net, _, _ = R.make_net([[0, 0], [1, 0]], model="analytic")
    assert type(net) is Network
    with pytest.raises(ValueError):
        make_config(None, None, ["comms.model=magic"], strategy_defaults=False)
    cfg = make_config(None, None, [], strategy_defaults=False)
    cfg.comms.model = "magic"
    with pytest.raises(ValueError):
        make_network(cfg, R.FakeArena(), 2, np.random.default_rng(0))


def test_burst_stats():
    s = R.burst_stats([1, 0, 0, 0, 1, 1, 0, 1])
    assert s["loss"] == 0.5 and s["max_burst"] == 3 and s["mean_burst"] == 2.0
    assert s["p_loss_after_loss"] == pytest.approx(2 / 4)


def test_contention_matches_slotted_estimate():
    """Saturated broadcasters collide about as often as the slotted DCF estimate predicts."""
    r = R.contention("packet", 10, T=3.0)
    assert r["frames"] > 1000
    assert abs(r["collided_frac"] - r["bianchi"]) < 0.12
    assert r["delivery_per_frame"] < 1 - 0.8 * r["bianchi"]      # collided frames are mostly lost


def test_loss_comes_in_bursts_on_a_weak_static_link():
    """With time-correlated fading a loss makes the next loss likelier; the analytic model draws
    every packet independently."""
    rows = R.link_vs_margin("packet", margins=(3,), T=120.0)
    r = rows[0]
    assert 0.1 < r["loss"] < 0.5
    assert r["p_loss_after_loss"] > r["p_loss_after_ok"] + 0.15
    assert r["mean_burst"] > 1.4


def test_strong_link_loses_nothing():
    r = R.link_vs_margin("packet", margins=(30,), T=30.0)[0]
    assert r["loss"] < 0.01


def test_hidden_terminals_collide():
    r = R.hidden_terminal("packet", T=20.0)
    assert not r["A senses C"]
    assert r["A->B"] < 0.97 and r["C->B"] < 0.97


def test_unicast_retries_recover_losses():
    weak = dict(dist=30.0, walls=7, T=20.0)
    with_retries = R.single_uplink(**weak)
    net, sw, _ = R.make_net([[0, 0]], protocol="wifi_ap", walls=7, ap_xy=(30, 0),
                            sets=["comms.ap_rate_mbps=11.0", "comms.retries=0"])
    seqs = R.run_traffic(net, sw, [(0, 120.0, 160)], 20.0)
    no_retries = R.burst_stats(seqs[(0, net.gcs)])
    assert with_retries["retries"] > 0
    assert no_retries["loss"] > 0.02
    assert with_retries["loss"] < 0.5 * no_retries["loss"]
    # but far less than independent retries would give: a retry a few ms later meets the same fade
    assert with_retries["loss"] > 10 * no_retries["loss"] ** 5


def test_half_duplex_and_message_fragments():
    """A 600 B message is three frames; it arrives only if all three do."""
    net, sw, _ = R.make_net([[0, 0], [3, 0]], sets=["comms.ext_busy_frac=0", "comms.ext_hidden_frac=0"])
    net.send(0, "map", None, 600, 0.0)
    for k in range(10):
        net.step(0.05 * k, 0.05, sw)
    assert net.stats["pkt_tx"] == 3
    assert [m.size for (_, m) in net.inbox[1]] == [600]
