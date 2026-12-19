"""Small radio scenarios for checking the radio models (``comms.model``).

They drive ``comms.Network`` / ``radio.PacketNetwork`` directly, without the rest of the
simulator: fixed node positions, a fixed number of walls between every pair, and
periodic traffic. Each scenario returns, per (sender, receiver) pair, the sequence of
delivered / lost messages, so loss rate and loss *burstiness* can be compared with
measurements.

    python -m safmc_sim.validation.radio_check      # prints the scenario tables

Measured logs can be compared the same way: ``burst_stats`` takes any 0/1 delivery
sequence, e.g. from sequence-number gaps in a receiver's log.
"""
from __future__ import annotations

import math

import numpy as np

from ..comms import make_network
from ..config import make_config
from ..dynamics import AIR


class FakeArena:
    """Every link crosses `walls` walls (an int, or an (n, n) array for chosen pairs)."""

    def __init__(self, walls=0):
        self.walls = walls
        self.pos = None

    def walls_crossed(self, P0, P1):
        if np.isscalar(self.walls):
            return np.full(len(P0), int(self.walls))
        idx = {tuple(np.round(p, 6)): k for k, p in enumerate(self.pos)}
        return np.array([self.walls[idx[tuple(np.round(a, 6))], idx[tuple(np.round(b, 6))]]
                         for a, b in zip(P0, P1)], int)


class FakeSwarm:
    def __init__(self, xy, z=1.0, speed=0.0):
        xy = np.asarray(xy, float)
        n = len(xy)
        self.p = xy.copy()
        self.z = np.full(n, z)
        self.phase = np.full(n, AIR)
        self.v = np.zeros((n, 2))
        self.v[:, 0] = speed


def make_net(xy, model="packet", protocol="espnow", walls=0, sets=(), ap_xy=None, seed=0, speed=0.0):
    sets = [f"comms.model={model}", f"comms.protocol={protocol}", f"swarm.n_drones={len(xy)}"] + list(sets)
    cfg = make_config(None, None, sets, strategy_defaults=False)
    if ap_xy is not None:
        cfg.comms.ap_pos = [float(ap_xy[0]), float(ap_xy[1]), 1.5]
    arena = FakeArena(walls)
    net = make_network(cfg, arena, len(xy), np.random.default_rng(seed))
    sw = FakeSwarm(xy, speed=speed)
    if not np.isscalar(walls):
        P = net.node_pos(sw)
        arena.pos = P[:, :2]
    return net, sw, cfg


def run_traffic(net, sw, flows, T, dt=0.05, seed=1, poisson=False):
    """flows: list of (src, rate_hz, size_bytes). Messages are sent periodically from a random
    phase, or as a Poisson stream with `poisson`.

    Returns {(src, dst): array of 0/1 in send order} for every node that could receive."""
    rng = np.random.default_rng(seed)
    sent = {f[0]: [] for f in flows}
    nxt = {k: rng.uniform(0, 1.0 / r) for k, (s, r, b) in enumerate(flows)}
    t = 0.0
    while t < T:
        for k, (s, r, b) in enumerate(flows):
            while nxt[k] < t + dt:
                net.send(s, "beacon", None, b, nxt[k])
                sent[s].append(int(net.seq[s]))
                nxt[k] += rng.exponential(1.0 / r) if poisson else 1.0 / r
        net.step(t, dt, sw)
        t += dt
    net.step(t, 1.0, sw)            # drain
    got = {}
    for j in range(net.n):
        for (tt, m) in net.inbox[j]:
            got.setdefault((m.origin, j), set()).add(m.seq)
    out = {}
    rx_nodes = range(net.n) if net.gcs_active else range(net.N)
    for s, seqs in sent.items():
        for j in rx_nodes:
            if j == s:
                continue
            g = got.get((s, j), set())
            out[(s, j)] = np.array([1 if q in g else 0 for q in seqs], int)
    return out


def burst_stats(ok):
    """Loss rate, mean length of a run of lost messages, P(loss | previous lost), P(loss | previous ok)."""
    ok = np.asarray(ok, int)
    lost = 1 - ok
    n = len(ok)
    if n < 2:
        return {"n": n, "loss": float(lost.mean()) if n else math.nan}
    runs, cur = [], 0
    for x in lost:
        if x:
            cur += 1
        elif cur:
            runs.append(cur)
            cur = 0
    if cur:
        runs.append(cur)
    prev, nxt = lost[:-1], lost[1:]
    p_ll = float(nxt[prev == 1].mean()) if (prev == 1).any() else math.nan
    p_lo = float(nxt[prev == 0].mean()) if (prev == 0).any() else math.nan
    return {"n": n, "loss": float(lost.mean()), "mean_burst": float(np.mean(runs)) if runs else 0.0,
            "max_burst": int(max(runs)) if runs else 0, "p_loss_after_loss": p_ll, "p_loss_after_ok": p_lo}


def bianchi_broadcast_collision(n, cw):
    """Share of frames that overlap another when n saturated nodes broadcast with a fixed CW.

    Slotted approximation: each node transmits in a slot with tau = 2 / (cw + 2) (backoff
    uniform on 0..cw); a frame collides if any other node picks the same slot."""
    tau = 2.0 / (cw + 2)
    return 1 - (1 - tau) ** (n - 1)


# ---------------------------------------------------------------------------- scenarios
def link_vs_distance(model, dists=(5, 15, 25, 35, 45), walls=0, T=60.0, rate=10.0, seed=0, speed=0.0):
    rows = []
    for d in dists:
        net, sw, _ = make_net([[0, 0], [d, 0]], model=model, walls=walls, seed=seed, speed=speed)
        st = burst_stats(run_traffic(net, sw, [(0, rate, 40)], T)[(0, 1)])
        rows.append({"dist_m": d, "walls": walls, **st})
    return rows


def link_vs_margin(model, margins=(25, 15, 10, 6, 3, 0), T=60.0, rate=10.0, seed=0, speed=0.0, dist=10.0):
    """One static (or moving) link whose mean SNR margin over the datasheet sensitivity is set by a
    single wall of the right loss. Bursty fading shows as P(loss | loss) above the loss rate."""
    rows = []
    for mg in margins:
        net, sw, cfg = make_net([[0, 0], [dist, 0]], model=model, seed=seed, speed=speed, walls=1,
                                sets=["comms.ext_busy_frac=0", "comms.ext_hidden_frac=0", "comms.antenna_sigma_db=0",
                                      "comms.shadow_sigma_db=0", "comms.wall_loss_db=0"])
        c = cfg.comms
        net._update_pl(0.0, sw)
        noise = 10 * math.log10(10 ** (c.noise_floor_dbm / 10) + 10 ** (c.interference_dbm / 10))
        need = net.sens - c.noise_floor_dbm + noise + mg        # target mean rx power
        c.wall_loss_db = float(max(net.Prx[0, 1] - need, 0.0))
        net.next_pl = 0.0
        st = burst_stats(run_traffic(net, sw, [(0, rate, 40)], T)[(0, 1)])
        rows.append({"margin_db": mg, **st})
    return rows


def contention(model, n, T=10.0, size=100, seed=0):
    """n nodes within 2 m of each other, every node saturated; returns collided share and delivery."""
    xy = [[0.5 * math.cos(2 * math.pi * k / n), 0.5 * math.sin(2 * math.pi * k / n)] for k in range(n)]
    net, sw, _ = make_net(xy, model=model, seed=seed, sets=["comms.min_interpacket_s=0", "comms.ext_busy_frac=0",
                                                            "comms.ext_hidden_frac=0", "comms.queue_len=1000"])
    seqs = run_traffic(net, sw, [(k, 2000.0, size) for k in range(n)], T)
    deliv = net.stats["delivered"].get("beacon", 0) / max(net.stats.get("pkt_tx", 0) * (n - 1), 1)
    coll = net.stats.get("collided_frames", 0) / max(net.stats.get("pkt_tx", 0), 1)
    return {"n": n, "frames": net.stats.get("pkt_tx", 0), "collided_frac": coll, "delivery_per_frame": deliv,
            "bianchi": bianchi_broadcast_collision(n, getattr(net, "cw_min", 31))}


def hidden_terminal(model, T=30.0, seed=0, rate=50.0, size=200):
    """A and C each 30 m from B on opposite sides, with 6 walls between A and C (they cannot
    sense each other) and none to B. Both send to everyone."""
    W = np.array([[0, 0, 6], [0, 0, 0], [6, 0, 0], ], int)
    W = np.pad(W, ((0, 1), (0, 1)), constant_values=9)
    net, sw, _ = make_net([[-30, 0], [0, 0], [30, 0]], model=model, walls=W, seed=seed,
                          sets=["comms.ext_busy_frac=0", "comms.ext_hidden_frac=0"])
    seqs = run_traffic(net, sw, [(0, rate, size), (2, rate, size)], T, poisson=True)
    return {"A->B": float(seqs[(0, 1)].mean()), "C->B": float(seqs[(2, 1)].mean()),
            "A senses C": bool(net.cs[0, 2])}


def single_uplink(model="packet", dist=5.0, walls=0, rate=120.0, size=160, T=30.0, seed=0, ap_rate=11.0):
    """One drone streaming to an access point (like the ToF stream to the laptop)."""
    net, sw, _ = make_net([[0, 0]], model=model, protocol="wifi_ap", walls=walls, ap_xy=(dist, 0), seed=seed,
                          sets=[f"comms.ap_rate_mbps={ap_rate}"])
    net.gcs_active = True
    seqs = run_traffic(net, sw, [(0, rate, size)], T)
    return {"dist_m": dist, "walls": walls, **burst_stats(seqs[(0, net.gcs)]),
            "retries": net.stats.get("retries", 0)}


def _fmt(rows):
    keys = list(rows[0])
    out = [" | ".join(keys)]
    for r in rows:
        out.append(" | ".join(f"{r[k]:.3f}" if isinstance(r[k], float) else str(r[k]) for k in keys))
    return "\n".join(out)


def main():
    for model in ("analytic", "packet"):
        print(f"\n## one link, 10 Hz beacons, mean SNR margin set by one wall, static, {model}")
        print(_fmt(link_vs_margin(model)))
    print("\n## same, packet model, both drones flying at 0.5 m/s (shorter fades)")
    print(_fmt(link_vs_margin("packet", speed=0.5)))
    print("\n## saturated broadcast contention, packet model vs slotted (Bianchi-style) estimate")
    print(_fmt([contention("packet", n) for n in (2, 5, 10, 25)]))
    print("\n## hidden terminal")
    for model in ("analytic", "packet"):
        print(model, hidden_terminal(model))
    print("\n## single drone -> access point stream (160 B at 120 Hz, unicast with retries), packet model")
    print(_fmt([single_uplink(dist=d, walls=w) for d, w in ((3, 0), (8, 0), (8, 2), (15, 3), (20, 4))]))


if __name__ == "__main__":
    main()
