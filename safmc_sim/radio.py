"""Per-packet 2.4 GHz radio: an event-driven 802.11 DCF (CSMA/CA) simulation.

Selected with ``comms.model: packet`` (the default). ``comms.model: analytic`` keeps
the older per-tick airtime-sharing approximation in ``comms.py``.

What happens to every frame
  * A message is split into frames of at most ``payload_max`` bytes. Each frame waits
    for its node's driver (``min_interpacket_s`` after the node's previous frame
    start: ESP-NOW's ~4 ms send-callback overhead), then for the medium to be idle
    for DIFS, then counts down a random backoff of 0..CW slots.
  * Backoff counters freeze while a node senses another transmission (mean received
    power >= ``cs_threshold_dbm``) or a burst of other 2.4 GHz traffic, and resume
    DIFS after the medium goes idle again (802.11 DCF).
  * Nodes whose counters expire within one slot of each other transmit together
    (a collision). Nodes that cannot sense each other (hidden terminals) overlap freely.
  * Each receiver decodes a frame with a probability set by its SINR: signal and every
    overlapping frame's power at that receiver include path loss, shadowing and the
    current small-scale fading of that link. A receiver that is itself transmitting
    during the frame misses it (half duplex).
  * Small-scale fading is a time-correlated Rician (line of sight) or Rayleigh (through
    walls) process per link. Its coherence time follows the Doppler shift of the two
    drones' speeds (Tc = 0.423 / fd), with a floor ``fade_doppler_min_hz`` for people
    and objects moving in the hall. A deep fade therefore wipes out several frames in a
    row: loss comes in bursts, as it does on real links.
  * Other 2.4 GHz users: bursts that our radios sense (they defer, ``ext_busy_frac``,
    ``ext_burst_s``) and bursts from hidden sources that our radios do not sense and
    that raise the noise at every receiver (``ext_hidden_frac``, ``ext_hidden_dbm``,
    ``ext_hidden_burst_s``).
  * Broadcast (ESP-NOW, mesh relays, AP rebroadcasts) has no ACK and no retry, with a
    fixed CW = CWmin. Unicast uplink to the access point (``wifi_ap``) is ACKed: a lost
    data frame or ACK is retried up to ``retries`` times with CW doubling up to CWmax.
  * A message reaches a receiver only when all of its frames did.

The path-loss, shadowing, antenna and queue models are shared with ``comms.Network``.
"""
from __future__ import annotations

import math

import numpy as np

from .comms import Network
from .dynamics import CRASHED

C_LIGHT = 299_792_458.0
F_CARRIER = 2.437e9           # channel 6
LAMBDA = C_LIGHT / F_CARRIER  # 0.123 m
DSSS_RATES = (1.0, 2.0, 5.5, 11.0)
INF = float("inf")


def phy_timing(rate, preamble_us):
    """(slot, sifs, difs, preamble, cw_min, ack_air) in seconds for a PHY rate [802.11-2020]."""
    if rate in DSSS_RATES:            # 802.11b DSSS/CCK
        slot, sifs = 20e-6, 10e-6
        pre = preamble_us * 1e-6
        cw_min = 31
        ack = pre + 14 * 8 / 1e6      # ACK at 1 Mbps
    else:                              # OFDM (11g/n, 2.4 GHz)
        slot, sifs = 9e-6, 10e-6
        pre = 20e-6
        cw_min = 15
        ack = pre + 4e-6 * math.ceil((16 + 14 * 8 + 6) / 24)   # ACK at 6 Mbps
    return slot, sifs, sifs + 2 * slot, pre, cw_min, ack


class _Tx:
    """One frame on the air."""
    __slots__ = ("src", "s", "e", "sig", "I", "deaf", "rx", "unicast", "ext")

    def __init__(self, src, s, e, sig, rx, unicast):
        self.src, self.s, self.e, self.sig, self.rx, self.unicast = src, s, e, sig, rx, unicast
        self.I = None
        self.deaf = None
        self.ext = 0.0                 # part of I that is hidden non-802.11 noise


class PacketNetwork(Network):
    def __init__(self, cfg, arena, n_drones, rng):
        super().__init__(cfg, arena, n_drones, rng)
        c = self.c
        n = self.n
        self.slot, self.sifs, self.difs, self.pre, cw_min, self.ack_air = phy_timing(self.rate, c.preamble_us)
        self.cw_min = int(c.cw_min) if c.get("cw_min") is not None else cw_min
        self.cw_max = int(c.get("cw_max", 1023))
        self.N_lin = 10 ** (c.noise_floor_dbm / 10) + 10 ** (c.interference_dbm / 10)
        self.snr_sens = self.sens - c.noise_floor_dbm   # SNR at the datasheet sensitivity (PER 8 %)
        # per-node MAC state
        self.cur = [None] * n          # message being sent
        self.frag = np.zeros(n, int)
        self.okmask = [None] * n       # receivers that got every frame so far
        self.rxset = [None] * n
        self.retry = np.zeros(n, int)
        self.cw = np.full(n, self.cw_min)
        self.has = np.zeros(n, bool)   # a frame is waiting for the medium
        self.resume = np.zeros(n)      # backoff counting (re)starts at this time
        self.rem = np.zeros(n)         # backoff slots left
        self.busy_until = np.zeros(n)  # medium sensed busy until
        self.next_drv = np.zeros(n)    # driver can take the next frame
        self.ok_node = np.ones(n, bool)
        self.air = []                  # frames on the air
        # fading: scattered component per link, unit power, symmetric
        self.H = np.zeros((n, n), complex)
        self._fade_init = False
        self.last_fade_t = 0.0
        self.speed = np.zeros(n)
        self.t_done = 0.0
        self.P_lin = None
        # other 2.4 GHz users
        self.ext_next = self._ext_gap(c.ext_busy_frac, c.ext_burst_s, 0.0)
        self.hid_next = self._ext_gap(c.ext_hidden_frac, c.ext_hidden_burst_s, 0.0)
        self.hid_until = -1.0
        self.hid_lin = 10 ** (c.ext_hidden_dbm / 10)
        self.stats.update({"frames_lost": 0, "retries": 0, "collided_frames": 0, "ext_bursts": 0})

    # ------------------------------------------------------------------ helpers
    def _ext_gap(self, frac, burst, t):
        if frac <= 0 or burst <= 0:
            return INF
        mean_off = burst * (1 - frac) / frac
        return t + self.rng.exponential(mean_off)

    def _fades(self, t):
        """Advance the per-link fading to time t and refresh the received-power matrix."""
        c = self.c
        n = self.n
        if not self._fade_init:
            z = (self.rng.normal(size=(n, n)) + 1j * self.rng.normal(size=(n, n))) / math.sqrt(2)
            self.H = np.triu(z, 1) + np.triu(z, 1).T
            self._fade_init = True
            self.last_fade_t = t
        else:
            d = max(t - self.last_fade_t, 0.0)
            if d < c.fade_update_s and self.P_lin is not None:
                return
            fd = np.maximum((self.speed[:, None] + self.speed[None, :]) / LAMBDA, c.fade_doppler_min_hz)
            rho = np.exp(-d * fd / 0.423)
            z = (self.rng.normal(size=(n, n)) + 1j * self.rng.normal(size=(n, n))) / math.sqrt(2)
            z = np.triu(z, 1) + np.triu(z, 1).T
            self.H = rho * self.H + np.sqrt(1 - rho * rho) * z
            self.last_fade_t = t
        K = 10 ** (c.rician_k_db / 10)
        los = self.nwalls == 0
        mu = np.where(los, math.sqrt(K / (K + 1)), 0.0)
        sg = np.where(los, math.sqrt(1 / (K + 1)), 1.0)
        g = np.abs(mu + sg * self.H) ** 2
        np.fill_diagonal(g, 1.0)
        self.P_lin = 10 ** (self.Prx / 10) * g

    def _airtime_frame(self, nbytes, unicast):
        a = self.pre + (self.c.overhead_bytes + nbytes) * 8 / (self.rate * 1e6)
        if unicast:
            a += self.sifs + self.ack_air
        return a

    def _receivers(self, i):
        if self.protocol == "wifi_ap" and i != self.gcs:
            return np.array([self.gcs]), True
        ok = self.ok_node.copy()
        ok[i] = False
        if not self.gcs_active:
            ok[self.gcs] = False
        return np.nonzero(ok)[0], False

    def _load(self, i, t, spread=0.0):
        """Take node i's next message if it has none, and draw a backoff for its next frame.

        `spread`: a message that became ready before this scheduler window is handed to the
        radio at a random time within the window (the drones' clocks are not synchronised,
        while the simulator runs every drone's decisions on the same tick)."""
        if self.cur[i] is None:
            q = self.queues[i]
            while q and not self.ok_node[i]:
                q.popleft()
            if not q or not self.ok_node[i]:
                self.has[i] = False
                return
            m = q.popleft()
            self.cur[i] = m
            self.frag[i] = 0
            self.retry[i] = 0
            self.cw[i] = self.cw_min
            self.okmask[i] = None
            self.rxset[i] = None
            tr = m.tr if m.tr is not None else m.t0
            if tr < t and spread > 0:
                tr = t + self.rng.uniform(0, spread)
        else:
            tr = t
        self.has[i] = True
        self.resume[i] = max(tr, t, self.next_drv[i], self.busy_until[i] + self.difs)
        self.rem[i] = self.rng.integers(0, self.cw[i] + 1)

    def _freeze(self, sense, s, e_busy):
        """Nodes in mask `sense` see the medium busy from s until e_busy (array or scalar)."""
        cnt = sense & self.has & (self.resume <= s)
        if cnt.any():
            att = self.resume[cnt] + self.rem[cnt] * self.slot
            self.rem[cnt] = np.maximum(np.ceil((att - s) / self.slot - 1e-6), 0)
        self.busy_until = np.where(sense, np.maximum(self.busy_until, e_busy), self.busy_until)
        h = sense & self.has
        self.resume[h] = np.maximum(self.resume[h], self.busy_until[h] + self.difs)

    # ------------------------------------------------------------------ API
    def _arrive(self, j, m, t):
        key = (m.origin, m.seq)
        if key in self.seen[j]:
            return
        self.seen[j].add(key)
        self.stats["delivered"][m.kind] = self.stats["delivered"].get(m.kind, 0) + 1
        self.stats["lat_sum"] += t - m.t0
        self.stats["lat_n"] += 1
        self.inbox[j].append((t, m))
        r = None
        if self.protocol == "espnow_mesh" and m.ttl > 0:
            r = type(m)(m.kind, j, m.origin, m.seq, m.size, m.payload, m.ttl - 1, m.t0)
        if self.protocol == "wifi_ap" and j == self.gcs and m.origin != self.gcs:
            r = type(m)(m.kind, j, m.origin, m.seq, m.size, m.payload, 0, m.t0)
        if r is not None:
            r.tr = t + self.rng.uniform(0, self.c.mesh_jitter_s)
            self._enqueue(j, r)
            if self.cur[j] is None and not self.has[j] and self.ok_node[j]:
                self._load(j, t)

    # ------------------------------------------------------------------ scheduler
    def step(self, t, dt, swarm):
        if self.protocol == "none":
            return
        c = self.c
        t = max(t, self.t_done)            # windows never go back in time
        if t >= self.next_pl:
            self._update_pl(t, swarm)
            self.next_pl = t + c.pl_update_s
            self.P_lin = None
        alive = np.ones(self.n, bool)
        alive[: self.N] = swarm.phase != CRASHED
        if not self.gcs_active:
            alive[self.gcs] = False
        self.ok_node = alive & self.associated
        self.speed[: self.N] = np.hypot(swarm.v[:, 0], swarm.v[:, 1])
        for i in range(self.n):
            if not self.ok_node[i]:
                if self.cur[i] is not None:
                    self._finish_msg(i, t, failed=True)
                self.has[i] = False
                self.queues[i].clear()
            elif not self.has[i] and self.cur[i] is None and self.queues[i]:
                self._load(i, t, spread=dt)
        self._fades(t)
        T1 = t + dt
        self.t_done = T1
        slot = self.slot
        while True:
            att = np.where(self.has, self.resume + self.rem * slot, INF)
            k = int(np.argmin(att))
            ta = att[k]
            te = min((x.e for x in self.air), default=INF)
            tnext = min(ta, te, self.ext_next, self.hid_next)
            if tnext >= T1:
                break
            if te <= tnext:                    # a frame ends (before anything starts at the same time)
                tx = min(self.air, key=lambda x: x.e)
                self.air.remove(tx)
                self._end(tx)
                continue
            self._fades(tnext)
            if self.hid_next <= tnext:
                self._hidden_burst(tnext)
                continue
            if self.ext_next <= tnext:
                self._ext_burst(tnext)
                continue
            starters = np.nonzero(att < ta + slot)[0]
            self._start(starters, att[starters])

    def _on_air(self, i):
        return any(x.src == i for x in self.air)

    def _hidden_burst(self, s):
        c = self.c
        e = s + self.rng.exponential(c.ext_hidden_burst_s)
        self.hid_until = max(self.hid_until, e)
        for x in self.air:
            x.I = x.I + self.hid_lin
            x.ext += self.hid_lin
        self.hid_next = self._ext_gap(c.ext_hidden_frac, c.ext_hidden_burst_s, e)

    def _ext_burst(self, s):
        c = self.c
        if self.air:          # the other network defers to our frame on the air
            self.ext_next = max(x.e for x in self.air) + self.difs
            return
        e = s + self.rng.exponential(c.ext_burst_s)
        self._freeze(np.ones(self.n, bool), s, e)
        self.stats["ext_bursts"] += 1
        self.ext_next = self._ext_gap(c.ext_busy_frac, c.ext_burst_s, e)

    def _start(self, starters, s_arr):
        c = self.c
        P = self.P_lin
        new = []
        for i, s in zip(starters.tolist(), s_arr.tolist()):
            m = self.cur[i]
            if self.rxset[i] is None:
                rx, uni = self._receivers(i)
                self.rxset[i] = (rx, uni)
                self.okmask[i] = np.zeros(self.n, bool)
                self.okmask[i][rx] = True
            rx, uni = self.rxset[i]
            nf = self._nfrag(m.size)
            nbytes = min(m.size - self.frag[i] * c.payload_max, c.payload_max) if nf > 1 else m.size
            a = self._airtime_frame(nbytes, uni)
            tx = _Tx(i, s, s + a, P[i].copy(), rx, uni)
            tx.ext = self.hid_lin if self.hid_until > s else 0.0
            tx.I = np.zeros(self.n) + tx.ext
            tx.deaf = np.zeros(self.n, bool)
            self.has[i] = False
            if not (self.protocol == "wifi_ap" and i == self.gcs):   # an AP/laptop has no ESP-NOW driver delay
                self.next_drv[i] = s + c.min_interpacket_s
            self.stats["airtime_s"] += a
            self.stats["pkt_tx"] += 1
            new.append(tx)
        # mutual interference with frames already on the air and among the new ones
        for tx in new:
            for x in self.air:
                if x.e > tx.s:
                    x.I += P[tx.src]
                    x.deaf[tx.src] = True
                    tx.I += P[x.src]
                    tx.deaf[x.src] = True
            self.air.append(tx)
        if len(new) > 1:
            self.stats["collided_frames"] += len(new)
            for a_ in new:
                for b_ in new:
                    if a_ is not b_:
                        a_.I += P[b_.src]
                        a_.deaf[b_.src] = True
        # everyone who senses a new frame defers until it ends
        src = np.array([x.src for x in new])
        ends = np.array([x.e for x in new])
        sense = self.cs[src]                      # (k, n)
        e_b = np.where(sense, ends[:, None], -INF).max(axis=0)
        mask = sense.any(axis=0)
        mask[src] = True                          # a transmitter is busy with its own frame
        e_b[src] = np.maximum(e_b[src], ends)
        self._freeze(mask, float(s_arr.min()), e_b)

    @staticmethod
    def _ext_I(tx):
        return tx.ext

    def _end(self, tx):
        c = self.c
        i = tx.src
        rx = tx.rx
        sig = tx.sig[rx]
        I = tx.I[rx]
        snr = 10 * np.log10(sig / (self.N_lin + I))
        p_ok = 1.0 - 1.0 / (1.0 + np.exp(snr - self.snr_sens + 2.44))
        # capture: an overlapping frame of our own kind (same spreading code / OFDM symbols)
        # is not suppressed like noise; the wanted frame survives only if it is sir_db stronger
        sir = 10 * np.log10(sig / np.maximum(I - self._ext_I(tx), 1e-30))
        p_ok = p_ok / (1.0 + np.exp(-(sir - c.sir_db)))
        ok = (self.rng.random(len(rx)) < p_ok) & ~tx.deaf[rx]
        if self.cur[i] is None:            # node died while the frame was on the air
            return
        if tx.unicast:
            if ok[0]:   # ACK back to the sender (reciprocal link, no interference during SIFS)
                snr_a = 10 * np.log10(self.P_lin[rx[0], i] / self.N_lin)
                ok[0] = self.rng.random() < 1.0 - 1.0 / (1.0 + math.exp(snr_a - self.snr_sens + 2.44))
            if not ok[0]:
                self.stats["frames_lost"] += 1
                if self.retry[i] < c.retries:
                    self.retry[i] += 1
                    self.stats["retries"] += 1
                    self.cw[i] = min(2 * (self.cw[i] + 1) - 1, self.cw_max)
                    self._load(i, tx.e)
                    return
        else:
            self.stats["frames_lost"] += int((~ok).sum())
        self.okmask[i][rx[~ok]] = False
        self.frag[i] += 1
        self.retry[i] = 0
        self.cw[i] = self.cw_min
        if self.frag[i] >= self._nfrag(self.cur[i].size) or (tx.unicast and not ok[0]):
            self._finish_msg(i, tx.e)
        self._load(i, tx.e)

    def _finish_msg(self, i, t_done, failed=False):
        m = self.cur[i]
        self.cur[i] = None
        if self.rxset[i] is None:
            return
        rx = self.rxset[i][0]
        got = rx[self.okmask[i][rx]] if not failed else rx[:0]
        if self.recorder is not None:
            self.recorder.packet(t_done, i, m.kind, m.size, len(rx), len(got))
        lat = 0.002
        for j in got.tolist():
            if i < self.N and j < self.N:
                self.links.add((min(i, j), max(i, j)))
            if self.ok_node[j]:
                self._arrive(j, m, t_done + lat)
        self.rxset[i] = None
        self.okmask[i] = None
