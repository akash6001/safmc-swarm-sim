# Radio model: per packet

`comms.model: packet` (the default) simulates every radio frame the way an 802.11 stack
sends it. `comms.model: analytic` keeps the older per-tick approximation for comparison.
Code: `safmc_sim/radio.py`. Checks: `python -m safmc_sim.validation.radio_check` and
`tests/test_radio.py`.

## What each frame goes through

1. **Driver.** A message is cut into frames of at most `payload_max` bytes. A drone hands
   the radio one frame per `min_interpacket_s` (ESP-NOW's send-callback delay). An
   access point (`wifi_ap`) has no such delay.
2. **Channel access (802.11 DCF).** The frame waits for the medium to be idle for DIFS,
   then counts down a random backoff of 0..CW slots. The count freezes while the node
   senses another frame (mean power above `cs_threshold_dbm`) or a burst of other 2.4 GHz
   traffic, and resumes DIFS after the medium is idle again.
3. **Collisions.** Nodes whose counts end within one slot of each other transmit
   together. Nodes that cannot sense each other (hidden terminals) overlap at any time.
4. **Reception, per receiver.** The probability of decoding follows the ESP32-S3 PER
   curve on SINR (8 % PER at the datasheet sensitivity), times a capture term: an
   overlapping frame must be `sir_db` weaker than the wanted one. A receiver that is
   transmitting during the frame misses it (half duplex).
5. **Fading that lasts.** Every link has its own Rician (line of sight) or Rayleigh
   (through walls) fading, updated every `fade_update_s` as a correlated process. Its
   coherence time is 0.423 / fd, where fd is the Doppler shift from the two drones'
   speeds, with a floor `fade_doppler_min_hz` for people moving in the hall. A deep
   fade costs several frames in a row, so loss comes in bursts.
6. **Other users of 2.4 GHz.** Bursts our radios sense (they defer): `ext_busy_frac`,
   `ext_burst_s`. Bursts from sources they cannot sense, which raise the noise at every
   receiver: `ext_hidden_frac`, `ext_hidden_dbm`, `ext_hidden_burst_s`.
7. **Retries.** Broadcast (ESP-NOW, mesh relays, AP rebroadcasts) has no ACK and no retry.
   Unicast to the access point is ACKed and retried up to `retries` times with CW doubling.
8. A message reaches a receiver only if all its frames did.

Path loss, shadowing, antenna spread and landed-antenna loss are the same as in the
analytic model.

## Checks (small scenarios)

| check | result |
|---|---|
| 10 saturated broadcasters, CW 31 | 49 % of frames collide; slotted estimate 43 % (5 nodes: 26 % vs 22 %; 25: 80 % vs 78 %). The model counts a node that starts within one slot as colliding, which the estimate does not |
| one static link, 0 dB mean SNR margin, 10 Hz beacons | 48 % loss; P(loss after a loss) 0.68 against 0.30 after a success; mean run of losses 3.1, longest 16. The analytic model: 0.45 against 0.42 (independent) |
| same, both drones at 0.5 m/s | runs shorten to 1.8 (fades pass faster) |
| hidden terminals A and C either side of B | both lose 12 % at B, as in the analytic model |
| one drone streaming to an AP, 30 m and 7 walls | 26 % frame loss without retries, 5.3 % with 4 retries. Independent retries would give 0.1 %: a retry a few ms later meets the same fade |

## What the flight data can and cannot check

The flight summary (`data/flight_summary/`) holds no radio log: no RSSI, no sequence
numbers between drones, no ESP-NOW traffic. The only loss figure is the ToF frame drop
of one drone's stream to the laptop, and it is set by the firmware build (17 Dec build
88–94 %, 18 Dec build 6–7 %). The 18 Dec figure is 6.9 % with a range of 6.9–6.97 %
over six AMCL flights, which looks like a fixed rate shortfall, not radio loss, which
would vary with where the drone flew. The packet model gives 0 % loss for one drone
streaming 120 frames/s over 3–20 m with up to 4 walls. So none of the radio
parameters below is fitted to your data.

A short test would settle the main unknowns: two to five ESP32-S3 boards broadcasting
sequence-numbered ESP-NOW beacons at 10–50 Hz while flying or carried through the
arena, each logging (time, sender, sequence, RSSI). `radio_check.burst_stats` turns
each sender/receiver sequence into loss rate and burst lengths for direct comparison.

## Parameters and where they come from

| parameter | value | source |
|---|---|---|
| PHY timing: slot 20 µs, SIFS 10 µs, DIFS 50 µs, CWmin 31, CWmax 1023, 192 µs preamble | | 802.11b standard |
| sensitivity per rate | −98.4 dBm at 1 Mbps | ESP32-S3 datasheet |
| `pl0_db`, `path_loss_exp` | 40.05 dB, 2.0 | free space at 1 m; COST-231 multi-wall |
| coherence time 0.423 / fd | | Clarke/Jakes fading |
| `shadow_sigma_db`, `shadow_tau_s`, `rician_k_db` | 4 dB, 2 s, 6 dB | typical indoor literature, **not measured here** |
| `sir_db` (capture) | 10 dB | literature gives 4–10 dB for 802.11b; **guess** |
| `min_interpacket_s` | 4 ms | from Espressif's ESP-NOW throughput figure; **not measured on your boards** |
| `wall_loss_db`, `antenna_sigma_db`, `landed_loss_db` | 4, 2, 6 dB | **guesses** |
| `interference_dbm`, `ext_busy_frac`, `ext_burst_s` | −95 dBm, 10 %, 1.5 ms | **guesses**: venue Wi-Fi and other teams |
| `ext_hidden_frac`, `ext_hidden_dbm`, `ext_hidden_burst_s` | 2 %, −85 dBm, 2 ms | **guesses** |
| `fade_doppler_min_hz` | 1 Hz | **guess**: sets how long a static link stays in a fade |
| `tx_power_dbm`, `cs_threshold_dbm` | 15 dBm, −82 dBm | ESP32 setting and 802.11 default; check your firmware |

## Differences from the analytic model that change results

* The analytic model charged ESP-NOW's 4 ms driver delay to the shared channel, so 25
  drones "used" 30–55 % of the airtime. It is a per-drone delay, so the packet model
  shows 6–8 %, and far fewer losses from congestion.
* The analytic model let collisions succeed or fail by a fixed overlap probability. The
  packet model decides them by timing and signal strength.
* With `wifi_ap`, the access point is no longer starved by a fair-share rule: it gets
  DCF access like every station.
* Latency is about 35 ms higher. A message the drones make on a decision tick is handed
  to the radio at a random time within the next scheduler window, because real drones
  are not synchronised.

## Full runs: packet against analytic

Paired seeds, `python -m safmc_sim compare`, 18 December 2026. Score differences are
packet minus analytic with a 95 % interval.

| Runs | Score | Coverage | Other changes |
|---|---|---|---|
| frontier_shared, 25 drones, 20 seeds, compute off | +0.05 ± 3.4 | 0.867 → 0.861 | none clear |
| frontier_individual, 25 drones, 20 seeds, compute off | −1.6 ± 4.6 | no clear change | beacon gap p95 0.69 → 0.85 s |
| frontier_shared, 25 drones, 10 seeds, compute on | −3.0 ± 5.8 | 0.901 → 0.872, worse on 9 of 10 seeds | |
| zone_split, `venue_stress.yaml`, 10 seeds, compute on | −3.6 ± 4.2, lower on 7 of 10 seeds | no clear change | first rescue landing 66 → 90 s (p 0.08) |

In every set, beacons arrive more often (0.90 → 0.95–0.97), latency rises by about
35 ms and airtime falls to a fifth. None of the score changes is clear on its own, but
three of the four point the same way. The likely cause is event messages: bids, locks
and target claims go out in bursts and relay storms that collide, so each transmission
of a bid gets through 55–66 % of the time against 86 % in the analytic model. Run 20
seeds or more before trusting a strategy ranking made with either radio.

Wall time is about the same at 25 drones. Under `venue_stress.yaml` the packet model is
slower (105 → 161 s per run), because the busier channel means more events.
