"""Onboard compute model: scheduler semantics, static budget, and runs that overrun the chip."""
import pytest

from safmc_sim import compute as C
from safmc_sim.config import make_config
from safmc_sim.metrics import METRICS
from safmc_sim.sim import Simulation

DT = 1 / 30


def _cpu(**sets):
    ov = {f"compute.{k}": v for k, v in sets.items()}
    cfg = make_config(overrides=ov)
    return C.DroneCPU(cfg, 0, {})


def _run(cpu, t_end, t0=0.0):
    t = t0
    while t < t_end - 1e-9:
        cpu.advance(t, t + DT)
        t += DT
    return t


def test_job_result_appears_after_its_cost():
    cpu = _cpu()
    out = []
    cpu.submit("camera", 0.0, cost=0.1, done=lambda td: out.append(td))
    t = _run(cpu, 0.05)
    assert out == []
    _run(cpu, 0.2, t)
    # 0.1 s of work on core 1, which also carries the base load
    assert len(out) == 1 and 0.1 <= out[0] < 0.12


def test_priority_preempts_on_same_core():
    cpu = _cpu()
    got = {}
    cpu.submit("slam", 0.0, cost=0.2, done=lambda td: got.setdefault("slam", td))
    cpu.submit("camera", 0.0, cost=0.05, done=lambda td: got.setdefault("camera", td))
    _run(cpu, 0.5)
    assert got["camera"] < got["slam"]            # camera outranks slam on core 1
    assert got["slam"] >= 0.25 - 1e-6              # slam waited for the camera


def test_latest_replaces_waiting_frame_and_skip_drops_ticks():
    cpu = _cpu()
    ran = []
    cpu.submit("camera", 0.0, start=lambda ts: (ran.append(0), 0.08)[1])
    t = _run(cpu, DT)
    for k in range(1, 5):                          # 4 more frames arrive while the first is still running
        cpu.submit("camera", t, start=lambda ts, k=k: (ran.append(k), 0.08)[1])
    _run(cpu, 1.0, t)
    assert ran == [0, 4]
    tk = cpu.tasks["camera"]
    assert tk.st["replaced"] == 3 and tk.st["done"] == 2
    cpu = _cpu()
    ok = [cpu.submit("decide", 0.0, cost=0.5) for _ in range(3)]
    assert ok == [True, False, False]


def test_fifo_queue_overflows_oldest():
    cpu = _cpu(rx_queue_len=4)
    seen = []
    for k in range(10):
        cpu.submit("comms", 0.0, start=lambda ts, k=k: (seen.append(k), 0.001)[1])
    _run(cpu, 0.5)
    assert seen == [6, 7, 8, 9]
    assert cpu.tasks["comms"].st["overflow"] == 6


def test_charge_steals_time_from_lower_priority():
    cpu = _cpu()
    done = []
    cpu.charge("tof", 0.05)                        # higher priority than loc on core 0
    cpu.submit("loc", 0.0, cost=0.01, done=done.append)
    _run(cpu, 0.2)
    assert done and done[0] > 0.06


def test_speed_scale_slows_everything():
    a, b = _cpu(), _cpu(speed_scale=2.0)
    ta, tb = [], []
    a.submit("camera", 0.0, cost=0.05, done=ta.append)
    b.submit("camera", 0.0, cost=0.05, done=tb.append)
    _run(a, 0.5)
    _run(b, 0.5)
    assert tb[0] > ta[0] + 0.04


def test_tof_bus_limit_and_memory_plan():
    cfg = make_config()
    tb = C.tof_bus(cfg)
    assert 20 < tb["max_hz"] < 60                  # 4 VL53L5CX frames per bus at 1 MHz
    slow = C.tof_bus(make_config(overrides={"compute.i2c_hz": 400e3}))
    assert slow["max_hz"] < 15                     # at 400 kHz the 15 Hz ring no longer fits
    m = C.memory_plan(cfg)
    assert m["fits"] and m["sram_used_bytes"] <= m["sram_free_bytes"]
    big = C.memory_plan(make_config(overrides={"compute.sram_kb": 256}))
    assert sum(b["where"] == "psram" for b in big["blocks"]) > sum(b["where"] == "psram" for b in m["blocks"])
    sb = C.static_budget(cfg)
    assert all(0 <= v < 1 for v in sb["per_core"])
    assert set(C.COST_SOURCES) == set(cfg.compute.costs)
    assert all(v[0] in "mpe" for v in C.COST_SOURCES.values())
    txt = C.format_report(cfg)
    assert "AprilTag" in txt and "PSRAM" in txt


BASE = {"swarm.n_drones": 10, "sim.mission_time_s": 70.0, "swarm.group2_time_s": 10.0, "strategy.n_explorers": 3,
        "sim.tof_hz": 7.5, "seed": 3}


def _sim(**ov):
    cfg = make_config(overrides=dict(BASE, **ov))
    sim = Simulation(cfg)
    return sim, sim.run()


def test_run_reports_compute_and_keeps_metrics():
    sim, r = _sim(**{"loc.method": "hybrid"})
    assert sim.compute is not None
    for k in ("cpu_util_core0", "cpu_util_core1", "apriltag_hz", "cpu_camera_drop_frac", "loc_update_hz"):
        assert k in r
    assert 0 < r["cpu_util_core1"] <= 1.0
    assert 0 < r["apriltag_hz"] <= 5.0 + 1e-6
    assert len(METRICS) == 36
    assert 0 <= r["score"] <= r["max_possible"]


def test_disabled_restores_old_loop():
    sim, r = _sim(**{"compute.enabled": False})
    assert sim.compute is None and "cpu_util_core0" not in r
    assert r["run_time_s"] > 0


@pytest.mark.parametrize("case", [
    {"compute.speed_scale": 6.0},                                        # chip 6x slower than assumed
    {"camera.decimate": 1.0, "sim.camera_hz": 10.0},                     # AprilTag cannot keep up
    {"loc.method": "amcl", "amcl.max_particles": 20000, "amcl.min_particles": 20000},
    {"compute.rx_queue_len": 2, "compute.costs.rx_msg_us": 20000.0},    # comms handler too slow
])
def test_overrun_degrades_instead_of_crashing(case):
    sim, r = _sim(**case)
    assert r["run_time_s"] > 0 and 0 <= r["score"] <= r["max_possible"]
    lost = max(r["cpu_camera_drop_frac"], r["cpu_loc_drop_frac"], r["cpu_decide_drop_frac"],
               r["cpu_comms_drop_frac"])
    assert lost > 0.03 or r["cpu_peak_1s"] >= 0.99
