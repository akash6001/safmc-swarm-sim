"""Onboard compute budget of each drone's ESP32-S3 (XIAO ESP32S3 Sense).

Every drone has two 240 MHz Xtensa LX7 cores. Everything the drone runs is a
FreeRTOS-like *task* pinned to one core with a fixed priority:

  task     default core/prio  what it runs                                   queue policy
  radio    0 / 9              Wi-Fi / ESP-NOW driver, per frame sent or heard  charge only
  tof      0 / 7              8 x VL53L5CX read-out, firmware median           charge only
  comms    0 / 6              message (de)serialisation, handlers, mesh relay  FIFO, 32 deep
  loc      0 / 5              localisation update (MCL/AMCL, ICP-to-map, EKF,  latest frame wins
                              NanoSLAM scan buffering, heading snap)
  decide   0 / 4              mission logic, frontier/goal choice, Dijkstra,   skip a tick while busy
                              landing spot, reactive avoidance, setpoints
  mapping  0 / 2              occupancy ray casting, map share export          latest frame wins
  camera   1 / 3              AprilTag on the newest frame + searched-floor    latest frame wins
                              bookkeeping
  slam     1 / 1              NanoSLAM pass (ICP matches + Gauss-Newton),      latest pass wins
                              teammates' keyframe ICP (collab)

Scheduling is fixed-priority and preemptive at the simulator's 30 Hz step (a fluid
model: inside a step each core gives its time to the highest-priority work first).
A job's *input* is captured when it is submitted (the ToF scan, the camera frame, the
received message); its *result* becomes visible when it finishes. Overruns therefore
degrade behaviour the way they would on the drone instead of stopping the run:

  * camera  frames are skipped -> lower AprilTag rate, narrower search, later detections
  * loc     scans are skipped and the pose correction is published late
  * decide  ticks are skipped -> setpoints and ToF avoidance react late
  * comms   messages wait in the queue; when it is full the oldest is dropped
  * slam    passes finish late -> stale corrections; a newer pass replaces a waiting one
  * mapping occupancy updates are skipped -> planning uses an older map

The ToF read-out is also limited by the I2C buses (VL53L5CX frames are large), and a
static memory plan puts what does not fit in internal SRAM into PSRAM, where the
work that touches it runs slower.

Cost sources (see COST_SOURCES): [m] measured on the team's drone, [p] a published
benchmark scaled to the ESP32-S3, [e] an engineering estimate. Every number can be
overridden with --set compute.costs.<key>=<value>; compute.speed_scale multiplies
all of them at once (1.2 = everything 20 % slower).
"""
from __future__ import annotations

import math
from collections import Counter, deque

import numpy as np

# where each default cost comes from; shown by `python -m safmc_sim compute`
COST_SOURCES = {
    "decide_call_us": ("e", "state machine, control law and MAVLink setpoint per decision tick"),
    "grid_cell_us": ("e", "one simple pass over one planning-grid cell (mask, compare, multiply), ~5 cycles"),
    "box_cell_us": ("e", "separable box filter (frontier gain), per cell per pass"),
    "dilate_op_us": ("e", "obstacle inflation, per occupied cell x kernel cell"),
    "edt_cell_us": ("e", "Euclidean distance transform (Felzenszwalb), per cell"),
    "dijkstra_cell_us": ("e", "8-connected Dijkstra with a binary heap, per grid cell (~500 cycles)"),
    "los_sample_us": ("e", "line-of-sight grid sample"),
    "ray_cell_us": ("e", "occupancy-grid ray-casting step"),
    "beam_us": ("e", "per ToF beam in avoidance / teammate filter (trig + compare)"),
    "tof_sensor_frame_us": ("e", "VL53L5CX ULD get_ranging_data CPU side + median of rows 2-5, per sensor"),
    "mcl_particle_beam_us": ("p", "likelihood-field weight per particle per beam: GAP9 1024 particles 1.9 ms "
                                  "at 400 MHz on 8 cores (Niculescu et al., DATE 2023), single core, ~64 beams, "
                                  "scaled to 240 MHz -> ~80 cycles"),
    "mcl_motion_particle_us": ("e", "odometry motion model per particle (3 Gaussian draws)"),
    "mcl_resample_particle_us": ("e", "systematic resampling per particle"),
    "mcl_kld_particle_us": ("e", "KLD-sampling bin hashing per particle (AMCL)"),
    "mcl_mean_particle_us": ("e", "weighted mean pose per particle (sin/cos)"),
    "icp_point_iter_us": ("m", "derived from NanoSLAM 23 ms per ICP match [urex 4.1] for 320 points x ~25 "
                               "iterations; used for ICP-to-map"),
    "slam_scan_point_us": ("e", "NanoSLAM scan buffering / de-skew per point"),
    "ekf_range_us": ("e", "UWB EKF update per range"),
    "apriltag_us_per_dec_px": ("p", "AprilTag 36h11 per decimated pixel: OpenMV H7 240x240 ~20 fps "
                                    "(kwagyeman, OpenMV forum 2018) and apriltag-esp32 HVGA <100 ms "
                                    "(raspiduino), scaled by CoreMark/MHz to ESP32-S3 (614 CoreMark)"),
    "apriltag_us_per_px": ("e", "decimation and image copy per full-resolution pixel"),
    "apriltag_detection_ms": ("e", "decode + homography + pose per detected tag"),
    "coverage_point_us": ("e", "searched-floor bookkeeping per footprint point (line of sight on own map)"),
    "tx_msg_us": ("e", "serialise + esp_now_send per message (hackaday ESP-NOW tests: ~1 ms per packet is "
                       "mostly airtime)"),
    "tx_byte_us": ("e", "per payload byte sent"),
    "rx_msg_us": ("e", "receive callback, queue copy and dispatch per message"),
    "rx_byte_us": ("e", "per payload byte received"),
    "radio_frame_us": ("e", "Wi-Fi driver interrupt + task per frame sent or received"),
    "map_cell_us": ("e", "merge or export of one map-delta cell"),
    "mavlink_util": ("e", "PX4 link (ODOMETRY in at 50 Hz, setpoints out) as a share of core 0"),
    "base_util": ("e", "FreeRTOS tick, idle hooks, Wi-Fi background, per core"),
    "psram_factor_random": ("e", "slow-down of random-access work whose data sits in PSRAM (cache misses)"),
    "psram_factor_stream": ("e", "slow-down of streaming work whose data sits in PSRAM"),
}

# which data block each task mostly touches, and how (for the PSRAM slow-down)
TASK_DATA = {
    "loc": [("likelihood_field", "random"), ("particles", "stream"), ("prior_map_points", "random")],
    "decide": [("planner_arrays", "random"), ("knowledge_grid", "stream")],
    "mapping": [("occupancy_grid", "random")],
    # the published AprilTag timings were taken with frames in PSRAM already -> stream factor only
    "camera": [("camera_frames", "stream"), ("apriltag_work", "stream")],
    # NanoSLAM's 23 ms / 4.5 ms were measured on the drone with its scans where they really live
    "slam": [],
    "comms": [("knowledge_grid", "random")],
}

# what each task's priority/core means for the report
TASK_ORDER = ("radio", "tof", "comms", "loc", "decide", "mapping", "camera", "slam")

# timings the team could measure on the chip, best first (most uncertain x most load)
MEASURE_LIST = [
    ("apriltag_us_per_dec_px", "AprilTag time per frame at 320x240, quad_decimate 2.0 and 1.5, with 0 and 1 "
                               "tag in view (esp_timer_get_time around apriltag_detector_detect)"),
    ("dijkstra_cell_us", "one Dijkstra replan on the 95x95 planning grid, plus the frontier-goal pick with "
                         "10 and 20 teammates' beacons"),
    ("mcl_particle_beam_us", "one MCL measurement update with 300 and 1000 particles x 32 beams, map in "
                             "SRAM and in PSRAM"),
    ("tof_sensor_frame_us", "8-sensor ToF read-out per ring frame: CPU time and I2C bus time per sensor at "
                            "your I2C clock and output settings"),
    ("rx_msg_us", "ESP-NOW receive callback to handler done, for a beacon and a 200-byte map delta"),
    ("decide_call_us", "one decision tick with no replan (mission logic + avoidance + setpoint)"),
    ("icp_point_iter_us", "one NanoSLAM pass at 20, 60 and 120 poses while the camera task is running "
                          "(the 23 ms / 4.5 ms figures were measured without AprilTag)"),
]


def nominal_costs(cfg):
    return dict(cfg.compute.costs)


class Job:
    __slots__ = ("start", "done", "cost", "t_sub", "t_start")

    def __init__(self, start, done, cost, t_sub):
        self.start = start
        self.done = done
        self.cost = cost
        self.t_sub = t_sub
        self.t_start = None


class Task:
    def __init__(self, name, core, prio, policy, maxq, factor):
        self.name = name
        self.core = int(core)
        self.prio = float(prio)
        self.policy = policy
        self.maxq = int(maxq)
        self.factor = factor        # PSRAM slow-down
        self.queue = deque()
        self.cur = None
        self.rem = 0.0
        self.debt = 0.0
        self.st = Counter()
        self.lat = []

    @property
    def busy(self):
        return self.cur is not None or bool(self.queue)


class DroneCPU:
    """Two cores, fixed-priority tasks, fluid scheduling per simulator step."""

    def __init__(self, cfg, i, factors):
        c = cfg.compute
        self.i = i
        self.scale = float(c.speed_scale)
        self.costs = c.costs
        self.n_cores = int(c.cores)
        self.tasks = {}
        for name, spec in c.tasks.items():
            core, prio = int(spec[0]), float(spec[1])
            core = min(core, self.n_cores - 1)
            pol = {"comms": "fifo", "decide": "skip", "radio": "charge", "tof": "charge"}.get(name, "latest")
            maxq = int(c.rx_queue_len) if name == "comms" else 1
            self.tasks[name] = Task(name, core, prio, pol, maxq, factors.get(name, 1.0))
        self.by_core = [sorted([t for t in self.tasks.values() if t.core == k], key=lambda t: -t.prio)
                        for k in range(self.n_cores)]
        bu = float(self.costs["base_util"])
        self.base = [bu + (float(self.costs["mavlink_util"]) if k == self.tasks["decide"].core else 0.0)
                     for k in range(self.n_cores)]
        self.busy = np.zeros(self.n_cores)     # busy seconds (incl. base)
        self.win = np.zeros(self.n_cores)
        self.win_t0 = 0.0
        self.peak = np.zeros(self.n_cores)
        self.t_total = 0.0
        self.t_air = 0.0                        # time airborne (utilisation is quoted over this)
        self.busy_air = np.zeros(self.n_cores)
        self.task_air = Counter()               # busy seconds per task while airborne
        self.done_air = Counter()               # jobs finished per task while airborne
        self.air = True

    # ------------------------------------------------------------------ submit
    def submit(self, name, t, start=None, done=None, cost=None):
        """Queue a job. start(t_start) runs the work and returns its cost [s] (or give cost);
        done(t_done) publishes the result. Returns False if the job was not accepted."""
        tk = self.tasks[name]
        tk.st["submitted"] += 1
        if tk.policy == "skip" and tk.busy:
            tk.st["skipped"] += 1
            return False
        if tk.policy == "latest" and tk.queue:
            tk.queue.popleft()
            tk.st["replaced"] += 1
        if tk.policy == "fifo" and len(tk.queue) >= tk.maxq:
            tk.queue.popleft()
            tk.st["overflow"] += 1
        tk.queue.append(Job(start, done, cost, t))
        return True

    def charge(self, name, cost_s):
        """Fixed work with no result (driver, serialisation, ToF read-out)."""
        tk = self.tasks[name]
        tk.debt += cost_s * tk.factor
        tk.st["charged_s_x1e6"] += int(cost_s * 1e6)

    def is_busy(self, name):
        return self.tasks[name].busy

    # ------------------------------------------------------------------ run
    def advance(self, t0, t1, air=True):
        dt = t1 - t0
        if dt <= 0:
            return
        self.air = air
        if air:
            self.t_air += dt
        for k in range(self.n_cores):
            used = dt * self.base[k]
            for tk in self.by_core[k]:
                while used < dt - 1e-12:
                    if tk.debt > 0:
                        u = min(tk.debt, dt - used)
                        tk.debt -= u
                        tk.st["busy_us"] += int(u * 1e6)
                        if air:
                            self.task_air[tk.name] += u
                        used += u
                        continue
                    if tk.cur is None:
                        if not tk.queue:
                            break
                        job = tk.queue.popleft()
                        ts = t0 + used
                        job.t_start = ts
                        c = job.cost if job.cost is not None else job.start(ts)
                        tk.cur = job
                        tk.rem = max(float(c) * self.scale * tk.factor, 1e-7)
                    u = min(tk.rem, dt - used)
                    tk.rem -= u
                    used += u
                    tk.st["busy_us"] += int(u * 1e6)
                    if air:
                        self.task_air[tk.name] += u
                    if tk.rem <= 1e-12:
                        job = tk.cur
                        tk.cur = None
                        td = t0 + used
                        tk.st["done"] += 1
                        if air:
                            self.done_air[tk.name] += 1
                        tk.lat.append(td - job.t_sub)
                        if job.done is not None:
                            job.done(td)
            self.busy[k] += used
            self.win[k] += used
            if air:
                self.busy_air[k] += used
        self.t_total += dt
        if t1 - self.win_t0 >= 1.0:
            span = t1 - self.win_t0
            self.peak = np.maximum(self.peak, self.win / span)
            self.win[:] = 0.0
            self.win_t0 = t1

    def util(self):
        """Mean utilisation of each core while airborne (whole run if it never flew)."""
        if self.t_air > 0:
            return self.busy_air / self.t_air
        return self.busy / max(self.t_total, 1e-9)


class ComputeSystem:
    """All drones' CPUs + the static parts of the budget (I2C buses, memory plan)."""

    def __init__(self, cfg, n_drones, arena=None):
        self.cfg = cfg
        self.c = cfg.compute
        self.costs = self.c.costs
        self.memory = memory_plan(cfg, arena)
        f = self._factors()
        self.drones = [DroneCPU(cfg, i, f) for i in range(n_drones)]
        self.tof = tof_bus(cfg)
        self.t_last = 0.0

    def _factors(self):
        place = {b["name"]: b["where"] for b in self.memory["blocks"]}
        out = {}
        for task, deps in TASK_DATA.items():
            fac = 1.0
            for name, kind in deps:
                if place.get(name) == "psram":
                    k = self.costs["psram_factor_random"] if kind == "random" else self.costs["psram_factor_stream"]
                    fac = max(fac, float(k))
            out[task] = fac
        return out

    def advance(self, t, air=None):
        """Run every drone's CPU from the last call up to t. air: bool per drone (stats only)."""
        t0 = self.t_last
        for k, d in enumerate(self.drones):
            d.advance(t0, t, True if air is None else bool(air[k]))
        self.t_last = t

    # ------------------------------------------------------------------ cost helpers (seconds)
    def us(self, key, n=1.0):
        return float(self.costs[key]) * n * 1e-6

    def work_cost(self, w):
        """Cost [s] of the counted work units of one decision / mapping / message job."""
        k = self.costs
        s = (w.get("decide", 0) * k["decide_call_us"] + w.get("grid", 0) * k["grid_cell_us"]
             + w.get("box", 0) * k["box_cell_us"] + w.get("dilate", 0) * k["dilate_op_us"]
             + w.get("edt", 0) * k["edt_cell_us"] + w.get("dijkstra", 0) * k["dijkstra_cell_us"]
             + w.get("los", 0) * k["los_sample_us"] + w.get("ray", 0) * k["ray_cell_us"]
             + w.get("beam", 0) * k["beam_us"] + w.get("map_cell", 0) * k["map_cell_us"]
             + w.get("cov_pt", 0) * k["coverage_point_us"])
        return s * 1e-6

    def loc_cost(self, w):
        k = self.costs
        s = (w.get("pf_beam", 0) * k["mcl_particle_beam_us"] + w.get("pf_motion", 0) * k["mcl_motion_particle_us"]
             + w.get("pf_resample", 0) * k["mcl_resample_particle_us"] + w.get("pf_kld", 0) * k["mcl_kld_particle_us"]
             + w.get("pf_mean", 0) * k["mcl_mean_particle_us"] + w.get("icp_pt_iter", 0) * k["icp_point_iter_us"]
             + w.get("slam_pt", 0) * k["slam_scan_point_us"] + w.get("ekf_range", 0) * k["ekf_range_us"]
             + w.get("beam", 0) * k["beam_us"])
        return s * 1e-6

    def apriltag_cost(self, n_det):
        cam = self.cfg.camera
        px = cam.width * cam.height
        dpx = px / max(cam.decimate, 1.0) ** 2
        k = self.costs
        return (dpx * k["apriltag_us_per_dec_px"] + px * k["apriltag_us_per_px"]) * 1e-6 \
            + n_det * k["apriltag_detection_ms"] * 1e-3

    def tx_cost(self, size):
        return self.us("tx_msg_us") + self.us("tx_byte_us", size)

    def rx_cost(self, size):
        return self.us("rx_msg_us") + self.us("rx_byte_us", size)

    # ------------------------------------------------------------------ results
    def _flown(self):
        d = [x for x in self.drones if x.t_air > 0]
        return d or self.drones

    def task_table(self):
        """Per task, averaged over drones that flew, over their airborne time: core, priority,
        share of its core, jobs done per second, share of jobs dropped, latency."""
        d = self._flown()
        T = sum(max(x.t_air, 1e-9) if x.t_air > 0 else x.t_total for x in d)
        rows = []
        for name in TASK_ORDER:
            tk0 = d[0].tasks[name]
            sub = sum(x.tasks[name].st["submitted"] for x in d)
            done = sum(x.done_air[name] if x.t_air > 0 else x.tasks[name].st["done"] for x in d)
            lost = sum(x.tasks[name].st["replaced"] + x.tasks[name].st["skipped"] + x.tasks[name].st["overflow"]
                       for x in d)
            lat = [v for x in d for v in x.tasks[name].lat]
            busy = sum(x.task_air[name] if x.t_air > 0 else x.tasks[name].st["busy_us"] * 1e-6 for x in d) / T
            charge = tk0.policy == "charge"
            rows.append({"task": name, "core": tk0.core, "prio": tk0.prio, "policy": tk0.policy,
                         "psram_factor": round(tk0.factor, 2), "load": busy,
                         "rate_hz": None if charge else done / T,
                         "drop_frac": None if charge else lost / max(sub, 1),
                         "lat_mean_ms": 1000 * float(np.mean(lat)) if lat else None,
                         "lat_p95_ms": 1000 * float(np.percentile(lat, 95)) if lat else None,
                         "lat_max_ms": 1000 * float(np.max(lat)) if lat else None})
        return rows

    def summary(self):
        """Flat keys added to a run's results (not part of the fixed metric set)."""
        d = self._flown()
        u = np.array([x.util() for x in d])
        pk = np.array([x.peak for x in d])
        out = {"cpu_util_core0": round(float(u[:, 0].mean()), 3),
               "cpu_util_core1": round(float(u[:, 1].mean()) if u.shape[1] > 1 else 0.0, 3),
               "cpu_peak_1s": round(float(pk.max()), 3),
               "tof_hz_bus_limit": round(self.tof["max_hz"], 2)}
        for r in self.task_table():
            name = r["task"]
            out[f"cpu_{name}_load"] = round(r["load"], 4)
            if r["policy"] != "charge":
                out[f"cpu_{name}_drop_frac"] = round(r["drop_frac"], 3)
                out[f"cpu_{name}_lat_p95_ms"] = round(r["lat_p95_ms"], 1) if r["lat_p95_ms"] is not None else -1
            if name == "camera":
                out["apriltag_hz"] = round(r["rate_hz"], 2)
            if name == "loc":
                out["loc_update_hz"] = round(r["rate_hz"], 2)
            if name == "decide":
                out["decide_hz"] = round(r["rate_hz"], 2)
        return out


# ====================================================================== static parts
def tof_bus(cfg):
    """VL53L5CX read-out on the I2C buses -> highest ToF ring rate the buses allow."""
    c = cfg.compute
    n_sens = 8
    per_bus = math.ceil(n_sens / max(int(c.i2c_buses), 1))
    t_read = c.tof_frame_bytes * 9.0 / c.i2c_hz + c.i2c_txn_overhead_ms * 1e-3
    max_hz = c.i2c_max_util / (per_bus * t_read)
    return {"sensors_per_bus": per_bus, "t_read_ms": 1000 * t_read, "max_hz": max_hz,
            "bus_util_at_cfg": per_bus * t_read * cfg.sim.tof_hz}


def _loc_methods(cfg):
    m = cfg.loc.method
    if m == "hybrid":
        return {cfg.loc.hybrid_known, cfg.loc.hybrid_unknown}
    return {m}


def memory_plan(cfg, arena=None):
    """Static memory need per drone and where each block lands (SRAM first, by priority)."""
    c = cfg.compute
    W = arena.W if arena is not None else cfg.arena.field_w
    H = arena.H if arena is not None else cfg.arena.field_h
    meth = _loc_methods(cfg)
    occ_cells = math.ceil((W + 1) / cfg.map.res) * math.ceil((H + 1) / cfg.map.res)
    kn_cells = math.ceil((W + 1) / cfg.map.search_res) * math.ceil((H + 1) / cfg.map.search_res)
    blocks = []

    def add(name, nbytes, prio, need=True):
        if need and nbytes > 0:
            blocks.append({"name": name, "bytes": int(nbytes), "prio": prio})

    pf = meth & {"mcl", "amcl"}
    n_part = max(cfg.amcl.max_particles if "amcl" in pf else 0, cfg.mcl.n_particles if "mcl" in pf else 0)
    add("particles", n_part * 16 * 2, 1, bool(pf))                 # x, y, th, w float32 + resample copy
    lf_cells = math.ceil((W + 1) / cfg.mcl.map_res) * math.ceil((H + 1) / cfg.mcl.map_res)
    add("likelihood_field", lf_cells * c.lf_cell_bytes, 2, bool(pf))
    add("knowledge_grid", kn_cells * 3, 3)                         # state + searched + dirty flags
    add("planner_arrays", kn_cells * 16, 4)                         # cost, dist (f32), pred (i32), gain (f32)
    add("occupancy_grid", occ_cells * c.occ_cell_bytes, 5)
    add("prior_map_points", 4000 * 16, 6, "icp_map" in meth)        # ~4000 wall points with normals + kd-tree
    if "nanoslam" in meth:
        add("slam_scans", cfg.nanoslam.max_poses * (320 * 16 + 64), 8)
    add("comms_queues", (cfg.comms.queue_len + c.rx_queue_len) * 260, 2)
    cam = cfg.camera
    if cam.enabled:
        add("camera_frames", c.camera_fb_count * cam.width * cam.height, 9)
        add("apriltag_work", cam.width * cam.height * c.apriltag_bytes_per_px, 7)
    free = c.sram_kb * 1024 - c.sram_reserved_kb * 1024
    left = free
    for b in sorted(blocks, key=lambda b: b["prio"]):
        if b["bytes"] <= left:
            b["where"] = "sram"
            left -= b["bytes"]
        else:
            b["where"] = "psram"
    psram = sum(b["bytes"] for b in blocks if b["where"] == "psram")
    return {"blocks": blocks, "sram_free_bytes": int(free), "sram_used_bytes": int(free - left),
            "psram_used_bytes": int(psram), "psram_bytes": int(c.psram_kb * 1024),
            "fits": psram <= c.psram_kb * 1024}


def static_budget(cfg):
    """Expected load of each task from rates x unit costs, without running a mission.

    A rough first look: it assumes the default behaviour (replan every strategy.replan_s,
    map share every map.share_period_s) and ignores message traffic peaks."""
    k = cfg.compute.costs
    s = cfg.sim
    cam = cfg.camera
    meth = _loc_methods(cfg)
    tb = tof_bus(cfg)
    tof_hz = min(s.tof_hz, tb["max_hz"])
    kn = math.ceil((cfg.arena.field_w + 1) / cfg.map.search_res) * math.ceil((cfg.arena.field_h + 1) / cfg.map.search_res)
    loads = {}
    loads["tof"] = tof_hz * 8 * k["tof_sensor_frame_us"] * 1e-6
    loc = 0.0
    if meth & {"mcl", "amcl"}:
        n = cfg.amcl.max_particles if "amcl" in meth else cfg.mcl.n_particles
        b = cfg.mcl.beams
        loc += tof_hz * n * k["mcl_motion_particle_us"] * 1e-6 + tof_hz * n * k["mcl_mean_particle_us"] * 1e-6
        loc += cfg.mcl.rate_hz * n * (b * k["mcl_particle_beam_us"] + k["mcl_resample_particle_us"]) * 1e-6
    if "icp_map" in meth:
        loc += cfg.icp_map.rate_hz * 300 * cfg.nanoslam.icp_iters * 0.6 * k["icp_point_iter_us"] * 1e-6
    if "nanoslam" in meth:
        loc += tof_hz * 64 * k["slam_scan_point_us"] * 1e-6
    loads["loc"] = loc
    rep = 1.0 / max(cfg.strategy.replan_s, 0.5)
    plan = rep * kn * (k["dijkstra_cell_us"] + 2 * k["edt_cell_us"] + 12 * k["grid_cell_us"] + 4 * k["box_cell_us"]) * 1e-6
    loads["decide"] = s.decision_hz * k["decide_call_us"] * 1e-6 + plan
    loads["mapping"] = 5.0 * 64 * 15 * k["ray_cell_us"] * 1e-6
    if cam.enabled:
        px = cam.width * cam.height
        loads["camera"] = s.camera_hz * (px / cam.decimate ** 2 * k["apriltag_us_per_dec_px"] + px * k["apriltag_us_per_px"]) * 1e-6
    if "nanoslam" in meth:
        p = cfg.nanoslam
        n_avg = min(p.max_poses, 60)
        per_pass = (p.optimise_every * 1.8 * p.icp_ms_per_match + n_avg * p.solve_ms_per_pose) * 1e-3
        loads["slam"] = per_pass / (p.optimise_every * p.pose_interval_s)
    loads["comms"] = cfg.swarm.n_drones * cfg.comms.beacon_hz * (k["rx_msg_us"] + 40 * k["rx_byte_us"]) * 1e-6
    loads["radio"] = cfg.swarm.n_drones * cfg.comms.beacon_hz * k["radio_frame_us"] * 1e-6
    per_core = [0.0] * int(cfg.compute.cores)
    for name, v in loads.items():
        core = min(int(cfg.compute.tasks[name][0]), len(per_core) - 1)
        per_core[core] += v * cfg.compute.speed_scale
    dec_core = min(int(cfg.compute.tasks["decide"][0]), len(per_core) - 1)
    for kk in range(len(per_core)):
        per_core[kk] += k["base_util"] + (k["mavlink_util"] if kk == dec_core else 0.0)
    return {"loads": loads, "per_core": per_core, "tof": tb}


def format_report(cfg, budget=None, mem=None, runs=None):
    """Plain-text report: static budget, memory plan, simulated task tables, cost sources, what to measure."""
    out = []
    b = budget or static_budget(cfg)
    tb = b["tof"]
    out.append(f"ESP32-S3 x{cfg.compute.cores} @ {cfg.compute.cpu_mhz:.0f} MHz, speed_scale {cfg.compute.speed_scale}")
    out.append(f"ToF I2C: {tb['sensors_per_bus']} sensors/bus, {tb['t_read_ms']:.1f} ms per read -> "
               f"max {tb['max_hz']:.1f} Hz ring rate (configured {cfg.sim.tof_hz:g} Hz)")
    out.append("\nStatic estimate (rates x unit costs):")
    for name in TASK_ORDER:
        if name in b["loads"]:
            core = min(int(cfg.compute.tasks[name][0]), int(cfg.compute.cores) - 1)
            out.append(f"  {name:8s} core {core}  {100 * b['loads'][name]:5.1f} %")
    out.append("  " + ", ".join(f"core {k}: {100 * v:.0f} %" for k, v in enumerate(b["per_core"])))
    m = mem or memory_plan(cfg)
    out.append(f"\nMemory: {m['sram_used_bytes'] / 1024:.0f} of {m['sram_free_bytes'] / 1024:.0f} KB free SRAM used, "
               f"{m['psram_used_bytes'] / 1024:.0f} KB in PSRAM" + ("" if m["fits"] else "  ** does not fit **"))
    for blk in sorted(m["blocks"], key=lambda x: x["prio"]):
        out.append(f"  {blk['name']:18s} {blk['bytes'] / 1024:7.1f} KB  {blk['where']}")
    if runs:
        out.append(format_runs(runs))
    out.append("\nUnit costs ([m] measured on the drone, [p] published benchmark scaled, [e] estimate):")
    for key, (tag, note) in COST_SOURCES.items():
        out.append(f"  [{tag}] {key} = {cfg.compute.costs[key]:g}  {note}")
    out.append("\nOn-chip timings that would sharpen the model most:")
    for n, (key, what) in enumerate(MEASURE_LIST, 1):
        out.append(f"  {n}. {what}  ({key})")
    return "\n".join(out)


# ====================================================================== CLI helper
_SCORE_KEYS = ("score", "coverage", "found_victims", "found_fires", "first_detect_s", "loc_err_mean_m", "crashed")


def _one(job):
    """(overrides, seed, max_t) -> (task table, summary, a few mission results). Runs in a worker."""
    from .config import make_config
    from .sim import Simulation
    ov, seed, max_t = job
    ov = dict(ov, seed=seed)
    ov.setdefault("arena_seed", seed)
    cfg = make_config(None, overrides=ov)
    sim = Simulation(cfg)
    res = sim.run(max_t=max_t)
    tab = sim.compute.task_table() if sim.compute is not None else []
    summ = sim.compute.summary() if sim.compute is not None else {}
    return tab, summ, {k: res.get(k) for k in _SCORE_KEYS}


def _mean_rows(tabs):
    out = []
    for rows in zip(*tabs):
        r = dict(rows[0])
        for k in ("load", "rate_hz", "drop_frac", "lat_mean_ms", "lat_p95_ms", "lat_max_ms"):
            v = [x[k] for x in rows if x.get(k) is not None]
            r[k] = float(np.mean(v)) if v else None
        if rows[0].get("lat_max_ms") is not None:
            r["lat_max_ms"] = max(x["lat_max_ms"] for x in rows if x.get("lat_max_ms") is not None)
        out.append(r)
    return out


def run_budget(swarm=None, strategies=None, seeds=(0,), sets=None, max_t=None, workers=None, compare=False,
               progress=True):
    """Fly each strategy under the swarm config with the compute model on and collect, per strategy,
    the mean task table, utilisation and (with compare) the same mission results with it off.
    Returns (cfg of the first run, [(label, rows, util, results_on, results_off)])."""
    import os
    from concurrent.futures import ProcessPoolExecutor
    from .config import make_config
    from .workflow import FAST, load_swarm
    name, _, run, ov = load_swarm(swarm)
    for k, v in (sets or {}).items():
        ov[k] = v
    if run.get("fast"):
        for k, v in FAST.items():
            ov.setdefault(k, v)
    strategies = list(strategies or [ov.get("strategy.name", "hybrid")])
    jobs = []
    for st in strategies:
        o = dict(ov)
        o["strategy.name"] = st
        for on in ([True, False] if compare else [True]):
            for s in seeds:
                jobs.append((st, on, (dict(o, **{"compute.enabled": on}), int(s), max_t)))
    workers = workers or max(1, min(len(jobs), (os.cpu_count() or 2) - 1))
    if progress:
        print(f"{len(jobs)} runs ({name}: {', '.join(strategies)}; seeds {list(seeds)}) on {workers} workers ...",
              flush=True)
    if workers > 1:
        with ProcessPoolExecutor(workers) as ex:
            outs = list(ex.map(_one, [j[2] for j in jobs]))
    else:
        outs = [_one(j[2]) for j in jobs]
    cfg0 = make_config(None, overrides=dict(jobs[0][2][0], seed=int(seeds[0])))
    report = []
    for st in strategies:
        on = [o for j, o in zip(jobs, outs) if j[0] == st and j[1]]
        off = [o for j, o in zip(jobs, outs) if j[0] == st and not j[1]]
        rows = _mean_rows([o[0] for o in on])
        util = {k: float(np.mean([o[1][k] for o in on])) for k in ("cpu_util_core0", "cpu_util_core1")}
        util["cpu_peak_1s"] = max(o[1]["cpu_peak_1s"] for o in on)

        def avg(lst):
            return {k: (float(np.mean([x[2][k] for x in lst if x[2].get(k) is not None]))
                        if any(x[2].get(k) is not None for x in lst) else None) for k in _SCORE_KEYS} if lst else None
        report.append((st, rows, util, avg(on), avg(off)))
    return cfg0, report


def format_runs(report):
    out = []
    for st, rows, util, r_on, r_off in report:
        out.append(f"\nSimulated with {st}: core 0 {100 * util['cpu_util_core0']:.0f} %, core 1 "
                   f"{100 * util['cpu_util_core1']:.0f} % busy in flight (busiest 1 s: {100 * util['cpu_peak_1s']:.0f} %)")
        out.append("  task     core prio  load   rate/s  dropped  lat mean  lat p95   lat max  psram")
        for r in rows:
            rate = "" if r["rate_hz"] is None else f"{r['rate_hz']:6.2f}"
            drop = "" if r["drop_frac"] is None else f"{100 * r['drop_frac']:5.1f} %"
            lm = "" if r["lat_mean_ms"] is None else f"{r['lat_mean_ms']:6.1f} ms"
            lp = "" if r["lat_p95_ms"] is None else f"{r['lat_p95_ms']:6.1f} ms"
            lx = "" if r.get("lat_max_ms") is None else f"{r['lat_max_ms']:7.0f} ms"
            out.append(f"  {r['task']:8s} {r['core']:4d} {r['prio']:4.0f} {100 * r['load']:5.1f} % {rate:>7s} "
                       f"{drop:>8s} {lm:>9s} {lp:>8s} {lx:>9s}  x{r['psram_factor']:.2f}")
        if r_off is not None:
            out.append("  mission    with budget  unlimited compute")
            for k in _SCORE_KEYS:
                a, b = r_on.get(k), r_off.get(k)
                fa = "-" if a is None else f"{a:.3g}"
                fb = "-" if b is None else f"{b:.3g}"
                out.append(f"  {k:16s} {fa:>9s} {fb:>12s}")
    return "\n".join(out)
