"""Scenarios run on PX4 SITL: takeoff, a step move, then a failsafe trigger, with 1-5 drones.

Each drone's "ESP32" follows the team's flow as far as this repo knows it: it streams offboard
position setpoints (20 Hz, assumed), switches PX4 to Offboard, arms, climbs to the flight
altitude and flies to its targets. The laptop's GCS heartbeat reaches PX4 through the ESP, as
QGroundControl does on the drones. What happens when a link fails is set per scenario.
"""
from __future__ import annotations

import csv
import json
import math
import os
import time
from dataclasses import dataclass, field

import numpy as np

from . import params as PP
from .bridge import Drone, EspLink, Lockstep, Px4Process, SimLink, find_px4, mode_name, sitl_redefaulted
from .quad import Quad, QuadParams

SP_HZ = 20          # ESP offboard setpoint rate [assume]
HB_HZ = 1           # heartbeats
REC_HZ = 20         # trace rate

# RC sticks centred, arm switch low, mode switch on slot 4 (Position), kill switch off
RC_IDLE = [1500, 1500, 1500, 1500, 1000, 1500, 1000, 1000]


@dataclass
class Event:
    t: float                  # seconds after every drone is hovering
    action: str               # goto | router_off | esp_freeze | flow_loss | kill | rc_loss | land
    drones: list | None = None  # None = all
    args: dict = field(default_factory=dict)


@dataclass
class Scenario:
    name: str
    title: str
    events: list
    duration: float = 25.0            # seconds after hover
    esp_on_router_loss: str = "continue"   # continue | stop | force_disarm
    esp_detect_s: float = 0.5         # ESP's laptop-link timeout for the force-disarm design [assume]
    px4_params: dict = field(default_factory=dict)       # extra PX4 params for every drone
    px4_params_per: dict = field(default_factory=dict)   # drone index -> extra params
    rc: bool = True
    what_to_look_at: str = ""


def _targets(n, d=1.5):
    return [{"dx": 0.0, "dy": d}] * n


SCENARIOS = {
    "step": Scenario("step", "Take off, hover, fly 1.5 m forward and hold",
                     [Event(2.0, "goto", None, {"rel": (0.0, 1.5)})], duration=12.0,
                     what_to_look_at="Step response of PX4's own position controller vs the sim's cascade."),
    "s1_router_off": Scenario("s1_router_off", "S-1 router off, today's setup (ESP keeps flying, PX4 params as on drone 6)",
                              [Event(2.0, "goto", None, {"rel": (0.0, 1.0)}), Event(6.0, "router_off")], duration=20.0,
                              esp_on_router_loss="continue",
                              what_to_look_at="Do motors stop? Inspection wants all motors off at once."),
    "s1_router_off_esp_bridge": Scenario("s1_router_off_esp_bridge", "S-1 router off, ESP only relays the laptop (setpoints stop with the link)",
                                         [Event(2.0, "goto", None, {"rel": (0.0, 1.0)}), Event(6.0, "router_off")], duration=25.0,
                                         esp_on_router_loss="stop",
                                         what_to_look_at="Offboard loss after COM_OF_LOSS_T (1 s), then COM_OBL_RC_ACT 0 (Position mode)."),
    "s1_force_disarm": Scenario("s1_force_disarm", "S-1 proposed fix: ESP sees the laptop link drop and sends a forced disarm",
                                [Event(2.0, "goto", None, {"rel": (0.0, 1.0)}), Event(6.0, "router_off")], duration=12.0,
                                esp_on_router_loss="force_disarm",
                                what_to_look_at="Motors stop in the air within ESP timeout + one MAVLink hop."),
    "s1_px4_dll_disarm": Scenario("s1_px4_dll_disarm", "S-1 PX4-only fix: NAV_DLL_ACT=6 (disarm), COM_DL_LOSS_T=5 (its minimum)",
                                  [Event(2.0, "goto", None, {"rel": (0.0, 1.0)}), Event(6.0, "router_off")], duration=15.0,
                                  esp_on_router_loss="continue", px4_params={"NAV_DLL_ACT": 6, "COM_DL_LOSS_T": 5},
                                  what_to_look_at="PX4 disarms only after COM_DL_LOSS_T >= 5 s."),
    "s7_esp_freeze": Scenario("s7_esp_freeze", "S-7 ESP freezes in flight (no setpoints, no ESP heartbeat), RC link up",
                              [Event(2.0, "goto", None, {"rel": (0.0, 1.0)}), Event(6.0, "esp_freeze", [0])], duration=25.0,
                              what_to_look_at="Offboard loss -> COM_OBL_RC_ACT 0 (Position mode) with RC present."),
    "s7_esp_freeze_no_rc": Scenario("s7_esp_freeze_no_rc", "S-7 ESP freezes, no RC transmitter on",
                                    [Event(2.0, "goto", None, {"rel": (0.0, 1.0)}), Event(6.0, "esp_freeze", [0])], duration=25.0,
                                    rc=False, what_to_look_at="Offboard loss without RC: Position mode cannot run, fallback."),
    "flow_loss": Scenario("flow_loss", "Optical flow drops out on one drone for 3 s",
                          [Event(2.0, "goto", None, {"rel": (0.0, 1.0)}), Event(6.0, "flow_loss", [0], {"dur": 3.0})], duration=20.0,
                          what_to_look_at="Sim: position freezes, land after odom.failsafe_after_s 1.5 s. PX4: dead reckoning, COM_POS_FS_*, EKF2_NOAID_TOUT."),
    "flow_loss_long": Scenario("flow_loss_long", "Optical flow drops out on one drone for 10 s",
                               [Event(2.0, "goto", None, {"rel": (0.0, 1.0)}), Event(6.0, "flow_loss", [0], {"dur": 10.0})], duration=24.0,
                               what_to_look_at="Longer than EKF2_NOAID_TOUT (5 s): when does PX4 drop its position estimate, and what then?"),
    "battery": Scenario("battery", "Battery drains to critical (7 %) and emergency (5 %) in flight on one drone",
                        [Event(2.0, "goto", None, {"rel": (0.0, 1.0)})], duration=42.0,
                        px4_params_per={0: {"SIM_BAT_DRAIN": 40.0, "SIM_BAT_MIN_PCT": 0.0}},
                        what_to_look_at="Drone 6 has COM_LOW_BAT_ACT 0: PX4 only warns. The sim lands at 8 %."),
    "kill": Scenario("kill", "S-2 kill switch on the RC (RC_MAP_KILL_SW 7) on one drone",
                     [Event(2.0, "goto", None, {"rel": (0.0, 1.0)}), Event(6.0, "kill", [0])], duration=10.0,
                     what_to_look_at="Motors stop at once; the drone drops from 0.5 m."),
    "rc_loss": Scenario("rc_loss", "RC receiver stops in Offboard (drone 6: NAV_RCL_ACT 5 terminate, COM_RCL_EXCEPT 0)",
                        [Event(2.0, "goto", None, {"rel": (0.0, 1.0)}), Event(6.0, "rc_loss", [0])], duration=15.0,
                        what_to_look_at="COM_RCL_EXCEPT 0 does not exempt Offboard, and CBRK_FLIGHTTERM only blocks the failure detector's termination, so expect motors off after COM_RC_LOSS_T."),
}
SUITE = ["step", "s1_router_off", "s1_router_off_esp_bridge", "s1_force_disarm", "s1_px4_dll_disarm",
         "s7_esp_freeze", "s7_esp_freeze_no_rc", "flow_loss", "flow_loss_long", "battery", "kill", "rc_loss"]


def start_poses(n, spacing=0.6):
    """Drones in a row across the start area, facing +y (the sim's yaw = 90 deg)."""
    x0 = 1.0
    return [(x0 + i * spacing, 0.6, math.pi / 2) for i in range(n)]


class EspBrain:
    """What one drone's ESP32 does, as far as the SITL needs it."""

    def __init__(self, d: Drone, alt: float, sc: Scenario, fix_params: dict | None = None, verify: dict | None = None):
        self.d = d
        self.fix = list((fix_params or {}).items())
        self.verify = verify          # full overlay to check against PX4's param list (one drone is enough)
        self.param_report = None
        self.alt = alt
        self.sc = sc
        self.target = np.array(d.start[:2])
        self.yaw = d.start[2]
        self.state = "boot"       # boot -> arming -> climb -> air
        self.t_state = 0.0
        self.alive = True         # ESP running
        self.laptop_link = True   # router on
        self.t_link_lost = None
        self.force_sent = False
        self.sp_on = True

    def tick(self, t, k, dt):
        d, esp = self.d, self.d.esp
        n_sp = max(1, int(round(1 / (SP_HZ * dt))))
        n_hb = max(1, int(round(1 / (HB_HZ * dt))))
        if not self.alive:
            return
        if self.laptop_link and k % n_hb == 0:
            esp.heartbeat_gcs()        # laptop -> router -> ESP -> PX4
        if k % n_hb == 0:
            esp.heartbeat_esp()
        if not self.laptop_link and self.sc.esp_on_router_loss == "force_disarm" and not self.force_sent \
                and t - self.t_link_lost >= self.sc.esp_detect_s:
            esp.disarm(force=True)
            self.force_sent = True
            self.sp_on = False
        if not self.laptop_link and self.sc.esp_on_router_loss == "stop":
            self.sp_on = False
        if self.sp_on and esp.local is not None and k % n_sp == 0:
            (x, y), yaw = d.to_local(self.target, self.yaw)
            esp.setpoint_pos(t * 1000, x, y, -self.alt, yaw)
        # boot: put back the overlay values that SITL scripts re-defaulted, check the full list, then arm
        if self.state == "boot" and esp.heard and t > 2.0:
            self.state, self.t_state = "params", t
            self._fix_i = 0
            if self.verify is not None:
                esp.param_request_list()
        elif self.state == "params":
            if self._fix_i < len(self.fix) and k % 2 == 0:
                for name, val in self.fix[self._fix_i:self._fix_i + 8]:
                    esp.param_set(name, val)
                self._fix_i += 8
            done_fix = self._fix_i >= len(self.fix) and all(_same(esp.params.get(n), v) for n, v in self.fix)
            done_list = self.verify is None or (esp.param_count > 0 and len(esp.params) >= esp.param_count)
            if (done_fix and done_list) or t - self.t_state > 8.0:
                self.param_report = dict(
                    reset=len(self.fix),
                    not_applied=sorted(n for n, v in self.fix if not _same(esp.params.get(n), v)))
                if self.verify is not None:
                    miss = sorted(n for n in self.verify if n not in esp.params)
                    diff = sorted(n for n, v in self.verify.items() if n in esp.params and not _same(esp.params[n], v))
                    self.param_report.update(px4_params=len(esp.params), overlay=len(self.verify),
                                             unknown_to_px4=miss, differ=diff,
                                             differ_values={n: [esp.params[n], self.verify[n]] for n in diff})
                self.state, self.t_state = "ready", t
        elif self.state == "ready" and esp.local is not None and t > 6.0:
            self.state, self.t_state = "arming", t
            esp.set_mode(6)
        elif self.state == "arming":
            if esp.armed and mode_name(esp.mode) == "OFFBOARD":
                self.state, self.t_state = "climb", t
            elif t - self.t_state > 0.5 and k % int(1.0 / dt) == 0:
                esp.set_mode(6)
                esp.arm()
        elif self.state == "climb" and d.quad.height > self.alt - 0.08:
            self.state, self.t_state = "air", t


def _same(a, b):
    if a is None:
        return False
    return abs(float(a) - float(b)) <= 1e-4 * max(1.0, abs(float(b)))


class Recorder:
    def __init__(self, out_dir, n):
        self.rows = []
        self.events = []
        self.n = n
        self.out_dir = out_dir

    def row(self, t, i, d: Drone, brain: EspBrain):
        q, esp = d.quad, d.esp
        x, y, yaw = q.sim_pose()
        if esp.local is not None:
            ex, ey = d.from_local(esp.local[0], esp.local[1])
            ez = -esp.local[2]
        else:
            ex = ey = ez = float("nan")
        self.rows.append(dict(t=round(t, 3), drone=i, x=round(x, 4), y=round(y, 4), h=round(q.height, 4),
                              yaw_deg=round(math.degrees(yaw), 2), vx=round(q.v[0], 3), vy=round(-q.v[1], 3), vz=round(-q.v[2], 3),
                              est_x=round(ex, 4), est_y=round(ey, 4), est_h=round(ez, 4),
                              thrust=round(float(q.u.sum()), 4), armed=int(esp.armed), mode=mode_name(esp.mode),
                              flow_ok=int(q.flow_ok), esp=brain.state, tilt_deg=round(q.tilt_deg(), 2)))

    def event(self, t, i, kind, text):
        self.events.append(dict(t=round(t, 3), drone=i, kind=kind, text=text))

    def write(self):
        os.makedirs(self.out_dir, exist_ok=True)
        if self.rows:
            with open(os.path.join(self.out_dir, "trace.csv"), "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(self.rows[0].keys()))
                w.writeheader()
                w.writerows(self.rows)
        with open(os.path.join(self.out_dir, "events.jsonl"), "w") as f:
            for e in self.events:
                f.write(json.dumps(e) + "\n")


def run_scenario(sc: Scenario, n: int = 3, seed: int = 0, out_dir: str = "results/px4sitl/run",
                 build: str | None = None, overlay: str = PP.DEFAULT_OVERLAY, alt: float = 0.5,
                 cfg=None, log=print, keep_ulog: bool = True, extra_params: dict | None = None,
                 return_recorder: bool = False):
    """Run one scenario on PX4 SITL. Returns the summary dict (also written to out_dir/summary.json)."""
    build = build or find_px4()
    if build is None:
        raise RuntimeError("PX4 SITL build not found: set PX4_DIR to a PX4-Autopilot tree built with "
                           "`make px4_sitl_default` (see docs/px4_sitl.md)")
    os.makedirs(out_dir, exist_ok=True)
    rng = np.random.default_rng(seed)
    P = PP.read_overlay(overlay)
    P.update(sc.px4_params)
    P.update(extra_params or {})
    odom = cfg.odom if cfg is not None else None
    drone_cfg = cfg.drone if cfg is not None else None
    drones, brains = [], []
    poses = start_poses(n)
    wall0 = time.time()
    procs = []
    try:
        for i in range(n):
            Pi = dict(P)
            Pi.update(sc.px4_params_per.get(i, {}))
            qp = QuadParams.from_overlay(Pi)
            if odom is not None:
                qp.flow_scale_err = float(rng.normal(odom.scale_mean, odom.scale_sigma))
                qp.gyro_bias_sigma_dps = float(odom.gyro_bias_sigma_dps)
            else:
                qp.flow_scale_err = float(rng.normal(0.02, 0.01))
            if drone_cfg is not None:
                qp.drag = float(drone_cfg.drag)
                qp.turbulence_acc = float(drone_cfg.turbulence_acc)
                qp.turbulence_tau = float(drone_cfg.turbulence_tau)
            q = Quad(qp, np.random.default_rng(seed * 100 + i))
            q.place(*poses[i])
            link = SimLink(i)
            esp = EspLink(i, i + 1)
            proc = Px4Process(build, i, os.path.join(out_dir, f"px4_{i}"), PP.env_for(Pi))
            procs.append(proc)
            d = Drone(i, q, link, esp, proc, poses[i])
            d.rc[:8] = RC_IDLE
            drones.append(d)
        ls = Lockstep(drones, dt=0.004, rc=sc.rc)
        ls.wait_connect()
        redef = sitl_redefaulted(build)
        brains = []
        for i, d in enumerate(drones):
            Pi = dict(P)
            Pi.update(sc.px4_params_per.get(i, {}))
            brains.append(EspBrain(d, alt, sc, fix_params={k: v for k, v in Pi.items() if k in redef},
                                   verify=Pi if i == 0 else None))
        rec = Recorder(out_dir, n)
        n_rec = int(round(1 / (REC_HZ * ls.dt)))
        t_hover = None
        t_end = None
        ev_queue = sorted(sc.events, key=lambda e: e.t)
        ev_done = []
        flow_until = [0.0] * n
        prev_armed = [False] * n
        prev_mode = [0] * n
        boot_limit = 60.0
        while True:
            ls.step()
            t = ls.t
            while ls.outputs_stopped:
                ts, i = ls.outputs_stopped.pop(0)
                rec.event(ts, i, "sim", "PX4 stopped sending motor outputs: motors treated as off")
            for i, (d, b) in enumerate(zip(drones, brains)):
                b.tick(t, ls.k, ls.dt)
                if flow_until[i] and t >= flow_until[i]:
                    d.quad.flow_ok = True
                    flow_until[i] = 0.0
                    rec.event(t, i, "sim", "optical flow back")
                while d.esp.texts:
                    tt, sev, txt = d.esp.texts.pop(0)
                    rec.event(tt, i, "px4", txt.strip())
                d.esp.acks.clear()
                if d.esp.armed != prev_armed[i]:
                    rec.event(t, i, "state", "armed" if d.esp.armed else "disarmed")
                    prev_armed[i] = d.esp.armed
                if d.esp.mode != prev_mode[i] and d.esp.heard:
                    rec.event(t, i, "mode", mode_name(d.esp.mode))
                    prev_mode[i] = d.esp.mode
                if d.quad.crashed:
                    rec.event(t, i, "sim", d.quad.crashed)
                    d.quad.crashed = ""
                if not d.proc.alive():
                    raise RuntimeError(f"PX4 instance {i} exited; see {d.proc.workdir}/px4.log")
            if ls.k % n_rec == 0:
                for i, (d, b) in enumerate(zip(drones, brains)):
                    rec.row(t, i, d, b)
            if t_hover is None:
                if all(b.state == "air" for b in brains):
                    t_hover = t + 2.0     # let them settle
                    rec.event(t, -1, "sim", "all drones at flight altitude")
                elif t > boot_limit:
                    raise RuntimeError("drones did not all reach flight altitude: " +
                                       ", ".join(f"{i}:{b.state}/{mode_name(b.d.esp.mode)}" for i, b in enumerate(brains)))
                continue
            if t_end is None:
                t_end = t_hover + sc.duration
            tr = t - t_hover
            while ev_queue and tr >= ev_queue[0].t:
                e = ev_queue.pop(0)
                ids = list(range(n)) if e.drones is None else [i for i in e.drones if i < n]
                for i in ids:
                    _apply(e, i, drones[i], brains[i], t, flow_until, rec)
                ev_done.append(dict(t=round(t, 3), t_rel=e.t, action=e.action, drones=ids))
            if t >= t_end:
                break
        rec.write()
        summary = dict(scenario=sc.name, title=sc.title, n=n, seed=seed, t_hover=round(t_hover, 3),
                       sim_seconds=round(ls.t, 2), wall_seconds=round(time.time() - wall0, 1),
                       realtime_factor=round(ls.realtime_factor(), 2), actuator_wait_timeouts=ls.wait_timeouts,
                       esp_on_router_loss=sc.esp_on_router_loss, rc=sc.rc, px4_params=sc.px4_params,
                       px4_params_per={str(k): v for k, v in sc.px4_params_per.items()}, events=ev_done,
                       flow_scale_err=[round(d.quad.prm.flow_scale_err, 4) for d in drones],
                       params_check=brains[0].param_report,
                       params_not_applied={str(i): b.param_report["not_applied"] for i, b in enumerate(brains)
                                           if b.param_report and b.param_report["not_applied"]})
        summary["outcome"] = outcomes(rec, ev_done, n, t_hover)
        with open(os.path.join(out_dir, "summary.json"), "w") as f:
            json.dump(summary, f, indent=1)
        return (summary, rec) if return_recorder else summary
    finally:
        for d in drones:
            d.proc.stop()
            d.link.close()
            d.esp.close()
        for p in procs:
            if p.alive():
                p.stop()
        if not keep_ulog:
            for p in procs:
                for u in p.ulogs():
                    os.remove(u)


def _apply(e: Event, i, d: Drone, b: EspBrain, t, flow_until, rec):
    a = e.action
    if a == "goto":
        rel = e.args.get("rel", (0, 0))
        c, s = math.cos(d.start[2]), math.sin(d.start[2])
        b.target = d.start[:2] + np.array([c * rel[1] + s * rel[0], s * rel[1] - c * rel[0]])
        rec.event(t, i, "cmd", f"goto {rel[1]:.2f} m forward")
    elif a == "router_off":
        b.laptop_link = False
        b.t_link_lost = t
        rec.event(t, i, "cmd", f"router off (ESP: {b.sc.esp_on_router_loss})")
    elif a == "esp_freeze":
        b.alive = False
        rec.event(t, i, "cmd", "ESP frozen")
    elif a == "flow_loss":
        d.quad.flow_ok = False
        flow_until[i] = t + float(e.args.get("dur", 3.0))
        rec.event(t, i, "cmd", f"optical flow lost for {e.args.get('dur', 3.0)} s")
    elif a == "kill":
        d.rc[6] = 2000
        rec.event(t, i, "cmd", "RC kill switch on")
    elif a == "rc_loss":
        d.rc[:] = 0
        rec.event(t, i, "cmd", "RC link lost")
    elif a == "land":
        d.esp.set_mode(4, 6)
        rec.event(t, i, "cmd", "land")


def outcomes(rec: Recorder, ev_done, n, t_hover):
    """Per drone: what happened after the scenario's failure event (or the step, if none)."""
    rows = rec.rows
    trig = [e for e in ev_done if e["action"] != "goto"]
    t_ev = {}
    for e in trig:
        for i in e["drones"]:
            t_ev.setdefault(i, (e["t"], e["action"]))
    out = []
    for i in range(n):
        R = [r for r in rows if r["drone"] == i]
        if not R:
            continue
        t0, act = t_ev.get(i, (None, None))
        o = dict(drone=i, trigger=act, t_trigger=t0)
        if t0 is not None:
            after = [r for r in R if r["t"] >= t0]
            if after:
                r0 = after[0]
                stop = next((r for r in after if r["thrust"] < 0.02 or not r["armed"]), None)
                ground = next((r for r in after if r["h"] < 0.02), None)
                o["motors_off_after_s"] = None if stop is None else round(stop["t"] - t0, 2)
                o["on_floor_after_s"] = None if ground is None else round(ground["t"] - t0, 2)
                end = ground or after[-1]
                o["drift_m"] = round(math.hypot(end["x"] - r0["x"], end["y"] - r0["y"]), 3)
                o["max_tilt_deg"] = round(max(r["tilt_deg"] for r in after), 1)
                o["modes"] = _uniq([r["mode"] for r in after])
                o["final"] = dict(armed=after[-1]["armed"], mode=after[-1]["mode"], h=after[-1]["h"])
                o["px4_msgs"] = [e["text"] for e in rec.events if e["drone"] == i and e["kind"] == "px4" and e["t"] >= t0 - 0.01][:8]
                vz = [r["vz"] for r in after]
                o["min_vz"] = round(min(vz), 2)
        # step response (from the goto)
        go = next((e for e in ev_done if e["action"] == "goto" and i in e["drones"]), None)
        if go is not None:
            o["step"] = step_metrics([r for r in R if r["t"] >= go["t"]], t_trigger=t0)
        out.append(o)
    return out


def _uniq(seq):
    out = []
    for s in seq:
        if not out or out[-1] != s:
            out.append(s)
    return out


def step_metrics(R, t_trigger=None, dist=None):
    if t_trigger is not None:
        R = [r for r in R if r["t"] < t_trigger]
    if len(R) < 5:
        return {}
    t0 = R[0]["t"]
    p0 = np.array([R[0]["x"], R[0]["y"]])
    P = np.array([[r["x"], r["y"]] for r in R])
    E = np.array([[r["est_x"], r["est_y"]] for r in R])
    end_est = E[-1]
    disp = P - p0
    total = np.linalg.norm(end_est - np.array([R[0]["est_x"], R[0]["est_y"]])) if dist is None else dist
    if total < 0.05:
        return {}
    u = (end_est - np.array([R[0]["est_x"], R[0]["est_y"]])) / max(total, 1e-9)
    prog = disp @ u
    est_prog = (E - E[0]) @ u
    t = np.array([r["t"] for r in R]) - t0
    i90 = np.nonzero(est_prog >= 0.9 * total)[0]
    return dict(move_m=round(float(total), 3),
                t90_s=None if not len(i90) else round(float(t[i90[0]]), 2),
                overshoot_cm=round(100 * float(max(0.0, est_prog.max() - total)), 1),
                true_end_progress_m=round(float(prog[-1]), 3),
                true_vs_est_cm=round(100 * float(prog[-1] - est_prog[-1]), 1),
                peak_speed=round(float(np.max(np.hypot(np.diff(P[:, 0]), np.diff(P[:, 1])) / np.maximum(np.diff(t), 1e-9))), 2))
