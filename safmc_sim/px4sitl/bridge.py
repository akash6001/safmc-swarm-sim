"""Run real PX4 (SITL) on the sim's physics and sensors, in lockstep, one PX4 process per drone.

    sim (this file)                          PX4 instance i (bin/px4 -i i)
    -------------------------------------    -----------------------------------------
    TCP server :4560+i   <--- connects ---   simulator_mavlink
      HIL_SENSOR (IMU 250 Hz, baro 50 Hz) -->   sets PX4's clock (lockstep), sensors
      HIL_OPTICAL_FLOW, DISTANCE_SENSOR   -->   EKF2 flow + ToF range
      RC_CHANNELS (optional)              -->   manual_control (RC present / kill switch)
      <-- HIL_ACTUATOR_CONTROLS              motor commands 0..1
    UDP :14540+i  <-> PX4 onboard link :14580+i
      "ESP32": HEARTBEAT, SET_POSITION_TARGET_LOCAL_NED (offboard), COMMAND_LONG
      "laptop GCS": HEARTBEAT (MAV_TYPE_GCS), bridged through the ESP like QGC is on the drones

PX4's clock only moves when HIL_SENSOR arrives, so a run goes as fast as PX4 and Python can step,
and PX4's timeouts (offboard loss, data-link loss, flow loss) are counted in simulated time.
"""
from __future__ import annotations

import math
import os
import re
import select
import shutil
import signal
import socket
import struct
import subprocess
import time

import numpy as np

os.environ.setdefault("MAVLINK20", "1")
from pymavlink.dialects.v20 import common as mav  # noqa: E402

from .quad import Quad  # noqa: E402

PX4_MAIN = {1: "MANUAL", 2: "ALTCTL", 3: "POSCTL", 4: "AUTO", 5: "ACRO", 6: "OFFBOARD", 7: "STAB", 8: "RATTITUDE", 9: "SIMPLE", 10: "TERMINATION"}
PX4_AUTO = {1: "READY", 2: "TAKEOFF", 3: "LOITER", 4: "MISSION", 5: "RTL", 6: "LAND", 8: "FOLLOW", 9: "PRECLAND"}
FORCE_MAGIC = 21196.0

ACCEL, GYRO, BARO = 0b111, 0b111000, 0b1101000000000


def mode_name(custom_mode: int) -> str:
    main = (custom_mode >> 16) & 0xFF
    sub = (custom_mode >> 24) & 0xFF
    name = PX4_MAIN.get(main, f"main{main}")
    if main == 4:
        name += "_" + PX4_AUTO.get(sub, f"sub{sub}")
    return name


class _Mav:
    """A pymavlink encoder/decoder over a raw socket."""

    def __init__(self, sysid, compid):
        self.m = mav.MAVLink(None, srcSystem=sysid, srcComponent=compid)
        self.m.robust_parsing = True

    def pack(self, msg) -> bytes:
        return msg.pack(self.m)

    def parse(self, data: bytes):
        try:
            return self.m.parse_buffer(data) or []
        except mav.MAVError:
            return []


class SimLink:
    """TCP server that PX4's simulator_mavlink connects to (one per drone)."""

    def __init__(self, inst: int, host="127.0.0.1"):
        self.port = 4560 + inst
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind((host, self.port))
        self.srv.listen(1)
        self.srv.setblocking(False)
        self.conn = None
        self.mav = _Mav(1, 51)
        self.act = None          # last motor command
        self.act_armed = False
        self.n_act = 0           # actuator messages since last step

    def try_accept(self):
        if self.conn is None:
            try:
                c, _ = self.srv.accept()
            except BlockingIOError:
                return False
            c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            c.setblocking(False)
            self.conn = c
        return True

    def send(self, msg):
        if self.conn is not None:
            data = self.mav.pack(msg)
            try:
                self.conn.sendall(data) if self.conn.gettimeout() else self._send_all(data)
            except (BrokenPipeError, ConnectionResetError):
                self.conn = None

    def _send_all(self, data):
        view = memoryview(data)
        while view:
            try:
                n = self.conn.send(view)
                view = view[n:]
            except BlockingIOError:
                select.select([], [self.conn], [], 0.05)

    def poll(self):
        if self.conn is None:
            return
        while True:
            try:
                data = self.conn.recv(65536)
            except BlockingIOError:
                return
            except ConnectionResetError:
                self.conn = None
                return
            if not data:
                self.conn = None
                return
            for m in self.mav.parse(data):
                if m.get_type() == "HIL_ACTUATOR_CONTROLS":
                    self.act = np.array(m.controls[:8], float)
                    self.act_armed = bool(m.mode & 128)
                    self.n_act += 1

    def close(self):
        for s in (self.conn, self.srv):
            try:
                s and s.close()
            except OSError:
                pass


class EspLink:
    """The drone's ESP32 as PX4 sees it on the onboard MAVLink link (UDP 14540+i <-> 14580+i).

    It also forwards the laptop's GCS heartbeat, as the ESP bridges QGroundControl on the drones.
    """

    def __init__(self, inst: int, target_sys: int):
        self.inst = inst
        self.tsys = target_sys
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("127.0.0.1", 14540 + inst))
        self.sock.setblocking(False)
        self.dest = ("127.0.0.1", 14580 + inst)
        self.esp = _Mav(target_sys, 191)       # MAV_COMP_ID_ONBOARD_COMPUTER
        self.gcs = _Mav(255, 190)              # the laptop (QGC / swarm GCS)
        # PX4 state as reported
        self.mode = 0
        self.armed = False
        self.heard = False
        self.local = None       # (x, y, z, vx, vy, vz) NED, EKF
        self.local_t = -1.0
        self.landed_state = 0
        self.battery_pct = -1
        self.acks = []          # (cmd, result)
        self.texts = []         # (t, severity, text)
        self.params = {}        # name -> value, from PARAM_VALUE
        self.param_count = -1
        self.t = 0.0

    def _tx(self, link, msg):
        try:
            self.sock.sendto(link.pack(msg), self.dest)
        except OSError:
            pass

    def heartbeat_esp(self):
        self._tx(self.esp, mav.MAVLink_heartbeat_message(mav.MAV_TYPE_ONBOARD_CONTROLLER, mav.MAV_AUTOPILOT_INVALID, 0, 0, mav.MAV_STATE_ACTIVE, 3))

    def heartbeat_gcs(self):
        self._tx(self.gcs, mav.MAVLink_heartbeat_message(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, mav.MAV_STATE_ACTIVE, 3))

    def setpoint_pos(self, t_ms, x, y, z, yaw):
        # position + yaw only (ignore velocity, acceleration, yaw rate)
        mask = 0b0000_1011_1111_1000
        self._tx(self.esp, mav.MAVLink_set_position_target_local_ned_message(
            int(t_ms) & 0xFFFFFFFF, self.tsys, 1, mav.MAV_FRAME_LOCAL_NED, mask,
            x, y, z, 0, 0, 0, 0, 0, 0, yaw, 0))

    def command(self, cmd, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0, from_gcs=False):
        link = self.gcs if from_gcs else self.esp
        self._tx(link, mav.MAVLink_command_long_message(self.tsys, 1, cmd, 0, p1, p2, p3, p4, p5, p6, p7))

    def arm(self, force=False):
        self.command(mav.MAV_CMD_COMPONENT_ARM_DISARM, 1, FORCE_MAGIC if force else 0)

    def disarm(self, force=False):
        self.command(mav.MAV_CMD_COMPONENT_ARM_DISARM, 0, FORCE_MAGIC if force else 0)

    def set_mode(self, main, sub=0):
        self.command(mav.MAV_CMD_DO_SET_MODE, 1, main, sub)

    def param_set(self, name, value):
        # PX4 encodes INT32 params bytewise in the float field
        if isinstance(value, int):
            v = struct.unpack("<f", struct.pack("<i", int(value)))[0]
            ty = mav.MAV_PARAM_TYPE_INT32
        else:
            v, ty = float(value), mav.MAV_PARAM_TYPE_REAL32
        self._tx(self.gcs, mav.MAVLink_param_set_message(self.tsys, 1, name.encode(), v, ty))

    def param_request_list(self):
        self._tx(self.gcs, mav.MAVLink_param_request_list_message(self.tsys, 1))

    def poll(self):
        while True:
            try:
                data, _ = self.sock.recvfrom(65536)
            except BlockingIOError:
                return
            except OSError:
                return
            for m in self.esp.parse(data):
                if m.get_srcSystem() != self.tsys:
                    continue
                ty = m.get_type()
                if ty == "HEARTBEAT" and m.get_srcComponent() == 1:
                    self.heard = True
                    self.mode = m.custom_mode
                    self.armed = bool(m.base_mode & 128)
                elif ty == "LOCAL_POSITION_NED":
                    self.local = (m.x, m.y, m.z, m.vx, m.vy, m.vz)
                    self.local_t = self.t
                elif ty == "EXTENDED_SYS_STATE":
                    self.landed_state = m.landed_state
                elif ty == "SYS_STATUS":
                    self.battery_pct = m.battery_remaining
                elif ty == "PARAM_VALUE":
                    name = m.param_id.rstrip("\x00") if isinstance(m.param_id, str) else bytes(m.param_id).decode().rstrip("\x00")
                    if m.param_type == mav.MAV_PARAM_TYPE_INT32:
                        val = struct.unpack("<i", struct.pack("<f", m.param_value))[0]
                    else:
                        val = float(m.param_value)
                    self.params[name] = val
                    self.param_count = m.param_count
                elif ty == "COMMAND_ACK":
                    self.acks.append((m.command, m.result))
                elif ty == "STATUSTEXT":
                    txt = m.text.rstrip("\x00") if isinstance(m.text, str) else bytes(m.text).decode(errors="replace").rstrip("\x00")
                    self.texts.append((round(self.t, 2), m.severity, txt))

    def close(self):
        self.sock.close()


def sitl_redefaulted(build: str) -> set:
    """Params that PX4's SITL start scripts change with `param set-default`.

    A PX4_PARAM_* value equal to the firmware default is not stored as a change, so a later
    set-default in rcS or the airframe silently replaces it (COM_RC_IN_MODE and COM_LOW_BAT_ACT,
    for example). These have to be set again over MAVLink once PX4 is up.
    """
    names = set()
    etc = os.path.join(build, "etc")
    for root, _, files in os.walk(etc):
        for f in files:
            if not (f.startswith(("rcS", "px4-rc", "rc.")) or f.startswith("10016_")):
                continue
            try:
                txt = open(os.path.join(root, f), errors="replace").read()
            except OSError:
                continue
            names.update(re.findall(r"param set-default(?:\s+-s)?\s+([A-Z0-9_]+)", txt))
    return names


def find_px4(px4_dir: str | None = None) -> str | None:
    """Path to the SITL build (…/build/px4_sitl_default), or None."""
    cands = [px4_dir, os.environ.get("PX4_SITL_BUILD"), os.environ.get("PX4_DIR"),
             os.path.expanduser("~/PX4-Autopilot"), "/home/user/px4src/PX4-Autopilot"]
    for c in cands:
        if not c:
            continue
        for b in (c, os.path.join(c, "build", "px4_sitl_default")):
            if os.path.exists(os.path.join(b, "bin", "px4")) and os.path.isdir(os.path.join(b, "etc")):
                return os.path.abspath(b)
    return None


class Px4Process:
    def __init__(self, build: str, inst: int, workdir: str, params_env: dict, speed_factor: float | None = None):
        self.inst = inst
        self.workdir = workdir
        if os.path.exists(workdir):
            shutil.rmtree(workdir)
        os.makedirs(workdir)
        env = dict(os.environ)
        env.update(params_env)
        env["PX4_SIM_MODEL"] = "none_iris"
        env.pop("PX4_SIM_SPEED_FACTOR", None)
        self.out = open(os.path.join(workdir, "px4.log"), "w")
        self.proc = subprocess.Popen([os.path.join(build, "bin", "px4"), "-i", str(inst), "-d", os.path.join(build, "etc")],
                                     cwd=workdir, env=env, stdout=self.out, stderr=subprocess.STDOUT,
                                     stdin=subprocess.DEVNULL, start_new_session=True)

    def alive(self):
        return self.proc.poll() is None

    def stop(self):
        if self.alive():
            try:
                os.killpg(self.proc.pid, signal.SIGINT)
                self.proc.wait(timeout=5)
            except (subprocess.TimeoutExpired, ProcessLookupError):
                try:
                    os.killpg(self.proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
        self.out.close()

    def ulogs(self):
        out = []
        for root, _, files in os.walk(os.path.join(self.workdir, "log")):
            out += [os.path.join(root, f) for f in files if f.endswith(".ulg")]
        return sorted(out)


class Drone:
    """One simulated drone: physics, its PX4 process, the sim and ESP links."""

    def __init__(self, inst, quad: Quad, link: SimLink, esp: EspLink, proc: Px4Process, start_pose):
        self.inst = inst
        self.quad = quad
        self.link = link
        self.esp = esp
        self.proc = proc
        self.start = np.asarray(start_pose, float)   # sim frame (x, y up, yaw CCW): PX4's local origin
        self.rc = np.full(18, 0, dtype=int)

    # sim frame <-> PX4 local NED (origin and heading at the start pose; EKF2 runs without a compass)
    def to_local(self, xy, yaw=None):
        c, s = math.cos(self.start[2]), math.sin(self.start[2])
        d = np.asarray(xy, float) - self.start[:2]
        fwd, left = c * d[0] + s * d[1], -s * d[0] + c * d[1]
        out = (fwd, -left)
        if yaw is None:
            return out
        return out, -(yaw - self.start[2])

    def from_local(self, x, y):
        c, s = math.cos(self.start[2]), math.sin(self.start[2])
        fwd, left = x, -y
        return self.start[:2] + np.array([c * fwd - s * left, s * fwd + c * left])


class Lockstep:
    """Steps every drone's physics and PX4 together at the IMU rate."""

    def __init__(self, drones: list[Drone], dt=0.004, rc=True):
        self.drones = drones
        self.dt = dt
        self.rc = rc
        self.t_us = 1_000_000
        self.k = 0
        self.got_first_act = [False] * len(drones)
        self.wait_timeouts = 0
        self.outputs_stopped = []   # (t, drone) when PX4 stopped sending motor outputs
        self.wall0 = time.time()

    @property
    def t(self):
        return (self.t_us - 1_000_000) / 1e6

    def wait_connect(self, timeout=60.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            ok = all(d.link.try_accept() for d in self.drones)
            if ok:
                return True
            for d in self.drones:
                if not d.proc.alive():
                    raise RuntimeError(f"PX4 instance {d.inst} exited; see {d.proc.workdir}/px4.log")
            time.sleep(0.05)
        raise RuntimeError("PX4 did not connect to the simulator")

    def _send_sensors(self, d: Drone):
        q = d.quad
        tu = self.t_us
        k = self.k
        acc, gyro = q.imu()
        fields = ACCEL | GYRO
        pres, alt = 0.0, 0.0
        if k % 5 == 0:
            pres, alt = q.baro()
            fields |= BARO
        if k % 5 == 0:
            # ToF range and optical flow at 50 Hz, stamped just before the IMU sample that releases them
            r = q.range_m()
            d.link.send(mav.MAVLink_distance_sensor_message(tu // 1000, 1, 400, int(round(r * 100)), mav.MAV_DISTANCE_SENSOR_LASER,
                                                            0, mav.MAV_SENSOR_ROTATION_PITCH_270, 255))
            fx, fy, g, qual = q.flow(5 * self.dt)
            d.link.send(mav.MAVLink_hil_optical_flow_message(tu, 0, int(5 * self.dt * 1e6), fx, fy, g[0], g[1], g[2],
                                                              2000, qual, 0, max(q.height + q.prm.range_offset, 0.01)))
        if self.rc and k % 5 == 0 and d.rc.any():   # all zero = receiver lost: send nothing
            ch = [int(c) if c else 0 for c in d.rc[:18]]
            d.link.send(mav.MAVLink_rc_channels_message(tu // 1000, 8, *ch, 255))
        d.link.send(mav.MAVLink_hil_sensor_message(tu, acc[0], acc[1], acc[2], gyro[0], gyro[1], gyro[2],
                                                   0.0, 0.0, 0.0, pres, 0.0, alt, 25.0, fields, 0))

    def step(self, act_timeout=1.0):
        for d in self.drones:
            d.link.n_act = 0
            self._send_sensors(d)
        # wait for PX4's motor outputs for this step (once PX4 has started sending them)
        t0 = time.time()
        pending = [i for i, d in enumerate(self.drones) if self.got_first_act[i]]
        while True:
            for i, d in enumerate(self.drones):
                d.link.poll()
                if d.link.n_act and not self.got_first_act[i]:
                    self.got_first_act[i] = True
            pending = [i for i in pending if self.drones[i].link.n_act == 0]
            if not pending:
                break
            if time.time() - t0 > act_timeout:
                # PX4 stopped publishing motor outputs (e.g. flight termination): stop waiting for it and treat
                # its motors as off, as the real ESCs would see no PWM. Waiting resumes when outputs come back.
                self.wait_timeouts += 1
                for i in pending:
                    self.got_first_act[i] = False
                    self.drones[i].link.act = None
                    self.outputs_stopped.append((round(self.t, 3), i))
                break
            socks = [self.drones[i].link.conn for i in pending if self.drones[i].link.conn]
            if not socks:
                break
            select.select(socks, [], [], 0.01)
        for d in self.drones:
            d.esp.t = self.t
            d.esp.poll()
            q = d.quad
            q.armed = d.link.act_armed
            u = d.link.act if d.link.act is not None else np.zeros(8)
            q.step(self.dt, u[:len(q.u)])
        self.t_us += int(round(self.dt * 1e6))
        self.k += 1

    def realtime_factor(self):
        return self.t / max(time.time() - self.wall0, 1e-9)
