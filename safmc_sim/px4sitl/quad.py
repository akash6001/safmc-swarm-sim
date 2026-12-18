"""6-DOF quadrotor and its sensors, for PX4 SITL.

Frames: world W is NED (x north = the sim's +x, y east, z down), body B is FRD. The sim's own 2-D
world (x, y up, z up) is mapped with x_W = x, y_W = -y, z_W = -z, which keeps a right-handed frame.

The rotor layout and yaw-moment ratio are the drone's own control-allocation params
(CA_ROTORi_PX/PY/KM), scaled by an assumed arm length, so PX4's allocation matches the plant.
Thrust per rotor follows PX4's thrust model: f = f_max (THR_MDL_FAC u^2 + (1 - THR_MDL_FAC) u),
with f_max chosen so that MPC_THR_HOVER hovers the assumed mass.

Sensors mirror what the real drone feeds PX4: IMU (250 Hz, with noise and a gyro bias), barometer
(50 Hz; EKF2 does not use it, PX4 only checks it is there), downward ToF range (DISTANCE_SENSOR),
and an optical-flow sensor (HIL_OPTICAL_FLOW) whose scale error is the sim's odom.scale.
Disturbances use the sim's drag and turbulence settings.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

G = 9.81


@dataclass
class QuadParams:
    mass: float = 0.40               # kg [assume: 30 cm box quad with ESP32 and 8 ToF]
    arm: float = 0.08                # m, |PX|, |PY| scale of the CA_ROTOR layout [assume]
    inertia: tuple = (1.6e-3, 1.6e-3, 3.0e-3)  # kg m^2 [assume]
    thr_hover: float = 0.13          # MPC_THR_HOVER on drone 6
    thr_mdl_fac: float = 0.0         # THR_MDL_FAC on drone 6
    motor_tau: float = 0.02          # s, motor spin-up time constant [assume]
    drag: float = 0.35               # 1/s horizontal linear drag (sim drone.drag)
    drag_z: float = 0.5              # 1/s vertical linear drag [assume]
    ang_drag: float = 3e-4           # N m s, rotational damping [assume]
    turbulence_acc: float = 0.12     # m/s^2 OU std (sim drone.turbulence_acc)
    turbulence_tau: float = 0.5
    rotors: tuple = ((1, 1, 0.05), (-1, -1, 0.05), (1, -1, -0.05), (-1, 1, -0.05))  # (PX, PY, KM)
    yaw_km: float = 0.015            # m, physical prop drag-torque / thrust ratio; sign from CA_ROTORi_KM [assume]
    # sensors
    gyro_noise: float = 0.004        # rad/s per sample
    gyro_bias_sigma_dps: float = 0.012  # sim odom.gyro_bias_sigma_dps (per axis, z matters)
    acc_noise: float = 0.05          # m/s^2 per sample
    baro_noise: float = 0.05         # m
    range_noise: float = 0.005       # m (EKF2_RNG_NOISE on drone 6 is 0.02)
    range_offset: float = 0.03       # m, sensor height above the floor when landed [assume]
    range_min: float = 0.01
    range_max: float = 4.0
    flow_scale_err: float = 0.02     # flow over-read s (sim odom.scale ~ N(2 %, 1 %))
    flow_noise: float = 0.01         # rad/s on the flow rate [assume]
    sens_flow_scale: float = 0.90    # SENS_FLOW_SCALE on the drone; raw flow is divided by it
    flow_min_hagl: float = 0.0       # below this the flow sensor gives quality 0 [assume: always valid]

    @classmethod
    def from_overlay(cls, P: dict, **kw):
        rot = []
        for i in range(int(P.get("CA_ROTOR_COUNT", 4))):
            rot.append((float(P[f"CA_ROTOR{i}_PX"]), float(P[f"CA_ROTOR{i}_PY"]), float(P[f"CA_ROTOR{i}_KM"])))
        q = cls(thr_hover=float(P.get("MPC_THR_HOVER", 0.13)), thr_mdl_fac=float(P.get("THR_MDL_FAC", 0.0)),
                rotors=tuple(rot), sens_flow_scale=float(P.get("SENS_FLOW_SCALE", 0.9)))
        for k, v in kw.items():
            setattr(q, k, v)
        return q


def _qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                     w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                     w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def _rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def yaw_quat(yaw):
    return np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])


@dataclass
class Quad:
    prm: QuadParams
    rng: np.random.Generator
    p: np.ndarray = field(default_factory=lambda: np.zeros(3))   # NED, z = -height
    v: np.ndarray = field(default_factory=lambda: np.zeros(3))
    q: np.ndarray = field(default_factory=lambda: np.array([1.0, 0, 0, 0]))
    w: np.ndarray = field(default_factory=lambda: np.zeros(3))   # body rates FRD
    u: np.ndarray = field(default_factory=lambda: np.zeros(4))   # motor states 0..1
    armed: bool = False
    crashed: str = ""

    def __post_init__(self):
        P = self.prm
        n = len(P.rotors)
        k_lin = P.thr_mdl_fac * P.thr_hover ** 2 + (1 - P.thr_mdl_fac) * P.thr_hover
        self.f_max = P.mass * G / (n * k_lin)
        self.r = np.array([[px * P.arm, py * P.arm, 0.0] for px, py, _ in P.rotors])
        self.km = np.array([math.copysign(P.yaw_km, km) for _, _, km in P.rotors])
        self.u = np.zeros(n)
        self.J = np.array(P.inertia)
        self.turb = np.zeros(3)
        self.gyro_bias = self.rng.normal(0, math.radians(P.gyro_bias_sigma_dps), 3)
        self.acc_body = np.array([0.0, 0.0, -G])   # specific force, FRD
        self.on_ground = True
        self.flow_ok = True
        self.t_touch = 0.0

    # ---------------------------------------------------------------- state
    def place(self, x, y, yaw):
        """Put the drone on the floor at sim coordinates (x, y up, yaw CCW from +x)."""
        self.p = np.array([x, -y, 0.0])
        self.q = yaw_quat(-yaw)
        self.v[:] = 0
        self.w[:] = 0

    @property
    def height(self):
        return -self.p[2]

    @property
    def R(self):
        return _rot(self.q)

    def yaw(self):
        R = self.R
        return math.atan2(R[1, 0], R[0, 0])

    def sim_pose(self):
        """(x, y, yaw) in the sim's frame (y up, yaw CCW)."""
        return np.array([self.p[0], -self.p[1], -self.yaw()])

    def sim_vel(self):
        return np.array([self.v[0], -self.v[1]])

    def tilt_deg(self):
        R = self.R
        return math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2]))))

    # ---------------------------------------------------------------- dynamics
    def step(self, dt, u_cmd):
        P = self.prm
        u_cmd = np.clip(np.asarray(u_cmd[:len(self.u)], float), 0.0, 1.0) if self.armed else np.zeros_like(self.u)
        a = min(1.0, dt / P.motor_tau)
        self.u += (u_cmd - self.u) * a
        f = self.f_max * (P.thr_mdl_fac * self.u ** 2 + (1 - P.thr_mdl_fac) * self.u)
        F_b = np.array([0.0, 0.0, -f.sum()])
        M = np.zeros(3)
        for i in range(len(f)):
            M += np.cross(self.r[i], [0.0, 0.0, -f[i]])
            M[2] += self.km[i] * f[i]
        M -= P.ang_drag * self.w
        R = self.R
        # disturbances (only while clear of the floor)
        if self.height > 0.05:
            self.turb += (-self.turb / P.turbulence_tau) * dt + P.turbulence_acc * math.sqrt(2 * dt / P.turbulence_tau) * self.rng.normal(size=3)
            self.turb[2] *= 0.5
        else:
            self.turb[:] = 0
        drag = np.array([P.drag, P.drag, P.drag_z]) * self.v
        acc = R @ F_b / P.mass + np.array([0, 0, G]) - drag + self.turb
        # floor contact
        if self.p[2] >= 0.0 and acc[2] >= 0.0:
            acc_w = np.zeros(3)
            self.on_ground = True
        else:
            acc_w = acc
            self.on_ground = False
        self.v += acc_w * dt
        self.p += self.v * dt
        if self.p[2] > 0.0:
            if self.v[2] > 2.5 and not self.crashed:
                self.crashed = f"hit the floor at {self.v[2]:.1f} m/s"
            self.p[2] = 0.0
            self.v[:] = 0.0
            self.on_ground = True
        # rotation
        if self.on_ground and f.sum() < P.mass * G * 0.9:
            # resting on the floor: level out, no spin
            self.w[:] = 0
            yaw = self.yaw()
            self.q = yaw_quat(yaw)
        else:
            wd = (M - np.cross(self.w, self.J * self.w)) / self.J
            self.w += wd * dt
            dq = np.concatenate([[1.0], 0.5 * self.w * dt])
            self.q = _qmul(self.q, dq)
            self.q /= np.linalg.norm(self.q)
        # specific force the accelerometer feels (body)
        R = self.R
        self.acc_body = R.T @ (acc_w - np.array([0, 0, G]))

    # ---------------------------------------------------------------- sensors
    def imu(self):
        P = self.prm
        acc = self.acc_body + self.rng.normal(0, P.acc_noise, 3)
        gyro = self.w + self.gyro_bias + self.rng.normal(0, P.gyro_noise, 3)
        return acc, gyro

    def baro(self):
        h = self.height + self.rng.normal(0, self.prm.baro_noise)
        pressure_pa = 101325.0 * (1 - 2.25577e-5 * h) ** 5.25588
        return pressure_pa / 100.0, h

    def hagl_true(self):
        R22 = self.R[2, 2]
        return self.height / max(R22, 0.3)

    def range_m(self):
        P = self.prm
        d = self.hagl_true() + P.range_offset + self.rng.normal(0, P.range_noise)
        return float(min(max(d, P.range_min), P.range_max))

    def flow(self, dt):
        """Integrated flow and gyro over dt for HIL_OPTICAL_FLOW, FRD body axes.

        PX4 (1.16): flow_rate = -raw * SENS_FLOW_SCALE / dt, and EKF2 predicts flow rate
        (vy R22 / hagl, -vx R22 / hagl) with the body rates removed. So the raw integrated flow is
        x: (w_x - v_y R22/h) dt, y: (w_y + v_x R22/h) dt, divided by SENS_FLOW_SCALE, times (1 + s).
        """
        P = self.prm
        R = self.R
        vb = R.T @ self.v
        h = max(self.height + P.range_offset, 0.01)
        R22 = R[2, 2]
        k = (1 + P.flow_scale_err) / P.sens_flow_scale
        fx = (self.w[0] - vb[1] * R22 / h) + self.rng.normal(0, P.flow_noise)
        fy = (self.w[1] + vb[0] * R22 / h) + self.rng.normal(0, P.flow_noise)
        quality = 255 if (self.flow_ok and self.height + P.range_offset >= P.flow_min_hagl) else 0
        if quality == 0:
            fx = fy = 0.0
        gyro = (self.w + self.gyro_bias) * dt
        return k * fx * dt, k * fy * dt, gyro, quality
