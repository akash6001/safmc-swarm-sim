"""PX4 parameter overlay for SITL: the team's flight-controller settings on top of PX4's SITL airframe.

The overlay is a QGroundControl-style .params file (``1 1 NAME value type``), so
``safmc_sim.config.read_px4_params`` can read it too. It is applied to each PX4 instance through
``PX4_PARAM_<NAME>`` environment variables, which PX4's SITL start script (``rcS``) sets after its
own defaults and before the airframe's ``param set-default`` lines, so the overlay wins.

``drone6_v1.16.0_flow_only.params`` was taken from drone 6's own flight log (17 Dec, log 127,
PX4 v1.16.0, EKF2_EV_CTRL 0) with ``extract_from_ulog``. Only flight behaviour is kept: control
gains, EKF2 tuning, failsafes, battery thresholds, rotor geometry, RC mapping. Hardware and
calibration (sensor ids, CAL_*, serial ports, PWM/DShot setup, logging) are left at the SITL
defaults, and so are the few params the SITL needs for its own sensor plumbing.
"""
from __future__ import annotations

import os

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_OVERLAY = os.path.join(HERE, "params", "drone6_v1.16.0_flow_only.params")

KEEP_PREFIXES = (
    "MC_", "MPC_", "EKF2_", "COM_", "NAV_", "LNDMC_", "SENS_FLOW_", "CA_ROTOR", "CA_AIRFRAME",
    "THR_MDL_FAC", "IMU_GYRO_CUTOFF", "IMU_DGYRO_CUTOFF", "IMU_ACCEL_CUTOFF", "GF_", "FD_",
    "RC_MAP_", "RC_CHAN_CNT", "MIS_TAKEOFF_ALT", "BAT_LOW_THR", "BAT_CRIT_THR", "BAT_EMERGEN_THR",
    "MAN_", "CBRK_FLIGHTTERM", "SYS_HAS_MAG", "SYS_HAS_GPS", "SYS_HAS_BARO",
) + tuple(f"RC{i}_" for i in range(1, 19))
# Needed by the SITL's own sensor and estimator plumbing, or meaningless without the hardware.
DROP = {
    "EKF2_MULTI_IMU", "EKF2_MULTI_MAG", "SENS_FLOW_ROT",
    "COM_CPU_MAX", "COM_RAM_MAX", "COM_FLIGHT_UUID", "COM_FLTMODE", "LND_FLIGHT_T_HI", "LND_FLIGHT_T_LO",
}
DROP_SUFFIXES = ("_ID",)


def extract_from_ulog(ulg_path: str, out_path: str, header: str = "") -> int:
    """Write the flight-behaviour params of a .ulg log as an overlay file. Needs pyulog."""
    from pyulog import ULog
    u = ULog(ulg_path, [])
    P = u.initial_parameters
    names = sorted(k for k in P if k.startswith(KEEP_PREFIXES) and k not in DROP
                   and not k.endswith(DROP_SUFFIXES))
    with open(out_path, "w") as f:
        f.write(f"# PX4 parameter overlay for SITL, extracted from {os.path.basename(ulg_path)}\n")
        info = u.msg_info_dict
        f.write(f"# ver_sw {info.get('ver_sw', '?')}  release 0x{int(info.get('ver_sw_release', 0)):08X}\n")
        for line in header.splitlines():
            f.write(f"# {line}\n")
        for k in names:
            v = P[k]
            if isinstance(v, int):
                f.write(f"1\t1\t{k}\t{v}\t6\n")
            else:
                f.write(f"1\t1\t{k}\t{v:.9g}\t9\n")
    return len(names)


def read_overlay(path: str = DEFAULT_OVERLAY) -> dict:
    """NAME -> value (int or float) from an overlay / QGC .params file."""
    out = {}
    with open(path) as f:
        for line in f:
            if not line.strip() or line.startswith("#"):
                continue
            parts = line.split()
            if len(parts) < 4:
                continue
            name, val = parts[2], parts[3]
            typ = parts[4] if len(parts) > 4 else "9"
            out[name] = int(float(val)) if typ == "6" else float(val)
    return out


def env_for(params: dict) -> dict:
    """PX4_PARAM_* environment variables for a param dict."""
    env = {}
    for k, v in params.items():
        env[f"PX4_PARAM_{k}"] = str(int(v)) if isinstance(v, int) else repr(float(v))
    return env
