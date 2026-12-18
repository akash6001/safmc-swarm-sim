"""Side-by-side write-up of a SITL run and the same script on the sim's own controller."""
from __future__ import annotations

import json
import os


def _fmt(v, unit=""):
    if v is None:
        return "never"
    if isinstance(v, float):
        return f"{v:g}{unit}"
    return f"{v}{unit}"


def battery_view(rows, events, i):
    """Battery scenario: when drone i started down after takeoff, what PX4 said, how it ended."""
    R = [r for r in rows if r["drone"] == i]
    if not R:
        return {}
    t_up = next((r["t"] for r in R if r["h"] > 0.1), None)
    air = [r for r in R if t_up is not None and r["t"] >= t_up]
    peak = max((r["h"] for r in air), default=0)
    t_down = next((r["t"] for r in air if r["mode"] in ("landing", "AUTO_LAND") or (r["h"] < peak - 0.15 and r["t"] > t_up + 5)), None)
    warn = [(e["t"], e["text"]) for e in events if e["drone"] == i and "atter" in e["text"]]
    return dict(airborne_at_s=t_up, descent_starts_after_takeoff_s=None if t_down is None or t_up is None else round(t_down - t_up, 1),
                end=dict(h=R[-1]["h"], armed=R[-1]["armed"], mode=R[-1]["mode"]),
                warnings=[f"{round(t - (t_up or 0), 1)} s: {txt}" for t, txt in warn][:6])


def write_report(out_dir, px4: dict, sim: dict | None, px4_rec=None, sim_rec=None, scenario=None):
    L = [f"# PX4 SITL: {px4['title']}", ""]
    L.append(f"Scenario `{px4['scenario']}`, {px4['n']} drones, seed {px4['seed']}. "
             f"{px4['sim_seconds']} s simulated in {px4['wall_seconds']} s ({px4['realtime_factor']}x real time).")
    if scenario is not None and scenario.what_to_look_at:
        L += ["", f"What to look at: {scenario.what_to_look_at}"]
    pc = px4.get("params_check") or {}
    if pc:
        L += ["", f"PX4 params: {pc.get('overlay')} from the overlay, {len(pc.get('differ', []))} differ in PX4, "
                  f"{len(pc.get('unknown_to_px4', []))} unknown to PX4, {pc.get('reset')} set again after SITL defaults."]
    L += ["", "| drone | trigger | | motors off after | on floor after | drift | modes | PX4 / sim messages |",
          "|---|---|---|---|---|---|---|---|"]
    so = {o["drone"]: o for o in (sim or {}).get("outcome", [])}
    for o in px4["outcome"]:
        rows = [("PX4", o)]
        if o["drone"] in so:
            rows.append(("sim", so[o["drone"]]))
        for who, x in rows:
            msgs = "; ".join(m for m in (x.get("px4_msgs") or []) if "logger" not in m)[:160]
            L.append(f"| {o['drone']} | {x.get('trigger') or '-'} | {who} | {_fmt(x.get('motors_off_after_s'), ' s')} | "
                     f"{_fmt(x.get('on_floor_after_s'), ' s')} | {_fmt(x.get('drift_m'), ' m')} | "
                     f"{' > '.join(x.get('modes') or [])} | {msgs} |")
    st = [(o["drone"], o.get("step"), so.get(o["drone"], {}).get("step")) for o in px4["outcome"] if o.get("step")]
    if st:
        L += ["", "Step move (from the goto, before any failure):", "",
              "| drone | | move | time to 90 % | overshoot | true minus estimate | peak speed |", "|---|---|---|---|---|---|---|"]
        for i, a, b in st:
            for who, x in (("PX4", a), ("sim", b)):
                if x:
                    L.append(f"| {i} | {who} | {x['move_m']} m | {_fmt(x['t90_s'], ' s')} | {x['overshoot_cm']} cm | "
                             f"{x['true_vs_est_cm']} cm | {x['peak_speed']} m/s |")
    if px4_rec is not None and scenario is not None and any("SIM_BAT_DRAIN" in p for p in scenario.px4_params_per.values()):
        L += ["", "Battery (drone 0):", ""]
        L.append(f"- PX4: {json.dumps(battery_view(px4_rec.rows, px4_rec.events, 0))}")
        if sim_rec is not None:
            L.append(f"- sim: {json.dumps(battery_view(sim_rec.rows, sim_rec.events, 0))}")
    L += ["", "Files: `summary.json`, `trace.csv` (20 Hz truth, PX4 estimate, mode, thrust), `events.jsonl`, "
              "`px4_<i>/px4.log` and `px4_<i>/log/**.ulg` (PX4's own flight logs, open in Flight Review or pyulog)."]
    with open(os.path.join(out_dir, "report.md"), "w") as f:
        f.write("\n".join(L) + "\n")
    if sim is not None:
        with open(os.path.join(out_dir, "sim_compare.json"), "w") as f:
            json.dump(sim, f, indent=1)
    return "\n".join(L)
