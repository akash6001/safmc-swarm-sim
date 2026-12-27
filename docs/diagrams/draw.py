"""Draws every block diagram in the README and docs/architecture.md, in a light and a dark version.

    python docs/diagrams/draw.py

Needs only Python. To change a diagram, edit its boxes and arrows below and run this again.
Boxes: name: (column, row, kind, title, code name). Arrows: (from, to, label, shape).
Kinds: t = the truth, d = what one drone believes, y = yours (settings, tools and results).
Arrow shapes: "" straight, "hv" sideways then up or down, "vh" up or down then sideways, "vhv" and "hvh" with
a bend in the middle. "@number" at the end shifts the arrow sideways, so that two arrows do not overlap.
"""
import os
from html import escape

HERE = os.path.dirname(os.path.abspath(__file__))
FONT = "-apple-system,BlinkMacSystemFont,'Segoe UI',Helvetica,Arial,sans-serif"
MONO = "ui-monospace,SFMono-Regular,Menlo,Consolas,monospace"
THEMES = {
    "light": dict(bg="#f6f8fa", card="#ffffff", edge="#d8dee4", ink="#1f2328", soft="#59636e", line="#7d8894",
                  t="#e8590c", d="#2563eb", y="#475569", tp="#fff1e6", dp="#e8f0ff", dp2="#d3e2ff", shadow=".10"),
    "dark": dict(bg="#151b23", card="#212a35", edge="#364250", ink="#f0f3f6", soft="#a3afbb", line="#8391a0",
                 t="#f0732e", d="#4d86f7", y="#64748b", tp="#2c2019", dp="#182542", dp2="#213257", shadow=".35")}
ICON = {  # 24 x 24 line drawings
    "sliders": "M4 7h9M17 7h3M4 17h3M11 17h9M15 4.5v5M9 14.5v5",
    "arena": "M4 4h16v16H4zM4 10h7M14 4v9M14 17v3",
    "sensor": "M12 19v-3M8.5 13a5 5 0 0 1 7 0M5.5 9.5a9.5 9.5 0 0 1 13 0M10.5 19h3",
    "drone": "M9 10h6v4H9zM9 10 6.500 7.500M15 10l2.500-2.500M9 14l-2.500 2.500M15 14l2.500 2.500M3 6h6M15 6h6M3 18h6M15 18h6",
    "radio": "M12 13v7M8 16a5.500 5.500 0 0 1 0-8M16 8a5.500 5.500 0 0 1 0 8M5 19a10 10 0 0 1 0-14M19 5a10 10 0 0 1 0 14M12 12.500v-1",
    "pin": "M12 21s6.500-6 6.500-11a6.500 6.500 0 0 0-13 0c0 5 6.500 11 6.500 11zM12 12.200v-4.400M9.800 10h4.400",
    "map": "M3.500 6.500 9 4l6 2.500L20.500 4v13.500L15 20l-6-2.500L3.500 20zM9 4v13.500M15 6.500V20",
    "route": "M6 18.500h9a3.500 3.500 0 0 0 0-7H9a3.500 3.500 0 0 1 0-7h9M4 18.500h.1M18 4.500l-2-2M18 4.500l-2 2",
    "flag": "M6 21V4M6 5h11l-2.500 4L17 13H6",
    "code": "M8.500 7 3.500 12l5 5M15.500 7l5 5-5 5M13.500 5l-3 14",
    "score": "M7 4h10v5a5 5 0 0 1-10 0zM7 6H4c0 3 1 4.500 3.500 4.500M17 6h3c0 3-1 4.500-3.500 4.500M12 14v3.500M8.500 20h7"}


class Svg:
    def __init__(self, w, h, c, alt):
        self.w, self.h, self.c, self.alt, self.o = w, h, c, alt, []

    def add(self, s):
        self.o.append(s)

    def panel(self, x, y, w, h, fill, r=20):
        self.add(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{r}" fill="{fill}"/>')

    def text(self, x, y, s, size=15, fill="ink", weight=400, anchor="start", mono=False):
        self.add(f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{weight}" fill="{self.c.get(fill, fill)}" '
                 f'text-anchor="{anchor}"{" font-family=" + chr(34) + MONO + chr(34) if mono else ""}>{escape(s)}</text>')

    def card(self, x, y, w, h, kind, title, sub="", icon=None):
        c = self.c
        self.add(f'<rect x="{x}" y="{y + 2}" width="{w}" height="{h}" rx="12" fill="#000" opacity="{c["shadow"]}"/>'
                 f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="12" fill="{c["card"]}" stroke="{c["edge"]}"/>')
        lines = title.split("\n")
        if icon:
            s = 44
            iy = y + (h - s) / 2
            self.add(f'<rect x="{x + 14}" y="{iy}" width="{s}" height="{s}" rx="11" fill="{c[kind]}"/>'
                     f'<path d="{ICON[icon]}" transform="translate({x + 14 + 8},{iy + 8}) scale(1.167)" fill="none" stroke="#fff" '
                     'stroke-width="1.800" stroke-linecap="round" stroke-linejoin="round"/>')
            tx = x + 14 + s + 13
        else:
            self.add(f'<circle cx="{x + 20}" cy="{y + 23}" r="6" fill="{c[kind]}"/>')
            tx = x + 36
        size, lh = (18, 22) if icon else (15.5, 19)
        if icon:
            ty = y + h / 2 - ((len(lines) - 1) * lh + (18 if sub else 0)) / 2 + 6
        else:
            ty = y + 28.500
        for i, l in enumerate(lines):
            self.text(tx, ty + i * lh, l, size, weight=650)
        if sub:
            self.text(tx, ty + (len(lines) - 1) * lh + (20 if icon else 19), sub, 12.500, "soft", mono=True)

    def arrow(self, pts, label="", both=False, colour="line", at=None, width=2.200):
        c = self.c
        col = c.get(colour, colour)
        r, d = 12, f"M{pts[0][0]} {pts[0][1]}"
        for a, b, e in zip(pts, pts[1:], pts[2:]):
            def toward(p, q, k):
                n = ((q[0] - p[0]) ** 2 + (q[1] - p[1]) ** 2) ** .5 or 1
                k = min(k, n / 2)
                return p[0] + (q[0] - p[0]) / n * k, p[1] + (q[1] - p[1]) / n * k
            p, q = toward(b, a, r), toward(b, e, r)
            d += f"L{p[0]:.1f} {p[1]:.1f}Q{b[0]} {b[1]} {q[0]:.1f} {q[1]:.1f}"
        d += f"L{pts[-1][0]} {pts[-1][1]}"
        self.add(f'<path d="{d}" fill="none" stroke="{col}" stroke-width="{width}" stroke-linecap="round"/>')
        self.head(pts[-2], pts[-1], col)
        if both:
            self.head(pts[1], pts[0], col)
        if label:
            if at is None:
                segs = sorted(zip(pts, pts[1:]), key=lambda s: -abs(s[0][0] - s[1][0]) - abs(s[0][1] - s[1][1]))
                a, b = segs[0]
                at = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
            self.labels.append((at, label))

    labels: list

    def head(self, a, b, col):
        dx, dy = b[0] - a[0], b[1] - a[1]
        n = (dx * dx + dy * dy) ** .5 or 1
        dx, dy = dx / n, dy / n
        self.add(f'<path d="M{b[0] - dx * 8 - dy * 5.500:.1f} {b[1] - dy * 8 + dx * 5.500:.1f}L{b[0]} {b[1]}L{b[0] - dx * 8 + dy * 5.500:.1f} '
                 f'{b[1] - dy * 8 - dx * 5.500:.1f}" fill="none" stroke="{col}" stroke-width="2.400" stroke-linecap="round" stroke-linejoin="round"/>')

    def flush_labels(self):
        for (x, y), s in self.labels:
            ls = s.split("\n")
            w = max(map(len, ls)) * 6.900 + 18
            h = 16 * len(ls) + 8
            self.add(f'<rect x="{x - w / 2:.1f}" y="{y - h / 2:.1f}" width="{w:.1f}" height="{h}" rx="{min(12, h / 2)}" '
                     f'fill="{self.c["card"]}" stroke="{self.c["edge"]}"/>')
            for i, l in enumerate(ls):
                self.text(x, y + 4.500 + (i - (len(ls) - 1) / 2) * 16, l, 13, "ink", anchor="middle")

    def save(self, name, theme):
        self.flush_labels()
        s = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {self.w} {self.h}" width="{self.w}" height="{self.h}" '
             f'role="img" aria-label="{escape(self.alt)}" font-family="{FONT}">\n' + "\n".join(self.o) + "\n</svg>\n")
        with open(os.path.join(HERE, f"{name}-{theme}.svg"), "w") as f:
            f.write(s)


def new(w, h, c, alt):
    s = Svg(w, h, c, alt)
    s.labels = []
    s.panel(0, 0, w, h, c["bg"], 18)
    return s


# ---------------------------------------------------------------- the overview
def overview(theme):
    c = THEMES[theme]
    s = new(1070, 800, c, "The simulated world, what each drone does with its readings, and the score")
    W, H, L, A, B = 268, 84, 60, 480, 750
    y1, y2, y3, y4 = 102, 306, 418, 536
    s.panel(24, 24, 332, 620, c["tp"])
    s.panel(472, 212, 576, 420, c["dp"])
    s.panel(464, 220, 576, 420, c["dp2"])
    s.panel(456, 228, 576, 416, c["dp"])
    s.text(L, 60, "The simulated world", 19, "t", 700)
    s.text(L, 82, "what is really true", 14, "soft")
    s.text(A, 264, "Inside every drone", 19, "d", 700)
    s.text(A, 286, "only what it can sense, hear and work out", 14, "soft")
    s.arrow([(A, y1 + 42), (L + W, y1 + 42)])
    s.arrow([(L + 134, y1 + H), (L + 134, y2)], "walls and markers")
    s.arrow([(L + 134, y3), (L + 134, y2 + H)])
    s.arrow([(L + W, y2 + 42), (A, y2 + 42)], "readings")
    s.arrow([(A + 246, y2 + 42), (B, y2 + 42)])
    s.arrow([(B + 129, y2 + H), (B + 129, y3)])
    s.arrow([(B, y3 + 42), (A + 246, y3 + 42)])
    s.arrow([(A, y3 + 42), (L + W, y3 + 42)], "where to fly")
    s.arrow([(L + W, y4 + 42), (A + 70, y4 + 42), (A + 70, y3 + H)], "messages", both=True, at=((L + W + A) / 2, y4 + 42))
    s.arrow([(B, y4 + 42), (A + 180, y4 + 42), (A + 180, y3 + H)])
    s.arrow([(L, y3 + 42), (40, y3 + 42), (40, 712), (L, 712)])
    s.card(A, y1, 246, H, "y", "Settings, seed", "configs/", "sliders")
    s.text(B, y1 + 38, "You choose the settings.", 16, "ink", 600)
    s.text(B, y1 + 61, "The seed decides the field.", 16, "soft")
    s.card(L, y1, W, H, "t", "Arena", "arena.py", "arena")
    s.card(L, y2, W, H, "t", "Sensors", "sensors.py", "sensor")
    s.card(L, y3, W, H, "t", "Drones and PX4", "dynamics.py", "drone")
    s.card(L, y4, W, H, "t", "Radio", "radio.py", "radio")
    s.card(A, y2, 246, H, "d", "Where am I?", "loc/", "pin")
    s.card(B, y2, 258, H, "d", "Map", "mapping.py", "map")
    s.card(B, y3, 258, H, "d", "Route", "planning.py", "route")
    s.card(A, y3, 246, H, "d", "What next?", "agent.py", "flag")
    s.card(B, y4, 258, H, "y", "Your strategy", "strategies/", "code")
    s.card(L, 670, W, H, "y", "Score and replay", "scoring.py", "score")
    s.text(A, 706, "Scored by where drones really landed,", 16, "ink", 600)
    s.text(A, 729, "not by where they think they landed.", 16, "soft")
    s.save("overview", theme)


def overview_phone(theme):
    c = THEMES[theme]
    s = new(400, 1160, c, "The simulated world, what each drone does with its readings, and the score")
    s.panel(16, 124, 368, 440, c["tp"])
    s.panel(16, 604, 368, 440, c["dp"])
    s.text(36, 156, "The simulated world", 19, "t", 700)
    s.text(36, 636, "Inside every drone", 19, "d", 700)
    X, W, H = 36, 284, 78
    ys = [176, 272, 368, 464]
    yd = [656, 752, 848, 944]
    m, r = X + W / 2, X + W
    s.arrow([(r - 40, 98), (r - 40, ys[0])])
    s.arrow([(m, ys[0] + H), (m, ys[1])])
    s.arrow([(m, ys[2]), (m, ys[1] + H)])
    s.arrow([(X, ys[1] + 39), (26, ys[1] + 39), (26, yd[0] + 39), (X, yd[0] + 39)])
    for a, b in zip(yd, yd[1:]):
        s.arrow([(m, a + H), (m, b)])
    s.arrow([(r, yd[3] + 26), (356, yd[3] + 26), (356, ys[2] + 52), (r, ys[2] + 52)])
    s.arrow([(r, yd[3] + 54), (338, yd[3] + 54), (338, ys[3] + 39), (r, ys[3] + 39)], both=True)
    s.arrow([(r, ys[2] + 26), (374, ys[2] + 26), (374, 1101), (r, 1101)])
    s.card(X, 20, W, H, "y", "Settings and seed", "configs/", "sliders")
    for y, a in zip(ys, [("Arena", "arena.py", "arena"), ("Sensors", "sensors.py", "sensor"),
                         ("Drones and PX4", "dynamics.py", "drone"), ("Radio", "radio.py", "radio")]):
        s.card(X, y, W, H, "t", *a)
    for y, a in zip(yd, [("Where am I?", "loc/", "pin"), ("Map", "mapping.py", "map"), ("Route", "planning.py", "route"),
                         ("What next?", "agent.py, strategies/", "flag")]):
        s.card(X, y, W, H, "d", *a)
    s.card(X, 1062, W, H, "y", "Score and replay", "scoring.py", "score")
    s.save("overview-phone", theme)


# ---------------------------------------------------------------- the detailed ones, on a grid
CW, CH, GX, GY, M = 222, 86, 84, 54, 28


def grid(name, alt, boxes, arrows, theme):
    c = THEMES[theme]
    cols = max(b[0] for b in boxes.values()) + 1
    rows = max(b[1] for b in boxes.values()) + 1
    s = new(int(2 * M + cols * CW + (cols - 1) * GX), int(2 * M + rows * CH + (rows - 1) * GY), c, alt)
    pos = {k: (M + b[0] * (CW + GX), M + b[1] * (CH + GY)) for k, b in boxes.items()}
    for a, b, label, shape in arrows:
        shape, _, off = shape.partition("@")
        both = shape.endswith("=")
        shape = shape.rstrip("=")
        off, _, end = (off or "0").partition(",")      # "@20" shifts both ends, "@20,-40" each end on its own
        off, end = float(off), float(end or off)
        (x1, y1), (x2, y2) = pos[a], pos[b]
        ax, ay, bx, by = x1 + CW / 2, y1 + CH / 2, x2 + CW / 2, y2 + CH / 2
        right, down = bx > ax, by > ay
        ex = (x1 + CW if right else x1), (x2 if right else x2 + CW)
        ey = (y1 + CH if down else y1), (y2 if down else y2 + CH)
        if shape == "":
            p = [(ex[0], ay + off), (ex[1], by + off)] if abs(ay - by) < 1 else [(ax + off, ey[0]), (bx + off, ey[1])]
        elif shape == "hv":
            p = [(ex[0], ay), (bx + off, ay), (bx + off, ey[1])]
        elif shape == "vh":
            p = [(ax + off, ey[0]), (ax + off, by), (ex[1], by)]
        elif shape == "vhv":
            my = (ey[0] + ey[1]) / 2
            p = [(ax + off, ey[0]), (ax + off, my), (bx + end, my), (bx + end, ey[1])]
        elif shape == "hvh":
            mx = (ex[0] + ex[1]) / 2 + off
            p = [(ex[0], ay), (mx, ay), (mx, by), (ex[1], by)]
        elif shape == "left":      # out of the left side and back in on the left side
            mx = min(x1, x2) - 14 + off
            p = [(x1, ay), (mx, ay), (mx, by), (x2, by)]
        elif shape == "right":
            mx = max(x1, x2) + CW + 14 + off
            p = [(x1 + CW, ay), (mx, ay), (mx, by), (x2 + CW, by)]
        s.arrow(p, label, both)
    for k, (_, _, kind, title, sub) in boxes.items():
        s.card(*pos[k], CW, CH, kind, title, sub)
    s.save(name, theme)


GRID = {}


def diagram(name, alt, boxes, arrows):
    GRID[name] = (alt, boxes, arrows)


diagram("time-step", "The eight steps of one simulator tick", {
    "a": (0, 0, "t", "1. Take-offs", "command_takeoff"),
    "b": (1, 0, "t", "2. Physics and PX4\n30 Hz", "Swarm.step"),
    "c": (2, 0, "t", "3. Distance scan\n15 Hz", "ToFRing.scan"),
    "d": (2, 1, "t", "4. Camera\n5 Hz", "Camera.detect"),
    "e": (1, 1, "t", "5. Radio\n20 Hz", "PacketNetwork.step"),
    "f": (0, 1, "d", "6. Decisions\n5 Hz", "_decide_job"),
    "g": (0, 2, "d", "7. Run each drone's\nqueued jobs, 30 Hz", "ComputeSystem.advance"),
    "h": (1, 2, "y", "8. Record, then start\nthe next step", "Simulation.run")},
    [("a", "b", "", ""), ("b", "c", "", ""), ("c", "d", "", ""), ("d", "e", "", ""), ("e", "f", "", ""), ("f", "g", "", ""), ("g", "h", "", "")])

diagram("arena", "How a field is made and how a mission is scored", {
    "cfg": (0, 0, "y", "Settings and seed", "config.py"),
    "gen": (1, 0, "t", "Make a field, retry if\nit breaks a rule", "generate"),
    "prior": (2, 0, "d", "The booklet's layout,\nwhat drones start with", "prior_walls"),
    "tgt": (1, 1, "t", "Place victims, fires\nand terminals", "_place_targets"),
    "real": (1, 2, "t", "The real field", "Arena"),
    "final": (0, 3, "t", "Where drones\nreally landed", "Swarm.p, phase"),
    "cover": (1, 3, "y", "Within 1 m, with\nnothing in between?", "covering"),
    "out": (2, 3, "y", "Fires, comms bonus,\nreporting: points", "score")},
    [("cfg", "gen", "", ""), ("gen", "prior", "", ""), ("gen", "tgt", "", ""), ("tgt", "real", "", ""), ("real", "cover", "", ""),
     ("final", "cover", "", ""), ("cover", "out", "", "")])

diagram("physics", "How a drone moves, and how PX4 steers by its own estimate", {
    "sp": (0, 0, "d", "Where to fly", "set_setpoint_L"),
    "px": (1, 0, "t", "PX4 position and\nspeed control", "_control_and_integrate"),
    "move": (2, 0, "t", "True motion: lag,\ndrag, turbulence", "_control_and_integrate"),
    "flow": (1, 1, "t", "PX4's own estimate,\nfrom optical flow", "_odometry"),
    "loc": (0, 1, "d", "Where am I?", "loc/"),
    "hit": (2, 1, "t", "Hit a wall, the net\nor a drone?", "_collisions"),
    "bat": (2, 2, "t", "Battery use", "_battery")},
    [("sp", "px", "", ""), ("px", "move", "tilt", ""), ("move", "flow", "speed", "vhv@-50,60"), ("flow", "px", "estimate", "@-50"),
     ("flow", "loc", "", ""), ("move", "hit", "", "@50"), ("move", "bat", "", "right")])

diagram("sensors", "How readings are made and what they are used for", {
    "pose": (0, 0, "t", "True position\nand tilt", "Swarm.p, lean"),
    "world": (1, 0, "t", "Real walls, markers,\nother drones", "arena.py"),
    "ray": (0, 1, "t", "Send out 64 columns\nof 4 beams", "ToFRing.scan"),
    "cam": (1, 1, "t", "Marker in view, large\nand sharp enough?", "Camera.detect"),
    "noise": (0, 2, "t", "Add misses, noise and\nwild readings", "ToFRing.scan"),
    "tag": (1, 2, "d", "Seen twice in 2 s:\na marker is found", "Agent.on_tag"),
    "med": (0, 3, "d", "Middle value: where\nam I? 15 Hz", "_tof_jobs"),
    "col": (1, 3, "d", "Rows that agree:\nthe map, 5 Hz", "firmware_columns"),
    "min": (2, 3, "d", "Nearest value: keep\nclear, 15 Hz", "_tof_jobs")},
    [("pose", "ray", "", ""), ("world", "cam", "", ""), ("pose", "cam", "", "vhv@40"), ("world", "ray", "", "vhv@-40"), ("ray", "noise", "", ""), ("cam", "tag", "5 Hz", ""),
     ("noise", "med", "", ""), ("noise", "col", "", "vhv"), ("noise", "min", "", "vhv")])

diagram("localisation", "How a drone works out where it is", {
    "odo": (0, 0, "t", "PX4 odometry\n15 Hz", "_odometry"),
    "scan": (1, 0, "t", "Distances\n15 Hz", "ToFRing.scan"),
    "amcl": (0, 1, "d", "AMCL: match the scan\nto the booklet's map", "loc/mcl.py"),
    "slam": (1, 1, "d", "NanoSLAM: build a\nmap while flying", "loc/nanoslam.py"),
    "pick": (0, 2, "d", "Pick one by the area\nthe drone thinks it's in", "Hybrid._pick"),
    "pub": (1, 2, "d", "Hold the correction\nuntil the next one", "Published"),
    "est": (2, 2, "d", "Estimated position", "Agent.est")},
    [("odo", "amcl", "", ""), ("scan", "slam", "", ""), ("odo", "slam", "", "vhv@40"), ("scan", "amcl", "", "vhv@-40"),
     ("amcl", "pick", "known area", ""), ("slam", "pick", "unknown area", "vhv@50"), ("pick", "pub", "", ""), ("pub", "est", "", "")])

diagram("mapping", "How a drone builds its map and shares it", {
    "col": (0, 0, "t", "Distance columns\n5 Hz", "firmware_columns"),
    "est": (0, 1, "d", "Estimated position", "Agent.est"),
    "fine": (1, 0, "d", "Own fine map\n0.1 m cells", "OccGrid.update"),
    "foot": (1, 1, "d", "Floor the camera\nhas covered, 5 Hz", "mark_searched"),
    "team": (2, 0, "d", "Team map: free, wall\nor unknown, 0.2 m", "Knowledge"),
    "plan": (3, 0, "d", "Route and search", "planning.py"),
    "out": (2, 1, "d", "Cells that changed,\nonce a second", "export_delta"),
    "in": (3, 1, "d", "Teammates' cells,\nby majority", "merge_delta"),
    "radio": (2, 2, "t", "Radio", "radio.py")},
    [("col", "fine", "", ""), ("est", "fine", "", "hvh"), ("est", "foot", "", ""), ("fine", "team", "1 Hz", ""), ("foot", "team", "", "hvh@30"),
     ("team", "plan", "", ""), ("team", "out", "", ""), ("out", "radio", "", ""), ("radio", "in", "", "hv"), ("in", "team", "", "vhv@-60")])

diagram("planning", "From a goal to the point PX4 is told to fly to", {
    "goal": (0, 0, "d", "Goal", "Agent._fly_to"),
    "cost": (1, 0, "d", "Stay clear of walls,\navoid unknown cells", "cost_map"),
    "dij": (2, 0, "d", "Shortest routes\nto everywhere", "distances"),
    "path": (2, 1, "d", "Route to the goal,\nstraightened", "path_to"),
    "tight": (1, 1, "d", "No route? Allow a\ntighter squeeze", "relaxed_cost"),
    "fail": (0, 1, "d", "Still none: give up", "fly_to is False"),
    "carrot": (2, 2, "d", "Aim a little way\nalong the route", "carrot_on_path"),
    "door": (1, 2, "d", "Give way at\nthe doorway", "_doorway"),
    "react": (0, 2, "d", "Slow, stop or back off\nfrom close readings", "reactive"),
    "sep": (0, 3, "d", "Keep away\nfrom teammates", "inter_drone"),
    "sp": (1, 3, "t", "Where to fly,\nto PX4", "set_setpoint_L")},
    [("goal", "cost", "", ""), ("cost", "dij", "", ""), ("dij", "path", "", ""), ("path", "tight", "", ""), ("tight", "fail", "", ""),
     ("path", "carrot", "found", ""), ("tight", "carrot", "found", "vhv@0,-60"), ("carrot", "door", "", ""), ("door", "react", "", ""), ("react", "sep", "", ""), ("sep", "sp", "", "")])

diagram("mission", "What a drone decides, five times a second", {
    "t": (0, 0, "d", "Update position,\nsend beacon and map", "Agent.decide"),
    "b": (0, 1, "d", "Battery or time\nnearly gone?", "_battery_or_deadline"),
    "b1": (1, 1, "d", "Leave any report box,\nthen land", "_battery_or_deadline"),
    "r": (0, 2, "d", "A reporter, and\ntime to report?", "_do_report"),
    "r1": (1, 2, "d", "Land in the box\nfor the count", "_do_report"),
    "s": (0, 3, "d", "Does the strategy\ntake over?", "on_decide"),
    "s1": (1, 3, "y", "Your strategy\nflies the drone", "strategies/"),
    "a": (0, 4, "d", "At the task's\nlanding spot?", "_approach"),
    "a1": (1, 4, "d", "Land there", "_approach"),
    "k": (0, 5, "d", "Bid for the best task.\nWon one?", "_allocate"),
    "k1": (1, 5, "d", "Fly to its\nlanding spot", "_fly_to"),
    "f": (0, 6, "d", "Search", "Strategy.search")},
    [("t", "b", "", "")] + [(a, b, "no", "") for a, b in zip("brsak", "rsakf")] + [(a, a + "1", "yes", "") for a in "brsak"])

diagram("strategies", "How a strategy plugs in", {
    "file": (0, 0, "y", "Your strategy", "strategies/NAME/"),
    "load": (1, 0, "y", "Load it", "make_strategy"),
    "world": (2, 0, "d", "World: the booklet's\nlayout, before take-off", "setup, assign_roles"),
    "ag": (0, 1, "d", "Agent: its position,\nmap and targets", "agent.py"),
    "hook": (1, 1, "y", "Your functions:\nsearch, may_land", "strategy.py"),
    "api": (1, 2, "d", "DroneAPI: all that a\ndrone knows and does", "strategy_api.py"),
    "fly": (0, 2, "d", "Route", "fly_to, land"),
    "net": (2, 2, "t", "Radio", "broadcast")},
    [("file", "load", "", ""), ("load", "world", "", ""), ("load", "hook", "", ""), ("ag", "hook", "5 Hz", ""), ("hook", "api", "", "="),
     ("api", "fly", "", ""), ("api", "net", "", ""), ("ag", "api", "", "vhv=@50")])

diagram("radio", "The life of one radio message", {
    "send": (0, 0, "d", "A drone sends\na message", "Agent._tx"),
    "q": (1, 0, "t", "Send queue,\n40 long", "_enqueue"),
    "wait": (2, 0, "t", "Wait for quiet, plus\na random pause", "_load, _freeze"),
    "air": (3, 0, "t", "On the air, may\noverlap others", "_start"),
    "rx": (2, 1, "t", "Strong enough at\neach receiver?", "_end"),
    "lost": (3, 1, "t", "Lost, and\nnot sent again", "_end"),
    "box": (1, 1, "t", "Receiver's inbox", "_arrive"),
    "msg": (0, 1, "d", "The drone uses it", "Agent.on_msg")},
    [("send", "q", "", ""), ("q", "wait", "", ""), ("wait", "air", "", ""), ("air", "rx", "", "vhv"), ("rx", "lost", "no", ""), ("rx", "box", "yes", ""),
     ("box", "msg", "", ""), ("box", "q", "pass on", "")])

diagram("computer", "What runs on each core of the drone's processor, most urgent first", {
    "jobs": (0, 0, "y", "Jobs from the\ntime step", "DroneCPU.submit"),
    "a1": (1, 0, "d", "Core 0, first: radio\nand distance readout", "comms, tof"),
    "a2": (2, 0, "d", "Messages", "on_msg"), "a3": (3, 0, "d", "Where am I?", "loc/"),
    "a5": (2, 1, "d", "Core 0, last: map", "mapping.py"), "a4": (3, 1, "d", "Decisions", "Agent.decide"),
    "b1": (1, 2, "d", "Core 1, first:\nmarker camera", "AprilTag"), "b2": (2, 2, "d", "NanoSLAM", "loc/nanoslam.py"),
    "done": (3, 2, "y", "Results count when\nthe job ends", "DroneCPU.advance")},
    [("jobs", "a1", "", ""), ("jobs", "b1", "", "vh"), ("a1", "a2", "", ""), ("a2", "a3", "", ""), ("a3", "a4", "", ""), ("a4", "a5", "", ""),
     ("b1", "b2", "", ""), ("b2", "done", "", ""), ("a5", "done", "", "vhv")])

diagram("commands", "From a strategy to a review", {
    "str": (0, 0, "y", "Strategy and\nswarm settings", "strategies/, configs/"),
    "rec": (1, 0, "y", "record: one mission\nfor each seed", "workflow.py"),
    "sim": (2, 0, "t", "Fly the mission", "Simulation.run"),
    "dir": (2, 1, "y", "Results folder and\nreplay.html", "recorder.py"),
    "met": (1, 1, "y", "36 fixed metrics", "metrics.py"),
    "cmp": (0, 1, "y", "compare: two runs,\nsame seeds", "stats.py"),
    "rev": (1, 2, "y", "review: tables\nand warnings", "review.py")},
    [("str", "rec", "", ""), ("rec", "sim", "", ""), ("sim", "dir", "", ""), ("dir", "met", "", ""), ("met", "cmp", "", ""), ("met", "rev", "", ""), ("cmp", "rev", "", "vh")])

diagram("validation", "How the simulator is checked against real flights", {
    "data": (0, 0, "t", "Real flights", "validation/data"),
    "fit": (1, 0, "y", "Fit the drone's errors", "fit.py"),
    "rep": (0, 1, "y", "Fly the same\nflights again", "l1_replay.py"),
    "hold": (1, 1, "y", "Flights kept out\nof the fit", "holdout.py"),
    "chk": (2, 1, "y", "Rules and\nsanity checks", "run_checks"),
    "lab": (2, 0, "y", "Lab rectangle", "lab_checks"),
    "rpt": (1, 2, "y", "Report", "report.md")},
    [("data", "fit", "", ""), ("data", "rep", "", ""), ("data", "hold", "", "vhv@40"), ("fit", "hold", "", "@60"), ("fit", "rep", "", "vhv@-60"),
     ("rep", "rpt", "", "vh"), ("hold", "rpt", "", ""), ("chk", "rpt", "", "vh@-40"), ("lab", "rpt", "", "right")])

diagram("px4", "Real PX4 flying on the simulator's physics", {
    "sc": (0, 0, "y", "Scenario, such as\nrouter off", "SCENARIOS"),
    "esp": (1, 0, "d", "Stand-in for\nthe ESP32", "EspBrain"),
    "px": (2, 0, "t", "Real PX4,\none for each drone", "Px4Process"),
    "quad": (2, 1, "t", "Physics and sensors\n250 Hz", "quad.py"),
    "own": (0, 1, "y", "Same scenario on the\nsimple PX4 copy", "compare.py"),
    "rpt": (1, 1, "y", "Report", "report.py")},
    [("sc", "esp", "", ""), ("esp", "px", "", ""), ("px", "quad", "motors", "@-46"), ("quad", "px", "readings", "@52"), ("sc", "own", "", ""), ("own", "rpt", "", ""), ("quad", "rpt", "", "")])

if __name__ == "__main__":
    for th in THEMES:
        overview(th)
        overview_phone(th)
        for n, g in GRID.items():
            grid(n, *g, th)
    print(f"{len(GRID) + 2} diagrams, light and dark")
