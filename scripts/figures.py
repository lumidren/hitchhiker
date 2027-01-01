#!/usr/bin/env python3
"""Draws the README figures from docs/results/. Standard library only.

    py -3.12 scripts/figures.py

Nothing in a figure is placed by hand to look good: the town, the way the car took, the commands on
the wires, the echoes and the options all come from docs/results/run.json, which
`hh-bench record` wrote, and the counts come from the batches beside it.
"""
import json
import math
import pathlib

ROOT = pathlib.Path(__file__).resolve().parent.parent
RES = ROOT / "docs" / "results"
OUT = ROOT / "docs" / "img"

THEMES = {
    "light": dict(bg="#ffffff", road="#f1f2f4", slab="#e3e5e9", build="#c9cdd4", roof="#d6d9df", wall="#8d939e", parked="#aab0ba", ink="#191919", dim="#666666", faint="#c2c2c2", grid="#e7e7e7",
                  blue="#257de0", orange="#f47230", aqua="#00b894", red="#dc3c3d", car="#191919"),
    "dark": dict(bg="#0d1117", road="#161b22", slab="#1e242d", build="#303845", roof="#3a4352", wall="#6c7686", parked="#566071", ink="#efefef", dim="#9c9c9c", faint="#474747", grid="#262c36",
                 blue="#338ced", orange="#e76624", aqua="#00a888", red="#dc3c3d", car="#ffffff"),
}
FONT = "font-family=\"-apple-system,BlinkMacSystemFont,'Segoe UI',Helvetica,Arial,sans-serif\""
MONO = "font-family=\"ui-monospace,SFMono-Regular,Consolas,monospace\""


def esc(s):
    return str(s).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def txt(x, y, s, fill, size=18, weight=400, anchor="start", extra=""):
    return f'<text x="{x:.1f}" y="{y:.1f}" fill="{fill}" font-size="{size}" font-weight="{weight}" text-anchor="{anchor}" {extra}>{esc(s)}</text>'


def poly(pts, **a):
    attrs = " ".join(f'{k.replace("_", "-")}="{v}"' for k, v in a.items())
    return f'<polygon points="{" ".join(f"{x:.1f},{y:.1f}" for x, y in pts)}" {attrs}/>'


def line(pts, **a):
    attrs = " ".join(f'{k.replace("_", "-")}="{v}"' for k, v in a.items())
    return f'<polyline points="{" ".join(f"{x:.1f},{y:.1f}" for x, y in pts)}" fill="none" {attrs}/>'


def svg(w, h, body, title, defs=""):
    return f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" role="img" {FONT}><title>{esc(title)}</title><defs>{defs}</defs>{body}</svg>\n'


def town_shapes(town, at, c, inside):
    """The town from above. `at` turns metres into pixels."""
    order = {"slab": 0, "wall": 1, "parked": 2, "building": 3, "pole": 4}
    out = []
    for s in sorted(town["solids"], key=lambda s: order[s["k"]]):
        if "c" in s:
            x, y = at(s["c"])
            if inside(x, y) and s["k"] == "pole":
                out.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="1.6" fill="{c["wall"]}"/>')
            continue
        pts = [at(p) for p in s["p"]]
        if not any(inside(x, y) for x, y in pts) and s["k"] != "slab":
            continue
        fill = {"slab": c["slab"], "wall": c["wall"], "parked": c["parked"], "building": c["build"]}[s["k"]]
        if s["k"] == "building":
            # A lighter roof, moved up by the building's height: real heights, oblique view.
            lift = min(s["z"], 16) * 0.55
            top = [(x, y - lift) for x, y in pts]
            n = len(pts)
            for i in range(n):
                out.append(poly([pts[i], pts[(i + 1) % n], top[(i + 1) % n], top[i]], fill=fill))
            out.append(poly(top, fill=c["roof"]))
        else:
            out.append(poly(pts, fill=fill))
    return "".join(out)


def thin(pts, step):
    """Drops points closer than `step` pixels to the last one kept."""
    out = [pts[0]]
    for p in pts[1:]:
        if math.dist(p, out[-1]) >= step:
            out.append(p)
    if out[-1] != pts[-1]:
        out.append(pts[-1])
    return out


def hero(run, c, phone=False):
    W, H = (640, 1020) if phone else (1280, 620)
    town, way = run["town"], run["way"]
    k = 2.1 if phone else 2.3
    # The whole way the car took, set to the right of the title.
    ox, oy = (2, 480) if phone else (575, 52)
    y1 = town["bounds"][3]
    at = lambda p: (ox + (p[0] - town["bounds"][0]) * k, oy + (y1 - p[1]) * k - 40)
    inside = lambda x, y: -60 < x < W + 60 and -60 < y < H + 80
    learn = thin([at((a[1], a[2])) for a in way if a[5] == "learn"], 1.5)
    drive_rows = [a for a in way if a[5] != "learn"]
    drive = [at((a[1], a[2])) for a in drive_rows]
    # Real timing of the drive, sped up.
    d = [0.0]
    for a, b in zip(drive, drive[1:]):
        d.append(d[-1] + math.dist(a, b))
    total = d[-1]
    t0, t1 = drive_rows[0][0], drive_rows[-1][0]
    idx = list(range(0, len(drive), 6)) + [len(drive) - 1]
    idx = sorted(set(idx))
    speedup = 8
    dur = (t1 - t0) / speedup
    hold = 2.5
    full = dur + hold
    times = [(drive_rows[i][0] - t0) / speedup / full for i in idx] + [1.0]
    points = [d[i] / total for i in idx] + [1.0]
    fmt = lambda v: ";".join(f"{x:.4f}".rstrip("0").rstrip(".") or "0" for x in v)
    path = "M" + "L".join(f"{x:.1f},{y:.1f}" for x, y in drive)
    sx, sy = drive[0]
    ex, ey = drive[-1]
    b = [f'<rect width="{W}" height="{H}" fill="{c["bg"]}"/>']
    b.append(f'<g mask="url(#fade)"><rect width="{W}" height="{H}" fill="{c["road"]}"/>')
    b.append(town_shapes(town, at, c, inside))
    b.append(line(learn, stroke=c["orange"], stroke_width=2, stroke_linejoin="round", opacity=".9"))
    b.append(f'<path d="{path}" fill="none" stroke="{c["blue"]}" stroke-width="3" stroke-linejoin="round" opacity=".3"/>')
    b.append(f'<path d="{path}" fill="none" stroke="{c["blue"]}" stroke-width="4" stroke-linejoin="round" stroke-linecap="round" pathLength="1" stroke-dasharray="1 1" class="mv">'
             f'<animate attributeName="stroke-dashoffset" dur="{full:.2f}s" repeatCount="indefinite" calcMode="linear" keyTimes="{fmt(times)}" values="{fmt([1 - p for p in points])}"/></path>')
    b.append(f'<circle cx="{ex:.1f}" cy="{ey:.1f}" r="9" fill="none" stroke="{c["blue"]}" stroke-width="3"/><circle cx="{ex:.1f}" cy="{ey:.1f}" r="3.5" fill="{c["blue"]}"/>')
    b.append(f'<g class="mv"><rect x="-7" y="-3.6" width="14" height="7.2" rx="2.4" fill="{c["car"]}" stroke="{c["bg"]}" stroke-width="1.5"/>'
             f'<animateMotion dur="{full:.2f}s" repeatCount="indefinite" calcMode="linear" rotate="auto" keyTimes="{fmt(times)}" keyPoints="{fmt(points)}" path="{path}"/></g>')
    b.append("</g>")
    # Words.
    r = run["result"]
    x, y = (36, 112) if phone else (56, 196)
    b.append(txt(x, y, "HITCHHIKER", c["ink"], 92 if phone else 76, 800, extra='letter-spacing="-2"'))
    b.append(txt(x + 2, y + 54, "Any car. No map.", c["ink"], 40 if phone else 32, 600))
    b.append(txt(x + 2, y + (102 if phone else 92), "It figures it out.", c["ink"], 40 if phone else 32, 600))
    big, small = (28, 24) if phone else (21, 18)
    y += 168
    for col, head, sub in (
        (c["orange"], f'{r["learn_s"]:.0f} s in a walled yard', "finding out what steers, drives and stops"),
        (c["blue"], f'{r["drive_s"]:.0f} s across a town', "that it had never seen, in traffic"),
    ):
        b.append(f'<rect x="{x + 2}" y="{y - big * .35 - 3:.1f}" width="30" height="6" rx="3" fill="{col}"/>')
        b.append(txt(x + 46, y, head, c["ink"], big, 600))
        b.append(txt(x + 46, y + small * 1.35, sub, c["dim"], small))
        y += small * 3.7
    b.append(txt(x + 2, 1000 if phone else 540, f'One recorded run, seed {r["seed"]}. Simulated. Drive shown {speedup}x faster.', c["dim"], 21 if phone else 16))
    ramp = 'x1="0" x2="0" y1="0" y2="1"><stop offset=".4" stop-color="#000"/><stop offset=".46" stop-color="#fff"/><stop offset=".93" stop-color="#fff"/><stop offset=".96" stop-color="#000"/>' if phone else 'x1="0" x2="1"><stop offset=".36" stop-color="#000"/><stop offset=".5" stop-color="#fff"/>'
    fade = (f'<linearGradient id="g" {ramp}</linearGradient>'
            f'<mask id="fade"><rect width="{W}" height="{H}" fill="url(#g)"/></mask>'
            "<style>@media(prefers-reduced-motion:reduce){.mv{display:none}}</style>")
    return svg(W, H, "".join(b), "HITCHHIKER. Any car. No map. It figures it out.", fade)


def find_note(run, *words):
    for t, s in run["notes"]:
        if all(w in s for w in words):
            return t, s
    raise SystemExit(f"figures: no note with {words}")


def wires(run, c, phone=False):
    """First contact: what was on the three wires, and when each one got its name."""
    W, H = (640, 1010) if phone else (1280, 720)
    way = [a for a in run["way"] if a[5] == "learn"]
    t_end = way[-1][0]
    x0, x1 = (52, 616) if phone else (210, 1236)
    X = lambda t: x0 + (x1 - x0) * t / t_end
    roles = {run["wires"][k][0]: k for k in ("steer", "drive", "brake")}
    colour = {"steer": c["aqua"], "drive": c["blue"], "brake": c["orange"]}
    named = {roles_ch: None for roles_ch in range(3)}
    for ch, role in roles.items():
        word = {"drive": "moves the car", "steer": "steers", "brake": "brakes"}[role]
        named[ch] = find_note(run, f"Channel {ch}", word)[0]
    proven = find_note(run, "Brake proven")[0]
    curves = find_note(run, "Steering measured")[0]
    ready = find_note(run, "Ready.")[0]
    b = [f'<rect width="{W}" height="{H}" fill="{c["bg"]}"/>']
    if phone:
        b.append(txt(24, 54, "Three wires, no labels", c["ink"], 38, 700))
        b.append(txt(24, 92, "Grey until the driver knows what a wire does.", c["dim"], 25))
    else:
        b.append(txt(44, 56, "Three wires, no labels", c["ink"], 32, 700))
        b.append(txt(44, 86, "What went out on each wire while it met the car. A wire is grey until the driver has worked out what it does.", c["dim"], 19))
    # The steps.
    steps = [(0, named[run["wires"]["drive"][0]], "1"), (named[run["wires"]["drive"][0]], proven, "2"), (proven, curves, "3"), (curves, ready, "4")]
    names = {"1": "", "2": "Pulses", "3": "Curves" if phone else "Gentle curves", "4": "Harder stops" if phone else "Harder and harder stops"}
    for a, z, n in steps:
        b.append(f'<rect x="{X(a) + 1:.1f}" y="116" width="{max(X(z) - X(a) - 2, 2):.1f}" height="30" rx="4" fill="{c["slab"]}"/>')
        if names[n]:
            b.append(txt((X(a) + X(z)) / 2, 138, names[n], c["ink"], 21 if phone else 17, 600, "middle"))
    top, rowh = (184, 172) if phone else (168, 104)
    for ch in range(3):
        role = roles[ch]
        yc = top + rowh * ch + rowh / 2 + (26 if phone else 0)
        half = 48 if phone else 40
        b.append(f'<line x1="{x0}" x2="{x1}" y1="{yc}" y2="{yc}" stroke="{c["grid"]}"/>')
        word = {"steer": "steering", "drive": "drive", "brake": "brake"}[role]
        if phone:
            b.append(txt(24, yc - 62, f"wire {ch}", c["dim"], 24, 400, extra=MONO) + txt(126, yc - 62, word, c["ink"], 27, 700))
        else:
            b.append(txt(44, yc - 4, f"wire {ch}", c["dim"], 18, 400, extra=MONO))
            b.append(txt(44, yc + 22, word, c["ink"], 21, 700))
        for known in (False, True):
            segs = [(X(a[0]), yc - half * a[6 + ch]) for a in way if (a[0] >= named[ch]) == known]
            # A step plot: a command holds until the next one.
            pts = []
            for p in segs:
                if pts and abs(pts[-1][1] - p[1]) < 0.3:
                    if len(pts) > 1 and pts[-2][1] == pts[-1][1]:
                        pts[-1] = (p[0], pts[-1][1])
                    else:
                        pts.append((p[0], pts[-1][1]))
                else:
                    if pts:
                        pts.append((p[0], pts[-1][1]))
                    pts.append(p)
            b.append(line(pts, stroke=colour[role] if known else c["wall"], stroke_width=2, stroke_linejoin="round"))
        b.append(f'<circle cx="{X(named[ch]):.1f}" cy="{yc:.1f}" r="5.5" fill="{colour[role]}" stroke="{c["bg"]}" stroke-width="2"/>')
    # Speed below, on its own axis.
    sy0, sy1 = (918, 790) if phone else (636, 510)
    vmax = 10
    Y = lambda v: sy0 - (sy0 - sy1) * v / vmax
    for v in (0, 5, 10):
        b.append(f'<line x1="{x0}" x2="{x1}" y1="{Y(v):.1f}" y2="{Y(v):.1f}" stroke="{c["grid"]}"/>')
        b.append(txt(x0 - 10, Y(v) + 7, v, c["dim"], 22 if phone else 16, 400, "end"))
    if phone:
        b.append(txt(24, 758, "speed", c["ink"], 27, 700) + txt(112, 758, "m/s, either way", c["dim"], 23))
    else:
        b.append(txt(44, 560, "speed", c["ink"], 21, 700))
        b.append(txt(44, 584, "m/s, either way", c["dim"], 16))
    b.append(line(thin([(X(a[0]), Y(abs(a[4]))) for a in way], 1.2), stroke=c["ink"], stroke_width=2, stroke_linejoin="round"))
    b.append(f'<line x1="{X(proven):.1f}" x2="{X(proven):.1f}" y1="{776 if phone else 150}" y2="{sy0}" stroke="{c["ink"]}" stroke-width="1.5" stroke-dasharray="4 5"/>')
    note = f"{proven:.0f} s: brake proven" if phone else f"{proven:.0f} s: brake proven. Until here, walking speed only."
    b.append(txt(X(proven) + 10, sy1 + 4, note, c["ink"], 24 if phone else 18, 600))
    for t in range(0, int(t_end) + 1, 120 if phone else 60):
        b.append(txt(X(t), sy0 + 28, f"{t} s", c["dim"], 22 if phone else 16, 400, "middle"))
    b.append(txt(24 if phone else 44, H - 18, f'Recorded run, seed {run["result"]["seed"]}. Simulated car.', c["dim"], 22 if phone else 16))
    return svg(W, H, "".join(b), "What went out on the three unlabelled wires during first contact, and the speed of the car.")


def moment(run, c, phone=False):
    """One decision: what is there, and what the driver made of it."""
    W, H = (640, 1180) if phone else (1280, 800)
    m, town = run["moment"], run["town"]
    psi, (rx, ry) = m["psi"], m["rear"]
    PW = 592 if phone else 590
    k = 12.5
    f1, f2 = (26, 24) if phone else (22, 17)

    def view(cx, bot):
        # Heading up, the car low in the picture.
        def at(p):
            dx, dy = p[0] - rx, p[1] - ry
            fwd = dx * math.cos(psi) + dy * math.sin(psi)
            left = -dx * math.sin(psi) + dy * math.cos(psi)
            return cx - left * k, bot - (80 if phone else 120) - fwd * k
        return at

    b = [f'<rect width="{W}" height="{H}" fill="{c["bg"]}"/>']
    defs = ""
    b.append(txt(24 if phone else 40, 54, "One decision, out of ten a second", c["ink"], 36 if phone else 32, 700))
    panels = ((24, 130, 520), (24, 622, 1012)) if phone else ((40, 128, 690), (650, 128, 690))
    for i, ((x, top, bot), head) in enumerate(zip(panels, ("What is there", "What the driver has to go on"))):
        defs += f'<clipPath id="p{i}"><rect x="{x}" y="{top}" width="{PW}" height="{bot - top}" rx="10"/></clipPath>'
        b.append(txt(x, top - 18, head, c["ink"], f1, 600))
        b.append(f'<g clip-path="url(#p{i})"><rect x="{x}" y="{top}" width="{PW}" height="{bot - top}" fill="{c["road"]}"/>')
        at = view(x + PW / 2, bot)
        inside = lambda px, py: x - 400 < px < x + PW + 400 and top - 400 < py < bot + 400
        if i == 0:
            b.append(town_shapes(town, at, c, inside))
            for a in m["agents"]:
                if len(a) == 4:
                    b.append(poly([at(p) for p in a], fill=c["red"]))
        else:
            for ex, ey, cl in m["echoes"]:
                px, py = at((ex, ey))
                if not (x - 4 < px < x + PW + 4 and top - 4 < py < bot + 4):
                    continue
                fill, r = ((c["faint"], 1.3), (c["wall"], 2.0), (c["ink"], 2.4))[cl]
                b.append(f'<circle cx="{px:.1f}" cy="{py:.1f}" r="{r}" fill="{fill}"/>')
            for f in sorted(m["fan"], key=lambda f: (f["chosen"], f["safe"])):
                pts = [at(p) for p in f["p"]]
                if f["chosen"]:
                    b.append(line(pts, stroke=c["blue"], stroke_width=7, stroke_linejoin="round", stroke_linecap="round"))
                elif f["safe"]:
                    b.append(line(pts, stroke=c["blue"], stroke_width=2.5, stroke_linejoin="round", opacity=".75"))
                else:
                    b.append(line(pts, stroke=c["orange"], stroke_width=2.5, stroke_linejoin="round", stroke_dasharray="3 7"))
            for mv, col in [(q, c["red"]) for q in m["movers"]] + [(q, c["orange"]) for q in m["hidden"]]:
                (ax, ay), (zx, zy) = at(mv["p"]), at(mv["to"])
                b.append(f'<circle cx="{ax:.1f}" cy="{ay:.1f}" r="15" fill="none" stroke="{col}" stroke-width="3"/>')
                b.append(f'<line x1="{ax:.1f}" y1="{ay:.1f}" x2="{zx:.1f}" y2="{zy:.1f}" stroke="{col}" stroke-width="3" stroke-linecap="round"/>')
        b.append(poly([at(p) for p in m["ego"]], fill=c["car"], stroke=c["bg"], stroke_width=2))
        b.append("</g>")
    # Key, under each panel.
    def swatch(kind, x, y):
        if kind in ("car", "red", "parked"):
            return f'<rect x="{x}" y="{y - 13}" width="20" height="13" rx="3" fill="{c[kind]}"/>'
        if kind == "moving":
            return f'<circle cx="{x + 10}" cy="{y - 7}" r="8" fill="none" stroke="{c["red"]}" stroke-width="3"/>'
        style = {"chosen": f'stroke="{c["blue"]}" stroke-width="7" stroke-linecap="round"', "safe": f'stroke="{c["blue"]}" stroke-width="2.5"', "out": f'stroke="{c["orange"]}" stroke-width="2.5" stroke-dasharray="3 7"'}[kind]
        return f'<line x1="{x}" x2="{x + 24}" y1="{y - 6}" y2="{y - 6}" {style}/>'

    def key(items, x, y):
        for kind, label in items:
            b.append(swatch(kind, x, y) + txt(x + 33, y, label, c["dim"], f2))
            x += 33 + len(label) * f2 * 0.5 + 20

    left = (("car", "this car"), ("red", "other traffic"), ("parked", "parked"))
    right = (("chosen", "chosen"), ("safe", "can still stop"), ("out", "might not stop: dropped"), ("moving", "moving"))
    if phone:
        key(left, 24, 558)
        key(right[:2] + right[3:], 24, 1050)
        key(right[2:3], 24, 1084)
        b.append(txt(24, 1126, f'{m["v"] * 3.6:.0f} km/h. {m["tried"]} ways of driving tried, {m["safe"]} kept.', c["ink"], 26, 600))
        b.append(txt(24, 1160, f"“{m['reason']}”", c["ink"], 22, 600))
    else:
        key(left, 40, 722)
        key(right, 650, 722)
        b.append(txt(40, 772, f'At {m["v"] * 3.6:.0f} km/h. {m["tried"]} ways of driving tried, {m["safe"]} kept. It said: “{m["reason"]}”', c["ink"], 20, 600))
    return svg(W, H, "".join(b), "One decision. Left, the true scene. Right, the lidar echoes and the paths the driver considered.", defs)


def wilson(k, n, z=1.96):
    p = k / n
    d = 1 + z * z / n
    mid = (p + z * z / (2 * n)) / d
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return mid - half, mid + half


KINDS = (("arrived", "arrived"), ("refused", "refused"), ("lost", "got lost or stuck"), ("contact", "contact"))


def tally(rows):
    """Counts by what matters to a passenger. Lost: left town on the wrong side, stuck, out of time."""
    n = dict.fromkeys((k for k, _ in KINDS), 0)
    for r in rows:
        n[{"arrived": "arrived", "refused": "refused", "contact": "contact"}.get(r["outcome"], "lost")] += 1
    return n


def outcomes(empty, traffic, c, phone=False):
    """One square per run. No averages to hide behind."""
    W, H = (640, 1000) if phone else (1280, 530)
    f = 24 if phone else 17
    b = [f'<rect width="{W}" height="{H}" fill="{c["bg"]}"/>']
    left = 24 if phone else 40
    b.append(txt(left, 54, "Every run is a square", c["ink"], 38 if phone else 32, 700))
    b.append(txt(left, 90 if phone else 84, "A different car in a different town each time.", c["dim"], 25 if phone else 19))
    colour = dict(arrived=c["blue"], refused=c["faint"], lost=c["orange"], contact=c["red"])
    spots = ((24, 150), (24, 560)) if phone else ((40, 146), (660, 146))
    for (x, y), head, rows in zip(spots, ("Empty streets", "With traffic and parked cars"), (empty, traffic)):
        n = tally(rows)
        total = len(rows)
        lo, hi = wilson(n["arrived"], total)
        b.append(txt(x, y, head, c["ink"], 28 if phone else 22, 600))
        b.append(txt(x, y + 60, f'{100 * n["arrived"] / total:.0f}%', c["ink"], 56, 800))
        b.append(txt(x + 136, y + 38, f'arrived: {n["arrived"]} of {total}', c["ink"], f + 3, 600))
        b.append(txt(x + 136, y + 64, f"95% interval {100 * lo:.0f} to {100 * hi:.0f}%", c["dim"], f))
        seq = [k for k, _ in KINDS for _ in range(n[k])]
        # About the same area for any number of runs.
        per, s = (20, 29 if phone else 28) if total <= 140 else (28, 21 if phone else 20)
        pad = s // 4
        for j, kind in enumerate(seq):
            cx, cy = x + (j % per) * s, y + 88 + (j // per) * s
            b.append(f'<rect x="{cx}" y="{cy}" width="{s - 4}" height="{s - 4}" rx="4" fill="{colour[kind]}"/>')
            if kind == "contact":
                b.append(f'<path d="M{cx + pad},{cy + pad}l{s - 4 - 2 * pad},{s - 4 - 2 * pad}m0,-{s - 4 - 2 * pad}l-{s - 4 - 2 * pad},{s - 4 - 2 * pad}" stroke="#fff" stroke-width="2.5" stroke-linecap="round"/>')
        yk = y + 88 + math.ceil(total / per) * s + 28
        kx = x
        for i, (kind, label) in enumerate(KINDS):
            word = f"{n[kind]} {label}"
            if phone and i == 2:
                kx, yk = x, yk + 36
            b.append(f'<rect x="{kx}" y="{yk - 14}" width="16" height="16" rx="3" fill="{colour[kind]}"/>' + txt(kx + 24, yk, word, c["dim"], f))
            kx += 44 + len(word) * f * 0.5
    b.append(txt(left, H - 22, "Simulated, development towns. Sealed test unopened.", c["dim"], 21 if phone else 16))
    return svg(W, H, "".join(b), "Outcomes of every development run, one square each.")


def wall(c):
    """Who may talk to whom. The arrows are the dependencies in the Cargo manifests."""
    W, H = 1280, 430
    b = [f'<rect width="{W}" height="{H}" fill="{c["bg"]}"/>']
    b.append(txt(40, 54, "The driver cannot cheat", c["ink"], 32, 700))
    b.append(txt(40, 84, "World and driver share no code except the format of the raw signals.", c["dim"], 19))

    def box(x, y, w, h, name, head, rows, col):
        o = [f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="12" fill="{c["road"]}"/><rect x="{x}" y="{y}" width="6" height="{h}" rx="3" fill="{col}"/>']
        o.append(txt(x + 24, y + 36, head, c["ink"], 22, 700) + txt(x + w - 18, y + 35, name, c["dim"], 16, 400, "end", MONO))
        for i, r in enumerate(rows):
            o.append(txt(x + 24, y + 68 + i * 26, r, c["dim"], 18))
        return "".join(o)

    b.append(box(40, 122, 380, 180, "hh-world", "The world", ["Tyres, load shift, lag, brake fade", "Lidar, radar, wheels, motion, sound", "Traffic, some of it slow to react", "Knows the truth, tells nobody"], c["red"]))
    b.append(box(860, 122, 380, 180, "hh-driver", "The driver", ["Meets the car", "Keeps its own picture, empty at start", "Plays futures, picks one", "Says why in plain words"], c["blue"]))
    b.append(box(500, 312, 280, 90, "hh-safety", "Safety core", ["Trusts nobody, decides last."], c["orange"]))

    def arrow(x0, y0, x1, y1):
        a = math.atan2(y1 - y0, x1 - x0)
        p = [(x1, y1), (x1 - 14 * math.cos(a - .42), y1 - 14 * math.sin(a - .42)), (x1 - 14 * math.cos(a + .42), y1 - 14 * math.sin(a + .42))]
        return f'<line x1="{x0}" y1="{y0}" x2="{x1 - 8 * math.cos(a):.1f}" y2="{y1 - 8 * math.sin(a):.1f}" stroke="{c["ink"]}" stroke-width="2.5"/>' + poly(p, fill=c["ink"])

    b.append(arrow(432, 180, 848, 180))
    b.append(txt(640, 166, "raw signals", c["ink"], 19, 600, "middle"))
    b.append(txt(640, 206, "ranges, echoes, ticks, pushes, noise", c["dim"], 17, 400, "middle"))
    b.append(arrow(1050, 306, 1050, 306) if False else line([(1050, 302), (1050, 357), (800, 357)], stroke=c["ink"], stroke_width=2.5) + poly([(786, 357), (800, 350), (800, 364)], fill=c["ink"]))
    b.append(txt(925, 346, "three numbers", c["ink"], 18, 600, "middle"))
    b.append(line([(500, 357), (230, 357), (230, 320)], stroke=c["ink"], stroke_width=2.5) + poly([(230, 306), (223, 320), (237, 320)], fill=c["ink"]))
    b.append(txt(365, 346, "what it allows", c["ink"], 18, 600, "middle"))
    return svg(W, H, "".join(b), "The world sends raw signals to the driver. The driver sends three numbers to the safety core, which decides what reaches the car.")


def wall_phone(c):
    W, H = 640, 880
    b = [f'<rect width="{W}" height="{H}" fill="{c["bg"]}"/>', txt(24, 54, "The driver cannot cheat", c["ink"], 38, 700)]
    boxes = (
        (90, 166, "The world", "hh-world", ["Physics, sensors, traffic", "Knows the truth, tells nobody"], c["red"]),
        (366, 166, "The driver", "hh-driver", ["Meets the car, plays futures", "Says why in plain words"], c["blue"]),
        (642, 126, "Safety core", "hh-safety", ["Trusts nobody, decides last"], c["orange"]),
    )
    for y, h, head, name, words, col in boxes:
        b.append(f'<rect x="24" y="{y}" width="592" height="{h}" rx="12" fill="{c["road"]}"/><rect x="24" y="{y}" width="7" height="{h}" rx="3" fill="{col}"/>')
        b.append(txt(52, y + 46, head, c["ink"], 30, 700) + txt(596, y + 44, name, c["dim"], 22, 400, "end", MONO))
        for i, word in enumerate(words):
            b.append(txt(52, y + 88 + i * 36, word, c["dim"], 26))
    for y, word in ((256, "raw signals"), (532, "three numbers"), (768, "what it allows goes to the car")):
        b.append(f'<line x1="70" x2="70" y1="{y + 14}" y2="{y + 84}" stroke="{c["ink"]}" stroke-width="3"/>' + poly([(70, y + 98), (61, y + 82), (79, y + 82)], fill=c["ink"]))
        b.append(txt(96, y + 64, word, c["ink"], 26, 600))
    return svg(W, H, "".join(b), "The world sends raw signals to the driver. The driver sends three numbers to the safety core, which decides what reaches the car.")


def rows(name):
    return [json.loads(x) for x in (RES / name).read_text(encoding="utf-8").splitlines() if x.endswith("}")]


def main():
    run = json.loads((RES / "run.json").read_text(encoding="utf-8"))
    empty, traffic = rows("empty.jsonl"), rows("traffic.jsonl")
    OUT.mkdir(parents=True, exist_ok=True)
    for theme, c in THEMES.items():
        for name, body in (
            ("hero", hero(run, c)),
            ("hero-phone", hero(run, c, True)),
            ("wires", wires(run, c)),
            ("wires-phone", wires(run, c, True)),
            ("moment", moment(run, c)),
            ("moment-phone", moment(run, c, True)),
            ("outcomes", outcomes(empty, traffic, c)),
            ("outcomes-phone", outcomes(empty, traffic, c, True)),
            ("wall", wall(c)),
            ("wall-phone", wall_phone(c)),
        ):
            (OUT / f"{name}-{theme}.svg").write_text(body, encoding="utf-8", newline="\n")
    print(f"figures: wrote {len(list(OUT.glob('*.svg')))} files, {sum(p.stat().st_size for p in OUT.glob('*.svg')) // 1024} KB in all")


if __name__ == "__main__":
    main()
