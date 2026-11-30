"""Draws an Auto5 run log (auto5-log-N.csv) on the field as an SVG.

Usage: py -3 -I plot_auto5_log.py <log.csv> <out.svg>
Coordinates are Auto4/Auto5 "our side" inches: X from our alliance wall, Y from the near wall.
Drawn the way the audience sees a RED run (X to the right, Y up).
"""
import csv
import math
import sys

log_path, out_path = sys.argv[1], sys.argv[2]
rows = list(csv.DictReader(open(log_path, newline="")))

S = 5.0          # pixels per inch
M = 40           # margin
W = 144 * S + 2 * M + 330
H = 144 * S + 2 * M + 40


def px(x, y):
    return M + x * S, M + (144 - y) * S


out = []
add = out.append
add(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" font-family="Segoe UI, Arial" font-size="12">')
add(f'<rect width="{W}" height="{H}" fill="#ffffff"/>')
# field, tiles, midline
x0, y0 = px(0, 144)
add(f'<rect x="{x0}" y="{y0}" width="{144*S}" height="{144*S}" fill="#f4f4f2" stroke="#333" stroke-width="2"/>')
for i in range(1, 6):
    a = i * 24 * S
    add(f'<line x1="{x0+a}" y1="{y0}" x2="{x0+a}" y2="{y0+144*S}" stroke="#ddd"/>')
    add(f'<line x1="{x0}" y1="{y0+a}" x2="{x0+144*S}" y2="{y0+a}" stroke="#ddd"/>')
mx, _ = px(72, 0)
add(f'<line x1="{mx}" y1="{y0}" x2="{mx}" y2="{y0+144*S}" stroke="#c33" stroke-dasharray="6 4"/>')
add(f'<text x="{mx+4}" y="{y0+14}" fill="#c33">midline X 72</text>')
# HIVE frame and CELLs (Auto4's numbers)
hx, hy = px(72 - 49.46 / 2, 72 + 38.95 / 2)
add(f'<rect x="{hx}" y="{hy}" width="{49.46*S}" height="{38.95*S}" fill="none" stroke="#999" stroke-dasharray="3 3"/>')
for (cx, cy, name, col) in [(59, 62, "our near CELL (59,62)", "#d22"), (59, 82, "our far CELL (59,82)", "#d22"),
                            (85, 62, "their CELL", "#26c"), (85, 82, "their CELL", "#26c")]:
    a, b = px(cx, cy)
    add(f'<rect x="{a-6.5*S}" y="{b-3}" width="{13*S}" height="6" fill="{col}" opacity="0.35"/>')
    add(f'<text x="{a-6.5*S}" y="{b-6}" fill="{col}" font-size="11">{name}</text>')
add(f'<text x="{x0}" y="{y0+144*S+16}">near wall (Y 0) — red: AUDIENCE</text>')
add(f'<text x="{x0}" y="{y0-8}">far wall (Y 144)</text>')
add(f'<text x="{x0-36}" y="{y0+72*S}" transform="rotate(-90 {x0-26} {y0+72*S})">our alliance wall (X 0)</text>')

# planned lines (from the "drive line from .. to .." commands)
import re
pat = re.compile(r"drive line from X ([-\d.]+) Y ([-\d.]+) to X ([-\d.]+) Y ([-\d.]+)")
for r in rows:
    if r["kind"] == "cmd":
        m = pat.search(r["text"])
        if m:
            a, b, c, d = map(float, m.groups())
            p1, p2 = px(a, b), px(c, d)
            add(f'<line x1="{p1[0]}" y1="{p1[1]}" x2="{p2[0]}" y2="{p2[1]}" stroke="#888" stroke-width="1.5" stroke-dasharray="5 4"/>')
            add(f'<circle cx="{p2[0]}" cy="{p2[1]}" r="3" fill="#888"/>')

# odometry path, one colour per step
palette = ["#e6194b", "#3cb44b", "#4363d8", "#f58231", "#911eb4", "#46a0a0", "#f032e6", "#808000", "#000075"]
steps = []
pos = [r for r in rows if r["kind"] == "pos"]
# After STOP the motors read 0 and odometry jumps: drop rows whose encoders all went back to 0.
def ticks(r):
    return [int(r[k]) for k in ("ticksFL", "ticksFR", "ticksBL", "ticksBR")]
clean = []
for r in pos:
    if clean and ticks(r) == [0, 0, 0, 0] and any(ticks(clean[-1])):
        break
    clean.append(r)
pos = clean
cur, pts = None, []
segs = []
for r in pos:
    if r["step"] != cur:
        if pts:
            segs.append((cur, pts))
        cur, pts = r["step"], []
    pts.append((float(r["x"]), float(r["y"]), float(r["heading"]), float(r["t"])))
if pts:
    segs.append((cur, pts))
legend = []
for i, (name, p) in enumerate(segs):
    col = palette[i % len(palette)]
    d = " ".join(f"{px(x, y)[0]:.1f},{px(x, y)[1]:.1f}" for x, y, _, _ in p)
    add(f'<polyline points="{d}" fill="none" stroke="{col}" stroke-width="2.5" opacity="0.85"/>')
    legend.append((col, f"{p[0][3]:.1f}-{p[-1][3]:.1f} s  {name}"))
# heading ticks every 0.5 s: a short line toward where the FRONT (intake) points
last = -1
for r in pos:
    t = float(r["t"])
    if t - last >= 0.5:
        last = t
        x, y, h = float(r["x"]), float(r["y"]), math.radians(float(r["heading"]))
        a, b = px(x, y)
        c, d = px(x + 6 * math.cos(h), y + 6 * math.sin(h))
        add(f'<line x1="{a}" y1="{b}" x2="{c}" y2="{d}" stroke="#222" stroke-width="1"/>')
        add(f'<circle cx="{a}" cy="{b}" r="1.8" fill="#222"/>')

# where each seen tag lands on the field (robot pose from odometry + camera's behind/right)
tagpat = re.compile(r"id (\d+) (.+?) at pixel.*-> behind ([-\d.]+) right ([-\d.]+) up ([-\d.]+)")
seen = {}
lastpos = None
for r in rows:
    if r["kind"] == "pos":
        lastpos = r
    if r["kind"] == "tag" and "NOT USED" not in r["text"]:
        m = tagpat.search(r["text"])
        if not m:
            continue
        tid, cell, behind, right, up = int(m.group(1)), m.group(2), *map(float, m.groups()[2:])
        x, y, h = float(r["x"]), float(r["y"]), math.radians(float(r["heading"]))
        fx = x + behind * math.cos(h + math.pi) + right * math.cos(h - math.pi / 2)
        fy = y + behind * math.sin(h + math.pi) + right * math.sin(h - math.pi / 2)
        seen.setdefault((tid, cell), []).append((fx, fy, up))
tag_lines = []
for k, ((tid, cell), p) in enumerate(sorted(seen.items())):
    fx = sum(q[0] for q in p) / len(p)
    fy = sum(q[1] for q in p) / len(p)
    up = sum(q[2] for q in p) / len(p)
    a, b = px(fx, fy)
    col = "#d22" if cell.startswith("RED") else "#26c"
    add(f'<circle cx="{a}" cy="{b}" r="4" fill="none" stroke="{col}" stroke-width="2"/>')
    add(f'<text x="{a-4}" y="{b-8}" fill="{col}" font-size="11" font-weight="bold">{tid}</text>')
    tag_lines.append((col, f"tag {tid} {cell}: seen {len(p)}x at X {fx:.1f} Y {fy:.1f}, {up:.1f} in. up"))

# events: shots and resets
for r in rows:
    if r["kind"] == "cmd" and r["text"].startswith("siphon +1.00"):
        a, b = px(float(r["x"]), float(r["y"]))
        add(f'<text x="{a-8}" y="{b+18}" font-size="13" fill="#000">SHOT {r["t"]}s</text>')
    if r["kind"] == "note" and "odometry reset" in r["text"]:
        a, b = px(float(r["x"]), float(r["y"]))
        add(f'<text x="{a+6}" y="{b+14}" font-size="11" fill="#555">reset to corner</text>')

# legend
lx = M + 144 * S + 20
ly = M + 10
add(f'<text x="{lx}" y="{ly}" font-size="14" font-weight="bold">{log_path.split("/")[-1].split(chr(92))[-1]}</text>')
ly += 22
add(f'<text x="{lx}" y="{ly}">Where ODOMETRY thought it was</text>')
ly += 16
add(f'<text x="{lx}" y="{ly}" fill="#555">(not where it really was)</text>')
ly += 20
for col, text in legend:
    add(f'<rect x="{lx}" y="{ly-9}" width="14" height="4" fill="{col}"/>')
    add(f'<text x="{lx+20}" y="{ly}" font-size="11">{text}</text>')
    ly += 16
ly += 10
for line in ["- - grey: each drive command (from -> to)", "black ticks: front (intake) every 0.5 s",
             "circles: where the camera put each tag", "   (odometry pose + camera offset)",
             "boxes: where Auto4/Auto5 assume the CELLs are"]:
    add(f'<text x="{lx}" y="{ly}" font-size="11">{line}</text>')
    ly += 15
ly += 10
add(f'<text x="{lx}" y="{ly}" font-size="12" font-weight="bold">Tags the camera used</text>')
ly += 16
for col, line in tag_lines or [("#555", "none")]:
    add(f'<text x="{lx}" y="{ly}" font-size="11" fill="{col}">{line}</text>')
    ly += 15
add("</svg>")
open(out_path, "w", encoding="utf-8").write("\n".join(out))
print("wrote", out_path, "steps", len(segs), "tags", len(seen))
