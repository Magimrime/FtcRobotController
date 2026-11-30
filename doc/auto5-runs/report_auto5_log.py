"""Turns an Auto5 run log (auto5-log-N.csv) into one self-contained HTML report.

Usage:  py -3 -I report_auto5_log.py auto5-log-N.csv [out.html]
The report has: a summary, a field replay (slider / play) of where odometry thought the robot was,
the decisions and every event in time order, each camera look (with the saved camera pictures
VisionPortal-auto5-N-*.png found next to the log), and charts of speed, power and loop time.
Coordinates in the log are Auto5's "our side" inches (X from our alliance wall, Y from the near
wall); the drawing shows the field the way the audience sees it.
"""
import base64
import csv
import html
import json
import math
import os
import re
import sys

log_path = sys.argv[1]
out_path = sys.argv[2] if len(sys.argv) > 2 else os.path.splitext(log_path)[0] + ".html"
name = os.path.splitext(os.path.basename(log_path))[0]
run_no = re.sub(r"\D", "", name.split("-")[-1]) or "?"
rows = list(csv.DictReader(open(log_path, newline="", encoding="utf-8")))


def f(v, d=0.0):
    try:
        return float(v)
    except (TypeError, ValueError):
        return d


# ---------------------------------------------------------------- the rows
pos = [r for r in rows if r["kind"] == "pos"]
clean = []
for r in pos:  # after STOP the encoders read 0 and odometry jumps: stop there
    ticks = [int(f(r[k])) for k in ("ticksFL", "ticksFR", "ticksBL", "ticksBR")]
    if clean and ticks == [0, 0, 0, 0] and any(int(f(clean[-1][k])) for k in ("ticksFL", "ticksFR", "ticksBL", "ticksBR")):
        break
    clean.append(r)
pos = clean
events = [r for r in rows if r["kind"] not in ("pos",)]
init = next((r for r in rows if r["kind"] == "init"), None)
blue = bool(init and init["text"].startswith("BLUE"))
end_t = f(pos[-1]["t"]) if pos else 0

# replay samples: about 20 a second, with speed from odometry
samples = []
last = None
for r in pos:
    t = f(r["t"])
    if last is not None and t - last["t"] < 0.045:
        continue
    s = {"t": round(t, 3), "x": round(f(r["x"]), 2), "y": round(f(r["y"]), 2), "h": round(f(r["heading"]), 1),
         "step": r["step"], "tx": f(r["targetX"]), "ty": f(r["targetY"]), "off": f(r["offLine"]),
         "cf": f(r["cmdForward"]), "cr": f(r["cmdRight"]), "ct": f(r["cmdTurn"]),
         "p": [f(r["pFL"]), f(r["pFR"]), f(r["pBL"]), f(r["pBR"])], "rpm": f(r["rpm"]),
         "in": f(r["intake"]), "si": f(r["siphon"]), "tf": r["tagFinder"], "loop": f(r["loopMs"])}
    s["v"] = 0 if last is None else round(math.hypot(s["x"] - last["x"], s["y"] - last["y"]) / max(1e-3, s["t"] - last["t"]), 1)
    if last is not None and s["v"] > 80:  # a jump: odometry was reset on a wall or fixed by the camera, not real speed
        s["v"] = last["v"]
    s["pw"] = round(max(abs(p) for p in s["p"]), 2)
    samples.append(s)
    last = s

# events for the timeline
ev = []
for r in events:
    if r["kind"] in ("pic", "tag"):
        continue
    ev.append({"t": f(r["t"]), "kind": r["kind"], "step": r["step"], "x": f(r["x"]), "y": f(r["y"]), "text": r["text"]})

# drive commands and plans to draw
lines = []
pat_line = re.compile(r"drive line from X ([-\d.]+) Y ([-\d.]+) to X ([-\d.]+) Y ([-\d.]+)")
pat_plan = re.compile(r"planned from X ([-\d.]+) Y ([-\d.]+)((?: -> X [-\d.]+ Y [-\d.]+)+)")
plans = []
for r in events:
    if r["kind"] != "cmd":
        continue
    m = pat_line.search(r["text"])
    if m:
        lines.append([float(v) for v in m.groups()] + [f(r["t"])])
    m = pat_plan.search(r["text"])
    if m:
        pts = [[float(m.group(1)), float(m.group(2))]]
        pts += [[float(a), float(b)] for a, b in re.findall(r"-> X ([-\d.]+) Y ([-\d.]+)", m.group(3))]
        plans.append({"t": f(r["t"]), "pts": pts})
hits = []
for r in events:
    m = re.search(r"HIT at X ([-\d.]+) Y ([-\d.]+) \((.*?)\)", r["text"])
    if m:
        hits.append({"t": f(r["t"]), "x": float(m.group(1)), "y": float(m.group(2)), "why": m.group(3)})
    m = re.search(r"BLOCKED \((.*?)\)", r["text"])
    if m and r["kind"] == "cmd":
        hits.append({"t": f(r["t"]), "x": f(r["x"]), "y": f(r["y"]), "why": "line blocked: " + m.group(1), "line": True})
shift = 0.0
for r in events:
    m = re.search(r"sees our HIVE ([\d.]+) in\. (further from|closer to)", r["text"])
    if m:
        shift = float(m.group(1)) * (1 if m.group(2) == "further from" else -1)

# camera looks: each "look" summary row, with the tags of the pictures before it
looks = []
tag_pat = re.compile(r"id (\d+) (.+?) at pixel ([\d.]+) ([\d.]+); margin ([\d.]+).*?-> behind ([-\d.]+) right ([-\d.]+) up ([-\d.]+) in\.(.*)")
pending = []
pending_pics = 0
look_pat = re.compile(r"^(.*?): (\d+) pictures \((\w+)\); near CELL (\d+) tags ([-\d.]+) behind ([-\d.]+) right ([-\d.]+) up; far CELL (\d+) tags ([-\d.]+) behind ([-\d.]+) right ([-\d.]+) up")
for r in rows:
    if r["kind"] == "pic":
        pending_pics += 1
    elif r["kind"] == "tag":
        m = tag_pat.search(r["text"])
        if m:
            pending.append({"id": int(m.group(1)), "cell": m.group(2), "px": float(m.group(3)), "py": float(m.group(4)),
                            "margin": float(m.group(5)), "behind": float(m.group(6)), "right": float(m.group(7)),
                            "up": float(m.group(8)), "used": "NOT USED" not in m.group(9),
                            "x": f(r["x"]), "y": f(r["y"]), "h": f(r["heading"])})
    elif r["kind"] == "look":
        m = look_pat.search(r["text"])
        if m:
            per = {}
            for tg in pending:
                d = per.setdefault(tg["id"], {"id": tg["id"], "cell": tg["cell"], "n": 0, "up": 0, "behind": 0, "right": 0,
                                              "px": 0, "py": 0, "margin": 0, "fx": 0, "fy": 0})
                hr = math.radians(tg["h"])
                d["n"] += 1
                for k in ("up", "behind", "right", "px", "py", "margin"):
                    d[k] += tg[k]
                d["fx"] += tg["x"] - tg["behind"] * math.cos(hr) + tg["right"] * math.sin(hr)
                d["fy"] += tg["y"] - tg["behind"] * math.sin(hr) - tg["right"] * math.cos(hr)
            tags = []
            for d in sorted(per.values(), key=lambda d: d["id"]):
                for k in ("up", "behind", "right", "px", "py", "margin", "fx", "fy"):
                    d[k] = round(d[k] / d["n"], 1)
                tags.append(d)
            looks.append({"t": f(r["t"]), "what": m.group(1), "pictures": int(m.group(2)), "state": m.group(3),
                          "x": f(r["x"]), "y": f(r["y"]), "h": f(r["heading"]), "tags": tags, "notes": [], "picture": None})
            pending = []
            pending_pics = 0
        elif looks and r["text"].startswith("after the look"):
            looks[-1]["notes"].append(r["text"])
        elif looks and r["text"].startswith("saved the camera picture"):
            fn = os.path.basename(r["text"].split()[-1])
            path = os.path.join(os.path.dirname(os.path.abspath(log_path)), fn)
            if os.path.exists(path):
                looks[-1]["picture"] = "data:image/png;base64," + base64.b64encode(open(path, "rb").read()).decode()
            else:
                looks[-1]["pictureMissing"] = fn
# the decisions written right after each look
for r in rows:
    if r["kind"] == "note":
        prev = [lk for lk in looks if lk["t"] <= f(r["t"]) + 1e-6]
        if prev and f(r["t"]) - prev[-1]["t"] < 1.5:
            prev[-1]["notes"].append(r["text"])

# ---------------------------------------------------------------- the summary
def count(kind, start):
    return sum(1 for r in events if r["kind"] == kind and r["text"].startswith(start))

shots = [e for e in ev if e["kind"] == "cmd" and e["text"].startswith("siphon +1.00")]
tip_notes = [e for e in ev if e["kind"] == "note" and e["text"].startswith("tip check:")]
steps = [e for e in ev if e["kind"] == "step"]
blocked = [e for e in ev if e["kind"] == "cmd" and "BLOCKED" in e["text"]]
timed = [e for e in ev if e["kind"] == "cmd" and "TIMED OUT" in e["text"]]
summary = {
    "name": name, "end": round(end_t, 1), "blue": blue,
    "init": init["text"] if init else "",
    "shots": [round(s["t"], 1) for s in shots],
    "tips": [t["text"] for t in tip_notes],
    "steps": [[round(s["t"], 1), s["text"]] for s in steps],
    "hits": len([h for h in hits if not h.get("line")]), "blocked": len(blocked), "timedOut": len(timed),
    "looks": len(looks), "emptyLooks": sum(1 for lk in looks if not lk["tags"]),
    "avgLoop": round(sum(s["loop"] for s in samples) / max(1, len(samples)), 1),
    "maxLoop": round(max([s["loop"] for s in samples] or [0]), 1),
    "maxSpeed": round(max([s["v"] for s in samples] or [0]), 0),
    "shift": shift,
}

data = {"summary": summary, "samples": samples, "events": ev, "lines": lines, "plans": plans, "hits": hits, "looks": looks,
        "legs": [[47.27, 52.53], [47.27, 91.47]], "cells": [[59, 62], [59, 82]], "blue": blue}

page = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Auto5 run report</title>
<style>
:root { --bg:#f6f6f4; --panel:#ffffff; --ink:#1d1d1f; --muted:#6b6b70; --line:#dcdcd8; --field:#ecebe6; --grid:#d9d8d2;
  --red:#d23b3b; --blue:#2f6fd0; --green:#2e9b55; --amber:#c98a12; --purple:#7a4bc4; --path:#1d1d1f; }
@media (prefers-color-scheme: dark) { :root { --bg:#151517; --panel:#1f1f22; --ink:#ececef; --muted:#9b9ba3; --line:#34343a;
  --field:#26262a; --grid:#333338; --red:#ff6b6b; --blue:#6ea2ff; --green:#4cc27a; --amber:#f0b33c; --purple:#b48cff; --path:#ececef; } }
* { box-sizing:border-box; }
body { margin:0; background:var(--bg); color:var(--ink); font:14px/1.45 system-ui, -apple-system, "Segoe UI", sans-serif; }
main { max-width:1180px; margin:0 auto; padding:20px 16px 60px; }
h1 { font-size:22px; margin:0 0 4px; } h2 { font-size:17px; margin:28px 0 10px; }
.sub { color:var(--muted); }
.cards { display:grid; grid-template-columns:repeat(auto-fit,minmax(150px,1fr)); gap:10px; margin-top:14px; }
.card { background:var(--panel); border:1px solid var(--line); border-radius:10px; padding:10px 12px; }
.card b { display:block; font-size:20px; } .card span { color:var(--muted); font-size:12px; }
.panel { background:var(--panel); border:1px solid var(--line); border-radius:10px; padding:12px; }
.replay { display:grid; grid-template-columns:minmax(0,1fr) 300px; gap:14px; }
@media (max-width:820px) { .replay { grid-template-columns:1fr; } }
#field text { fill:var(--muted); font-size:4px; } #chart text { fill:var(--muted); }
.ctrl { display:flex; gap:10px; align-items:center; margin-top:10px; }
.ctrl input[type=range] { flex:1; } button { font:inherit; padding:5px 12px; border-radius:8px; border:1px solid var(--line);
  background:var(--panel); color:var(--ink); cursor:pointer; }
.kv { display:grid; grid-template-columns:auto 1fr; gap:3px 10px; font-size:13px; } .kv div:nth-child(odd) { color:var(--muted); }
.bars { display:grid; grid-template-columns:repeat(4,1fr); gap:6px; margin-top:6px; }
.bar { height:60px; background:var(--field); border-radius:6px; position:relative; overflow:hidden; }
.bar i { position:absolute; left:0; right:0; background:var(--blue); } .bar em { position:absolute; bottom:2px; width:100%;
  text-align:center; font-style:normal; font-size:11px; color:var(--muted); }
table { width:100%; border-collapse:collapse; font-size:13px; } td, th { padding:4px 6px; border-bottom:1px solid var(--line);
  text-align:left; vertical-align:top; } th { color:var(--muted); font-weight:600; }
tr.ev { cursor:pointer; } tr.ev:hover { background:var(--field); } tr.on { background:var(--field); }
.k { font-size:11px; padding:1px 6px; border-radius:6px; border:1px solid var(--line); white-space:nowrap; }
.k-step { color:var(--purple); } .k-cmd { color:var(--muted); } .k-look { color:var(--blue); } .k-note { color:var(--amber); } .k-init { color:var(--green); }
.hot { color:var(--red); font-weight:600; }
.looks { display:grid; grid-template-columns:repeat(auto-fit,minmax(340px,1fr)); gap:12px; }
.look img { width:100%; border-radius:6px; display:block; margin:6px 0; } .look .none { padding:24px; text-align:center;
  color:var(--muted); background:var(--field); border-radius:6px; margin:6px 0; }
.chart { width:100%; height:150px; } .legend { font-size:12px; color:var(--muted); }
.legend i { display:inline-block; width:10px; height:3px; margin:0 4px 2px 10px; vertical-align:middle; }
.filter { margin:6px 0 8px; display:flex; gap:12px; flex-wrap:wrap; font-size:13px; color:var(--muted); }
</style></head><body><main>
<h1 id="title"></h1><div class="sub" id="initline"></div>
<div class="cards" id="cards"></div>

<h2>Replay: where odometry thought the robot was</h2>
<div class="replay">
  <div class="panel"><svg id="field" viewBox="-14 -14 172 172" style="width:100%;height:auto"></svg>
    <div class="ctrl"><button id="play">Play</button><input id="slider" type="range" min="0" step="0.01"><span id="clock"></span></div>
    <div class="legend">The robot square points where its front (intake) faces. <i style="background:var(--path)"></i>odometry path
      <i style="background:var(--blue)"></i>planned move <i style="background:var(--muted)"></i>drive line
      <i style="background:var(--red)"></i>hit / blocked. Circles: where the camera put each tag.</div></div>
  <div class="panel"><div class="kv" id="now"></div>
    <div style="margin-top:10px;color:var(--muted);font-size:12px">Wheel power (FL FR BL BR)</div><div class="bars" id="bars"></div>
    <div style="margin-top:10px;color:var(--muted);font-size:12px">Latest event</div><div id="lastev" style="font-size:13px"></div></div>
</div>

<h2>Speed, power and loop time</h2>
<div class="panel"><svg class="chart" id="chart" viewBox="0 0 1000 150" preserveAspectRatio="none"></svg>
  <div class="legend"><i style="background:var(--blue)"></i>speed in/s (odometry) <i style="background:var(--amber)"></i>wheel power x50
    <i style="background:var(--red)"></i>loop ms <i style="background:var(--green)"></i>flywheel RPM / 50. Shaded: shots.</div></div>

<h2>Camera looks</h2><div class="looks" id="looks"></div>

<h2>Everything that happened</h2>
<div class="filter" id="filters"></div>
<div class="panel"><table id="events"><thead><tr><th>time</th><th>kind</th><th>step</th><th>what</th></tr></thead><tbody></tbody></table></div>
</main>
<script>
const D = __DATA__;
const S = D.summary, P = D.samples;
const css = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
const fx = x => D.blue ? 144 - x : x, fy = y => D.blue ? 144 - y : y;   // our side -> field as the audience sees it
const X = x => fx(x), Y = y => 144 - fy(y);                              // to SVG (y down)
const esc = s => String(s).replace(/[&<>]/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;'}[c]));
document.getElementById('title').textContent = S.name + (S.blue ? ' (BLUE)' : ' (RED)');
document.getElementById('initline').textContent = 'At START: ' + S.init;
const cards = [[S.end + ' s', 'logged until'], [S.shots.length, 'volleys (at ' + S.shots.join(', ') + ' s)'],
  [S.tips.length ? S.tips.map(t => /NOT TIPPED/.test(t) ? 'not tipped' : /TIPPED/.test(t) ? 'tipped' : 'assumed').join(', ') : '-', 'tip checks'],
  [S.hits, 'hits (re-planned)'], [S.blocked + ' / ' + S.timedOut, 'lines blocked / timed out'],
  [S.looks + ' (' + S.emptyLooks + ' empty)', 'camera looks'], [S.maxSpeed + ' in/s', 'top speed (odometry)'],
  [S.avgLoop + ' / ' + S.maxLoop + ' ms', 'loop time avg / max'], [(S.shift >= 0 ? '+' : '') + S.shift + ' in.', 'HIVE seen vs assumed']];
document.getElementById('cards').innerHTML = cards.map(c => `<div class="card"><b>${esc(c[0])}</b><span>${esc(c[1])}</span></div>`).join('');

// ---------------------------------------------------------------- field
const svg = document.getElementById('field');
let g = '';
g += `<rect x="0" y="0" width="144" height="144" fill="${css('--field')}" stroke="${css('--ink')}" stroke-width="0.8"/>`;
for (let i = 24; i < 144; i += 24) g += `<line x1="${i}" y1="0" x2="${i}" y2="144" stroke="${css('--grid')}" stroke-width="0.3"/><line x1="0" y1="${i}" x2="144" y2="${i}" stroke="${css('--grid')}" stroke-width="0.3"/>`;
g += `<line x1="72" y1="0" x2="72" y2="144" stroke="${css('--red')}" stroke-dasharray="2 2" stroke-width="0.4"/>`;
g += `<text x="2" y="150">AUDIENCE</text><text x="2" y="-4">wall opposite the audience</text><text x="-12" y="74">RED</text><text x="146" y="74">BLUE</text>`;
const hx = 72 - 24.73, hy = 72 - 19.475;
g += `<rect x="${hx}" y="${hy}" width="49.46" height="38.95" fill="none" stroke="${css('--muted')}" stroke-dasharray="1.5 1.5" stroke-width="0.4"/>`;
for (const c of D.cells) g += `<rect x="${X(c[0]) - 6.5}" y="${Y(c[1]) - 1.5}" width="13" height="3" fill="${css(D.blue ? '--blue' : '--red')}" opacity="0.35"/>`;
for (const l of D.legs) {
  g += `<circle cx="${X(l[0])}" cy="${Y(l[1])}" r="1.4" fill="${css('--ink')}"/>`;
  if (S.shift) g += `<circle cx="${X(l[0])}" cy="${Y(l[1] + S.shift)}" r="1.4" fill="none" stroke="${css('--ink')}" stroke-width="0.5"/>`;
}
for (const l of D.lines) g += `<line x1="${X(l[0])}" y1="${Y(l[1])}" x2="${X(l[2])}" y2="${Y(l[3])}" stroke="${css('--muted')}" stroke-width="0.4" stroke-dasharray="1.2 1"/>`;
for (const p of D.plans) g += `<polyline points="${p.pts.map(q => X(q[0]) + ',' + Y(q[1])).join(' ')}" fill="none" stroke="${css('--blue')}" stroke-width="0.6" opacity="0.8"/>`;
g += `<polyline points="${P.map(s => X(s.x) + ',' + Y(s.y)).join(' ')}" fill="none" stroke="${css('--path')}" stroke-width="0.7" opacity="0.75"/>`;
for (const h of D.hits) g += `<g stroke="${css('--red')}" stroke-width="0.8"><line x1="${X(h.x) - 2}" y1="${Y(h.y) - 2}" x2="${X(h.x) + 2}" y2="${Y(h.y) + 2}"/><line x1="${X(h.x) - 2}" y1="${Y(h.y) + 2}" x2="${X(h.x) + 2}" y2="${Y(h.y) - 2}"/></g>`;
const seenTags = {};
for (const lk of D.looks) for (const t of lk.tags) (seenTags[t.id] = seenTags[t.id] || []).push(t);
for (const id in seenTags) {
  const a = seenTags[id], x = a.reduce((s, t) => s + t.fx, 0) / a.length, y = a.reduce((s, t) => s + t.fy, 0) / a.length;
  const col = a[0].cell.startsWith('RED') ? css('--red') : css('--blue');
  g += `<circle cx="${X(x)}" cy="${Y(y)}" r="1.6" fill="none" stroke="${col}" stroke-width="0.6"/><text x="${X(x) + 2}" y="${Y(y) - 2}" style="fill:${col}">${id}</text>`;
}
g += `<g id="robot"><rect x="-8.5" y="-8.5" width="17" height="17" rx="1.5" fill="${css('--amber')}" fill-opacity="0.35" stroke="${css('--amber')}" stroke-width="0.8"/>
  <line x1="0" y1="0" x2="10" y2="0" stroke="${css('--ink')}" stroke-width="1"/><circle cx="10" cy="0" r="1" fill="${css('--ink')}"/></g>
  <circle id="target" r="1.3" fill="none" stroke="${css('--green')}" stroke-width="0.6"/>`;
svg.innerHTML = g;
const robot = document.getElementById('robot'), target = document.getElementById('target');
const slider = document.getElementById('slider'), clock = document.getElementById('clock');
slider.max = S.end;
function sampleAt(t) { let lo = 0, hi = P.length - 1; while (lo < hi) { const m = (lo + hi + 1) >> 1; if (P[m].t <= t) lo = m; else hi = m - 1; } return P[lo]; }
function show(t) {
  const s = sampleAt(t); if (!s) return;
  const a = -(D.blue ? s.h + 180 : s.h);   // field heading -> SVG rotation (y down)
  robot.setAttribute('transform', `translate(${X(s.x)},${Y(s.y)}) rotate(${a})`);
  target.setAttribute('cx', X(s.tx)); target.setAttribute('cy', Y(s.ty));
  clock.textContent = t.toFixed(2) + ' s';
  const wrap = h => ((h % 360) + 540) % 360 - 180;
  document.getElementById('now').innerHTML = [['step', s.step], ['position', `X ${s.x.toFixed(1)}  Y ${s.y.toFixed(1)}`],
    ['heading', wrap(s.h).toFixed(1) + '°'], ['target', `X ${s.tx.toFixed(1)}  Y ${s.ty.toFixed(1)}`], ['off the line', s.off.toFixed(1) + ' in.'],
    ['command', `fwd ${s.cf.toFixed(2)}  right ${s.cr.toFixed(2)}  turn ${s.ct.toFixed(2)}`], ['speed', s.v + ' in/s'],
    ['flywheel', s.rpm.toFixed(0) + ' RPM'], ['intake / siphon', s.in.toFixed(2) + ' / ' + s.si.toFixed(2)], ['tag finder', s.tf],
    ['loop', s.loop.toFixed(1) + ' ms']].map(r => `<div>${r[0]}</div><div>${esc(r[1])}</div>`).join('');
  document.getElementById('bars').innerHTML = s.p.map((p, i) => {
    const h = Math.abs(p) * 50; return `<div class="bar"><i style="height:${h}%;${p >= 0 ? 'bottom:50%' : 'top:50%'};background:${p >= 0 ? css('--blue') : css('--amber')}"></i><em>${['FL','FR','BL','BR'][i]} ${p.toFixed(2)}</em></div>`; }).join('');
  let le = null; for (const e of D.events) { if (e.t <= t + 1e-6) le = e; else break; }
  document.getElementById('lastev').innerHTML = le ? `<b>${le.t.toFixed(2)} s</b> ${esc(le.kind)}: ${esc(le.text)}` : '';
  document.querySelectorAll('tr.ev').forEach(tr => tr.classList.toggle('on', +tr.dataset.t <= t && +tr.dataset.t > t - 0.6));
  const cur = document.getElementById('cursor'); if (cur) { cur.setAttribute('x1', t / S.end * 1000); cur.setAttribute('x2', t / S.end * 1000); }
}
slider.oninput = () => show(+slider.value);
let timer = null;
document.getElementById('play').onclick = function () {
  if (timer) { clearInterval(timer); timer = null; this.textContent = 'Play'; return; }
  if (+slider.value >= S.end) slider.value = 0;
  this.textContent = 'Pause';
  timer = setInterval(() => { slider.value = Math.min(S.end, +slider.value + 0.05); show(+slider.value);
    if (+slider.value >= S.end) { clearInterval(timer); timer = null; document.getElementById('play').textContent = 'Play'; } }, 50);
};

// ---------------------------------------------------------------- chart
(function () {
  const W = 1000, H = 150, tx = t => t / S.end * W;
  const poly = (key, scale, col) => `<polyline points="${P.map(s => tx(s.t).toFixed(1) + ',' + (H - Math.min(H, key(s) * scale)).toFixed(1)).join(' ')}" fill="none" stroke="${col}" stroke-width="1.2" vector-effect="non-scaling-stroke"/>`;
  let c = '';
  for (const t of S.shots) c += `<rect x="${tx(t)}" y="0" width="${tx(2.5)}" height="${H}" fill="${css('--green')}" opacity="0.12"/>`;
  for (let t = 0; t <= S.end; t += 5) c += `<line x1="${tx(t)}" y1="0" x2="${tx(t)}" y2="${H}" stroke="${css('--grid')}" vector-effect="non-scaling-stroke"/><text x="${tx(t) + 3}" y="12" style="font-size:11px">${t}s</text>`;
  c += poly(s => s.rpm / 50, 1, css('--green')) + poly(s => s.loop, 1, css('--red')) + poly(s => s.pw * 50, 1, css('--amber')) + poly(s => s.v, 1, css('--blue'));
  c += `<line id="cursor" x1="0" y1="0" x2="0" y2="${H}" stroke="${css('--ink')}" vector-effect="non-scaling-stroke"/>`;
  const ch = document.getElementById('chart'); ch.innerHTML = c;
  ch.onclick = e => { const r = ch.getBoundingClientRect(); slider.value = (e.clientX - r.left) / r.width * S.end; show(+slider.value); };
})();

// ---------------------------------------------------------------- looks
document.getElementById('looks').innerHTML = D.looks.map((lk, i) => {
  const rows = lk.tags.map(t => `<tr><td>${t.id}</td><td>${esc(t.cell)}</td><td>${t.n}</td><td>${t.up}</td><td>${t.behind}</td><td>${t.right}</td><td>${t.margin}</td></tr>`).join('');
  const pic = lk.picture ? `<img src="${lk.picture}" alt="camera picture at ${lk.t.toFixed(1)} s">`
    : lk.pictureMissing ? `<div class="none">picture ${esc(lk.pictureMissing)} was saved on the hub but is not next to the log</div>` : '';
  const notes = lk.notes.map(n => `<div style="font-size:12px;${/DOWN|GONE|NOT TIPPED|TIPPED|HIT/.test(n) ? 'font-weight:600' : ''}">${esc(n)}</div>`).join('');
  return `<div class="panel look"><b>${lk.t.toFixed(1)} s</b> &nbsp;${esc(lk.what)}<div class="sub" style="font-size:12px">${lk.pictures} pictures, ${lk.state}; robot X ${lk.x.toFixed(1)} Y ${lk.y.toFixed(1)}</div>${pic}
    ${lk.tags.length ? `<table><thead><tr><th>tag</th><th>CELL</th><th>seen</th><th>up in.</th><th>behind</th><th>right</th><th>margin</th></tr></thead><tbody>${rows}</tbody></table>`
      : '<div class="hot" style="margin:6px 0">no tags at all</div>'}${notes}</div>`;
}).join('') || '<div class="sub">No camera looks in this run.</div>';

// ---------------------------------------------------------------- events
const kinds = ['init', 'step', 'cmd', 'look', 'note'], showKind = {init:true, step:true, cmd:true, look:true, note:true};
document.getElementById('filters').innerHTML = kinds.map(k => `<label><input type="checkbox" data-k="${k}" checked> ${k}</label>`).join('');
function drawEvents() {
  document.querySelector('#events tbody').innerHTML = D.events.filter(e => showKind[e.kind]).map(e => {
    const hot = /HIT|BLOCKED|TIMED OUT|DOWN|GONE|NO tags|no free way|little room/.test(e.text);
    return `<tr class="ev" data-t="${e.t}"><td>${e.t.toFixed(2)}</td><td><span class="k k-${e.kind}">${e.kind}</span></td><td>${esc(e.step)}</td><td class="${hot ? 'hot' : ''}">${esc(e.text)}</td></tr>`; }).join('');
  document.querySelectorAll('tr.ev').forEach(tr => tr.onclick = () => { slider.value = tr.dataset.t; show(+slider.value); window.scrollTo({top: 0, behavior: 'smooth'}); });
}
document.querySelectorAll('#filters input').forEach(cb => cb.onchange = () => { showKind[cb.dataset.k] = cb.checked; drawEvents(); });
drawEvents();
slider.value = 0; show(0);
</script></body></html>"""

out = page.replace("__DATA__", json.dumps(data, separators=(",", ":")).replace("</", "<\\/"))
open(out_path, "w", encoding="utf-8").write(out)
print("wrote", out_path, "samples", len(samples), "events", len(ev), "looks", len(looks), "hits", len(hits),
      "pictures", sum(1 for lk in looks if lk["picture"]))
