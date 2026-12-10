#!/usr/bin/env python3
"""Builds the Auto6 driver quick card (TeamCode/AUTO6_QUICK_CARD.png).

Writes the card as HTML, then screenshots it with Playwright (needs node + the playwright package):
    python3 doc/auto6-card/make_card.py /tmp/card.html /tmp/card.png
The repo copy was then shrunk to 128 colours with Pillow (quantize, optimize) to about 215 KB.
Change the text in HTML below when Auto6's buttons or screens change, and keep AUTO6_MANUAL.md in step.
"""
import subprocess, sys, os

OUT_HTML = sys.argv[1]
OUT_PNG = sys.argv[2]

S = 3.2          # px per inch on the field drawing
M = 26           # margin around the field (labels)
F = 144 * S      # field size in px

def fx(x): return M + x * S
def fy(y): return M + (144 - y) * S   # y = inches from the audience wall (bottom)

RED = "#d62828"
BLUE = "#1d4ed8"
INK = "#1f2937"

def robot(x, y, front, color, label, sub):
    """17 x 17 in. robot; front = 'down' or 'up' (the wall its intake touches)."""
    h = 8.5 * S
    cx, cy = fx(x), fy(y)
    parts = [f'<rect x="{cx-h:.1f}" y="{cy-h:.1f}" width="{2*h:.1f}" height="{2*h:.1f}" rx="4" fill="{color}" fill-opacity="0.18" stroke="{color}" stroke-width="2.5"/>']
    # intake bar on the wall side
    by = cy + h - 5 if front == "down" else cy - h
    parts.append(f'<rect x="{cx-h+3:.1f}" y="{by:.1f}" width="{2*h-6:.1f}" height="5" fill="{color}"/>')
    # camera / launcher dot on the back (towards the HIVE)
    dy = cy - h + 8 if front == "down" else cy + h - 8
    parts.append(f'<circle cx="{cx:.1f}" cy="{dy:.1f}" r="4.5" fill="{INK}"/>')
    # label outside the field edge side
    ty = cy - h - 8 if front == "up" else cy + h + 17
    ty = cy + h + 16 if front == "up" else cy - h - 7
    parts.append(f'<text x="{cx:.1f}" y="{ty:.1f}" text-anchor="middle" font-size="13" font-weight="700" fill="{color}">{label}</text>')
    parts.append(f'<text x="{cx:.1f}" y="{ty + (14 if front == "up" else -14):.1f}" text-anchor="middle" font-size="11.5" fill="{INK}">{sub}</text>')
    return "\n".join(parts)

def cell(x, y, color, name):
    w, hh = 12 * S, 9 * S
    cx, cy = fx(x), fy(y)
    return (f'<rect x="{cx-w/2:.1f}" y="{cy-hh/2:.1f}" width="{w:.1f}" height="{hh:.1f}" rx="3" fill="{color}" fill-opacity="0.85"/>'
            f'<text x="{cx:.1f}" y="{cy+4.5:.1f}" text-anchor="middle" font-size="12" font-weight="700" fill="white">{name}</text>')

def field_svg():
    W = F + 2 * M
    p = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W+8:.0f}" height="{W+4:.0f}" viewBox="0 0 {W+8:.0f} {W+4:.0f}" font-family="Inter, DejaVu Sans, sans-serif">']
    p.append(f'<rect x="{M}" y="{M}" width="{F}" height="{F}" fill="#f3f4f6" stroke="{INK}" stroke-width="2"/>')
    for i in range(1, 6):
        p.append(f'<line x1="{fx(24*i):.1f}" y1="{M}" x2="{fx(24*i):.1f}" y2="{M+F}" stroke="#cbd5e1" stroke-width="1"/>')
        p.append(f'<line x1="{M}" y1="{fy(24*i):.1f}" x2="{M+F}" y2="{fy(24*i):.1f}" stroke="#cbd5e1" stroke-width="1"/>')
    # walls
    p.append(f'<rect x="{M-9}" y="{M}" width="9" height="{F}" fill="{RED}"/>')
    p.append(f'<rect x="{M+F}" y="{M}" width="9" height="{F}" fill="{BLUE}"/>')
    p.append(f'<text x="{M-14}" y="{M+F/2}" transform="rotate(-90 {M-14} {M+F/2})" text-anchor="middle" font-size="13" font-weight="700" fill="{RED}">RED WALL</text>')
    p.append(f'<text x="{M+F+21}" y="{M+F/2}" transform="rotate(90 {M+F+21} {M+F/2})" text-anchor="middle" font-size="13" font-weight="700" fill="{BLUE}">BLUE WALL</text>')
    p.append(f'<text x="{M+F/2}" y="{M+F+20}" text-anchor="middle" font-size="13" font-weight="700" fill="{INK}">AUDIENCE (drivers look from here)</text>')
    p.append(f'<text x="{M+F/2}" y="{M-9}" text-anchor="middle" font-size="12" fill="#6b7280">wall opposite the audience</text>')
    # tile names
    for i, c in enumerate("ABCDEF"):
        p.append(f'<text x="{fx(24*i+12):.1f}" y="{M+F-5}" text-anchor="middle" font-size="10" fill="#94a3b8">{c}</text>')
    for r in range(6):
        p.append(f'<text x="{M+5}" y="{fy(24*r+12)+4:.1f}" font-size="10" fill="#94a3b8">{r+1}</text>')
    # HIVE frame and CELLs
    p.append(f'<rect x="{fx(47.27):.1f}" y="{fy(91.47):.1f}" width="{(96.73-47.27)*S:.1f}" height="{(91.47-52.53)*S:.1f}" rx="5" fill="none" stroke="#6b7280" stroke-width="2" stroke-dasharray="6 4"/>')
    p.append(f'<text x="{fx(72):.1f}" y="{fy(72)+4:.1f}" text-anchor="middle" font-size="13" font-weight="800" fill="#6b7280">HIVE</text>')
    p.append(cell(59, 62, RED, "near"))
    p.append(cell(59, 82, RED, "far"))
    p.append(cell(85, 82, BLUE, "near"))
    p.append(cell(85, 62, BLUE, "far"))
    # start spots
    p.append(robot(60, 8.5, "down", RED, "RED NEAR", "C1 · dpad ▼"))
    p.append(robot(62, 135.5, "up", RED, "RED FAR", "C6 · dpad ▲"))
    p.append(robot(84, 135.5, "up", BLUE, "BLUE NEAR", "D6 · dpad ▼"))
    p.append(robot(82, 8.5, "down", BLUE, "BLUE FAR", "D1 · dpad ▲"))
    p.append('</svg>')
    return "\n".join(p)

def tri(cx, cy, r, fill="none", stroke=INK, sw=3):
    return f'<polygon points="{cx},{cy-r} {cx-r*0.92},{cy+r*0.62} {cx+r*0.92},{cy+r*0.62}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}" stroke-linejoin="round"/>'

def gamepad_svg():
    W, H = 980, 326
    s, tx, ty = 0.78, 92.2, 30.0          # the pad is drawn in its own numbers, then shrunk into the middle
    def T(x, y): return (tx + s * x, ty + s * y)
    p = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" font-family="Inter, DejaVu Sans, sans-serif">']
    p.append(f'<g transform="translate({tx} {ty}) scale({s})">')
    p.append('<path d="M330 70 Q500 45 670 70 Q760 80 790 170 Q815 260 760 285 Q715 300 680 240 Q650 200 600 200 L400 200 Q350 200 320 240 Q285 300 240 285 Q185 260 210 170 Q240 80 330 70 Z" fill="#e5e7eb" stroke="#374151" stroke-width="3.5"/>')
    dx, dy = 330, 140
    p.append(f'<path d="M{dx-13} {dy-45} h26 v32 h32 v26 h-32 v32 h-26 v-32 h-32 v-26 h32 Z" fill="#374151"/>')
    p.append(f'<polygon points="{dx},{dy-40} {dx-8},{dy-27} {dx+8},{dy-27}" fill="white"/>')
    p.append(f'<polygon points="{dx},{dy+40} {dx-8},{dy+27} {dx+8},{dy+27}" fill="white"/>')
    bx, by = 670, 140
    pos = {"tri": (bx, by-42), "cir": (bx+42, by), "crs": (bx, by+42), "sq": (bx-42, by)}
    for k, (x, y) in pos.items():
        p.append(f'<circle cx="{x}" cy="{y}" r="19" fill="#111827"/>')
    x, y = pos["tri"]; p.append(tri(x, y+1, 10, stroke="white", sw=2.5))
    x, y = pos["cir"]; p.append(f'<circle cx="{x}" cy="{y}" r="9" fill="none" stroke="white" stroke-width="2.5"/>')
    x, y = pos["crs"]; p.append(f'<path d="M{x-8} {y-8} L{x+8} {y+8} M{x+8} {y-8} L{x-8} {y+8}" stroke="white" stroke-width="2.5"/>')
    x, y = pos["sq"]; p.append(f'<rect x="{x-8}" y="{y-8}" width="16" height="16" fill="none" stroke="white" stroke-width="2.5"/>')
    p.append('</g>')

    def callout(px, py, x2, y2, anchor, title, color, sub):
        x1, y1 = T(px, py)
        out = [f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2}" y2="{y2}" stroke="#6b7280" stroke-width="1.5"/>',
               f'<circle cx="{x1:.1f}" cy="{y1:.1f}" r="3" fill="#6b7280"/>']
        tx2 = x2 + (8 if anchor == "start" else -8)
        out.append(f'<text x="{tx2}" y="{y2+2}" text-anchor="{anchor}" font-size="22" font-weight="800" fill="{color}">{title}</text>')
        out.append(f'<text x="{tx2}" y="{y2+24}" text-anchor="{anchor}" font-size="16" fill="{INK}">{sub}</text>')
        return "\n".join(out)

    p.append(callout(dx, dy-40, 236, 48, "end", "▲ FAR-WALL spot", INK, "dpad up · red C6 / blue D1"))
    p.append(callout(dx, dy+40, 236, 250, "end", "▼ NEAR-WALL spot", INK, "dpad down · red C1 / blue D6"))
    p.append(callout(pos["tri"][0], pos["tri"][1]-19, 745, 40, "start", "TRIANGLE = BLUE", BLUE, "alliance"))
    p.append(callout(pos["cir"][0]+19, pos["cir"][1], 760, 140, "start", "CIRCLE = RED", RED, "alliance"))
    p.append(callout(pos["crs"][0]+14, pos["crs"][1]+13, 722, 216, "start", "CROSS (X) = position", "#0f766e", "by WHEELS ↔ PINPOINT"))
    sx, sy = T(pos["sq"][0], pos["sq"][1] + 19)
    p.append(f'<polyline points="{sx:.1f},{sy:.1f} {sx:.1f},292 745,292" fill="none" stroke="#6b7280" stroke-width="1.5"/>')
    p.append(f'<circle cx="{sx:.1f}" cy="{sy:.1f}" r="3" fill="#6b7280"/>')
    p.append('<text x="753" y="290" font-size="22" font-weight="800" fill="#7c3aed">SQUARE = CELL up</text>')
    p.append(f'<text x="753" y="312" font-size="16" fill="{INK}">CAMERA → NEAR → FAR</text>')
    p.append('</svg>')
    return "\n".join(p)

HTML = f"""<!DOCTYPE html>
<html><head><meta charset="utf-8"><title>Auto6 driver quick card</title>
<style>
  * {{ box-sizing: border-box; }}
  body {{ margin: 0; background: white; font-family: Inter, 'DejaVu Sans', sans-serif; color: {INK}; }}
  .card {{ width: 1080px; padding: 26px 30px 22px; }}
  .head {{ display: flex; justify-content: space-between; align-items: baseline; border-bottom: 4px solid {INK}; padding-bottom: 10px; margin-bottom: 16px; }}
  .head h1 {{ margin: 0; font-size: 38px; letter-spacing: 0.5px; }}
  .head .sub {{ font-size: 17px; color: #4b5563; text-align: right; }}
  .step {{ display: flex; gap: 14px; margin: 10px 0; }}
  .num {{ flex: 0 0 46px; height: 46px; border-radius: 50%; background: {INK}; color: white; font-size: 26px; font-weight: 800; display: flex; align-items: center; justify-content: center; }}
  .step h2 {{ margin: 4px 0 4px; font-size: 25px; }}
  .step p, .step li {{ margin: 3px 0; font-size: 18px; line-height: 1.35; }}
  .step ul {{ margin: 2px 0 0; padding-left: 20px; }}
  .top {{ display: flex; gap: 18px; align-items: flex-start; }}
  .top .left {{ flex: 0 0 auto; }}
  .top .right {{ flex: 1; }}
  .box {{ background: #f9fafb; border: 2px solid #e5e7eb; border-radius: 12px; padding: 10px 14px; }}
  .key {{ font-size: 15px; color: #4b5563; margin-top: 4px; line-height: 1.4; }}
  .screen {{ font-family: 'JetBrains Mono', 'DejaVu Sans Mono', monospace; background: #0f172a; color: #e2e8f0; border-radius: 10px; padding: 12px 14px; font-size: 15.5px; line-height: 1.55; white-space: pre; }}
  .screen .hl {{ background: #fde047; color: #111827; font-weight: 700; padding: 0 3px; border-radius: 3px; }}
  .screen .dim {{ color: #64748b; }}
  .checks {{ display: grid; grid-template-columns: auto 1fr; gap: 6px 10px; font-size: 18px; margin-top: 10px; }}
  .checks b {{ white-space: nowrap; }}
  .go {{ display: flex; gap: 14px; align-items: center; background: #dcfce7; border: 2px solid #16a34a; border-radius: 12px; padding: 12px 16px; margin-top: 12px; }}
  .go .num {{ background: #16a34a; }}
  .go h2 {{ margin: 0; font-size: 25px; }}
  .go p {{ margin: 2px 0 0; font-size: 18px; }}
  .foot {{ margin-top: 12px; font-size: 14px; color: #6b7280; display: flex; justify-content: space-between; }}
  .red {{ color: {RED}; font-weight: 800; }} .blue {{ color: {BLUE}; font-weight: 800; }}
</style></head>
<body><div class="card">
  <div class="head">
    <h1>AUTO6 LIMELIGHT · DRIVER CARD</h1>
    <div class="sub">FTC 33498 · 1 minute<br>Driver Hub: <b>Auto6 Limelight</b></div>
  </div>

  <div class="top">
    <div class="left">{field_svg()}
      <div class="key">▬ intake (front) touches the wall · ● camera + launcher face the HIVE<br>
      <b>near / far</b> on the HIVE = our CELLs (pick with SQUARE)</div>
    </div>
    <div class="right">
      <div class="step"><div class="num">1</div><div>
        <h2>Place the robot</h2>
        <ul>
          <li>On one of the 4 start tiles in the map.</li>
          <li><b>Intake flat against the wall</b>, square to it.</li>
          <li>Camera + launcher <b>face our HIVE</b>.</li>
          <li>Launcher <b>pointed straight back at the CELL</b> (the turret stays where you put it).</li>
          <li><b>It shoots the first 4 from exactly here</b>: no aiming first.</li>
          <li><b>4 POLLEN</b> loaded.</li>
        </ul>
      </div></div>
      <div class="step"><div class="num">2</div><div>
        <h2>INIT</h2>
        <p>Driver Hub: AUTONOMOUS ▸ <b>Auto6 Limelight</b> ▸ <b>INIT</b>.</p>
        <p><b>Hands off the robot for 1 second</b> (sensors calibrate).</p>
      </div></div>
      <div class="step"><div class="num">3</div><div>
        <h2>Pick on the gamepad</h2>
        <p>Alliance, start spot, which CELL is up, and wheel encoders or Pinpoint (below). Default: <span class="red">RED</span>, NEAR-WALL, CAMERA, WHEELS.</p>
      </div></div>
    </div>
  </div>

  <div class="box" style="margin-top:6px; padding:6px 4px">{gamepad_svg()}</div>

  <div class="step" style="margin-top:12px"><div class="num">4</div><div style="flex:1">
    <h2>Check the Driver Hub screen</h2>
    <div class="screen"><span class="hl">&gt;&gt; RED  |  NEAR-WALL SPOT C1  |  NEAR CELL UP &lt;&lt;</span>   <span class="dim">&lt;- A: matches the field?</span>
<span class="dim"> +WALL OPPOSITE AUDIENCE--+</span>
<span class="dim">R|        ddddhhhh        |B</span>
<span class="dim">R|        UUUUhhhh        |B</span>   <span class="dim">&lt;- B: map: robot where it really is?</span>
<span class="dim">R| G       .v             |B</span>
<span class="dim"> +--------AUDIENCE--------+</span>
SHOOT: it sees 3 of the near CELL's 4 tags: <span class="hl">it will shoot</span>    <span class="dim">&lt;- C</span>
Camera : <span class="hl">OK</span>: RED AUDIENCE straight behind ...         <span class="dim">&lt;- C</span>
Up : near 3 tags 30.6 in. up | ... -&gt; <span class="hl">NEAR CELL UP</span>    <span class="dim">&lt;- D</span>
Odometry : <span class="hl">WHEEL ENCODERS</span> + hub IMU (the CROSS pick) ...  <span class="dim">&lt;- E</span></div>
    <div class="checks">
      <b>A, B</b><span>Alliance, tile and robot on the map match the field. If not: fix with CIRCLE / TRIANGLE / dpad.</span>
      <b>C</b><span>SHOOT says <b>it will shoot</b>, Camera starts with <b>OK</b>. <b>!! NO tag</b>: it will NOT shoot a CELL it can't see: turn the robot's back to the CELL that is up. A <b>WARNING</b>: check the alliance and the tile.</span>
      <b>D</b><span>Says <b>CAN'T TELL</b> or the wrong CELL: press <b>SQUARE</b> until it shows the CELL that is really up.</span>
      <b>E</b><span><b>WHEEL ENCODERS</b> unless you pressed CROSS (X) for the Pinpoint: then it should say <b>PINPOINT READY</b>.</span>
    </div>
  </div></div>

  <div class="go"><div class="num">5</div><div>
    <h2>Press ▶ START, hands off.</h2>
    <p>It shoots, collects the GARDEN, shoots again, then parks (or backs off the wall), all by itself. <b>■ STOP</b> stops it at any time. TeleOp is selected for you afterwards.</p>
  </div></div>

  <div class="foot"><span>Full manual: TeamCode/AUTO6_MANUAL.md</span><span>Auto6 · 2026-12-08</span></div>
</div></body></html>
"""

with open(OUT_HTML, "w") as f:
    f.write(HTML)

JS = f"""
const {{ chromium }} = require('playwright');
(async () => {{
  const b = await chromium.launch();
  const pg = await b.newPage({{ viewport: {{ width: 1080, height: 1000 }}, deviceScaleFactor: 2 }});
  await pg.goto('file://{os.path.abspath(OUT_HTML)}');
  await pg.waitForTimeout(300);
  const el = await pg.$('.card');
  await el.screenshot({{ path: '{os.path.abspath(OUT_PNG)}' }});
  await b.close();
}})();
"""
js_path = os.path.join(os.path.dirname(os.path.abspath(OUT_HTML)), "shot.js")
with open(js_path, "w") as f:
    f.write(JS)
subprocess.run(["node", js_path], check=True)
print("wrote", OUT_PNG)
