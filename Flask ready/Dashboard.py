#!/usr/bin/env python3
"""
Flask dashboard for the AI vacuum robot. Run it on the Pi next to dash_publish.py:

    python3 dashboard.py                # live data from the SLAM script
    python3 dashboard.py --demo         # fake data with a visible DEMO banner (to test the layout)
    python3 dashboard.py --port=8080    # another port (default 5000)
    python3 dashboard.py --allow-start  # also show Start route / Fresh map buttons (Stop is always there)

Then open  http://<pi-ip>:5000  on any laptop or phone on the same Wi-Fi (find the IP with: hostname -I).

It only READS the files written by SLAMv3_dash.py (dash_data/) and never talks to the robot hardware,
so it cannot disturb the lidar or the Uno. Readings that are not available show "not connected".
"""
import csv
import io
import json
import math
import re
import sys
import time
from pathlib import Path

import numpy as np
from flask import Flask, Response, abort, jsonify, request, send_from_directory
from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
DATA = HERE / "dash_data"
MAPS_DIR = HERE                       # the SLAM script saves map_odo_<stamp>.png here when it exits
OFFLINE_AFTER_S = 5
EXTRA_STALE_S = 15

args = sys.argv[1:]
DEMO = "--demo" in args
ALLOW_START = "--allow-start" in args
PORT = next((int(a.split("=")[1]) for a in args if a.startswith("--port=")), 5000)

app = Flask(__name__)
SAVED_RE = re.compile(r"^map_(odo|lidar)_(\d{8})_(\d{6})\.png$")


# ---------------------------------------------------------------- demo data (clearly labelled)
DEMO_ROUTE = [[1000, 0], [1000, 600], [300, 600], [300, 0], [0, 0]]
DEMO_T0 = time.time()


def _demo_map(seed):
    rng = np.random.default_rng(seed)
    a = np.full((500, 500), 127, np.uint8)
    a[120:380, 100:400] = 255
    a[120:123, 100:400] = a[377:380, 100:400] = 0
    a[120:380, 100:103] = a[120:380, 397:400] = 0
    a[200:240, 300:340] = 0                      # a table
    a[300:330, 130:150] = 0                      # a chair
    a[rng.random(a.shape) < 0.0003] = 0
    return a


def _demo_png(seed):
    buf = io.BytesIO()
    Image.fromarray(_demo_map(seed)).save(buf, "PNG")
    return buf.getvalue()


def demo_status():
    t = (time.time() - DEMO_T0) % 80.0
    pts = [[0, 0]] + DEMO_ROUTE
    seg = np.array([math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1)])
    total = seg.sum()
    s = min(t / 70.0, 1.0) * total
    trail, acc, cur = [], 0.0, 0
    for i, L in enumerate(seg):
        if s >= acc + L:
            acc += L
            cur = i + 1
        else:
            break
    def at(sd):
        a = 0.0
        for i, L in enumerate(seg):
            if sd <= a + L or i == len(seg) - 1:
                f = (sd - a) / L if L else 0
                return [pts[i][0] + f * (pts[i + 1][0] - pts[i][0]), pts[i][1] + f * (pts[i + 1][1] - pts[i][1])]
            a += L
    ideal = [at(x) for x in np.linspace(0, s, 60)]
    drift = lambda p, k: [p[0] * math.cos(k) - p[1] * math.sin(k), p[0] * math.sin(k) + p[1] * math.cos(k)]
    raw = [[round(q[0]), round(q[1])] for q in (drift(p, 0.035 * i / 60) for i, p in enumerate(ideal))]
    slam = [[round(p[0] + 8 * math.sin(i / 3)), round(p[1] + 8 * math.cos(i / 4))] for i, p in enumerate(ideal)]
    px, py = (slam[-1] if slam else [0, 0])
    span = 4000.0
    done = min(cur, len(DEMO_ROUTE))
    state = "route finished" if done == len(DEMO_ROUTE) else "following route"
    now = time.time()
    return {
        "ts": now, "map_ts": now, "state": state, "area": "demo", "speed": "fast", "map_m": 4,
        "uptime": int(now - DEMO_T0),
        "dot": {"x": round(50 - py / span * 100, 2), "y": round(70 - px / span * 100, 2)},
        "pose": {"raw": {"dist": round(math.hypot(*(raw[-1] if raw else [0, 0])), 1), "th": round(s / total * 90 + 3, 1)},
                 "slam": {"dist": round(math.hypot(px, py), 1), "th": round(s / total * 90, 1)}},
        "route": {"done": done, "total": len(DEMO_ROUTE), "points": DEMO_ROUTE},
        "trail": {"raw": raw, "slam": slam},
    }


def demo_extra():
    return {"ts": time.time(), "floor": "marble", "floor_conf": 0.94, "suction_pct": 30,
            "ir": {"FRONT_L": False, "FRONT_R": False, "LEFT": int(time.time()) % 6 < 2, "RIGHT": False}}


# ---------------------------------------------------------------- helpers
def read_json(path):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return None


_free_cache = {"mtime": None, "val": None}


def free_area_m2(map_m):
    """Rough mapped free floor area: pixels the SLAM map calls free, times the pixel size."""
    try:
        p = DATA / "map_odo.png"
        mt = p.stat().st_mtime
        if _free_cache["mtime"] != mt:
            arr = np.asarray(Image.open(p).convert("L"))
            px_m = map_m / arr.shape[0]
            _free_cache.update(mtime=mt, val=round(float((arr > 242).sum()) * px_m * px_m, 1))
        return _free_cache["val"]
    except Exception:
        return None


# ---------------------------------------------------------------- API
@app.route("/api/status")
def api_status():
    now = time.time()
    if DEMO:
        st, ex = demo_status(), demo_extra()
    else:
        st, ex = read_json(DATA / "status.json"), read_json(DATA / "extra.json")
    online = bool(st) and now - st.get("ts", 0) < OFFLINE_AFTER_S
    if ex and now - ex.get("ts", 0) > EXTRA_STALE_S and not DEMO:
        ex = None                        # a reading nobody refreshed is not shown as current
    return jsonify({
        "online": online or DEMO, "demo": DEMO, "allow_start": ALLOW_START, "server_ts": now,
        "status": st, "extra": ex,
        "free_m2": None if DEMO else (free_area_m2(st["map_m"]) if st else None),
    })


@app.route("/map/<kind>.png")
def api_map(kind):
    if kind not in ("odo", "lidar"):
        abort(404)
    if DEMO:
        return Response(_demo_png(1 if kind == "odo" else 2), mimetype="image/png",
                        headers={"Cache-Control": "no-store"})
    p = DATA / f"map_{kind}.png"
    if not p.exists():
        abort(404)
    return Response(p.read_bytes(), mimetype="image/png", headers={"Cache-Control": "no-store"})


@app.route("/api/history")
def api_history():
    maps = {}
    for f in MAPS_DIR.glob("map_*.png"):
        m = SAVED_RE.match(f.name)
        if m:
            maps.setdefault(m.group(2) + "_" + m.group(3), {})[m.group(1)] = f.name
    items = [{"stamp": k, **v} for k, v in sorted(maps.items(), reverse=True)][:12]
    sessions = []
    try:
        with open(DATA / "sessions.csv", newline="") as f:
            sessions = list(csv.DictReader(f))[-15:][::-1]
    except OSError:
        pass
    if DEMO:
        items, sessions = [], [{"started": "2026-11-28 15:02:11", "ended": "2026-11-28 15:06:40", "area": "home",
                                "speed": "fast", "waypoints_reached": "7", "waypoints_total": "7",
                                "final_dist_raw_mm": "412", "final_dist_slam_mm": "398", "map_stamp": "demo"}]
    return jsonify({"maps": items, "sessions": sessions})


@app.route("/saved/<name>")
def api_saved(name):
    if not SAVED_RE.match(name):
        abort(404)
    return send_from_directory(MAPS_DIR, name)


@app.route("/api/command", methods=["POST"])
def api_command():
    cmd = (request.get_json(silent=True) or {}).get("cmd", "")
    if cmd not in ("x", "g", "e"):
        abort(400)
    if cmd in ("g", "e") and not ALLOW_START:
        abort(403)                       # starting the robot from the web is off unless --allow-start
    if DEMO:
        return jsonify({"ok": True, "demo": True})
    DATA.mkdir(exist_ok=True)
    tmp = DATA / "command.tmp"
    tmp.write_text(cmd)
    tmp.replace(DATA / "command.txt")
    return jsonify({"ok": True})


@app.route("/")
def index():
    return Response(PAGE, mimetype="text/html")


# ---------------------------------------------------------------- page
PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Vacuum Robot Dashboard</title>
<style>
:root{--bg:#0d1117;--card:#161b22;--line:#262d36;--text:#e6edf3;--muted:#8b98a5;--accent:#2dd4bf;
--odo:#fb923c;--slam:#4ade80;--plan:#60a5fa;--bad:#f87171;--warn:#fbbf24;--chip:#1f2630}
[data-theme=light]{--bg:#f3f5f8;--card:#fff;--line:#dde2e8;--text:#17202a;--muted:#5d6b7a;--accent:#0f9d8f;
--odo:#d9730d;--slam:#1f9d4d;--plan:#2563eb;--bad:#d93f3f;--warn:#b7791f;--chip:#eef1f5}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--text);font:15px/1.4 system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
header{display:flex;flex-wrap:wrap;gap:12px;align-items:center;padding:14px 20px;border-bottom:1px solid var(--line)}
h1{font-size:18px;margin:0;font-weight:650;letter-spacing:.2px}
.sub{color:var(--muted);font-size:13px}
.sp{flex:1}
.pill{display:inline-flex;align-items:center;gap:8px;padding:5px 12px;border-radius:99px;background:var(--chip);font-weight:600;font-size:13px}
.dotl{width:9px;height:9px;border-radius:50%;background:var(--muted)}
.on .dotl{background:var(--slam);box-shadow:0 0 0 3px #4ade8033}
.off .dotl{background:var(--bad)}
button{font:inherit;color:var(--text);background:var(--chip);border:1px solid var(--line);border-radius:8px;padding:6px 12px;cursor:pointer}
button:hover{border-color:var(--accent)}
button.stop{background:#b42318;border-color:#b42318;color:#fff;font-weight:700}
#banner{display:none;background:var(--warn);color:#111;text-align:center;font-weight:700;padding:6px;letter-spacing:.5px}
main{display:grid;grid-template-columns:repeat(12,1fr);gap:14px;padding:16px 20px;max-width:1400px;margin:0 auto}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:14px 16px;min-width:0}
.card h2{margin:0 0 10px;font-size:12px;text-transform:uppercase;letter-spacing:.8px;color:var(--muted);font-weight:650}
.c6{grid-column:span 6}.c4{grid-column:span 4}.c3{grid-column:span 3}.c12{grid-column:span 12}.c8{grid-column:span 8}
@media(max-width:1000px){.c6,.c4,.c3,.c8{grid-column:span 12}}
@media(min-width:601px) and (max-width:1000px){.c3,.c4{grid-column:span 6}}
.mapbox{position:relative;width:100%;aspect-ratio:1;background:#000;border-radius:8px;overflow:hidden}
.mapbox img{width:100%;height:100%;display:block;image-rendering:pixelated}
.rdot{position:absolute;width:12px;height:12px;border-radius:50%;background:#ef4444;border:2px solid #fff;transform:translate(-50%,-50%);display:none}
.nomap{position:absolute;inset:0;display:flex;align-items:center;justify-content:center;color:#8b98a5;text-align:center;padding:20px}
table{width:100%;border-collapse:collapse}
td,th{padding:5px 6px;text-align:right;border-bottom:1px solid var(--line);font-variant-numeric:tabular-nums}
th{color:var(--muted);font-weight:600;font-size:12px}
td:first-child,th:first-child{text-align:left}
.big{font-size:26px;font-weight:700;font-variant-numeric:tabular-nums}
.muted{color:var(--muted)}
.bar{height:12px;background:var(--chip);border-radius:99px;overflow:hidden;margin:8px 0}
.bar>i{display:block;height:100%;background:var(--accent);width:0;transition:width .5s}
.chips{display:flex;flex-wrap:wrap;gap:6px}
.chip{padding:3px 10px;border-radius:99px;background:var(--chip);font-size:13px;border:1px solid var(--line)}
.chip.ok{background:var(--accent);color:#04201c;border-color:var(--accent);font-weight:600}
.chip.hit{background:var(--bad);color:#fff;border-color:var(--bad);font-weight:600}
.kv{display:flex;justify-content:space-between;padding:6px 0;border-bottom:1px solid var(--line)}
.kv:last-child{border:0}
canvas{width:100%;display:block;border-radius:8px;background:var(--bg)}
.legend{display:flex;gap:14px;flex-wrap:wrap;font-size:13px;margin-top:8px}
.legend i{display:inline-block;width:18px;height:3px;vertical-align:middle;margin-right:6px;border-radius:2px}
.thumbs{display:grid;grid-template-columns:repeat(auto-fill,minmax(130px,1fr));gap:10px}
.thumbs figure{margin:0}.thumbs img{width:100%;aspect-ratio:1;object-fit:cover;border-radius:6px;background:#000}
.thumbs figcaption{font-size:12px;color:var(--muted)}
.scroll{overflow-x:auto}
</style></head><body data-theme="dark">
<div id="banner">DEMO DATA &mdash; not from the robot</div>
<header>
  <div><h1>AI-Powered Autonomous Vacuum Cleaner</h1><div class="sub">Live dashboard &middot; adaptive floor mapping (lidar + odometry SLAM)</div></div>
  <div class="sp"></div>
  <span id="pill" class="pill off"><span class="dotl"></span><span id="pilltxt">Connecting&hellip;</span></span>
  <span class="sub" id="clock"></span>
  <button id="theme" title="Switch dark / light (light looks better on white slides)">Light / dark</button>
</header>
<main>
  <section class="card c6"><h2>Lidar + odometry map</h2>
    <div class="mapbox"><img id="mapodo" alt=""><div class="rdot" id="rdot"></div>
    <div class="nomap" id="nomap">No map yet. Start SLAMv3_dash.py on the robot.</div></div>
    <div class="sub" style="margin-top:6px">Red dot = robot position. Free floor is light, walls dark, unknown grey.</div></section>
  <section class="card c6"><h2>Lidar-only map (baseline)</h2>
    <div class="mapbox"><img id="maplid" alt=""></div>
    <div class="sub" style="margin-top:6px">Same scans without wheel odometry, shown for comparison.</div></section>

  <section class="card c4"><h2>Pose since start mark</h2>
    <table><tr><th></th><th>Distance</th><th>Heading</th></tr>
    <tr><td style="color:var(--odo)">Raw odometry</td><td id="rd">&ndash;</td><td id="rt">&ndash;</td></tr>
    <tr><td style="color:var(--slam)">SLAM</td><td id="sd">&ndash;</td><td id="st">&ndash;</td></tr>
    <tr><td class="muted">Difference</td><td id="dd">&ndash;</td><td id="dt">&ndash;</td></tr></table>
    <div class="sub" style="margin-top:8px">A growing heading difference means wheel slip or a lost scan match.</div></section>

  <section class="card c4"><h2>Route progress</h2>
    <div class="big"><span id="wpd">&ndash;</span> <span class="muted" style="font-size:16px">of <span id="wpt">&ndash;</span> waypoints</span></div>
    <div class="bar"><i id="wpbar"></i></div>
    <div class="chips" id="wpchips"></div>
    <div class="kv" style="margin-top:10px"><span class="muted">State</span><b id="state">&ndash;</b></div>
    <div class="kv"><span class="muted">Area / speed</span><b id="area">&ndash;</b></div>
    <div class="kv"><span class="muted">Script running for</span><b id="uptime">&ndash;</b></div></section>

  <section class="card c4"><h2>Sensors &amp; cleaning</h2>
    <div class="kv"><span class="muted">IR wall sensors</span><span class="chips" id="ir"><span class="muted">not connected</span></span></div>
    <div class="kv"><span class="muted">Floor type</span><b id="floor">not connected</b></div>
    <div class="kv"><span class="muted">Suction</span><b id="suction">not connected</b></div>
    <div class="kv"><span class="muted">Battery</span><b id="battery">not connected</b></div>
    <div class="kv"><span class="muted">Mapped free area (approx.)</span><b id="free">&ndash;</b></div></section>

  <section class="card c8"><h2>Planned route vs path taken</h2>
    <canvas id="path" width="900" height="460"></canvas>
    <div class="legend"><span><i style="background:var(--plan)"></i>Planned route</span>
    <span><i style="background:var(--odo)"></i>Raw odometry</span><span><i style="background:var(--slam)"></i>SLAM</span>
    <span class="muted">Up = forward, left = left of the start pose</span></div></section>

  <section class="card c4"><h2>Controls</h2>
    <button class="stop" id="bstop" style="width:100%;padding:12px;font-size:16px">STOP robot</button>
    <div id="startbtns" style="display:none;margin-top:10px;gap:8px;flex-wrap:wrap">
      <button id="bgo">Start route</button><button id="bfresh">Fresh map</button></div>
    <div class="sub" id="ctlnote" style="margin-top:10px">Starting the robot from the web is switched off (safer). Start it from the keyboard.</div>
    <div class="sub" id="ctlmsg" style="margin-top:6px"></div></section>

  <section class="card c12"><h2>Saved maps</h2><div class="thumbs" id="thumbs"><span class="muted" style="grid-column:1/-1">No saved maps found next to dashboard.py yet. They are saved when the SLAM script exits.</span></div></section>
  <section class="card c12"><h2>Run history</h2><div class="scroll"><table id="hist"></table></div></section>
</main>
<script>
const $=id=>document.getElementById(id);
const css=n=>getComputedStyle(document.body).getPropertyValue(n).trim();
let last=null;
try{const t=localStorage.getItem('theme');if(t)document.body.dataset.theme=t}catch(e){}
$('theme').onclick=()=>{const t=document.body.dataset.theme==='dark'?'light':'dark';document.body.dataset.theme=t;try{localStorage.setItem('theme',t)}catch(e){};if(last)drawPath(last)};
const fmt=s=>{s=Math.round(s);const h=Math.floor(s/3600),m=Math.floor(s%3600/60);return (h?h+' h ':'')+m+' min '+(s%60)+' s'};
const wrap=a=>((a+180)%360+360)%360-180;
function set(id,v){$(id).textContent=v}

function drawPath(d){
  const c=$('path'),g=c.getContext('2d'),W=c.width,H=c.height;g.clearRect(0,0,W,H);
  const st=d.status;if(!st){g.fillStyle=css('--muted');g.font='18px system-ui';g.fillText('Waiting for data...',20,40);return}
  const plan=[[0,0]].concat(st.route.points),raw=st.trail.raw,sl=st.trail.slam,all=plan.concat(raw,sl);
  let fmin=Math.min(...all.map(p=>p[0])),fmax=Math.max(...all.map(p=>p[0])),lmin=Math.min(...all.map(p=>p[1])),lmax=Math.max(...all.map(p=>p[1]));
  const pad=150;fmin-=pad;fmax+=pad;lmin-=pad;lmax+=pad;
  let spanF=Math.max(fmax-fmin,600),spanL=Math.max(lmax-lmin,600);
  const sc=Math.min((H-20)/spanF,(W-20)/spanL);
  const X=p=>W/2-((p[1]-(lmin+lmax)/2)*sc),Y=p=>H/2-((p[0]-(fmin+fmax)/2)*sc);
  g.strokeStyle=css('--line');g.lineWidth=1;g.fillStyle=css('--muted');g.font='12px system-ui';
  const step=spanF>3000?1000:500;
  for(let f=Math.ceil(fmin/step)*step;f<=fmax;f+=step){const y=Y([f,0]);g.beginPath();g.moveTo(0,y);g.lineTo(W,y);g.stroke();g.fillText(f/1000+' m',4,y-3)}
  const line=(pts,col,w,dash)=>{if(pts.length<2)return;g.beginPath();g.setLineDash(dash||[]);g.strokeStyle=col;g.lineWidth=w;pts.forEach((p,i)=>i?g.lineTo(X(p),Y(p)):g.moveTo(X(p),Y(p)));g.stroke();g.setLineDash([])};
  line(plan,css('--plan'),2.5,[8,6]);line(raw,css('--odo'),3);line(sl,css('--slam'),3);
  st.route.points.forEach((p,i)=>{const done=i<st.route.done;g.beginPath();g.arc(X(p),Y(p),11,0,7);g.fillStyle=done?css('--plan'):css('--card');g.fill();g.strokeStyle=css('--plan');g.lineWidth=2;g.stroke();
    g.fillStyle=done?'#fff':css('--text');g.font='bold 12px system-ui';g.textAlign='center';g.textBaseline='middle';g.fillText(i+1,X(p),Y(p)+1)});
  g.textAlign='start';g.textBaseline='alphabetic';
  g.beginPath();g.arc(X([0,0]),Y([0,0]),6,0,7);g.fillStyle=css('--text');g.fill();
  const e=sl.length?sl[sl.length-1]:null;if(e){g.beginPath();g.arc(X(e),Y(e),8,0,7);g.fillStyle='#ef4444';g.fill();g.strokeStyle='#fff';g.lineWidth=2;g.stroke()}
}

function render(d){
  last=d;const st=d.status;
  $('banner').style.display=d.demo?'block':'none';
  const pill=$('pill');pill.className='pill '+(d.online?'on':'off');
  set('pilltxt',d.demo?'Demo':d.online?(st?st.state:'online'):(st?'Offline - last data '+fmt(d.server_ts-st.ts)+' ago':'Offline - start SLAMv3_dash.py'));
  $('startbtns').style.display=d.allow_start?'flex':'none';
  $('ctlnote').style.display=d.allow_start?'none':'block';
  if(st){
    $('mapodo').src='/map/odo.png?t='+st.map_ts;$('maplid').src='/map/lidar.png?t='+st.map_ts;$('nomap').style.display='none';
    const r=$('rdot');r.style.display='block';r.style.left=st.dot.x+'%';r.style.top=st.dot.y+'%';
    const p=st.pose;set('rd',p.raw.dist.toFixed(0)+' mm');set('rt',p.raw.th.toFixed(1)+'°');
    set('sd',p.slam.dist.toFixed(0)+' mm');set('st',p.slam.th.toFixed(1)+'°');
    set('dd',(p.slam.dist-p.raw.dist).toFixed(0)+' mm');set('dt',wrap(p.slam.th-p.raw.th).toFixed(1)+'°');
    const R=st.route;set('wpd',R.done);set('wpt',R.total);$('wpbar').style.width=(R.total?R.done/R.total*100:0)+'%';
    $('wpchips').innerHTML=R.points.map((q,i)=>`<span class="chip ${i<R.done?'ok':''}">${i+1}: ${q[0]}, ${q[1]}</span>`).join('');
    set('state',st.state);set('area',st.area+' / '+st.speed);set('uptime',fmt(st.uptime));
  }
  set('free',d.free_m2==null?'–':d.free_m2+' m²');
  const ex=d.extra,nc='not connected';
  if(ex&&ex.ir){$('ir').innerHTML=Object.entries(ex.ir).map(([k,v])=>`<span class="chip ${v?'hit':''}">${k.replace('_',' ')}${v?' WALL':''}</span>`).join('')}else $('ir').innerHTML='<span class="muted">'+nc+'</span>';
  set('floor',ex&&ex.floor?ex.floor+(ex.floor_conf!=null?' ('+Math.round(ex.floor_conf*100)+'%)':''):nc);
  set('suction',ex&&ex.suction_pct!=null?ex.suction_pct+'% duty':nc);
  set('battery',ex&&ex.battery_pct!=null?ex.battery_pct+'%':nc);
  drawPath(d);
}

async function poll(){
  try{render(await (await fetch('/api/status',{cache:'no-store'})).json())}
  catch(e){const p=$('pill');p.className='pill off';set('pilltxt','Dashboard cannot reach the Pi')}
  set('clock',new Date().toLocaleTimeString());
}
async function cmd(c){
  try{const r=await fetch('/api/command',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({cmd:c})});
    set('ctlmsg',r.ok?'Sent. The robot picks it up within a second.':'Refused ('+r.status+').')}catch(e){set('ctlmsg','Could not send.')}
}
$('bstop').onclick=()=>cmd('x');
$('bgo').onclick=()=>{if(confirm('Start the route now? Make sure the robot is on the start mark and the path is clear.'))cmd('g')};
$('bfresh').onclick=()=>{if(confirm('Erase the maps and start a fresh one? The robot must be still on the start mark.'))cmd('e')};

async function history(){
  try{const h=await (await fetch('/api/history')).json();
    if(h.maps.length)$('thumbs').innerHTML=h.maps.map(m=>`<figure><img src="/saved/${m.odo||m.lidar}" loading="lazy" alt=""><figcaption>${m.stamp.slice(0,4)}-${m.stamp.slice(4,6)}-${m.stamp.slice(6,8)} ${m.stamp.slice(9,11)}:${m.stamp.slice(11,13)}</figcaption></figure>`).join('');
    const hd='<tr><th>Started</th><th>Area</th><th>Speed</th><th>Waypoints</th><th>Final dist raw</th><th>Final dist SLAM</th></tr>';
    $('hist').innerHTML=hd+(h.sessions.length?h.sessions.map(s=>`<tr><td>${s.started}</td><td>${s.area}</td><td>${s.speed}</td><td>${s.waypoints_reached}/${s.waypoints_total}</td><td>${s.final_dist_raw_mm} mm</td><td>${s.final_dist_slam_mm} mm</td></tr>`).join(''):'<tr><td colspan="6" class="muted">No runs logged yet.</td></tr>')}catch(e){}
}
poll();history();setInterval(poll,1000);setInterval(history,15000);
</script></body></html>
"""

if __name__ == "__main__":
    DATA.mkdir(exist_ok=True)
    print(f"Dashboard on http://0.0.0.0:{PORT}  ({'DEMO data' if DEMO else 'live data'}; "
          f"web start buttons {'ON' if ALLOW_START else 'off'})")
    app.run(host="0.0.0.0", port=PORT, threaded=True)#!/usr/bin/env python3
"""
Flask dashboard for the AI vacuum robot. Run it on the Pi next to dash_publish.py:

    python3 dashboard.py                # live data from the SLAM script
    python3 dashboard.py --demo         # fake data with a visible DEMO banner (to test the layout)
    python3 dashboard.py --port=8080    # another port (default 5000)
    python3 dashboard.py --allow-start  # also show Start route / Fresh map buttons (Stop is always there)

Then open  http://<pi-ip>:5000  on any laptop or phone on the same Wi-Fi (find the IP with: hostname -I).

It only READS the files written by SLAMv3_dash.py (dash_data/) and never talks to the robot hardware,
so it cannot disturb the lidar or the Uno. Readings that are not available show "not connected".
"""
import csv
import io
import json
import math
import re
import sys
import time
from pathlib import Path

import numpy as np
from flask import Flask, Response, abort, jsonify, request, send_from_directory
from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
DATA = HERE / "dash_data"
MAPS_DIR = HERE                       # the SLAM script saves map_odo_<stamp>.png here when it exits
OFFLINE_AFTER_S = 5
EXTRA_STALE_S = 15

args = sys.argv[1:]
DEMO = "--demo" in args
ALLOW_START = "--allow-start" in args
PORT = next((int(a.split("=")[1]) for a in args if a.startswith("--port=")), 5000)

app = Flask(__name__)
SAVED_RE = re.compile(r"^map_(odo|lidar)_(\d{8})_(\d{6})\.png$")


# ---------------------------------------------------------------- demo data (clearly labelled)
DEMO_ROUTE = [[1000, 0], [1000, 600], [300, 600], [300, 0], [0, 0]]
DEMO_T0 = time.time()


def _demo_map(seed):
    rng = np.random.default_rng(seed)
    a = np.full((500, 500), 127, np.uint8)
    a[120:380, 100:400] = 255
    a[120:123, 100:400] = a[377:380, 100:400] = 0
    a[120:380, 100:103] = a[120:380, 397:400] = 0
    a[200:240, 300:340] = 0                      # a table
    a[300:330, 130:150] = 0                      # a chair
    a[rng.random(a.shape) < 0.0003] = 0
    return a


def _demo_png(seed):
    buf = io.BytesIO()
    Image.fromarray(_demo_map(seed)).save(buf, "PNG")
    return buf.getvalue()


def demo_status():
    t = (time.time() - DEMO_T0) % 80.0
    pts = [[0, 0]] + DEMO_ROUTE
    seg = np.array([math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1)])
    total = seg.sum()
    s = min(t / 70.0, 1.0) * total
    trail, acc, cur = [], 0.0, 0
    for i, L in enumerate(seg):
        if s >= acc + L:
            acc += L
            cur = i + 1
        else:
            break
    def at(sd):
        a = 0.0
        for i, L in enumerate(seg):
            if sd <= a + L or i == len(seg) - 1:
                f = (sd - a) / L if L else 0
                return [pts[i][0] + f * (pts[i + 1][0] - pts[i][0]), pts[i][1] + f * (pts[i + 1][1] - pts[i][1])]
            a += L
    ideal = [at(x) for x in np.linspace(0, s, 60)]
    drift = lambda p, k: [p[0] * math.cos(k) - p[1] * math.sin(k), p[0] * math.sin(k) + p[1] * math.cos(k)]
    raw = [[round(q[0]), round(q[1])] for q in (drift(p, 0.035 * i / 60) for i, p in enumerate(ideal))]
    slam = [[round(p[0] + 8 * math.sin(i / 3)), round(p[1] + 8 * math.cos(i / 4))] for i, p in enumerate(ideal)]
    px, py = (slam[-1] if slam else [0, 0])
    span = 4000.0
    done = min(cur, len(DEMO_ROUTE))
    state = "route finished" if done == len(DEMO_ROUTE) else "following route"
    now = time.time()
    return {
        "ts": now, "map_ts": now, "state": state, "area": "demo", "speed": "fast", "map_m": 4,
        "uptime": int(now - DEMO_T0),
        "dot": {"x": round(50 - py / span * 100, 2), "y": round(70 - px / span * 100, 2)},
        "pose": {"raw": {"dist": round(math.hypot(*(raw[-1] if raw else [0, 0])), 1), "th": round(s / total * 90 + 3, 1)},
                 "slam": {"dist": round(math.hypot(px, py), 1), "th": round(s / total * 90, 1)}},
        "route": {"done": done, "total": len(DEMO_ROUTE), "points": DEMO_ROUTE},
        "trail": {"raw": raw, "slam": slam},
    }


def demo_extra():
    return {"ts": time.time(), "floor": "marble", "floor_conf": 0.94, "suction_pct": 30,
            "ir": {"FRONT_L": False, "FRONT_R": False, "LEFT": int(time.time()) % 6 < 2, "RIGHT": False}}


# ---------------------------------------------------------------- helpers
def read_json(path):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return None


_free_cache = {"mtime": None, "val": None}


def free_area_m2(map_m):
    """Rough mapped free floor area: pixels the SLAM map calls free, times the pixel size."""
    try:
        p = DATA / "map_odo.png"
        mt = p.stat().st_mtime
        if _free_cache["mtime"] != mt:
            arr = np.asarray(Image.open(p).convert("L"))
            px_m = map_m / arr.shape[0]
            _free_cache.update(mtime=mt, val=round(float((arr > 242).sum()) * px_m * px_m, 1))
        return _free_cache["val"]
    except Exception:
        return None


# ---------------------------------------------------------------- API
@app.route("/api/status")
def api_status():
    now = time.time()
    if DEMO:
        st, ex = demo_status(), demo_extra()
    else:
        st, ex = read_json(DATA / "status.json"), read_json(DATA / "extra.json")
    online = bool(st) and now - st.get("ts", 0) < OFFLINE_AFTER_S
    if ex and now - ex.get("ts", 0) > EXTRA_STALE_S and not DEMO:
        ex = None                        # a reading nobody refreshed is not shown as current
    return jsonify({
        "online": online or DEMO, "demo": DEMO, "allow_start": ALLOW_START, "server_ts": now,
        "status": st, "extra": ex,
        "free_m2": None if DEMO else (free_area_m2(st["map_m"]) if st else None),
    })


@app.route("/map/<kind>.png")
def api_map(kind):
    if kind not in ("odo", "lidar"):
        abort(404)
    if DEMO:
        return Response(_demo_png(1 if kind == "odo" else 2), mimetype="image/png",
                        headers={"Cache-Control": "no-store"})
    p = DATA / f"map_{kind}.png"
    if not p.exists():
        abort(404)
    return Response(p.read_bytes(), mimetype="image/png", headers={"Cache-Control": "no-store"})


@app.route("/api/history")
def api_history():
    maps = {}
    for f in MAPS_DIR.glob("map_*.png"):
        m = SAVED_RE.match(f.name)
        if m:
            maps.setdefault(m.group(2) + "_" + m.group(3), {})[m.group(1)] = f.name
    items = [{"stamp": k, **v} for k, v in sorted(maps.items(), reverse=True)][:12]
    sessions = []
    try:
        with open(DATA / "sessions.csv", newline="") as f:
            sessions = list(csv.DictReader(f))[-15:][::-1]
    except OSError:
        pass
    if DEMO:
        items, sessions = [], [{"started": "2026-11-28 15:02:11", "ended": "2026-11-28 15:06:40", "area": "home",
                                "speed": "fast", "waypoints_reached": "7", "waypoints_total": "7",
                                "final_dist_raw_mm": "412", "final_dist_slam_mm": "398", "map_stamp": "demo"}]
    return jsonify({"maps": items, "sessions": sessions})


@app.route("/saved/<name>")
def api_saved(name):
    if not SAVED_RE.match(name):
        abort(404)
    return send_from_directory(MAPS_DIR, name)


@app.route("/api/command", methods=["POST"])
def api_command():
    cmd = (request.get_json(silent=True) or {}).get("cmd", "")
    if cmd not in ("x", "g", "e"):
        abort(400)
    if cmd in ("g", "e") and not ALLOW_START:
        abort(403)                       # starting the robot from the web is off unless --allow-start
    if DEMO:
        return jsonify({"ok": True, "demo": True})
    DATA.mkdir(exist_ok=True)
    tmp = DATA / "command.tmp"
    tmp.write_text(cmd)
    tmp.replace(DATA / "command.txt")
    return jsonify({"ok": True})


@app.route("/")
def index():
    return Response(PAGE, mimetype="text/html")


# ---------------------------------------------------------------- page
PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Vacuum Robot Dashboard</title>
<style>
:root{--bg:#0d1117;--card:#161b22;--line:#262d36;--text:#e6edf3;--muted:#8b98a5;--accent:#2dd4bf;
--odo:#fb923c;--slam:#4ade80;--plan:#60a5fa;--bad:#f87171;--warn:#fbbf24;--chip:#1f2630}
[data-theme=light]{--bg:#f3f5f8;--card:#fff;--line:#dde2e8;--text:#17202a;--muted:#5d6b7a;--accent:#0f9d8f;
--odo:#d9730d;--slam:#1f9d4d;--plan:#2563eb;--bad:#d93f3f;--warn:#b7791f;--chip:#eef1f5}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--text);font:15px/1.4 system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
header{display:flex;flex-wrap:wrap;gap:12px;align-items:center;padding:14px 20px;border-bottom:1px solid var(--line)}
h1{font-size:18px;margin:0;font-weight:650;letter-spacing:.2px}
.sub{color:var(--muted);font-size:13px}
.sp{flex:1}
.pill{display:inline-flex;align-items:center;gap:8px;padding:5px 12px;border-radius:99px;background:var(--chip);font-weight:600;font-size:13px}
.dotl{width:9px;height:9px;border-radius:50%;background:var(--muted)}
.on .dotl{background:var(--slam);box-shadow:0 0 0 3px #4ade8033}
.off .dotl{background:var(--bad)}
button{font:inherit;color:var(--text);background:var(--chip);border:1px solid var(--line);border-radius:8px;padding:6px 12px;cursor:pointer}
button:hover{border-color:var(--accent)}
button.stop{background:#b42318;border-color:#b42318;color:#fff;font-weight:700}
#banner{display:none;background:var(--warn);color:#111;text-align:center;font-weight:700;padding:6px;letter-spacing:.5px}
main{display:grid;grid-template-columns:repeat(12,1fr);gap:14px;padding:16px 20px;max-width:1400px;margin:0 auto}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:14px 16px;min-width:0}
.card h2{margin:0 0 10px;font-size:12px;text-transform:uppercase;letter-spacing:.8px;color:var(--muted);font-weight:650}
.c6{grid-column:span 6}.c4{grid-column:span 4}.c3{grid-column:span 3}.c12{grid-column:span 12}.c8{grid-column:span 8}
@media(max-width:1000px){.c6,.c4,.c3,.c8{grid-column:span 12}}
@media(min-width:601px) and (max-width:1000px){.c3,.c4{grid-column:span 6}}
.mapbox{position:relative;width:100%;aspect-ratio:1;background:#000;border-radius:8px;overflow:hidden}
.mapbox img{width:100%;height:100%;display:block;image-rendering:pixelated}
.rdot{position:absolute;width:12px;height:12px;border-radius:50%;background:#ef4444;border:2px solid #fff;transform:translate(-50%,-50%);display:none}
.nomap{position:absolute;inset:0;display:flex;align-items:center;justify-content:center;color:#8b98a5;text-align:center;padding:20px}
table{width:100%;border-collapse:collapse}
td,th{padding:5px 6px;text-align:right;border-bottom:1px solid var(--line);font-variant-numeric:tabular-nums}
th{color:var(--muted);font-weight:600;font-size:12px}
td:first-child,th:first-child{text-align:left}
.big{font-size:26px;font-weight:700;font-variant-numeric:tabular-nums}
.muted{color:var(--muted)}
.bar{height:12px;background:var(--chip);border-radius:99px;overflow:hidden;margin:8px 0}
.bar>i{display:block;height:100%;background:var(--accent);width:0;transition:width .5s}
.chips{display:flex;flex-wrap:wrap;gap:6px}
.chip{padding:3px 10px;border-radius:99px;background:var(--chip);font-size:13px;border:1px solid var(--line)}
.chip.ok{background:var(--accent);color:#04201c;border-color:var(--accent);font-weight:600}
.chip.hit{background:var(--bad);color:#fff;border-color:var(--bad);font-weight:600}
.kv{display:flex;justify-content:space-between;padding:6px 0;border-bottom:1px solid var(--line)}
.kv:last-child{border:0}
canvas{width:100%;display:block;border-radius:8px;background:var(--bg)}
.legend{display:flex;gap:14px;flex-wrap:wrap;font-size:13px;margin-top:8px}
.legend i{display:inline-block;width:18px;height:3px;vertical-align:middle;margin-right:6px;border-radius:2px}
.thumbs{display:grid;grid-template-columns:repeat(auto-fill,minmax(130px,1fr));gap:10px}
.thumbs figure{margin:0}.thumbs img{width:100%;aspect-ratio:1;object-fit:cover;border-radius:6px;background:#000}
.thumbs figcaption{font-size:12px;color:var(--muted)}
.scroll{overflow-x:auto}
</style></head><body data-theme="dark">
<div id="banner">DEMO DATA &mdash; not from the robot</div>
<header>
  <div><h1>AI-Powered Autonomous Vacuum Cleaner</h1><div class="sub">Live dashboard &middot; adaptive floor mapping (lidar + odometry SLAM)</div></div>
  <div class="sp"></div>
  <span id="pill" class="pill off"><span class="dotl"></span><span id="pilltxt">Connecting&hellip;</span></span>
  <span class="sub" id="clock"></span>
  <button id="theme" title="Switch dark / light (light looks better on white slides)">Light / dark</button>
</header>
<main>
  <section class="card c6"><h2>Lidar + odometry map</h2>
    <div class="mapbox"><img id="mapodo" alt=""><div class="rdot" id="rdot"></div>
    <div class="nomap" id="nomap">No map yet. Start SLAMv3_dash.py on the robot.</div></div>
    <div class="sub" style="margin-top:6px">Red dot = robot position. Free floor is light, walls dark, unknown grey.</div></section>
  <section class="card c6"><h2>Lidar-only map (baseline)</h2>
    <div class="mapbox"><img id="maplid" alt=""></div>
    <div class="sub" style="margin-top:6px">Same scans without wheel odometry, shown for comparison.</div></section>

  <section class="card c4"><h2>Pose since start mark</h2>
    <table><tr><th></th><th>Distance</th><th>Heading</th></tr>
    <tr><td style="color:var(--odo)">Raw odometry</td><td id="rd">&ndash;</td><td id="rt">&ndash;</td></tr>
    <tr><td style="color:var(--slam)">SLAM</td><td id="sd">&ndash;</td><td id="st">&ndash;</td></tr>
    <tr><td class="muted">Difference</td><td id="dd">&ndash;</td><td id="dt">&ndash;</td></tr></table>
    <div class="sub" style="margin-top:8px">A growing heading difference means wheel slip or a lost scan match.</div></section>

  <section class="card c4"><h2>Route progress</h2>
    <div class="big"><span id="wpd">&ndash;</span> <span class="muted" style="font-size:16px">of <span id="wpt">&ndash;</span> waypoints</span></div>
    <div class="bar"><i id="wpbar"></i></div>
    <div class="chips" id="wpchips"></div>
    <div class="kv" style="margin-top:10px"><span class="muted">State</span><b id="state">&ndash;</b></div>
    <div class="kv"><span class="muted">Area / speed</span><b id="area">&ndash;</b></div>
    <div class="kv"><span class="muted">Script running for</span><b id="uptime">&ndash;</b></div></section>

  <section class="card c4"><h2>Sensors &amp; cleaning</h2>
    <div class="kv"><span class="muted">IR wall sensors</span><span class="chips" id="ir"><span class="muted">not connected</span></span></div>
    <div class="kv"><span class="muted">Floor type</span><b id="floor">not connected</b></div>
    <div class="kv"><span class="muted">Suction</span><b id="suction">not connected</b></div>
    <div class="kv"><span class="muted">Battery</span><b id="battery">not connected</b></div>
    <div class="kv"><span class="muted">Mapped free area (approx.)</span><b id="free">&ndash;</b></div></section>

  <section class="card c8"><h2>Planned route vs path taken</h2>
    <canvas id="path" width="900" height="460"></canvas>
    <div class="legend"><span><i style="background:var(--plan)"></i>Planned route</span>
    <span><i style="background:var(--odo)"></i>Raw odometry</span><span><i style="background:var(--slam)"></i>SLAM</span>
    <span class="muted">Up = forward, left = left of the start pose</span></div></section>

  <section class="card c4"><h2>Controls</h2>
    <button class="stop" id="bstop" style="width:100%;padding:12px;font-size:16px">STOP robot</button>
    <div id="startbtns" style="display:none;margin-top:10px;gap:8px;flex-wrap:wrap">
      <button id="bgo">Start route</button><button id="bfresh">Fresh map</button></div>
    <div class="sub" id="ctlnote" style="margin-top:10px">Starting the robot from the web is switched off (safer). Start it from the keyboard.</div>
    <div class="sub" id="ctlmsg" style="margin-top:6px"></div></section>

  <section class="card c12"><h2>Saved maps</h2><div class="thumbs" id="thumbs"><span class="muted" style="grid-column:1/-1">No saved maps found next to dashboard.py yet. They are saved when the SLAM script exits.</span></div></section>
  <section class="card c12"><h2>Run history</h2><div class="scroll"><table id="hist"></table></div></section>
</main>
<script>
const $=id=>document.getElementById(id);
const css=n=>getComputedStyle(document.body).getPropertyValue(n).trim();
let last=null;
try{const t=localStorage.getItem('theme');if(t)document.body.dataset.theme=t}catch(e){}
$('theme').onclick=()=>{const t=document.body.dataset.theme==='dark'?'light':'dark';document.body.dataset.theme=t;try{localStorage.setItem('theme',t)}catch(e){};if(last)drawPath(last)};
const fmt=s=>{s=Math.round(s);const h=Math.floor(s/3600),m=Math.floor(s%3600/60);return (h?h+' h ':'')+m+' min '+(s%60)+' s'};
const wrap=a=>((a+180)%360+360)%360-180;
function set(id,v){$(id).textContent=v}

function drawPath(d){
  const c=$('path'),g=c.getContext('2d'),W=c.width,H=c.height;g.clearRect(0,0,W,H);
  const st=d.status;if(!st){g.fillStyle=css('--muted');g.font='18px system-ui';g.fillText('Waiting for data...',20,40);return}
  const plan=[[0,0]].concat(st.route.points),raw=st.trail.raw,sl=st.trail.slam,all=plan.concat(raw,sl);
  let fmin=Math.min(...all.map(p=>p[0])),fmax=Math.max(...all.map(p=>p[0])),lmin=Math.min(...all.map(p=>p[1])),lmax=Math.max(...all.map(p=>p[1]));
  const pad=150;fmin-=pad;fmax+=pad;lmin-=pad;lmax+=pad;
  let spanF=Math.max(fmax-fmin,600),spanL=Math.max(lmax-lmin,600);
  const sc=Math.min((H-20)/spanF,(W-20)/spanL);
  const X=p=>W/2-((p[1]-(lmin+lmax)/2)*sc),Y=p=>H/2-((p[0]-(fmin+fmax)/2)*sc);
  g.strokeStyle=css('--line');g.lineWidth=1;g.fillStyle=css('--muted');g.font='12px system-ui';
  const step=spanF>3000?1000:500;
  for(let f=Math.ceil(fmin/step)*step;f<=fmax;f+=step){const y=Y([f,0]);g.beginPath();g.moveTo(0,y);g.lineTo(W,y);g.stroke();g.fillText(f/1000+' m',4,y-3)}
  const line=(pts,col,w,dash)=>{if(pts.length<2)return;g.beginPath();g.setLineDash(dash||[]);g.strokeStyle=col;g.lineWidth=w;pts.forEach((p,i)=>i?g.lineTo(X(p),Y(p)):g.moveTo(X(p),Y(p)));g.stroke();g.setLineDash([])};
  line(plan,css('--plan'),2.5,[8,6]);line(raw,css('--odo'),3);line(sl,css('--slam'),3);
  st.route.points.forEach((p,i)=>{const done=i<st.route.done;g.beginPath();g.arc(X(p),Y(p),11,0,7);g.fillStyle=done?css('--plan'):css('--card');g.fill();g.strokeStyle=css('--plan');g.lineWidth=2;g.stroke();
    g.fillStyle=done?'#fff':css('--text');g.font='bold 12px system-ui';g.textAlign='center';g.textBaseline='middle';g.fillText(i+1,X(p),Y(p)+1)});
  g.textAlign='start';g.textBaseline='alphabetic';
  g.beginPath();g.arc(X([0,0]),Y([0,0]),6,0,7);g.fillStyle=css('--text');g.fill();
  const e=sl.length?sl[sl.length-1]:null;if(e){g.beginPath();g.arc(X(e),Y(e),8,0,7);g.fillStyle='#ef4444';g.fill();g.strokeStyle='#fff';g.lineWidth=2;g.stroke()}
}

function render(d){
  last=d;const st=d.status;
  $('banner').style.display=d.demo?'block':'none';
  const pill=$('pill');pill.className='pill '+(d.online?'on':'off');
  set('pilltxt',d.demo?'Demo':d.online?(st?st.state:'online'):(st?'Offline - last data '+fmt(d.server_ts-st.ts)+' ago':'Offline - start SLAMv3_dash.py'));
  $('startbtns').style.display=d.allow_start?'flex':'none';
  $('ctlnote').style.display=d.allow_start?'none':'block';
  if(st){
    $('mapodo').src='/map/odo.png?t='+st.map_ts;$('maplid').src='/map/lidar.png?t='+st.map_ts;$('nomap').style.display='none';
    const r=$('rdot');r.style.display='block';r.style.left=st.dot.x+'%';r.style.top=st.dot.y+'%';
    const p=st.pose;set('rd',p.raw.dist.toFixed(0)+' mm');set('rt',p.raw.th.toFixed(1)+'°');
    set('sd',p.slam.dist.toFixed(0)+' mm');set('st',p.slam.th.toFixed(1)+'°');
    set('dd',(p.slam.dist-p.raw.dist).toFixed(0)+' mm');set('dt',wrap(p.slam.th-p.raw.th).toFixed(1)+'°');
    const R=st.route;set('wpd',R.done);set('wpt',R.total);$('wpbar').style.width=(R.total?R.done/R.total*100:0)+'%';
    $('wpchips').innerHTML=R.points.map((q,i)=>`<span class="chip ${i<R.done?'ok':''}">${i+1}: ${q[0]}, ${q[1]}</span>`).join('');
    set('state',st.state);set('area',st.area+' / '+st.speed);set('uptime',fmt(st.uptime));
  }
  set('free',d.free_m2==null?'–':d.free_m2+' m²');
  const ex=d.extra,nc='not connected';
  if(ex&&ex.ir){$('ir').innerHTML=Object.entries(ex.ir).map(([k,v])=>`<span class="chip ${v?'hit':''}">${k.replace('_',' ')}${v?' WALL':''}</span>`).join('')}else $('ir').innerHTML='<span class="muted">'+nc+'</span>';
  set('floor',ex&&ex.floor?ex.floor+(ex.floor_conf!=null?' ('+Math.round(ex.floor_conf*100)+'%)':''):nc);
  set('suction',ex&&ex.suction_pct!=null?ex.suction_pct+'% duty':nc);
  set('battery',ex&&ex.battery_pct!=null?ex.battery_pct+'%':nc);
  drawPath(d);
}

async function poll(){
  try{render(await (await fetch('/api/status',{cache:'no-store'})).json())}
  catch(e){const p=$('pill');p.className='pill off';set('pilltxt','Dashboard cannot reach the Pi')}
  set('clock',new Date().toLocaleTimeString());
}
async function cmd(c){
  try{const r=await fetch('/api/command',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({cmd:c})});
    set('ctlmsg',r.ok?'Sent. The robot picks it up within a second.':'Refused ('+r.status+').')}catch(e){set('ctlmsg','Could not send.')}
}
$('bstop').onclick=()=>cmd('x');
$('bgo').onclick=()=>{if(confirm('Start the route now? Make sure the robot is on the start mark and the path is clear.'))cmd('g')};
$('bfresh').onclick=()=>{if(confirm('Erase the maps and start a fresh one? The robot must be still on the start mark.'))cmd('e')};

async function history(){
  try{const h=await (await fetch('/api/history')).json();
    if(h.maps.length)$('thumbs').innerHTML=h.maps.map(m=>`<figure><img src="/saved/${m.odo||m.lidar}" loading="lazy" alt=""><figcaption>${m.stamp.slice(0,4)}-${m.stamp.slice(4,6)}-${m.stamp.slice(6,8)} ${m.stamp.slice(9,11)}:${m.stamp.slice(11,13)}</figcaption></figure>`).join('');
    const hd='<tr><th>Started</th><th>Area</th><th>Speed</th><th>Waypoints</th><th>Final dist raw</th><th>Final dist SLAM</th></tr>';
    $('hist').innerHTML=hd+(h.sessions.length?h.sessions.map(s=>`<tr><td>${s.started}</td><td>${s.area}</td><td>${s.speed}</td><td>${s.waypoints_reached}/${s.waypoints_total}</td><td>${s.final_dist_raw_mm} mm</td><td>${s.final_dist_slam_mm} mm</td></tr>`).join(''):'<tr><td colspan="6" class="muted">No runs logged yet.</td></tr>')}catch(e){}
}
poll();history();setInterval(poll,1000);setInterval(history,15000);
</script></body></html>
"""

if __name__ == "__main__":
    DATA.mkdir(exist_ok=True)
    print(f"Dashboard on http://0.0.0.0:{PORT}  ({'DEMO data' if DEMO else 'live data'}; "
          f"web start buttons {'ON' if ALLOW_START else 'off'})")
    app.run(host="0.0.0.0", port=PORT, threaded=True)