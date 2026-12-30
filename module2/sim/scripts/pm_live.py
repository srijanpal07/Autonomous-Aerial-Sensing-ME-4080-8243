"""Module 2 – live view of the simulated PM sensor in a web browser.

Shows, while the drone flies:
  * the current reading and the reading over time
  * a top-view map: every reading as a coloured dot at the drone position, over the
    ground-truth smoke at the survey altitude NOW (shaded; it moves when the smoke direction
    changes) and the edge of the visible smoke (dashed line)

In class: ./module2 view_pm. It runs scripts/pm_logger.py in the background, which writes the
readings to logs/live_pm.csv, and this page shows them.
By itself (./module2 pm_live) it shows the newest logs/pm_*.csv written by ./module2 pm.

Page:  http://localhost:8765

Options:  --port 8765
          --csv FILE       a particular log file (default: the newest logs/pm_*.csv)
          --alt Z          altitude for the ground-truth map, m
                           (default: logs/survey_plan.json, else the drone's altitude)
"""
import argparse
import glob
import json
import os
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import numpy as np

import smoke_settings as ss
from plume_model import PlumeModel, WindHistory, mean_count_curved, visible_curved

HERE = os.path.dirname(os.path.abspath(__file__))
LOGS = os.path.normpath(os.path.join(HERE, "..", "logs"))
LOCK = threading.Lock()
CACHE = {}          # log path -> dict(rows, lines, dirs)


def newest_csv(fixed):
    if fixed:
        return fixed
    files = glob.glob(os.path.join(LOGS, "pm_*.csv"))
    return max(files, key=os.path.getmtime) if files else None


def settings_for(path):
    """Latest smoke settings saved with the log (defaults if none)."""
    side = path[:-4] + "_settings.json" if path else ""
    if os.path.exists(side):
        try:
            with open(side) as f:
                return ss.complete(json.load(f)["history"][-1]["settings"])
        except (OSError, ValueError, KeyError, IndexError):
            pass
    return dict(ss.DEFAULT_FLAT)


class Smoke:
    """The plume for a log: settings + smoke direction over time (from the log)."""

    def __init__(self, settings, times, dirs):
        self.settings = dict(settings)
        ok = np.isfinite(dirs)
        self.wind = None
        if ok.any():
            d = np.degrees(np.unwrap(np.radians(dirs[ok])))
            if d.max() - d.min() > 0.5 or settings["wind.swing_deg"] or settings["wind.wander_deg"]:
                self.wind = WindHistory(times[ok], dirs[ok])
            else:
                self.settings["smoke.flow_direction_deg"] = float(dirs[ok][-1])
        self.model = PlumeModel.load(self.settings)

    def visible(self, x, y, z, t):
        if self.wind is None:
            return self.model.visible(x, y, z)
        return bool(visible_curved(self.model, np.array([x]), np.array([y]), np.array([z]), t, self.wind)[0])

    def grid(self, gx, gy, z, t):
        if self.wind is None:
            val = np.vectorize(lambda x, y: self.model.plume_count(x, y, z))(gx, gy)
            vis = np.vectorize(lambda x, y: self.model.visible(x, y, z))(gx, gy)
            return val, vis
        gz = np.full_like(gx, z, dtype=float)
        val = mean_count_curved(self.model, gx, gy, gz, t, self.wind) - self.model.background
        return val, visible_curved(self.model, gx, gy, gz, t, self.wind)


def read_rows(path):
    """Rows [t, x, y, z, count, inside] of the log (parsed incrementally) and its Smoke."""
    if not path or not os.path.exists(path):
        return [], Smoke(ss.DEFAULT_FLAT, np.array([]), np.array([]))
    with LOCK:
        c = CACHE.setdefault(path, dict(rows=[], lines=0, t=[], dirs=[], dcol=None))
        with open(path) as f:
            lines = f.readlines()
        new = []
        for line in lines[c["lines"]:]:
            if not line.endswith("\n"):
                break                                          # line still being written
            c["lines"] += 1
            if line.startswith("time_s"):           # header: where the smoke direction is
                names = line.strip().split(",")
                c["dcol"] = next((names.index(k) for k in ("smoke_dir_deg", "wind_dir_deg") if k in names), None)
                continue
            if line.startswith("#") or not line.strip():
                continue
            v = line.strip().split(",")
            if len(v) < 5:
                continue
            t, x, y, z, n = float(v[0]), float(v[1]), float(v[2]), float(v[3]), int(v[4])
            k = c["dcol"]
            c["t"].append(t)
            c["dirs"].append(float(v[k]) if k is not None and k < len(v) and v[k] not in ("", "nan") else np.nan)
            new.append([t, x, y, z, n])
        smoke = Smoke(settings_for(path), np.array(c["t"]), np.array(c["dirs"]))
        for r in new:
            c["rows"].append(r + [1 if smoke.visible(r[1], r[2], r[3], r[0]) else 0])
        return c["rows"], smoke


def plan():
    p = os.path.join(LOGS, "survey_plan.json")
    if os.path.exists(p):
        with open(p) as f:
            return json.load(f)
    return None


def bounds(model):
    pl = plan()
    if pl:
        m = 10.0
        return [pl["x"][0] - m, pl["x"][1] + m, pl["y"][0] - m, pl["y"][1] + m]
    fx, fy = model.cfg["fire_east_m"], model.cfg["fire_north_m"]
    return [fx - 80, fx + 150, fy - 80, fy + 150]


def truth(path, z, step=2.0):
    rows, smoke = read_rows(path)
    t = rows[-1][0] if rows else 0.0
    x0, x1, y0, y1 = bounds(smoke.model)
    xs, ys = np.arange(x0, x1 + 1e-6, step), np.arange(y0, y1 + 1e-6, step)
    gx, gy = np.meshgrid(xs, ys)
    val, vis = smoke.grid(gx, gy, z, t)
    return dict(z=z, x0=x0, y0=y0, step=step, nx=len(xs), ny=len(ys),
                val=np.round(val).astype(int).ravel().tolist(), vis=vis.astype(int).ravel().tolist(),
                fire=[smoke.model.cfg["fire_east_m"], smoke.model.cfg["fire_north_m"]],
                plan=plan(), background=smoke.model.background, moving=smoke.wind is not None)


class Handler(BaseHTTPRequestHandler):
    csv = None
    alt = None

    def log_message(self, *a):
        pass

    def send(self, body, ctype):
        b = body.encode()
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(b)))
        self.end_headers()
        self.wfile.write(b)

    def do_GET(self):
        u = urlparse(self.path)
        q = parse_qs(u.query)
        if u.path == "/":
            self.send(PAGE, "text/html; charset=utf-8")
        elif u.path == "/data":
            path = newest_csv(self.csv)
            rows, _ = read_rows(path)
            since = int(q.get("since", ["0"])[0])
            if since > len(rows):          # a new log file started
                since = 0
            self.send(json.dumps(dict(file=os.path.basename(path) if path else None,
                                      total=len(rows), since=since, rows=rows[since:])),
                      "application/json")
        elif u.path == "/truth":
            pl = plan()
            if self.alt is not None:
                z = self.alt
            elif pl:
                z = pl["alt"]
            else:
                z = float(q.get("z", ["25"])[0])
            self.send(json.dumps(truth(newest_csv(self.csv), z)), "application/json")
        else:
            self.send_error(404)


PAGE = r"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><title>PM sensor – live</title>
<style>
 body{font-family:system-ui,-apple-system,"Segoe UI",sans-serif;margin:0;background:#f6f6f4;color:#222}
 header{padding:10px 18px;background:#1f3b4d;color:#fff;display:flex;gap:28px;align-items:baseline;flex-wrap:wrap}
 header h1{font-size:17px;margin:0;font-weight:600}
 .big{font-size:30px;font-weight:700;font-variant-numeric:tabular-nums}
 .lab{font-size:12px;opacity:.8}
 main{display:grid;grid-template-columns:minmax(0,1.25fr) minmax(0,1fr);gap:14px;padding:14px}
 .card{background:#fff;border:1px solid #ddd;border-radius:6px;padding:10px}
 .card h2{font-size:14px;margin:0 0 6px}
 canvas{width:100%;display:block}
 .leg{font-size:12px;color:#555;margin-top:6px;line-height:1.5}
 .sw{display:inline-block;width:12px;height:12px;vertical-align:-2px;margin-right:4px;border:1px solid #999}
 #inside{padding:2px 8px;border-radius:4px;font-size:13px}
</style></head><body>
<header><h1>Simulated PM sensor – live</h1>
 <div><div class="lab">count per 0.1 L</div><div class="big" id="now">–</div></div>
 <div><div class="lab">drone (x E, y N, z up)</div><div id="pos">–</div></div>
 <div><div class="lab">sim time</div><div id="time">–</div></div>
 <div><span id="inside"></span></div>
 <div class="lab" id="file"></div>
</header>
<main>
 <div class="card"><h2 id="maptitle">Map</h2><canvas id="map" height="575"></canvas>
  <div class="leg"><span class="sw" style="background:#9cc3e0"></span>ground-truth smoke at the survey altitude, now (darker = denser)
   &nbsp; <span style="border-top:2px dashed #1f5f8b;display:inline-block;width:22px;vertical-align:4px"></span> edge of the visible smoke
   &nbsp; dots: sensor readings (colour scale below) &nbsp; ▲ fire &nbsp; ✚ drone</div>
  <canvas id="cbar" height="34"></canvas></div>
 <div class="card"><h2>Reading over time</h2><canvas id="ts" height="300"></canvas>
  <div class="leg"><span class="sw" style="background:#e3eef7"></span>drone inside the visible smoke</div>
  <h2 style="margin-top:14px">Last readings</h2><div id="last" class="leg" style="font-family:ui-monospace,monospace"></div></div>
</main>
<script>
let rows=[], truth=null, cmax=1000, file=null;
const STOPS=[[0,[252,253,191]],[0.25,[252,137,97]],[0.5,[222,73,104]],[0.75,[140,41,129]],[1,[0,0,4]]];
function col(v){v=Math.max(0,Math.min(1,v));for(let i=1;i<STOPS.length;i++){if(v<=STOPS[i][0]){const a=STOPS[i-1],b=STOPS[i],f=(v-a[0])/(b[0]-a[0]);
 return `rgb(${a[1].map((c,k)=>Math.round(c+f*(b[1][k]-c))).join(',')})`}}return 'rgb(0,0,4)'}
function fit(cv){const r=cv.getBoundingClientRect(),d=window.devicePixelRatio||1;const h=+cv.getAttribute('height');
 cv.width=r.width*d;cv.height=h*d;cv.style.height=h+'px';const g=cv.getContext('2d');g.setTransform(d,0,0,d,0,0);return [g,r.width,h]}
async function getTruth(){truth=await (await fetch('/truth')).json();
 document.getElementById('maptitle').textContent=`Map (top view) – survey altitude ${truth.z.toFixed(0)} m`}
async function poll(){try{const d=await (await fetch('/data?since='+rows.length)).json();
  if(d.file!==file){file=d.file;rows=[];if(d.since>0){return}}
  if(d.since===0&&rows.length>0&&d.total<rows.length)rows=[];
  rows=rows.concat(d.rows);document.getElementById('file').textContent=rows.length?file:'No readings yet: is module2_pm_sensor on the drone?';
  if(rows.length){const r=rows[rows.length-1];
   document.getElementById('now').textContent=r[4].toLocaleString();
   document.getElementById('pos').textContent=`${r[1].toFixed(1)}, ${r[2].toFixed(1)}, ${r[3].toFixed(1)} m`;
   document.getElementById('time').textContent=r[0].toFixed(0)+' s';
   const ins=document.getElementById('inside');ins.textContent=r[5]?'inside the visible smoke':'outside the smoke';
   ins.style.background=r[5]?'#f3c7a6':'#cfe3cf';ins.style.color='#222';
   document.getElementById('last').innerHTML=rows.slice(-8).reverse().map(r=>`t=${r[0].toFixed(0).padStart(4)} s  y=${r[2].toFixed(1).padStart(6)}  count=${String(r[4]).padStart(6)}`).join('<br>')}
  draw()}catch(e){} }
function draw(){if(!truth)return;cmax=Math.max(1000,...rows.map(r=>r[4]));
 const tmax=Math.max(...truth.val,1);
 // map
 let [g,W,H]=fit(document.getElementById('map'));
 const x1=truth.x0+(truth.nx-1)*truth.step,y1=truth.y0+(truth.ny-1)*truth.step;
 const sc=Math.min((W-50)/(x1-truth.x0),(H-44)/(y1-truth.y0)),ox=40,oy=H-36;
 const X=x=>ox+(x-truth.x0)*sc,Y=y=>oy-(y-truth.y0)*sc;
 g.fillStyle='#fff';g.fillRect(0,0,W,H);
 g.save();g.beginPath();g.rect(X(truth.x0),Y(y1),(x1-truth.x0)*sc,(y1-truth.y0)*sc);g.clip();
 const off=document.createElement('canvas');off.width=truth.nx;off.height=truth.ny;const oc=off.getContext('2d'),im=oc.createImageData(truth.nx,truth.ny);
 for(let j=0;j<truth.ny;j++)for(let i=0;i<truth.nx;i++){const v=truth.val[j*truth.nx+i]/tmax,k=4*((truth.ny-1-j)*truth.nx+i);
  im.data[k]=31;im.data[k+1]=95;im.data[k+2]=139;im.data[k+3]=v<0.02?0:Math.round(255*(0.08+0.5*v))}
 oc.putImageData(im,0,0);g.imageSmoothingEnabled=true;
 g.drawImage(off,X(truth.x0-truth.step/2),Y(y1+truth.step/2),truth.nx*truth.step*sc,truth.ny*truth.step*sc);
 g.strokeStyle='#1f5f8b';g.lineWidth=2;g.setLineDash([5,4]);g.beginPath();
 const V=(i,j)=>(i>=0&&j>=0&&i<truth.nx&&j<truth.ny)?truth.vis[j*truth.nx+i]:0;
 for(let j=0;j<truth.ny;j++)for(let i=0;i<truth.nx;i++){if(!V(i,j))continue;const cx=truth.x0+i*truth.step,cy=truth.y0+j*truth.step,h=truth.step/2;
  if(!V(i-1,j)){g.moveTo(X(cx-h),Y(cy-h));g.lineTo(X(cx-h),Y(cy+h))} if(!V(i+1,j)){g.moveTo(X(cx+h),Y(cy-h));g.lineTo(X(cx+h),Y(cy+h))}
  if(!V(i,j-1)){g.moveTo(X(cx-h),Y(cy-h));g.lineTo(X(cx+h),Y(cy-h))} if(!V(i,j+1)){g.moveTo(X(cx-h),Y(cy+h));g.lineTo(X(cx+h),Y(cy+h))}}
 g.stroke();g.setLineDash([]);
 if(truth.plan){const p=truth.plan;g.strokeStyle='#888';g.lineWidth=1;g.strokeRect(X(p.x[0]),Y(p.y[1]),(p.x[1]-p.x[0])*sc,(p.y[1]-p.y[0])*sc)}
 g.strokeStyle='#bbb';g.lineWidth=1;g.beginPath();rows.forEach((r,k)=>k?g.lineTo(X(r[1]),Y(r[2])):g.moveTo(X(r[1]),Y(r[2])));g.stroke();
 rows.forEach(r=>{g.fillStyle=col(r[4]/cmax);g.beginPath();g.arc(X(r[1]),Y(r[2]),3.6,0,7);g.fill()});
 g.restore();
 g.fillStyle='#c0392b';const fx=X(truth.fire[0]),fy=Y(truth.fire[1]);
 if(truth.fire[0]>=truth.x0){g.beginPath();g.moveTo(fx,fy-8);g.lineTo(fx-7,fy+5);g.lineTo(fx+7,fy+5);g.fill()}
 else{g.font='12px system-ui';g.textAlign='left';g.fillText(`◄ fire (x = ${truth.fire[0].toFixed(0)} m)`,X(truth.x0)+3,fy+4)}
 if(rows.length){const r=rows[rows.length-1];g.strokeStyle='#000';g.lineWidth=2;g.beginPath();g.moveTo(X(r[1])-8,Y(r[2]));g.lineTo(X(r[1])+8,Y(r[2]));g.moveTo(X(r[1]),Y(r[2])-8);g.lineTo(X(r[1]),Y(r[2])+8);g.stroke()}
 g.fillStyle='#444';g.font='11px system-ui';g.textAlign='center';
 for(let x=Math.ceil(truth.x0/20)*20;x<=x1;x+=20){g.fillText(x,X(x),oy+14)} g.fillText('x east (m)',X((truth.x0+x1)/2),oy+27);
 g.textAlign='right';for(let y=Math.ceil(truth.y0/20)*20;y<=y1;y+=20){g.fillText(y,ox-4,Y(y)+4)}
 // colour bar
 [g,W,H]=fit(document.getElementById('cbar'));for(let i=0;i<W-80;i++){g.fillStyle=col(i/(W-80));g.fillRect(40+i,2,1,12)}
 g.fillStyle='#444';g.font='11px system-ui';g.textAlign='left';g.fillText('0',40,28);g.textAlign='right';g.fillText(cmax.toLocaleString()+' counts',W-40,28);
 // time series
 [g,W,H]=fit(document.getElementById('ts'));g.fillStyle='#fff';g.fillRect(0,0,W,H);if(rows.length<2)return;
 const t0=rows[0][0],t1=rows[rows.length-1][0],L=52,R=10,T=8,B=26,tx=t=>L+(t-t0)/(t1-t0||1)*(W-L-R),cy=c=>H-B-c/cmax*(H-T-B);
 g.fillStyle='#e3eef7';rows.forEach((r,k)=>{if(r[5]&&k){g.fillRect(tx(rows[k-1][0]),T,tx(r[0])-tx(rows[k-1][0])+0.5,H-T-B)}});
 g.strokeStyle='#ddd';g.lineWidth=1;g.fillStyle='#444';g.font='11px system-ui';g.textAlign='right';
 for(let k=0;k<=4;k++){const c=cmax*k/4;g.beginPath();g.moveTo(L,cy(c));g.lineTo(W-R,cy(c));g.stroke();g.fillText(Math.round(c).toLocaleString(),L-4,cy(c)+4)}
 g.textAlign='center';g.fillText(`time (s)  ${t0.toFixed(0)} – ${t1.toFixed(0)}`,W/2,H-6);
 g.strokeStyle='#c2410c';g.lineWidth=1.5;g.beginPath();rows.forEach((r,k)=>k?g.lineTo(tx(r[0]),cy(r[4])):g.moveTo(tx(r[0]),cy(r[4])));g.stroke()}
getTruth().then(()=>{poll();setInterval(poll,1000);setInterval(getTruth,3000)});
window.addEventListener('resize',draw);
</script></body></html>"""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--csv", default=None)
    ap.add_argument("--alt", type=float, default=None)
    a = ap.parse_args()
    Handler.csv, Handler.alt = a.csv, a.alt
    srv = ThreadingHTTPServer(("127.0.0.1", a.port), Handler)
    print(f"PM live view: open http://localhost:{a.port}   (Ctrl+C stops)")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
