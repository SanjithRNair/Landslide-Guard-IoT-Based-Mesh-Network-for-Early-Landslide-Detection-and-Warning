#!/usr/bin/env python3
"""
Slope monitor - local website, tilt + soil moisture.

Risk score = W_M * moisture + W_T * tilt   (both 0 to 1, see the settings below)
  - tilt comes from the subordinate board only (node id 2, the LoRa transmitter)
  - moisture is the average of the soil probes that are reporting
    (gateway = node 1, subordinate = node 2); both are shown on the page
The gateway is still needed: it receives node 2 over LoRa, passes it to this
program over USB, and sounds the buzzer.

Reads JSON lines sent over USB serial, e.g.
    {"id":1,"soil":2843,"tilt":3.20,"mpu":1}
    {"id":2,"soil":3010,"tilt":0.80,"mpu":1,"rssi":-61,"seq":17}

    pip install -r requirements.txt
    python app.py --list-ports
    python app.py --port COM3                  gateway board on COM3
    python app.py --demo                       made-up data, no board needed

Then open http://127.0.0.1:5000
Close Arduino's Serial Monitor first: only one program can use a COM port.
"""
import argparse
import csv
import json
import os
import random
import threading
import time
from collections import deque

from flask import Flask, Response, jsonify

# ---------------- settings you edit ----------------
TILT_NODE = 2            # the board whose tilt sensor is used (the subordinate)
MOISTURE_NODES = (1, 2)  # boards whose soil probes feed the score (averaged)
NODE_NAMES = {1: "Gateway", 2: "Subordinate"}

SOIL_DRY = 4095          # raw reading with the probe in air
SOIL_WET = 1500          # raw reading with the probe in water (to the line)
# Each probe reads a little differently. Give a node its own (dry, wet) pair here;
# nodes that are not listed use SOIL_DRY / SOIL_WET above.
NODE_CAL = {
    # 1: (4095, 1500),
    # 2: (4095, 1650),
}
TILT_MAX_DEG = 20.0      # tilt that counts as 1.0

# risk score = W_M * moisture + W_T * tilt   (keep W_M + W_T = 1 so the score stays 0 to 1)
# Tilt counts more than moisture. With 0.3 / 0.7:
#   dry soil:  watch at about 11.4 deg, alarm at about 18.6 deg of tilt
#   wet soil:  watch at about 3 deg,    alarm at about 10 deg of tilt
W_M, W_T = 0.3, 0.7
WATCH_AT, ALARM_AT, CLEAR_BELOW = 0.40, 0.65, 0.50

STALE_AFTER_S = 15       # no reading for this long = the board is "not reporting"
HISTORY_POINTS = 600
CHART_WINDOW_S = 300
LOG_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "slope_readings.csv")
# ---------------------------------------------------

lock = threading.Lock()


def make_node(nid):
    return {"id": nid, "name": NODE_NAMES.get(nid, "Node %d" % nid), "latest": None,
            "last_rx": 0.0, "up": False, "sensor_ok": True}


nodes = {1: make_node(1), 2: make_node(2)}
hist = deque(maxlen=HISTORY_POINTS)    # [time, moisture, tilt, score]
events = deque(maxlen=20)
state = "NORMAL"
fused = {"active": False, "moisture": None, "moist_names": [], "tilt_deg": None,
         "tilt_norm": None, "score": None}
links = {}                 # port -> {"text", "ok"}
connected_ports = set()
test_until = 0.0           # buzzer test runs until this time


def clamp(v):
    return 0.0 if v < 0 else 1.0 if v > 1 else v


def add_event(msg):
    events.appendleft({"t": time.strftime("%H:%M:%S"), "msg": msg})
    print("EVENT:", msg, flush=True)


def fresh(n, now):
    return bool(n["last_rx"]) and (now - n["last_rx"]) <= STALE_AFTER_S


def set_link(port, text, ok):
    with lock:
        links[port] = {"port": port, "text": text, "ok": ok}
        if ok:
            connected_ports.add(port)
        else:
            connected_ports.discard(port)


def log_row(row):
    try:
        new = not os.path.exists(LOG_FILE)
        with open(LOG_FILE, "a", newline="") as f:
            w = csv.writer(f)
            if new:
                w.writerow(["time", "gateway_soil_raw", "gateway_moisture",
                            "subordinate_soil_raw", "subordinate_moisture", "moisture_used",
                            "tilt_deg", "tilt_norm", "score", "state", "rssi", "seq"])
            w.writerow(row)
    except OSError:
        pass   # logging must never stop the site


def evaluate(now):
    """Work out the risk score and alert state. Call with the lock held.

    A score needs the subordinate's tilt sensor plus at least one moisture reading.
    WATCH  at or above WATCH_AT
    ALARM  above ALARM_AT
    clear  once the score falls below CLEAR_BELOW (stops it flickering near the alarm level)"""
    global state
    for n in nodes.values():
        up = fresh(n, now)
        if up != n["up"]:
            add_event("%s %s" % (n["name"], "is reporting" if up else "stopped reporting"))
            n["up"] = up
    sub = nodes[TILT_NODE]
    used = [nodes[i] for i in MOISTURE_NODES if fresh(nodes[i], now) and nodes[i]["latest"]]
    moist = sum(n["latest"]["th"] for n in used) / len(used) if used else None
    active = (fresh(sub, now) and sub["sensor_ok"] and sub["latest"] is not None
              and moist is not None)
    fused.update(active=active, moisture=round(moist, 3) if moist is not None else None,
                 moist_names=[n["name"] for n in used],
                 tilt_deg=None, tilt_norm=None, score=None)
    if not active:
        return
    tilt_deg = sub["latest"]["tilt_deg"]
    t = clamp(tilt_deg / TILT_MAX_DEG)
    score = clamp(W_M * moist + W_T * t)
    fused.update(tilt_deg=tilt_deg, tilt_norm=round(t, 3), score=round(score, 3))

    prev = state
    if state == "ALARM":
        if score < CLEAR_BELOW:
            state = "WATCH" if score >= WATCH_AT else "NORMAL"
    elif score > ALARM_AT:
        state = "ALARM"
    elif score >= WATCH_AT:
        state = "WATCH"
    else:
        state = "NORMAL"
    if state != prev:
        what = "moisture %d%%, tilt %.1f deg, score %.2f" % (round(moist * 100), tilt_deg, score)
        add_event("Back to NORMAL (%s)" % what if state == "NORMAL" else "%s: %s" % (state, what))


def process(nid, soil_raw, tilt_deg, mpu=1, rssi=None, seq=None):
    """Take one raw reading from one board. Tilt is only used from TILT_NODE."""
    if nid not in nodes:
        return                       # unknown node id
    now = time.time()
    dry, wet = NODE_CAL.get(nid, (SOIL_DRY, SOIL_WET))
    th = clamp((dry - soil_raw) / float(dry - wet))
    row = None
    with lock:
        n = nodes[nid]
        n["latest"] = {"soil": round(soil_raw), "th": round(th, 3),
                       "tilt_deg": round(tilt_deg, 1) if nid == TILT_NODE else None,
                       "rssi": rssi, "seq": seq}
        n["last_rx"] = now
        if nid == TILT_NODE:
            if not mpu and n["sensor_ok"]:      # a "0 degrees" reading would be false comfort
                add_event("Tilt sensor on the %s board is not responding" % n["name"])
            if mpu and not n["sensor_ok"]:
                add_event("Tilt sensor on the %s board is working again" % n["name"])
            n["sensor_ok"] = bool(mpu)
        evaluate(now)
        if nid == TILT_NODE and fused["active"]:
            hist.append([round(now, 1), fused["moisture"], fused["tilt_norm"], fused["score"]])

            def part(i):
                m = nodes[i]
                if fresh(m, now) and m["latest"]:
                    return [m["latest"]["soil"], m["latest"]["th"]]
                return ["", ""]
            g, s = part(1), part(2)
            row = [time.strftime("%Y-%m-%d %H:%M:%S"), g[0], g[1], s[0], s[1],
                   fused["moisture"], round(tilt_deg, 2), fused["tilt_norm"],
                   fused["score"], state, rssi, seq]
    if row:
        log_row(row)


# ---------------- data sources ----------------
def sync_buzzer(ser, memo):
    """Tell the gateway to sound the buzzer while the state is ALARM (or a test runs).
    The board switches itself off if these messages stop arriving."""
    now = time.time()
    with lock:
        want = bool((state == "ALARM" and fused["active"]) or now < test_until)
    if want != memo["sent"] or (want and now - memo["at"] > 2) or (not want and now - memo["at"] > 10):
        ser.write(b"BUZZ:1\n" if want else b"BUZZ:0\n")
        memo["sent"], memo["at"] = want, now


def serial_loop(port, baud):
    import serial   # imported here so --demo works without pyserial
    memo = {"sent": None, "at": 0.0}
    while True:
        try:
            with serial.Serial(port, baud, timeout=2) as ser:
                set_link(port, "connected to " + port, True)
                ser.reset_input_buffer()
                memo["sent"] = None
                while True:
                    line = ser.readline().decode("utf-8", errors="ignore").strip()
                    if line.startswith("{"):
                        try:
                            d = json.loads(line)
                            process(int(d.get("id", 1)), float(d["soil"]), float(d["tilt"]),
                                    d.get("mpu", 1), d.get("rssi"), d.get("seq"))
                        except (ValueError, KeyError, TypeError, ZeroDivisionError):
                            pass
                    sync_buzzer(ser, memo)   # after processing, so the buzzer follows the new state
        except Exception as e:   # port busy, unplugged, wrong name...
            msg = str(e).splitlines()[0] if str(e) else type(e).__name__
            set_link(port, "cannot read %s (%s)" % (port, msg), False)
            time.sleep(3)


def demo_loop():
    set_link("demo", "demo mode, no board connected", True)
    t0 = time.time()
    while True:
        el = time.time() - t0
        for nid, lag in ((1, 0.0), (2, 8.0)):          # subordinate follows the gateway a little later
            ph = (((el - lag) % 120) / 60.0) if el > lag else 0.0
            x = ph if ph <= 1 else 2 - ph
            soil = SOIL_DRY - x * (SOIL_DRY - SOIL_WET) * (0.95 if nid == 1 else 0.85) + random.uniform(-15, 15)
            tilt = max(0.0, x * TILT_MAX_DEG * 0.9 + random.uniform(-0.2, 0.2))
            process(nid, soil, tilt, 1, -64 if nid == 2 else None, None)
        time.sleep(1)


# ---------------- web ----------------
app = Flask(__name__)


@app.route("/")
def index():
    return Response(PAGE, mimetype="text/html")


@app.route("/api")
def api():
    now = time.time()
    with lock:
        evaluate(now)
        out = []
        for nid in sorted(nodes):
            n = nodes[nid]
            out.append({
                "id": nid, "name": n["name"], "online": fresh(n, now),
                "sensor_ok": n["sensor_ok"],
                "cal": list(NODE_CAL.get(nid, (SOIL_DRY, SOIL_WET))),
                "age": round(now - n["last_rx"], 1) if n["last_rx"] else None,
                "latest": n["latest"],
            })
        data = {
            "now": round(now, 1), "state": state, "fused": dict(fused), "nodes": out,
            "history": [p for p in hist if now - p[0] <= CHART_WINDOW_S],
            "events": list(events), "links": list(links.values()),
            "cfg": {"tilt_max": TILT_MAX_DEG, "w_m": W_M, "w_t": W_T,
                    "watch": WATCH_AT, "alarm": ALARM_AT, "clear": CLEAR_BELOW,
                    "window": CHART_WINDOW_S},
        }
    resp = jsonify(data)
    resp.headers["Cache-Control"] = "no-store"
    return resp


@app.route("/api/test-buzzer", methods=["POST"])
def test_buzzer():
    global test_until
    if not connected_ports or "demo" in connected_ports:
        return jsonify(ok=False, msg="Not connected to a board, so there is no buzzer to sound.")
    test_until = time.time() + 3
    return jsonify(ok=True, msg="Buzzer test sent (3 seconds).")


PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Slope monitor</title>
<style>
:root{--ground:#E6ECE5;--panel:#F5F7F2;--ink:#16302B;--mute:#566B63;--line:#C3CFC4;--ok:#2B7455;--watch:#8F5B05;--alarm:#B3362B;--off:#566B63;--band:var(--ok);--c0:#1F6F8B;--c1:#9A6A12}
body[data-state=WATCH]{--band:var(--watch)}
body[data-state=ALARM]{--band:var(--alarm)}
body[data-state=OFFLINE]{--band:var(--off)}
*{box-sizing:border-box}
body{margin:0;background:var(--ground);color:var(--ink);font:16px/1.5 system-ui,-apple-system,"Segoe UI",sans-serif}
.band{background:var(--band);color:#fff;padding:26px 18px 22px;transition:background .4s}
.band .in{max-width:860px;margin:0 auto}
.band h1{margin:0;font:700 clamp(46px,12vw,92px)/1 Georgia,"Iowan Old Style",serif;letter-spacing:-.01em}
.band p{margin:8px 0 0;max-width:38em}
body[data-state=ALARM] .band{animation:pulse 1.2s ease-in-out infinite}
@keyframes pulse{50%{filter:brightness(1.18)}}
@media(prefers-reduced-motion:reduce){body[data-state=ALARM] .band{animation:none}}
main{max-width:860px;margin:0 auto;padding:6px 18px 40px}
h2{font:600 19px/1.3 Georgia,"Iowan Old Style",serif;margin:30px 0 8px}
.hint{margin:0 0 4px;color:var(--mute);font-size:14px}
.cards{display:grid;grid-template-columns:repeat(auto-fit,minmax(200px,1fr));gap:12px;margin-top:14px}
.card{background:var(--panel);border-radius:8px;padding:14px 16px}
.card .lbl{color:var(--mute);font-size:14px}
.card .big{font:700 clamp(36px,8vw,52px)/1.1 Georgia,"Iowan Old Style",serif}
.card .sub{color:var(--mute);font-size:13px}
.scale{position:relative;height:20px;border-radius:10px;margin:64px 0 70px}
.tick{position:absolute;top:-5px;bottom:-5px;border-left:2px dashed var(--mute)}
.tl{position:absolute;top:28px;transform:translateX(-50%);font-size:12px;color:var(--mute);white-space:nowrap}
.mk{position:absolute;top:-9px;bottom:-9px;width:5px;margin-left:-2.5px;border-radius:3px;background:var(--ink)}
.ml{position:absolute;top:-38px;transform:translateX(-50%);font-size:12px;font-weight:600;color:#fff;padding:1px 8px;border-radius:4px;white-space:nowrap;background:var(--ink)}
table{width:100%;border-collapse:collapse;background:var(--panel);border-radius:8px;overflow:hidden}
th,td{padding:10px 12px;text-align:right;border-bottom:1px solid var(--line)}
th:first-child,td:first-child{text-align:left;color:var(--mute);font-weight:400}
th{font-weight:600}
tr:last-child td{border-bottom:0}
td small{color:var(--mute)}
td.off{color:var(--mute)}
canvas{display:block;width:100%;height:230px;background:var(--panel);border-radius:8px}
.legend{display:flex;gap:18px;flex-wrap:wrap;margin-top:8px;font-size:14px;color:var(--mute)}
.legend i{display:inline-block;width:18px;height:4px;border-radius:2px;margin-right:6px;vertical-align:middle}
ul{list-style:none;margin:0;padding:0;background:var(--panel);border-radius:8px}
li{padding:10px 12px;border-bottom:1px solid var(--line);display:flex;gap:12px;justify-content:space-between}
li:last-child{border-bottom:0}
li span:last-child{color:var(--mute);white-space:nowrap}
.btn{margin-top:14px;font:inherit;padding:6px 14px;border:1px solid var(--ink);background:transparent;color:var(--ink);border-radius:6px;cursor:pointer}
.btn:focus-visible{outline:3px solid var(--c0);outline-offset:2px}
.foot{margin-top:24px;color:var(--mute);font-size:14px}
</style></head>
<body data-state="OFFLINE">
<div class="band"><div class="in"><h1 id="state">Connecting</h1><p id="why">Waiting for the boards.</p></div></div>
<main>
<button class="btn" id="snd" type="button">Sound alerts: off</button> <button class="btn" id="tb" type="button">Test buzzer</button> <span class="hint" id="tbmsg"></span>
<div class="cards">
<div class="card"><div class="lbl">Tilt angle</div><div class="big" id="tilt">--</div><div class="sub" id="tiltsub"></div></div>
<div class="card"><div class="lbl">Soil moisture</div><div class="big" id="moist">--</div><div class="sub" id="moistsub"></div></div>
<div class="card"><div class="lbl">Risk score</div><div class="big" id="score">--</div><div class="sub" id="scoresub"></div></div>
</div>
<h2>Risk score</h2>
<p class="hint" id="eqn"></p>
<div class="scale" id="scale"><div id="marks"></div></div>
<h2>Readings</h2>
<table><thead id="head"></thead><tbody id="rows"></tbody></table>
<h2>Recent readings</h2>
<canvas id="chart"></canvas>
<div class="legend" id="legend"></div>
<h2>Alert log</h2>
<ul id="log"><li><span>No alerts yet.</span></li></ul>
<p class="foot" id="foot"></p>
</main>
<script>
const $=id=>document.getElementById(id);
const css=v=>getComputedStyle(document.body).getPropertyValue(v).trim();
const ago=s=>s===null?"never":s<2?"just now":s<60?Math.round(s)+" s ago":s<3600?Math.floor(s/60)+" min ago":Math.floor(s/3600)+" h ago";
const pct=v=>Math.round(v*100)+"%";
let sound=false,audio=null,scaleBuilt=false;
$("snd").onclick=()=>{sound=!sound;$("snd").textContent="Sound alerts: "+(sound?"on":"off");
  if(sound&&!audio)audio=new(window.AudioContext||window.webkitAudioContext)();};
$("tb").onclick=async()=>{try{const r=await fetch("/api/test-buzzer",{method:"POST"});const j=await r.json();$("tbmsg").textContent=j.msg;}catch(e){$("tbmsg").textContent="Could not reach app.py.";}
  setTimeout(()=>{$("tbmsg").textContent=""},5000);};
function beep(){if(!sound||!audio)return;const o=audio.createOscillator(),g=audio.createGain();
  o.frequency.value=880;g.gain.value=.15;o.connect(g);g.connect(audio.destination);o.start();o.stop(audio.currentTime+.3);}
function why(d,sub){
  const f=d.fused,c=d.cfg;
  if(!f.active){
    const bad=d.links.filter(l=>!l.ok);
    if(bad.length)return "Cannot read the board: "+bad[0].text+".";
    if(!sub.sensor_ok)return "The tilt sensor on the "+sub.name+" board is not responding. Check its wiring.";
    return "No readings from the "+sub.name+" board, so no risk score can be worked out. Check it is powered and its radio is sending.";
  }
  const only=f.moist_names.length<2?" Moisture is from the "+f.moist_names[0]+" probe only.":"";
  if(d.state==="ALARM")return "The risk score is above the alarm level of "+c.alarm.toFixed(2)+". Move away from the slope."+only;
  if(d.state==="WATCH")return "The risk score is above the watch level of "+c.watch.toFixed(2)+". An alarm sounds above "+c.alarm.toFixed(2)+"."+only;
  return "Readings are within the normal range."+only;
}
function buildScale(c){
  const p=v=>(v*100)+"%";
  const tick=(v,name,low)=>'<div class="tick" style="left:'+p(v)+'"></div><div class="tl" style="left:'+p(v)+(low?';top:46px':'')+'">'+v.toFixed(2)+" "+name+"</div>";
  const s=$("scale");
  s.style.background="linear-gradient(90deg,#cfe2d6 0%,#cfe2d6 "+p(c.watch)+",#ecd7a6 "+p(c.watch)+",#ecd7a6 "+p(c.alarm)+",#e5b6af "+p(c.alarm)+",#e5b6af 100%)";
  s.innerHTML=tick(c.watch,"watch",false)+tick(c.clear,"clears",true)+tick(c.alarm,"alarm",false)+'<div id="marks"></div>';
}
function drawChart(d){
  const c=$("chart"),box=c.getBoundingClientRect(),dpr=window.devicePixelRatio||1,cf=d.cfg;
  c.width=Math.round(box.width*dpr);c.height=Math.round(box.height*dpr);
  const g=c.getContext("2d");g.setTransform(dpr,0,0,dpr,0,0);
  const W=box.width,H=box.height,L=44,R=10,T=10,B=10,win=cf.window;
  const X=t=>L+(W-L-R)*(1-(d.now-t)/win),Y=v=>T+(H-T-B)*(1-v);
  g.clearRect(0,0,W,H);g.font="12px system-ui,sans-serif";g.textBaseline="middle";
  [[0,"0"],[cf.watch,cf.watch.toFixed(2)],[cf.alarm,cf.alarm.toFixed(2)],[1,"1"]].forEach(([v,l])=>{
    g.strokeStyle=css("--line");g.lineWidth=1;g.setLineDash(v===cf.watch||v===cf.alarm?[5,4]:[]);
    g.beginPath();g.moveTo(L,Y(v));g.lineTo(W-R,Y(v));g.stroke();
    g.fillStyle=css("--mute");g.fillText(l,4,Y(v));});
  g.setLineDash([]);g.lineJoin="round";
  [[1,"--c0",2],[2,"--c1",2],[3,"--ink",3]].forEach(([k,col,w])=>{
    g.strokeStyle=css(col);g.lineWidth=w;g.beginPath();let first=true;
    d.history.forEach(p=>{const x=X(p[0]),y=Y(p[k]);if(first){g.moveTo(x,y);first=false}else g.lineTo(x,y)});
    g.stroke();});
}
async function tick(){
  try{
    const r=await fetch("/api",{cache:"no-store"});const d=await r.json();
    const f=d.fused,c=d.cfg,gw=d.nodes.find(n=>n.id===1),sub=d.nodes.find(n=>n.id===2);
    const st=f.active?d.state:"OFFLINE";
    if(!scaleBuilt){buildScale(c);scaleBuilt=true;}
    document.body.dataset.state=st;
    $("state").textContent=f.active?d.state.charAt(0)+d.state.slice(1).toLowerCase():"No data";
    $("why").textContent=why(d,sub);
    document.title=(f.active?d.state:"No data")+" - Slope monitor";
    if(st==="ALARM")beep();
    // cards
    $("tilt").innerHTML=f.active?f.tilt_deg.toFixed(1)+"&deg;":"--";
    $("tiltsub").textContent=sub.name+" board, full scale "+c.tilt_max+"° = 1.0";
    $("moist").textContent=f.moisture!==null?pct(f.moisture):"--";
    $("moistsub").textContent=d.nodes.map(n=>n.name+" "+(n.online&&n.latest?pct(n.latest.th):"no signal")).join(" · ");
    $("score").textContent=f.active?f.score.toFixed(2):"--";
    $("scoresub").textContent="0 to 1";
    // equation + scale marker
    $("eqn").textContent="Risk score = "+c.w_m.toFixed(2)+" × moisture + "+c.w_t.toFixed(2)+" × tilt. Moisture is the average of the probes that are reporting; tilt is from the "+sub.name+" board. The dashed lines are the watch level, the level an alarm clears at, and the alarm level.";
    $("marks").innerHTML=f.active?'<div class="mk" style="left:'+Math.min(100,f.score*100)+'%"></div><div class="ml" style="left:'+Math.min(100,f.score*100)+'%">'+f.score.toFixed(2)+"</div>":"";
    // readings table: one column per board
    const soil=n=>n.online&&n.latest?"<td>"+pct(n.latest.th)+" <small>(raw "+n.latest.soil+", dry "+n.cal[0]+", wet "+n.cal[1]+")</small></td>":'<td class="off">no signal</td>';
    const tiltSub=sub.online&&sub.latest?"<td>"+(sub.sensor_ok?sub.latest.tilt_deg.toFixed(1)+"&deg; <small>(full scale "+c.tilt_max+"&deg;)</small>":"sensor not found")+"</td>":'<td class="off">no signal</td>';
    const radioSub=sub.online&&sub.latest?"<td>"+(sub.latest.rssi!==null&&sub.latest.rssi!==undefined?sub.latest.rssi+" dBm":"USB")+"</td>":'<td class="off">no signal</td>';
    $("head").innerHTML="<tr><th></th><th>"+gw.name+"</th><th>"+sub.name+"</th></tr>";
    $("rows").innerHTML=
      "<tr><td>Soil moisture</td>"+soil(gw)+soil(sub)+"</tr>"+
      '<tr><td>Tilt</td><td class="off">not used</td>'+tiltSub+"</tr>"+
      "<tr><td>Radio signal</td>"+(gw.online?"<td>USB (direct)</td>":'<td class="off">no signal</td>')+radioSub+"</tr>"+
      "<tr><td>Last reading</td>"+[gw,sub].map(n=>"<td"+(n.online?"":' class="off"')+">"+ago(n.age)+"</td>").join("")+"</tr>";
    // chart
    $("legend").innerHTML='<span><i style="background:'+css("--c0")+'"></i>Soil moisture</span><span><i style="background:'+css("--c1")+'"></i>Tilt</span><span><i style="background:'+css("--ink")+'"></i>Risk score</span>';
    drawChart(d);
    $("log").innerHTML=d.events.length?d.events.map(e=>"<li><span>"+e.msg+"</span><span>"+e.t+"</span></li>").join(""):"<li><span>No alerts yet.</span></li>";
    $("foot").textContent="Board link: "+(d.links.length?d.links.map(l=>l.text).join("; "):"none")+". Readings are saved to slope_readings.csv next to app.py.";
  }catch(e){
    document.body.dataset.state="OFFLINE";
    $("state").textContent="Site stopped";
    $("why").textContent="This page cannot reach app.py. Check that it is still running in the terminal.";
  }
}
tick();setInterval(tick,1500);
</script></body></html>
"""


def main():
    ap = argparse.ArgumentParser(description="Local slope monitor website (tilt + moisture)")
    ap.add_argument("--port", action="append",
                    help="serial port of the gateway ESP32, e.g. COM3")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--expect", type=int, help=argparse.SUPPRESS)   # old option, no longer used
    ap.add_argument("--demo", action="store_true", help="use made-up data, no board needed")
    ap.add_argument("--list-ports", action="store_true", help="list serial ports and exit")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--web-port", type=int, default=5000)
    a = ap.parse_args()

    if a.list_ports:
        from serial.tools import list_ports
        found = list(list_ports.comports())
        if not found:
            print("No serial ports found. Check the USB cable and driver.")
        for p in found:
            print("%s  %s" % (p.device, p.description))
        return
    if not a.demo and not a.port:
        ap.error("give --port COM3 (see --list-ports) or use --demo")

    if a.demo:
        threading.Thread(target=demo_loop, daemon=True).start()
    else:
        for port in a.port:
            threading.Thread(target=serial_loop, args=(port, a.baud), daemon=True).start()
    print("Open http://%s:%d" % (a.host, a.web_port), flush=True)
    app.run(host=a.host, port=a.web_port, threaded=True, debug=False)


if __name__ == "__main__":
    main()
