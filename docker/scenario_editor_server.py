"""Local browser editor for scenario obstacles and density components.

Read-only toward vehicles: it may subscribe to /mullet/heartbeat, but it creates
no publishers, service clients or action clients, and it never applies or
deploys a scenario. Saved files are deployed with the existing
``field_tmux.py apply-scenario`` workflow.
"""

import argparse
import json
import math
from pathlib import Path
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from docker import scenario_editor as editor

MAX_BODY = 256 * 1024
DRAFT_ID = "preview-draft"


class HeartbeatListener:
    """Keep the latest MULLET heartbeat per drone in a background ROS thread."""

    def __init__(self):
        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from mullet_interfaces.msg import DroneHeartbeat

        self._lock = threading.Lock()
        self._beats = {}
        rclpy.init()
        self._rclpy = rclpy
        self.node = rclpy.create_node("mfgp_scenario_editor")
        self.node.create_subscription(
            DroneHeartbeat, "/mullet/heartbeat", self._on_heartbeat,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self._thread = threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True)
        self._thread.start()

    def _on_heartbeat(self, hb):
        beat = dict(x=float(hb.x), y=float(hb.y), lat=float(hb.lat), lon=float(hb.lon),
                    stamp=hb.stamp.sec + hb.stamp.nanosec * 1e-9, state=str(hb.state_label),
                    armed=bool(hb.armed), landed=bool(hb.landed),
                    local_valid=bool(hb.local_position_valid),
                    global_valid=bool(hb.global_position_valid), failsafe=bool(hb.px4_failsafe))
        with self._lock:
            self._beats[str(hb.drone_id)] = beat

    def __call__(self, manifest):
        with self._lock:
            beats = dict(self._beats)
        return editor.heartbeat_positions(manifest, beats, now=time.time())

    def close(self):
        self.node.destroy_node()
        self._rclpy.try_shutdown()


class EditorState:
    def __init__(self, base_path, output_dir, drones):
        self.output_dir = Path(output_dir).resolve()
        self.drones = drones
        self.lock = threading.Lock()
        self._load(Path(base_path))

    def _load(self, path):
        self.base = editor.load(path)
        self.base_name = path.name

    def scenarios(self):
        return sorted(p.name for p in self.output_dir.glob("*.yaml")
                      if ".pending." not in p.name and ".backup." not in p.name)

    def load(self, name):
        if name not in self.scenarios():
            raise FileNotFoundError(name)
        with self.lock:
            self._load(self.output_dir / name)

    def live(self):
        return [] if self.drones is None else self.drones(self.base)

    def summary(self):
        drones = self.live()
        return dict(base=self.base_name, ros=self.drones is not None, scenarios=self.scenarios(),
                    output_dir=str(self.output_dir), editor=editor.editor_state(self.base),
                    drones=drones, check=editor.check(self.base, drones))

    def preview(self, edits):
        if not isinstance(edits, dict):
            raise ValueError("edits must be an object")
        id_problem = editor.scenario_id_error(self.base, edits.get("scenario_id"))
        manifest = editor.apply_edits(self.base, dict(edits, scenario_id=DRAFT_ID) if id_problem else edits)
        drones = self.live()
        result = editor.check(manifest, drones)
        if id_problem:
            result["errors"].insert(0, id_problem)
        state = editor.editor_state(manifest)
        return dict(field=state["field"], drones=drones, check=result)

    def save(self, edits):
        manifest = editor.apply_edits(self.base, edits)
        result = editor.check(manifest, self.live())
        if result["errors"]:
            raise ValueError("; ".join(result["errors"]))
        path = editor.save(manifest, self.output_dir, comment=self.base_name)
        return dict(path=str(path), name=path.name, scenario_hash=editor.editor_state(manifest)["scenario_hash"])


def make_server(base_path, output_dir, *, host="127.0.0.1", port=8765, drones=None):
    state = EditorState(base_path, output_dir, drones)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def _send(self, status, body, content_type="application/json"):
            data = body if isinstance(body, bytes) else json.dumps(body, allow_nan=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def _body(self):
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= MAX_BODY:
                raise ValueError("missing or oversized request body")
            return json.loads(self.rfile.read(length))

        def do_GET(self):
            if self.path == "/":
                return self._send(200, PAGE.encode(), "text/html; charset=utf-8")
            if self.path == "/api/state":
                return self._send(200, state.summary())
            self._send(404, dict(error="not found"))

        def do_POST(self):
            routes = {"/api/preview": state.preview, "/api/save": state.save}
            try:
                payload = self._body()
                if self.path == "/api/load":
                    if not isinstance(payload, dict):
                        raise ValueError("expected an object")
                    state.load(payload.get("name"))
                    return self._send(200, state.summary())
                if self.path not in routes:
                    return self._send(404, dict(error="not found"))
                return self._send(200, routes[self.path](payload))
            except FileExistsError:
                self._send(409, dict(error="a scenario with this scenario_id already exists"))
            except FileNotFoundError:
                self._send(404, dict(error="unknown scenario"))
            except (ValueError, TypeError, KeyError) as exc:
                self._send(400, dict(error=str(exc)))

    server = ThreadingHTTPServer((host, port), Handler)
    server.daemon_threads = True
    return server


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", type=Path, required=True, help="scenario YAML to start from")
    parser.add_argument("--output-dir", type=Path, required=True, help="directory for new scenario files")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--no-ros", action="store_true", help="offline editing without live drone positions")
    args = parser.parse_args(argv)
    listener = None if args.no_ros else HeartbeatListener()
    server = make_server(args.base, args.output_dir, host=args.host, port=args.port, drones=listener)
    print(f"Scenario editor: http://{args.host}:{server.server_address[1]}/  "
          f"(live drones: {'on' if listener else 'off'}; saves to {args.output_dir})", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        if listener is not None:
            listener.close()


PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Scenario Editor</title>
<style>
:root{--bg:#f6f7f9;--panel:#fff;--ink:#1d2330;--muted:#5d6678;--line:#d9dde5;--accent:#2563eb;
--err:#b42318;--warn:#a15c07;--ok:#067647;--obst:#3b4252;--gauss:#d6336c;--ground:#e8590c;--aerial:#1971c2}
*{box-sizing:border-box}body{margin:0;font:14px/1.4 system-ui,sans-serif;background:var(--bg);color:var(--ink)}
header{display:flex;flex-wrap:wrap;gap:12px;align-items:center;padding:10px 16px;background:var(--panel);border-bottom:1px solid var(--line)}
header h1{font-size:16px;margin:0 8px 0 0}main{display:grid;grid-template-columns:minmax(0,1fr) 340px;gap:12px;padding:12px 16px}
@media (max-width:900px){main{grid-template-columns:1fr}}
.card{background:var(--panel);border:1px solid var(--line);border-radius:8px;padding:12px}
.card h2{font-size:13px;text-transform:uppercase;letter-spacing:.04em;color:var(--muted);margin:0 0 8px}
svg{width:100%;height:auto;max-height:calc(100vh - 120px);display:block;touch-action:none;user-select:none}
.tools{display:flex;gap:4px}.tools button,.btn{border:1px solid var(--line);background:#fff;border-radius:6px;padding:6px 10px;cursor:pointer;font:inherit}
.tools button.on{background:var(--accent);color:#fff;border-color:var(--accent)}
.btn.primary{background:var(--accent);color:#fff;border-color:var(--accent)}.btn:disabled{opacity:.45;cursor:not-allowed}
label{display:flex;justify-content:space-between;align-items:center;gap:8px;margin:4px 0}
input[type=number]{width:90px}input[type=text]{width:100%}input,select{font:inherit;padding:3px 5px;border:1px solid var(--line);border-radius:4px}
ul{margin:0;padding-left:18px}li.err{color:var(--err)}li.warn{color:var(--warn)}
.row{display:flex;justify-content:space-between;gap:6px;padding:3px 6px;border-radius:4px;cursor:pointer}.row:hover{background:#eef2ff}.row.sel{background:#dbe4ff}
.muted{color:var(--muted)}.mono{font-family:ui-monospace,monospace;font-size:12px}.stack>*+*{margin-top:12px}
#readout{min-width:150px}.ok{color:var(--ok)}code{background:#eef0f4;padding:1px 4px;border-radius:3px;word-break:break-all}
</style></head><body>
<header>
  <h1>Scenario editor</h1>
  <div class="tools" role="group" aria-label="Tool">
    <button data-tool="select" class="on" title="Select and drag (S)">Select</button>
    <button data-tool="obstacle" title="Click to add an obstacle (O)">+ Obstacle</button>
    <button data-tool="gauss" title="Click to add a Gaussian component (G)">+ Gaussian</button>
  </div>
  <label>Base <select id="base"></select></label>
  <span id="readout" class="mono muted">N —, E —</span>
  <span id="ros" class="muted"></span>
</header>
<main>
  <div class="card"><svg id="map" xmlns="http://www.w3.org/2000/svg"></svg>
    <div class="muted" style="margin-top:6px">Map frame = first scenario vehicle's local NED. North up, East right. Grey: obstacle; dashed ring: CBF clearance. Pink cross and ring: Gaussian center and 1σ. Outer dashed box: geofence margin.</div></div>
  <div class="stack">
    <div class="card"><h2>Selected</h2><div id="selected" class="muted">Nothing selected.</div></div>
    <div class="card"><h2>Defaults for new items</h2>
      <label>Obstacle radius (m)<input type="number" id="def-radius" value="2" min="0.1" step="0.5"></label>
      <label>Gaussian σ (m)<input type="number" id="def-sigma" value="5" min="0.1" step="0.5"></label>
      <label>Gaussian amplitude<input type="number" id="def-amp" value="1" min="0" step="0.1"></label>
      <label>Snap (m)<input type="number" id="snap" value="0.5" min="0" step="0.5"></label></div>
    <div class="card"><h2>Obstacles</h2><div id="obst-list"></div></div>
    <div class="card"><h2>Gaussian components</h2><div id="gauss-list"></div></div>
    <div class="card"><h2>Drones</h2><div id="drones" class="muted"></div></div>
    <div class="card"><h2>Checks</h2><div id="checks"></div></div>
    <div class="card"><h2>Save</h2>
      <label style="display:block">New scenario_id<input type="text" id="sid" spellcheck="false"></label>
      <div style="display:flex;gap:6px;margin-top:8px"><button class="btn primary" id="save">Save new scenario</button><button class="btn" id="reset">Reset to base</button></div>
      <div id="saved" style="margin-top:8px"></div></div>
  </div>
</main>
<script>
"use strict";
const SVGNS="http://www.w3.org/2000/svg";
const svg=document.getElementById("map");
let S=null, edits=null, sel=null, tool="select", drones=[], field=null, check={errors:[],warnings:[]}, drag=null, previewTimer=null, inflight=false, dirty=false;
const $=id=>document.getElementById(id);
const num=id=>parseFloat($(id).value);
const snap=v=>{const s=num("snap");return s>0?Math.round(v/s)*s:v};
const fmt=v=>(Math.round(v*100)/100).toString();
function el(name,attrs,parent){const e=document.createElementNS(SVGNS,name);for(const k in attrs)e.setAttribute(k,attrs[k]);if(parent)parent.appendChild(e);return e}
async function api(path,body){const r=await fetch(path,body===undefined?{}:{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(body)});
  const data=await r.json().catch(()=>({error:"bad response"}));if(!r.ok)throw Object.assign(new Error(data.error||r.statusText),{status:r.status});return data}
const VIRIDIS=[[68,1,84],[59,82,139],[33,145,140],[94,201,98],[253,231,37]];
function cmap(t){t=Math.max(0,Math.min(1,t))*(VIRIDIS.length-1);const i=Math.min(Math.floor(t),VIRIDIS.length-2),f=t-i,a=VIRIDIS[i],b=VIRIDIS[i+1];return a.map((v,k)=>Math.round(v+(b[k]-v)*f))}
function heatmap(){const n=field.north.length,m=field.east.length,c=document.createElement("canvas");c.width=m;c.height=n;
  const ctx=c.getContext("2d"),img=ctx.createImageData(m,n);let mx=0;for(const r of field.values)for(const v of r)mx=Math.max(mx,v);
  for(let i=0;i<n;i++)for(let j=0;j<m;j++){const rgb=cmap(mx>0?field.values[i][j]/mx:0),p=((n-1-i)*m+j)*4;img.data.set([...rgb,255],p)}
  ctx.putImageData(img,0,0);return c.toDataURL()}
function toMap(evt){const p=svg.createSVGPoint();p.x=evt.clientX;p.y=evt.clientY;const q=p.matrixTransform(svg.getScreenCTM().inverse());return{north:-q.y,east:q.x}}
function draw(){
  const g=S.editor.geometry,res=g.resolution,pad=2;
  const e0=g.east[0]-res/2,e1=g.east[1]+res/2,n0=g.north[0]-res/2,n1=g.north[1]+res/2;
  svg.setAttribute("viewBox",`${e0-pad} ${-n1-pad} ${e1-e0+2*pad} ${n1-n0+2*pad}`);svg.replaceChildren();
  const w=(e1-e0)/400;
  if(field)el("image",{href:heatmap(),x:e0,y:-n1,width:e1-e0,height:n1-n0,preserveAspectRatio:"none",style:"image-rendering:pixelated"},svg);
  el("rect",{x:e0,y:-n1,width:e1-e0,height:n1-n0,fill:"none",stroke:"#1d2330","stroke-width":w*2},svg);
  el("rect",{x:g.east[0]+g.margin,y:-(g.north[1]-g.margin),width:g.east[1]-g.east[0]-2*g.margin,height:g.north[1]-g.north[0]-2*g.margin,fill:"none",stroke:"#fff","stroke-width":w*2,"stroke-dasharray":`${w*8} ${w*6}`},svg);
  for(let t=Math.ceil(g.east[0]/10)*10;t<=g.east[1];t+=10){el("text",{x:t,y:-n0+pad*0.75,"font-size":res*1.4,"text-anchor":"middle",fill:"#5d6678"},svg).textContent=t}
  for(let t=Math.ceil(g.north[0]/10)*10;t<=g.north[1];t+=10){el("text",{x:e0-pad*0.15,y:-t+res*0.5,"font-size":res*1.4,"text-anchor":"end",fill:"#5d6678"},svg).textContent=t}
  edits.obstacles.forEach((o,k)=>{const on=sel&&sel.kind==="obstacle"&&sel.index===k,grp=el("g",{"data-kind":"obstacle","data-index":k,style:"cursor:move"},svg);
    if(g.clearance>0)el("circle",{cx:o.east,cy:-o.north,r:o.radius+g.clearance,fill:"none",stroke:"#fff","stroke-width":w*2,"stroke-dasharray":`${w*5} ${w*4}`},grp);
    el("circle",{cx:o.east,cy:-o.north,r:o.radius,fill:"#3b4252","fill-opacity":.85,stroke:on?"#2563eb":"#fff","stroke-width":on?w*5:w*2},grp);
    el("text",{x:o.east,y:-o.north+res*0.45,"font-size":res*1.3,"text-anchor":"middle",fill:"#fff","pointer-events":"none"},grp).textContent=k+1});
  edits.components.forEach((c,k)=>{const on=sel&&sel.kind==="gauss"&&sel.index===k,grp=el("g",{"data-kind":"gauss","data-index":k,style:"cursor:move"},svg),s=res*1.2;
    el("circle",{cx:c.east,cy:-c.north,r:c.sigma,fill:"none",stroke:"#d6336c","stroke-width":on?w*5:w*3,"stroke-dasharray":`${w*6} ${w*4}`},grp);
    el("circle",{cx:c.east,cy:-c.north,r:s*1.2,fill:"#d6336c","fill-opacity":.25,stroke:on?"#2563eb":"none","stroke-width":w*4},grp);
    el("path",{d:`M${c.east-s} ${-c.north}h${2*s}M${c.east} ${-c.north-s}v${2*s}`,stroke:"#d6336c","stroke-width":w*4,"pointer-events":"none"},grp);
    el("text",{x:c.east+s*1.4,y:-c.north-s*0.6,"font-size":res*1.3,fill:"#fff","pointer-events":"none"},grp).textContent="G"+(k+1)});
  for(const d of drones){if(!d.valid)continue;const col=d.role==="aerial"?"#1971c2":"#e8590c",s=res*1.3;
    const grp=el("g",{"pointer-events":"none"},svg);
    el("path",{d:`M${d.east} ${-d.north-s}L${d.east+s} ${-d.north+s}L${d.east-s} ${-d.north+s}Z`,fill:col,stroke:"#fff","stroke-width":w*2},grp);
    el("text",{x:d.east+s*1.3,y:-d.north+s*0.4,"font-size":res*1.4,fill:"#fff",stroke:"#000","stroke-width":w*1.5,"paint-order":"stroke"},grp).textContent=d.id}
}
function rows(list,kind,label,id){const box=$(id);box.replaceChildren();
  if(!list.length){box.innerHTML='<span class="muted">None.</span>';return}
  list.forEach((it,k)=>{const r=document.createElement("div");r.className="row"+(sel&&sel.kind===kind&&sel.index===k?" sel":"");
    r.innerHTML=`<span>${label(k)}</span><span class="mono">N ${fmt(it.north)} · E ${fmt(it.east)}</span>`;r.onclick=()=>{sel={kind,index:k};render()};box.appendChild(r)})}
function selectedPanel(){const box=$("selected");if(!sel){box.className="muted";box.textContent="Nothing selected. Use + Obstacle / + Gaussian and click on the map.";return}
  box.className="";const list=sel.kind==="obstacle"?edits.obstacles:edits.components,it=list[sel.index];
  const fields=sel.kind==="obstacle"?[["north","North (m)"],["east","East (m)"],["radius","Radius (m)"]]:[["north","North (m)"],["east","East (m)"],["sigma","σ (m)"],["amplitude","Amplitude"]];
  box.innerHTML=`<div style="font-weight:600;margin-bottom:4px">${sel.kind==="obstacle"?"Obstacle "+(sel.index+1):"Gaussian G"+(sel.index+1)}</div>`+
    fields.map(([k,l])=>`<label>${l}<input type="number" step="0.5" data-key="${k}" value="${fmt(it[k])}"></label>`).join("")+
    `<button class="btn" id="del" style="margin-top:6px">Delete</button>`;
  box.querySelectorAll("input").forEach(inp=>inp.onchange=()=>{const v=parseFloat(inp.value);if(Number.isFinite(v)){it[inp.dataset.key]=v;changed()}});
  $("del").onclick=removeSelected}
function removeSelected(){if(!sel)return;(sel.kind==="obstacle"?edits.obstacles:edits.components).splice(sel.index,1);sel=null;changed()}
function dronePanel(){const box=$("drones");
  if(!S.ros){box.textContent="Live positions off (started with --no-ros).";return}
  box.className="";box.innerHTML=drones.map(d=>`<div class="row" style="cursor:default"><span><b style="color:${d.role==="aerial"?"#1971c2":"#e8590c"}">${d.id}</b> <span class="muted">${d.role}</span></span><span class="mono ${d.valid?"":"muted"}">${d.valid?`N ${fmt(d.north)} · E ${fmt(d.east)}`:""} ${d.state||""} · ${d.status}</span></div>`).join("")}
function checkPanel(){const items=[...check.errors.map(e=>`<li class="err">${esc(e)}</li>`),...check.warnings.map(w=>`<li class="warn">${esc(w)}</li>`)];
  $("checks").innerHTML=items.length?`<ul>${items.join("")}</ul>`:'<span class="ok">All deployment checks pass.</span>';
  $("save").disabled=check.errors.length>0||dirty}
function esc(s){return String(s).replace(/[&<>"]/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c]))}
function render(){draw();rows(edits.obstacles,"obstacle",k=>"Obstacle "+(k+1)+` · r ${fmt(edits.obstacles[k].radius)} m`,"obst-list");
  rows(edits.components,"gauss",k=>"G"+(k+1)+` · σ ${fmt(edits.components[k].sigma)} · a ${fmt(edits.components[k].amplitude)}`,"gauss-list");
  selectedPanel();dronePanel();checkPanel()}
function changed(){dirty=true;render();clearTimeout(previewTimer);previewTimer=setTimeout(preview,150)}
async function preview(){if(inflight){previewTimer=setTimeout(preview,150);return}inflight=true;
  try{const r=await api("/api/preview",edits);field=r.field;drones=r.drones;check=r.check}catch(e){check={errors:[e.message],warnings:[]}}
  finally{inflight=false;dirty=false;render()}}
function initFrom(summary){S=summary;const ed=S.editor;
  edits={scenario_id:ed.scenario_id+"_edited",obstacles:ed.obstacles.map(o=>({...o})),components:ed.components.map(c=>({...c}))};
  field=ed.field;drones=S.drones;check=S.check;sel=null;$("sid").value=edits.scenario_id;$("saved").replaceChildren();
  $("ros").textContent=S.ros?"● live drone positions":"○ offline (no ROS)";$("ros").className=S.ros?"ok":"muted";
  const b=$("base");b.replaceChildren();const names=new Set([S.base,...S.scenarios]);for(const n of names){const o=document.createElement("option");o.value=n;o.textContent=n;o.selected=n===S.base;b.appendChild(o)}
  render();preview()}
svg.addEventListener("pointermove",ev=>{const p=toMap(ev);$("readout").textContent=`N ${p.north.toFixed(1)}, E ${p.east.toFixed(1)}`;
  if(drag){const it=drag.item;it.north=snap(p.north-drag.dn);it.east=snap(p.east-drag.de);render()}});
svg.addEventListener("pointerdown",ev=>{const p=toMap(ev),g=ev.target.closest("g[data-kind]");
  if(tool==="select"&&g){const kind=g.dataset.kind,index=+g.dataset.index,it=(kind==="obstacle"?edits.obstacles:edits.components)[index];
    sel={kind,index};drag={item:it,dn:p.north-it.north,de:p.east-it.east};svg.setPointerCapture(ev.pointerId);render();return}
  if(tool==="obstacle"){edits.obstacles.push({north:snap(p.north),east:snap(p.east),radius:num("def-radius")});sel={kind:"obstacle",index:edits.obstacles.length-1};changed();return}
  if(tool==="gauss"){edits.components.push({north:snap(p.north),east:snap(p.east),sigma:num("def-sigma"),amplitude:num("def-amp")});sel={kind:"gauss",index:edits.components.length-1};changed();return}
  sel=null;render()});
svg.addEventListener("pointerup",()=>{if(drag){drag=null;changed()}});
function setTool(t){tool=t;document.querySelectorAll(".tools button").forEach(b=>b.classList.toggle("on",b.dataset.tool===t))}
document.querySelectorAll(".tools button").forEach(b=>b.onclick=()=>setTool(b.dataset.tool));
document.addEventListener("keydown",ev=>{if(ev.target.tagName==="INPUT"||ev.target.tagName==="SELECT")return;
  if(ev.key==="Delete"||ev.key==="Backspace")removeSelected();else if(ev.key==="s")setTool("select");else if(ev.key==="o")setTool("obstacle");else if(ev.key==="g")setTool("gauss");else if(ev.key==="Escape"){sel=null;render()}});
$("sid").oninput=()=>{edits.scenario_id=$("sid").value.trim();changed()};
$("reset").onclick=()=>initFrom(S);
$("base").onchange=async()=>{try{initFrom(await api("/api/load",{name:$("base").value}))}catch(e){alertBox(e.message)}};
function alertBox(msg){$("saved").innerHTML=`<span class="err" style="color:var(--err)">${esc(msg)}</span>`}
$("save").onclick=async()=>{try{const r=await api("/api/save",edits);
    $("saved").innerHTML=`<div class="ok">Saved <code>${esc(r.name)}</code></div><div class="muted" style="margin-top:4px">Not deployed. Point the field profile's <code>scenario</code> at <code>docker/scenarios/${esc(r.name)}</code>, then run <code>apply-scenario</code> from the operator menu (all drones landed).</div>`;
    const s=await api("/api/state");S.scenarios=s.scenarios;const b=$("base");if(![...b.options].some(o=>o.value===r.name)){const o=document.createElement("option");o.value=o.textContent=r.name;b.appendChild(o)}}
  catch(e){alertBox(e.status===409?"A scenario with this id already exists; pick another scenario_id.":e.message)}};
setInterval(async()=>{if(S&&S.ros&&!drag&&!dirty)await preview()},1500);
api("/api/state").then(initFrom).catch(e=>alertBox("Cannot load state: "+e.message));
</script></body></html>
"""


if __name__ == "__main__":
    main()
