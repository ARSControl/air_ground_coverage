"""Export a recorded experiment to a self-contained interactive browser replay."""
import argparse
import html
import json
from pathlib import Path
import yaml
from docker.replay_sitl import MissionReplay


def payload(replay):
    targets = []
    for t, packet in zip(replay.target_times, replay.targets):
        targets.append(dict(t=t, version=packet.get('version'), mean=packet['high_mean'],
                            variance=packet['high_variance']))
    points = replay.grid.reshape((-1, 2)).tolist()
    truth = dict(values=replay.scenario.high_field.ravel().tolist(),
                 points=[[float(n), float(e)] for e in replay.east for n in replay.north],
                 resolution=float(replay.manifest['map']['resolution_m']))
    values = [*truth['values'], *(v for target in targets for v in target['mean'])]
    vmax = max(v for target in targets for v in target['variance'])
    vehicles = [dict(id=v, role=info['role'], times=replay.pose_times[v],
                     positions=replay.poses[v].tolist()) for v, info in replay.vehicles.items()]
    return dict(prediction=replay.prediction, preview=replay.preview_info, duration=replay.duration, targets=targets, points=points, truth=truth,
                bounds=[float(replay.east[0]), float(replay.east[-1]), float(replay.north[0]), float(replay.north[-1])],
                mean_range=[min(values), max(values)], variance_max=vmax,
                vehicles=vehicles, obstacles=replay.manifest['map'].get('obstacles', {}).get('circles', []),
                steps=sorted(set([0., replay.duration, *replay.target_times,
                                  *(t for times in replay.pose_times.values() for t in times)])),
                excerpt=replay.is_excerpt, scenario_hash=replay.scenario.scenario_hash)


def export(replay, output, title='Experiment replay'):
    data = json.dumps(payload(replay), separators=(',', ':'), allow_nan=False).replace('<', '\\u003c').replace('>', '\\u003e').replace('&', '\\u0026')
    page = PAGE.replace('__TITLE__', html.escape(title)).replace('__DATA__', data)
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(page, encoding='utf-8')
    return output


PAGE = r'''<!doctype html>
<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>__TITLE__</title>
<style>
:root{color-scheme:dark;font-family:system-ui,sans-serif;background:#09121f;color:#e5eef8}*{box-sizing:border-box}body{margin:0;padding:26px;max-width:1900px;margin:auto}header{display:flex;justify-content:space-between;align-items:center;gap:20px}h1{font-size:27px;margin:8px 0}p{color:#99aec5;line-height:1.5}small,.eyebrow{color:#7cdac9;font-size:12px;letter-spacing:1.6px}.badge{padding:8px 12px;border:1px solid #314258;border-radius:30px;font-size:12px}main{display:grid;grid-template-columns:1fr;gap:18px;margin-top:22px}.card{background:#101e2e;border:1px solid #26374d;border-radius:16px;padding:18px}.toolbar{display:flex;justify-content:space-between;align-items:center;gap:12px;flex-wrap:wrap}button,select,input{font:inherit}button,select{background:#1b3047;color:#edf6ff;border:1px solid #3b526c;border-radius:8px;padding:9px 14px;cursor:pointer}button:hover{background:#28445e}button:focus-visible,select:focus-visible,input:focus-visible{outline:2px solid #7cdac9;outline-offset:3px}#play{background:#66dcc4;color:#09221e;font-weight:700}canvas{width:100%;display:block;margin-top:12px;border-radius:8px}#range{width:100%;accent-color:#66dcc4;margin:18px 0}.controls{display:flex;align-items:center;gap:8px;flex-wrap:wrap}.clock{font-variant-numeric:tabular-nums;margin-left:auto}.vehicle{border-top:1px solid #2b3d52;padding:18px 0}.vehicle strong{display:block}.vehicle span{font-size:13px;color:#a4b7cc;line-height:1.8}.dot{display:inline-block;width:10px;height:10px;border-radius:50%;margin-right:8px}h2{font-size:16px;margin:0 0 12px}#meta{font-size:13px;color:#a4b7cc;line-height:1.8}footer{font-size:12px;color:#8ca3bb;margin-top:18px}.scale{height:8px;background:linear-gradient(90deg,#10243c,#2f8e97,#7ce5b7);border-radius:4px;margin-top:14px}.ends{display:flex;justify-content:space-between;font-size:12px;color:#a5bad0;margin-top:5px}@media(max-width:900px){body{padding:14px}main{grid-template-columns:1fr}aside{display:grid;grid-template-columns:repeat(auto-fit,minmax(180px,1fr));gap:12px}.clock{margin-left:0}header{align-items:start}}
.panels{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:16px;margin-top:20px}.panel h2{margin:0}.panel canvas{margin:0}.scale.red{background:linear-gradient(90deg,#fff5f0,#fb6a4a,#67000d)}aside.card{display:flex;gap:30px;flex-wrap:wrap}#vehicles{display:flex;gap:25px;flex-wrap:wrap}.vehicle{border:0;padding:0}@media(max-width:760px){.panels{grid-template-columns:1fr}}
</style>
<header><div><div class="eyebrow">MFGP / EXPERIMENT PLAYBACK</div><h1>__TITLE__</h1><p>Recorded flight paths and the evolving high-fidelity estimate.</p></div><span class="badge">OFFLINE · READ ONLY</span></header>
<p id="prediction-note" hidden></p>
<main><section class="card"><div class="toolbar"><strong>Environment · top-down view</strong><label><input type="checkbox" id="trails" checked> Trails</label></div>
<div class="panels"><section class="panel"><h2>Ground truth · scenario field</h2><canvas id="map-truth" width="1000" height="720" aria-label="Ground truth · scenario field with recorded trajectories"></canvas><div class="scale red"></div><div class="ends"><span id="low-truth"></span><span id="high-truth"></span></div></section><section class="panel"><h2>Posterior mean</h2><canvas id="map-mean" width="1000" height="720" aria-label="Posterior mean with recorded trajectories"></canvas><div class="scale red"></div><div class="ends"><span id="low-mean"></span><span id="high-mean"></span></div></section><section class="panel"><h2>Posterior variance</h2><canvas id="map-variance" width="1000" height="720" aria-label="Posterior variance with recorded trajectories"></canvas><div class="scale "></div><div class="ends"><span id="low-variance"></span><span id="high-variance"></span></div></section></div>
<label for="range">Replay position</label><input id="range" type="range" min="0" max="1" step="any" value="0">
<div class="controls"><button id="back" title="Previous recorded event (left arrow)">◀ Step</button><button id="play">Play</button><button id="pause">Pause</button><button id="stop">Stop</button><button id="next" title="Next recorded event (right arrow)">Step ▶</button><label>Speed <select id="speed"><option value="0.25">0.25×</option><option value="0.5">0.5×</option><option selected value="1">1×</option><option value="2">2×</option><option value="4">4×</option><option value="8">8×</option></select></label><output class="clock" id="clock"></output></div></section>
<aside class="card"><div><h2>Replay status</h2><div id="meta"></div></div><div id="vehicles"></div><div><h2>Reading the replay</h2><p style="font-size:13px">Triangles identify aerial robots; circles identify ground-role robots. Positions and fields are held until the next recorded update. No motion or estimates are reconstructed.</p></div></aside></main>
<footer>Space: play/pause · Arrow keys: step between pose/field events · Stop resets to the beginning. Time follows packet reception at the recorder; stale data remains visible with its age. North points up, east points right.</footer>
<script id="recording" type="application/json">__DATA__</script>
<script>
'use strict';
const D=JSON.parse(document.getElementById('recording').textContent), $=id=>document.getElementById(id);
const palette=['#69dfc0','#75b6ff','#ffba70','#d19aff','#ff8fbc'];
let time=0,playing=false,last=null;const cache=new Map();
if(D.prediction){document.querySelector('.badge').textContent='PREDICTION · NOT FLIGHT CLEARANCE';$('prediction-note').hidden=false;$('prediction-note').textContent=`${D.preview.starts_before_takeoff?'PRE-TAKEOFF · assumed flight altitudes. ':''}${D.preview.initialization==='cold_prior'?'COLD START · GP prior and available planner history. ':''}Ideal planar tracking from snapshot ${new Date(D.preview.snapshot_time*1000).toISOString()}. Horizon ${D.preview.horizon_s}s; computation ${D.preview.computation_s.toFixed(2)}s. ${(D.preview.warnings||[]).length} planner/constraint warnings. Live position check: ${D.preview.live_validation? (D.preview.live_validation.stale?'STALE — regenerate':'within tolerance at completion'):'not checked'}. Assumes scenario sensing and no network delay. Not a recorded flight.`;}
const targetTimes=D.targets.map(p=>p.t);
function upper(a,t){let lo=0,hi=a.length;while(lo<hi){let mid=(lo+hi)>>1;if(a[mid]<=t)lo=mid+1;else hi=mid;}return lo;}
function stepIndex(a,t,d){if(d>0)return Math.min(a.length-1,upper(a,t+1e-9));let i=upper(a,t-1e-9)-1;return Math.max(0,i);}
const [emin,emax,nmin,nmax]=D.bounds,scale=Math.min(880/(emax-emin),590/(nmax-nmin)),left=(1000-(emax-emin)*scale)/2,mapTop=(720-(nmax-nmin)*scale)/2;
const xy=p=>[left+(p[1]-emin)*scale,mapTop+(nmax-p[0])*scale];
function red(v,lo,hi){let q=Math.max(0,Math.min(1,(v-lo)/(hi-lo||1))),a=q<.5?[255,245,240]:[251,106,74],b=q<.5?[251,106,74]:[103,0,13],u=q<.5?q*2:(q-.5)*2;return `rgb(${a.map((x,i)=>Math.round(x+(b[i]-x)*u)).join(',')})`;}
function color(v,lo,hi){let q=Math.max(0,Math.min(1,(v-lo)/(hi-lo||1))),a=q<.5?[16,36,60]:[47,142,151],b=q<.5?[47,142,151]:[124,229,183],u=q<.5?q*2:(q-.5)*2;return `rgb(${a.map((x,i)=>Math.round(x+(b[i]-x)*u)).join(',')})`;}
function spacing(axis){let a=[...new Set(D.points.map(p=>p[axis]))].sort((a,b)=>a-b);return a.length>1?Math.min(...a.slice(1).map((v,i)=>v-a[i])):1;}
const cellN=spacing(0),cellE=spacing(1);
function background(index,key){const identity=(key==='truth'?'static':index)+key;if(cache.has(identity))return cache.get(identity);
const image=document.createElement('canvas');image.width=1000;image.height=720;const fc=image.getContext('2d');fc.fillStyle='#0c1827';fc.fillRect(left,mapTop,(emax-emin)*scale,(nmax-nmin)*scale);fc.save();fc.beginPath();fc.rect(left,mapTop,(emax-emin)*scale,(nmax-nmin)*scale);fc.clip();
if(index>=0||key==='truth'){let isTruth=key==='truth',points=isTruth?D.truth.points:D.points,values=isTruth?D.truth.values:D.targets[index][key],lo=key==='variance'?0:D.mean_range[0],hi=key==='variance'?D.variance_max:D.mean_range[1],width=isTruth?D.truth.resolution:cellE,height=isTruth?D.truth.resolution:cellN;points.forEach((pos,i)=>{let [x,y]=xy(pos);fc.fillStyle=(key==='variance'?color:red)(values[i],lo,hi);fc.fillRect(x-width*scale/2,y-height*scale/2,width*scale+1,height*scale+1);});}fc.restore();
// Retain only the latest raster per panel, including after backward seeks.
for(const k of cache.keys())if(k.endsWith(key))cache.delete(k);cache.set(identity,image);return image;}

const cards=D.vehicles.map((v,i)=>{let card=document.createElement('div');card.className='vehicle';let title=document.createElement('strong');let dot=document.createElement('i');dot.className='dot';dot.style.background=palette[i%palette.length];title.append(dot,document.createTextNode(v.id));let info=document.createElement('span');card.append(title,info);$('vehicles').append(card);return info;});
function drawPanel(index,key){const ctx=$('map-'+key).getContext('2d');ctx.clearRect(0,0,1000,720);ctx.drawImage(background(index,key),0,0);ctx.strokeStyle='#456077';ctx.lineWidth=1;ctx.font='13px system-ui';ctx.fillStyle='#b5c9dc';for(let i=0;i<=5;i++){let e=emin+(emax-emin)*i/5,n=nmin+(nmax-nmin)*i/5;let x=xy([nmin,e])[0],y=xy([n,emin])[1];ctx.globalAlpha=.25;ctx.beginPath();ctx.moveTo(x,mapTop);ctx.lineTo(x,720-mapTop);ctx.moveTo(left,y);ctx.lineTo(1000-left,y);ctx.stroke();ctx.globalAlpha=1;ctx.fillText(e.toFixed(0),x-6,720-mapTop+22);ctx.fillText(n.toFixed(0),left-32,y+5);}ctx.fillText('East (m)',470,710);ctx.fillText('North (m)',12,25);
D.obstacles.forEach(o=>{let [x,y]=xy(o.center_m);ctx.beginPath();ctx.arc(x,y,o.radius_m*scale,0,2*Math.PI);ctx.fillStyle='#394b60';ctx.fill();ctx.strokeStyle='#a0afbe';ctx.stroke();});
D.vehicles.forEach((v,i)=>{let count=upper(v.times,time),col=palette[i%palette.length];if(!count){cards[i].textContent=v.role+' · no recorded pose yet';return;}if($('trails').checked){ctx.beginPath();for(let j=0;j<count;j++){let [x,y]=xy(v.positions[j]);j?ctx.lineTo(x,y):ctx.moveTo(x,y);}ctx.strokeStyle='#07101d';ctx.lineWidth=5;ctx.stroke();ctx.strokeStyle=col;ctx.lineWidth=2.5;ctx.stroke();}let p=v.positions[count-1],[x,y]=xy(p);ctx.beginPath();if(v.role==='aerial'){ctx.moveTo(x,y-10);ctx.lineTo(x-9,y+8);ctx.lineTo(x+9,y+8);ctx.closePath();}else ctx.arc(x,y,8,0,2*Math.PI);ctx.fillStyle=col;ctx.fill();ctx.strokeStyle='white';ctx.lineWidth=2;ctx.stroke();ctx.font='bold 14px system-ui';ctx.lineWidth=4;ctx.strokeStyle='#09121f';ctx.strokeText(v.id,x+14,y-10);ctx.fillStyle=col;ctx.fillText(v.id,x+14,y-10);cards[i].textContent=`${v.role} · N ${p[0].toFixed(2)} / E ${p[1].toFixed(2)} m · pose age ${(time-v.times[count-1]).toFixed(2)} s`;});
$('low-'+key).textContent=(key==='variance'?0:D.mean_range[0]).toPrecision(4);$('high-'+key).textContent=(key==='variance'?D.variance_max:D.mean_range[1]).toPrecision(4);}
function draw(){const index=upper(targetTimes,time)-1;['truth','mean','variance'].forEach(key=>drawPanel(index,key));$('range').value=time;$('clock').textContent=`${time.toFixed(2)} / ${D.duration.toFixed(2)} s`;$('meta').textContent=(playing?'Playing':'Paused')+(D.excerpt?' · recording excerpt':'')+(index<0?' · waiting for first field':` · posterior v${D.targets[index].version??'?'} · field packet age ${(time-D.targets[index].t).toFixed(2)} s`);}
function seek(t){time=Math.max(0,Math.min(D.duration,t));last=null;draw();}
function pause(){playing=false;last=null;draw();}
function play(){if(time>=D.duration)time=0;playing=true;last=null;draw();}
$('range').max=D.duration;$('range').oninput=e=>{playing=false;seek(Number(e.target.value));};$('play').onclick=play;$('pause').onclick=pause;$('stop').onclick=()=>{playing=false;seek(0);};
function step(d){playing=false;seek(D.steps[stepIndex(D.steps,time,d)]);}
$('back').onclick=()=>step(-1);$('next').onclick=()=>step(1);$('trails').onchange=draw;
document.addEventListener('keydown',e=>{if(['INPUT','SELECT','BUTTON'].includes(e.target.tagName))return;if(e.code==='Space'){e.preventDefault();playing?pause():play();}else if(e.code==='ArrowRight'){e.preventDefault();step(1);}else if(e.code==='ArrowLeft'){e.preventDefault();step(-1);}});
function tick(now){if(playing){if(last!==null)time=Math.min(D.duration,time+(now-last)/1000*Number($('speed').value));last=now;if(time>=D.duration)playing=false;draw();}requestAnimationFrame(tick);}draw();requestAnimationFrame(tick);
</script></html>'''


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report', type=Path)
    parser.add_argument('--scenario', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args=parser.parse_args(argv)
    if args.output.suffix.lower() != '.html':
        parser.error('--output must end in .html')
    report=json.loads(args.report.read_text())
    with args.report.with_suffix('.events.jsonl').open() as stream:
        events=[json.loads(line) for line in stream if line.strip()]
    manifest=yaml.safe_load(args.scenario.read_text())
    replay=MissionReplay(report,events,manifest)
    path=export(replay,args.output,title=args.report.stem)
    print(f'Open in your browser: {path.resolve()} ({path.stat().st_size/1e6:.1f} MB)')


if __name__=='__main__':main()
