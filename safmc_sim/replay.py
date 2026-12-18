"""Self-contained HTML replay of one run (no external libraries)."""
from __future__ import annotations

import base64
import json

import numpy as np

from .dynamics import PHASE_NAMES


def _walls(ws):
    return [[round(w.x0, 2), round(w.y0, 2), round(w.x1, 2), round(w.y1, 2), round(w.t, 2), w.kind] for w in ws]


def build_payload(sim, results, title="SAFMC 2027 swarm run"):
    a = sim.arena
    kn = sim.truth_kn
    cov = np.packbits(kn.searched.astype(np.uint8).ravel())
    ev = []
    for (t, kind, i, data) in sim.events:
        if kind in ("detect", "landed", "report", "run_start"):
            ev.append([t, kind, i, data if not isinstance(data, np.ndarray) else data.tolist()])
    for (t, i, reason, pos, ph) in sim.swarm.crash_log:
        ev.append([t, "crash", i, reason])
    ev.sort(key=lambda e: e[0])
    return {
        "title": title,
        "W": a.W, "H": a.H, "y_band": a.y_band, "y_unknown": a.y_unknown, "x_known": a.x_known,
        "door": [round(a.door[0], 2), round(a.door[1], 2)],
        "walls": _walls(a.walls), "prior": _walls(a.prior_walls),
        "pillars": np.round(a.pillars, 2).tolist(),
        "zones": [[z[0], z[1], z[2], z[3], z[4]] for z in a.zones],
        "targets": [[t.id, t.type, round(t.x, 2), round(t.y, 2)] for t in a.targets],
        "roles": sim.roles, "group": sim.group.tolist(),
        "frames": sim.frames,
        "events": ev,
        "cov": {"nx": kn.nx, "ny": kn.ny, "res": kn.res, "ox": kn.ox, "oy": kn.oy,
                "bits": base64.b64encode(cov.tobytes()).decode()},
        "results": {k: v for k, v in results.items() if not isinstance(v, (dict, list))},
        "crashes": results.get("crash_reasons", {}),
        "config": {"strategy": sim.cfg.strategy.name, "loc": sim.cfg.loc.method, "comms": sim.cfg.comms.protocol,
                   "n": sim.N, "speed": sim.cfg.nav.speed, "alloc": sim.cfg.tasks.allocation},
        "phases": PHASE_NAMES,
    }


def write_html(sim, results, path, title="SAFMC 2027 swarm run"):
    payload = build_payload(sim, results, title)
    html = TEMPLATE.replace("__DATA__", json.dumps(payload, separators=(",", ":"))).replace("__TITLE__", title)
    with open(path, "w") as f:
        f.write(html)
    return path


TEMPLATE = r"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>__TITLE__</title>
<meta name="claude:search" content="Replay of one simulated drone-swarm search-and-rescue mission. Play or scrub the timeline to watch drones take off, search, find victim markers and land. Side panel shows the score, the drones and the key events.">
<style>
:root{color-scheme:light;
 --page:#f9f9f9;--surface:#ffffff;--ink:#191919;--ink2:#666666;--grid:#e7e7e7;--axis:#c2c2c2;--ring:rgba(11,11,11,.10);
 --wash:#f1f1ef;--cov:#84b9f3;--good:#0aac23;--crit:#dc3c3d;--fire:#ec4647;--sel:#191919;
 --s1:#257de0;--s2:#f47230;--s3:#00b894;--s4:#f2a600;--s5:#ee7fac;--s6:#008a17;--s7:#6a4ce2;--s8:#ec4647}
@media (prefers-color-scheme:dark){:root{color-scheme:dark;
 --page:#0b0b0b;--surface:#191919;--ink:#efefef;--ink2:#9c9c9c;--grid:#2a2a2a;--axis:#474747;--ring:rgba(255,255,255,.10);
 --wash:#222222;--cov:#1757ac;--good:#0aac23;--crit:#eb6263;--fire:#eb6263;--sel:#efefef;
 --s1:#338ced;--s2:#e76624;--s3:#00a888;--s4:#d28e05;--s5:#e24d8b;--s6:#0aac23;--s7:#9887ef;--s8:#eb6263}}
*{box-sizing:border-box}
html,body{margin:0;background:var(--page);color:var(--ink);font:14px/1.45 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif}
button{font:inherit;color:inherit}
.app{max-width:1280px;margin:0 auto;padding:16px}
header{display:flex;flex-wrap:wrap;align-items:baseline;gap:4px 14px;margin:0 2px 12px}
h1{font-size:17px;font-weight:600;margin:0}
#sub{margin:0;color:var(--ink2);font-size:13px}
.layout{display:grid;grid-template-columns:minmax(0,1fr) 300px;gap:14px;align-items:start}
.card{background:var(--surface);border:1px solid var(--ring);border-radius:12px}
.stage{padding:12px}
.mapwrap{position:relative;margin:0 auto;width:min(100%,calc(74vh * var(--ar)))}
canvas{display:block;width:100%;height:auto;touch-action:manipulation;border-radius:8px}
.tip{position:absolute;pointer-events:none;background:var(--surface);border:1px solid var(--ring);border-radius:8px;
 box-shadow:0 4px 14px rgba(0,0,0,.12);padding:6px 9px;font-size:12px;line-height:1.4;white-space:nowrap;z-index:2}
.tip b{font-weight:600}.tip span{color:var(--ink2)}
/* playback bar */
.bar{display:flex;align-items:center;gap:10px;margin-top:12px}
.play{flex:none;width:40px;height:40px;border-radius:50%;border:0;background:var(--ink);color:var(--surface);cursor:pointer;display:grid;place-items:center}
.play svg{width:16px;height:16px;fill:currentColor}
.time{flex:none;font-variant-numeric:tabular-nums;font-size:13px;color:var(--ink2);min-width:92px}
.time b{color:var(--ink);font-weight:600}
.track{position:relative;flex:1;min-width:0;height:40px;display:flex;align-items:center}
.ticks{position:absolute;left:8px;right:8px;top:50%;height:0;pointer-events:none}
.ticks i{position:absolute;top:7px;width:2px;height:6px;margin-left:-1px;border-radius:1px;background:var(--ink2);opacity:.55}
.ticks i.c{background:var(--crit);opacity:1;height:8px}
input[type=range]{-webkit-appearance:none;appearance:none;width:100%;height:40px;background:transparent;margin:0;cursor:pointer}
input[type=range]::-webkit-slider-runnable-track{height:4px;border-radius:2px;background:linear-gradient(var(--ink),var(--ink)) 0/var(--p,0%) 100% no-repeat,var(--grid)}
input[type=range]::-moz-range-track{height:4px;border-radius:2px;background:var(--grid)}
input[type=range]::-moz-range-progress{height:4px;border-radius:2px;background:var(--ink)}
input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:16px;height:16px;margin-top:-6px;border-radius:50%;background:var(--surface);border:2px solid var(--ink)}
input[type=range]::-moz-range-thumb{width:12px;height:12px;border-radius:50%;background:var(--surface);border:2px solid var(--ink)}
.seg{flex:none;display:flex;background:var(--wash);border-radius:8px;padding:2px}
.seg button{border:0;background:transparent;padding:6px 8px;border-radius:6px;cursor:pointer;font-size:12px;color:var(--ink2);font-variant-numeric:tabular-nums}
.seg button[aria-pressed=true]{background:var(--surface);color:var(--ink);box-shadow:0 0 0 1px var(--ring)}
/* layers and key */
.row2{display:flex;flex-wrap:wrap;justify-content:space-between;gap:8px 16px;margin-top:8px}
.layers{display:flex;flex-wrap:wrap;gap:6px}
.layers button{border:1px solid var(--ring);background:transparent;color:var(--ink2);border-radius:999px;padding:4px 11px;font-size:12px;cursor:pointer}
.layers button[aria-pressed=true]{background:var(--wash);color:var(--ink);border-color:transparent}
.key{display:flex;flex-wrap:wrap;gap:4px 12px;font-size:12px;color:var(--ink2);align-items:center}
.key span{display:inline-flex;align-items:center;gap:5px}
.key svg{width:14px;height:14px}
/* side panel */
.side{padding:14px 14px 10px}
.hero{display:flex;align-items:baseline;gap:8px}
.hero .big{font-size:32px;font-weight:650;line-height:1}
.hero .of{color:var(--ink2);font-size:13px}
.lbl{font-size:12px;color:var(--ink2);margin-bottom:4px}
.stats{display:grid;grid-template-columns:1fr 1fr;gap:6px;margin:14px 0 4px}
.stat{background:var(--wash);border-radius:8px;padding:7px 9px}
.stat b{display:block;font-size:17px;font-weight:600;font-variant-numeric:tabular-nums}
.stat span{font-size:11.5px;color:var(--ink2)}
h2{font-size:12px;font-weight:600;color:var(--ink2);margin:16px 0 6px;display:flex;justify-content:space-between}
h2 small{font-weight:400}
.drones{display:grid;grid-template-columns:1fr 1fr;gap:2px 8px}
.dr{display:flex;align-items:center;gap:7px;border:0;background:transparent;padding:4px 4px;border-radius:6px;cursor:pointer;text-align:left;min-width:0}
.dr:hover{background:var(--wash)}.dr[aria-pressed=true]{background:var(--wash);box-shadow:inset 0 0 0 1px var(--axis)}
.chip{flex:none;width:20px;height:20px;border-radius:50%;display:grid;place-items:center;font-size:10.5px;font-weight:650;color:#fff}
.dr .m{min-width:0;display:flex;flex-direction:column;line-height:1.2}
.dr .m b{font-size:12px;font-weight:500;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.dr .m span{font-size:11px;color:var(--ink2);white-space:nowrap}
.batt{display:inline-block;width:22px;height:5px;border-radius:2px;background:var(--grid);vertical-align:1px;margin-left:4px;overflow:hidden}
.batt i{display:block;height:100%;background:var(--ink2)}
.dr.gone .chip{opacity:.35}
ol#log{list-style:none;margin:0;padding:0;max-height:220px;overflow:auto}
#log li{display:grid;grid-template-columns:44px 12px 1fr;gap:6px;align-items:baseline;padding:4px 4px;border-radius:6px;cursor:pointer;font-size:12.5px}
#log li:hover{background:var(--wash)}
#log time{color:var(--ink2);font-variant-numeric:tabular-nums;text-align:right}
#log .d{width:8px;height:8px;border-radius:50%;align-self:center}
#log li.crash{color:var(--crit)}
#log li.future{opacity:.35}
details{margin-top:14px;border-top:1px solid var(--grid);padding-top:8px}
summary{cursor:pointer;font-size:12px;color:var(--ink2);font-weight:600}
dl{display:grid;grid-template-columns:1fr auto;gap:3px 10px;margin:8px 0 2px;font-size:12.5px}
dt{color:var(--ink2)}dd{margin:0;font-variant-numeric:tabular-nums;text-align:right}
.empty{color:var(--ink2);font-size:12px;padding:4px}
@media (max-width:860px){.layout{grid-template-columns:1fr}.mapwrap{width:100%}.app{padding:10px}
 .stats{grid-template-columns:repeat(4,1fr)}.drones{grid-template-columns:repeat(auto-fill,minmax(130px,1fr))}}
@media (max-width:520px){.time{min-width:0}.time .tot{display:none}.seg button{padding:6px 6px}.stats{grid-template-columns:1fr 1fr}
 .layers button{padding:6px 11px}}
</style></head><body>
<div class="app">
<header><h1 id="ttl"></h1><p id="sub"></p></header>
<main class="layout">
 <section class="card stage">
  <div class="mapwrap" id="mw"><canvas id="cv" role="img" aria-label="Top-down map of the arena and drones"></canvas><div class="tip" id="tip" hidden></div></div>
  <div class="bar">
   <button class="play" id="play" aria-label="Play"><svg viewBox="0 0 16 16" id="pi"><path d="M4 2.5v11l9-5.5z"/></svg></button>
   <div class="time" id="tt"></div>
   <div class="track"><div class="ticks" id="ticks"></div><input type="range" id="sl" min="0" value="0" aria-label="Time"></div>
   <div class="seg" id="spd" role="group" aria-label="Speed"></div>
  </div>
  <div class="row2">
   <div class="layers" id="layers" role="group" aria-label="Layers"></div>
   <div class="key" id="key"></div>
  </div>
 </section>
 <aside class="card side">
  <div class="lbl">Final score</div>
  <div class="hero"><span class="big" id="score"></span><span class="of" id="of"></span></div>
  <div class="stats" id="now"></div>
  <h2><span>Drones</span><small id="colnote"></small></h2>
  <div class="drones" id="drones"></div>
  <h2><span>Events</span><small id="evn"></small></h2>
  <ol id="log"></ol>
  <details><summary>Final results</summary><dl id="kv"></dl></details>
 </aside>
</main>
</div>
<script>
const D=__DATA__;
const $=id=>document.getElementById(id);
const F=D.frames,N=F.length?F[0].p.length:0,O=0.4;
document.documentElement.style.setProperty('--ar',((D.W+2*O)/(D.H+2*O)).toFixed(4));
$('ttl').textContent=D.title;
const C=D.config;
$('sub').textContent=[`${C.n} drones`,`strategy ${C.strategy}`,`localisation ${C.loc}`,`radio ${C.comms}`,`search speed ${C.speed} m/s`].join(' · ');
const R=D.results;
$('score').textContent=R.score;$('of').textContent=`of ${R.max_possible} possible`;

// ---- colours: one hue per drone up to 8, otherwise one hue per role with the drone number on each dot
let css;function readCss(){const s=getComputedStyle(document.documentElement);css=k=>s.getPropertyValue('--'+k).trim()}readCss();
const ROLES=[...new Set(D.roles)];
// on a map every pair of colours can sit side by side, and only three hues stay apart for every kind of
// colour vision, so: up to three drones get their own hue; more drones are coloured by role (three hues at
// most, any further roles in grey) and each dot carries its number
const byRole=N>3;
function slot(i){if(!byRole)return i+1;const r=ROLES.indexOf(D.roles[i]);return r<3?r+1:0}
function col(i){const s=slot(i);return s?css('s'+s):css('ink2')}
function onCol(i){return '#ffffff'}
$('colnote').textContent=byRole?'colour shows the role':'';

const modeName=['waiting','searching','going to task','approaching','landing','landed','reporting','crashed','taking off','holding','battery landing','end landing'];
const TNAME={regular:'victim',bonus:'bonus victim',fire:'fire',comms:'comms marker'};

// ---- events
const EV=D.events.filter(e=>e[1]!=='run_start');
const tEnd=F.length?F[F.length-1].t:0,tStart=F.length?F[0].t:0;
function evText(e){
 if(e[1]==='detect')return `Drone ${e[2]} found ${TNAME[D.targets[e[3]][1]]} ${e[3]}`;
 if(e[1]==='landed'){const c=(e[3]||[]).map(q=>`${TNAME[D.targets[q][1]]} ${q}`);return `Drone ${e[2]} landed`+(c.length?` on ${c.join(', ')}`:'')}
 if(e[1]==='crash')return `Drone ${e[2]} crashed: ${e[3]}`;
 if(e[1]==='report')return `Drone ${e[2]} reported ${e[3][0]} rescued`;
 return e[1]}
// key events only: detections, landings on a target, crashes, reports
const KEYEV=EV.filter(e=>e[1]!=='landed'||(e[3]&&e[3].length));
$('evn').textContent=`${KEYEV.length}`;
$('ticks').innerHTML=KEYEV.filter(e=>e[1]==='detect'||e[1]==='crash').map(e=>`<i class="${e[1]==='crash'?'c':''}" style="left:${(100*(e[0]-tStart)/Math.max(tEnd-tStart,1e-6)).toFixed(2)}%"></i>`).join('');

// ---- final results
const pct=v=>v==null?'–':Math.round(v*100)+'%';
const rows=[['Victims rescued',`${R.regular_rescued} of ${R.regular_total}`],['Bonus victims rescued',`${R.bonus_rescued} of ${R.bonus_total}`],
 ['Fires put out',`${R.fires_extinguished} of ${R.fires_total}`],['Comms link (×1.5)',R.comms_link?'yes':'no'],['Reporting points',R.report_points],
 ['Reported vs true count',`${R.reported_count} vs ${R.true_rescued}`],['Run time',`${R.run_time_s} s`],['Floor searched',pct(R.coverage)],
 ['Unknown area searched',pct(R.coverage_unknown)],['Crashed drones',R.crashed],['Mean position error',`${R.loc_err_mean_m} m`],['Beacons delivered',pct(R.comms_pdr_beacon)]];
$('kv').innerHTML=rows.map(r=>`<dt>${r[0]}</dt><dd>${r[1]}</dd>`).join('');

// ---- state
let k=0,playing=false,acc=0,last=null,speed=10,sel=-1,hover=null;
const opt={trail:true,radio:false,est:false,goal:false,cov:false,prior:false};
const hasRadio=F.some(f=>f.l&&f.l.length);
if(!hasRadio)opt.radio=false;
const LAYERS=[['trail','Trails'],['radio','Radio links'],['est','Estimates'],['goal','Goals'],['cov','Searched floor'],['prior','Prior map']].filter(l=>l[0]!=='radio'||hasRadio);
$('layers').innerHTML=LAYERS.map(([k2,n])=>`<button data-k="${k2}" aria-pressed="${opt[k2]}">${n}</button>`).join('');
$('layers').onclick=e=>{const b=e.target.closest('button');if(!b)return;const q=b.dataset.k;opt[q]=!opt[q];b.setAttribute('aria-pressed',opt[q]);base=null;draw()};
$('spd').innerHTML=[1,4,10,30].map(s=>`<button data-s="${s}" aria-pressed="${s===speed}">${s}×</button>`).join('');
$('spd').onclick=e=>{const b=e.target.closest('button');if(!b)return;speed=+b.dataset.s;for(const x of $('spd').children)x.setAttribute('aria-pressed',x===b)};

// ---- target key (shapes, not colours, carry the type)
function keyIcon(tp,found){const c='currentColor';const f=found?c:'none';
 if(tp==='regular')return `<svg viewBox="0 0 14 14"><path d="M7 2l5 9H2z" fill="${f}" stroke="${c}" stroke-width="1.4" stroke-linejoin="round"/></svg>`;
 if(tp==='bonus')return `<svg viewBox="0 0 14 14"><path d="M7 1.5l1.6 3.6 3.9.4-2.9 2.6.9 3.8L7 10l-3.5 1.9.9-3.8L1.5 5.5l3.9-.4z" fill="${f}" stroke="${c}" stroke-width="1.2" stroke-linejoin="round"/></svg>`;
 if(tp==='fire')return `<svg viewBox="0 0 14 14"><path d="M7 2l4.5 5L7 12 2.5 7z" fill="${found?'var(--fire)':'none'}" stroke="var(--fire)" stroke-width="1.4" stroke-linejoin="round"/></svg>`;
 if(tp==='comms')return `<svg viewBox="0 0 14 14"><rect x="2.5" y="2.5" width="9" height="9" rx="1.5" fill="${f}" stroke="${c}" stroke-width="1.4"/></svg>`;
 if(tp==='rescued')return `<svg viewBox="0 0 14 14"><circle cx="7" cy="7" r="5" fill="none" stroke="var(--good)" stroke-width="2"/></svg>`;
 return ''}
const types=[...new Set(D.targets.map(t=>t[1]))];
$('key').innerHTML=types.map(t=>`<span>${keyIcon(t,true)}${TNAME[t]}</span>`).join('')+`<span>${keyIcon('rescued')}rescued</span><span style="opacity:.75">hollow = not found yet</span>`;

// ---- canvas
const cv=$('cv'),cx=cv.getContext('2d');let S=1,dpr=1,Wpx=0,Hpx=0,base=null;
const X=x=>(x+O)*S,Y=y=>(D.H+O-y)*S;
function resize(){const w=$('mw').clientWidth;dpr=window.devicePixelRatio||1;Wpx=w;Hpx=Math.round(w*(D.H+2*O)/(D.W+2*O));
 cv.width=Math.round(Wpx*dpr);cv.height=Math.round(Hpx*dpr);cv.style.height=Hpx+'px';S=Wpx/(D.W+2*O);base=null;draw()}
const covBits=Uint8Array.from(atob(D.cov.bits),c=>c.charCodeAt(0));
function covAt(i,j){const n=i*D.cov.nx+j;return (covBits[n>>3]>>(7-(n&7)))&1}
function buildBase(){
 base=document.createElement('canvas');base.width=cv.width;base.height=cv.height;const g=base.getContext('2d');g.setTransform(dpr,0,0,dpr,0,0);
 const R2=(x0,y0,x1,y1)=>[X(x0),Y(y1),(x1-x0)*S,(y1-y0)*S];
 g.fillStyle=css('surface');g.fillRect(...R2(0,0,D.W,D.H));
 // unknown part of the arena: a light wash, the known part stays plain
 g.fillStyle=css('wash');
 if(D.y_unknown<D.H)g.fillRect(...R2(0,Math.max(D.y_unknown,0),D.W,D.H));
 if(D.x_known<D.W&&D.y_unknown>D.y_band)g.fillRect(...R2(D.x_known,D.y_band,D.W,Math.min(D.y_unknown,D.H)));
 // 1 m grid
 g.strokeStyle=css('grid');g.lineWidth=1;g.beginPath();
 for(let x=1;x<D.W;x++){g.moveTo(Math.round(X(x))+.5,Y(D.H));g.lineTo(Math.round(X(x))+.5,Y(0))}
 for(let y=1;y<D.H;y++){g.moveTo(X(0),Math.round(Y(y))+.5);g.lineTo(X(D.W),Math.round(Y(y))+.5)}g.stroke();
 if(opt.cov){g.fillStyle=css('cov');g.globalAlpha=.45;for(let i=0;i<D.cov.ny;i++)for(let j=0;j<D.cov.nx;j++)if(covAt(i,j)){const x=D.cov.ox+j*D.cov.res,y=D.cov.oy+i*D.cov.res;g.fillRect(X(x),Y(y+D.cov.res),D.cov.res*S+.5,D.cov.res*S+.5)}g.globalAlpha=1}
 // region labels
 g.font='11px system-ui,sans-serif';g.fillStyle=css('ink2');g.textAlign='left';
 if(D.y_band>0.3&&D.y_band<D.H){g.strokeStyle=css('axis');g.setLineDash([4,4]);g.beginPath();g.moveTo(X(0),Y(D.y_band));g.lineTo(X(D.W),Y(D.y_band));g.stroke();g.setLineDash([]);g.fillText('start area',X(0)+6,Y(D.y_band)+14)}
 if(D.y_unknown<D.H-0.5)g.fillText('unknown area',X(0)+6,Y(D.H)+14);
 for(const z of D.zones){g.strokeStyle=css('axis');g.setLineDash([3,3]);g.lineWidth=1;g.strokeRect(...R2(z[1],z[2],z[3],z[4]));g.setLineDash([]);
  g.fillStyle=css('ink2');g.textAlign='center';g.fillText(z[0],X((z[1]+z[3])/2),Y((z[2]+z[4])/2)+4)}
 if(opt.prior){g.setLineDash([5,4]);g.strokeStyle=css('s7');g.lineWidth=1.5;for(const w of D.prior){if(w[5]==='net')continue;g.beginPath();g.moveTo(X(w[0]),Y(w[1]));g.lineTo(X(w[2]),Y(w[3]));g.stroke()}g.setLineDash([])}
 // walls and nets
 g.strokeStyle=css('axis');g.lineWidth=1;g.strokeRect(X(0)+.5,Y(D.H)+.5,D.W*S-1,D.H*S-1);
 g.lineCap='round';
 for(const w of D.walls){g.beginPath();g.moveTo(X(w[0]),Y(w[1]));g.lineTo(X(w[2]),Y(w[3]));
  if(w[5]==='net'){g.strokeStyle=css('ink2');g.lineWidth=1.5;g.setLineDash([2,4])}else{g.strokeStyle=css('ink');g.lineWidth=Math.max(2.5,w[4]*S);g.setLineDash([])}g.stroke()}
 g.setLineDash([]);
 for(const p of D.pillars){g.fillStyle=css('ink2');g.beginPath();g.arc(X(p[0]),Y(p[1]),Math.max(3,p[2]*S),0,7);g.fill()}
 // scale bar
 const sb=D.W>=12?2:1;const x0=X(D.W)-sb*S-6,y0=Y(0)+O*S*0.62;g.strokeStyle=css('ink2');g.lineWidth=1.5;g.beginPath();g.moveTo(x0,y0-3);g.lineTo(x0,y0);g.lineTo(x0+sb*S,y0);g.lineTo(x0+sb*S,y0-3);g.stroke();
 g.fillStyle=css('ink2');g.textAlign='right';g.fillText(`${sb} m`,x0-5,y0+4);
}
function shape(g,tp,x,y,r){g.beginPath();
 if(tp==='regular'){g.moveTo(x,y-r);g.lineTo(x+r*.95,y+r*.7);g.lineTo(x-r*.95,y+r*.7);g.closePath()}
 else if(tp==='bonus'){for(let q=0;q<10;q++){const a=-Math.PI/2+q*Math.PI/5,rr=q%2?r*.48:r*1.1;g.lineTo(x+rr*Math.cos(a),y+rr*Math.sin(a))}g.closePath()}
 else if(tp==='fire'){g.moveTo(x,y-r);g.lineTo(x+r,y);g.lineTo(x,y+r);g.lineTo(x-r,y);g.closePath()}
 else{g.roundRect?g.roundRect(x-r*.8,y-r*.8,r*1.6,r*1.6,2):g.rect(x-r*.8,y-r*.8,r*1.6,r*1.6)}}
function targetState(t){const found=new Set(),rescued=new Set();
 for(const e of EV){if(e[0]>t)break;if(e[1]==='detect')found.add(e[3]);if(e[1]==='landed'&&e[3])for(const q of e[3]){rescued.add(q);found.add(q)}}
 return {found,rescued}}
function drawTargets(st){
 const comms=D.targets.filter(g=>g[1]==='comms');
 if(comms.length===2&&comms.every(g=>st.rescued.has(g[0]))){cx.strokeStyle=css('good');cx.lineWidth=2;cx.setLineDash([6,5]);cx.beginPath();cx.moveTo(X(comms[0][2]),Y(comms[0][3]));cx.lineTo(X(comms[1][2]),Y(comms[1][3]));cx.stroke();cx.setLineDash([]);
  const mx=X((comms[0][2]+comms[1][2])/2),my=Y((comms[0][3]+comms[1][3])/2);cx.font='600 11px system-ui,sans-serif';cx.textAlign='center';cx.fillStyle=css('surface');cx.fillRect(mx-30,my-9,60,16);cx.fillStyle=css('ink');cx.fillText('comms link',mx,my+3)}
 for(const g of D.targets){const [id,tp,x,y]=g;const xx=X(x),yy=Y(y),r=Math.max(6,0.17*S),f=st.found.has(id);
  if(tp==='fire'){cx.strokeStyle=css('fire');cx.globalAlpha=.35;cx.lineWidth=1;cx.setLineDash([3,4]);cx.beginPath();cx.arc(xx,yy,2.5*S,0,7);cx.stroke();cx.setLineDash([]);cx.globalAlpha=1}
  const c=tp==='fire'?css('fire'):css('ink');
  if(st.rescued.has(id)){cx.strokeStyle=css('good');cx.lineWidth=2.5;cx.beginPath();cx.arc(xx,yy,r+6,0,7);cx.stroke()}
  shape(cx,tp,xx,yy,r);cx.lineJoin='round';
  if(f){cx.fillStyle=c;cx.fill();cx.strokeStyle=css('surface');cx.lineWidth=1.5;cx.stroke()}
  else{cx.globalAlpha=.6;cx.strokeStyle=tp==='fire'?c:css('ink2');cx.lineWidth=1.5;cx.stroke();cx.globalAlpha=1}}
}
function alphaFor(i){return sel<0||sel===i?1:0.3}
function draw(){
 if(!F.length||!Wpx)return;
 if(!base)buildBase();
 cx.setTransform(1,0,0,1,0,0);cx.clearRect(0,0,cv.width,cv.height);cx.drawImage(base,0,0);cx.setTransform(dpr,0,0,dpr,0,0);
 const f=F[k],t=f.t,st=targetState(t);
 drawTargets(st);
 // radio links heard in the last moment
 if((opt.radio||sel>=0)&&f.l){cx.strokeStyle=css('ink2');cx.lineWidth=1;cx.globalAlpha=sel>=0?.5:.18;cx.beginPath();
  for(const [a,b] of f.l){if(sel>=0&&a!==sel&&b!==sel)continue;cx.moveTo(X(f.p[a][0]),Y(f.p[a][1]));cx.lineTo(X(f.p[b][0]),Y(f.p[b][1]))}cx.stroke();cx.globalAlpha=1}
 // trails: last 20 s, fading out
 if(opt.trail){const dtf=F.length>1?(F[1].t-F[0].t):0.25,n=Math.max(4,Math.round(20/dtf)),k0=Math.max(0,k-n);cx.lineWidth=2;cx.lineCap='round';cx.beginPath();
  for(let i=0;i<N;i++){cx.strokeStyle=col(i);for(let q=k0+1;q<=k;q++){if(F[q].ph[i]===0||F[q-1].ph[i]===0)continue;const a=F[q-1].p[i],b=F[q].p[i];
   const band=Math.ceil(4*(q-k0)/(k-k0));if(q===k0+1||band!==Math.ceil(4*(q-1-k0)/(k-k0))){cx.stroke();cx.globalAlpha=0.12*band*alphaFor(i);cx.beginPath();cx.moveTo(X(a[0]),Y(a[1]))}
   cx.lineTo(X(b[0]),Y(b[1]))}cx.stroke();cx.beginPath()}cx.globalAlpha=1}
 const rD=Math.max(8,0.14*S);
 for(let i=0;i<N;i++){const p=f.p[i],e=f.e[i],ph=f.ph[i],c=col(i),x=X(p[0]),y=Y(p[1]);cx.globalAlpha=alphaFor(i);
  if(opt.goal&&f.g[i]&&ph>=1&&ph<=2){cx.strokeStyle=c;cx.lineWidth=1;cx.setLineDash([2,4]);cx.beginPath();cx.moveTo(x,y);cx.lineTo(X(f.g[i][0]),Y(f.g[i][1]));cx.stroke();cx.setLineDash([]);
   const gx=X(f.g[i][0]),gy=Y(f.g[i][1]);cx.beginPath();cx.moveTo(gx-4,gy-4);cx.lineTo(gx+4,gy+4);cx.moveTo(gx+4,gy-4);cx.lineTo(gx-4,gy+4);cx.stroke()}
  if(opt.est&&ph>=1&&ph<=3){cx.strokeStyle=c;cx.lineWidth=1.2;cx.beginPath();cx.moveTo(x,y);cx.lineTo(X(e[0]),Y(e[1]));cx.stroke();cx.setLineDash([2,2]);cx.beginPath();cx.arc(X(e[0]),Y(e[1]),rD,0,7);cx.stroke();cx.setLineDash([])}
  if(ph===5){cx.strokeStyle=css('crit');cx.lineWidth=2.5;const r=rD*.75;cx.beginPath();cx.moveTo(x-r,y-r);cx.lineTo(x+r,y+r);cx.moveTo(x+r,y-r);cx.lineTo(x-r,y+r);cx.stroke();cx.globalAlpha=1;continue}
  // heading tick
  if(ph>=1&&ph<=3){const yw=f.y[i];cx.strokeStyle=c;cx.lineWidth=2.5;cx.lineCap='round';cx.beginPath();cx.moveTo(x+rD*Math.cos(yw),y-rD*Math.sin(yw));cx.lineTo(x+(rD+5)*Math.cos(yw),y-(rD+5)*Math.sin(yw));cx.stroke()}
  cx.beginPath();cx.arc(x,y,rD,0,7);
  if(ph===0){cx.fillStyle=css('surface');cx.fill();cx.strokeStyle=c;cx.lineWidth=1.5;cx.stroke()}
  else{cx.fillStyle=c;if(ph===4)cx.globalAlpha*=.55;cx.fill();cx.globalAlpha=alphaFor(i);cx.strokeStyle=css('surface');cx.lineWidth=2;cx.stroke()}
  if(sel===i){cx.strokeStyle=css('sel');cx.lineWidth=1.5;cx.beginPath();cx.arc(x,y,rD+4,0,7);cx.stroke()}
  cx.fillStyle=ph===0?c:onCol(i);cx.font=`650 ${rD>10?11:9.5}px system-ui,sans-serif`;cx.textAlign='center';cx.textBaseline='middle';cx.fillText(i,x,y+.5);cx.textBaseline='alphabetic';
  cx.globalAlpha=1}
 panel(f,st);
}
// ---- side panel, updated per frame
let lastLog='',lastDr='';
function panel(f,st){
 const t=f.t;let air=0,landed=0,crashed=0;for(const ph of f.ph){if(ph>=1&&ph<=3)air++;else if(ph===4)landed++;else if(ph===5)crashed++}
 const vict=D.targets.filter(g=>g[1]==='regular'||g[1]==='bonus');
 const vf=vict.filter(g=>st.found.has(g[0])).length,vr=vict.filter(g=>st.rescued.has(g[0])).length;
 $('now').innerHTML=[[`${vf}/${vict.length}`,'victims found'],[vr,'victims covered'],[air,'in the air'],[crashed,crashed?'crashed':'crashed']].map(([v,l],q)=>`<div class="stat"><b${q===3&&crashed?' style="color:var(--crit)"':''}>${v}</b><span>${l}</span></div>`).join('');
 $('tt').innerHTML=`<b>${(t-tStart).toFixed(0)} s</b><span class="tot"> / ${(tEnd-tStart).toFixed(0)} s</span>`;
 sl.value=k;sl.style.setProperty('--p',(100*k/Math.max(F.length-1,1))+'%');
 const dh=[];for(let i=0;i<N;i++){const m=f.m?modeName[f.m[i]]||'':['waiting','taking off','flying','landing','landed','crashed'][f.ph[i]];const b=f.b?f.b[i]:null;
  dh.push(`<button class="dr${f.ph[i]===5?' gone':''}" data-i="${i}" aria-pressed="${sel===i}"><span class="chip" style="background:${col(i)};color:${onCol(i)}">${i}</span><span class="m"><b>${byRole?D.roles[i]:'Drone '+i}</b><span>${f.ph[i]===5?'crashed':m}${b!=null&&f.ph[i]!==5?`<span class="batt" title="battery ${Math.round(b*100)}%"><i style="width:${Math.round(b*100)}%"></i></span>`:''}</span></span></button>`)}
 const dhs=dh.join('');if(dhs!==lastDr){lastDr=dhs;$('drones').innerHTML=dhs}
 // events: newest first, up to now
 const past=KEYEV.filter(e=>e[0]<=t);const key=past.length+'|'+sel;
 if(key!==lastLog){lastLog=key;
  $('log').innerHTML=past.length?past.slice().reverse().map(e=>`<li class="${e[1]==='crash'?'crash':''}" data-t="${e[0]}"><time>${(e[0]-tStart).toFixed(0)} s</time><span class="d" style="background:${col(e[2])}"></span><span>${e[1]==='crash'?'✕ ':''}${evText(e)}</span></li>`).join(''):'<li class="empty">Nothing yet. Press play.</li>'}
}
$('drones').onclick=e=>{const b=e.target.closest('.dr');if(!b)return;const i=+b.dataset.i;sel=sel===i?-1:i;draw()};
$('log').onclick=e=>{const li=e.target.closest('li[data-t]');if(!li)return;seek(+li.dataset.t)};
function seek(t){let q=0;while(q<F.length-1&&F[q].t<t)q++;k=q;acc=0;draw()}
// ---- hover / tap tooltip
function pick(mx,my){const f=F[k];let best=null,bd=16;
 for(let i=0;i<N;i++){const d=Math.hypot(X(f.p[i][0])-mx,Y(f.p[i][1])-my);if(d<bd){bd=d;best={d:i}}}
 if(!best){bd=14;for(const g of D.targets){const d=Math.hypot(X(g[2])-mx,Y(g[3])-my);if(d<bd){bd=d;best={t:g}}}}
 return best}
function showTip(ev){const r=cv.getBoundingClientRect(),mx=ev.clientX-r.left,my=ev.clientY-r.top,h=pick(mx,my),tip=$('tip');
 if(!h){tip.hidden=true;cv.style.cursor='default';return}cv.style.cursor='pointer';const f=F[k];let html;
 if(h.d!=null){const i=h.d,ph=f.ph[i],m=f.m?modeName[f.m[i]]:'';const err=Math.hypot(f.p[i][0]-f.e[i][0],f.p[i][1]-f.e[i][1]);
  html=`<b>Drone ${i}</b> <span>${D.roles[i]}</span><br>${ph===5?'crashed':m}<br><span>position error</span> ${err.toFixed(2)} m`+(f.b?`<br><span>battery</span> ${Math.round(f.b[i]*100)}%`:'')}
 else{const g=h.t,st=targetState(f.t);html=`<b>${TNAME[g[1]]} ${g[0]}</b><br>${st.rescued.has(g[0])?'covered by a landed drone':st.found.has(g[0])?'found':'not found yet'}`}
 tip.innerHTML=html;tip.hidden=false;const tw=tip.offsetWidth;tip.style.left=Math.min(Math.max(mx+12,0),r.width-tw-4)+'px';tip.style.top=Math.max(my-48,0)+'px'}
cv.addEventListener('pointermove',showTip);cv.addEventListener('pointerdown',showTip);cv.addEventListener('pointerleave',()=>$('tip').hidden=true);
cv.addEventListener('click',ev=>{const r=cv.getBoundingClientRect(),h=pick(ev.clientX-r.left,ev.clientY-r.top);if(h&&h.d!=null){sel=sel===h.d?-1:h.d;draw()}});
// ---- playback
const sl=$('sl');sl.max=Math.max(F.length-1,0);
const PLAY='<path d="M4 2.5v11l9-5.5z"/>',PAUSE='<path d="M3.5 2.5h3v11h-3zM9.5 2.5h3v11h-3z"/>';
function setPlaying(p){playing=p;$('pi').innerHTML=p?PAUSE:PLAY;$('play').setAttribute('aria-label',p?'Pause':'Play')}
$('play').onclick=()=>{if(!playing&&k>=F.length-1)k=0;setPlaying(!playing)};
sl.oninput=()=>{k=parseInt(sl.value);acc=0;draw()};
document.addEventListener('keydown',e=>{if(e.target.tagName==='INPUT'&&e.key!==' ')return;
 if(e.key===' '){e.preventDefault();$('play').click()}else if(e.key==='ArrowRight'||e.key==='ArrowLeft'){e.preventDefault();seek(F[k].t+(e.key==='ArrowRight'?1:-1)*(e.shiftKey?10:2))}});
function loop(ts){if(playing){if(last!==null){const fr=F.length>1?(F[1].t-F[0].t):0.25;acc+=(ts-last)/1000*speed/fr;const n=Math.floor(acc);
 if(n>0){acc-=n;k=Math.min(F.length-1,k+n);draw();if(k>=F.length-1)setPlaying(false)}}last=ts}else last=null;requestAnimationFrame(loop)}
matchMedia('(prefers-color-scheme: dark)').addEventListener('change',()=>{readCss();base=null;lastLog='';lastDr='';draw()});
new ResizeObserver(resize).observe($('mw'));resize();requestAnimationFrame(loop);
</script></body></html>
"""
