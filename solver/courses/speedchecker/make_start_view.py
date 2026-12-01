#!/usr/bin/env python3
"""Interactive perspective of DDP starts, truncated at the first timer trigger."""
import base64
import gzip
import json
from pathlib import Path

DIR = Path(__file__).resolve().parent / 'runs/bounce_ddp_views'
data = json.loads((DIR / 'start_perspective.json').read_text())
packed = base64.b64encode(gzip.compress(json.dumps(data, separators=(',', ':')).encode())).decode()
html = '''<!doctype html><html><head><meta charset="utf-8"><style>
body{margin:0;font-family:var(--font-sans);color:var(--foreground)}
.controls{display:flex;align-items:center;gap:10px;flex-wrap:wrap;font-size:12px;margin:10px 0}
button,select{font:inherit;background:var(--secondary);color:var(--foreground);border:1px solid var(--border);border-radius:var(--radius);padding:6px 9px;cursor:pointer}
label{display:inline-flex;align-items:center;gap:6px}input{accent-color:var(--primary)}input[type=range]{width:190px}output{min-width:44px;font-variant-numeric:tabular-nums}
.legend{display:flex;gap:12px;flex-wrap:wrap;font-size:11px;margin:10px 0}.key{display:inline-block;width:15px;height:3px;vertical-align:middle;margin-right:4px}.muted{color:var(--muted-foreground)}
#info{font-size:12px;line-height:1.6;min-height:38px;margin:10px 0}.plot{position:relative;overflow:hidden;border-radius:var(--radius)}.plot img{display:block;width:100%;height:auto}.plot svg{position:absolute;inset:0;width:100%;height:100%}.run path{fill:none;vector-effect:non-scaling-stroke;stroke-linecap:round;stroke-linejoin:round}.prefix{stroke-dasharray:3 3}.run.hidden{display:none}.run.dim{opacity:.035}.run.focus .suffix{stroke-width:3}.hit{cursor:pointer}.note{font-size:12px;color:var(--muted-foreground);line-height:1.5;margin:10px 0}
</style></head><body>
<div class="controls"><label>Max completion time <input id="maximum" type="range" min="6.3" max="12" step="0.01"><output id="value"></output></label><span id="count"></span><select id="choose" aria-label="Isolate a run"><option value="">Isolate a run…</option></select><button id="all">Show all</button><label><input id="setup" type="checkbox" checked> Frozen setup</label></div>
<div class="legend" id="legend"><span class="muted">Fractional completion time</span></div>
<div id="info">Hover a path to inspect it. Click to isolate a run.</div>
<div class="plot"><img src="BACKGROUND_IMAGE" width="1500" height="950" alt="Perspective looking into the Speedchecker start room"><svg id="paths" viewBox="0 0 1500 950" role="img" aria-label="DDP start trajectories ending at each run's first timer-start tick"></svg></div>
<div class="note">Every path ends at its first timer-start tick; dots mark those endpoints. Dashed: frozen setup. Solid: optimized start. All runs are retained. Times up to 7 s use 90% of the color scale; slower runs share the remaining 10%. The slider filters the full run’s time. White dashed wireframe: start-area box. Camera looks in from the left. Roof and lower course geometry are cut away.</div>
<script>
const packed='PACKED_DATA';
const bytes=Uint8Array.from(atob(packed),c=>c.charCodeAt(0));
new Response(new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'))).json().then(data=>{
 const ns='http://www.w3.org/2000/svg',node=(tag,a)=>{const e=document.createElementNS(ns,tag);for(const[k,v]of Object.entries(a))e.setAttribute(k,v);return e};
 const byId=Object.fromEntries(data.paths.map(r=>[r.index,r])),svg=document.querySelector('#paths'),slider=document.querySelector('#maximum'),choose=document.querySelector('#choose');
 const min=Math.min(...data.paths.map(r=>r.seconds)),full=data.maximum;
 slider.min=(Math.floor(min*100)/100).toFixed(2);slider.max=full.toFixed(2);slider.value=full;
 let maximum=full,selected=null,hovered=null;
 const pad=i=>String(i).padStart(3,'0'),path=ps=>ps.length?'M'+ps.map(p=>p.map(v=>v.toFixed(1)).join(',')).join(' L'):'';
 for(const edge of data.start_box){
  svg.append(node('path',{d:path(edge),fill:'none',stroke:'#343638','stroke-width':3,'stroke-opacity':.5,'stroke-dasharray':'7 5','vector-effect':'non-scaling-stroke','pointer-events':'none'}));
  svg.append(node('path',{d:path(edge),fill:'none',stroke:'#fff','stroke-width':1.1,'stroke-opacity':.85,'stroke-dasharray':'7 5','vector-effect':'non-scaling-stroke','pointer-events':'none'}));
 }
 data.colors.forEach(([s,c],j)=>{const e=document.createElement('span');e.innerHTML=`<i class="key" style="background:#${c.toString(16).padStart(6,'0')}"></i>${s.toFixed(2)} s`;document.querySelector('#legend').append(e)});
 data.paths.slice().sort((a,b)=>a.seconds-b.seconds||a.index-b.index).forEach(r=>{const o=document.createElement('option');o.value=r.index;o.textContent=`${pad(r.index)} · ${r.seconds.toFixed(3)} s`;choose.append(o)});
 function refresh(){
  const focus=selected??hovered;let count=0;
  document.querySelectorAll('.run').forEach(g=>{const r=byId[g.dataset.id],hide=r.seconds>maximum+1e-9;g.classList.toggle('hidden',hide);g.classList.toggle('dim',focus!==null&&r.index!==focus);g.classList.toggle('focus',r.index===focus);if(!hide)count++});
  document.querySelectorAll('.prefix').forEach(p=>p.style.display=document.querySelector('#setup').checked?'':'none');
  for(const o of choose.options)if(o.value)o.disabled=byId[o.value].seconds>maximum+1e-9;
  document.querySelector('#value').textContent=maximum.toFixed(2)+' s';document.querySelector('#count').textContent=`${count} / ${data.paths.length} runs`;
  const r=byId[focus];document.querySelector('#info').textContent=r?`Run ${pad(r.index)} · completion ${r.seconds.toFixed(4)} s · timer starts ${r.timer-r.reset} ticks after reset (trajectory tick ${r.timer})`:'Hover a path to inspect it. Click to isolate a run.';
 }
 function select(id){selected=selected===id?null:id;hovered=null;choose.value=selected??'';refresh()}
 for(const r of data.paths){const g=node('g',{class:'run','data-id':r.index});
  g.append(node('path',{d:path(r.prefix),class:'prefix',stroke:r.color,'stroke-width':1.1,opacity:.3}));
  g.append(node('path',{d:path(r.suffix),class:'suffix',stroke:r.color,'stroke-width':1.5,opacity:.8}));
  g.append(node('circle',{cx:r.endpoint[0],cy:r.endpoint[1],r:3.7,fill:r.color,stroke:'#fff','stroke-width':.9}));
  g.append(node('path',{d:path([...r.prefix,...r.suffix]),class:'hit',stroke:'transparent','stroke-width':6,'pointer-events':'stroke'}));
  g.onpointerenter=()=>{hovered=r.index;refresh()};g.onpointerleave=()=>{hovered=null;refresh()};g.onclick=()=>select(r.index);svg.append(g);
 }
 slider.oninput=()=>{maximum=Number(slider.value);if(selected&&byId[selected].seconds>maximum){selected=null;choose.value=''}hovered=null;refresh()};
 choose.onchange=()=>{selected=Number(choose.value)||null;hovered=null;refresh()};document.querySelector('#setup').onchange=refresh;
 document.querySelector('#all').onclick=()=>{maximum=full;slider.value=full;selected=null;hovered=null;choose.value='';refresh()};
 refresh();window.startView={select,filter:t=>{slider.value=t;slider.oninput()}};
});
</script></body></html>'''.replace('PACKED_DATA', packed).replace('BACKGROUND_IMAGE', str(DIR / 'start_perspective_background.png'))
(DIR / 'start_perspective.html').write_text(html)
print(DIR / 'start_perspective.html')
