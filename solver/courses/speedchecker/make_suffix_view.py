#!/usr/bin/env python3
"""Build a standalone interactive overlay on the view crate's world renders."""
import argparse
import base64
import gzip
import json
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--regularized', action='store_true')
args = parser.parse_args()
DIR = Path(__file__).resolve().parent / 'runs' / ('regularized_views' if args.regularized else 'suffix_views')
data = json.loads((DIR / 'projection.json').read_text())
for panel in data['panels']:
    for r in panel['paths']:
        r['clean'] = [round(v, 1) for v in r['clean']]
        r['bounces'] = [[round(v, 1) for v in p] for p in r['bounces']]
        r['clean_position'] = [round(v, 2) for v in r['clean_position']]
        r['clean_speed'] = round(r['clean_speed'], 3)
packed = base64.b64encode(gzip.compress(json.dumps(data, separators=(',', ':')).encode())).decode()
html = '''<!doctype html><html><head><meta charset="utf-8"><style>
body{margin:0;font-family:var(--font-sans);color:var(--foreground)}
.controls{display:flex;gap:7px;flex-wrap:wrap;align-items:center;margin:8px 0}.controls button,.controls select{background:var(--secondary);color:var(--foreground);border:1px solid var(--border);border-radius:var(--radius);font:inherit;font-size:12px;padding:6px 9px;cursor:pointer}.controls button.active{border-color:var(--primary);box-shadow:0 0 0 1px var(--primary)}
.legend{display:flex;gap:11px;flex-wrap:wrap;font-size:11px;margin:12px 0}.swatch{display:inline-block;width:14px;height:4px;vertical-align:middle;margin-right:4px}.muted{color:var(--muted-foreground)}
.filters{display:flex;align-items:center;gap:10px;font-size:12px;margin:10px 0}.filters input[type=range]{width:140px;accent-color:var(--primary)}
#info{font-size:12px;min-height:35px;margin:12px 0;color:var(--muted-foreground);line-height:1.5}.layout{display:grid;grid-template-columns:minmax(120px,.3fr) minmax(0,1fr);gap:12px}.zooms{display:grid;align-content:start;gap:12px}.caption{font-size:12px;margin:0 0 5px}.plot{position:relative;overflow:hidden;background:var(--secondary);border-radius:var(--radius)}.plot img{width:100%;height:auto;display:block}.plot svg{position:absolute;inset:0;width:100%;height:100%}.run{transition:opacity 100ms}.run path{vector-effect:non-scaling-stroke;fill:none;stroke-linejoin:round;stroke-linecap:round}.frozen{stroke-dasharray:3 3}.run.hidden{display:none}.run.dim{opacity:.035}.run.focus path.flight{stroke-width:2.7!important}.run.focus .begin{r:7px}.note{font-size:11px;line-height:1.6;color:var(--muted-foreground);margin:12px 0}.check{white-space:nowrap}details{margin:12px 0}summary{cursor:pointer;font-size:12px;color:var(--muted-foreground)}
@media(max-width:460px){.layout{grid-template-columns:minmax(85px,.32fr) minmax(0,1fr);gap:7px}.zooms{gap:10px}.filters{flex-wrap:wrap}.legend{gap:9px}}
</style></head><body>
<div class="legend" id="legend"><span class="muted">Completion time · fast → slow</span></div>
<div class="controls"><button id="all" class="active">All 78</button><button id="seven">≤ 7.00 s</button><button id="fast">≤ 6.70 s</button><button id="best">Best: 061</button><select id="choose" aria-label="Isolate a run"><option value="">Isolate a run…</option></select></div>
<div class="filters"><span id="count">78 runs</span><label>Max time <input id="limit" type="range" min="6.45" max="11.35" step="0.05" value="11.35"><span id="limittext">all</span></label><label class="check"><input id="setup" type="checkbox" checked> Show frozen setup</label></div>
<div id="info">Hover a path to inspect it. Click to isolate; click it again to restore all runs.</div>
<div class="layout"><section><div class="caption">Whole course · top</div><div id="course_top" class="plot"></div></section><div class="zooms"><section><div class="caption">Start zoom · top</div><div id="start_top" class="plot"></div></section><section><div class="caption">Start zoom · side</div><div id="start_side" class="plot"></div></section></div></div>
<div class="note">Colored dashed paths: frozen setup. Solid paths: optimized clean suffix. Rings: clean suffix begins. Small dots: ehop landings. Gray dashed box: fitted start area. All views use the same time colors.</div>
<details><summary>Whole-course side view</summary><div id="course_side" class="plot"></div></details>
<script>
const packed='PACKED_DATA';
const directory='IMAGE_DIRECTORY';
const bytes=Uint8Array.from(atob(packed),c=>c.charCodeAt(0));
new Response(new Blob([bytes]).stream().pipeThrough(new DecompressionStream('gzip'))).json().then(data=>{
 const ns='http://www.w3.org/2000/svg', node=(tag,attrs)=>{const e=document.createElementNS(ns,tag);for(const[k,v]of Object.entries(attrs))e.setAttribute(k,v);return e};
 const rows=data.panels[0].paths, byId=Object.fromEntries(rows.map(r=>[r.index,r]));
 let selected=null,hovered=null,maximum=Math.max(...rows.map(r=>r.seconds));const full=maximum;
 const range=document.querySelector('#limit');range.max=full.toFixed(2);range.value=full;
 data.colors.forEach(([s,c])=>{const l=document.createElement('span');l.innerHTML=`<i class="swatch" style="background:#${c.toString(16).padStart(6,'0')}"></i>${s.toFixed(2)}s`;document.querySelector('#legend').append(l)});
 rows.slice().sort((a,b)=>a.seconds-b.seconds||a.index-b.index).forEach(r=>{const o=document.createElement('option');o.value=r.index;o.textContent=`${String(r.index).padStart(3,'0')} · ${r.seconds.toFixed(2)}s`;document.querySelector('#choose').append(o)});
 const points=ps=>ps.map(p=>p.map(v=>v.toFixed(1)).join(',')).join(' '), path=ps=>ps.length?'M'+ps.map(p=>p.map(v=>v.toFixed(1)).join(',')).join(' L'):'';
 function refresh(){
  const focus=selected??hovered;let visible=0;
  document.querySelectorAll('.run').forEach(g=>{const r=byId[g.dataset.id],hide=r.seconds>maximum+.001;g.classList.toggle('hidden',hide);g.classList.toggle('dim',!hide&&focus!==null&&r.index!==focus);g.classList.toggle('focus',r.index===focus)});
  visible=rows.filter(r=>r.seconds<=maximum+.001).length;document.querySelector('#count').textContent=selected?`Run ${String(selected).padStart(3,'0')} isolated`:`${visible} / 78 runs`;
  document.querySelectorAll('.frozen').forEach(e=>e.style.display=document.querySelector('#setup').checked?'':'none');
  document.querySelector('#limittext').textContent=maximum>=full?'all':maximum.toFixed(2)+'s';
  const r=byId[focus];document.querySelector('#info').textContent=r?`Run ${String(r.index).padStart(3,'0')} · ${r.seconds.toFixed(2)}s · ${r.hops} clean ehops · clean start (${r.clean_position.map(x=>x.toFixed(2)).join(', ')}) · horizontal speed ${r.clean_speed.toFixed(3)} b/t`:'Hover a path to inspect it. Click to isolate; click it again to restore all runs.';
 }
 function select(id){selected=selected===id?null:id;hovered=null;document.querySelector('#choose').value=selected??'';refresh()}
 for(const panel of data.panels){
  const root=document.querySelector('#'+panel.name);
  const svg=node('svg',{viewBox:`0 0 ${panel.width} ${panel.height}`,'aria-label':panel.name.replaceAll('_',' ')+' paths colored by completion time'});
  svg.append(node('polygon',{points:points(panel.border),fill:'none',stroke:'#d5dce2','stroke-width':1.1,'stroke-dasharray':'6 5','vector-effect':'non-scaling-stroke',opacity:.8}));
  for(const r of panel.paths){const g=node('g',{'class':'run','data-id':r.index});
   g.append(node('path',{d:path(r.prefix),class:'frozen',stroke:r.color,'stroke-width':1,opacity:.26}));
   g.append(node('path',{d:path(r.suffix),class:'flight',stroke:r.color,'stroke-width':1.2,opacity:.72}));
   g.append(node('circle',{cx:r.clean[0],cy:r.clean[1],r:4.8,class:'begin',fill:r.color,stroke:'#fff','stroke-width':1}));
   r.bounces.forEach(p=>g.append(node('circle',{cx:p[0],cy:p[1],r:2.5,fill:r.color,stroke:'#fff','stroke-width':.6})));
   const hit=node('path',{d:path(r.suffix),stroke:'transparent','stroke-width':5,'pointer-events':'stroke'});g.append(hit);
   g.addEventListener('pointerenter',()=>{hovered=r.index;refresh()});g.addEventListener('pointerleave',()=>{hovered=null;refresh()});g.addEventListener('click',()=>select(r.index));svg.append(g);
  }root.append(svg);
 }
 function filter(max){maximum=max;range.value=max;selected=null;document.querySelector('#choose').value='';document.querySelectorAll('.controls button').forEach(b=>b.classList.remove('active'));refresh()}
 document.querySelector('#all').onclick=e=>{filter(full);e.target.classList.add('active')};document.querySelector('#seven').onclick=e=>{filter(7);e.target.classList.add('active')};document.querySelector('#fast').onclick=e=>{filter(6.7);e.target.classList.add('active')};document.querySelector('#best').onclick=e=>{filter(full);select(61);e.target.classList.add('active')};
 range.oninput=()=>filter(Number(range.value));document.querySelector('#setup').onchange=refresh;document.querySelector('#choose').onchange=e=>{const id=Number(e.target.value)||null;maximum=full;range.value=full;selected=id;hovered=null;refresh()};
 refresh();window.suffixView={filter,select};document.documentElement.dataset.ready='true';
});
</script></body></html>'''.replace('PACKED_DATA', packed).replace('IMAGE_DIRECTORY', str(DIR))
for panel in data['panels']:
    name = panel['name']
    html = html.replace(f'<div id="{name}" class="plot"></div>',
                        f'<div id="{name}" class="plot"><img src="{DIR}/{name}_background.png" width="{panel["width"]}" height="{panel["height"]}" alt="{name.replace("_", " ")} course geometry"></div>')
(DIR / 'gallery.html').write_text(html)
print(DIR / 'gallery.html', len(html), 'bytes')
