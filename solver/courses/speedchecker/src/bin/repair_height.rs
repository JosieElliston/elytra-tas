//! Second gate: optimize wall height after start departure, retaining gate alignment.
#[allow(dead_code)]
#[path="repair.rs"]
mod yaw;
use etas::{course::Course,trajectory::{Trajectory,InputRow,Row},state::FullState,solve::bounces::state_at,verify::{verify,Plan}};
use serde::{Serialize,Deserialize};
use std::path::Path;
use rayon::prelude::*;
use sim::faithful::Faithful;
const GATES:[f64;5]=[27.,63.,86.,108.,121.];
#[derive(Serialize,Deserialize)]
struct ResultRow{index:usize,freeze:usize,finish:bool,finish_tick:Option<usize>,wall_height:Option<f64>,iterations:usize,error:Option<String>}
fn rotations(base:&[InputRow],v:&[f64],spacing:usize)->Vec<InputRow>{
 let n=v.len()/2;base.iter().enumerate().map(|(i,r)|{let mut r=r.clone();let k=(i/spacing).min(n-1);let l=(k+1).min(n-1);let f=(i%spacing)as f64/spacing as f64;
 r.yaw+=(1.-f)*v[2*k]+f*v[2*l];r.pitch=(r.pitch+(1.-f)*v[2*k+1]+f*v[2*l+1]).clamp(-89.9,89.9);r}).collect()
}
fn targets(points:&[[f64;3]],w:&world::World,height:f64)->Result<Vec<(f64,usize,f64)>,String>{
 let mut out=Vec::new();for z in GATES{let p=yaw::cross(points,z+0.5).ok_or_else(||format!("ghost misses gate {z}"))?;
 let mut dy=0.;let x=if let Some(x)=yaw::opening(w,z,p[1],p[0]){x}else{
 let (y,x)=(1..=32).flat_map(|j|[-1.,1.].into_iter().map(move|sgn|sgn*j as f64*0.25)).find_map(|d|yaw::opening(w,z,p[1]+d,p[0]).map(|x|(p[1]+d,x))).ok_or_else(||format!("no opening gate{z} y{}",p[1]))?;dy=y-p[1];x};
 out.extend([(z-0.4,0,x),(z+1.4,0,x)]);
 if dy!=0.{out.push((z+0.5,1,p[1]+dy));}
 }
 out.push((147.5,0,7.5));out.push((146.6,1,height));Ok(out)
}
fn residual(points:&[[f64;3]],targets:&[(f64,usize,f64)])->Vec<f64>{targets.iter().map(|&(z,axis,at)|yaw::cross(points,z).map_or(100.,|p|(p[axis]-at)*if axis==0 {10.} else {1.})).collect()}
pub(crate) fn fly(source:&Trajectory,freeze:usize,u:&[InputRow],w:&world::World)->Result<Trajectory,String>{
 let mut p=state_at(source,freeze).to_player()?;let mut rows=source.rows[..freeze].to_vec();
 for r in u {let t=rows.len()+1;port::tick(&mut p,&r.tick_input()?,w).map_err(|e|format!("tick{t}: {e:?}"))?;
 rows.push(Row{t,input:r.clone(),state:FullState::from(&p)});
 if p.position.z>=149.3 || (p.position.z>=146.6999 && p.horizontal_collision){break;}}
 let mut header=source.header.clone();header.objective="height_repair_after_start".into();
 Ok(Trajectory{header,initial:source.initial.clone(),arrivals:source.arrivals.iter().filter(|a|a.tick<=freeze).copied().collect(),rows})
}
fn ddp_fit(source:&Trajectory,freeze:usize,c:&Course,w:&world::World,index:usize)->Option<Trajectory>{
 use etas::solve::{ddp::{Problem,Goal,Opts,control,lead_of},walls::Walls,stretch::resample,refly::repair};
 let initial=state_at(source,freeze);let x0=etas::solve::bounces::flight(initial);
 let mut x=x0;let mut controls=Vec::new();
 for row in &source.rows[freeze..]{
  controls.push(control(lead_of(&x,row.input.yaw),row.input.pitch));
  let look=Faithful.look(&sim::state::Input{yaw:row.input.yaw as f32,pitch:row.input.pitch as f32});
  let v=Faithful.velocity([x[3],x[4],x[5]],&look).0;for k in 0..3{x[k]+=v[k];x[k+3]=v[k];}
 }
 let pts:Vec<_>=source.rows.iter().map(|r|r.state.position).chain([[7.5,28.,148.]]).collect();
 let walls=Walls::around(w,&pts,12.,2.);
 let template=Trajectory::read(&Path::new(env!("CARGO_MANIFEST_DIR")).join("runs/optimize/027_lqmbda_7.84.traj.jsonl")).ok();
 let template_u:Vec<_>=template.as_ref().map(|t|{
  let a=t.rows.iter().position(|r|r.state.position[2]>3.).unwrap_or(0);
  (a..t.rows.len()).map(|i|control(lead_of(&etas::solve::bounces::flight(state_at(t,i)),t.rows[i].input.yaw),t.rows[i].input.pitch)).collect()
 }).unwrap_or_default();
 let n0=controls.len();let mut horizons=vec![n0,n0.saturating_sub(10),n0+10,160,140,120,180,200,240];let mut seen=std::collections::HashSet::new();horizons.retain(|&n|n>20 && n<400 && seen.insert(n));
 for seed in [&template_u,&controls] {
 for &n in &horizons {
  let pb=Problem{kernel:sim::generic::Generic::default(),walls:&walls,x0,goal:Goal::Reach{target:[7.5,28.,148.,0.,0.,0.],scale:[1.,1.,1.,1e8,1e8,1e8]},opts:Opts{margin:0.015,tol:1e-5,server:true,..Opts::default()}};
  let solved=pb.solve(&resample(seed,n));
  eprintln!("{index:03} DDP n{n} feasible={} end={:?}",solved.feasible,solved.plan.x.last());
  let raw=solved.plan.inputs(initial.y_rot);
  let inputs:Vec<_>=raw.iter().map(|r|InputRow{yaw:r.yaw as f64,pitch:r.pitch as f64,keys:"WR".into()}).collect();
  if let Ok(t)=fly(source,freeze,&inputs,w){let report=verify(c,w,Plan::Trajectory(&t));
   if report.finish_tick().is_some() && !report.contacts.iter().any(|k|k.tick>freeze && k.before_finish && (k.horizontal || k.ceiling)){return Some(t);}
   eprintln!("{index:03} DDP direct finish {:?} contacts {:?}",report.finish_tick(),report.contacts.iter().filter(|k|k.tick>freeze && k.before_finish).map(|k|k.tick).collect::<Vec<_>>());
  }
  if solved.plan.x.last().is_some_and(|x|x[1]>25.){
   if let Ok((aligned,_,_))=yaw::align(source,freeze,inputs.clone(),w,index,true){
    let mut u:Vec<_>=aligned.rows[freeze..].iter().map(|r|r.input.clone()).collect();
    if let Some(last)=u.last().cloned(){u.extend(std::iter::repeat_n(last,8));}
    if let Ok(t)=fly(source,freeze,&u,w){let report=verify(c,w,Plan::Trajectory(&t));
     eprintln!("{index:03} DDP aligned finish {:?}, end {:?}",report.finish_tick(),t.rows.last().map(|r|r.state.position));
     if report.finish_tick().is_some(){return Some(t);}
    }
   }
  }
  if !solved.feasible && solved.plan.x.last().is_none_or(|x|(x[1]-28.).abs()>1.){continue;}
  let tracked=repair(w,&pb,&solved,initial.y_rot,100.,3);
  if !tracked.clean(){eprintln!("{index:03} DDP n{n} tracking failed {:?}",tracked.event);continue;}
  let mut u:Vec<_>=tracked.inputs.iter().map(|r|InputRow{yaw:r.yaw as f64,pitch:r.pitch as f64,keys:"WR".into()}).collect();
  if let Some(last)=u.last().cloned(){u.extend(std::iter::repeat_n(last,8));}
  if let Ok(t)=fly(source,freeze,&u,w){let report=verify(c,w,Plan::Trajectory(&t));if report.finish_tick().is_some(){return Some(t);}}
 }
 }
 None
}
fn template_seed(source:&Trajectory,freeze:usize,dir:&Path,c:&Course,w:&world::World,index:usize)->Option<Vec<InputRow>>{
 let initial=state_at(source,freeze);let mut candidates=Vec::new();
 for i in 1..=81{
  let path=dir.join(format!("runs/repair/height/{i:03}.json"));
  let Some(meta)=std::fs::read_to_string(path).ok().and_then(|s|serde_json::from_str::<serde_json::Value>(&s).ok())else{continue;};
  if meta["finish"]!=true{continue;}
  let Some(t)=Trajectory::read(&dir.join(format!("runs/repair/height/{i:03}.traj.jsonl"))).ok()else{continue;};
  let f=meta["freeze"].as_u64().unwrap()as usize;let s=state_at(&t,f);
  let speed=|s:&FullState|s.delta_movement[0].hypot(s.delta_movement[2]);
  let score=(s.position[1]-initial.position[1]).powi(2)+400.*(speed(s)-speed(initial)).powi(2)+100.*(s.delta_movement[1]-initial.delta_movement[1]).powi(2);
  candidates.push((score,i,f,t));
 }
 candidates.sort_by(|a,b|a.0.total_cmp(&b.0));let mut best=None;let mut best_error=f64::INFINITY;
 for (_,i,f,t) in candidates.into_iter().take(16){
  let inputs:Vec<_>=t.rows[f..].iter().map(|r|r.input.clone()).collect();
  match yaw::align(source,freeze,inputs,w,index,true){
   Ok((aligned,_,_))=>{
    let mut u:Vec<_>=aligned.rows[freeze..].iter().map(|r|r.input.clone()).collect();if let Some(last)=u.last().cloned(){u.extend(std::iter::repeat_n(last,8));}
    if let Ok(t)=fly(source,freeze,&u,w){let report=verify(c,w,Plan::Trajectory(&t));let y=t.rows.last().unwrap().state.position[1];eprintln!("{index:03} template{i:03}: end_y {y:.4}, finish {:?}",report.finish_tick());
     if report.finish_tick().is_some(){return Some(u);}
     if (y-28.).abs()<best_error{best_error=(y-28.).abs();best=Some(u);}
    }
   },Err(e)=>eprintln!("{index:03} template{i:03}: {e}"),
  }
 }
 best
}
fn one(index:usize,dir:&Path,c:&Course,w:&world::World)->Result<ResultRow,String>{
 let old:serde_json::Value=serde_json::from_str(&std::fs::read_to_string(dir.join(format!("runs/repair/yaw/{index:03}.json"))).map_err(|e|e.to_string())?).unwrap();let freeze=old["freeze"].as_u64().unwrap()as usize;
 let existing=dir.join(format!("runs/repair/height/{index:03}.traj.jsonl"));
 if existing.exists(){let t=Trajectory::read(&existing)?;let report=verify(c,w,Plan::Trajectory(&t));if report.finish_tick().is_some(){return Ok(ResultRow{index,freeze,finish:true,finish_tick:report.finish_tick(),wall_height:t.rows.last().map(|r|r.state.position[1]),iterations:0,error:None});}}
 let source=Trajectory::read(&dir.join(format!("runs/repair/yaw/{index:03}.traj.jsonl")))?;
 let initial=state_at(&source,freeze);let report=verify(c,w,Plan::Trajectory(&source));
 if report.finish_tick().is_some(){source.write(&dir.join(format!("runs/repair/height/{index:03}.traj.jsonl")))?;return Ok(ResultRow{index,freeze,finish:true,finish_tick:report.finish_tick(),wall_height:source.rows.last().map(|r|r.state.position[1]),iterations:0,error:None});}
 if std::env::var_os("ETAS_DDP").is_some(){
  if let Some(t)=ddp_fit(&source,freeze,c,w,index){let report=verify(c,w,Plan::Trajectory(&t));t.write(&dir.join(format!("runs/repair/height/{index:03}.traj.jsonl")))?;return Ok(ResultRow{index,freeze,finish:true,finish_tick:report.finish_tick(),wall_height:t.rows.last().map(|r|r.state.position[1]),iterations:0,error:None});}
  return Err("DDP height horizons exhausted".into());
 }
 let stalled_seed=if std::env::var_os("ETAS_STALLED_SEED").is_some() || std::env::var_os("ETAS_GLOBAL_SEED").is_some(){
  std::fs::read_to_string(dir.join(format!("runs/repair/height/{index:03}.{}.inputs.json",if std::env::var_os("ETAS_GLOBAL_SEED").is_some(){"global"}else{"stalled"}))).ok().and_then(|s|serde_json::from_str::<Vec<InputRow>>(&s).ok()).map(|u|{
   yaw::align(&source,freeze,u.clone(),w,index,true).map(|(t,_,_)|t.rows[freeze..].iter().map(|r|r.input.clone()).collect()).unwrap_or(u)
  })
 }else{None};
 let mut base:Vec<_>=if let Some(u)=stalled_seed {u}else if std::env::var_os("ETAS_HEIGHT_TEMPLATE").is_some(){template_seed(&source,freeze,dir,c,w,index).unwrap_or_else(||source.rows[freeze..].iter().map(|r|r.input.clone()).collect())}else{source.rows[freeze..].iter().map(|r|r.input.clone()).collect()};let last=base.last().unwrap().clone();base.extend(std::iter::repeat_n(last,180));
 let spacing=4;let n=base.len()/spacing+2;let mut v=vec![0.;2*n];let mut lambda=1e-4;let target_height=28.;
 let out=dir.join("runs/repair/height");
 for iter in 0..300 {
  let u=rotations(&base,&v,spacing);let points=yaw::ghost(initial,&u);
  let ts=targets(&points,w,target_height)?;let r=residual(&points,&ts);let error=yaw::norm(&r);
  let predicted=yaw::cross(&points,146.6).map(|p|p[1]);
  if let Ok(t)=fly(&source,freeze,&u,w){let report=verify(c,w,Plan::Trajectory(&t));if report.finish_tick().is_some(){
   t.write(&out.join(format!("{index:03}.traj.jsonl")))?;
   return Ok(ResultRow{index,freeze,finish:true,finish_tick:report.finish_tick(),wall_height:predicted,iterations:iter+1,error:None});
  }}
  if iter%5==0 && predicted.is_some_and(|y|y>=26.5) && error.sqrt()<5. {
   if let Ok((aligned,_,_))=yaw::align(&source,freeze,u.clone(),w,index,true){
    let mut aligned_u:Vec<_>=aligned.rows[freeze..].iter().map(|r|r.input.clone()).collect();if let Some(last)=aligned_u.last().cloned(){aligned_u.extend(std::iter::repeat_n(last,8));}
    if let Ok(t)=fly(&source,freeze,&aligned_u,w){let report=verify(c,w,Plan::Trajectory(&t));
     eprintln!("{index:03} HEIGHT REALIGNED iter{iter}: finish {:?}, end {:?}",report.finish_tick(),t.rows.last().map(|r|r.state.position));
     if report.finish_tick().is_some(){t.write(&out.join(format!("{index:03}.traj.jsonl")))?;return Ok(ResultRow{index,freeze,finish:true,finish_tick:report.finish_tick(),wall_height:t.rows.last().map(|r|r.state.position[1]),iterations:iter+1,error:None});}
    }
   }
  }
  eprintln!("{index:03} height iter{iter} wall_y={predicted:?} residual {:.5}",error.sqrt());
  let eps=0.05;let cols:Vec<Vec<f64>>=(0..v.len()).map(|j|{let mut a=v.clone();let mut b=v.clone();a[j]+=eps;b[j]-=eps;let ra=residual(&yaw::ghost(initial,&rotations(&base,&a,spacing)),&ts);let rb=residual(&yaw::ghost(initial,&rotations(&base,&b,spacing)),&ts);ra.iter().zip(rb).map(|(a,b)|(a-b)/(2.*eps)).collect()}).collect();
  let m=r.len();let mut accepted=false;
  for _ in 0..12 {
   let mut a=vec![vec![0.;m];m];for col in &cols{for i in 0..m{for j in 0..m{a[i][j]+=col[i]*col[j];}}}for i in 0..m{a[i][i]+=lambda;}
   let Some(z)=yaw::linear(a,r.iter().map(|x|-x).collect())else{lambda*=10.;continue;};
   let step:Vec<f64>=cols.iter().map(|col|col.iter().zip(&z).map(|(x,y)|x*y).sum::<f64>().clamp(-3.,3.)).collect();
   for alpha in [1.,0.5,0.2,0.05]{let candidate:Vec<_>=v.iter().zip(&step).map(|(x,d)|x+alpha*d).collect();let projected=yaw::ghost(initial,&rotations(&base,&candidate,spacing));let e=yaw::norm(&residual(&projected,&ts));if e<error{v=candidate;lambda=(lambda*0.3).max(1e-8);accepted=true;break;}}
   if accepted{break;}lambda*=10.;
  }
  if !accepted{
   let u=rotations(&base,&v,spacing);if let Ok(t)=fly(&source,freeze,&u,w){t.write(&out.join(format!("{index:03}.stalled.traj.jsonl")))?;}
   std::fs::write(out.join(format!("{index:03}.stalled.inputs.json")),serde_json::to_string(&u).unwrap()).map_err(|e|e.to_string())?;
   return Err(format!("height stalled at error {} wall_y={predicted:?}",error.sqrt()));
  }
 }
 Err("height iteration limit".into())
}
fn main()->Result<(),String>{
 let dir=Path::new(env!("CARGO_MANIFEST_DIR"));let(c,w)=Course::load(dir)?;
 // Strict global gate: do not begin height optimization until every yaw repair passes.
 for i in 1..=81{let r:serde_json::Value=serde_json::from_str(&std::fs::read_to_string(dir.join(format!("runs/repair/yaw/{i:03}.json"))).map_err(|e|e.to_string())?).unwrap();if r["back_wall"]!=true{return Err(format!("back wall gate missing run {i}"));}}
 std::fs::create_dir_all(dir.join("runs/repair/height")).map_err(|e|e.to_string())?;
 let ids:Vec<usize>=if std::env::args().len()>1{std::env::args().skip(1).map(|s|s.parse().unwrap()).collect()}else{(1..=81).collect()};
 let results:Vec<ResultRow>=ids.par_iter().map(|&i|match one(i,dir,&c,&w){Ok(r)=>{println!("{i:03} FINISH {:?}, wall height {:?}",r.finish_tick,r.wall_height);r},Err(e)=>{eprintln!("{i:03} FAIL {e}");ResultRow{index:i,freeze:0,finish:false,finish_tick:None,wall_height:None,iterations:0,error:Some(e)}}}).collect();
 for r in &results{std::fs::write(dir.join(format!("runs/repair/height/{:03}.json",r.index)),serde_json::to_string_pretty(r).unwrap()).map_err(|e|e.to_string())?;}
 println!("END TRIGGER GATE: {}/{}",results.iter().filter(|r|r.finish).count(),results.len());if results.iter().any(|r|!r.finish){return Err("end trigger gate not met".into());}Ok(())
}
