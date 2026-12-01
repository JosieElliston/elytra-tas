//! Staged repairs after the frozen start-area departure. No start optimization.
use etas::{course::Course,trajectory::{Trajectory,InputRow,Row},state::FullState,solve::bounces::state_at,verify::{verify,Plan}};
use sim::{faithful::Faithful,state::Input};
use serde::{Serialize,Deserialize};
use std::path::Path;
use rayon::prelude::*;
const GATES:[f64;5]=[27.,63.,86.,108.,121.];
#[derive(Serialize,Deserialize,Clone)]
struct ResultRow {index:usize,freeze:usize,back_wall:bool,finish:bool,wall_position:Option<[f64;3]>,max_yaw_change:f64,iterations:usize,error:Option<String>}
pub(crate) fn linear(mut a:Vec<Vec<f64>>,mut b:Vec<f64>)->Option<Vec<f64>>{
 let n=b.len();for k in 0..n{let p=(k..n).max_by(|&i,&j|a[i][k].abs().total_cmp(&a[j][k].abs()))?;a.swap(k,p);b.swap(k,p);if a[k][k].abs()<1e-20{return None;}let d=a[k][k];for j in k..n{a[k][j]/=d;}b[k]/=d;for i in 0..n{if i!=k{let q=a[i][k];for j in k..n{a[i][j]-=q*a[k][j];}b[i]-=q*b[k];}}}Some(b)
}
fn rotations(base:&[InputRow],v:&[f64],spacing:usize)->Vec<InputRow>{
 base.iter().enumerate().map(|(i,r)|{let mut r=r.clone();let k=(i/spacing).min(v.len()-1);let l=(k+1).min(v.len()-1);let f=(i%spacing)as f64/spacing as f64;r.yaw+=(1.-f)*v[k]+f*v[l];r}).collect()
}
pub(crate) fn ghost(initial:&FullState,u:&[InputRow])->Vec<[f64;3]>{
 let mut pos=initial.position;let mut vel=initial.delta_movement;let mut out=vec![pos];
 for r in u{let look=Faithful.look(&Input{yaw:r.yaw as f32,pitch:r.pitch as f32});vel=Faithful.velocity(vel,&look).0;for k in 0..3{pos[k]+=vel[k];}out.push(pos);if pos[2]>149.{break;}}
 out
}
pub(crate) fn cross(points:&[[f64;3]],z:f64)->Option<[f64;3]>{
 points.windows(2).find(|s|s[0][2]<z && s[1][2]>=z).map(|s|{let f=(z-s[0][2])/(s[1][2]-s[0][2]);std::array::from_fn(|k|s[0][k]+f*(s[1][k]-s[0][k]))})
}
pub(crate) fn opening(w:&world::World,z:f64,y:f64,near:f64)->Option<f64>{
 let mut spans=Vec::new();let mut lo=None;
 for i in -130..=470{let x=i as f64/20.;let ok=port::level::no_collision(w,&port::Pose::FallFlying.make_bounding_box(port::Vec3::new(x,y,z+0.5))).unwrap_or(false);
 if ok && lo.is_none(){lo=Some(x);}if !ok{if let Some(a)=lo.take(){spans.push((a,x-0.05));}}}
 if let Some(a)=lo{spans.push((a,23.5));}
 spans.into_iter().filter(|(a,b)|b-a>=0.1).min_by(|a,b|(((a.0+a.1)/2.-near).abs()).total_cmp(&((b.0+b.1)/2.-near).abs())).map(|(a,b)|(a+b)/2.)
}
fn residual(points:&[[f64;3]],targets:&[(f64,f64)])->Vec<f64>{
 targets.iter().map(|&(z,x)|cross(points,z).map_or_else(||{let p=points.last().unwrap();(p[0]-x)+(z-p[2]).max(0.)},|p|p[0]-x)).collect()
}
pub(crate) fn norm(r:&[f64])->f64{r.iter().map(|x|x*x).sum()}
fn fly(source:&Trajectory,freeze:usize,u:&[InputRow],w:&world::World)->Result<Trajectory,String>{
 let mut p=state_at(source,freeze).to_player()?;let mut rows=source.rows[..freeze].to_vec();
 for r in u{let t=rows.len()+1;port::tick(&mut p,&r.tick_input()?,w).map_err(|e|format!("tick {t}: {e:?}"))?;
 rows.push(Row{t,input:r.clone(),state:FullState::from(&p)});if p.position.z>=146.6999{break;}}
 let mut header=source.header.clone();header.objective="yaw_repair_after_start".into();
 Ok(Trajectory{header,initial:source.initial.clone(),arrivals:source.arrivals.iter().filter(|a|a.tick<=freeze).copied().collect(),rows})
}
fn wall(t:&Trajectory,freeze:usize)->Option<[f64;3]>{t.rows.iter().skip(freeze).find(|r|r.state.position[2]>=146.6999).map(|r|r.state.position)}
fn one(index:usize,dir:&Path,c:&Course,w:&world::World)->Result<ResultRow,String>{
 let source=Trajectory::read(&dir.join(format!("runs/clean_perfect/{index:03}.traj.jsonl")))?;
 let first20=source.rows.iter().position(|r|r.state.position[2]>=20.).unwrap_or(source.rows.len());
 let freeze=source.rows[..first20].iter().rposition(|r|c.region("start_area").unwrap().working.contains(r.state.position)).map_or(0,|i|i+1);
 let initial=state_at(&source,freeze);if !initial.fall_flying || initial.on_ground{return Err(format!("departure not airborne gliding: {freeze} {:?}",initial.position));}
 let existing=verify(c,w,Plan::Trajectory(&source));
 if existing.finish_tick().is_some() || wall(&source,freeze).is_some(){source.write(&dir.join(format!("runs/repair/yaw/{index:03}.traj.jsonl")))?;return Ok(ResultRow{index,freeze,back_wall:true,finish:existing.finish_tick().is_some(),wall_position:wall(&source,freeze),max_yaw_change:0.,iterations:0,error:None});}
 let base:Vec<_>=source.rows[freeze..].iter().map(|r|r.input.clone()).collect();
 let (t,max_yaw_change,iterations)=align(&source,freeze,base,w,index,false)?;
 let finish=verify(c,w,Plan::Trajectory(&t)).finish_tick().is_some();
 t.write(&dir.join(format!("runs/repair/yaw/{index:03}.traj.jsonl")))?;
 Ok(ResultRow{index,freeze,back_wall:true,finish,wall_position:wall(&t,freeze),max_yaw_change,iterations,error:None})
}
pub(crate) fn align(source:&Trajectory,freeze:usize,mut base:Vec<InputRow>,w:&world::World,index:usize,strict:bool)->Result<(Trajectory,f64,usize),String>{
 let initial=state_at(source,freeze);
let last=base.last().ok_or("empty suffix")?.clone();base.extend(std::iter::repeat_n(last,200));
 let spacing=4;let n=base.len()/spacing+2;let mut v=vec![0.;n];
 if cross(&ghost(initial,&base),147.).is_none(){
  let heading=(base[0].yaw/360.).round()*360.;
  for j in 0..n {v[j]=heading-base[(j*spacing).min(base.len()-1)].yaw;}
 }
 let mut lambda=1e-4;let mut iterations=0;
 for iter in 0..300{
  iterations=iter+1;let u=rotations(&base,&v,spacing);let points=ghost(initial,&u);
  let mut targets=Vec::new();
  for z in GATES{let p=cross(&points,z+0.5).ok_or_else(||format!("ghost never reaches z={z}; final {:?}",points.last()))?;
   let x=opening(w,z,p[1],p[0]).or_else(||(-8..=8).find_map(|dy|opening(w,z,p[1]+dy as f64*0.25,p[0]))).ok_or_else(||format!("no gate opening z{z} y{}",p[1]))?;
   targets.extend([(z-0.4,x),(z+1.4,x)]);
  }
  targets.push((146.7,7.5));let r=residual(&points,&targets);let error=norm(&r);
  if let Ok(t)=fly(&source,freeze,&u,w){if wall(&t,freeze).is_some() && (!strict || !t.rows.iter().skip(freeze).take_while(|r|r.state.position[2]<146.6999).any(|r|r.state.horizontal_collision || (r.state.vertical_collision && !r.state.on_ground))){
   let max_yaw_change=v.iter().map(|x|x.abs()).fold(0.,f64::max);
   return Ok((t,max_yaw_change,iterations));
  }}
  eprintln!("{index:03} yaw iter{iter} residual {:.5}",error.sqrt());
  let eps=0.05;let columns:Vec<Vec<f64>>=(0..n).map(|j|{let mut a=v.clone();let mut b=v.clone();a[j]+=eps;b[j]-=eps;let ra=residual(&ghost(initial,&rotations(&base,&a,spacing)),&targets);let rb=residual(&ghost(initial,&rotations(&base,&b,spacing)),&targets);ra.iter().zip(rb).map(|(a,b)|(a-b)/(2.*eps)).collect()}).collect();
  let m=r.len();let mut accepted=false;
  for _ in 0..10{
   let mut a=vec![vec![0.;m];m];for col in &columns{for i in 0..m{for j in 0..m{a[i][j]+=col[i]*col[j];}}}for i in 0..m{a[i][i]+=lambda;}
   let Some(z)=linear(a,r.iter().map(|x|-x).collect())else{lambda*=10.;continue;};
   let step:Vec<f64>=columns.iter().map(|col|col.iter().zip(&z).map(|(x,y)|x*y).sum::<f64>().clamp(-4.,4.)).collect();
   for alpha in [1.,0.5,0.2,0.05]{let candidate:Vec<f64>=v.iter().zip(&step).map(|(x,d)|(x+alpha*d).clamp(-720.,720.)).collect();let projected=ghost(initial,&rotations(&base,&candidate,spacing));let e=if cross(&projected,147.).is_some(){norm(&residual(&projected,&targets))}else{f64::INFINITY};if e<error{v=candidate;lambda=(lambda*0.3).max(1e-8);accepted=true;break;}}
   if accepted{break;}lambda*=10.;
  }
  if !accepted{return Err(format!("yaw stalled at error {}",error.sqrt()));}
 }
 Err(format!("yaw iteration limit {iterations}"))
}
fn main()->Result<(),String>{
 let dir=Path::new(env!("CARGO_MANIFEST_DIR"));let(c,w)=Course::load(dir)?;std::fs::create_dir_all(dir.join("runs/repair/yaw")).map_err(|e|e.to_string())?;
 let ids:Vec<usize>=if std::env::args().len()>1{std::env::args().skip(1).map(|s|s.parse().unwrap()).collect()}else{(1..=81).collect()};
 let results:Vec<ResultRow>=ids.par_iter().map(|&i|match one(i,dir,&c,&w){Ok(r)=>{println!("{i:03} BACK WALL {:?}, finish {}",r.wall_position,r.finish);r},Err(e)=>{eprintln!("{i:03} FAIL {e}");ResultRow{index:i,freeze:0,back_wall:false,finish:false,wall_position:None,max_yaw_change:0.,iterations:0,error:Some(e)}}}).collect();
 for r in &results{std::fs::write(dir.join(format!("runs/repair/yaw/{:03}.json",r.index)),serde_json::to_string_pretty(r).unwrap()).map_err(|e|e.to_string())?;}
 println!("BACK WALL GATE: {}/{}",results.iter().filter(|r|r.back_wall).count(),results.len());
 if results.iter().any(|r|!r.back_wall){return Err("back wall gate not met".into());}Ok(())
}
