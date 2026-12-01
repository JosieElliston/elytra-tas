//! Global spatial pitch profiles with smooth, collision-aware gate steering.
#[allow(dead_code)]
#[path="repair_height.rs"] mod height;
use etas::{course::Course,trajectory::{Trajectory,InputRow},state::FullState,solve::bounces::state_at,verify::{verify,Plan}};
use sim::{faithful::Faithful,state::Input};
use std::path::Path;
const N:usize=15;
const LOW:[f64;N]=[10.,35.,-5.,65.,-65.,110.,-30.,-2.5,-2.5,-2.5,-2.5,-2.5,8.,0.15,0.01];
const HIGH:[f64;N]=[65.,105.,20.,132.,-10.,146.,10.,2.5,2.5,2.5,2.5,2.5,26.,0.8,0.15];
fn rnd(s:&mut u64)->f64{*s^=*s<<13;*s^=*s>>7;*s^=*s<<17;(*s>>11)as f64/((1u64<<53)as f64)}
fn cross(p:&[[f64;3]],z:f64)->Option<[f64;3]>{p.windows(2).find(|a|a[0][2]<z && a[1][2]>=z).map(|a|{let f=(z-a[0][2])/(a[1][2]-a[0][2]);std::array::from_fn(|k|a[0][k]+f*(a[1][k]-a[0][k]))})}
fn curve(z:f64,nodes:&[(f64,f64)],slope:f64)->(f64,f64,f64){
 let k=(0..nodes.len()-1).find(|&i|z<nodes[i+1].0).unwrap_or(nodes.len()-2);let(a,x0)=nodes[k];let(b,x1)=nodes[k+1];let d=b-a;let t=((z-a)/d).clamp(0.,1.);let m0=if k==0{slope*d}else{0.};let m1=0.;
 let x=(2.*t*t*t-3.*t*t+1.)*x0+(t*t*t-2.*t*t+t)*m0+(-2.*t*t*t+3.*t*t)*x1+(t*t*t-t*t)*m1;
 let dx=((6.*t*t-6.*t)*x0+(3.*t*t-4.*t+1.)*m0+(-6.*t*t+6.*t)*x1+(3.*t*t-2.*t)*m1)/d;
 let dd=((12.*t-6.)*x0+(6.*t-4.)*m0+(-12.*t+6.)*x1+(6.*t-2.)*m1)/(d*d);(x,dx,dd)
}
fn evaluate(v:&[f64;N],initial:&FullState,w:&world::World)->(f64,Vec<InputRow>){
 let mut cuts=[v[1],v[3],v[5]];cuts.sort_by(f64::total_cmp);
 let nodes=[(initial.position[2],initial.position[0]),(v[12],7.5+v[7]),(27.5,7.5+v[7]),(63.5,6.5+v[8]),(86.5,8.5+v[9]),(108.5,5.5+v[10]),(121.5,6.5+v[11]),(148.,7.5)];
 let slope=initial.delta_movement[0]/initial.delta_movement[2].max(0.05);let mut pos=initial.position;let mut vel=initial.delta_movement;let mut points=vec![pos];let mut inputs=Vec::new();
 for _ in 0..450{
  let pitch=if pos[2]<cuts[0]{v[0]}else if pos[2]<cuts[1]{v[2]}else if pos[2]<cuts[2]{v[4]}else{v[6]};
  let p0=Faithful.velocity(vel,&Faithful.look(&Input{yaw:0.,pitch:pitch as f32})).0;
  let p90=Faithful.velocity(vel,&Faithful.look(&Input{yaw:-90.,pitch:pitch as f32})).0;
  let(x,dx,dd)=curve(pos[2],&nodes,slope);
  let wanted=vel[0]+dd*vel[2]*vel[2]+dx*(p0[2]-vel[2])+v[13]*(dx*vel[2]-vel[0])-v[14]*(pos[0]-x);
  let sin=((wanted-p0[0])/(p90[0]-p0[0]).max(1e-6)).clamp(-0.98,0.98);let yaw=-sin.asin().to_degrees();
  vel=Faithful.velocity(vel,&Faithful.look(&Input{yaw:yaw as f32,pitch:pitch as f32})).0;for k in 0..3{pos[k]+=vel[k];}points.push(pos);inputs.push(InputRow{yaw:yaw as f32 as f64,pitch:pitch as f32 as f64,keys:"WR".into()});
  if pos[2]>=149.3{break;}if pos[1]< -47. || pos[1]>60.{return(-1000.-(146.6-pos[2]).max(0.),inputs);}
 }
 let Some(face)=cross(&points,146.6)else{return(-1000.,inputs);};let mut penalty=0.;
 for(z,x)in[(27.,7.5),(63.,6.5),(86.,8.5),(108.,5.5),(121.,6.5)]{
  for at in [z-0.35,z+0.5,z+1.35]{let Some(p)=cross(&points,at)else{return(-1000.,inputs);};let excess=((p[0]-x).abs()-0.12).max(0.);penalty+=1000.*excess*excess;}
  for at in [z+0.05,z+0.5,z+0.95]{if let Some(p)=cross(&points,at){if !port::level::no_collision(w,&port::Pose::FallFlying.make_bounding_box(port::Vec3::new(p[0],p[1],p[2]))).unwrap_or(false){penalty+=20.;}}}
 }
 (-((face[1]-28.2).abs())-penalty,inputs)
}
fn main()->Result<(),String>{
 let dir=Path::new(env!("CARGO_MANIFEST_DIR"));let(c,w)=Course::load(dir)?;
 let gate:serde_json::Value=serde_json::from_str(&std::fs::read_to_string(dir.join("runs/repair/yaw_gate.json")).map_err(|e|e.to_string())?).unwrap();if gate["back_wall"]!=81{return Err("back wall gate incomplete".into());}
 let mut seed=639134721u64;
 for index in [68,71,78]{let meta:serde_json::Value=serde_json::from_str(&std::fs::read_to_string(dir.join(format!("runs/repair/yaw/{index:03}.json"))).unwrap()).unwrap();let freeze=meta["freeze"].as_u64().unwrap()as usize;let source=Trajectory::read(&dir.join(format!("runs/repair/yaw/{index:03}.traj.jsonl")))?;let initial=state_at(&source,freeze);
 let mut pop:Vec<[f64;N]>=(0..120).map(|_|std::array::from_fn(|j|LOW[j]+rnd(&mut seed)*(HIGH[j]-LOW[j]))).collect();let mut values:Vec<_>=pop.iter().map(|p|evaluate(p,initial,&w).0).collect();let mut done=false;
 for generation in 0..1600{
  for i in 0..pop.len(){let a=(rnd(&mut seed)*pop.len()as f64)as usize;let b=(rnd(&mut seed)*pop.len()as f64)as usize;let d=(rnd(&mut seed)*pop.len()as f64)as usize;let forced=(rnd(&mut seed)*N as f64)as usize;
   let trial=std::array::from_fn(|j|if rnd(&mut seed)<0.85 || j==forced{(pop[a][j]+0.65*(pop[b][j]-pop[d][j])).clamp(LOW[j],HIGH[j])}else{pop[i][j]});let val=evaluate(&trial,initial,&w).0;if val>values[i]{pop[i]=trial;values[i]=val;}
  }
  if generation%10==0{
   let k=(0..pop.len()).max_by(|&i,&j|values[i].total_cmp(&values[j])).unwrap();let(score,u)=evaluate(&pop[k],initial,&w);eprintln!("{index:03} global spatial generation{generation} score {score:.6}");
   if score> -10.{if let Ok(t)=height::fly(&source,freeze,&u,&w){let r=verify(&c,&w,Plan::Trajectory(&t));if r.finish_tick().is_some() && r.ok(){
    t.write(&dir.join(format!("runs/repair/height/{index:03}.traj.jsonl")))?;let row=serde_json::json!({"index":index,"freeze":freeze,"finish":true,"finish_tick":r.finish_tick(),"wall_height":t.rows.last().unwrap().state.position[1],"iterations":generation,"error":null,"method":"global spatial pitch profile and smooth gate steering","parameters":pop[k]});
    std::fs::write(dir.join(format!("runs/repair/height/{index:03}.json")),serde_json::to_string_pretty(&row).unwrap()).map_err(|e|e.to_string())?;println!("{index:03} FINISH {:?}",r.finish_tick());done=true;break;
   }}}
  }
 }
 if !done{
  let k=(0..pop.len()).max_by(|&i,&j|values[i].total_cmp(&values[j])).unwrap();let(score,u)=evaluate(&pop[k],initial,&w);eprintln!("BEST {index} score {score} params {:?}",pop[k]);
  let mut pos=initial.position;let mut vel=initial.delta_movement;let mut points=vec![pos];for r in &u{vel=Faithful.velocity(vel,&Faithful.look(&Input{yaw:r.yaw as f32,pitch:r.pitch as f32})).0;for j in 0..3{pos[j]+=vel[j];}points.push(pos);}
  eprintln!("wall {:?}",cross(&points,146.6));for z in [27.,63.,86.,108.,121.]{eprintln!("gate{z} {:?} {:?}",cross(&points,z-0.35),cross(&points,z+1.35));}
  std::fs::write(dir.join(format!("runs/repair/height/{index:03}.spatial.inputs.json")),serde_json::to_string(&u).unwrap()).unwrap();
  return Err(format!("run {index}: global search incomplete"));
 }
 }
 Ok(())
}
