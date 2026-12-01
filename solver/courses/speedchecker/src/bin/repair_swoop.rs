//! Global pitch-profile warm starts for the last frozen-departure repairs.
use etas::{course::Course,trajectory::{Trajectory,InputRow},solve::bounces::state_at,state::FullState};
use sim::{faithful::Faithful,state::Input};
use std::path::Path;
const LO:[f64;7]=[0.,1.,-10.,1.,-70.,1.,-20.];
const HI:[f64;7]=[85.,120.,50.,120.,-0.1,120.,20.];
fn random(s:&mut u64)->f64{*s^=*s<<13;*s^=*s>>7;*s^=*s<<17;(*s>>11)as f64/((1u64<<53)as f64)}
fn profile(p:&[f64;7],initial:&FullState)->(f64,Vec<InputRow>){
 let looks=[p[0],p[2],p[4],p[6]].map(|pitch|Faithful.look(&Input{yaw:0.,pitch:pitch as f32}));
 let d=[p[1].round()as usize,p[3].round()as usize,p[5].round()as usize];
 let mut pos=initial.position;let mut vel=initial.delta_movement;let mut inputs=Vec::new();
 for i in 0..600{let phase=if i<d[0]{0}else if i<d[0]+d[1]{1}else if i<d[0]+d[1]+d[2]{2}else{3};
 let before=pos;vel=Faithful.velocity(vel,&looks[phase]).0;for k in 0..3{pos[k]+=vel[k];}
 inputs.push(InputRow{yaw:0.,pitch:looks[phase].pitch as f64,keys:"WR".into()});
 if pos[2]>=146.6{let f=(146.6-before[2])/(pos[2]-before[2]);return (before[1]+f*(pos[1]-before[1]),inputs);}
 if pos[1]< -100. || pos[1]>62.{return (-100.-(146.6-pos[2]).max(0.),inputs);}
 }
 (-100.-(146.6-pos[2]).max(0.),inputs)
}
fn main()->Result<(),String>{
 let dir=Path::new(env!("CARGO_MANIFEST_DIR"));let _=Course::load(dir)?;let mut seed=73689241u64;
 for index in [68,71,78]{let m:serde_json::Value=serde_json::from_str(&std::fs::read_to_string(dir.join(format!("runs/repair/yaw/{index:03}.json"))).unwrap()).unwrap();let f=m["freeze"].as_u64().unwrap()as usize;let source=Trajectory::read(&dir.join(format!("runs/repair/yaw/{index:03}.traj.jsonl")))?;let initial=state_at(&source,f);
 let mut pop:Vec<[f64;7]>=(0..100).map(|_|std::array::from_fn(|j|LO[j]+random(&mut seed)*(HI[j]-LO[j]))).collect();let mut values:Vec<f64>=pop.iter().map(|p|profile(p,initial).0).collect();
 for generation in 0..350{
  for i in 0..pop.len(){let a=(random(&mut seed)*pop.len()as f64)as usize;let b=(random(&mut seed)*pop.len()as f64)as usize;let c=(random(&mut seed)*pop.len()as f64)as usize;let forced=(random(&mut seed)*7.)as usize;
   let trial=std::array::from_fn(|j|if random(&mut seed)<0.85 || j==forced{(pop[a][j]+0.7*(pop[b][j]-pop[c][j])).clamp(LO[j],HI[j])}else{pop[i][j]});let value=profile(&trial,initial).0;if value>values[i]{pop[i]=trial;values[i]=value;}
  }
  if generation%50==0{eprintln!("{index:03} global pitch generation{generation} best_height {:.6}",values.iter().copied().fold(f64::NEG_INFINITY,f64::max));}
 }
 let k=(0..pop.len()).max_by(|&i,&j|values[i].total_cmp(&values[j])).unwrap();let(height,mut inputs)=profile(&pop[k],initial);println!("{index:03} unobstructed wall height {height:.8}, profile {:?}",pop[k]);if let Some(last)=inputs.last().cloned(){inputs.extend(std::iter::repeat_n(last,30));}
 std::fs::write(dir.join(format!("runs/repair/height/{index:03}.global.inputs.json")),serde_json::to_string(&inputs).unwrap()).map_err(|e|e.to_string())?;
 }
 Ok(())
}
