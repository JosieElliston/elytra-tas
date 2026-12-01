#[allow(dead_code)]
#[path="repair.rs"] mod yaw;
use etas::{course::Course,trajectory::{Trajectory,InputRow},solve::bounces::state_at};
use std::path::Path;
fn main()->Result<(),String>{
 let dir=Path::new(env!("CARGO_MANIFEST_DIR"));let(_,w)=Course::load(dir)?;
 for index in [68,71,78]{
 let meta:serde_json::Value=serde_json::from_str(&std::fs::read_to_string(dir.join(format!("runs/repair/yaw/{index:03}.json"))).unwrap()).unwrap();let f=meta["freeze"].as_u64().unwrap()as usize;
 let source=Trajectory::read(&dir.join(format!("runs/repair/yaw/{index:03}.traj.jsonl")))?;let initial=state_at(&source,f);let mut p=initial.to_player()?;
 let u:Vec<InputRow>=serde_json::from_str(&std::fs::read_to_string(dir.join(format!("runs/repair/height/{index:03}.stalled.inputs.json"))).unwrap()).unwrap();let ghost=yaw::ghost(initial,&u);
 println!("{index} initial {initial:?}");
 for (i,row) in u.iter().enumerate().take(ghost.len()-1){
 let prev=p.clone();port::tick(&mut p,&row.tick_input()?,&w).map_err(|e|format!("{e:?}"))?;
 let actual=[p.position.x,p.position.y,p.position.z];let expected=ghost[i+1];let error=(0..3).map(|k|(actual[k]-expected[k]).abs()).fold(0.,f64::max);
 if error>1e-7 {
 println!("{index} first mismatch step {} error {error}, ghost {expected:?}, actual {actual:?}, collisions horiz={} vert={} ground={} glide={} vel={:?}, input={row:?}",i+1,p.horizontal_collision,p.vertical_collision,p.on_ground,p.fall_flying,p.delta_movement);
 let before=sim::state::FlightState{pos:[prev.position.x,prev.position.y,prev.position.z],vel:[prev.delta_movement.x,prev.delta_movement.y,prev.delta_movement.z]};
 println!("faithful {:?}",sim::faithful::Faithful.step_input(&w,&before,&sim::state::Input{yaw:row.yaw as f32,pitch:row.pitch as f32}));break;
 }
 }
 }
 Ok(())
}
