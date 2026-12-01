//! Top-down inspection of the perfect-bounce repair cohort in the course world.
use std::path::Path;
use etas::{course::Course,trajectory::Trajectory};
use view::{Camera,Scene,Stroke,Color,WorldStyle,Marker,tools};
fn main()->Result<(),String>{
 let dir=Path::new(env!("CARGO_MANIFEST_DIR"));let(_,w)=Course::load(dir)?;let scene=Scene::new(&w)?;
 let data:Vec<serde_json::Value>=serde_json::from_str(&std::fs::read_to_string(dir.join("runs/perfect_bounces_after_alignment.json")).unwrap()).unwrap();
 let out=dir.join("runs/repair");std::fs::create_dir_all(&out).unwrap();
 for (name,frame) in [("before_top",vec![[-8.,20.,-8.],[24.,20.,151.]]),("before_start",vec![[-8.,28.,-8.],[24.,28.,8.]])]{
 let cam=Camera::top(&frame);let mut f=scene.frame(&cam,900,1400);
 f.style(WorldStyle::new().desaturate(0.8).keep(|b,_|b.y<30));
 for r in &data {
  if !r["finish"].is_null(){continue;}
  let i=r["index"].as_u64().unwrap();let t=Trajectory::read(&dir.join(format!("runs/clean_perfect/{i:03}.traj.jsonl")))?;
  let stop=r["contacts"].as_array().unwrap().iter().find(|c|c["damage"].as_f64().unwrap()>0.).map(|c|c["tick"].as_u64().unwrap() as usize).unwrap_or(t.rows.len());
  let pts:Vec<_>=t.rows[..stop].iter().map(|r|r.state.position).collect();
  f.polyline(&pts,Stroke::new(Color::hex(0xe65050).alpha(0.3),1.1).occluded(1.));
  if let Some(&p)=pts.last(){f.point(p,Marker::circle(Color::hex(0xffc828),2.).occluded(1.));}
 }
 tools::rulers(&mut f);tools::compass(&mut f,None);tools::title(&mut f,"Speedchecker: crashed perfect-bounce paths; dots = first damaging hit");
 f.finish().save(&out.join(format!("{name}.png"))).map_err(|e|e.to_string())?;
 }
 Ok(())
}
