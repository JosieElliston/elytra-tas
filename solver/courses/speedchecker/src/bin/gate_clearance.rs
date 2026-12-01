//! Classify first damaging contacts by testing actual opening geometry at hit height.
use etas::course::Course;
use serde_json::{Value, json};
use std::path::Path;
fn main() -> Result<(), String> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let (_, w) = Course::load(dir)?;
    let data: Vec<Value> = serde_json::from_str(
        &std::fs::read_to_string(dir.join("runs/perfect_bounces_after_alignment.json"))
            .map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let mut out = Vec::new();
    for r in data.iter().filter(|r| r["finish"].is_null()) {
        let contacts = r["contacts"].as_array().unwrap();
        let c = contacts
            .iter()
            .find(|c| c["damage"].as_f64().unwrap() > 0.)
            .or_else(|| {
                contacts
                    .iter()
                    .find(|c| c["z_blocked"] == true && c["position"][2].as_f64().unwrap() > 140.)
            });
        let Some(c) = c else {
            out.push(json!({"index":r["index"],"category":"other"}));
            continue;
        };
        let p: [f64; 3] = serde_json::from_value(c["position"].clone()).unwrap();
        let mut free_x = Vec::new();
        if c["z_blocked"] == true && p[2] > 0. {
            for xi in -130..=470 {
                let x = xi as f64 / 20.;
                let pos = port::Vec3::new(x, p[1], p[2] + 0.31);
                if port::level::no_collision(&w, &port::Pose::FallFlying.make_bounding_box(pos))
                    .unwrap_or(false)
                {
                    free_x.push(x);
                }
            }
        }
        let category = if c["x_blocked"] == true || p[2] < 0. {
            "side/start wall"
        } else if p[2] > 140. {
            "end wall below finish"
        } else if !free_x.is_empty() {
            "earlier gate: lateral miss"
        } else {
            "earlier gate: no opening at this height"
        };
        println!(
            "{} {category}: hit {p:?}, free x at same height {free_x:?}",
            r["index"]
        );
        out.push(json!({"index":r["index"],"category":category,"first_contact":c,"free_x_at_hit_height":free_x}));
    }
    std::fs::write(
        dir.join("runs/perfect_bounce_failure_geometry.json"),
        serde_json::to_string_pretty(&out).unwrap(),
    )
    .map_err(|e| e.to_string())?;
    Ok(())
}
