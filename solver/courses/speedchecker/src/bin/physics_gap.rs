//! Compare smooth aerodynamics with saved port suffixes, retaining faithful collisions.
use etas::{course::Course, solve::bounces::state_at, state::FullState, trajectory::Trajectory};
use serde_json::{Value, json};
use sim::{
    faithful::Faithful,
    generic::{Generic, Hooks, LiftShape},
    state::{GlideState, Input, Keys},
};
use std::path::Path;
fn keys(p: port::Input) -> Keys {
    Keys {
        forward: p.forward,
        backward: p.backward,
        left: p.left,
        right: p.right,
        jump: p.jump,
        sneak: p.shift,
        sprint: p.sprint,
    }
}
fn glide(s: &FullState) -> GlideState {
    GlideState {
        pos: s.position,
        vel: s.delta_movement,
        on_ground: s.on_ground,
        horizontal_collision: s.horizontal_collision,
        minor_horizontal_collision: s.minor_horizontal_collision,
        supporting_block: s.main_supporting_block_pos.map(|p| world::BlockPos {
            x: p[0],
            y: p[1],
            z: p[2],
        }),
        on_ground_no_blocks: s.on_ground_no_blocks,
        sprinting: s.sprinting,
        no_jump_delay: s.no_jump_delay,
        keys: keys(etas::state::keys_of(&s.input_keys).unwrap()),
    }
}
fn distribution(mut v: Vec<f64>) -> Value {
    if v.is_empty() {
        return Value::Null;
    }
    v.sort_by(f64::total_cmp);
    let q = |p: f64| v[((v.len() - 1) as f64 * p).round() as usize];
    json!({"n":v.len(),"mean":v.iter().sum::<f64>()/v.len() as f64,
        "p50":q(0.5),"p90":q(0.9),"p95":q(0.95),"p99":q(0.99),"max":q(1.)})
}
fn main() -> Result<(), String> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let (_, w) = Course::load(dir)?;
    let summary: Value = serde_json::from_str(
        &std::fs::read_to_string(dir.join("runs/suffix_regularization_summary.json")).unwrap(),
    )
    .unwrap();
    let mut experiments = Vec::new();
    for policy in ["saved_keys", "actual_landings"] {
        for model in ["faithful", "generic_vanilla", "generic_lift_0.99"] {
            let g = Generic {
                hooks: Hooks {
                    lift_shape: if model == "generic_lift_0.99" {
                        LiftShape::Pow(0.99)
                    } else {
                        LiftShape::Vanilla
                    },
                },
                ..Generic::default()
            };
            let mut all = Vec::new();
            let mut finals = Vec::new();
            let mut runs = Vec::new();
            for m in summary["results"].as_array().unwrap() {
                let i = m["index"].as_u64().unwrap();
                let clean = m["clean_boundary"].as_u64().unwrap() as usize;
                let finish = m["after"]["finish"].as_u64().unwrap() as usize;
                let t = Trajectory::read(
                    &dir.join(format!("runs/suffix_regularized/{i:03}.traj.jsonl")),
                )?;
                let mut s = glide(state_at(&t, clean));
                let mut errors = Vec::new();
                let mut landings = Vec::new();
                let mut reference = Vec::new();
                let mut failure = None;
                let mut ground_mismatch = Vec::new();
                let mut damaging_contacts = Vec::new();
                for k in clean..finish {
                    let before = state_at(&t, k);
                    let after = state_at(&t, k + 1);
                    if !before.on_ground && after.on_ground {
                        reference.push(k + 1);
                    }
                }
                for k in clean..finish {
                    let ti = t.rows[k].input.tick_input()?;
                    let mut ks = keys(ti.keys);
                    if policy == "actual_landings" {
                        ks.jump = s.on_ground;
                    }
                    let u = Input {
                        yaw: ti.y_rot,
                        pitch: ti.x_rot,
                    };
                    let look = Faithful.look(&u);
                    let step = if model == "faithful" {
                        Faithful.step_glide(&w, &s, &look, ks)
                    } else {
                        let gu = Input {
                            yaw: u.yaw as f64,
                            pitch: u.pitch as f64,
                        };
                        let gl = g.look(&gu);
                        // Small-velocity zeroing already ran before the ground jump.
                        let aero = Generic {
                            zero_small_velocity: false,
                            ..g
                        };
                        Faithful.step_glide_with_aerodynamics(&w, &s, &look, ks, |v| {
                            aero.velocity(v, &gl)
                        })
                    };
                    let tick = match step {
                        Ok(x) => x,
                        Err(e) => {
                            failure = Some(format!("tick {}: {e:?}", k + 1));
                            break;
                        }
                    };
                    if tick.landed {
                        landings.push(k + 1);
                    }
                    if let Some(c) = tick.contact {
                        if c.damage.unwrap_or(0.) > 0. {
                            damaging_contacts.push(k + 1);
                        }
                    }
                    s = tick.state;
                    let target = state_at(&t, k + 1);
                    if s.on_ground != target.on_ground {
                        ground_mismatch.push(k + 1);
                    }
                    let error = (0..3)
                        .map(|a| (s.pos[a] - target.position[a]).powi(2))
                        .sum::<f64>()
                        .sqrt();
                    all.push(error);
                    errors.push(error);
                }
                let final_error = if errors.len() == finish - clean {
                    let e = *errors.last().unwrap();
                    finals.push(e);
                    Some(e)
                } else {
                    None
                };
                runs.push(json!({"index":i,"clean":clean,"finish":finish,"samples":errors.len(),
                "error":distribution(errors.clone()),"final_error":final_error,"reference_landings":reference,
                "model_landings":landings,"landing_sequence_changed":reference!=landings,
                "ground_mismatch_ticks":ground_mismatch,"damaging_contact_ticks":damaging_contacts,"failure":failure,"position_errors":errors}));
            }
            experiments.push(json!({"model":model,"jump_policy":policy,"all_tick_position_error":distribution(all),
            "final_tick_position_error":distribution(finals),"runs_with_changed_landing_sequence":runs.iter().filter(|r|r["landing_sequence_changed"]==true).count(),
            "incomplete_runs":runs.iter().filter(|r|!r["failure"].is_null()).count(),"runs":runs}));
        }
    }
    let result = json!({"collection":"suffix_regularized","start":"first mutable state","end":"saved finish tick (fixed horizon)",
        "distance":"Euclidean blocks; all ticks pooled; nearest-rank quantiles","experiments":experiments});
    let out = dir.join("runs/physics_gap.json");
    std::fs::write(&out, serde_json::to_string_pretty(&result).unwrap())
        .map_err(|e| e.to_string())?;
    for e in result["experiments"].as_array().unwrap() {
        println!(
            "{}",
            json!({"model":e["model"],"policy":e["jump_policy"],"all":e["all_tick_position_error"],"final":e["final_tick_position_error"],"landing_changes":e["runs_with_changed_landing_sequence"],"incomplete":e["incomplete_runs"]})
        );
    }
    Ok(())
}
