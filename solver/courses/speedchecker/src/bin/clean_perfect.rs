//! Preserve corner alignment; perfect only the bounce chain after its walking setup.
use etas::{
    course::Course,
    server::{self, ServerEvent},
    state::FullState,
    tape::Tape,
    trajectory::{InputRow, Row, Trajectory, from_tape},
    verify::{Plan, verify},
};
use serde::{Deserialize, Serialize};
use std::path::Path;
#[derive(Deserialize)]
struct Run {
    index: usize,
    timer_tick: usize,
    t: Vec<usize>,
    ground: Vec<u8>,
    glide: Vec<u8>,
}
#[derive(Serialize)]
struct ContactRow {
    tick: usize,
    position: [f64; 3],
    x_blocked: bool,
    z_blocked: bool,
    ceiling: bool,
    damage: f32,
}
#[derive(Serialize)]
struct ResultRow {
    index: usize,
    setup_end: usize,
    baseline_finish: bool,
    start_position: [f64; 3],
    start_velocity: [f64; 3],
    first_deploy: Option<(usize, [f64; 3], [f64; 3])>,
    max_z_position: [f64; 3],
    final_position: [f64; 3],
    contacts: Vec<ContactRow>,
    finish: Option<usize>,
    seconds: Option<f64>,
    valid: bool,
    failures: Vec<String>,
    stopped: Option<String>,
}
fn main() -> Result<(), String> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let (c, w) = Course::load(dir)?;
    let runs: Vec<Run> = serde_json::from_str(
        &std::fs::read_to_string(dir.join("runs/completed.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let mut results = Vec::new();
    let out = dir.join("runs/clean_perfect");
    std::fs::create_dir_all(&out).map_err(|e| e.to_string())?;
    for r in runs {
        let prefix = format!("{:03}_", r.index);
        let path = std::fs::read_dir(dir.join("runs/seeds_full"))
            .map_err(|e| e.to_string())?
            .filter_map(|e| e.ok().map(|e| e.path()))
            .find(|p| {
                p.file_name()
                    .unwrap()
                    .to_string_lossy()
                    .starts_with(&prefix)
            })
            .ok_or("missing tape")?;
        let tape = Tape::read(&path)?;
        let ts: usize = tape
            .get("start_tick")
            .or(tape.get("reset_tick"))
            .ok_or("missing start tick")?
            .parse()
            .map_err(|_| "bad start tick")?;
        // From observed flags, not the counterfactual path: finish the last ordinary
        // grounded setup before the timer. Everything up through this state is untouched.
        let setup_abs =
            r.t.iter()
                .enumerate()
                .filter(|&(i, &t)| t < r.timer_tick && r.ground[i] != 0 && r.glide[i] == 0)
                .map(|(_, t)| *t)
                .last()
                .unwrap_or(ts);
        let setup = setup_abs.saturating_sub(ts);
        let (original, _) = from_tape(&tape, &w, Some(&c), "original alignment");
        let baseline = verify(&c, &w, Plan::Trajectory(&original));
        if setup > original.rows.len() {
            return Err(format!("{:03}: setup past simulation", r.index));
        }
        let state = if setup == 0 {
            &original.initial
        } else {
            &original.rows[setup - 1].state
        };
        let start_position = state.position;
        let start_velocity = state.delta_movement;
        let mut p = state.to_player()?;
        let arrivals: Vec<_> = original
            .arrivals
            .iter()
            .filter(|a| {
                a.tick <= setup
                    || a.event != ServerEvent::GlideOff
                    || (a.tick == 1 && original.initial.on_ground && original.initial.fall_flying)
            })
            .copied()
            .collect();
        let mut rows = original.rows[..setup].to_vec();
        let mut stopped = None;
        for input in &original.rows[setup..] {
            let t = rows.len() + 1;
            server::apply_at(&mut p, &arrivals, t, &w);
            let mut ti = input.input.tick_input()?;
            if p.fall_flying {
                ti.keys.jump = p.on_ground;
            }
            if let Err(e) = port::tick(&mut p, &ti, &w) {
                stopped = Some(format!("{t}: {e:?}"));
                break;
            }
            server::end_tick(&mut p, &arrivals, t);
            rows.push(Row {
                t,
                input: InputRow {
                    yaw: ti.y_rot as f64,
                    pitch: ti.x_rot as f64,
                    keys: etas::state::keys_to_string(ti.keys),
                },
                state: FullState::from(&p),
            });
        }
        let mut h = original.header.clone();
        h.objective = "perfect_bounces_after_corner_alignment".into();
        let t = Trajectory {
            header: h,
            initial: original.initial,
            arrivals,
            rows,
        };
        let report = verify(&c, &w, Plan::Trajectory(&t));
        if report.finish_tick().is_some() {
            println!(
                "{:03}: setup end {setup}, finish {:?}, seconds {:?}, valid {}",
                r.index,
                report.finish_tick(),
                report.timer_seconds(),
                report.ok()
            );
        }
        t.write(&out.join(format!("{:03}.traj.jsonl", r.index)))?;
        let contacts = report
            .contacts
            .iter()
            .filter(|k| k.tick > setup && k.before_finish)
            .map(|k| {
                let s = &t.rows[k.tick - 1].state;
                ContactRow {
                    tick: k.tick,
                    position: s.position,
                    x_blocked: k.horizontal && s.delta_movement[0] == 0.,
                    z_blocked: k.horizontal && s.delta_movement[2] == 0.,
                    ceiling: k.ceiling,
                    damage: k.damage,
                }
            })
            .collect();
        let first_deploy = t
            .rows
            .iter()
            .skip(setup)
            .find(|r| r.state.fall_flying)
            .map(|r| (r.t, r.state.position, r.state.delta_movement));
        let max_z_position = t
            .rows
            .iter()
            .skip(setup)
            .max_by(|a, b| a.state.position[2].total_cmp(&b.state.position[2]))
            .map_or(start_position, |r| r.state.position);
        let final_position = t.rows.last().map_or(start_position, |r| r.state.position);
        results.push(ResultRow {
            index: r.index,
            setup_end: setup,
            baseline_finish: baseline.finish_tick().is_some(),
            start_position,
            start_velocity,
            first_deploy,
            max_z_position,
            final_position,
            contacts,
            finish: report.finish_tick(),
            seconds: report.timer_seconds(),
            valid: report.ok(),
            failures: report.failures,
            stopped,
        });
    }
    println!(
        "{}/{} hit finish; {} pass course verification",
        results.iter().filter(|r| r.finish.is_some()).count(),
        results.len(),
        results.iter().filter(|r| r.valid).count()
    );
    std::fs::write(
        dir.join("runs/perfect_bounces_after_alignment.json"),
        serde_json::to_string_pretty(&results).unwrap(),
    )
    .map_err(|e| e.to_string())?;
    Ok(())
}
