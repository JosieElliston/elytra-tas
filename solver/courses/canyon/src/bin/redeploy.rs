//! Probes of whether redeploying saves a ground touch: plans for `/etas queue` that dive past
//! canyon's start onto the floor below, jump on the tick after the touch, and glide on.
//!
//! The ground kill is a check every 5 server ticks (docs/emc-course-rules.md). Whether it
//! asks "not gliding now" or "touched the ground since the last check" is open. A vanilla
//! client can only redeploy once the server's glide-off has arrived (the fall-flying flag
//! is the server's), so the server has the player gliding again a round trip and a tick or
//! two after the touch. If a check that falls after that redeploy spares the run, the check
//! is "not gliding now".
//!
//! Each flight is the probe base (`runs/probe_base.traj.jsonl`, from `probe`) to a tick
//! `k0` just out of the start area, then a dive at one pitch, a pull-up at another until
//! the touch, J on the tick after it, then a shallow glide for [`AFTER`] ticks with no
//! collision. The tick before the touch must have fall distance under 2.5 (no damage). The redeploy
//! is a perfect-bounce reaction, `@react T+3 T+10 glide_off press_jump` after the touch at T: the
//! mod presses jump on the tick the glide-off arrives. `etas plan` only writes those for touches in
//! `ground_allowed`, so add it by hand (and `verify` refuses it); without it the plan is the control.
//!
//! `cargo run --release -p canyon --bin redeploy -- [N] [COUNT]` searches N flights and
//! writes the COUNT best, spread over touch places, as `runs/redeploy_K.traj.jsonl`.

use std::path::Path;
use std::process::ExitCode;

use etas::course::Course;
use etas::state::{FullState, keys_of};
use etas::trajectory::{InputRow, Row, Trajectory};
use port::{LocalPlayer, TickInput, tick};
use rayon::prelude::*;
use world::World;

/// Ticks of glide after the jump that must stay airborne and clear.
const AFTER: usize = 40;
const MAX_TICKS: usize = 260;

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn range(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.next()
    }
}

#[derive(Clone, Debug)]
struct Flight {
    k0: usize,
    yaw: f64,
    dive: (usize, f64),
    pull: f64,
    glide: f64,
}

struct Done {
    rows: Vec<(InputRow, FullState)>,
    touch: usize,
    pos: [f64; 3],
    fall: f64,
    /// lowest clearance proxy: ticks after the jump before the glide would end
    score: f64,
}

fn fly(start: &LocalPlayer, f: &Flight, world: &World, course: &Course) -> Option<Done> {
    let mut p = start.clone();
    let mut rows = Vec::new();
    let mut touch = None;
    for i in 0..MAX_TICKS {
        let (pitch, keys) = match touch {
            None if i < f.dive.0 => (f.dive.1, "-"),
            None => (f.pull, "-"),
            Some(l) if i == l + 1 => (f.glide, "J"),
            Some(_) => (f.glide, "-"),
        };
        let input = InputRow {
            yaw: f.yaw,
            pitch,
            keys: keys.into(),
        };
        tick(
            &mut p,
            &TickInput {
                y_rot: f.yaw as f32,
                x_rot: pitch as f32,
                keys: keys_of(keys).ok()?,
            },
            world,
        )
        .ok()?;
        let s = FullState::from(&p);
        if s.horizontal_collision || !s.fall_flying {
            return None;
        }
        match touch {
            None if s.on_ground => {
                let before = rows
                    .last()
                    .map_or(0.0, |r: &(InputRow, FullState)| r.1.fall_distance);
                if before >= 2.5 || course.regions["start_area"].contains(s.position) {
                    return None;
                }
                touch = Some(i);
            }
            Some(l) if i > l && (s.on_ground || s.vertical_collision) => return None,
            _ => {}
        }
        rows.push((input, s));
        if let Some(l) = touch {
            if i >= l + 1 + AFTER {
                let (_, ts) = &rows[l];
                return Some(Done {
                    pos: ts.position,
                    fall: rows[l - 1].1.fall_distance,
                    touch: l,
                    score: ts.delta_movement[1].abs() + (l as f64) / 1000.0,
                    rows,
                });
            }
        }
    }
    None
}

fn run() -> Result<(), String> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let (course, world) = Course::load(&dir.join("course.json"))?;
    let base = Trajectory::read(&dir.join("runs/probe_base.traj.jsonl"))?;
    let args: Vec<String> = std::env::args().skip(1).collect();
    let n: usize = args.first().and_then(|a| a.parse().ok()).unwrap_or(200_000);
    let count: usize = args.get(1).and_then(|a| a.parse().ok()).unwrap_or(3);
    let mut p = base.initial.to_player().map_err(|e| format!("{e:?}"))?;
    let mut at = vec![p.clone()];
    for r in &base.rows {
        let ti = TickInput {
            y_rot: r.input.yaw as f32,
            x_rot: r.input.pitch as f32,
            keys: keys_of(&r.input.keys)?,
        };
        tick(&mut p, &ti, &world).map_err(|e| format!("{e:?}"))?;
        at.push(p.clone());
    }
    let mut found: Vec<(Flight, Done)> = (0..64u64)
        .into_par_iter()
        .flat_map_iter(|seed| {
            let mut r = Rng(0x9E3779B97F4A7C15 ^ (seed + 1).wrapping_mul(0xD1B54A32D192ED03));
            let mut out = Vec::new();
            for _ in 0..n / 64 {
                let k0 = r.range(44.0, 60.0) as usize;
                let f = Flight {
                    k0,
                    yaw: base.rows[k0 - 1].input.yaw + r.range(-50.0, 50.0),
                    dive: (r.range(0.0, 60.0) as usize, r.range(20.0, 75.0)),
                    pull: r.range(-35.0, 15.0),
                    glide: r.range(-25.0, 5.0),
                };
                if let Some(d) = fly(&at[k0], &f, &world, &course) {
                    out.push((f, d));
                }
            }
            out
        })
        .collect();
    found.sort_by(|a, b| a.1.score.total_cmp(&b.1.score));
    println!(
        "{} flights touch, jump and glide {AFTER} ticks clear",
        found.len()
    );
    // spread: keep ones whose touch is 3+ blocks from every kept one
    let mut kept: Vec<&(Flight, Done)> = Vec::new();
    for c in &found {
        if kept.iter().all(|k| {
            let (a, b) = (k.1.pos, c.1.pos);
            ((a[0] - b[0]).powi(2) + (a[2] - b[2]).powi(2)).sqrt() > 3.0
        }) {
            kept.push(c);
        }
        if kept.len() == count {
            break;
        }
    }
    for (k, (f, d)) in kept.iter().enumerate() {
        let mut rows = base.rows[..f.k0].to_vec();
        for (i, (input, state)) in d.rows.iter().enumerate() {
            rows.push(Row {
                t: f.k0 + i + 1,
                input: input.clone(),
                state: state.clone(),
            });
        }
        let mut t = base.clone();
        t.rows = rows;
        t.arrivals.clear();
        t.header.source = format!(
            "redeploy: base probe_base to {}, {f:?}; touch at tick {} at {:.2?}, fall {:.2}",
            f.k0,
            f.k0 + d.touch + 1,
            d.pos,
            d.fall
        );
        let out = dir.join(format!("runs/redeploy_{k}.traj.jsonl"));
        t.write(&out)?;
        println!(
            "wrote {}: touch tick {} at {:.2?}, vy {:.3}, fall {:.2}",
            out.display(),
            f.k0 + d.touch + 1,
            d.pos,
            d.rows[d.touch].1.delta_movement[1],
            d.fall
        );
    }
    Ok(())
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("redeploy: {e}");
            ExitCode::from(2)
        }
    }
}
