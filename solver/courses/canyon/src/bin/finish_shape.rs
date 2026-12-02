//! Plans for `/etas queue` that test whether canyon's finish is really a union of boxes.
//!
//! The staircase in course.json (x >= 495/494/493/492 by z row) was fitted under EMC's old
//! rule, which judged only block-changing moves, so every face it could find was a whole
//! number and every row a whole block. The finish now fires on the first move inside
//! (docs/emc-course-rules.md), so a flight gliding east at a fixed z brackets the west face at
//! that z between two consecutive poses. Flights at fractional z inside one row tell a
//! staircase (the same whole-number face across the row) from a polygon or curve (a face
//! that moves with z).
//!
//! Each flight is the probe base (`runs/probe_base.traj.jsonl`) to a tick `k0`, then three
//! rotation keyframes, linearly interpolated, then held, as in `finish_map`. For each target z,
//! a random search keeps the ending whose poses from x [`X_LO`] to the staircase face plus
//! [`PAST`] stay within [`Z_TOL`] of the target, airborne, below y [`Y_TOP`], moving east,
//! with the smallest largest x step there.
//!
//! `cargo run --release -p canyon --bin finish_shape -- N Z...` searches N endings and writes
//! `runs/fshape_Z.traj.jsonl` for each target whose best flight's score (largest step, plus
//! any z miss) is under [`MAX_STEP`].

use std::path::Path;
use std::process::ExitCode;

use etas::state::{FullState, keys_of};
use etas::trajectory::{InputRow, Row, Trajectory};
use etas::course::Course;
use port::{LocalPlayer, TickInput, tick};
use rayon::prelude::*;
use world::World;

/// Poses must cover x from here. why? no pose west of 491.996 has fired (fit, 2026-11-07).
const X_LO: f64 = 490.0;
/// ...to this far past the staircase's face at the target z.
const PAST: f64 = 1.5;
const Z_TOL: f64 = 0.08;
/// The finish's top face: y < 5 (fit).
const Y_TOP: f64 = 4.8;
const MAX_TICKS: usize = 90;
const MAX_STEP: f64 = 0.9;

/// The staircase face from course.json, for the x span a flight must cover.
fn stair(z: f64) -> f64 {
    let d = (z.floor() - 44.0).abs();
    if d <= 3.0 {
        492.0
    } else if d <= 6.0 {
        493.0
    } else if d <= 8.0 {
        494.0
    } else {
        495.0
    }
}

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
struct Ending {
    k0: usize,
    keys: [(usize, f64, f64); 3],
}

impl Ending {
    fn rot(&self, i: usize) -> (f64, f64) {
        let k = &self.keys;
        if i <= k[0].0 {
            return (k[0].1, k[0].2);
        }
        for w in k.windows(2) {
            if i <= w[1].0 {
                let f = (i - w[0].0) as f64 / (w[1].0 - w[0].0).max(1) as f64;
                return (w[0].1 + f * (w[1].1 - w[0].1), w[0].2 + f * (w[1].2 - w[0].2));
            }
        }
        (k[2].1, k[2].2)
    }
    fn nudge(&self, r: &mut Rng, s: f64) -> Ending {
        let mut e = self.clone();
        let k0 = e.k0 as f64 + r.range(-3.0, 3.0) * s;
        e.k0 = k0.round().clamp(330.0, 395.0) as usize;
        let mut t = 0usize;
        for k in e.keys.iter_mut() {
            let dt = (k.0 - t) as f64 + r.range(-3.0, 3.0) * s;
            k.0 = t + dt.round().max(1.0) as usize;
            t = k.0;
            k.1 += r.range(-8.0, 8.0) * s;
            k.2 = (k.2 + r.range(-8.0, 8.0) * s).clamp(-90.0, 90.0);
        }
        e
    }
    fn random(r: &mut Rng, k0s: (usize, usize)) -> Ending {
        let k0 = r.range(k0s.0 as f64, k0s.1 as f64) as usize;
        let t1 = r.range(1.0, 20.0) as usize;
        let t2 = t1 + r.range(1.0, 30.0) as usize;
        let t3 = t2 + r.range(1.0, 30.0) as usize;
        Ending {
            k0,
            keys: [
                (t1, r.range(-160.0, -20.0), r.range(-70.0, 30.0)),
                (t2, r.range(-130.0, -50.0), r.range(-50.0, 40.0)),
                (t3, r.range(-100.0, -80.0), r.range(-40.0, 60.0)),
            ],
        }
    }
}

/// Fly `e`; the largest x step over the span at `zt` plus 20 per block of z beyond
/// [`Z_TOL`] (so the search can climb toward the row), and the poses there, if it qualifies.
fn score(start: &LocalPlayer, e: &Ending, world: &World, keys: &str, zt: f64) -> Option<(f64, Vec<[f64; 3]>)> {
    let ks = keys_of(keys).ok()?;
    let mut p = start.clone();
    let x_hi = stair(zt) + PAST;
    let mut span: Vec<[f64; 3]> = Vec::new();
    for i in 0..MAX_TICKS {
        let (y, pi) = e.rot(i);
        tick(&mut p, &TickInput { y_rot: y as f32, x_rot: pi as f32, keys: ks }, world).ok()?;
        let s = FullState::from(&p);
        let q = s.position;
        if s.on_ground || s.horizontal_collision || s.vertical_collision || !s.fall_flying {
            return None;
        }
        if q[0] >= X_LO - 1.0 {
            // from here on every pose could be judged: keep it at the target z and below the top
            if q[1] >= Y_TOP {
                return None;
            }
            span.push(q);
            if q[0] >= x_hi {
                break;
            }
        }
    }
    if span.len() < 2 || span[0][0] >= X_LO || span.last()?[0] < x_hi {
        return None;
    }
    if span.windows(2).any(|w| w[1][0] <= w[0][0]) {
        return None;
    }
    let step = span.windows(2).map(|w| w[1][0] - w[0][0]).fold(0.0, f64::max);
    let zdev = span.iter().map(|q| (q[2] - zt).abs()).fold(0.0, f64::max);
    Some((step + 20.0 * (zdev - Z_TOL).max(0.0), span))
}

fn run() -> Result<(), String> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let (_course, world) = Course::load(&dir.join("course.json"))?;
    let base = Trajectory::read(&dir.join("runs/probe_base.traj.jsonl"))?;
    let args: Vec<String> = std::env::args().skip(1).collect();
    let n: usize = args.first().and_then(|a| a.parse().ok()).ok_or("usage: finish_shape N Z...")?;
    let targets: Vec<f64> = args.iter().skip(1).filter_map(|a| a.parse().ok()).collect();
    let k0s = (330, 395);
    let mut p = base.initial.to_player().map_err(|e| format!("{e:?}"))?;
    let mut at = vec![p.clone()];
    for r in &base.rows {
        let ti = TickInput { y_rot: r.input.yaw as f32, x_rot: r.input.pitch as f32, keys: keys_of(&r.input.keys)? };
        tick(&mut p, &ti, &world).map_err(|e| format!("{e:?}"))?;
        at.push(p.clone());
    }
    let keys = base.rows[k0s.0].input.keys.clone();
    for &zt in &targets {
        let best = (0..64u64)
            .into_par_iter()
            .map(|seed| {
                let mut r = Rng(0x9E3779B97F4A7C15 ^ (seed + 1).wrapping_mul(0xD1B54A32D192ED03) ^ zt.to_bits());
                let mut best: Option<(f64, Ending, Vec<[f64; 3]>)> = None;
                for j in 0..n / 64 {
                    // first half random, second half nudges of the best so far, finer as it goes
                    let e = match &best {
                        Some(b) if j >= n / 128 => {
                            let f = (j - n / 128) as f64 / (n / 128) as f64;
                            b.1.nudge(&mut r, 1.0 - 0.9 * f)
                        }
                        _ => Ending::random(&mut r, k0s),
                    };
                    if let Some((s, span)) = score(&at[e.k0], &e, &world, &keys, zt) {
                        if best.as_ref().is_none_or(|b| s < b.0) {
                            best = Some((s, e, span));
                        }
                    }
                }
                best
            })
            .reduce(|| None, |a, b| match (a, b) {
                (Some(a), Some(b)) => Some(if a.0 <= b.0 { a } else { b }),
                (a, b) => a.or(b),
            });
        let Some((step, e, span)) = best else {
            println!("z {zt}: none");
            continue;
        };
        println!(
            "z {zt}: step {step:.3}, k0 {}, poses {}",
            e.k0,
            span.iter().map(|q| format!("{:.2}/{:.2}/{:.3}", q[0], q[1], q[2])).collect::<Vec<_>>().join(" ")
        );
        if step >= MAX_STEP {
            continue;
        }
        let mut rows = base.rows[..e.k0].to_vec();
        let mut pl = at[e.k0].clone();
        for i in 0..MAX_TICKS + 40 {
            let (y, pi) = e.rot(i);
            let ti = TickInput { y_rot: y as f32, x_rot: pi as f32, keys: keys_of(&keys)? };
            if tick(&mut pl, &ti, &world).is_err() {
                break;
            }
            rows.push(Row {
                t: e.k0 + i + 1,
                input: InputRow { yaw: y, pitch: pi, keys: keys.clone() },
                state: FullState::from(&pl),
            });
        }
        let mut t = base.clone();
        t.rows = rows;
        t.arrivals.clear();
        t.header.source = format!("finish_shape: z {zt}, base probe_base to {}, keys {:?}", e.k0, e.keys);
        let out = dir.join(format!("runs/fshape_{zt}.traj.jsonl"));
        t.write(&out)?;
        println!("  wrote {}", out.display());
    }
    Ok(())
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("finish_shape: {e}");
            ExitCode::from(2)
        }
    }
}
