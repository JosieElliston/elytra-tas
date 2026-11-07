//! Plans for `/etas queue` that map canyon's finish face by face, one z row per flight.
//!
//! The finish fires on a block-changing move whose previous pose is inside it
//! (docs/emc-course-rules.md), and its west face isn't one plane: x 492 at z 43-46, x 493 at
//! z 49, x 495 at z 54, so it is probably a polygon tested on block columns. A flight that
//! glides east along one z row, airborne and slower than 1 block per tick, has its tested
//! poses (each block-changing move's previous pose) under 1 block apart. The first one that
//! fires then pins that row's face to a whole number, and every tested pose before it is
//! outside.
//!
//! Each flight is the probe base (`runs/probe_base.traj.jsonl`, from `probe`) to a tick `k0`,
//! then three rotation keyframes, linearly interpolated, then held. A random search keeps,
//! for each row, the ending whose tested poses in that row cover x [`X_LO`]..[`X_HI`] and pin
//! the most whole-number faces in [`PIN`] (then the smallest largest gap), airborne and without collisions until past `X_HI`, and no tested
//! pose in another row east of `X_LO` before it (it could fire there first).
//!
//! `cargo run --release -p canyon --bin finish_map -- [N] [ROW...]` searches N endings
//! (default 400000) and writes `runs/fmap_ROW.traj.jsonl` for each row whose best flight pins
//! every face in [`PIN`] (feed each to `etas plan`). The score printed is the number left
//! unpinned plus a tenth of the largest gap. `FMAP_Y=LO,HI` keeps only flights whose tested
//! poses in the row have LO <= y <= HI, and `FMAP_TAG` suffixes the file names.

use std::path::Path;
use std::process::ExitCode;

use etas::course::Course;
use etas::state::{FullState, keys_of};
use etas::trajectory::{InputRow, Row, Trajectory};
use port::{LocalPlayer, TickInput, tick};
use rayon::prelude::*;
use world::World;

/// Tested poses must cover this x span in the row. why these? every inside pose seen so far
/// is east of 491.3, and the canyon floor west of 489 has no finish (fit, 2026-11-07).
const X_LO: f64 = 489.0;
const X_HI: f64 = 497.5;
/// The finish's y faces: y < 5 (fit). Tested poses at or above it can't fire.
const Y_TOP: f64 = 5.0;
/// Rows the search aims at.
const ROWS: std::ops::RangeInclusive<i32> = 33..=55;
const MAX_TICKS: usize = 90;
/// The whole-number faces a flight should pin, inclusive.
const PIN: (i32, i32) = (490, 497);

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
    /// (tick offset from k0, yaw, pitch)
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
                return (
                    w[0].1 + f * (w[1].1 - w[0].1),
                    w[0].2 + f * (w[1].2 - w[0].2),
                );
            }
        }
        (k[2].1, k[2].2)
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
                (t3, r.range(-110.0, -70.0), r.range(-40.0, 60.0)),
            ],
        }
    }
}

struct Score {
    row: i32,
    gap: f64,
    /// tested poses in the row: (tick, x, y, z)
    tests: Vec<(usize, f64, f64, f64)>,
}

/// Fly `e` from the player at its k0, return the best row it maps, if any.
fn score(
    start: &LocalPlayer,
    e: &Ending,
    world: &World,
    keys: &str,
    yband: (f64, f64),
) -> Option<Score> {
    let mut p = start.clone();
    let ks = keys_of(keys).ok()?;
    let mut prev = FullState::from(&p).position;
    let mut tests: Vec<(usize, f64, f64, f64)> = Vec::new();
    for i in 0..MAX_TICKS {
        let (y, pi) = e.rot(i);
        tick(
            &mut p,
            &TickInput {
                y_rot: y as f32,
                x_rot: pi as f32,
                keys: ks,
            },
            world,
        )
        .ok()?;
        let s = FullState::from(&p);
        let q = s.position;
        if (0..3).any(|k| prev[k].floor() != q[k].floor())
            && prev[1] < Y_TOP
            && prev[0] >= X_LO - 1.0
        {
            tests.push((i, prev[0], prev[1], prev[2]));
        }
        prev = q;
        if s.on_ground || s.horizontal_collision || s.vertical_collision || !s.fall_flying {
            break;
        }
        if q[0] > X_HI + 1.0 {
            break;
        }
    }
    // the row of the first test east of X_LO; every test from there to X_HI must stay in it
    let first = tests.iter().position(|t| t.1 >= X_LO)?;
    let row = tests[first].3.floor() as i32;
    if !ROWS.contains(&row) {
        return None;
    }
    // need a test west of X_LO in the row too, just before
    if first == 0 || tests[first - 1].3.floor() as i32 != row {
        return None;
    }
    let mut run = vec![tests[first - 1]];
    for t in &tests[first..] {
        if t.3.floor() as i32 != row {
            return None;
        }
        run.push(*t);
        if t.1 >= X_HI {
            break;
        }
    }
    if run.last()?.1 < X_HI {
        return None;
    }
    if run.windows(2).any(|w| w[1].1 < w[0].1) {
        return None;
    }
    if run.iter().any(|t| t.2 < yband.0 || t.2 > yband.1) {
        return None;
    }
    // a face at whole x k is pinned when consecutive tests a < k <= b have k-1 <= a and b < k+1
    let unpinned = (PIN.0..=PIN.1)
        .filter(|&k| {
            let k = k as f64;
            !run.windows(2)
                .any(|w| w[0].1 < k && k <= w[1].1 && w[0].1 >= k - 1.0 && w[1].1 < k + 1.0)
        })
        .count();
    let gap = run.windows(2).map(|w| w[1].1 - w[0].1).fold(0.0, f64::max);
    Some(Score {
        row,
        gap: unpinned as f64 + gap / 10.0,
        tests: run,
    })
}

fn run() -> Result<(), String> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let (_course, world) = Course::load(&dir.join("course.json"))?;
    let base = Trajectory::read(&dir.join("runs/probe_base.traj.jsonl"))?;
    let args: Vec<String> = std::env::args().skip(1).collect();
    let n: usize = args.first().and_then(|a| a.parse().ok()).unwrap_or(400_000);
    let want: Vec<i32> = args.iter().skip(1).filter_map(|a| a.parse().ok()).collect();
    let k0s = (330, 395);
    // FMAP_Y=LO,HI keeps flights whose tested poses in the row all have LO <= y <= HI
    let yband = std::env::var("FMAP_Y")
        .ok()
        .and_then(|v| {
            v.split_once(',')
                .and_then(|(a, b)| Some((a.parse().ok()?, b.parse().ok()?)))
        })
        .unwrap_or((-10.0, 5.0));
    let tag = std::env::var("FMAP_TAG").unwrap_or_default();
    // the player after each base tick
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
    let keys = base.rows[k0s.0].input.keys.clone();
    let best: Vec<(i32, f64, Ending, Vec<(usize, f64, f64, f64)>)> = (0..64u64)
        .into_par_iter()
        .map(|seed| {
            let mut r = Rng(0x9E3779B97F4A7C15 ^ (seed + 1).wrapping_mul(0xD1B54A32D192ED03));
            let mut best: std::collections::BTreeMap<
                i32,
                (f64, Ending, Vec<(usize, f64, f64, f64)>),
            > = Default::default();
            for _ in 0..n / 64 {
                let e = Ending::random(&mut r, k0s);
                if let Some(s) = score(&at[e.k0], &e, &world, &keys, yband) {
                    let b = best
                        .entry(s.row)
                        .or_insert((f64::INFINITY, e.clone(), vec![]));
                    if s.gap < b.0 {
                        *b = (s.gap, e, s.tests);
                    }
                }
            }
            best
        })
        .reduce(Default::default, |mut a, b| {
            for (k, v) in b {
                match a.get(&k) {
                    Some(x) if x.0 <= v.0 => {}
                    _ => {
                        a.insert(k, v);
                    }
                }
            }
            a
        })
        .into_iter()
        .map(|(k, (g, e, t))| (k, g, e, t))
        .collect();
    for (row, gap, e, tests) in &best {
        println!(
            "row {row}: score {gap:.3}, k0 {}, keys {:?}, tests {}",
            e.k0,
            e.keys
                .iter()
                .map(|k| format!("{}:{:.1}/{:.1}", k.0, k.1, k.2))
                .collect::<Vec<_>>(),
            tests
                .iter()
                .map(|t| format!("{:.2}@{:.1}", t.1, t.2))
                .collect::<Vec<_>>()
                .join(" ")
        );
        if *gap < 1.0 && (want.is_empty() || want.contains(row)) {
            let mut rows = base.rows[..e.k0].to_vec();
            let mut pl = at[e.k0].clone();
            for i in 0..MAX_TICKS + 40 {
                let (y, pi) = e.rot(i);
                let input = InputRow {
                    yaw: y,
                    pitch: pi,
                    keys: keys.clone(),
                };
                let ti = TickInput {
                    y_rot: y as f32,
                    x_rot: pi as f32,
                    keys: keys_of(&keys)?,
                };
                if tick(&mut pl, &ti, &world).is_err() {
                    break;
                }
                rows.push(Row {
                    t: e.k0 + i + 1,
                    input,
                    state: FullState::from(&pl),
                });
            }
            let mut t = base.clone();
            t.rows = rows;
            t.arrivals.clear();
            t.header.source = format!(
                "finish_map: row z {row}, base probe_base to {}, keys {:?}; tested x {}",
                e.k0,
                e.keys,
                tests
                    .iter()
                    .map(|t| format!("{:.2}", t.1))
                    .collect::<Vec<_>>()
                    .join(" ")
            );
            let out = dir.join(format!("runs/fmap_{row}{tag}.traj.jsonl"));
            t.write(&out)?;
            println!("  wrote {}", out.display());
        }
    }
    Ok(())
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("finish_map: {e}");
            ExitCode::from(2)
        }
    }
}
