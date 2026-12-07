//! Phase `door`: what a state at the start room's door is worth, as the best time from it to a later
//! gate, solved from seeds in several basins, over door states spread far beyond any one flight's.
//!
//! why? a start is judged only by how it leaves the room (the timer starts at the door), so a value of
//! door states ranks starts. Taking it from one flight's tail would favor states like that flight's;
//! solving a long stretch from each state, from many seeds, shouldn't.
//!
//! - `geom`: the free space on each plane: the door, `g1` (the hall's exit) and `g2` (the shaft).
//! - `sample OUT N FIRST GATE BOX`: door states by a Halton sequence over `BOX` (`wide` or `near`), each
//!   solved to `GATE` (`g1` or `g2`) from every seed; appends to `runs/door/OUT`.
//! - `neighbors IN OUT GATE K`: each state retries its `K` nearest states' best controls.
//! - `probe`: the 527's own door state and controls, to each gate at several margins.
//!
//! As of 2026-12-06 23:30 EST, 600 `near` states at margin 0.008 (`door_fit.py`):
//! - The solves are the noise floor. The next-best basin sits a median 0.53 ticks above the best to `g1`
//!   and 2.07 to `g2`, every seed family wins somewhere, and from the 527's own door state `g2` reads
//!   117.8 against the 527's 116.8. `neighbors` passes improved 0-16 of 383 states.
//! - `g1` alone is greedy: from the 527's state it reaches `g1` 0.5 ticks before the 527 does. Among `g1`'s
//!   best fifth, `g2 - g1` has sd 4.3 ticks and rank correlation 0.75.
//! - A quadratic over the box misses by 4.2 (`g1`) and 7.7 (`g2`) ticks rms held out, and by 5.6 within
//!   0.6 of the 527's state, against a spread of 7.1 there; 5 nearest neighbors do no better. The values
//!   have basins (which slit, which way round), and a minimum over basins isn't smooth.
//!
//! `cargo run --release -p academy --bin door -- PHASE`

use std::io::Write;
use std::path::Path;
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::Instant;

use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use etas::course::Course;
use etas::solve::bounces::{flight, state_at};
use etas::solve::ddp::{Goal, Opts, Plan, Problem, U, X, control, lead_of, step};
use etas::solve::gate::Gate;
use etas::solve::walls::Walls;
use etas::trajectory::Trajectory;
use sim::generic::Generic;
use world::World;

/// The flight whose path the seeds follow, and whose controls are one seed.
const REFERENCE: &str = "runs/slabland/f527_0.3.traj.jsonl";
const DOOR_Z: f64 = 205.0;
/// Clearance for a value solve. why under `optimize`'s 0.012? the 527 passes a wall about 67 ticks past
/// the door closer than that once the generic kernel's drift (0.045 blocks there) moves it, so at 0.02 its
/// own line is infeasible and the shaft's values came from worse basins (2026-12-06).
const MARGIN: f64 = 0.008;
const LOOSE: f64 = 0.003;

fn door() -> Gate {
    Gate { axis: 2, sign: -1.0, at: -DOOR_Z, lo: [-34.0, 195.0], hi: [-18.0, 212.0] }
}

/// Just past the hall's north wall, about 55 ticks past the door on the 527: its window slits
/// (x about -43 and -38, -16 and -11) and doorway (-29 to -26) are the only ways on.
fn g1() -> Gate {
    Gate { axis: 2, sign: -1.0, at: -100.0, lo: [-50.0, 180.0], hi: [-5.0, 200.0] }
}

/// The shaft after the turn east, about 120 ticks past the door: `routes`' `t139`.
fn g2() -> Gate {
    Gate { axis: 1, sign: -1.0, at: -152.0, lo: [-17.0, 19.7], hi: [33.0, 69.7] }
}

fn gate_named(s: &str) -> Result<Gate, String> {
    match s {
        "g1" => Ok(g1()),
        "g2" => Ok(g2()),
        _ => Err(format!("gate {s}?")),
    }
}

fn opts() -> Opts {
    Opts { tol: 1e-6, margin: MARGIN, ..Opts::default() }
}

fn solved(pb: &Problem, plan: &Plan) -> bool {
    let loose = Problem { opts: Opts { margin: MARGIN - LOOSE, ..pb.opts.clone() }, ..pb.clone() };
    loose.feasible(plan)
}

/// The reference from its door crossing on: states and controls.
struct Reference {
    x: Vec<X>,
    u: Vec<U>,
}

fn reference(dir: &Path) -> Result<Reference, String> {
    let rec = Trajectory::read(&dir.join(REFERENCE))?;
    let exit = (1..rec.rows.len())
        .find(|&t| state_at(&rec, t).position[2] < DOOR_Z)
        .ok_or("no exit")?;
    let n = rec.rows.len();
    let x: Vec<X> = (exit..n).map(|t| flight(state_at(&rec, t))).collect();
    let u = (exit..n - 1)
        .map(|t| {
            let i = &rec.rows[t].input;
            control(lead_of(&flight(state_at(&rec, t)), i.yaw), i.pitch)
        })
        .collect();
    Ok(Reference { x, u })
}

fn walls_for(w: &World, r: &Reference) -> Walls {
    let pts: Vec<[f64; 3]> = r.x.iter().take(200).map(|x| [x[0], x[1], x[2]]).collect();
    Walls::around(w, &pts, 14.0, 1.0)
}

/// `geom`: each plane's free cells, by the gliding box's clearance at a point.
fn geom(dir: &Path, w: &World) -> Result<(), String> {
    let r = reference(dir)?;
    let walls = walls_for(w, &r);
    for (name, g, step_) in [("door", door(), 0.5), ("g1", g1(), 0.5), ("g2", g2(), 1.0)] {
        let f = g.free();
        println!("{name}: axis {} at {}; rows {} from {} down, cols {} from {}", g.axis, g.sign * g.at, ["x", "y", "z"][f[1]], g.hi[1], ["x", "y", "z"][f[0]], g.lo[0]);
        let mut b = g.hi[1];
        while b >= g.lo[1] {
            let mut line = format!("{b:7.1} ");
            let mut a = g.lo[0];
            while a <= g.hi[0] {
                let mut p = [0.0; 3];
                p[g.axis] = g.sign * g.at;
                p[f[0]] = a;
                p[f[1]] = b;
                let c = if walls.covers(p) { walls.clearance(p, p).0 } else { -9.0 };
                line.push(if c <= -9.0 { '?' } else if c < 0.0 { '#' } else if c < 0.3 { '+' } else { '.' });
                a += step_;
            }
            println!("{line}");
            b -= step_;
        }
        let rx = r.x.iter().zip(r.x.iter().skip(1)).find(|(_, b)| g.sign * b[g.axis] > g.at);
        if let Some((_, b)) = rx {
            println!("  527 crosses near {:.2} {:.2}", b[f[0]], b[f[1]]);
        }
    }
    Ok(())
}

/// A first guess along `path` from `x0` that stays out of walls: per tick, the control that, held for
/// `ahead` ticks, gets furthest along the path, less `cross` per block off it. As in `dome`/`routes`.
fn guided(walls: &Walls, x0: &X, path: &[[f64; 3]], ahead: usize, cross: f64, cap: usize) -> Vec<U> {
    let k = Generic::default();
    let d = |a: &[f64; 3], b: &[f64; 3]| ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt();
    let mut arc = vec![0.0];
    for w in path.windows(2) {
        arc.push(arc.last().unwrap() + d(&w[0], &w[1]));
    }
    let nearest = |p: &[f64; 3], from: usize, span: usize| -> usize {
        (from..(from + span).min(path.len())).min_by(|&a, &b| d(&path[a], p).total_cmp(&d(&path[b], p))).unwrap_or(from)
    };
    let mut x = *x0;
    let mut at = 0usize;
    let mut u = Vec::new();
    while u.len() < cap && at + 1 < path.len() {
        let mut best = (f64::NEG_INFINITY, [0.0, 0.0]);
        for lead_i in -6i32..=6 {
            for pitch in [-30.0f64, -10.0, 0.0, 10.0, 20.0, 35.0, 55.0, 80.0] {
                let c = [lead_i as f64 * 0.2, pitch.to_radians()];
                let mut s = x;
                let mut j = at;
                let mut score = f64::NEG_INFINITY;
                let mut clear = 0;
                for t in 0..ahead {
                    let (n, corners) = step(&k, &s, c);
                    if corners.windows(2).any(|l| walls.clearance(l[0], l[1]).0 < 0.05) {
                        break;
                    }
                    s = n;
                    let p = [s[0], s[1], s[2]];
                    j = nearest(&p, j, 16);
                    clear = t + 1;
                    score = arc[j] - cross * d(&path[j], &p);
                }
                let total = score - 4.0 * (ahead - clear) as f64;
                if total > best.0 {
                    best = (total, c);
                }
            }
        }
        x = step(&k, &x, best.1).0;
        let p = [x[0], x[1], x[2]];
        at = nearest(&p, at, 16);
        u.push(best.1);
    }
    if u.is_empty() {
        u.push([0.0, 0.0]);
    }
    u
}

fn halton(mut i: usize, base: usize) -> f64 {
    let (mut f, mut r) = (1.0, 0.0);
    while i > 0 {
        f /= base as f64;
        r += f * (i % base) as f64;
        i /= base;
    }
    r
}

/// The sampled boxes: door position, speed, the velocity's climb angle and heading off north (degrees),
/// and `tau`. `wide` is far past anything a start reaches; `near` spans the doorway but keeps
/// velocities to ones a start might leave with (the 527: 1.78 b/t, climb -23, heading -6).
const LO: [f64; 6] = [-33.0, 196.0, 0.6, -60.0, -40.0, 0.0];
const HI: [f64; 6] = [-19.0, 211.0, 2.8, 25.0, 40.0, 1.0];
const NEAR_LO: [f64; 6] = [-32.0, 198.0, 1.2, -45.0, -20.0, 0.0];
const NEAR_HI: [f64; 6] = [-21.0, 210.5, 2.4, 0.0, 15.0, 1.0];

fn sample_box(name: &str) -> Result<([f64; 6], [f64; 6]), String> {
    match name {
        "wide" => Ok((LO, HI)),
        "near" => Ok((NEAR_LO, NEAR_HI)),
        _ => Err(format!("box {name}?")),
    }
}

/// A door state from the box's coordinates: `[x, y, speed, climb, heading, tau]`.
fn door_state(s: &[f64; 6]) -> X {
    let (sp, cl, hd) = (s[2], s[3].to_radians(), s[4].to_radians());
    let v = [sp * cl.cos() * hd.sin(), sp * cl.sin(), -sp * cl.cos() * hd.cos()];
    door().state(&[s[0], s[1], v[0], v[1], v[2], s[5]])
}

/// Paths for the seeds: the reference's, and copies shifted sideways or up and down by `shift` blocks,
/// tapering to none at the gate so every one still goes through it.
fn paths(r: &Reference, g: &Gate) -> Vec<Vec<[f64; 3]>> {
    let end = r.x.iter().position(|x| g.sign * x[g.axis] > g.at + 0.0).unwrap_or(r.x.len() - 1);
    let end = (end + 12).min(r.x.len() - 1);
    let base: Vec<[f64; 3]> = r.x[..=end].iter().map(|x| [x[0], x[1], x[2]]).collect();
    let mut out = vec![base.clone()];
    let n = base.len() as f64;
    for (dx, dy) in [(3.0, 0.0), (-3.0, 0.0), (0.0, 3.0), (0.0, -3.0)] {
        out.push(
            base.iter()
                .enumerate()
                .map(|(i, p)| {
                    let k = (1.0 - i as f64 / (0.7 * n)).max(0.0);
                    [p[0] + dx * k, p[1] + dy * k, p[2]]
                })
                .collect(),
        );
    }
    out
}

#[derive(Serialize, Deserialize)]
struct Sample {
    i: usize,
    s: [f64; 6],
    x0: X,
    /// Per seed: ticks from the door crossing to the gate's, by secant (`tau` + the solve's value).
    seeds: Vec<Option<f64>>,
    best: Option<f64>,
    /// The best's crossing state, for a value past the gate.
    cross: Option<X>,
    ticks: Option<usize>,
    /// The best's controls.
    #[serde(default)]
    u: Option<Vec<U>>,
}

/// A door state's box coordinates, for any state just past the plane.
fn coords(x: &X) -> [f64; 6] {
    let sp = (x[3] * x[3] + x[4] * x[4] + x[5] * x[5]).sqrt();
    let h = (x[3] * x[3] + x[5] * x[5]).sqrt();
    let tau = (x[2] - DOOR_Z) / x[5];
    [x[0] - x[3] * tau, x[1] - x[4] * tau, sp, x[4].atan2(h).to_degrees(), x[3].atan2(-x[5]).to_degrees(), tau]
}

fn gate_problem<'a>(walls: &'a Walls, g: &Gate, x0: X, cap: usize) -> Problem<'a> {
    let goal = Goal::Gate {
        normal: g.normal(),
        at: g.at,
        cap: cap + 40,
        lo: { let mut lo = [f64::NEG_INFINITY; 3]; let f = g.free(); lo[f[0]] = g.lo[0]; lo[f[1]] = g.lo[1]; lo },
        hi: { let mut hi = [f64::INFINITY; 3]; let f = g.free(); hi[f[0]] = g.hi[0]; hi[f[1]] = g.hi[1]; hi },
    };
    Problem { kernel: Generic::default(), walls, x0, goal, opts: opts() }
}

fn solve_one(walls: &Walls, r: &Reference, ps: &[Vec<[f64; 3]>], g: &Gate, x0: X, tau: f64) -> Sample {
    let cap = ps[0].len() + 40;
    let mut seeds: Vec<Vec<U>> = vec![r.u[..ps[0].len().min(r.u.len())].to_vec()];
    for (k, p) in ps.iter().enumerate() {
        seeds.push(guided(walls, &x0, p, 10, 0.3, cap));
        if k == 0 {
            seeds.push(guided(walls, &x0, p, 6, 0.3, cap));
            seeds.push(guided(walls, &x0, p, 16, 1.0, cap));
        }
    }
    solve_seeds(walls, g, x0, tau, &seeds, cap)
}

fn solve_seeds(walls: &Walls, g: &Gate, x0: X, tau: f64, seeds: &[Vec<U>], cap: usize) -> Sample {
    let pb = gate_problem(walls, g, x0, cap);
    let mut vals = Vec::new();
    let mut best: Option<(f64, Plan)> = None;
    for seed in seeds {
        let sol = pb.solve(seed);
        let ok = solved(&pb, &sol.plan) && sol.plan.x.iter().all(|x| walls.covers([x[0], x[1], x[2]]));
        if !ok {
            vals.push(None);
            continue;
        }
        let v = pb.value(&sol.plan.x) + tau;
        vals.push(Some(v));
        if best.as_ref().is_none_or(|b| v < b.0) {
            best = Some((v, sol.plan));
        }
    }
    Sample {
        i: 0,
        s: [0.0; 6],
        x0,
        seeds: vals,
        best: best.as_ref().map(|b| b.0),
        cross: best.as_ref().map(|b| *b.1.x.last().unwrap()),
        ticks: best.as_ref().map(|b| b.1.u.len()),
        u: best.as_ref().map(|b| b.1.u.clone()),
    }
}

/// `neighbors IN OUT GATE K`: each sample retries the best controls of its `K` nearest that solved,
/// by the box's scaled coordinates, keeping what's better. why? a solve from one state lands in some
/// basin; a neighbor's plan carries its basin over, so an outlier above its neighbors gets a second chance.
fn neighbors(dir: &Path, w: &World, args: &[String]) -> Result<(), String> {
    let (inp, outp) = (args.first().ok_or("IN?")?, args.get(1).ok_or("OUT?")?);
    let g = gate_named(args.get(2).map_or("g1", |s| s.as_str()))?;
    let k: usize = args.get(3).map_or(Ok(8), |a| a.parse()).map_err(|e| format!("{e}"))?;
    let r = reference(dir)?;
    let walls = walls_for(w, &r);
    let text = std::fs::read_to_string(dir.join("runs/door").join(inp)).map_err(|e| e.to_string())?;
    let rows: Vec<Sample> = text.lines().map(|l| serde_json::from_str(l).map_err(|e| e.to_string())).collect::<Result<_, _>>()?;
    let c: Vec<[f64; 6]> = rows.iter().map(|r| coords(&r.x0)).collect();
    let scale: [f64; 6] = std::array::from_fn(|i| HI[i] - LO[i]);
    let t0 = Instant::now();
    let better = AtomicUsize::new(0);
    let out: Vec<Sample> = rows
        .par_iter()
        .enumerate()
        .map(|(i, row)| {
            let mut near: Vec<(f64, usize)> = rows
                .iter()
                .enumerate()
                .filter(|(j, o)| *j != i && o.u.is_some())
                .map(|(j, _)| ((0..6).map(|a| ((c[i][a] - c[j][a]) / scale[a]).powi(2)).sum::<f64>(), j))
                .collect();
            near.sort_by(|a, b| a.0.total_cmp(&b.0));
            let seeds: Vec<Vec<U>> = near.iter().take(k).map(|&(_, j)| rows[j].u.clone().unwrap()).collect();
            let cap = seeds.iter().map(|s| s.len()).max().unwrap_or(60) + 20;
            let tau = coords(&row.x0)[5];
            let s = solve_seeds(&walls, &g, row.x0, tau, &seeds, cap);
            let mut keep = Sample { i: row.i, s: row.s, x0: row.x0, seeds: row.seeds.clone(), best: row.best, cross: row.cross, ticks: row.ticks, u: row.u.clone() };
            keep.seeds.extend(s.seeds);
            if s.best.is_some_and(|b| row.best.is_none_or(|o| b < o - 1e-9)) {
                better.fetch_add(1, Ordering::Relaxed);
                keep.best = s.best;
                keep.cross = s.cross;
                keep.ticks = s.ticks;
                keep.u = s.u;
            }
            keep
        })
        .collect();
    let mut f = std::fs::File::create(dir.join("runs/door").join(outp)).map_err(|e| e.to_string())?;
    for o in &out {
        writeln!(f, "{}", serde_json::to_string(o).unwrap()).unwrap();
    }
    println!("{} of {} improved in {:.0} s", better.load(Ordering::Relaxed), out.len(), t0.elapsed().as_secs_f64());
    Ok(())
}

fn sample(dir: &Path, w: &World, args: &[String]) -> Result<(), String> {
    let out_name = args.first().ok_or("OUT?")?;
    let n: usize = args.get(1).ok_or("N?")?.parse().map_err(|e| format!("{e}"))?;
    let first: usize = args.get(2).map_or(Ok(1), |a| a.parse()).map_err(|e| format!("{e}"))?;
    let g = gate_named(args.get(3).map_or("g1", |s| s.as_str()))?;
    let (lo, hi) = sample_box(args.get(4).map_or("wide", |s| s.as_str()))?;
    let r = reference(dir)?;
    let walls = walls_for(w, &r);
    let ps = paths(&r, &g);
    std::fs::create_dir_all(dir.join("runs/door")).map_err(|e| e.to_string())?;
    let out = Mutex::new(
        std::fs::OpenOptions::new().create(true).append(true).open(dir.join("runs/door").join(out_name)).map_err(|e| e.to_string())?,
    );
    let t0 = Instant::now();
    let done = AtomicUsize::new(0);
    // index 0 is the reference's own door state
    let got: usize = (first..first + n)
        .into_par_iter()
        .map(|i| {
            let (s, x0) = if i == 0 {
                let x = r.x[0];
                (coords(&x), x)
            } else {
                let u = [halton(i, 2), halton(i, 3), halton(i, 5), halton(i, 7), halton(i, 11), halton(i, 13)];
                let s: [f64; 6] = std::array::from_fn(|k| lo[k] + u[k] * (hi[k] - lo[k]));
                (s, door_state(&s))
            };
            let k = done.fetch_add(1, Ordering::Relaxed);
            if k % 20 == 0 {
                eprintln!("{k}/{n} ({:.0} s)", t0.elapsed().as_secs_f64());
            }
            let p = [x0[0], x0[1], x0[2]];
            if !walls.covers(p) || walls.clearance(p, p).0 < 0.1 {
                return 0;
            }
            let tau = if i == 0 { (x0[2] - DOOR_Z) / x0[5] } else { s[5] };
            let mut rec = solve_one(&walls, &r, &ps, &g, x0, tau);
            rec.i = i;
            rec.s = s;
            let mut f = out.lock().unwrap();
            writeln!(f, "{}", serde_json::to_string(&rec).unwrap()).unwrap();
            1
        })
        .sum();
    println!("{got} of {n} written in {:.0} s", t0.elapsed().as_secs_f64());
    Ok(())
}

fn main() -> Result<(), String> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let (_course, world): (Course, World) = Course::load(dir)?;
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(|a| a.as_str()) {
        Some("geom") => geom(dir, &world),
        Some("probe") => {
            let r = reference(dir)?;
            let walls = walls_for(&world, &r);
            for g in [g1(), g2()] {
                let ax = g.axis;
                let end = r.x.iter().position(|x| g.sign * x[g.axis] > g.at).unwrap();
                let seed = r.u[..end + 2].to_vec();
                let ro = Problem { opts: opts(), ..gate_problem(&walls, &g, r.x[0], end + 40) }.rollout(&seed);
                let (mut worst, mut at, mut dev) = (f64::MAX, 0, 0.0f64);
                for t in 0..end {
                    let (_, corners) = step(&Generic::default(), &ro[t], seed[t]);
                    for l in corners.windows(2) {
                        let c = walls.clearance(l[0], l[1]).0;
                        if c < worst { worst = c; at = t; }
                    }
                    dev = dev.max((0..3).map(|k| (ro[t][k] - r.x[t][k]).powi(2)).sum::<f64>().sqrt());
                }
                println!("gate axis {ax}: 527 crosses after {end} ticks; its controls under Generic: worst clearance {worst:.4} at t{at}, max drift from its path {dev:.3}");
                for m in [0.02, 0.012, 0.005] {
                    let pb = Problem { opts: Opts { margin: m, ..opts() }, ..gate_problem(&walls, &g, r.x[0], end + 40) };
                    let sol = pb.solve(&seed);
                    let loose = Problem { opts: Opts { margin: m - LOOSE, ..pb.opts.clone() }, ..pb.clone() };
                    println!("  margin {m}: feasible {} value {:.3}", loose.feasible(&sol.plan), pb.value(&sol.plan.x));
                }
            }
            Ok(())
        }
        Some("scan") => {
            let r = reference(dir)?;
            let walls = walls_for(&world, &r);
            for z in [101.0, 99.0, 97.0, 95.0] {
                println!("z {z}: rows y 200..176, cols x -60..0 by 1");
                for yi in 0..25 {
                    let y = 200.0 - yi as f64;
                    let mut line = format!("{y:6.1} ");
                    for xi in 0..61 {
                        let p = [-60.0 + xi as f64, y, z];
                        let c = if walls.covers(p) { walls.clearance(p, p).0 } else { -9.0 };
                        line.push(if c <= -9.0 { '?' } else if c < 0.0 { '#' } else if c < 0.3 { '+' } else { '.' });
                    }
                    println!("{line}");
                }
            }
            Ok(())
        }
        Some("sample") => sample(dir, &world, &args[1..]),
        Some("neighbors") => neighbors(dir, &world, &args[1..]),
        p => Err(format!("{p:?}?")),
    }
}
