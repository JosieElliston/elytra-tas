//! Phase `nits`: tests of whether a feature of a flight is what the optimum needs, or the optimizer's.
//!
//! `solve BASE T0 NAME [OPTION...]`: BASE (in `runs/relax`) re-solved from tick T0 to the finish plane as one
//! generic-kernel solve, seeded with BASE's own controls, and with each option changed. Prints the crossing tick
//! (continuous, from the start) and writes the plan to `runs/nits/NAME.json` for plotting. Options:
//!
//! - `floor A B LO`: pitch at least LO degrees on ticks A..B (absolute ticks); `floor A B 0` forbids looking up there.
//! - `forbid X0 Y0 Z0 X1 Y1 Z1`: a box the solve must stay out of, to push a stretch onto another line.
//! - `allow X0 Y0 Z0 X1 Y1 Z1`: drop every obstacle box inside this one, for what that wall makes the flight do.
//! - `noserver`: don't hold the server's copy of the player clear, for what that constraint makes it do.
//! - `clearance soft T` or `clearance each R`: combine the boxes near a leg by soft-min at temperature T, or price each
//!   box within R of the margin on its own (`ddp::Clearance`), in place of the nearest box alone; `clearance barrier R`
//!   prices each box within R by a log barrier instead.
//! - `anticipate B [K]`: inactive legs within B blocks of the margin give the backward pass their curvature, at most K
//!   (`Opts::anticipate`, `anticipate_rho`).
//! - `rate W`: rotation priced at W over the whole horizon.
//! - `margin M`: clearance, 0.01 by default, as `ideas prices`.
//! - `seed NAME`: seed with `runs/nits/NAME.json`'s controls (solved from the same T0) in place of BASE's, to chain
//!   solves: tighten a floor in steps, or price rotation and then solve again unpriced.
//! - `pin T1 W`: in place of the finish, reach BASE's own state at tick T1, on time, with rotation priced at W and its
//!   edges priced against BASE's rotations. The seed already reaches it, so this asks only whether a smoother way
//!   there exists at no cost in time: prints the price and pitch travel, seed against solved.
//! - `noise N DEG SEED`: N more solves, each from BASE's controls plus a smooth random pitch and lead wave of DEG
//!   degrees, for the spread of where the solver lands; the best is written.
//!
//! why compare against `solve BASE T0 ctl` and not BASE's own time? A re-solve alone moves the time (the solve
//! isn't the one BASE came from), so a change counts only against a control solved the same way.
//!
//! `cargo run --release -p academy --bin nits -- solve f527_0.3 60 ctl`

use std::path::Path;
use std::sync::Arc;

use etas::course::Course;
use etas::solve::bounces::{SCALE, flight, state_at};
use etas::solve::ddp::{
    Clearance, Goal, Opts, Problem, Rate, U, control, input_at, lead_of, rotation,
};
use etas::solve::smooth::DELTA;
use etas::solve::walls::Walls;
use etas::trajectory::Trajectory;
use rayon::prelude::*;
use world::Aabb;

struct Args {
    floors: Vec<(usize, usize, f64)>,
    forbid: Vec<Aabb>,
    allow: Vec<Aabb>,
    server: bool,
    rate: f64,
    clearance: Clearance,
    anticipate: f64,
    anticipate_rho: f64,
    margin: f64,
    noise: Option<(usize, f64, u64)>,
    seed: Option<String>,
    pin: Option<(usize, f64)>,
}

fn parse(a: &[String]) -> Result<Args, String> {
    let mut r = Args {
        floors: vec![],
        forbid: vec![],
        allow: vec![],
        server: true,
        rate: 0.0,
        clearance: Clearance::Min,
        anticipate: 0.0,
        anticipate_rho: f64::INFINITY,
        margin: 0.01,
        noise: None,
        seed: None,
        pin: None,
    };
    let mut i = 0;
    let f = |s: &String| s.parse::<f64>().map_err(|e| format!("{s}: {e}"));
    while i < a.len() {
        match a[i].as_str() {
            "floor" => {
                r.floors.push((
                    f(&a[i + 1])? as usize,
                    f(&a[i + 2])? as usize,
                    f(&a[i + 3])?,
                ));
                i += 4;
            }
            "forbid" => {
                let v: Vec<f64> = a[i + 1..i + 7].iter().map(f).collect::<Result<_, _>>()?;
                r.forbid.push(Aabb {
                    min: [v[0], v[1], v[2]],
                    max: [v[3], v[4], v[5]],
                });
                i += 7;
            }
            "allow" => {
                let v: Vec<f64> = a[i + 1..i + 7].iter().map(f).collect::<Result<_, _>>()?;
                r.allow.push(Aabb {
                    min: [v[0], v[1], v[2]],
                    max: [v[3], v[4], v[5]],
                });
                i += 7;
            }
            "noserver" => {
                r.server = false;
                i += 1;
            }
            "clearance" => {
                r.clearance = match a[i + 1].as_str() {
                    "soft" => Clearance::Soft(f(&a[i + 2])?),
                    "barrier" => Clearance::Barrier {
                        reach: f(&a[i + 2])?,
                    },
                    "each" => Clearance::EachBox {
                        reach: f(&a[i + 2])?,
                    },
                    "min" => Clearance::Min,
                    o => return Err(format!("clearance {o}?")),
                };
                i += if r.clearance == Clearance::Min { 2 } else { 3 };
            }
            "anticipate" => {
                r.anticipate = f(&a[i + 1])?;
                i += 2;
                if let Some(k) = a.get(i).and_then(|s| s.parse::<f64>().ok()) {
                    r.anticipate_rho = k;
                    i += 1;
                }
            }
            "rate" => {
                r.rate = f(&a[i + 1])?;
                i += 2;
            }
            "margin" => {
                r.margin = f(&a[i + 1])?;
                i += 2;
            }
            "pin" => {
                r.pin = Some((f(&a[i + 1])? as usize, f(&a[i + 2])?));
                i += 3;
            }
            "seed" => {
                r.seed = Some(a[i + 1].clone());
                i += 2;
            }
            "noise" => {
                r.noise = Some((f(&a[i + 1])? as usize, f(&a[i + 2])?, f(&a[i + 3])? as u64));
                i += 4;
            }
            o => return Err(format!("unknown option {o}")),
        }
    }
    Ok(r)
}

/// A smooth wave on the controls: a few random sines over the horizon, `deg` at most.
fn wave(n: usize, deg: f64, seed: u64) -> Vec<[f64; 2]> {
    let mut s = seed
        .wrapping_mul(6364136223846793005)
        .wrapping_add(1442695040888963407);
    let mut rnd = || {
        s = s
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (s >> 11) as f64 / (1u64 << 53) as f64
    };
    let terms: Vec<[f64; 4]> = (0..6)
        .map(|_| {
            [
                rnd() * 2.0 - 1.0,
                rnd() * 2.0 - 1.0,
                1.0 + rnd() * 8.0,
                rnd() * 6.3,
            ]
        })
        .collect();
    (0..n)
        .map(|k| {
            let x = k as f64 / n as f64;
            let mut v = [0.0; 2];
            for t in &terms {
                v[0] += t[0] * (t[2] * x * 6.3 + t[3]).sin();
                v[1] += t[1] * (t[2] * x * 6.3 + t[3]).cos();
            }
            [v[0] * deg / 6.0, v[1] * deg / 6.0]
        })
        .collect()
}

fn solve(
    dir: &Path,
    course: &Course,
    w: &world::World,
    base: &str,
    t0: usize,
    name: &str,
    a: &Args,
) -> Result<(), String> {
    let t = Trajectory::read(&dir.join(format!("runs/relax/{base}.traj.jsonl")))?;
    let at = course.region("finish")?.working.min[2].ok_or("finish has no z_min")?;
    let pos = |i: usize| state_at(&t, i).position;
    let end = (t0 + 1..t.rows.len())
        .find(|&i| pos(i - 1)[2] <= at && pos(i)[2] > at)
        .ok_or("no finish")?;
    let pts: Vec<[f64; 3]> = t.rows.iter().map(|r| r.state.position).collect();
    let all = Walls::around(w, &pts, 8.0, 1.0);
    let walls = all.without_boxes(&a.allow).with_boxes(&a.forbid);
    if !a.allow.is_empty() {
        println!(
            "  allow: {} obstacle boxes dropped",
            all.boxes.len() - (walls.boxes.len() - a.forbid.len())
        );
    }
    let mut seed: Vec<U> = (t0..end)
        .map(|i| {
            let r = &t.rows[i].input;
            control(lead_of(&flight(state_at(&t, i)), r.yaw), r.pitch)
        })
        .collect();
    if let Some(s) = &a.seed {
        let j: serde_json::Value = serde_json::from_str(
            &std::fs::read_to_string(dir.join(format!("runs/nits/{s}.json")))
                .map_err(|e| format!("{s}: {e}"))?,
        )
        .map_err(|e| e.to_string())?;
        if j["t0"].as_u64() != Some(t0 as u64) {
            return Err(format!("{s} was solved from {}, not {t0}", j["t0"]));
        }
        seed = j["rows"]
            .as_array()
            .unwrap()
            .iter()
            .map(|r| [r["u"][0].as_f64().unwrap(), r["u"][1].as_f64().unwrap()])
            .collect();
    }
    let n = seed.len() + 80;
    let pitch_lo = (!a.floors.is_empty()).then(|| {
        Arc::new(
            (t0..t0 + n)
                .map(|k| {
                    a.floors
                        .iter()
                        .filter(|f| f.0 <= k && k < f.1)
                        .map(|f| f.2)
                        .fold(f64::NEG_INFINITY, f64::max)
                })
                .collect::<Vec<_>>(),
        )
    });
    let pb = Problem {
        kernel: sim::generic::Generic::default(),
        walls: &walls,
        x0: flight(state_at(&t, t0)),
        goal: Goal::Gate {
            normal: [0.0, 0.0, 1.0],
            at,
            cap: n,
            lo: [f64::NEG_INFINITY; 3],
            hi: [f64::INFINITY; 3],
        },
        opts: Opts {
            tol: 1e-6,
            margin: a.margin,
            server: a.server,
            c0: 1e3,
            iters: 300,
            rate: if a.rate > 0.0 {
                Rate::new(a.rate, DELTA)
            } else {
                Rate::default()
            },
            pitch_lo,
            clearance: a.clearance,
            anticipate: a.anticipate,
            anticipate_rho: a.anticipate_rho,
            ..Opts::default()
        },
    };
    if let Some((t1, wgt)) = a.pin {
        let ctl = |i: usize| {
            let r = &t.rows[i].input;
            control(lead_of(&flight(state_at(&t, i)), r.yaw), r.pitch)
        };
        let xs: Vec<_> = (t0..=t1).map(|i| flight(state_at(&t, i))).collect();
        let us: Vec<U> = (t0..t1).map(ctl).collect();
        let rate = Rate {
            from: Some(rotation(&flight(state_at(&t, t0 - 1)), &ctl(t0 - 1))),
            to: Some(rotation(&xs[t1 - t0], &ctl(t1))),
            ..Rate::new(wgt, DELTA)
        };
        let pp = Problem {
            goal: Goal::Reach {
                target: xs[t1 - t0],
                scale: SCALE,
            },
            opts: Opts {
                rate,
                ..pb.opts.clone()
            },
            ..pb.clone()
        };
        let s = pp.solve(&us);
        println!(
            "{name}: pinned at {t1}, feasible {} (seed clear {:.4}, solved {:.4}); price {:.4} (seed {:.4}); pitch travel {:.1} (seed {:.1}), yaw travel {:.1} (seed {:.1})",
            s.feasible,
            pp.worst(&xs, &us),
            pp.worst(&s.plan.x, &s.plan.u),
            pp.rate_price(&s.plan.x, &s.plan.u),
            pp.rate_price(&xs, &us),
            pp.travel(&s.plan.x, &s.plan.u)[1].to_degrees(),
            pp.travel(&xs, &us)[1].to_degrees(),
            pp.travel(&s.plan.x, &s.plan.u)[0].to_degrees(),
            pp.travel(&xs, &us)[0].to_degrees(),
        );
        for st in &s.stages {
            println!(
                "  stage rho {:.0e} iters {} value {:.2e} worst {:.4}",
                st.rho, st.iters, st.value, st.worst
            );
        }
        return write(
            dir,
            name,
            base,
            t0,
            f64::NAN,
            s.feasible,
            &s,
            t.rows[t0].input.yaw,
        );
    }
    let mut seeds = vec![seed.clone()];
    if let Some((k, deg, s)) = a.noise {
        for j in 0..k {
            let wv = wave(seed.len(), deg, s * 1000 + j as u64);
            seeds.push(
                seed.iter()
                    .zip(&wv)
                    .map(|(u, d)| [u[0] + d[0].to_radians(), u[1] + d[1].to_radians()])
                    .collect(),
            );
        }
    }
    let solved: Vec<_> = seeds
        .par_iter()
        .map(|s| {
            let r = pb.solve(s);
            let v = t0 as f64 + pb.value(&r.plan.x);
            (v, r)
        })
        .collect();
    let vals: Vec<(f64, bool)> = solved.iter().map(|(v, r)| (*v, r.feasible)).collect();
    if seeds.len() > 1 {
        let mut f: Vec<f64> = vals.iter().filter(|v| v.1).map(|v| v.0).collect();
        f.sort_by(f64::total_cmp);
        println!(
            "{name}: {} of {} feasible; crossings {}",
            f.len(),
            vals.len(),
            f.iter()
                .map(|v| format!("{v:.3}"))
                .collect::<Vec<_>>()
                .join(" ")
        );
        println!(
            "  unperturbed seed: {:.3} feasible {}",
            vals[0].0, vals[0].1
        );
    }
    for st in &solved[0].1.stages {
        println!(
            "  stage rho {:.0e} iters {} value {:.4} worst {:.4}",
            st.rho, st.iters, st.value, st.worst
        );
    }
    let (v, best) = solved
        .iter()
        .filter(|(_, r)| r.feasible)
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .or_else(|| solved.first())
        .unwrap();
    let base_v = t0 as f64
        + pb.value(
            &(t0..=end)
                .map(|i| flight(state_at(&t, i)))
                .collect::<Vec<_>>(),
        );
    println!(
        "{name}: crossing {v:.4} feasible {} clear {:.4} (BASE as it flies, in this kernel: {base_v:.4})",
        best.feasible,
        pb.worst(&best.plan.x, &best.plan.u)
    );
    write(
        dir,
        name,
        base,
        t0,
        *v,
        best.feasible,
        best,
        t.rows[t0].input.yaw,
    )
}

/// Absolute yaw and pitch per tick, positions, wall multipliers and the controls, to `runs/nits/NAME.json`.
#[allow(clippy::too_many_arguments)]
fn write(
    dir: &Path,
    name: &str,
    base: &str,
    t0: usize,
    v: f64,
    feasible: bool,
    best: &etas::solve::ddp::Solved,
    yaw0: f64,
) -> Result<(), String> {
    let mut yaw = yaw0;
    let rows: Vec<serde_json::Value> = best
        .plan
        .u
        .iter()
        .enumerate()
        .map(|(k, u)| {
            let (i, y) = input_at(&best.plan.x[k], u, yaw);
            yaw = y;
            let x = &best.plan.x[k + 1];
            let m: f64 = best.mult.walls.get(k).map_or(0.0, |m| m.iter().sum::<f64>())
                + best.mult.each_box.get(k).map_or(0.0, |v| v.iter().map(|p| p.2).sum::<f64>());
            serde_json::json!({"t": t0 + k, "yaw": y, "pitch": i.pitch, "pos": [x[0], x[1], x[2]], "vel": [x[3], x[4], x[5]], "mult": m, "u": [u[0], u[1]]})
        })
        .collect();
    std::fs::create_dir_all(dir.join("runs/nits")).map_err(|e| e.to_string())?;
    std::fs::write(
        dir.join(format!("runs/nits/{name}.json")),
        serde_json::to_string(&serde_json::json!({"base": base, "t0": t0, "crossing": v, "feasible": feasible, "rows": rows})).unwrap(),
    )
    .map_err(|e| e.to_string())
}

fn main() -> Result<(), String> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let (course, w) = Course::load(dir)?;
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        Some("solve") if args.len() >= 4 => {
            let a = parse(&args[4..])?;
            solve(dir, &course, &w, &args[1], args[2].parse().map_err(|_| "T0")?, &args[3], &a)
        }
        _ => Err("solve BASE T0 NAME [floor A B LO] [forbid X0 Y0 Z0 X1 Y1 Z1] [rate W] [margin M] [noise N DEG SEED]".into()),
    }
}
