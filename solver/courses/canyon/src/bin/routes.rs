//! Canyon basin discovery, followed by unconstrained time refinement.
//!
//! cargo run --release -p canyon --bin routes -- [baseline|search|refine|control|polish|render|survey|segments|all] [COUNT]
//!
//! `baseline` builds a generic contact-free flight from probe_base.traj.jsonl and
//! improves it with sliding reaches and whole-course gate solves. `search` branches
//! held controls through x=40..130, checking every tick's L move, and keeps diverse
//! boundary crossings rather than only the fastest prefix. `refine` attaches these
//! prefixes to the baseline, tries different local timing regimes, and releases all
//! boundary restrictions for the same full-course optimizer. COUNT defaults to 12.
//! `survey` renders open-cut candidates; `segments` uses those cuts for pursuit/DDP
//! construction and overlapping joins, writing a separate runs/segments experiment.
//! `segment-polish` and `segment-render` repeat only those final steps.
//! `classes` generates an interactive obstacle-activity view of saved flights.
//! `full-survey` inspects completed records across the course; `fullmap COUNT`
//! constructs through open cuts from the fixed startbox entry, retaining COUNT
//! new prefixes per cut and globally optimizing up to 2*COUNT complete seeds.
//! `full-finish COUNT` tries each measured finish face for COUNT best new flights
//! and the previous best. `full-render` renders the full-course pool and cuts.
//! FULLMAP_OUTPUT selects a directory under runs/ (default fullmap).
//! `full-optimize COUNT` repeats refinement from the saved completed-seed pool.
//! `full-population COUNT` pools four starts and augments empirical segment exits,
//! retaining COUNT exits by local geometry and velocity coverage.
//! `full-population-render` renders local routes and empirical crossing clouds;
//! `full-population-refine COUNT` repeats global refinement of reconstructed routes.
//! `start-values COUNT` attaches observed/augmented crossing states to the verified
//! flight bank, then optimizes each fixed-start continuation over the full map.
//!
//! Artifacts in runs/routes/: generic plans (*.plan.json), port trajectories,
//! candidate classifications and measurements (summary.json). Search failures are
//! heuristic rejections, never proofs that an opening is impossible. The recorded
//! prefix through the timer stays fixed; no game or player actions are performed.

use etas::{
    course::Course,
    solve::{
        bounces::{SCALE, flight, fly, state_at},
        ddp::{self, Goal, Multipliers, Opts, Plan, Problem, U, X, control, lead_of},
        gate::{Gate, ValueTable},
        refly::track,
        stretch::resample,
        walls::Walls,
    },
    trajectory::{Header, InputRow, Trajectory},
    verify::{Plan as VerifyPlan, verify},
};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};
use sim::generic::Generic;
use std::{
    collections::{HashMap, HashSet},
    path::Path,
    sync::Arc,
    time::Instant,
};
use world::{Aabb, World};

#[path = "routes/classes.rs"]
mod classes;
#[path = "routes/cutview.rs"]
mod cutview;
#[path = "routes/fullmap.rs"]
mod fullmap;
#[path = "routes/segments.rs"]
mod segments;
#[path = "routes/values.rs"]
mod values;

const MARGIN: f64 = 0.03;
const KEEP: f64 = 0.015;
const BOUNDARIES: [f64; 4] = [75., 94., 110., 125.];

#[derive(Clone, Serialize, Deserialize)]
struct Saved {
    name: String,
    start_tick: usize,
    u: Vec<U>,
    x: Vec<X>,
    signature: Vec<[i32; 2]>,
}
impl Saved {
    fn plan(&self) -> Plan {
        Plan {
            u: self.u.clone(),
            x: self.x.clone(),
        }
    }
    fn write(&self, dir: &Path) -> Result<(), String> {
        write_json(&dir.join(format!("{}.plan.json", self.name)), self)
    }
}
fn write_json(p: &Path, v: &impl Serialize) -> Result<(), String> {
    std::fs::write(p, serde_json::to_vec(v).map_err(|e| e.to_string())?).map_err(|e| e.to_string())
}
fn read_saved(p: &Path) -> Result<Saved, String> {
    let saved: Saved = serde_json::from_slice(&std::fs::read(p).map_err(|e| e.to_string())?)
        .map_err(|e| e.to_string())?;
    if saved.u.is_empty()
        || saved.x.len() != saved.u.len() + 1
        || saved
            .x
            .iter()
            .flatten()
            .chain(saved.u.iter().flatten())
            .any(|x| !x.is_finite())
    {
        return Err(format!("{}: malformed generic plan", p.display()));
    }
    Ok(saved)
}
fn opts() -> Opts {
    Opts {
        margin: MARGIN,
        tol: 1e-5,
        iters: 80,
        ..Opts::default()
    }
}
fn covered(w: &Walls, x: &[X]) -> bool {
    x.iter()
        .all(|s| s.iter().all(|v| v.is_finite()) && w.covers([s[0], s[1], s[2]]))
}
fn feasible(pb: &Problem, p: &Plan) -> bool {
    covered(pb.walls, &p.x)
        && Problem {
            opts: Opts {
                margin: KEEP,
                ..pb.opts.clone()
            },
            ..pb.clone()
        }
        .feasible(p)
}
fn roll(pb: &Problem, u: &[U]) -> Plan {
    let mut u = u.to_vec();
    let x = pb.refit(&mut Multipliers::new(100., u.len()), &mut u);
    Plan { u, x }
}
fn reach(w: &Walls, x0: X, target: X, u: &[U], extra: usize, shorten: usize) -> Option<Plan> {
    let pb = Problem {
        kernel: Generic::default(),
        walls: w,
        x0,
        goal: Goal::Reach {
            target,
            scale: SCALE,
        },
        opts: opts(),
    };
    let mut best = None;
    for n in u.len()..=u.len() + extra {
        let s = pb.solve(&resample(u, n));
        if std::env::var_os("ROUTES_DEBUG").is_some() && extra > 0 {
            eprintln!(
                "reach n={n} error={:.6} clearance={:.5} covered={}",
                pb.value(&s.plan.x),
                pb.worst(&s.plan.x, &s.plan.u),
                covered(w, &s.plan.x)
            );
        }
        if feasible(&pb, &s.plan) {
            best = Some(s.plan);
            break;
        }
    }
    let mut best = best?;
    let mut misses = 0;
    for n in (u.len().saturating_sub(shorten).max(3)..best.u.len()).rev() {
        let s = pb.solve(&resample(&best.u, n));
        if feasible(&pb, &s.plan) {
            best = s.plan;
            misses = 0;
        } else {
            misses += 1;
        }
        if misses >= 2 {
            break;
        }
    }
    Some(best)
}
fn gate<'a>(w: &'a Walls, x0: X) -> Problem<'a> {
    Problem {
        kernel: Generic::default(),
        walls: w,
        x0,
        goal: Goal::Gate {
            normal: [1., 0., 0.],
            at: 495.,
            cap: 600,
            lo: [f64::NEG_INFINITY, -7.8, 34.4],
            hi: [501., 4.5, 54.6],
        },
        opts: opts(),
    }
}
fn improve(pb: &Problem, p: &Plan, rounds: usize) -> Plan {
    let mut best = p.clone();
    for round in 0..rounds {
        let before = pb.value(&best.x);
        for width in [30, 60, 120, 240] {
            let n = best.u.len();
            let mut cuts = vec![0];
            let mut t = width + (round % 2) * width / 2;
            while t + width / 2 < n {
                cuts.push(t);
                t += width;
            }
            cuts.push(n);
            let pieces: Vec<Vec<U>> = cuts
                .par_windows(2)
                .map(|c| {
                    let u = &best.u[c[0]..c[1]];
                    if c[1] == n {
                        let sub = Problem {
                            x0: best.x[c[0]],
                            ..pb.clone()
                        };
                        let s = sub.solve(u);
                        if feasible(&sub, &s.plan) {
                            s.plan.u
                        } else {
                            u.to_vec()
                        }
                    } else {
                        reach(pb.walls, best.x[c[0]], best.x[c[1]], u, 0, width / 4)
                            .map_or(u.to_vec(), |p| p.u)
                    }
                })
                .collect();
            let new = roll(pb, &pieces.concat());
            if feasible(pb, &new) && pb.value(&new.x) < pb.value(&best.x) {
                best = new;
            }
        }
        let s = pb.solve(&best.u);
        if feasible(pb, &s.plan) && pb.value(&s.plan.x) < pb.value(&best.x) {
            best = s.plan;
        }
        println!(
            "round {round}: {before:.4} -> {:.4}, clearance {:.4}",
            pb.value(&best.x),
            pb.worst(&best.x, &best.u)
        );
        if before - pb.value(&best.x) < 0.03 {
            break;
        }
    }
    best
}
fn baseline(
    rec: &Trajectory,
    w: &Walls,
    course: &Course,
    world: &World,
    dir: &Path,
) -> Result<Saved, String> {
    let r = verify(course, world, VerifyPlan::Trajectory(rec));
    let a = r.timer_tick().ok_or("recording has no timer")? - 1;
    let end = rec
        .rows
        .iter()
        .position(|r| r.state.position[0] > 440.)
        .ok_or("no x440")?
        + 1;
    let mut u = Vec::new();
    let mut at = a;
    while at < end {
        let to = (at + 35).min(end);
        let seed: Vec<U> = (at..to)
            .map(|i| {
                control(
                    lead_of(&flight(state_at(rec, i)), rec.rows[i].input.yaw),
                    rec.rows[i].input.pitch,
                )
            })
            .collect();
        let p = reach(
            w,
            flight(state_at(rec, at)),
            flight(state_at(rec, to)),
            &seed,
            5,
            0,
        )
        .ok_or(format!("baseline reach {at}..{to} failed"))?;
        u.extend(p.u);
        at = to;
        println!("baseline rebuilt through tick {to}");
    }
    let pb = gate(w, flight(state_at(rec, a)));
    let x = pb.rollout(&u);
    let tail = Problem {
        x0: *x.last().unwrap(),
        ..pb.clone()
    };
    let seed = vec![control(lead_of(&tail.x0, -90.), 0.); 25];
    let s = tail.solve(&seed);
    if feasible(&tail, &s.plan) {
        u.extend(s.plan.u);
    } else {
        // A recording that lands just before the finish may need its final
        // descent changed well before x=440. Reopen preceding reaches rather
        // than treating their exact exit state as fixed.
        let mut joined = None;
        for back in [35usize, 70, 105] {
            let from = u.len().saturating_sub(back);
            let tail = Problem {
                x0: x[from],
                ..pb.clone()
            };
            let mut initial = u[from..].to_vec();
            initial.extend(&seed);
            for pitch in [0., -15., 20.] {
                let mut initial = initial.clone();
                for uk in initial.iter_mut().rev().take(25) {
                    uk[1] = control(0., pitch)[1];
                }
                let solved = tail.solve(&initial).plan;
                if feasible(&tail, &solved) {
                    joined = Some((from, solved.u));
                    break;
                }
            }
            if joined.is_some() {
                break;
            }
        }
        let (from, tail) = joined.ok_or_else(|| {
            format!(
                "baseline tail: value {:.3}, clearance {:.3}",
                tail.value(&s.plan.x),
                tail.worst(&s.plan.x, &s.plan.u)
            )
        })?;
        u.truncate(from);
        u.extend(tail);
    }
    let p = roll(&pb, &u);
    if !feasible(&pb, &p) {
        return Err(format!(
            "baseline assembled clearance {}",
            pb.worst(&p.x, &p.u)
        ));
    }
    let raw = Saved {
        name: "rebuilt".into(),
        start_tick: a,
        u: p.u.clone(),
        x: p.x.clone(),
        signature: vec![],
    };
    raw.write(dir)?;
    let p = improve(&pb, &p, 3);
    let saved = Saved {
        name: "baseline".into(),
        start_tick: a,
        u: p.u,
        x: p.x,
        signature: vec![],
    };
    saved.write(dir)?;
    Ok(saved)
}

#[derive(Clone)]
struct Beam {
    x: X,
    u: Vec<U>,
    signature: Vec<[i32; 2]>,
    score: f64,
}
fn search_step(w: &Walls, kernel: &Generic, prev: &X, u: U) -> Option<X> {
    let (x, legs) = ddp::step(kernel, prev, u);
    (covered(w, &[x]) && x[3] >= 1. && legs.windows(2).all(|l| w.clearance(l[0], l[1]).0 >= 0.06))
        .then_some(x)
}
fn reference(base: &Saved, x: f64) -> X {
    let i = base
        .x
        .partition_point(|s| s[0] < x)
        .clamp(1, base.x.len() - 1);
    let a = base.x[i - 1];
    let b = base.x[i];
    let f = ((x - a[0]) / (b[0] - a[0])).clamp(0., 1.);
    std::array::from_fn(|j| a[j] + f * (b[j] - a[j]))
}
fn signature(x: &[X]) -> Vec<[i32; 2]> {
    BOUNDARIES
        .iter()
        .filter_map(|&b| {
            let k = (1..x.len()).find(|&k| x[k - 1][0] <= b && x[k][0] > b)?;
            let p = crossing(&x[k - 1], &x[k], b);
            Some([(p[1] / 4.).floor() as i32, (p[2] / 4.).floor() as i32])
        })
        .collect()
}
fn crossing(prev: &X, next: &X, at: f64) -> [f64; 3] {
    [
        at,
        next[1],
        if next[3].abs() >= next[5].abs() {
            prev[2]
        } else {
            next[2]
        },
    ]
}
fn crossing_at(s: &Saved, at: f64) -> Option<[f64; 3]> {
    let k = (1..s.x.len()).find(|&k| s.x[k - 1][0] <= at && s.x[k][0] > at)?;
    Some(crossing(&s.x[k - 1], &s.x[k], at))
}
fn score(base: &Saved, x: &X, ticks: usize) -> f64 {
    // A cheap boundary potential: extrapolate toward the reference at x=180,
    // pricing transverse position/velocity mismatch, without demanding a join.
    let r = reference(base, x[0]);
    let remaining = (180. - x[0]).max(0.);
    ticks as f64
        + remaining / x[3].max(1.)
        + 0.025 * (x[1] - r[1]).powi(2)
        + 0.04 * (x[2] - r[2]).powi(2)
        + 1.5 * (x[4] - r[4]).powi(2)
        + 2. * (x[5] - r[5]).powi(2)
}

/// A loose join: match positions at a few downstream stations, allowing velocity
/// to carry through naturally. An exact velocity join can reject a useful basin
/// merely because the reference state spends a different height/speed budget.
fn continuation(base: &Saved, w: &Walls, start: X, timing: usize) -> Option<Vec<U>> {
    let mut x = start;
    let mut u = Vec::new();
    for station in [190., 270., 350., 430.] {
        if station <= x[0] {
            continue;
        }
        let from = base
            .x
            .partition_point(|s| s[0] < x[0])
            .min(base.u.len() - 1);
        let to = base.x.partition_point(|s| s[0] < station).min(base.u.len());
        let target = base.x[to];
        let pb = Problem {
            kernel: Generic::default(),
            walls: w,
            x0: x,
            goal: Goal::Reach {
                target,
                scale: [1., 1., 1., 1e8, 1e8, 1e8],
            },
            opts: opts(),
        };
        let guess = ((target[0] - x[0]) / x[3].max(1.)).ceil() as usize + timing;
        let mut got = None;
        for n in guess.saturating_sub(2).max(4)..=guess + 12 {
            let s = pb.solve(&resample(&base.u[from..to], n));
            if std::env::var_os("ROUTES_DEBUG").is_some() {
                eprintln!(
                    "continuation x={station} n={n}: error {:.5}, clearance {:.4}",
                    pb.value(&s.plan.x),
                    pb.worst(&s.plan.x, &s.plan.u)
                );
            }
            if feasible(&pb, &s.plan) {
                got = Some(s.plan);
                break;
            }
        }
        let p = got?;
        x = *p.x.last().unwrap();
        u.extend(p.u);
    }
    let from = base
        .x
        .partition_point(|s| s[0] < x[0])
        .min(base.u.len() - 1);
    let pb = gate(w, x);
    let mut tails = vec![base.u[from..].to_vec()];
    for pitch in [0., -10., -25., 15.] {
        tails.push(vec![control(lead_of(&x, -90.), pitch); 30]);
    }
    for seed in tails {
        let tail = pb.solve(&seed);
        if std::env::var_os("ROUTES_DEBUG").is_some() {
            eprintln!(
                "final tail x={x:?}: value {:.4}, clearance {:.4}, covered {}",
                pb.value(&tail.plan.x),
                pb.worst(&tail.plan.x, &tail.plan.u),
                covered(w, &tail.plan.x)
            );
        }
        if feasible(&pb, &tail.plan) {
            u.extend(tail.plan.u);
            return Some(u);
        }
    }
    None
}

/// Optimize inside a sequence of broad patches, then release these artificial
/// masks for the full solve. Different horizons expose local timing regimes. The
/// coarse terminal value prices exit velocity as well as time to the last patch.
fn local_regime(base: &Saved, s: &Saved, w: &Walls, timing: usize) -> Option<Plan> {
    let mut masks = Vec::new();
    for (&at, cell) in BOUNDARIES.iter().zip(&s.signature) {
        let lo = [cell[0] as f64 * 4. - 1., cell[1] as f64 * 4. - 1.];
        let hi = [lo[0] + 6., lo[1] + 6.];
        masks.extend([
            Aabb {
                min: [at - 0.01, -1000., -1000.],
                max: [at + 0.01, lo[0], 1000.],
            },
            Aabb {
                min: [at - 0.01, hi[0], -1000.],
                max: [at + 0.01, 1000., 1000.],
            },
            Aabb {
                min: [at - 0.01, -1000., -1000.],
                max: [at + 0.01, 1000., lo[1]],
            },
            Aabb {
                min: [at - 0.01, -1000., hi[1]],
                max: [at + 0.01, 1000., 1000.],
            },
        ]);
    }
    let w = w.with_boxes(&masks);
    let end = s.x.last()?;
    let nodes = [
        vec![end[1] - 2., end[1] + 2.],
        vec![end[2] - 2., end[2] + 2.],
        vec![2., 3.2],
        vec![-1.2, 0.2],
        vec![-1.2, 0.4],
        vec![0.],
    ];
    let gate = Gate {
        axis: 0,
        sign: 1.,
        at: 130.,
        lo: [end[1] - 2., end[2] - 2.],
        hi: [end[1] + 2., end[2] + 2.],
    };
    let values = ValueTable::cells(&nodes)
        .iter()
        .map(|cell| {
            let coords = std::array::from_fn(|i| nodes[i][cell[i]]);
            score(base, &gate.state(&coords), 0)
        })
        .collect();
    let table = ValueTable {
        gate,
        nodes,
        values,
    };
    let pb = Problem {
        kernel: Generic::default(),
        walls: &w,
        x0: s.x[0],
        goal: Goal::Table {
            table: Arc::new(table),
            cap: 100,
            time_weight: 1.,
        },
        opts: opts(),
    };
    let solved = pb.solve(&resample(&s.u, s.u.len() + timing));
    feasible(&pb, &solved.plan).then_some(solved.plan)
}
fn search(base: &Saved, world: &World, dir: &Path, width: usize) -> Result<(), String> {
    let a = base
        .x
        .iter()
        .position(|x| x[0] >= 40.)
        .ok_or("no search entry")?;
    let x0 = base.x[a];
    let w = Walls::region(world, [30, 30, 30], [150, 100, 100], 1.);
    let kernel = Generic::default();
    let mut beams = vec![Beam {
        x: x0,
        u: vec![],
        signature: vec![],
        score: 0.,
    }];
    let mut done = Vec::new();
    let mut tested = 0usize;
    let mut rejected = 0usize;
    for depth in 0..35 {
        let expanded: Vec<(Vec<Beam>, usize, usize)> = beams
            .par_iter()
            .map(|b| {
                let mut out = Vec::new();
                let mut tests = 0;
                let mut rejects = 0;
                for lead in [-35., -20., -10., 0., 10., 20., 35.] {
                    for pitch in [-15., 0., 15., 30., 50., 70.] {
                        tests += 1;
                        let mut n = b.clone();
                        let u = control(lead, pitch);
                        let mut valid = true;
                        for _ in 0..2 {
                            let prev = n.x;
                            let Some(x) = search_step(&w, &kernel, &prev, u) else {
                                valid = false;
                                break;
                            };
                            let k = n.signature.len();
                            if k < BOUNDARIES.len()
                                && prev[0] <= BOUNDARIES[k]
                                && x[0] > BOUNDARIES[k]
                            {
                                let p = crossing(&prev, &x, BOUNDARIES[k]);
                                n.signature
                                    .push([(p[1] / 4.).floor() as i32, (p[2] / 4.).floor() as i32]);
                            }
                            n.x = x;
                            n.u.push(u);
                            if x[0] >= 130. {
                                break;
                            }
                        }
                        if valid {
                            n.score = score(base, &n.x, n.u.len());
                            out.push(n);
                        } else {
                            rejects += 1;
                        }
                    }
                }
                (out, tests, rejects)
            })
            .collect();
        let mut next = Vec::new();
        for (out, t, r) in expanded {
            tested += t;
            rejected += r;
            for n in out {
                if n.x[0] >= 130. {
                    done.push(n);
                } else {
                    next.push(n);
                }
            }
        }
        next.sort_by(|a, b| a.score.total_cmp(&b.score));
        // State bins preserve velocity alternatives. Signature quotas prevent a
        // promising prefix from consuming the beam before other openings mature.
        let mut seen = HashSet::new();
        let mut per_route = HashMap::new();
        beams = next
            .into_iter()
            .filter(|b| {
                let bin = [
                    (b.x[0] / 2.).floor() as i32,
                    (b.x[1] / 1.).floor() as i32,
                    (b.x[2] / 1.).floor() as i32,
                    (b.x[3] / 0.15).floor() as i32,
                    (b.x[4] / 0.15).floor() as i32,
                    (b.x[5] / 0.15).floor() as i32,
                ];
                if !seen.insert((b.signature.clone(), bin)) {
                    return false;
                }
                let mut key = b.signature.clone();
                if key.is_empty() {
                    let dt = (BOUNDARIES[0] - b.x[0]) / b.x[3];
                    key.push([
                        ((b.x[1] + dt * b.x[4]) / 4.).floor() as i32,
                        ((b.x[2] + dt * b.x[5]) / 4.).floor() as i32,
                    ]);
                }
                let count = per_route.entry(key).or_insert(0usize);
                *count += 1;
                *count <= 24
            })
            .take(width)
            .collect();
        println!(
            "beam {depth}: {} live, {} completed, {tested} primitives ({rejected} collision/coverage/speed rejects)",
            beams.len(),
            done.len()
        );
        if beams.is_empty() {
            break;
        }
    }
    done.sort_by(|a, b| a.score.total_cmp(&b.score));
    let mut count = HashMap::new();
    let selected: Vec<_> = done
        .into_iter()
        .filter(|b| {
            let n = count.entry(b.signature.clone()).or_insert(0);
            *n += 1;
            *n <= 1
        })
        .take(160)
        .collect();
    let mut saved = Vec::new();
    for (i, b) in selected.into_iter().enumerate() {
        let pb = Problem {
            kernel,
            walls: &w,
            x0,
            goal: Goal::Plane {
                normal: [1., 0., 0.],
                at: 130.,
                cap: 100,
            },
            opts: opts(),
        };
        let p = Plan {
            x: pb.rollout(&b.u),
            u: b.u,
        };
        let s = Saved {
            name: format!("beam_{i:03}"),
            start_tick: a,
            u: p.u,
            x: p.x,
            signature: b.signature,
        };
        s.write(dir)?;
        saved.push(serde_json::json!({"name":s.name,"signature":s.signature,"score":b.score,"ticks":s.u.len()}));
    }
    write_json(
        &dir.join("search.json"),
        &serde_json::json!({"entry_index":a,"boundaries":BOUNDARIES,"crossing_model":"axis_order","tested":tested,"rejected":rejected,"candidates":saved}),
    )?;
    println!("saved {} beam candidates", saved.len());
    Ok(())
}

fn export(
    saved: &Saved,
    rec: &Trajectory,
    course: &Course,
    world: &World,
    w: &Walls,
    dir: &Path,
) -> Result<serde_json::Value, String> {
    export_goal(saved, rec, course, world, w, dir, gate(w, saved.x[0]).goal)
}
fn export_goal(
    saved: &Saved,
    rec: &Trajectory,
    course: &Course,
    world: &World,
    w: &Walls,
    dir: &Path,
    goal: Goal,
) -> Result<serde_json::Value, String> {
    let pb = Problem {
        goal,
        ..gate(w, saved.x[0])
    };
    let p = saved.plan();
    let tracker = Problem {
        opts: Opts {
            margin: 0.004,
            ..pb.opts.clone()
        },
        ..pb.clone()
    };
    let mut tracking_window = 12;
    let mut rep = track(
        world,
        &tracker,
        &p,
        state_at(rec, saved.start_tick).y_rot,
        12,
        SCALE,
    );
    for window in [6, 3] {
        if rep.clean() {
            break;
        }
        let attempt = track(
            world,
            &tracker,
            &p,
            state_at(rec, saved.start_tick).y_rot,
            window,
            SCALE,
        );
        if attempt.clean() || attempt.inputs.len() > rep.inputs.len() {
            rep = attempt;
            tracking_window = window;
        }
    }
    let mut inputs: Vec<InputRow> = rec.rows[..saved.start_tick]
        .iter()
        .map(|r| r.input.clone())
        .collect();
    inputs.extend(rep.inputs.iter().map(|i| InputRow {
        yaw: i.yaw as f64,
        pitch: i.pitch as f64,
        keys: "-".into(),
    }));
    if let Some(i) = inputs.last().cloned() {
        inputs.extend(std::iter::repeat_n(i, 5));
    }
    let mut h = Header::new(Some(course), "canyon_routes", &saved.name);
    h.tas_header = rec.header.tas_header.clone();
    let arrivals: Vec<_> = rec
        .arrivals
        .iter()
        .filter(|a| a.tick <= saved.start_tick)
        .copied()
        .collect();
    let (traj, stopped) = fly(&rec.initial, &inputs, &arrivals, world, h);
    traj.write(&dir.join(format!("{}.traj.jsonl", saved.name)))?;
    let r = verify(course, world, VerifyPlan::Trajectory(&traj));
    let mut active = std::collections::BTreeSet::new();
    for k in 0..p.u.len() {
        if !(40. ..=140.).contains(&p.x[k][0]) {
            continue;
        }
        let (_, legs) = ddp::step(&Generic::default(), &p.x[k], p.u[k]);
        for leg in legs.windows(2) {
            let (c, id) = w.clearance(leg[0], leg[1]);
            if c < 0.12
                && let Some(id) = id
            {
                let b = w.obstacle(id);
                active.insert(b.min.map(|v| (v * 16.).round() as i32));
            }
        }
    }
    Ok(
        serde_json::json!({"name":saved.name,"generic_ticks":pb.value(&p.x),"clearance":pb.worst(&p.x,&p.u),
        "signature":signature(&p.x),"active_obstacles_sixteenths":active,"tracking_window":tracking_window,"tracked_contacts":rep.contacts,"tracked_event":format!("{:?}",rep.event),
        "port_stopped":format!("{stopped:?}"),"verified":r.ok(),"timer_tick":r.timer_tick(),"finish_tick":r.finish_tick(),
        "timed_ticks":r.timer_tick().zip(r.finish_tick()).map(|(a,b)|b-a),"failures":r.failures}),
    )
}
fn refine(
    base: &Saved,
    rec: &Trajectory,
    w: &Walls,
    course: &Course,
    world: &World,
    dir: &Path,
    count: usize,
) -> Result<(), String> {
    let info: serde_json::Value =
        serde_json::from_slice(&std::fs::read(dir.join("search.json")).map_err(|e| e.to_string())?)
            .map_err(|e| e.to_string())?;
    let names = info["candidates"].as_array().ok_or("missing candidates")?;
    if info["boundaries"] != serde_json::json!(BOUNDARIES) {
        return Err("search boundaries changed; rerun search".into());
    }
    let a = info["entry_index"].as_u64().ok_or("no entry")? as usize;
    let mut seeds = Vec::new();
    let mut routes = HashSet::new();
    for n in names {
        let s = read_saved(&dir.join(format!("{}.plan.json", n["name"].as_str().unwrap())))?;
        if routes.insert(s.signature.clone()) {
            seeds.push(s);
        }
        if seeds.len() >= count {
            break;
        }
    }
    let rows: Vec<_> = seeds.par_iter().enumerate().map(|(i, s)| {
        let start = Instant::now();
        let mut records = Vec::new();
        let local_w = Walls::region(world, [30,30,30], [150,100,100], 1.);
        for timing in [0usize, 3] {
            let local = local_regime(base, s, &local_w, timing);
            let local_status = if local.is_some() { "refined" } else { "raw_fallback" };
            let local = local.unwrap_or_else(|| s.plan());
            let Some(tail) = continuation(base, w, *local.x.last().unwrap(), 0) else {
                records.push(serde_json::json!({"beam":s.name,"timing":timing,"local_status":local_status,"status":"continuation_failed"}));
                continue;
            };
            let mut u = base.u[..a].to_vec();
            u.extend(&local.u);
            u.extend(tail);
            let pb = gate(w, base.x[0]);
            let p = roll(&pb, &u);
            if !feasible(&pb, &p) {
                records.push(serde_json::json!({"beam":s.name,"timing":timing,"status":"assembly_failed","clearance":pb.worst(&p.x,&p.u)}));
                continue;
            }
            let seed = Saved {
                name:format!("seed_{i:02}_{timing}"), start_tick:base.start_tick,
                u:p.u.clone(), x:p.x.clone(), signature:s.signature.clone()
            };
            if let Err(e) = seed.write(dir) {
                records.push(serde_json::json!({"beam":s.name,"error":e}));
                continue;
            }
            let p = improve(&pb, &p, 3);
            let out = Saved {
                name:format!("route_{i:02}_{timing}"), start_tick:base.start_tick,
                u:p.u, x:p.x, signature:s.signature.clone()
            };
            let result = out.write(dir).and_then(|_| export(&out,rec,course,world,w,dir));
            match result {
                Ok(mut r) => {
                    r["beam"] = serde_json::json!(s.name);
                    r["timing"] = serde_json::json!(timing);
                    r["local_status"] = serde_json::json!(local_status);
                    r["seed_signature"] = serde_json::json!(s.signature);
                    r["seed_ticks"] = serde_json::json!(pb.value(&seed.x));
                    r["seconds"] = serde_json::json!(start.elapsed().as_secs_f64());
                    records.push(r);
                }
                Err(e) => records.push(serde_json::json!({"beam":s.name,"error":e})),
            }
            if let Err(e) = write_json(&dir.join(format!("result_{i:02}_{timing}.json")),records.last().unwrap()) {
                records.push(serde_json::json!({"beam":s.name,"error":e}));
            }
        }
        println!("refined {} in {:.1}s: {}",s.name,start.elapsed().as_secs_f64(),serde_json::to_string(&records).unwrap());
        records
    }).collect();
    write_json(&dir.join("summary.json"), &rows.concat())
}
fn run() -> Result<(), String> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if args.iter().any(|a| a == "--help" || a == "-h") {
        for line in include_str!("routes.rs")
            .lines()
            .take_while(|l| l.starts_with("//!"))
        {
            println!("{}", line.trim_start_matches("//!").trim_start());
        }
        return Ok(());
    }
    if args.len() > 2 {
        return Err("too many arguments; see --help".into());
    }
    let mode = args.first().map_or("all", |s| s.as_str());
    if ![
        "all",
        "baseline",
        "search",
        "refine",
        "control",
        "polish",
        "render",
        "survey",
        "segments",
        "segment-render",
        "classes",
        "segment-polish",
        "full-survey",
        "fullmap",
        "full-render",
        "full-finish",
        "full-optimize",
        "full-bank",
        "full-start-check",
        "full-cuts",
        "full-population",
        "full-population-refine",
        "full-population-density",
        "full-population-render",
        "start-values",
    ]
    .contains(&mode)
    {
        return Err(
            "usage: routes [baseline|search|refine|control|polish|render|survey|segments|all] [COUNT]".into(),
        );
    }
    let count = args
        .get(1)
        .map_or(Ok(12), |s| s.parse::<usize>())
        .map_err(|e| e.to_string())?;
    if count == 0 {
        return Err("COUNT must be positive".into());
    }
    let root = Path::new(env!("CARGO_MANIFEST_DIR"));
    let dir = root.join("runs/routes");
    std::fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
    let (course, world) = Course::load(&root.join("course.json"))?;
    if mode == "start-values" {
        return values::run(&course, &world, &root.join("runs"), count);
    }
    let rec = Trajectory::read(&root.join("runs/probe_base.traj.jsonl"))?;
    let pts: Vec<_> = rec
        .rows
        .iter()
        .filter(|r| r.t > 35)
        .map(|r| r.state.position)
        .collect();
    println!("building full-course walls");
    let w = Walls::around(&world, &pts, 16., 1.);
    let base = if mode == "baseline" || mode == "all" {
        let b = baseline(&rec, &w, &course, &world, &dir)?;
        let r = export(&b, &rec, &course, &world, &w, &dir)?;
        write_json(&dir.join("baseline-result.json"), &r)?;
        println!("baseline: {r}");
        b
    } else {
        read_saved(&dir.join("baseline.plan.json"))?
    };
    if mode.starts_with("full") {
        return fullmap::run(
            mode,
            &base,
            &rec,
            &w,
            &course,
            &world,
            &root.join("runs"),
            count,
        );
    }
    if mode == "classes" {
        return classes::run(&base, &world, &root.join("runs"));
    }
    if mode == "segment-polish" {
        return segments::polish(
            &base,
            &rec,
            &w,
            &course,
            &world,
            &root.join("runs/segments"),
        );
    }
    if mode == "segment-render" {
        return segments::render(&base, &world, &root.join("runs/segments"));
    }
    if mode == "survey" {
        return segments::survey(&base, &world, &root.join("runs/segments"));
    }
    if mode == "segments" {
        return segments::run(&base, &rec, &w, &course, &world, &dir, count);
    }
    if mode == "search" || mode == "all" {
        search(&base, &world, &dir, 1200)?;
    }
    if mode == "refine" || mode == "all" {
        refine(&base, &rec, &w, &course, &world, &dir, count)?;
    }
    if mode == "control" || mode == "all" {
        let pb = gate(&w, base.x[0]);
        let p = improve(&pb, &base.plan(), 3);
        let s = Saved {
            name: "control".into(),
            start_tick: base.start_tick,
            u: p.u,
            x: p.x,
            signature: vec![],
        };
        s.write(&dir)?;
        let r = export(&s, &rec, &course, &world, &w, &dir)?;
        write_json(&dir.join("control-result.json"), &r)?;
        println!("control: {r}");
    }
    if mode == "polish" || mode == "all" {
        let rows: Vec<serde_json::Value> = serde_json::from_slice(
            &std::fs::read(dir.join("summary.json")).map_err(|e| e.to_string())?,
        )
        .map_err(|e| e.to_string())?;
        let best = rows
            .iter()
            .filter(|r| r["verified"] == true)
            .min_by(|a, b| {
                a["generic_ticks"]
                    .as_f64()
                    .unwrap()
                    .total_cmp(&b["generic_ticks"].as_f64().unwrap())
            })
            .ok_or("no verified routes")?;
        for (source, name) in [
            (best["name"].as_str().unwrap(), "best"),
            ("control", "control_polished"),
        ] {
            let source = read_saved(&dir.join(format!("{source}.plan.json")))?;
            let pb = gate(&w, source.x[0]);
            let p = improve(&pb, &source.plan(), 3);
            let s = Saved {
                name: name.into(),
                start_tick: source.start_tick,
                u: p.u,
                x: p.x,
                signature: source.signature,
            };
            s.write(&dir)?;
            let mut r = export(&s, &rec, &course, &world, &w, &dir)?;
            r["source"] = serde_json::json!(source.name);
            write_json(&dir.join(format!("{name}-result.json")), &r)?;
            println!("{name}: {r}");
        }
    }
    if mode == "render" || mode == "all" {
        render(&base, &world, &dir)?;
    }
    Ok(())
}
fn main() {
    if let Err(e) = run() {
        eprintln!("routes: {e}");
        std::process::exit(1);
    }
}

fn render(base: &Saved, world: &World, dir: &Path) -> Result<(), String> {
    use view::{Camera, Color, Image, Marker, Scene, Stroke, TextStyle, WorldStyle};
    let scene = Scene::new(world)?;
    let manifest: serde_json::Value =
        serde_json::from_slice(&std::fs::read(dir.join("search.json")).map_err(|e| e.to_string())?)
            .map_err(|e| e.to_string())?;
    let beams: Vec<Saved> = manifest["candidates"]
        .as_array()
        .ok_or("no candidates")?
        .iter()
        .map(|c| read_saved(&dir.join(format!("{}.plan.json", c["name"].as_str().unwrap()))))
        .collect::<Result<_, _>>()?;
    let mut panels = Vec::new();
    let best = read_saved(&dir.join("best.plan.json")).ok();
    for at in BOUNDARIES {
        let pts = [[at, 38., 43.], [at, 80., 85.]];
        let cam = Camera::side(&pts, -90.).margin(24.);
        let mut f = scene.frame(&cam, 800, 650);
        f.style(
            WorldStyle::new()
                .collision()
                .slice(0, at - 0.5, at + 0.5)
                .inside([30., 38., 43.], [150., 80., 85.]),
        );
        for s in &beams {
            let r = crossing_at(s, at).ok_or("beam does not cross a boundary")?;
            f.point(
                [at - 1., r[1], r[2]],
                Marker::circle(Color::hex(0xEBA44B), 4.).occluded(1.),
            );
        }
        let r = crossing_at(base, at).ok_or("baseline does not cross a boundary")?;
        f.point(
            [at - 1.2, r[1], r[2]],
            Marker::circle(Color::hex(0x22DFFF), 10.).occluded(1.),
        );
        if let Some(best) = &best {
            let r = crossing_at(best, at).ok_or("best does not cross a boundary")?;
            f.point(
                [at - 1.4, r[1], r[2]],
                Marker::circle(Color::hex(0xFF48CD), 10.).occluded(1.),
            );
        }
        f.text(
            [18., 18.],
            format!("x = {at}: seeds / baseline / best"),
            TextStyle::default(),
        );
        view::tools::rulers(&mut f);
        panels.push(f.finish());
    }
    Image::grid(&panels, 2).save(dir.join("crossings.png"))?;
    let pts = [[40., 69., 73.], [140., 45., 50.]];
    let cam = Camera::fit(&pts).from(-65., 35.).ortho().margin(45.);
    let mut f = scene.frame(&cam, 1400, 900);
    f.style(
        WorldStyle::new()
            .inside([30., 35., 35.], [150., 85., 95.])
            .desaturate(0.3),
    );
    for (i, s) in beams.iter().enumerate().step_by(5) {
        let pts: Vec<_> = s.x.iter().map(|x| [x[0], x[1], x[2]]).collect();
        f.polyline(
            &pts,
            Stroke::new(view::color::series(i % 6), 1.).occluded(0.5),
        );
    }
    let pts: Vec<_> = base
        .x
        .iter()
        .filter(|x| (40. ..=140.).contains(&x[0]))
        .map(|x| [x[0], x[1], x[2]])
        .collect();
    f.polyline(&pts, Stroke::new(Color::hex(0x22DFFF), 3.));
    if let Some(best) = &best {
        let pts: Vec<_> = best
            .x
            .iter()
            .filter(|x| (40. ..=140.).contains(&x[0]))
            .map(|x| [x[0], x[1], x[2]])
            .collect();
        f.polyline(&pts, Stroke::new(Color::hex(0xFF48CD), 3.));
    }
    f.finish().save(dir.join("seeds.png"))?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use world::BlockPos;
    #[test]
    fn crossing_uses_the_axis_order_at_an_obstacle_edge() {
        let prev = [74., 64., 65., 2., -0.5, -1.];
        let next = [76., 63.5, 64., 2., -0.5, -1.];
        assert_eq!(crossing(&prev, &next, 75.), [75., 63.5, 65.]);
        let z_first = [76., 63.5, 62., 2., -0.5, -3.];
        assert_eq!(crossing(&prev, &z_first, 75.), [75., 63.5, 62.]);
    }
    #[test]
    fn search_checks_swept_move_not_only_endpoints() {
        let mut world = World::air(
            BlockPos { x: -6, y: 4, z: -6 },
            BlockPos { x: 9, y: 19, z: 9 },
        );
        world.set(BlockPos { x: 1, y: 10, z: 1 }, "minecraft:stone");
        let w = Walls::region(&world, [-5, 5, -5], [8, 18, 8], 1.);
        let x = [0., 10.1, 1.5, 3., 0., 0.];
        let k = Generic::default();
        let u = control(0., 0.);
        let (next, _) = ddp::step(&k, &x, u);
        assert!(w.clearance([x[0], x[1], x[2]], [x[0], x[1], x[2]]).0 > 0.);
        assert!(
            w.clearance([next[0], next[1], next[2]], [next[0], next[1], next[2]])
                .0
                > 0.
        );
        assert!(search_step(&w, &k, &x, u).is_none());
    }
    #[test]
    fn uncovered_flights_cannot_be_ranked_as_clear() {
        let world = World::air(
            BlockPos { x: -6, y: 4, z: -6 },
            BlockPos { x: 9, y: 19, z: 9 },
        );
        let w = Walls::region(&world, [-5, 5, -5], [8, 18, 8], 1.);
        assert!(!covered(&w, &[[100., 10., 1., 3., 0., 0.]]));
        assert!(!covered(&w, &[[0., 10., 1., f64::NAN, 0., 0.]]));
        assert!(
            search_step(
                &w,
                &Generic::default(),
                &[0., 10., 1., 3., 0., 0.],
                control(0., 0.)
            )
            .is_some()
        );
    }
}
