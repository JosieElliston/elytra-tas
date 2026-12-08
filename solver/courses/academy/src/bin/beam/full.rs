//! `beam full`: the beam from the door state to the finish in one search, as `run` does to `g2`; see the module doc
//! of `beam.rs` for the keys and results.
//!
//! The score chains fields through marks: the gates of `runs/routes/open.json` that the 527 crosses, hand waypoints
//! (`via`), and the finish. Each mark's field covers the 527's stretch before it, padded, and is seeded at the mark
//! with the distance on from there, so the distance is to the finish through every mark left. Ticks to go come
//! from that distance by the 527's own: at each distance, the ticks it had left, its height and its speed; a
//! flight's lead over the 527 is its energy against the 527's, as speeds at the height the 527 reaches `horizon`
//! ticks on, over the lesser of `horizon` and the ticks left.

use std::path::Path;
use std::time::Instant;

use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use etas::course::Course;
use etas::search::{Field, Grid, beam};
use etas::solve::bounces::{SCALE, fly, state_at};
use etas::solve::ddp::{Goal, Opts, Plan as DPlan, Problem, Rate, U, X, input_at, step};
use etas::solve::gate::Gate;
use etas::solve::refly::track;
use etas::solve::smooth::DELTA;
use etas::solve::walls::Walls;
use etas::trajectory::{InputRow, Trajectory};
use sim::generic::Generic;
use world::World;

use super::{CELL, LOOSE, MARGIN, apart, arg, beam_opts, path, reference};

/// How far past the 527's path each field reaches, blocks; and the walls (as `walls_for`).
const PAD: f64 = 14.0;
const GATES: &str = "runs/routes/open.json";
/// The flight joined at the door for the plan: the 527 as `slabland join` takes it.
const PREFIX: &str = "runs/relax/f527_0.3.traj.jsonl";
const TRACK_MARGIN: f64 = 0.004;
const TRACK_WINDOWS: [usize; 4] = [24, 12, 6, 3];

enum Mark {
    Gate(Gate),
    Point([f64; 3]),
}

/// A mark, the field to it from the stretch before it, and the distance on from it (0 where the field counts it).
struct Item {
    mark: Mark,
    field: Field,
    rest: f64,
}

fn crosses(g: &Gate, a: &X, b: &X) -> bool {
    g.sign * a[g.axis] <= g.at && g.sign * b[g.axis] > g.at && g.in_window(b)
}

/// The nearest a move `a` to `b` comes to `w`.
fn leg_distance(a: &X, b: &X, w: [f64; 3]) -> f64 {
    let ab: [f64; 3] = std::array::from_fn(|i| b[i] - a[i]);
    let l2 = ab.iter().map(|v| v * v).sum::<f64>().max(1e-12);
    let t = ((0..3).map(|i| (w[i] - a[i]) * ab[i]).sum::<f64>() / l2).clamp(0.0, 1.0);
    (0..3)
        .map(|i| (a[i] + t * ab[i] - w[i]).powi(2))
        .sum::<f64>()
        .sqrt()
}

fn finish_gate(course: &Course) -> Result<Gate, String> {
    let f = &course.region("finish")?.working;
    Ok(Gate {
        axis: 2,
        sign: 1.0,
        at: f.min[2].ok_or("finish has no z_min")?,
        lo: [
            f.min[0].unwrap_or(f64::NEG_INFINITY),
            f.min[1].unwrap_or(f64::NEG_INFINITY),
        ],
        hi: [
            f.max[0].unwrap_or(f64::INFINITY),
            f.max[1].unwrap_or(f64::INFINITY),
        ],
    })
}

fn route_gates(dir: &Path) -> Result<Vec<(String, Gate)>, String> {
    #[derive(Deserialize)]
    struct G {
        name: String,
        axis: usize,
        sign: f64,
        at: f64,
        lo: [f64; 2],
        hi: [f64; 2],
    }
    #[derive(Deserialize)]
    struct Set {
        gates: Vec<G>,
    }
    let s: Set = serde_json::from_str(
        &std::fs::read_to_string(dir.join(GATES)).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    Ok(s.gates
        .into_iter()
        .filter(|g| g.name != "exit")
        .map(|g| {
            (
                g.name,
                Gate {
                    axis: g.axis,
                    sign: g.sign,
                    at: g.at,
                    lo: g.lo,
                    hi: g.hi,
                },
            )
        })
        .collect())
}

fn gate_goal(g: &Gate, cap: usize) -> Goal {
    let f = g.free();
    let mut lo = [f64::NEG_INFINITY; 3];
    let mut hi = [f64::INFINITY; 3];
    for i in 0..2 {
        lo[f[i]] = g.lo[i];
        hi[f[i]] = g.hi[i];
    }
    Goal::Gate {
        normal: g.normal(),
        at: g.at,
        cap,
        lo,
        hi,
    }
}

/// The 527's ticks left, height and speed by its distance to go: rows `[d, ticks, y, speed]`, `d` rising.
struct Table(Vec<[f64; 4]>);

impl Table {
    /// The row with `ticks` left (rows' ticks rise with their distance); the finish's below 0.
    fn at_ticks(&self, ticks: f64) -> [f64; 4] {
        let r = &self.0;
        if ticks <= r[0][1] {
            return r[0];
        }
        if ticks >= r[r.len() - 1][1] {
            return r[r.len() - 1];
        }
        let k = r.partition_point(|row| row[1] <= ticks).max(1);
        let (a, b) = (r[k - 1], r[k]);
        let f = (ticks - a[1]) / (b[1] - a[1]).max(1e-9);
        std::array::from_fn(|i| a[i] + f * (b[i] - a[i]))
    }

    fn at(&self, d: f64) -> [f64; 4] {
        let r = &self.0;
        let last = r[r.len() - 1];
        if d >= last[0] {
            // beyond the 527's start: the rest at its speed there
            return [d, last[1] + (d - last[0]) / last[3].max(0.3), last[2], last[3]];
        }
        let k = r.partition_point(|row| row[0] <= d).max(1);
        let (a, b) = (r[k - 1], r[k]);
        let f = (d - a[0]) / (b[0] - a[0]).max(1e-9);
        std::array::from_fn(|i| a[i] + f * (b[i] - a[i]))
    }
}

pub fn run(dir: &Path, course: &Course, w: &World, args: &[String]) -> Result<(), String> {
    let name = args.first().ok_or("full NAME")?;
    let get = |k: &str, d: f64| arg(args, k, d);
    let mut r = reference(dir)?;
    // `from T`: start at the 527's state T ticks past the door. why? to try a stretch without the ones before it
    let from = get("from", 0.0) as usize;
    if from > 0 {
        let (i, h) = (r.looks[from + 1], r.looks[from]);
        r.x.drain(..from);
        r.u.drain(..from);
        r.yaw = i[0];
        r.pitch = i[1];
        r.rates = [i[0] - h[0], i[1] - h[1]];
    }
    let fin = finish_gate(course)?;
    let end = (0..r.x.len() - 1)
        .find(|&t| crosses(&fin, &r.x[t], &r.x[t + 1]))
        .ok_or("the 527 doesn't finish")?;
    let past = |x: &X| fin.sign * x[fin.axis] - fin.at;
    let arrive = end as f64 + 1.0 - past(&r.x[end + 1]) / (r.x[end + 1][5] * fin.sign).max(0.05);
    println!("the 527 crosses the finish {arrive:.2} ticks after its door state");
    let pts: Vec<[f64; 3]> = r.x[..=end + 1].iter().map(|x| [x[0], x[1], x[2]]).collect();
    let walls = Walls::around(w, &pts, PAD, 1.0);

    // marks, in the 527's order: the gates it crosses, hand waypoints at its nearest tick, the finish
    let mut marks: Vec<(usize, String, Mark)> = Vec::new();
    for (n, g) in route_gates(dir)? {
        match (0..end).find(|&t| crosses(&g, &r.x[t], &r.x[t + 1])) {
            Some(t) => marks.push((t + 1, n, Mark::Gate(g))),
            None => println!("gate {n}: the 527 doesn't cross it; left out"),
        }
    }
    for (i, a) in args.iter().enumerate() {
        if a != "via" {
            continue;
        }
        let v: Vec<f64> = args[i + 1..i + 4]
            .iter()
            .map(|a| a.parse::<f64>().map_err(|_| "via X Y Z".to_string()))
            .collect::<Result<_, _>>()?;
        let p = [v[0], v[1], v[2]];
        let t = (0..=end)
            .min_by(|&a, &b| {
                let d = |t: usize| (0..3).map(|i| (r.x[t][i] - p[i]).powi(2)).sum::<f64>();
                d(a).total_cmp(&d(b))
            })
            .unwrap();
        marks.push((t, format!("via {p:?}"), Mark::Point(p)));
    }
    marks.sort_by_key(|m| m.0);
    marks.push((end + 1, "finish".into(), Mark::Gate(fin.clone())));

    // each mark's grid: the 527's stretch from the mark before (and that mark, and this one if a point), padded
    let t0 = Instant::now();
    let near = args.iter().any(|a| a == "near");
    let lo_w = walls.lo.map(|v| v as f64);
    let hi_w = walls.hi.map(|v| v as f64 + 1.0);
    let mut items: Vec<Item> = Vec::new();
    for k in (0..marks.len()).rev() {
        let (t, ref label, ref mark) = marks[k];
        let from = if k == 0 { 0 } else { marks[k - 1].0 };
        let mut ps: Vec<[f64; 3]> = pts[from..=(t + 3).min(pts.len() - 1)].to_vec();
        for m in [Some(mark), (k > 0).then(|| &marks[k - 1].2)].into_iter().flatten() {
            if let Mark::Point(p) = m {
                ps.push(*p);
            }
        }
        let lo: [f64; 3] = std::array::from_fn(|i| {
            (ps.iter().map(|p| p[i]).fold(f64::INFINITY, f64::min) - PAD).max(lo_w[i])
        });
        let hi: [f64; 3] = std::array::from_fn(|i| {
            (ps.iter().map(|p| p[i]).fold(f64::NEG_INFINITY, f64::max) + PAD).min(hi_w[i])
        });
        let goal: Box<dyn Fn([f64; 3]) -> bool + Sync> = match mark {
            Mark::Gate(g) => {
                let g = g.clone();
                Box::new(move |p: [f64; 3]| {
                    g.sign * p[g.axis] > g.at && g.in_window(&[p[0], p[1], p[2], 0.0, 0.0, 0.0])
                })
            }
            Mark::Point(_) => Box::new(|_| false),
        };
        let grid = Grid::new(&walls, lo, hi, CELL, MARGIN, goal);
        let weight = near.then(|| grid.near_walls(&walls, get("near", 1.0), get("extra", 1.0)));
        let next = items.last();
        let on = |p: [f64; 3]| next.map_or(0.0, |n| n.field.at(p) + n.rest);
        let (field, rest) = match mark {
            Mark::Gate(_) => (
                grid.field_seeded(&grid.goal_seed(on), weight.as_deref()),
                0.0,
            ),
            Mark::Point(p) => (
                grid.field_to(&grid.ball(*p, 1.0), weight.as_deref()),
                on(*p),
            ),
        };
        println!(
            "mark {k} ({label}) at the 527's t{t}: grid {:?}, the 527 there {:.1} to go",
            grid.dims,
            field.at(pts[from]) + rest
        );
        items.push(Item {
            mark: match mark {
                Mark::Gate(g) => Mark::Gate(g.clone()),
                Mark::Point(p) => Mark::Point(*p),
            },
            field,
            rest,
        });
    }
    items.reverse();
    println!("fields in {:.1}s", t0.elapsed().as_secs_f64());
    let last = (items.len() - 1) as u8;
    let pass = get("pass", 3.0);
    let advance = |a: &X, b: &X, phase: u8| -> u8 {
        if phase >= last {
            return phase;
        }
        phase
            + u8::from(match &items[phase as usize].mark {
                Mark::Gate(g) => crosses(g, a, b),
                Mark::Point(p) => leg_distance(a, b, *p) < pass,
            })
    };
    let dist = |x: &X, phase: u8| {
        let it = &items[phase as usize];
        it.field.at([x[0], x[1], x[2]]) + it.rest
    };

    // the 527 by its distance to go: kept where the distance is the least so far, so it falls
    let mut rows = vec![[0.0, 0.0, r.x[end + 1][1], {
        let v = &r.x[end + 1];
        (v[3] * v[3] + v[4] * v[4] + v[5] * v[5]).sqrt()
    }]];
    let mut phase = 0u8;
    let mut least = f64::INFINITY;
    let mut along = Vec::new();
    for t in 0..=end {
        if t > 0 {
            phase = advance(&r.x[t - 1], &r.x[t], phase);
        }
        let d = dist(&r.x[t], phase);
        along.push((t, phase, d));
        if d.is_finite() && d < least {
            least = d;
            let x = &r.x[t];
            rows.push([d, arrive - t as f64, x[1], (x[3] * x[3] + x[4] * x[4] + x[5] * x[5]).sqrt()]);
        }
    }
    rows.sort_by(|a, b| a[0].total_cmp(&b[0]));
    rows.dedup_by(|a, b| a[0] <= b[0] + 1e-6);
    // why not the ticks alone? two flights at one distance, one faster or higher, aren't worth the same
    let table = Table(rows);
    // where the 527 leaves the field's way: its distance to go falling slower than it flies
    for w in along.windows(11).step_by(get("ruler", 40.0) as usize) {
        let ((t, ph, d), (_, _, d1)) = (w[0], w[10]);
        let flown: f64 = (t..t + 10)
            .map(|k| (0..3).map(|i| (r.x[k + 1][i] - r.x[k][i]).powi(2)).sum::<f64>().sqrt())
            .sum();
        println!(
            "  527 t{t:3}: phase {ph}, {d:6.1} to go, table {:.1} ticks; next 10 ticks fall {:.1} of {flown:.1} flown at ({:.0} {:.0} {:.0})",
            table.at(d)[1],
            d - d1,
            r.x[t][0], r.x[t][1], r.x[t][2]
        );
    }
    // a flight's lead: its energy against the 527's at the same distance, each as the speed it would have at the
    // height the 527 has `horizon` ticks on, over the lesser of `horizon` and the ticks left. why that height? speed
    // alone ranked flights running too fast at a wall over ones set up for a turn (2026-12-08: dead at the shaft
    // past g2); with the height still to drop in it, a lead in speed counts for less. From the door to g2 this is
    // `run`'s `energy` score
    let horizon = get("horizon", 115.0);
    let gg = sim::generic::GRAVITY;
    // `look T`: the distance read T ticks of the flight's velocity on, plus those T ticks flown, or, where the
    // coast meets a wall first, at its last clear tick plus all T. why? a flight's speed into a wall or across the
    // route reads as good as along it, and the beam came into every sharp turn too fast the old way (2026-12-08)
    let look = get("look", 0.0) as usize;
    let seen = |x: &X, phase: u8| {
        let d = dist(x, phase);
        if look == 0 || !d.is_finite() {
            return d;
        }
        let s = (x[3] * x[3] + x[4] * x[4] + x[5] * x[5]).sqrt();
        let mut best = d;
        for k in 1..=look {
            let p = std::array::from_fn(|i| x[i] + k as f64 * x[i + 3]);
            let it = &items[phase as usize];
            let dk = it.field.at(p) + it.rest;
            if !dk.is_finite() {
                break;
            }
            best = dk;
        }
        best + look as f64 * s
    };
    let score = |x: &X, phase: u8| {
        let d = seen(x, phase);
        if !d.is_finite() {
            return f64::INFINITY;
        }
        let [_, ticks, y, s] = table.at(d);
        let yref = table.at_ticks(ticks - horizon)[2];
        let s2 = x[3] * x[3] + x[4] * x[4] + x[5] * x[5];
        let se = (s2 + 2.0 * gg * (x[1] - yref)).max(1e-4).sqrt();
        let se527 = (s * s + 2.0 * gg * (y - yref)).max(1e-4).sqrt();
        ticks + ticks.min(horizon) * (se527 / se - 1.0)
    };

    let mut o = beam_opts(args, r.rates);
    o.finish_phase = last;
    o.cap = get("cap", 700.0) as usize;
    let t0 = Instant::now();
    let rep = beam(&Generic::default(), &walls, &fin, r.x[0], r.yaw, r.pitch, &o, score, advance);
    let secs = t0.elapsed().as_secs_f64();
    println!("beam: {} finishes in {secs:.1}s", rep.finishes.len());
    for (i, s) in rep.steps.iter().enumerate() {
        if i % (get("every", 10.0) as usize) == 0 {
            let t = (i + 1) * o.hold;
            let mine = r.x.get(t).map_or(f64::NAN, |x| {
                score(x, along.get(t).map_or(0, |a| a.1))
            });
            let near527 = r.x.get(t).map_or(f64::NAN, |rx| {
                rep.kept[i]
                    .iter()
                    .map(|x| (0..3).map(|j| (x[j] - rx[j]).powi(2)).sum::<f64>().sqrt())
                    .fold(f64::INFINITY, f64::min)
            });
            let [lo, hi] = rep.scores[i];
            println!(
                "  t{t:3} {s:?} kept +t {:.1}..{:.1}, the 527's {:.1}; nearest the 527 {near527:.1} blocks",
                lo + t as f64,
                hi + t as f64,
                mine + t as f64
            );
            if args.iter().any(|a| a == "show") {
                let f = |x: &X| format!("({:.1} {:.1} {:.1} | {:.2} {:.2} {:.2})", x[0], x[1], x[2], x[3], x[4], x[5]);
                if let Some(rx) = r.x.get(t) {
                    println!("      527 {}", f(rx));
                }
                for x in rep.kept[i].iter().take(3) {
                    println!("      kept {} score {:.1}", f(x), (0..=last).map(|k| score(x, k)).fold(f64::INFINITY, f64::min));
                }
            }
        }
    }

    // the polish, as `run`'s: a price schedule on rotation
    let prices: Vec<f64> = args
        .iter()
        .position(|a| a == "price")
        .map_or(vec![0.0], |i| {
            args[i + 1]
                .split(',')
                .map(|v| v.parse().expect("price A,B,..."))
                .collect()
        });
    let fade = !args.iter().any(|a| a == "nofade");
    let rate_at = |wt: f64| Rate {
        from: Some([r.yaw.to_radians(), r.pitch.to_radians()]),
        fade,
        ..Rate::new(wt, get("pdelta", DELTA))
    };
    let problem = |cap: usize| Problem {
        kernel: Generic::default(),
        walls: &walls,
        x0: r.x[0],
        goal: gate_goal(&fin, cap),
        opts: Opts {
            tol: 1e-6,
            margin: MARGIN,
            rate: rate_at(*prices.last().unwrap()),
            ..Opts::default()
        },
    };
    let polish = |pb: &Problem, u: &[U]| {
        let mut u = u.to_vec();
        for &wt in &prices[..prices.len() - 1] {
            let mut q = pb.clone();
            q.opts.rate = rate_at(wt);
            u = q.solve(&u).plan.u;
        }
        pb.solve(&u)
    };
    let t1 = Instant::now();
    let pb_ref = problem(end + 60);
    let ref_sol = polish(&pb_ref, &r.u[..end + 2]);
    let ref_val = pb_ref.value(&ref_sol.plan.x);
    println!(
        "the 527's controls polished: {ref_val:.3} ({:.0}s)",
        t1.elapsed().as_secs_f64()
    );
    let n_pol = get("polish", 8.0) as usize;
    let mut picked: Vec<usize> = Vec::new();
    for (i, f) in rep.finishes.iter().enumerate() {
        if picked.len() >= n_pol {
            break;
        }
        if picked.iter().all(|&j| apart(&f.x, &rep.finishes[j].x) > 2.0) {
            picked.push(i);
        }
    }
    let looks = |u: &[U], x: &[X]| -> Vec<[f64; 2]> {
        let mut near = r.yaw;
        u.iter()
            .zip(x)
            .map(|(u, x)| {
                let (inp, yaw) = input_at(x, u, near);
                near = yaw;
                [yaw, inp.pitch as f64]
            })
            .collect()
    };
    let solved: Vec<(usize, DPlan, f64, bool)> = picked
        .par_iter()
        .map(|&i| {
            let f = &rep.finishes[i];
            let pb = problem(f.u.len() + 60);
            let sol = polish(&pb, &f.u);
            let loose = Problem {
                opts: Opts {
                    margin: MARGIN - LOOSE,
                    ..pb.opts.clone()
                },
                ..pb.clone()
            };
            let feasible = loose.feasible(&sol.plan);
            let v = pb.value(&sol.plan.x);
            (i, sol.plan, v, feasible)
        })
        .collect();
    println!("polished in {:.0}s", t1.elapsed().as_secs_f64());
    let flights: Vec<Flown> = solved
        .iter()
        .map(|(i, plan, v, feasible)| {
            let f = &rep.finishes[*i];
            let binds = plan
                .x
                .iter()
                .zip(&plan.u)
                .enumerate()
                .filter_map(|(t, (x, u))| {
                    let (_, corners) = step(&Generic::default(), x, *u);
                    corners
                        .windows(2)
                        .map(|l| walls.clearance(l[0], l[1]))
                        .filter(|c| c.0 < MARGIN + 0.05)
                        .min_by(|a, b| a.0.total_cmp(&b.0))
                        .and_then(|c| c.1.map(|b| (t, b)))
                })
                .collect();
            Flown {
                beam: f.value,
                polished: *v,
                feasible: *feasible,
                path: path(&f.x),
                polished_path: path(&plan.x),
                look: looks(&plan.u, &plan.x),
                beam_look: looks(&f.u, &f.x),
                binds,
            }
        })
        .collect();
    for (k, fl) in flights.iter().enumerate() {
        println!(
            "  #{k:2}: beam {:7.2}  polished {:7.2} {}",
            fl.beam,
            fl.polished,
            if fl.feasible { "" } else { "INFEASIBLE" }
        );
    }
    let out = Out {
        args: args.to_vec(),
        arrive,
        reference: ref_val,
        reference_path: path(&ref_sol.plan.x),
        finishes: rep.finishes.len(),
        seconds: secs,
        flights,
    };
    std::fs::create_dir_all(dir.join("runs/beam")).map_err(|e| e.to_string())?;
    let p = dir.join(format!("runs/beam/full_{name}.json"));
    std::fs::write(&p, serde_json::to_string(&out).map_err(|e| e.to_string())?)
        .map_err(|e| e.to_string())?;
    println!("wrote {}", p.display());

    // the best feasible one, flown with port after the 527's way to the door, for `ideas finish` and `slabland join`
    if from > 0 {
        return Ok(());
    }
    let Some((_, plan, v, _)) = solved
        .iter()
        .filter(|s| s.3)
        .min_by(|a, b| a.2.total_cmp(&b.2))
    else {
        println!("no feasible flight to fly");
        return Ok(());
    };
    write_flight(dir, course, w, &problem(plan.u.len() + 60), plan, &format!("beam_{name}"))?;
    println!("(its polished value {v:.3})");
    Ok(())
}

/// `plan` from the door, tracked under the faithful kernel and flown with port after [`PREFIX`]'s way to the door;
/// written as `runs/relax/NAME`, and verified.
fn write_flight(
    dir: &Path,
    course: &Course,
    w: &World,
    pb: &Problem,
    plan: &DPlan,
    name: &str,
) -> Result<(), String> {
    let base = Trajectory::read(&dir.join(PREFIX))?;
    let exit = (1..base.rows.len())
        .find(|&t| state_at(&base, t).position[2] < super::DOOR_Z)
        .ok_or("no exit")?;
    let door = etas::solve::bounces::flight(state_at(&base, exit));
    let off = (0..6).map(|i| (door[i] - pb.x0[i]).abs()).fold(0.0, f64::max);
    if off > 1e-9 {
        return Err(format!("{PREFIX}'s door state is {off:e} off the beam's"));
    }
    let yaw_from = state_at(&base, exit).y_rot;
    let tracker = Problem {
        opts: Opts {
            margin: TRACK_MARGIN,
            ..pb.opts.clone()
        },
        ..pb.clone()
    };
    let mut reps: Vec<_> = TRACK_WINDOWS
        .iter()
        .map(|&win| track(w, &tracker, plan, yaw_from, win, SCALE))
        .collect();
    let at = reps.iter().position(|r| r.clean()).unwrap_or(0);
    let rep = reps.swap_remove(at);
    let mut inputs: Vec<InputRow> = base.rows[..exit].iter().map(|r| r.input.clone()).collect();
    let keys = base.rows[exit].input.keys.clone();
    let row = |u: &sim::state::Input<f32>| InputRow {
        yaw: u.yaw as f64,
        pitch: u.pitch as f64,
        keys: keys.clone(),
    };
    inputs.extend(rep.inputs.iter().map(row));
    let l = *rep.inputs.last().ok_or("empty track")?;
    inputs.extend((0..7).map(|_| row(&l)));
    let arrivals: Vec<_> = base.arrivals.iter().filter(|a| a.tick <= exit).copied().collect();
    let mut h = base.header.clone();
    h.source = name.to_string();
    let (tr, stopped) = fly(&base.initial, &inputs, &arrivals, w, h);
    let r = etas::verify::verify(course, w, etas::verify::Plan::Trajectory(&tr));
    println!(
        "{name}: tracked by windows of {}, contacts {:?}, event {:?}; {} timed {:?}, stopped {stopped:?}, failure {:?}",
        TRACK_WINDOWS[at],
        &rep.contacts[..rep.contacts.len().min(6)],
        rep.event,
        if r.ok() { "PASS" } else { "FAIL" },
        r.timer_tick().zip(r.finish_tick()).map(|(s, e)| e - s),
        r.failures.first(),
    );
    tr.write(&dir.join(format!("runs/relax/{name}.traj.jsonl")))
}

#[derive(Serialize)]
struct Flown {
    beam: f64,
    polished: f64,
    feasible: bool,
    path: Vec<[f64; 3]>,
    polished_path: Vec<[f64; 3]>,
    /// The polished flight's yaw and pitch, degrees; and the beam's.
    look: Vec<[f64; 2]>,
    beam_look: Vec<[f64; 2]>,
    /// Ticks whose legs come within 0.05 of the margin, and the box nearest (as `run`'s).
    binds: Vec<(usize, usize)>,
}

#[derive(Serialize)]
struct Out {
    args: Vec<String>,
    /// The 527's ticks from its door state to the finish.
    arrive: f64,
    reference: f64,
    reference_path: Vec<[f64; 3]>,
    finishes: usize,
    seconds: f64,
    flights: Vec<Flown>,
}
