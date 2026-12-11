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
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering::Relaxed};
use std::time::Instant;

use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use etas::course::Course;
use etas::search::{End, Field, Grid, beam_ends, beam_tails};
use etas::solve::bounces::{SCALE, fly, state_at};
use etas::solve::ddp::{self, Goal, Opts, Plan as DPlan, Problem, Rate, U, X, input_at, step};
use etas::solve::gate::Gate;
use etas::solve::refly::track;
use etas::solve::smooth::DELTA;
use etas::solve::walls::Walls;
use etas::trajectory::{InputRow, Trajectory};
use sim::generic::Generic;
use world::World;

use super::{CELL, LOOSE, MARGIN, apart, arg, beam_opts, path, paths, reference};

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
    grid: Grid,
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
    // `relax xz|xyz`: every solve here (seams, polishes, the library's feasibility) under chords instead of the L:
    // `xz` straight across xz with the y leg kept, `xyz` straight on all three axes (`ghost::relaxed_move`). Such a
    // flight doesn't fly; the beam and pursuit still move by the L. why? a flight wrapped tight around a corner by
    // the L can't slide forward a fraction of a tick, its corners land somewhere new, so a seam or polish can't
    // carry a better segment's gain through a well-polished suffix (the user's idea, 2026-12-10)
    let dopts = ddp::Opts {
        relax: match args.iter().position(|a| a == "relax").and_then(|i| args.get(i + 1)).map(|v| v.as_str()) {
            None => None,
            Some("xz") => Some(Arc::new(vec![[1.0, 0.0]])),
            Some("xyz") => Some(Arc::new(vec![[1.0, 1.0]])),
            Some(v) => return Err(format!("relax {v}? (xz or xyz)")),
        },
        ..ddp::Opts::default()
    };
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
    let pad = get("pad", PAD);
    let walls = Walls::around(w, &pts, pad, 1.0);

    // marks, in the 527's order: the gates it crosses, hand waypoints at its nearest tick, the finish
    let mut marks: Vec<(usize, String, Mark)> = Vec::new();
    // `gatepad`: each gate's window widened by this many blocks. why? the windows come from one old route, and a
    // flight crossing a plane just outside its window never passes the mark (2026-12-08: a library flight at t487's)
    let gatepad = get("gatepad", 10.0);
    for (n, mut g) in route_gates(dir)? {
        for i in 0..2 {
            g.lo[i] -= gatepad;
            g.hi[i] += gatepad;
        }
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
            (ps.iter().map(|p| p[i]).fold(f64::INFINITY, f64::min) - pad).max(lo_w[i])
        });
        let hi: [f64; 3] = std::array::from_fn(|i| {
            (ps.iter().map(|p| p[i]).fold(f64::NEG_INFINITY, f64::max) + pad).min(hi_w[i])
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
            grid,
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

    // a flight by its distance to go (`value` ticks from its first state to the finish), kept where the distance
    // is the least so far, so it falls; and each state's phase and distance. why not the ticks alone? two flights
    // at one distance, one faster or higher, aren't worth the same
    let table_of = |xs: &[X], value: f64| -> (Table, Vec<(usize, u8, f64)>) {
        let last = xs.last().unwrap();
        let mut rows = vec![[0.0, 0.0, last[1], {
            (last[3] * last[3] + last[4] * last[4] + last[5] * last[5]).sqrt()
        }]];
        let mut phase = 0u8;
        let mut least = f64::INFINITY;
        let mut along = Vec::new();
        for t in 0..xs.len() - 1 {
            if t > 0 {
                phase = advance(&xs[t - 1], &xs[t], phase);
            }
            let d = dist(&xs[t], phase);
            along.push((t, phase, d));
            if d.is_finite() && d < least {
                least = d;
                let x = &xs[t];
                rows.push([d, value - t as f64, x[1], (x[3] * x[3] + x[4] * x[4] + x[5] * x[5]).sqrt()]);
            }
        }
        rows.sort_by(|a, b| a[0].total_cmp(&b[0]));
        rows.dedup_by(|a, b| a[0] <= b[0] + 1e-6);
        (Table(rows), along)
    };
    let (table, along) = table_of(&r.x[..=end + 1], arrive);
    // `refrun FILE`: the table `est 527` reads from another reference run (a trajectory, from its state nearest the
    // start to its finish) instead of the 527. why? on another map the reference is whatever run sets the route, a
    // human's or a pursuit's, not a 527 (2026-12-10)
    let table = match args.iter().position(|a| a == "refrun").and_then(|i| args.get(i + 1)) {
        None => table,
        Some(f) => {
            let rec = Trajectory::read(&dir.join(f))?;
            let hx: Vec<X> = (1..rec.rows.len()).map(|t| etas::solve::bounces::flight(state_at(&rec, t))).collect();
            let d2 = |x: &X| (0..3).map(|k| (x[k] - r.x[0][k]).powi(2)).sum::<f64>();
            let s0 = (0..hx.len()).min_by(|&a, &b| d2(&hx[a]).total_cmp(&d2(&hx[b]))).unwrap();
            let e = (s0..hx.len() - 1).find(|&t| crosses(&fin, &hx[t], &hx[t + 1])).ok_or("refrun doesn't finish")?;
            let ha = (e - s0) as f64 + 1.0 - past(&hx[e + 1]) / (hx[e + 1][5] * fin.sign).max(0.05);
            println!(
                "refrun {f}: from its tick {s0} ({:.2} blocks from the start), {ha:.2} ticks to the finish (the 527 {arrive:.2})",
                d2(&hx[s0]).sqrt()
            );
            table_of(&hx[s0..=e + 1], ha).0
        }
    };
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
    let read = |tb: &Table, x: &X, d: f64| {
        let [_, ticks, y, s] = tb.at(d);
        let yref = tb.at_ticks(ticks - horizon)[2];
        let s2 = x[3] * x[3] + x[4] * x[4] + x[5] * x[5];
        let se = (s2 + 2.0 * gg * (x[1] - yref)).max(1e-4).sqrt();
        let sf = (s * s + 2.0 * gg * (y - yref)).max(1e-4).sqrt();
        ticks + ticks.min(horizon) * (sf / se - 1.0)
    };
    let score527 = |x: &X, phase: u8| {
        let d = seen(x, phase);
        if !d.is_finite() {
            return f64::INFINITY;
        }
        read(&table, x, d)
    };

    // without the 527: the distance at a fraction `eff` of the speed the flight's energy is worth at the height of
    // the mark it's bound for (`run`'s `energy`, which took g2's), times `scale` (fitted to the library)
    let eff = get("eff", 0.54);
    let mark_y: Vec<f64> = items
        .iter()
        .map(|it| match &it.mark {
            Mark::Point(p) => p[1],
            Mark::Gate(g) => match g.axis {
                1 => g.sign * g.at,
                0 => 0.5 * (g.lo[0] + g.hi[0]),
                _ => 0.5 * (g.lo[1] + g.hi[1]),
            },
        })
        .collect();
    // `free`'s reference height: by default the free path's (the fields' descent from the start, through every
    // mark) `ahead` blocks of distance on; with `marky`, the next mark's. why the path? the next mark's height
    // jumps at each mark, and along the 527 that read 40 ticks low to 50 high (2026-12-08)
    let mut path_y: Vec<[f64; 2]> = Vec::new();
    {
        let mut p = [r.x[0][0], r.x[0][1], r.x[0][2]];
        for (k, it) in items.iter().enumerate() {
            for q in it.grid.path(&it.field, p) {
                let d = it.field.at(q) + it.rest;
                if d.is_finite() {
                    path_y.push([d, q[1]]);
                }
                p = q;
            }
            let _ = k;
        }
        path_y.sort_by(|a, b| a[0].total_cmp(&b[0]));
        path_y.dedup_by(|a, b| a[0] <= b[0] + 1e-6);
    }
    let ahead = get("ahead", 150.0);
    let path_at = |d: f64| -> f64 {
        let k = path_y.partition_point(|r| r[0] <= d);
        if k == 0 {
            return path_y.first().map_or(0.0, |r| r[1]);
        }
        if k >= path_y.len() {
            return path_y.last().map_or(0.0, |r| r[1]);
        }
        let (a, b) = (path_y[k - 1], path_y[k]);
        a[1] + (d - a[0]) / (b[0] - a[0]).max(1e-9) * (b[1] - a[1])
    };
    let marky = args.iter().any(|a| a == "marky");
    let free = |x: &X, phase: u8| {
        let d = seen(x, phase);
        if !d.is_finite() {
            return f64::INFINITY;
        }
        let yref = if marky {
            mark_y[phase as usize]
        } else {
            path_at(d - ahead)
        };
        let s2 = x[3] * x[3] + x[4] * x[4] + x[5] * x[5];
        let se = (s2 + 2.0 * gg * (x[1] - yref)).max(0.01).sqrt();
        d / (eff * se)
    };
    // `lib A,B,...`: finished flights (`runs/beam/library/`), their states hashed by `tube`-block cells
    let libtop = get("libtop", 1e9) as usize;
    let libs: Vec<LibFlight> = match args.iter().position(|a| a == "lib") {
        Some(i) => {
            let mut v = Vec::new();
            for n in args[i + 1].split(',') {
                let l: Library = serde_json::from_str(
                    &std::fs::read_to_string(dir.join(format!("runs/beam/library/{n}.json")))
                        .map_err(|e| e.to_string())?,
                )
                .map_err(|e| e.to_string())?;
                // `libtop K`: only each library's K fastest. why? pools of equal parts, and libraries of a fixed
                // size (with `libmax K`) (2026-12-10)
                let mut fl = l.flights;
                fl.sort_by(|a, b| a.value.total_cmp(&b.value));
                fl.truncate(libtop);
                v.extend(fl);
            }
            v
        }
        None => Vec::new(),
    };
    let (tube, wv, snap, n_tails) = (
        get("tube", 1.0),
        get("w", 10.0),
        get("snap", 0.3),
        get("tails", 4.0) as usize,
    );
    let key = |p: &[f64]| -> (i32, i32, i32) {
        (
            (p[0] / tube).floor() as i32,
            (p[1] / tube).floor() as i32,
            (p[2] / tube).floor() as i32,
        )
    };
    let mut cells: std::collections::HashMap<(i32, i32, i32), Vec<(u32, u32)>> =
        std::collections::HashMap::new();
    for (f, fl) in libs.iter().enumerate() {
        for t in 0..fl.x.len() - 1 {
            cells.entry(key(&fl.x[t])).or_default().push((f as u32, t as u32));
        }
    }
    // the library states within `r` of `x` (position, and velocity times `w`), with their distance
    let near_lib = |x: &X, r: f64| -> Vec<(f64, usize, usize)> {
        let (a, b, c) = key(x);
        let mut out = Vec::new();
        for i in a - 1..=a + 1 {
            for j in b - 1..=b + 1 {
                for k in c - 1..=c + 1 {
                    for &(f, t) in cells.get(&(i, j, k)).into_iter().flatten() {
                        let s = &libs[f as usize].x[t as usize];
                        let p: f64 = (0..3).map(|q| (x[q] - s[q]).powi(2)).sum();
                        let v: f64 = (3..6).map(|q| (x[q] - s[q]).powi(2)).sum();
                        let m = (p + wv * wv * v).sqrt();
                        if m <= r {
                            out.push((m, f as usize, t as usize));
                        }
                    }
                }
            }
        }
        out
    };
    // a library state's ticks to go, less `x`'s offset along its velocity
    let lib_est = |x: &X| -> Option<f64> {
        near_lib(x, tube)
            .into_iter()
            .map(|(_, f, t)| {
                let s = &libs[f].x[t];
                let v2 = (3..6).map(|q| s[q] * s[q]).sum::<f64>().max(1e-9);
                let along = (0..3).map(|q| (x[q] - s[q]) * s[q + 3]).sum::<f64>() / v2;
                libs[f].value - t as f64 - along
            })
            .min_by(f64::total_cmp)
    };
    // the fallback's scale: the median of ticks to go over `free` along the library's flights (phases by
    // `advance` from each flight's start, so a library from another `from` is off)
    let scale = if libs.is_empty() {
        get("scale", 1.0)
    } else {
        let mut q: Vec<f64> = libs
            .iter()
            .flat_map(|fl| {
                let mut ph = 0u8;
                let mut v = Vec::new();
                for t in 0..fl.x.len() - 1 {
                    if t > 0 {
                        ph = advance(&fl.x[t - 1], &fl.x[t], ph);
                    }
                    let e = free(&fl.x[t], ph);
                    if t % 4 == 0 && e.is_finite() && e > 5.0 {
                        v.push((fl.value - t as f64) / e);
                    }
                }
                v
            })
            .collect();
        q.sort_by(f64::total_cmp);
        let m = q.get(q.len() / 2).copied().unwrap_or(1.0);
        println!(
            "library: {} flights, {} states; the free score's scale {m:.3} (quartiles {:.3}..{:.3})",
            libs.len(),
            libs.iter().map(|f| f.x.len()).sum::<usize>(),
            q.get(q.len() / 4).copied().unwrap_or(f64::NAN),
            q.get(3 * q.len() / 4).copied().unwrap_or(f64::NAN)
        );
        m
    };
    // each library flight's table, for `est table`: the best of their reads
    let lib_tables: Vec<Table> = libs.iter().map(|f| table_of(&f.x, f.value).0).collect();
    let table_est = |x: &X, phase: u8| -> f64 {
        let d = seen(x, phase);
        if !d.is_finite() {
            return f64::INFINITY;
        }
        lib_tables
            .iter()
            .map(|tb| read(tb, x, d))
            .fold(f64::INFINITY, f64::min)
    };
    let est = args
        .iter()
        .position(|a| a == "est")
        .and_then(|i| args.get(i + 1))
        .map_or(if libs.is_empty() { "527" } else { "lib" }, |s| s.as_str())
        .to_string();
    println!("score: {est}");
    if args.iter().any(|a| a == "libdebug") {
        for (fi, fl) in libs.iter().enumerate().take(3) {
            let mut ph = 0u8;
            for t in 0..fl.x.len() {
                if t > 0 {
                    ph = advance(&fl.x[t - 1], &fl.x[t], ph);
                }
                let d = dist(&fl.x[t], ph);
                if !d.is_finite() || t % 40 == 0 {
                    let x = &fl.x[t];
                    println!("  lib {fi} t{t}: phase {ph}, dist {d:.1} at ({:.1} {:.1} {:.1}), covered {}", x[0], x[1], x[2], walls.covers([x[0], x[1], x[2]]));
                    if !d.is_finite() {
                        break;
                    }
                }
            }
        }
        for t in (0..end).step_by(20) {
            let x = &r.x[t];
            let mut c = near_lib(x, tube);
            c.sort_by(|a, b| a.0.total_cmp(&b.0));
            let best = c.iter().map(|&(m, f, tt)| (libs[f].value - tt as f64, m, f, tt)).min_by(|a, b| a.0.total_cmp(&b.0));
            println!(
                "  527 t{t}: truth {:.1}, lib {:?}, nearest {:?}, {} within the tube; free {:.1}",
                arrive - t as f64,
                lib_est(x),
                c.first().map(|&(m, f, tt)| (m, f, tt, libs[f].value - tt as f64)),
                c.len(),
                scale * free(x, along[t].1)
            );
            println!("      table {:.1}", table_est(x, along[t].1));
            let _ = best;
        }
    }
    let score_of = |est: &str, x: &X, phase: u8| match est {
        "527" => score527(x, phase),
        "free" => scale * free(x, phase),
        "table" => table_est(x, phase),
        _ => lib_est(x).unwrap_or_else(|| scale * free(x, phase)),
    };
    // `liberr`: the score's error along each library flight (t + score - its ticks), over the flight and from
    // one step (`hold` ticks) to the next
    // `splits K`: the best K library flights against the 527, by when each first gets as near the finish (the
    // fields' distance to go) as the 527 is at its tick t: their lag there, and how far apart they are
    let n_splits = get("splits", 0.0) as usize;
    if n_splits > 0 {
        // a flight's ticks to first reach each distance, as (distance least so far, tick) falling
        let reach = |xs: &[X]| -> Vec<(f64, f64)> {
            let mut ph = 0u8;
            let mut least = f64::INFINITY;
            let mut out = Vec::new();
            for t in 0..xs.len() {
                if t > 0 {
                    ph = advance(&xs[t - 1], &xs[t], ph);
                }
                let d = dist(&xs[t], ph);
                if d.is_finite() && d < least {
                    if let Some(&(d0, t0)) = out.last() {
                        // the tick it crosses each distance, interpolated
                        let _ = (d0, t0);
                    }
                    least = d;
                    out.push((d, t as f64));
                }
            }
            out
        };
        let at = |rs: &[(f64, f64)], d: f64| -> f64 {
            let k = rs.partition_point(|r| r.0 > d);
            if k == 0 {
                return rs[0].1;
            }
            if k >= rs.len() {
                return f64::NAN;
            }
            let (a, b) = (rs[k - 1], rs[k]);
            a.1 + (a.0 - d) / (a.0 - b.0).max(1e-9) * (b.1 - a.1)
        };
        let mut order: Vec<usize> = (0..libs.len()).collect();
        order.sort_by(|&a, &b| libs[a].value.total_cmp(&libs[b].value));
        let rs: Vec<Vec<(f64, f64)>> = order.iter().take(n_splits).map(|&i| reach(&libs[i].x)).collect();
        let r527 = reach(&r.x[..=end + 1]);
        println!(
            "splits: the 527's tick, its distance to go; each flight's lag (ticks behind the 527 to get as near), blocks from the 527 then, and its energy over the 527's (as speed at the 527's height, b/t); flights {}",
            order.iter().take(n_splits).map(|&i| format!("{:.2}", libs[i].value)).collect::<Vec<_>>().join(" ")
        );
        let step = get("splitstep", 5.0) as usize;
        let mut t = 0;
        while t <= end {
            let d = at(&r527, r527.iter().filter(|q| q.1 <= t as f64).map(|q| q.0).fold(f64::INFINITY, f64::min));
            let d527 = r527.iter().filter(|q| q.1 <= t as f64).map(|q| q.0).fold(f64::INFINITY, f64::min);
            let _ = d;
            let cols: Vec<String> = order
                .iter()
                .take(n_splits)
                .zip(&rs)
                .map(|(&i, rr)| {
                    let tl = at(rr, d527);
                    let x = &libs[i].x[(tl.round() as usize).min(libs[i].x.len() - 1)];
                    let gap = (0..3).map(|q| (x[q] - r.x[t][q]).powi(2)).sum::<f64>().sqrt();
                    let sp = |x: &X| (x[3] * x[3] + x[4] * x[4] + x[5] * x[5]).sqrt();
                    // energy as the speed it's worth at the 527's height
                    let e = |x: &X| (sp(x).powi(2) + 2.0 * gg * (x[1] - r.x[t][1])).max(0.0).sqrt();
                    format!("{:+6.1} {gap:5.1} {:+6.3}", tl - t as f64, e(x) - sp(&r.x[t]))
                })
                .collect();
            // the nearest library state to the 527's (position, and velocity times `w`), and that much without
            // the velocity: could the 527 rejoin the library here?
            let x = &r.x[t];
            let (mut m, mut mp) = (f64::INFINITY, f64::INFINITY);
            for fl in &libs {
                for s in &fl.x {
                    let p: f64 = (0..3).map(|q| (x[q] - s[q]).powi(2)).sum();
                    let v: f64 = (3..6).map(|q| (x[q] - s[q]).powi(2)).sum();
                    if (p + wv * wv * v).sqrt() < m {
                        m = (p + wv * wv * v).sqrt();
                        mp = p.sqrt();
                    }
                }
            }
            println!(
                "  t{t:3} {d527:6.1} at ({:6.1} {:6.1} {:6.1}) | {} | nearest library state {m:5.2} ({mp:4.2} blocks)",
                r.x[t][0],
                r.x[t][1],
                r.x[t][2],
                cols.join(" | ")
            );
            t += step;
        }
        // `looks A,B`: the 527's look and the best flight's, tick by tick, from A to B (the best's at the tick it's
        // as near the finish)
        if let Some(i) = args.iter().position(|a| a == "looks") {
            let v: Vec<usize> = args[i + 1].split(',').map(|q| q.parse().expect("looks A,B")).collect();
            let b = &libs[order[0]];
            let mut near = r.yaw;
            let lb: Vec<[f64; 2]> = b.u.iter().zip(&b.x).map(|(u, x)| {
                let (inp, yaw) = input_at(x, u, near);
                near = yaw;
                [yaw, inp.pitch as f64]
            }).collect();
            println!("looks: the 527's tick, its yaw and pitch, speed | the best's tick, yaw and pitch, speed");
            for t in v[0]..=v[1] {
                let d527 = r527.iter().filter(|q| q.1 <= t as f64).map(|q| q.0).fold(f64::INFINITY, f64::min);
                let tl = at(&rs[0], d527).round() as usize;
                let sp = |x: &X| (x[3] * x[3] + x[4] * x[4] + x[5] * x[5]).sqrt();
                let l5 = r.looks[from + t + 2];
                let lbt = lb.get(tl).copied().unwrap_or([f64::NAN; 2]);
                println!(
                    "  t{t:3} {:8.1} {:6.1} {:5.2} | t{tl:3} {:8.1} {:6.1} {:5.2}",
                    l5[0], l5[1], sp(&r.x[t]), lbt[0], lbt[1], sp(&b.x[tl.min(b.x.len() - 1)])
                );
            }
        }
    }
    if args.iter().any(|a| a == "liberr") {
        let hold = get("hold", 4.0) as usize;
        println!("liberr ({est}): flight value | error mean, min, max | step-to-step change rms | the worst ticks");
        for fl in &libs {
            let mut ph = 0u8;
            let mut e = Vec::new();
            for t in 0..fl.x.len() - 1 {
                if t > 0 {
                    ph = advance(&fl.x[t - 1], &fl.x[t], ph);
                }
                e.push(t as f64 + score_of(&est, &fl.x[t], ph) - fl.value);
            }
            let fin: Vec<f64> = e.iter().copied().filter(|v| v.is_finite()).collect();
            let mean = fin.iter().sum::<f64>() / fin.len() as f64;
            let lo = fin.iter().copied().fold(f64::INFINITY, f64::min);
            let hi = fin.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let jit: Vec<f64> = e.windows(hold + 1).map(|w| w[hold] - w[0]).filter(|v| v.is_finite()).collect();
            let rms = (jit.iter().map(|v| v * v).sum::<f64>() / jit.len().max(1) as f64).sqrt();
            let mut worst: Vec<(usize, f64)> = e.iter().copied().enumerate().filter(|p| p.1.is_finite()).collect();
            worst.sort_by(|a, b| b.1.abs().total_cmp(&a.1.abs()));
            let w: Vec<String> = worst.iter().take(3).map(|(t, v)| format!("t{t} {v:+.1}")).collect();
            println!("  {:6.1} | {mean:+5.1} {lo:+5.1} {hi:+5.1} | {rms:4.1} | {} ({} not finite)", fl.value, w.join(", "), e.len() - fin.len());
            if let Some(&(t, _)) = worst.first() {
                let mut ph = 0u8;
                for k in 1..=t {
                    ph = advance(&fl.x[k - 1], &fl.x[k], ph);
                }
                let x = &fl.x[t];
                let s = (x[3] * x[3] + x[4] * x[4] + x[5] * x[5]).sqrt();
                println!(
                    "      t{t} at ({:.1} {:.1} {:.1} | {:.2} {:.2} {:.2}): distance {:.1}, read with look {:.1} (look's ticks flown {:.1}); in 8 ticks the flight is at ({:.1} {:.1} {:.1})",
                    x[0], x[1], x[2], x[3], x[4], x[5],
                    dist(x, ph),
                    seen(x, ph),
                    look as f64 * s,
                    fl.x[(t + 8).min(fl.x.len() - 1)][0], fl.x[(t + 8).min(fl.x.len() - 1)][1], fl.x[(t + 8).min(fl.x.len() - 1)][2]
                );
            }
        }
    }
    // `snoise S`: the seed beam's score plus S ticks of noise, uniform in -S..S, a hash of the state and `seed`. why?
    // the beam is otherwise the same at every seed, and many narrow beams against one wide one at matched compute
    // need them to differ (2026-12-10)
    let snoise = get("snoise", 0.0);
    let nseed = get("seed", 0.0) as u64;
    let noise = move |x: &X| -> f64 {
        if snoise == 0.0 {
            return 0.0;
        }
        let mut h = nseed.wrapping_mul(0x9E37_79B9_7F4A_7C15);
        for v in &x[..6] {
            h ^= v.to_bits();
            h = h.wrapping_add(0x9E37_79B9_7F4A_7C15);
            h = (h ^ (h >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            h = (h ^ (h >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            h ^= h >> 31;
        }
        snoise * (2.0 * (h >> 11) as f64 / (1u64 << 53) as f64 - 1.0)
    };
    let score = |x: &X, phase: u8| {
        noise(x)
            + match est.as_str() {
                "527" => score527(x, phase),
                "free" => scale * free(x, phase),
                "table" => table_est(x, phase),
                _ => lib_est(x).unwrap_or_else(|| scale * free(x, phase)),
            }
    };
    // tails: the controls on from the nearest library states within `snap`, one a flight, up to `tails`
    let hold = get("hold", 4.0) as usize;
    let tails = |x: &X, _: u8| -> Vec<Vec<U>> {
        if libs.is_empty() || n_tails == 0 {
            return Vec::new();
        }
        let mut c = near_lib(x, snap);
        c.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut seen_f = Vec::new();
        let mut out = Vec::new();
        for (_, f, t) in c {
            if out.len() >= n_tails || seen_f.contains(&f) || t + hold > libs[f].u.len() {
                continue;
            }
            seen_f.push(f);
            out.push(libs[f].u[t..t + hold].to_vec());
        }
        out
    };
    // the polish, as `run`'s: a price schedule on rotation
    let prices: Vec<f64> = args
        .iter()
        .position(|a| a == "price")
        .map_or(if get("seg", 0.0) > 0.0 { vec![10.0, 3.0] } else { vec![0.0] }, |i| {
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
            ..dopts.clone()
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
    // `seg N`: N rounds of improving the library by segments. Each round branches off a library flight (weighted
    // by `exp(-(value - best) / temp)`) at a random tick and beams up to `seglen` ticks. A flight rejoins a library
    // flight (at least `minseg` ticks in, same phase) where it is within `rpos` blocks, heading within `rang`
    // degrees, and no slower than it (by `slower`) nor more than `smax` faster; a rejoin forks a finish and the
    // flight goes on, so a poor flight in the library ends nothing. The `stitch` best distinct rejoins (`stapart`
    // blocks apart) each get a real suffix: by default a `seam`-tick solve onto the rejoined flight's state up to
    // `kmax` ticks further on than it would be, then its controls (`suffix follow`: a narrow beam, `fwidth`, held
    // within `ftube` of the library, scored by its ticks to go there, the library's controls as tails). The `npol` best real
    // flights are polished whole (smoothed: `price`, default 10,3) and kept if feasible and better than the
    // library's worst, or than one within `apart`; the library holds `libmax`. why the suffix by following? a faster
    // way through a dive can't rejoin a slower flight's state, and its controls replayed at another speed drift
    // into walls; why direction only? the better way is faster than every flight it could rejoin (2026-12-08).
    // `follow 0`: the old way, rejoining within `rejoin` of a state (position, and velocity times `w`), ending
    // there, and a `seam`-tick solve onto the flight's state
    let seg_iters = get("seg", 0.0) as usize;
    if seg_iters > 0 {
        let mut lib: Vec<LibFlight> = libs.clone();
        if lib.is_empty() {
            return Err("seg needs a library (lib A,...)".into());
        }
        // `xcross`: the old routes' splice (`tools/route_splice.py`, then a polish), on the library: the route gates
        // the 527 crosses split the run into stretches, each stretch's fastest flight is taken, and they're joined by
        // Reach seams: from `xb` ticks before the current flight's crossing onto the next one's state `m` ticks past
        // its own, the fastest that lands; then the whole flight polished. Also each stretch swapped for its next
        // best. Then stop. why? the best of each stretch across 240 flights of 24 runs summed to 305.8, the best
        // whole flight 310.3 (2026-12-10), and the old 535 came from such a splice
        if args.iter().any(|a| a == "xcross") {
            let xb = get("xb", 20.0) as usize;
            let xms: Vec<usize> = args.iter().position(|a| a == "xm").and_then(|i| args.get(i + 1)).map_or(vec![12, 8, 5], |v| v.split(',').filter_map(|q| q.parse().ok()).collect());
            let xd = get("xd", 3.0) as i64;
            let mut rg: Vec<Gate> = Vec::new();
            let mut from = 1;
            for (_, g) in route_gates(dir)? {
                if let Some(k) = gate_cross(&g, &r.x, from) {
                    rg.push(g);
                    from = k + 1;
                }
            }
            let ng = rg.len();
            let frac = |g: &Gate, x: &[X], k: usize| -> f64 {
                let (s0, s1) = (g.sign * x[k - 1][g.axis] - g.at, g.sign * x[k][g.axis] - g.at);
                (k - 1) as f64 + -s0 / (s1 - s0)
            };
            let cross_all = |x: &[X]| -> Option<Vec<usize>> {
                let mut from = 1;
                rg.iter()
                    .map(|g| {
                        let k = gate_cross(g, x, from)?;
                        from = k + 1;
                        Some(k)
                    })
                    .collect()
            };
            let rollout = |u: &[U]| -> (Vec<X>, Option<f64>) {
                let (mut x, mut ph) = (r.x[0], 0u8);
                let mut xs = vec![x];
                for (j, c) in u.iter().enumerate() {
                    let nx = step(&Generic::default(), &x, *c).0;
                    if ph >= last && past(&nx) > 0.0 && past(&x) <= 0.0 && fin.in_window(&nx) {
                        xs.push(nx);
                        return (xs, Some((j + 1) as f64 - past(&nx) / (fin.sign * nx[3 + fin.axis]).max(0.05)));
                    }
                    ph = advance(&x, &nx, ph);
                    x = nx;
                    xs.push(x);
                }
                (xs, None)
            };
            let cs: Vec<Option<Vec<usize>>> = lib.iter().map(|f| cross_all(&f.x)).collect();
            let st: Vec<Option<Vec<f64>>> = lib
                .iter()
                .zip(&cs)
                .map(|(f, c)| {
                    let c = c.as_ref()?;
                    let t: Vec<f64> = c.iter().zip(&rg).map(|(&k, g)| frac(g, &f.x, k)).collect();
                    let mut v = vec![t[0]];
                    for i in 1..ng {
                        v.push(t[i] - t[i - 1]);
                    }
                    v.push(f.value - t[ng - 1]);
                    Some(v)
                })
                .collect();
            let ok: Vec<usize> = (0..lib.len()).filter(|&i| st[i].is_some()).collect();
            let order: Vec<Vec<usize>> = (0..=ng)
                .map(|s| {
                    let mut o = ok.clone();
                    o.sort_by(|&a, &b| st[a].as_ref().unwrap()[s].total_cmp(&st[b].as_ref().unwrap()[s]));
                    o
                })
                .collect();
            let best: Vec<usize> = order.iter().map(|o| o[0]).collect();
            println!(
                "xcross: {} gates, {} of {} flights cross them all; best of each stretch {:?}, summing to {:.2} (best whole {:.2})",
                ng,
                ok.len(),
                lib.len(),
                best.iter().enumerate().map(|(s, &f)| format!("{:.2}", st[f].as_ref().unwrap()[s])).collect::<Vec<_>>(),
                best.iter().enumerate().map(|(s, &f)| st[f].as_ref().unwrap()[s]).sum::<f64>(),
                lib.iter().map(|f| f.value).fold(f64::INFINITY, f64::min)
            );
            let mut choices = vec![best.clone()];
            for s in 0..=ng {
                if let Some(&f2) = order[s].iter().find(|&&f| (st[f].as_ref().unwrap()[s] - st[best[s]].as_ref().unwrap()[s]) > 0.02) {
                    let mut c = best.clone();
                    c[s] = f2;
                    choices.push(c);
                }
            }
            let results: Vec<String> = choices
                .par_iter()
                .map(|ch| {
                    let mut src = ch[0];
                    let mut u = lib[src].u.clone();
                    let mut notes: Vec<String> = Vec::new();
                    for s in 1..=ng {
                        let tg = ch[s];
                        if tg == src {
                            continue;
                        }
                        let (xs, _) = rollout(&u);
                        let Some(cc) = cross_all(&xs) else {
                            notes.push(format!("s{s}: lost the gates"));
                            break;
                        };
                        let (c_s, c_t) = (cc[s - 1], cs[tg].as_ref().unwrap()[s - 1]);
                        if c_s < xb + 1 || c_t < xb + 1 {
                            notes.push(format!("s{s}: too early"));
                            continue;
                        }
                        let i_s = c_s - xb;
                        let mut done = false;
                        'm: for &m in &xms {
                            let idx = c_t + m;
                            if idx + 1 >= lib[tg].u.len() {
                                continue;
                            }
                            for d in -xd..=xd {
                                let h = (xb + m) as i64 + d;
                                let mut g: Vec<U> = lib[tg].u[c_t - xb..idx].to_vec();
                                while (g.len() as i64) > h {
                                    g.pop();
                                }
                                while (g.len() as i64) < h {
                                    g.push(*g.last().unwrap());
                                }
                                let pb = Problem {
                                    kernel: Generic::default(),
                                    walls: &walls,
                                    x0: xs[i_s],
                                    goal: Goal::Reach { target: lib[tg].x[idx], scale: [1.0; 6] },
                                    opts: Opts { tol: 1e-6, margin: MARGIN, rate: Rate::new(0.0, DELTA), ..dopts.clone() },
                                };
                                let sol = pb.solve(&g);
                                let fe = sol.feasible || Problem { opts: Opts { margin: MARGIN - LOOSE, ..pb.opts.clone() }, ..pb.clone() }.feasible(&sol.plan);
                                if fe {
                                    // the seam's ticks against the target's own over the same stretch: + is slower
                                    notes.push(format!("s{s}: m{m} d{d:+}"));
                                    u.truncate(i_s);
                                    u.extend_from_slice(&sol.plan.u);
                                    u.extend_from_slice(&lib[tg].u[idx..]);
                                    src = tg;
                                    done = true;
                                    break 'm;
                                }
                            }
                        }
                        if !done {
                            notes.push(format!("s{s}: no seam"));
                        }
                    }
                    let (xs, v) = rollout(&u);
                    let Some(v) = v else {
                        return format!("{ch:?}: missed the finish; {}", notes.join(", "));
                    };
                    let n = xs.len() - 1;
                    u.truncate(n);
                    let pb = problem(n + 60);
                    let sol = polish(&pb, &u);
                    let pv = pb.value(&sol.plan.x);
                    let lo = sol.feasible || Problem { opts: Opts { margin: MARGIN - LOOSE, ..pb.opts.clone() }, ..pb.clone() }.feasible(&sol.plan);
                    format!("{ch:?}: spliced {v:.2}, polished {pv:.2} ({}); {}", if lo { "feasible" } else { "not feasible" }, notes.join(", "))
                })
                .collect();
            for (k, l) in results.iter().enumerate() {
                println!("xcross {k}: {l}");
            }
            return Ok(());
        }
        // `stitch S T`: each of library S's best `sn` flights (1) cut at each tick of `scut` (100), joined by a Reach
        // seam onto each of library T's best `tn` flights (20): onto its state nearest the cut flight's `m` ticks on
        // (`xm`), from a guess of its own controls `m`±`xd` ticks long; then the whole flight polished. Then stop.
        // why? g2p_s1's 307.05 is p16k_s3's start, a new middle, and rtc20_s6's finish (2026-12-10): which of those
        // needed the other library
        if let Some(i) = args.iter().position(|a| a == "stitch") {
            let load = |n: &str| -> Result<Vec<LibFlight>, String> {
                let l: Library = serde_json::from_str(
                    &std::fs::read_to_string(dir.join(format!("runs/beam/library/{n}.json"))).map_err(|e| e.to_string())?,
                )
                .map_err(|e| e.to_string())?;
                let mut v = l.flights;
                v.sort_by(|a, b| a.value.total_cmp(&b.value));
                Ok(v)
            };
            let (sl, tl) = (args.get(i + 1).ok_or("stitch S T")?, args.get(i + 2).ok_or("stitch S T")?);
            let mut srcs = load(sl)?;
            srcs.truncate(get("sn", 1.0) as usize);
            let mut tgts = load(tl)?;
            tgts.truncate(get("tn", 20.0) as usize);
            let cuts: Vec<usize> = args.iter().position(|a| a == "scut").and_then(|i| args.get(i + 1)).map_or(vec![100], |v| v.split(',').filter_map(|q| q.parse().ok()).collect());
            let xms: Vec<usize> = args.iter().position(|a| a == "xm").and_then(|i| args.get(i + 1)).map_or(vec![12, 8, 5], |v| v.split(',').filter_map(|q| q.parse().ok()).collect());
            let xd = get("xd", 3.0) as i64;
            let rollout = |u: &[U]| -> Option<f64> {
                let (mut x, mut ph) = (r.x[0], 0u8);
                for (j, c) in u.iter().enumerate() {
                    let nx = step(&Generic::default(), &x, *c).0;
                    if ph >= last && past(&nx) > 0.0 && past(&x) <= 0.0 && fin.in_window(&nx) {
                        return Some((j + 1) as f64 - past(&nx) / (fin.sign * nx[3 + fin.axis]).max(0.05));
                    }
                    ph = advance(&x, &nx, ph);
                    x = nx;
                }
                None
            };
            println!(
                "stitch: {} flights of {sl} ({:.2}..) cut at {cuts:?}, onto {} of {tl} ({:.2}..{:.2})",
                srcs.len(),
                srcs[0].value,
                tgts.len(),
                tgts[0].value,
                tgts.last().unwrap().value
            );
            let mut jobs: Vec<(usize, usize, usize)> = Vec::new();
            for a in 0..srcs.len() {
                for &c in &cuts {
                    for b in 0..tgts.len() {
                        jobs.push((a, c, b));
                    }
                }
            }
            let mut res: Vec<(usize, usize, usize, String, f64, Option<(f64, Vec<U>)>)> = jobs
                .par_iter()
                .map(|&(a, c, b)| {
                    let (s, t) = (&srcs[a], &tgts[b]);
                    let none = (a, c, b, "no seam".to_string(), f64::INFINITY, None);
                    if c + 1 >= s.u.len() {
                        return none;
                    }
                    for &m in &xms {
                        let Some(p) = s.x.get(c + m) else { continue };
                        let d2 = |x: &X| (0..3).map(|k| (x[k] - p[k]).powi(2)).sum::<f64>();
                        let j = (0..t.x.len() - 1).min_by(|&i, &k| d2(&t.x[i]).total_cmp(&d2(&t.x[k]))).unwrap();
                        for d in -xd..=xd {
                            let h = m as i64 + d;
                            if h < 2 || (j as i64) < h || j + 1 >= t.u.len() {
                                continue;
                            }
                            let g: Vec<U> = t.u[j - h as usize..j].to_vec();
                            let pb = Problem {
                                kernel: Generic::default(),
                                walls: &walls,
                                x0: s.x[c],
                                goal: Goal::Reach { target: t.x[j], scale: [1.0; 6] },
                                opts: Opts { tol: 1e-6, margin: MARGIN, rate: Rate::new(0.0, DELTA), ..dopts.clone() },
                            };
                            let sol = pb.solve(&g);
                            let fe = sol.feasible || Problem { opts: Opts { margin: MARGIN - LOOSE, ..pb.opts.clone() }, ..pb.clone() }.feasible(&sol.plan);
                            if !fe {
                                continue;
                            }
                            let mut u = s.u[..c].to_vec();
                            u.extend_from_slice(&sol.plan.u);
                            u.extend_from_slice(&t.u[j..]);
                            let Some(v) = rollout(&u) else { continue };
                            let n = v.ceil() as usize;
                            u.truncate(n);
                            let keep = Some((v, u.clone()));
                            let pb = problem(n + 60);
                            let sol = polish(&pb, &u);
                            let pv = pb.value(&sol.plan.x);
                            let lo = sol.feasible || Problem { opts: Opts { margin: MARGIN - LOOSE, ..pb.opts.clone() }, ..pb.clone() }.feasible(&sol.plan);
                            return (a, c, b, format!("onto its t{j}, m{m} d{d:+}: spliced {v:.2}, polished {pv:.2}{}", if lo { "" } else { " (not feasible)" }), if lo { pv } else { f64::INFINITY }, keep);
                        }
                    }
                    none
                })
                .collect();
            res.sort_by(|p, q| p.4.total_cmp(&q.4));
            for (a, c, b, l, _, _) in &res {
                println!("  {sl}#{a} ({:.2}) cut t{c} -> {tl}#{b} ({:.2}): {l}", srcs[*a].value, tgts[*b].value);
            }
            // `sdump NAME`: the 10 fastest spliced flights (unpolished) as a library, for plots
            if let Some(n) = args.iter().position(|a| a == "sdump").and_then(|i| args.get(i + 1)) {
                let mut kept: Vec<&(f64, Vec<U>)> = res.iter().filter_map(|r| r.5.as_ref()).collect();
                kept.sort_by(|p, q| p.0.total_cmp(&q.0));
                let flights: Vec<LibFlight> = kept
                    .iter()
                    .take(10)
                    .map(|(v, u)| {
                        let mut xs = vec![r.x[0]];
                        for c in u {
                            xs.push(step(&Generic::default(), xs.last().unwrap(), *c).0);
                        }
                        LibFlight { value: *v, x: xs, u: u.clone(), carry: None, owed: None, changed: None }
                    })
                    .collect();
                let p = dir.join(format!("runs/beam/library/{n}.json"));
                std::fs::write(&p, serde_json::to_string(&Library { from, flights }).map_err(|e| e.to_string())?).map_err(|e| e.to_string())?;
                println!("stitch: wrote {}", p.display());
            }
            return Ok(());
        }
        // `libcheck`: each of the best flights' controls rolled from its start: how far off its stored states, and
        // its worst clearance, then stop
        if args.iter().any(|a| a == "libcheck") {
            let mut ix: Vec<usize> = (0..lib.len()).collect();
            ix.sort_by(|&a, &b| lib[a].value.total_cmp(&lib[b].value));
            for &i in ix.iter().take(5) {
                let f = &lib[i];
                let mut x = f.x[0];
                let (mut dev, mut at, mut worst, mut wat) = (0.0f64, 0usize, f64::INFINITY, 0usize);
                for (k, c) in f.u.iter().enumerate() {
                    let nx = step(&Generic::default(), &x, *c).0;
                    let cl = walls.clearance([x[0], x[1], x[2]], [nx[0], nx[1], nx[2]]).0;
                    if cl < worst {
                        worst = cl;
                        wat = k;
                    }
                    x = nx;
                    if k + 1 < f.x.len() {
                        let d = (0..3).map(|j| (x[j] - f.x[k + 1][j]).abs()).fold(0.0, f64::max);
                        if d > dev {
                            dev = d;
                            at = k + 1;
                        }
                    }
                }
                let pb = problem(f.u.len() + 60);
                let srv = Problem { opts: Opts { server: true, ..pb.opts.clone() }, ..pb.clone() };
                println!(
                    "libcheck: {:.2}, {} controls, {} states: rolled off its states by {dev:.2e} (t{at}); the solver's worst {:.4}, with server legs {:.4}, value {:.2}, feasible {} (one leg's box {worst:.3} at t{wat})",
                    f.value,
                    f.u.len(),
                    f.x.len(),
                    pb.worst(&f.x, &f.u),
                    srv.worst(&f.x, &f.u),
                    pb.value(&f.x),
                    pb.feasible(&DPlan { u: f.u.clone(), x: f.x.clone() })
                );
            }
            return Ok(());
        }
        // `relax`: the library polished under chords first, dropping any that won't clear. why? flights polished under
        // the L clip by chords somewhere (every whole flight read -0.53 to -0.56, 2026-12-10), so none was ever kept
        if dopts.relax.is_some() {
            let t0 = Instant::now();
            let before = lib.iter().map(|f| f.value).fold(f64::INFINITY, f64::min);
            lib = lib
                .par_iter()
                .filter_map(|f| {
                    let pb = problem(f.u.len() + 60);
                    let sol = polish(&pb, &f.u);
                    let ok = Problem { opts: Opts { margin: MARGIN - LOOSE, ..pb.opts.clone() }, ..pb.clone() }.feasible(&sol.plan);
                    ok.then(|| LibFlight { value: pb.value(&sol.plan.x), x: sol.plan.x, u: sol.plan.u, carry: None, owed: None, changed: None })
                })
                .collect();
            println!(
                "relax: the library polished under chords: {} of {} kept, best {before:.2} -> {:.2} ({:.0}s)",
                lib.len(),
                libs.len(),
                lib.iter().map(|f| f.value).fold(f64::INFINITY, f64::min),
                t0.elapsed().as_secs_f64()
            );
            if lib.is_empty() {
                return Err("relax: no library flight clears by chords".into());
            }
        }
        // `with527`: the 527's controls, polished, as one more library flight (for experiments only). why? to ask
        // whether segments can find or keep its way at all
        let i527 = args.iter().any(|a| a == "with527").then(|| {
            let pb = problem(end + 60);
            let sol = polish(&pb, &r.u[..end + 2]);
            lib.push(LibFlight { value: pb.value(&sol.plan.x), x: sol.plan.x, u: sol.plan.u, carry: None, owed: None, changed: None });
            println!("with527: the 527 is flight {}, {:.2}", lib.len() - 1, lib.last().unwrap().value);
            // `hide527`: out of the tables and rejoins (no value), so it biases nothing; only a start to branch off
            // and the line `segdiag` compares with. Only for one round: rounds drop flights with no value
            if args.iter().any(|a| a == "hide527") {
                lib.last_mut().unwrap().value = f64::INFINITY;
            }
            lib.len() - 1
        });
        // `pref527`: every `paths` path is the 527's own positions, from its place nearest the branch to its place
        // nearest the aim (then the aimed flight's tail as usual), not a voxel path. why? to ask whether pursuit
        // flies a line it is handed that the voxel paths never sample (the 527's wider, faster turns, 2026-12-11)
        let pbump = args.iter().any(|a| a == "pbump");
        let pair = |k: &str, d: (f64, f64)| -> (f64, f64) { args.iter().position(|a| a == k).and_then(|i| args.get(i + 1)).and_then(|v| { let (a, b) = v.split_once(',')?; Some((a.parse().ok()?, b.parse().ok()?)) }).unwrap_or(d) };
        let bamp = pair("bamp", (0.2, 3.0));
        let bwid = pair("bwid", (6.0, 40.0));
        let ref527: Option<Vec<X>> = args.iter().any(|a| a == "pref527").then(|| {
            let pb = problem(end + 60);
            polish(&pb, &r.u[..end + 2]).plan.x
        });
        // `branch F,A`: every round branches off flight F at tick A
        let forced: Option<(usize, usize)> = args.iter().position(|a| a == "branch").map(|i| {
            let v: Vec<usize> = args[i + 1].split(',').map(|q| q.parse().expect("branch F,A")).collect();
            (v[0], v[1])
        });
        let seglen = get("seglen", 60.0) as usize;
        let minseg = get("minseg", 8.0) as usize;
        let rejoin = get("rejoin", 0.5);
        let rpos = get("rpos", 0.5);
        let rcos = get("rang", 5.0).to_radians().cos();
        let slower = get("slower", 0.02);
        let smax = get("smax", 0.4);
        let credit = get("credit", 30.0);
        let n_st = get("stitch", 16.0) as usize;
        let stapart = get("stapart", 0.1);
        let npol = get("npol", 4.0) as usize;
        let fwidth = get("fwidth", 64.0) as usize;
        let ftube = get("ftube", 1.0).min(tube);
        // `suffix shift` (default), `follow` or `seam` (the old: needs `exactjoin`); `exactjoin`: rejoin within
        // `rejoin` of a state, ending the flight there
        let mode = args.iter().position(|a| a == "suffix").and_then(|i| args.get(i + 1)).map_or("shift", |v| v.as_str());
        let chainh = get("chainh", 20.0) as usize;
        let vtol = get("vtol", 0.03);
        let chaindir = args.iter().any(|a| a == "chaindir");
        let dirscale = get("dirscale", 1.0);
        // the least shift a chain's window may land at; below, the chain is stuck. why 0? a chain landing behind
        // the flight it follows loses time window by window (from the 527's t16: -1, -3, -3, -3, to 1.02 b/t)
        let ckmin = get("ckmin", 0.0) as i64;
        // `suffix grow`: a stuck chain backs up `backup` ticks and beams again from there (width `subwidth`, its
        // best `subpick` distinct rejoins), to depth `gdepth`, for the `nrec` best rejoins of each beam
        let backup = get("backup", 8.0) as usize;
        let subwidth = get("subwidth", 1000.0) as usize;
        let subpick = get("subpick", 4.0) as usize;
        let gdepth = get("gdepth", 2.0) as usize;
        let nrec = get("nrec", 2.0) as usize;
        // a sub-beam's least ticks before it may rejoin. why? it starts where a chain got stuck, and rejoining at
        // once (8-9 ticks in) stuck again at the same place (2026-12-08)
        let subminseg = get("subminseg", 30.0) as usize;
        let subseglen = get("subseglen", 150.0) as usize;
        let follow = !args.iter().any(|a| a == "exactjoin");
        // why `seam` 60 and `kmin` -15? a 30-tick seam can't shed a faster rejoin's speed at any shift; with `cut`,
        // how far behind a seam may land is set by the flights it was made from, `kmin` only bounds it (2026-12-08)
        let (kmin, kmax) = (get("kmin", -15.0) as i64, get("kmax", 6.0) as i64);
        let fmin = args.iter().position(|a| a == "fscore").and_then(|i| args.get(i + 1)).is_some_and(|v| v == "min");
        let wd = get("wd", 10.0);
        let fpen = get("fpen", 4.0);
        let libmax = get("libmax", 1000.0) as usize;
        let ntab = get("ntab", 40.0) as usize;
        let sep = get("apart", 0.3);
        let temp = get("temp", 1.0);
        let seam = get("seam", 60.0) as usize;
        // `carry P`: with chance P a round branches off a flight whose segment rejoined faster (by `cgain` b/t)
        // than the flight it rejoined, `cback` ticks or fewer before that rejoin, each such flight at most `cuses`
        // times. why? the seam then bleeds the speed, but a later round from inside the segment might carry it further
        // before bleeding it again; it added nothing measurable (2026-12-08)
        // `cut` (default; `nocut`): keep a flight only if better than a library flight it was made from (the one it branched off or
        // the one it rejoined), and seam no further behind than could be. why? the library's worst should go to a
        // better flight, not to one seamed far behind; those never beat their parent, and no best came from one
        // (2026-12-08)
        let cut = !args.iter().any(|a| a == "nocut");
        let seamprobe = args.iter().any(|a| a == "seamprobe");
        // `seamloose`: the shifted seam solved at the library's margin, not the full one
        let seam_margin = if args.iter().any(|a| a == "seamloose") { MARGIN - LOOSE } else { MARGIN };
        // `pursue W`: the seam's first guess flown in `W`-tick windows, each solved to land on the rejoined flight's
        // state at the matching tick, from the state the last left (0: its controls replayed). why? replayed from
        // a rejoin up to `rpos` off, the rejoined flight's controls ran into walls in the dive's pull-out, and the
        // seam's solve didn't get back out (2026-12-08)
        let pursue = get("pursue", 0.0) as usize;
        let bsig = get("bsig", 0.5);
        let xaim = get("xaim", 0.0);
        let xm = get("xtop", 24.0) as usize;
        let xnear = get("xnear", 1.0);
        let xtemp = get("xtemp", 0.5);
        let xgmin = get("xgmin", 0.3);
        let xwin: (usize, usize) = args.iter().position(|a| a == "xwin").and_then(|i| args.get(i + 1)).and_then(|v| {
            let (a, b) = v.split_once(',')?;
            Some((a.parse().ok()?, b.parse().ok()?))
        }).unwrap_or((60, 20));
        let mut xnote = String::new();
        let xpair: Option<(usize, usize)> = args.iter().position(|a| a == "xpair").and_then(|i| args.get(i + 1)).and_then(|v| {
            let (a, b) = v.split_once(',')?;
            Some((a.parse().ok()?, b.parse().ok()?))
        });
        let bwin: Option<(usize, usize)> = args.iter().position(|a| a == "bwin").and_then(|i| args.get(i + 1)).and_then(|v| {
            let (a, b) = v.split_once(',')?;
            Some((a.parse().ok()?, b.parse().ok()?))
        });
        let bmin = get("bmin", 0.05);
        let bpen = get("bpen", 0.0);
        let bcredit = get("bcredit", 0.0);
        let bk = get("bk", 16.0) as usize;
        let brad = get("brad", 4.0) as i32;
        let bpd = get("bpd", 2.0);
        let btemp = get("btemp", 0.5);
        // `evict` (default with `cut`; `noevict`): a kept flight takes the place of the worse library flight it beat, not the
        // library's worst. why? for diversity: it replaces its own family, not some other (the user's idea)
        let evict = cut && !args.iter().any(|a| a == "noevict");
        // `recent P`: with chance P a round branches where the library changed lately: a flight weighted by
        // `exp(-(rounds since) / rtau)` and by value as usual, a tick in the ticks its round changed, from `rpad`
        // ticks before. why? a change was kept for a reason, improving something, so its ticks are where more is
        // likely (the user's idea, 2026-12-08)
        let precent = get("recent", 0.0);
        let rtau = get("rtau", 5.0);
        let rpad = get("rpad", 10.0) as usize;
        let pcarry = get("carry", 0.0);
        let cgain = get("cgain", 0.02);
        let cback = get("cback", 15.0) as usize;
        let cuses = get("cuses", 3.0) as u32;
        // `paths N` (see where it's used) and its path's knobs: `vcell` blocks a voxel, `pclear` the clearance a
        // free voxel needs, `ppad` the search box's growth, `pamp` and `pscale` the noise, `pclimb` a block
        // climbed, `pmaxexp` cells expanded at most; the pursuit's controls (`pleads` degrees off the heading,
        // `ppitches`), lookaheads `pahead`, `pcross`, `phit`
        let npaths = get("paths", 0.0) as usize;
        let list = |k: &str, d: &str| -> Vec<f64> {
            let v = args.iter().position(|a| a == k).and_then(|i| args.get(i + 1)).map_or(d, |v| v.as_str());
            v.split(',').map(|q| q.parse().expect("a list of numbers")).collect()
        };
        let popts = paths::PathOpts {
            h: get("vcell", 0.5),
            clear: get("pclear", 0.05),
            pad: get("ppad", 12.0),
            amp: get("pamp", 2.0),
            climb: get("pclimb", 2.0),
            max_exp: get("pmaxexp", 3e6) as usize,
        };
        let pscale = get("pscale", 4.0);
        let (plo, phi) = (get("plo", 20.0) as usize, get("phi", 80.0) as usize);
        let ptail = get("ptail", 30.0) as usize;
        let pleads = list("pleads", "-180,-150,-110,-70,-40,-20,-10,-5,-2,0,2,5,10,20,40,70,110,150");
        let ppitches = list("ppitches", "-60,-40,-25,-12,-4,0,6,15,28,45,65,80,90");
        let paheads: Vec<usize> = list("pahead", "6,10,16").into_iter().map(|v| v as usize).collect();
        let pcrosses = list("pcross", "0.3,1");
        let phit = get("phit", 4.0);
        let pearly = get("pearly", 4.0);
        let pspeed = get("pspeed", 0.0);
        let pcap = get("pcap", (phi + ptail + 20) as f64) as usize;
        // `pjoin seam` (default) or `dir` (rejoin by `join_dir` from the pursuit, then the round's suffix);
        // `pnear`, `pkmin`, `pkmax`: see the seams
        // `pjoin gate`: see `gate_of`; `gfam`, `gwin` its family's reach and window; `gslack` how far behind the
        // flights it was made from a crossing may be and still get a suffix (its speed may make it up)
        let pjoin = args.iter().position(|a| a == "pjoin").and_then(|i| args.get(i + 1)).map_or("seam", |v| v.as_str());
        let pgate = pjoin == "gate";
        let pseam = pjoin == "seam" || pgate;
        let gfam = get("gfam", 2.0);
        let gwin = get("gwin", 3.0);
        let gslack = get("gslack", 3.0);
        let gstep = get("gstep", 30.0) as usize;
        let gtab = args.iter().any(|a| a == "gtable");
        let gval_knn = args.iter().position(|a| a == "gval").and_then(|i| args.get(i + 1)).is_some_and(|v| v == "knn");
        let gdv = get("gdv", 0.15);
        let gtabdebug = args.iter().any(|a| a == "gtabdebug");
        let pnear = get("pnear", 1.5);
        let (pkmin, pkmax) = (get("pkmin", -20.0) as i64, get("pkmax", 20.0) as i64);
        let pathdump = args.iter().any(|a| a == "pathdump");
        let mut rng = (get("seed", 1.0) as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
        let mut rand = move || {
            rng ^= rng << 13;
            rng ^= rng >> 7;
            rng ^= rng << 17;
            (rng >> 11) as f64 / (1u64 << 53) as f64
        };
        let loose_ok = |pb: &Problem, plan: &DPlan| {
            Problem {
                opts: Opts {
                    margin: MARGIN - LOOSE,
                    ..pb.opts.clone()
                },
                ..pb.clone()
            }
            .feasible(plan)
        };
        let looks_from = |us: &[U], xs: &[X], near0: f64| -> Vec<[f64; 2]> {
            let mut near = near0;
            us.iter()
                .zip(xs)
                .map(|(u, x)| {
                    let (inp, yaw) = input_at(x, u, near);
                    near = yaw;
                    [yaw, inp.pitch as f64]
                })
                .collect()
        };
        let ckpt = get("ckpt", 0.0) as usize;
        let save = |lib: &[LibFlight]| -> Result<(), String> {
            std::fs::create_dir_all(dir.join("runs/beam/library")).map_err(|e| e.to_string())?;
            let mut v = lib.to_vec();
            v.sort_by(|a, b| a.value.total_cmp(&b.value));
            std::fs::write(
                dir.join(format!("runs/beam/library/{name}.json")),
                serde_json::to_string(&Library { from, flights: v }).map_err(|e| e.to_string())?,
            )
            .map_err(|e| e.to_string())
        };
        let speed = |x: &X| (x[3] * x[3] + x[4] * x[4] + x[5] * x[5]).sqrt();
        let mut so = beam_opts(args, [0.0, 0.0]);
        so.finish_phase = last;
        so.cap = seglen;
        so.past_first = seglen;
        // segments and suffixes at the margin the library is kept at. why? a flight kept at the loose margin may
        // pass nearer a wall than the full one, and a branch there had no child at all (2026-12-08)
        so.margin = MARGIN - LOOSE;
        let t_all = Instant::now();
        println!("seg: {} flights, best {:.2}", lib.len(), lib.iter().map(|f| f.value).fold(f64::INFINITY, f64::min));
        // `late`: (round, generations owed, gain over what was owed, a new best); `n_owed`: (round, rejoin's speed gain)
        let mut late: Vec<(usize, u32, f64, bool)> = Vec::new();
        let mut n_owed: Vec<(usize, f64)> = Vec::new();
        // `respawn T,K`: the first round's K best kept at tick T (0.3 blocks apart), each the start of a round of its
        // own (in the rounds after), as a stand-in library flight (its controls to T, then the nearest library
        // flight's) with no value. why? to judge the flights the score likes by real finishes from them, not by
        // their lineage in one beam (the user's idea, 2026-12-08)
        let respawn: Option<(usize, usize)> = args.iter().position(|q| q == "respawn").map(|i| {
            let v: Vec<usize> = args[i + 1].split(',').map(|q| q.parse().expect("respawn T,K")).collect();
            (v[0], v[1])
        });
        // `tables N`: rounds of path segments solved gate to gate against value tables by real solves, as the old
        // routes did (`routes.rs`): gates drawn at random along the library's best flight every `rtspace` ticks
        // (each `rtjit` either way), across the world axis nearest the family's heading, windows `gwin`; each
        // gate's table filled backward from the finish, every cell (3 nodes a free axis, the family's mean
        // velocity `gdv` each way, `tau` 0 and 1) solved to the next gate's table from the pursuit and the controls
        // of the `rtlines` best flights through both, then `rtsweeps` sweeps reseeding a cell from its 2 best
        // neighbors; a cell nothing reached reads its best neighbor plus 6 ticks. Rebuilt every `rtevery` rounds.
        // why real solves? tables read off the library either pinned every crossing to the family or were planes
        // with cliffs (2026-12-10)
        let rtables = args.iter().any(|a| a == "tables");
        let (rtspace, rtjit) = (get("rtspace", 30.0) as usize, get("rtjit", 8.0));
        let rtlines = get("rtlines", 3.0) as usize;
        let rtsweeps = get("rtsweeps", 1.0) as usize;
        let rtevery = get("rtevery", 20.0) as usize;
        let rtahead = get("rtahead", 3.0) as usize;
        let rtreal = !args.iter().any(|a| a == "rtread");
        let rtk = get("rtk", 3.0) as usize;
        let rtdebug = args.iter().position(|a| a == "rtdebug").and_then(|i| args.get(i + 1)).and_then(|v| v.parse::<usize>().ok());
        let rtfam = args.iter().position(|a| a == "rtcenter").and_then(|i| args.get(i + 1)).is_some_and(|v| v == "fam");
        let tcands: Vec<U> = pleads.iter().flat_map(|&l| ppitches.iter().map(move |&p| [l.to_radians(), p.to_radians()])).collect();
        let build_tables = |lib: &[LibFlight], jit: &[f64]| -> Vec<TGate> {
            let t0 = Instant::now();
            let bi = (0..lib.len()).min_by(|&i, &j| lib[i].value.total_cmp(&lib[j].value)).unwrap();
            let best = &lib[bi];
            let ph_of = |x: &[X]| -> Vec<u8> {
                let mut v = vec![0u8];
                for t in 1..x.len() {
                    v.push(advance(&x[t - 1], &x[t], v[t - 1]));
                }
                v
            };
            let phs: Vec<Vec<u8>> = lib.iter().map(|f| ph_of(&f.x)).collect();
            let mut ticks = Vec::new();
            let mut t = rtspace / 2;
            let mut ji = 0;
            while t + 20 < best.u.len() {
                ticks.push(t);
                let j = jit.get(ji).copied().unwrap_or(0.5);
                ji += 1;
                t += (rtspace as f64 + rtjit * (2.0 * j - 1.0)).max(5.0) as usize;
            }
            let mut gates: Vec<TGate> = ticks
                .iter()
                .map(|&t| {
                    let s = best.x[t];
                    let p = [s[0], s[1], s[2]];
                    let (mut mv, mut cnt) = ([0.0; 3], 0.0);
                    for (fi, f) in lib.iter().enumerate() {
                        for (k, q) in f.x.iter().enumerate() {
                            if phs[fi][k] == phs[bi][t] && paths::dist(&p, &[q[0], q[1], q[2]]) <= gfam {
                                for i in 0..3 {
                                    mv[i] += q[3 + i];
                                }
                                cnt += 1.0;
                            }
                        }
                    }
                    let fam = if cnt > 0.0 { mv.map(|c| c / cnt) } else { [s[3], s[4], s[5]] };
                    let ax = (0..3).max_by(|&i, &j| fam[i].abs().total_cmp(&fam[j].abs())).unwrap();
                    // the velocity nodes about the best flight's own velocity there (`rtcenter fam`: the family's
                    // mean). why? centered on the family's, no cell started from the best flight's crossing, and the
                    // tables read it worse gate by gate back from the finish, 4.6 ticks by the first (2026-12-10);
                    // the old tables' middle cell was the reference's own crossing
                    let mv = if rtfam { fam } else { [s[3], s[4], s[5]] };
                    let sign = fam[ax].signum();
                    let g0 = Gate { axis: ax, sign, at: sign * p[ax] - 1e-6, lo: [0.0; 2], hi: [0.0; 2] };
                    let f = g0.free();
                    let gate = Gate { lo: [p[f[0]] - gwin, p[f[1]] - gwin], hi: [p[f[0]] + gwin, p[f[1]] + gwin], ..g0 };
                    let nodes: [Vec<f64>; etas::solve::gate::AXES] = [
                        vec![p[f[0]] - gwin, p[f[0]], p[f[0]] + gwin],
                        vec![p[f[1]] - gwin, p[f[1]], p[f[1]] + gwin],
                        vec![mv[0] - gdv, mv[0], mv[0] + gdv],
                        vec![mv[1] - gdv, mv[1], mv[1] + gdv],
                        vec![mv[2] - gdv, mv[2], mv[2] + gdv],
                        vec![0.0, 1.0],
                    ];
                    let n = etas::solve::gate::ValueTable::cells(&nodes).len();
                    TGate { gate: gate.clone(), point: p, table: Arc::new(etas::solve::gate::ValueTable { gate, nodes, values: vec![0.0; n] }), plans: vec![None; n] }
                })
                .collect();
            // each flight's crossings, to draw guesses from
            let cross: Vec<Vec<Option<usize>>> = lib.iter().map(|f| crossings(&gates, &f.x)).collect();
            let mut by_v: Vec<usize> = (0..lib.len()).collect();
            by_v.sort_by(|&i, &j| lib[i].value.total_cmp(&lib[j].value));
            let ng = gates.len();
            // gates dropped are marked, not removed, so indices stay those of `cross`; `nx` is the next one kept
            let mut alive = vec![true; ng];
            for gi in (0..ng).rev() {
                let tg = Instant::now();
                let nx = (gi + 1..ng).find(|&j| alive[j]);
                let next: Option<Arc<etas::solve::gate::ValueTable>> = nx.map(|j| gates[j].table.clone());
                // the lines of the best flights through this gate and the next (or the finish)
                let lines: Vec<(Vec<[f64; 3]>, Vec<U>, usize)> = by_v
                    .iter()
                    .filter_map(|&f| {
                        let c0 = cross[f][gi]?;
                        let c1 = match nx { Some(j) => cross[f][j]?, None => lib[f].u.len() };
                        (c1 > c0).then(|| {
                            let end = (c1 + 12).min(lib[f].x.len());
                            (lib[f].x[c0..end].iter().map(|q| [q[0], q[1], q[2]]).collect(), lib[f].u[c0..c1.min(lib[f].u.len())].to_vec(), c1 - c0)
                        })
                    })
                    .take(rtlines)
                    .collect();
                if lines.is_empty() {
                    println!("tables: gate {gi} (t{}): no library flight through it and the next; dropped", ticks[gi]);
                    alive[gi] = false;
                    continue;
                }
                let span = lines.iter().map(|l| l.2).max().unwrap();
                let goal = match &next {
                    Some(tb) => Goal::Table { table: tb.clone(), cap: span + 40, time_weight: 1.0 },
                    None => gate_goal(&fin, span + 60),
                };
                let tb = &gates[gi].table;
                let gate = tb.gate.clone();
                let nodes = tb.nodes.clone();
                let cells = etas::solve::gate::ValueTable::cells(&nodes);
                let coords = |c: &[usize; etas::solve::gate::AXES]| -> [f64; etas::solve::gate::AXES] { std::array::from_fn(|a| nodes[a][c[a]]) };
                let solve = |x0: X, u: &[U]| -> Option<(f64, Vec<U>)> {
                    if u.is_empty() {
                        return None;
                    }
                    let pb = Problem {
                        kernel: Generic::default(),
                        walls: &walls,
                        x0,
                        goal: goal.clone(),
                        opts: Opts { tol: 1e-6, margin: MARGIN, rate: Rate::new(0.0, DELTA), ..dopts.clone() },
                    };
                    let sol = pb.solve(u);
                    let ok = sol.feasible || Problem { opts: Opts { margin: MARGIN - LOOSE, ..pb.opts.clone() }, ..pb.clone() }.feasible(&sol.plan);
                    ok.then(|| (pb.value(&sol.plan.x), sol.plan.u))
                };
                let walled = |x0: &X| walls.clearance([x0[0], x0[1], x0[2]], [x0[0], x0[1], x0[2]]).0 < MARGIN;
                // every solved stretch of each cell, best read first: `rtreal` completes the `rtk` best for real
                let mut alts: Vec<Vec<(f64, Vec<U>)>> = cells
                    .par_iter()
                    .map(|c| {
                        let k = coords(c);
                        let x0 = gate.state(&k);
                        if walled(&x0) {
                            return Vec::new();
                        }
                        let mut v: Vec<(f64, Vec<U>)> = lines
                            .iter()
                            .flat_map(|(line, u, n)| {
                                let pu = paths::follow(&walls, &x0, &paths::resample(line, 0.25), &tcands, 10, 1.0, phit, 0.0, MARGIN - LOOSE, n + 10).0;
                                [pu, u.clone()]
                            })
                            .filter_map(|u| solve(x0, &u))
                            .map(|(v, u)| (v + k[5], u))
                            .collect();
                        v.sort_by(|a, b| a.0.total_cmp(&b.0));
                        v
                    })
                    .collect();
                let mut got: Vec<Option<(f64, Vec<U>)>> = alts.iter().map(|v| v.first().cloned()).collect();
                let n1 = got.iter().flatten().count();
                let idx = |c: &[usize; etas::solve::gate::AXES]| etas::solve::gate::ValueTable::index(&nodes, c);
                let neighbors = |c: &[usize; etas::solve::gate::AXES]| -> Vec<usize> {
                    let mut out = Vec::new();
                    for a in 0..etas::solve::gate::AXES {
                        for d in [-1i64, 1] {
                            let j = c[a] as i64 + d;
                            if j >= 0 && (j as usize) < nodes[a].len() {
                                let mut n = *c;
                                n[a] = j as usize;
                                out.push(idx(&n));
                            }
                        }
                    }
                    out
                };
                let mut n2 = 0;
                for _ in 0..rtsweeps {
                    let improved: Vec<(usize, f64, Vec<U>)> = cells
                        .par_iter()
                        .enumerate()
                        .filter_map(|(ci, c)| {
                            let k = coords(c);
                            let x0 = gate.state(&k);
                            if walled(&x0) {
                                return None;
                            }
                            let own = got[ci].as_ref().map_or(f64::INFINITY, |g| g.0);
                            let mut near: Vec<(f64, &Vec<U>)> = neighbors(c).into_iter().filter_map(|n| got[n].as_ref().map(|g| (g.0, &g.1))).filter(|g| g.0 < own - 0.01).collect();
                            near.sort_by(|a, b| a.0.total_cmp(&b.0));
                            near.truncate(2);
                            let best = near.iter().filter_map(|(_, u)| solve(x0, u)).min_by(|a, b| a.0.total_cmp(&b.0))?;
                            let v = best.0 + k[5];
                            (v < own - 1e-6).then_some((ci, v, best.1))
                        })
                        .collect();
                    n2 += improved.len();
                    for (ci, v, u) in improved {
                        got[ci] = Some((v, u.clone()));
                        alts[ci].insert(0, (v, u));
                    }
                }
                // `rtreal` (default; `rtread` for the table's read): each solved cell's value is a whole flight's,
                // its stretch then on gate by gate to the finish, each stretch solved against the next gate's table
                // from that table's nearest cell's plan, timed for real. why? a value that is the stretch plus the
                // next table's read carries that table's errors back into every gate before it: +1.9 ticks from
                // one stretch that didn't recover the best flight's (2026-12-10; the user's idea)
                let mut n_real = (0, 0);
                if rtreal {
                    if let Some(j1) = nx {
                        let chain: Vec<usize> = (j1..ng).filter(|&j| alive[j]).collect();
                        let gates_r = &gates;
                        // a stretch `u` from cell `c`, then on gate by gate to the finish: its real ticks from the cell
                        let complete = |c: &[usize; etas::solve::gate::AXES], u: &Vec<U>| -> Option<(f64, Vec<U>)> {
                            let k = coords(c);
                            let mut x = gate.state(&k);
                            for q in u {
                                x = step(&Generic::default(), &x, *q).0;
                            }
                            let mut total = k[5] + u.len() as f64;
                            for (m, &j) in chain.iter().enumerate() {
                                let tg = &gates_r[j];
                                let last = m + 1 == chain.len();
                                // guesses: the nearest cell's plan, and pursuit of the best flight's line to the next
                                // gate. why both? from the cell's plan alone, the share completed fell gate by gate
                                // back from the finish to none (2026-12-10)
                                let mut guesses: Vec<Vec<U>> = tg.plans[nearest_cell(&tg.table, &x)].iter().cloned().collect();
                                if let Some(c0) = cross[bi][j] {
                                    let c1 = if last { best.x.len() } else { cross[bi][chain[m + 1]].map_or(c0 + 40, |c| c + 12).min(best.x.len()) };
                                    let line: Vec<[f64; 3]> = best.x[c0.saturating_sub(2)..c1].iter().map(|q| [q[0], q[1], q[2]]).collect();
                                    guesses.push(paths::follow(&walls, &x, &paths::resample(&line, 0.25), &tcands, 10, 1.0, phit, 0.0, MARGIN - LOOSE, c1 - c0 + 10).0);
                                }
                                let (_, pb, sol) = guesses
                                    .iter()
                                    .filter(|g| !g.is_empty())
                                    .filter_map(|guess| {
                                        let goal = if last { gate_goal(&fin, guess.len() + 60) } else { Goal::Table { table: gates_r[chain[m + 1]].table.clone(), cap: guess.len() + 40, time_weight: 1.0 } };
                                        let pb = Problem {
                                            kernel: Generic::default(),
                                            walls: &walls,
                                            x0: x,
                                            goal,
                                            opts: Opts { tol: 1e-6, margin: MARGIN, rate: Rate::new(0.0, DELTA), ..dopts.clone() },
                                        };
                                        let sol = pb.solve(guess);
                                        let ok = sol.feasible || Problem { opts: Opts { margin: MARGIN - LOOSE, ..pb.opts.clone() }, ..pb.clone() }.feasible(&sol.plan);
                                        ok.then(|| (pb.value(&sol.plan.x), pb, sol))
                                    })
                                    .min_by(|a, b| a.0.total_cmp(&b.0))?;
                                if last {
                                    total += pb.value(&sol.plan.x);
                                } else {
                                    total += sol.plan.u.len() as f64;
                                    x = *sol.plan.x.last().unwrap();
                                }
                            }
                            Some((total, u.clone()))
                        };
                        // the `rtk` best-reading stretches of each cell completed, the best real one kept. why not
                        // only the best-reading? a stretch the next table reads well can complete badly, and the
                        // tables read the best flight 7-11 ticks worse at the first gates even from its own crossing
                        // (2026-12-10)
                        let real: Vec<Option<(f64, Vec<U>)>> = cells
                            .par_iter()
                            .enumerate()
                            .map(|(ci, c)| alts[ci].iter().take(rtk).filter_map(|(_, u)| complete(c, u)).min_by(|a, b| a.0.total_cmp(&b.0)))
                            .collect();
                        // `rtdebug G`: at gate G, the cell nearest the best flight's crossing: each stretch's read and
                        // its real completion
                        if rtdebug == Some(gi) {
                            if let Some(c) = cross[bi][gi] {
                                let ci = nearest_cell(&gates[gi].table, &best.x[c]);
                                let own = best.value - c as f64;
                                println!("tables: debug gate {gi}: the best flight's cell {ci} (its own {own:.2} to go from t{c}), {} stretches:", alts[ci].len());
                                for (v, u) in alts[ci].iter().take(rtk.max(6)) {
                                    let r = complete(&cells[ci], u);
                                    println!("  reads {v:.2} over {} ticks; completed {}", u.len(), r.map_or("-".to_string(), |r| format!("{:.2}", r.0)));
                                }
                            }
                        }
                        n_real = (got.iter().flatten().count(), real.iter().flatten().count());
                        got = real;
                    }
                }
                let mut values: Vec<f64> = got.iter().map(|g| g.as_ref().map_or(f64::INFINITY, |g| g.0)).collect();
                for _ in 0..cells.len() {
                    let mut nx = values.clone();
                    for (ci, c) in cells.iter().enumerate() {
                        let b = neighbors(c).iter().map(|&n| values[n]).fold(f64::INFINITY, f64::min) + 6.0;
                        nx[ci] = nx[ci].min(b);
                    }
                    if nx == values {
                        break;
                    }
                    values = nx;
                }
                if values.iter().any(|v| !v.is_finite()) {
                    println!("tables: gate {gi} (t{}): no cell reached the next; dropped", ticks[gi]);
                    alive[gi] = false;
                    continue;
                }
                let mid = values[idx(&[1, 1, 1, 1, 1, 0])];
                let own = cross[bi][gi].map_or(f64::NAN, |c| best.value - c as f64);
                println!(
                    "tables: gate {gi} (t{}, axis {}{}): {n1} of {} cells solved, {n2} improved by neighbors, {} of {} completed for real; middle {mid:.2} (the best flight's own {own:.2}), {:.2}..{:.2} ({:.0}s)",
                    ticks[gi],
                    gate.axis,
                    if gate.sign > 0.0 { "+" } else { "-" },
                    cells.len(),
                    n_real.1,
                    n_real.0,
                    values.iter().copied().fold(f64::INFINITY, f64::min),
                    values.iter().copied().fold(f64::NEG_INFINITY, f64::max),
                    tg.elapsed().as_secs_f64()
                );
                gates[gi].plans = got.into_iter().map(|g| g.map(|g| g.1)).collect();
                gates[gi].table = Arc::new(etas::solve::gate::ValueTable { gate, nodes, values });
            }
            let mut k = 0;
            gates.retain(|_| {
                k += 1;
                alive[k - 1]
            });
            // the best flight against the tables: where it crosses each gate, what the table reads there (and the
            // cell nearest, and how far outside the nodes it is, in node steps) against its own ticks to go
            let bc = crossings(&gates, &best.x);
            for (j, tg) in gates.iter().enumerate() {
                let Some(c) = bc[j] else {
                    println!("tables: gate {j}: the best flight doesn't cross it");
                    continue;
                };
                let x = best.x[c];
                let g = &tg.table.gate;
                let past = g.sign * x[g.axis] - g.at;
                let rate = (g.sign * x[3 + g.axis]).max(0.05);
                let tau = past / rate;
                let co = g.coords(&x, tau);
                let read = tg.table.read(&co) + 0.0;
                let own = best.value - c as f64 + tau;
                let out: Vec<String> = (0..5)
                    .map(|a| {
                        let nd = &tg.table.nodes[a];
                        let step = (nd[1] - nd[0]).abs();
                        format!("{:+.1}", (co[a] - nd[1]) / step)
                    })
                    .collect();
                let ci = nearest_cell(&tg.table, &x);
                println!(
                    "tables: gate {j}: the best flight crosses at t{c}, reads {read:.2} against its own {own:.2} ({:+.2}); nearest cell {:.2}{}; off the middle in node steps {}",
                    read - own,
                    tg.table.values[ci],
                    if tg.plans[ci].is_some() { "" } else { " (filled)" },
                    out.join(" ")
                );
            }
            println!("tables: {} gates in {:.0}s", gates.len(), t0.elapsed().as_secs_f64());
            gates
        };
        let mut tgates: Vec<TGate> = Vec::new();
        let mut pending: Vec<(Vec<U>, usize, String, [f64; 4])> = Vec::new();
        for it in 0..seg_iters {
            let t_it = Instant::now();
            if rtables && it % rtevery.max(1) == 0 {
                let jit: Vec<f64> = (0..64).map(|_| rand()).collect();
                let lib_ok: Vec<LibFlight> = lib.iter().filter(|f| f.value.is_finite()).cloned().collect();
                tgates = build_tables(&lib_ok, &jit);
            }
            let mut force_now: Option<(usize, usize)> = None;
            let mut label_now = String::new();
            let mut look_now: Option<[f64; 4]> = None;
            if !pending.is_empty() {
                let (u, tk, lab, lo) = pending.remove(0);
                look_now = Some(lo);
                let mut x = vec![r.x[0]];
                for c in &u {
                    x.push(step(&Generic::default(), x.last().unwrap(), *c).0);
                }
                lib.push(LibFlight { value: f64::INFINITY, x, u, carry: None, owed: None, changed: None });
                force_now = Some((lib.len() - 1, tk));
                label_now = lab;
            }
            let forced_r = force_now.or(forced);
            // the library's index: phases, the best `ntab` flights' tables, states hashed by `tube`-block cells
            let phases: Vec<Vec<u8>> = lib
                .iter()
                .map(|fl| {
                    let mut v = vec![0u8];
                    for t in 1..fl.x.len() {
                        v.push(advance(&fl.x[t - 1], &fl.x[t], v[t - 1]));
                    }
                    v
                })
                .collect();
            let mut by_value: Vec<usize> = (0..lib.len()).collect();
            by_value.sort_by(|&a, &b| lib[a].value.total_cmp(&lib[b].value));
            let tables: Vec<Table> = by_value.iter().take(ntab).map(|&i| table_of(&lib[i].x, lib[i].value).0).collect();
            let mut cells: std::collections::HashMap<(i32, i32, i32), Vec<(u32, u32)>> =
                std::collections::HashMap::new();
            for (f, fl) in lib.iter().enumerate() {
                for t in 0..fl.x.len() - 1 {
                    cells.entry(key(&fl.x[t])).or_default().push((f as u32, t as u32));
                }
            }
            let lib_r = &lib;
            // each library state near `x` in phase `ph` (cells within a block of `x`'s): flight, tick
            let near_states = |x: &X, ph: u8, f: &mut dyn FnMut(usize, usize)| {
                let (a, b, c) = key(x);
                for i in a - 1..=a + 1 {
                    for j in b - 1..=b + 1 {
                        for k in c - 1..=c + 1 {
                            for &(fl, t) in cells.get(&(i, j, k)).into_iter().flatten() {
                                let (fl, t) = (fl as usize, t as usize);
                                if phases[fl][t] == ph {
                                    f(fl, t);
                                }
                            }
                        }
                    }
                }
            };
            // a library state's ticks to go, less `x`'s offset along its velocity
            let togo_at = |x: &X, fl: usize, t: usize| {
                let s = &lib_r[fl].x[t];
                let v2 = (3..6).map(|q| s[q] * s[q]).sum::<f64>().max(1e-9);
                let along = (0..3).map(|q| (x[q] - s[q]) * s[q + 3]).sum::<f64>() / v2;
                lib_r[fl].value - t as f64 - along
            };
            // the old rejoin: within `r` of a state, position and velocity times `w`
            let join_state = |x: &X, ph: u8, r: f64| -> Option<(f64, usize, usize)> {
                let mut best: Option<(f64, usize, usize)> = None;
                near_states(x, ph, &mut |fl, t| {
                    let s = &lib_r[fl].x[t];
                    let p: f64 = (0..3).map(|q| (x[q] - s[q]).powi(2)).sum();
                    let v: f64 = (3..6).map(|q| (x[q] - s[q]).powi(2)).sum();
                    if (p + wv * wv * v).sqrt() <= r {
                        let g = togo_at(x, fl, t);
                        if best.is_none_or(|b| g < b.0) {
                            best = Some((g, fl, t));
                        }
                    }
                });
                best
            };
            // the rejoin by direction: within `rpos`, heading within `rang`, as fast within `slower` to `smax` faster;
            // valued by its ticks to go less a guess at the lead the speed is worth over `credit` ticks (for ranking
            // which rejoins to follow; the suffix decides)
            let join_dir = |x: &X, ph: u8| -> Option<(f64, usize, usize)> {
                let sx = speed(x);
                let mut best: Option<(f64, usize, usize)> = None;
                near_states(x, ph, &mut |fl, t| {
                    if !lib_r[fl].value.is_finite() {
                        return;
                    }
                    let s = &lib_r[fl].x[t];
                    let p: f64 = (0..3).map(|q| (x[q] - s[q]).powi(2)).sum::<f64>().sqrt();
                    let ss = speed(s);
                    if p > rpos || ss > sx + slower || sx - ss > smax {
                        return;
                    }
                    let c = (3..6).map(|q| x[q] * s[q]).sum::<f64>() / (sx * ss).max(1e-9);
                    if c < rcos {
                        return;
                    }
                    let g = togo_at(x, fl, t);
                    let g = g - g.min(credit) * (1.0 - ss / sx.max(1e-9));
                    if best.is_none_or(|b| g < b.0) {
                        best = Some((g, fl, t));
                    }
                });
                best
            };
            // `est blur`: the library states near (a Gaussian of `bsig` blocks in position and velocity times `wv`)
            // each read as its ticks to go less the flight's lead along it, averaged by weight; where none is near
            // (weight under `bmin`), the tables plus `bpen`. why? the tables read only the distance to go and the
            // energy, not where across the course a flight is nor which way it heads, and flights that can't make
            // a turn read 4-9 ticks better than the 527's own way through it (2026-12-08); one nearest state is
            // noisy (the user's idea)
            let blur = |x: &X, ph: u8| -> Option<f64> {
                let (mut sw, mut swg) = (0.0, 0.0);
                near_states(x, ph, &mut |fl, t| {
                    if !lib_r[fl].value.is_finite() {
                        return;
                    }
                    let s = &lib_r[fl].x[t];
                    let p: f64 = (0..3).map(|q| (x[q] - s[q]).powi(2)).sum();
                    let v: f64 = (3..6).map(|q| (x[q] - s[q]).powi(2)).sum();
                    let w = (-(p + wv * wv * v) / (2.0 * bsig * bsig)).exp();
                    // less the lead its speed over the state's is worth over `bcredit` ticks, as `join_dir` reckons
                    let g = togo_at(x, fl, t);
                    let ss = (3..6).map(|q| s[q] * s[q]).sum::<f64>().sqrt();
                    let sx = (3..6).map(|q| x[q] * x[q]).sum::<f64>().sqrt().max(1e-9);
                    sw += w;
                    swg += w * (g - g.clamp(0.0, bcredit) * (1.0 - ss / sx));
                });
                (sw >= bmin).then(|| swg / sw)
            };
            // `est knn`: as `blur`, but over the `bk` library states nearest (position and velocity times `wv`, out
            // to `brad` cells), the Gaussian as wide as the farthest of them (at least `bsig`). why? `blur` and `near`
            // read a flight with no library state near by the tables, which read flights that can't make a turn
            // as better than the 527's own way, even with the 527 in the library (2026-12-08)
            let knn = |x: &X, ph: u8| -> Option<f64> {
                let (a0, b0, c0) = key(x);
                let mut cand: Vec<(f64, f64)> = Vec::new();
                for r in 0..=brad {
                    for i in a0 - r..=a0 + r {
                        for j in b0 - r..=b0 + r {
                            for k in c0 - r..=c0 + r {
                                if (i - a0).abs().max((j - b0).abs()).max((k - c0).abs()) != r {
                                    continue;
                                }
                                for &(fl, t) in cells.get(&(i, j, k)).into_iter().flatten() {
                                    let (fl, t) = (fl as usize, t as usize);
                                    if phases[fl][t] != ph || !lib_r[fl].value.is_finite() {
                                        continue;
                                    }
                                    let s = &lib_r[fl].x[t];
                                    let p: f64 = (0..3).map(|q| (x[q] - s[q]).powi(2)).sum();
                                    let v: f64 = (3..6).map(|q| (x[q] - s[q]).powi(2)).sum();
                                    let g = togo_at(x, fl, t);
                                    let ss = (3..6).map(|q| s[q] * s[q]).sum::<f64>().sqrt();
                                    let sx = (3..6).map(|q| x[q] * x[q]).sum::<f64>().sqrt().max(1e-9);
                                    cand.push((p + wv * wv * v, g - g.clamp(0.0, bcredit) * (1.0 - ss / sx)));
                                }
                            }
                        }
                    }
                    // a ring further can hold nearer states than the k-th found so far only within `tube` more
                    if cand.len() >= bk && r >= 1 {
                        break;
                    }
                }
                if cand.is_empty() {
                    return None;
                }
                // a soft least of each one's ticks to go plus `bpd` ticks a unit of the metric to get to it, over
                // `btemp` ticks. why not their mean? near the 527's t28, 14 of the 16 nearest were near copies of
                // the library's slow flights, and the mean read the 527's own state 46 ticks late (2026-12-08); a
                // state one can get to bounds the ticks to go from above, however many worse ones are about
                let kk = bk.min(cand.len());
                cand.select_nth_unstable_by(kk - 1, |a, b| a.0.total_cmp(&b.0));
                let vals: Vec<f64> = cand[..kk].iter().map(|&(d2, g)| g + bpd * d2.sqrt()).collect();
                let lo = vals.iter().copied().fold(f64::INFINITY, f64::min);
                let z: f64 = vals.iter().map(|v| (-(v - lo) / btemp.max(1e-9)).exp()).sum();
                Some(lo - btemp * z.ln())
            };
            let score_s = |x: &X, ph: u8| -> f64 {
                if est == "knn" {
                    if let Some(b) = knn(x, ph) {
                        return b;
                    }
                }
                if est == "blur" {
                    if let Some(b) = blur(x, ph) {
                        return b;
                    }
                    let d = seen(x, ph);
                    if !d.is_finite() {
                        return f64::INFINITY;
                    }
                    return tables.iter().map(|tb| read(tb, x, d)).fold(f64::INFINITY, f64::min) + bpen;
                }
                let near = if est == "near" { join_state(x, ph, tube).map(|j| j.0) } else { None };
                near.unwrap_or_else(|| {
                    let d = seen(x, ph);
                    if !d.is_finite() {
                        return f64::INFINITY;
                    }
                    tables.iter().map(|tb| read(tb, x, d)).fold(f64::INFINITY, f64::min)
                })
            };
            // the suffix's score: `fscore min`, the least ticks to go of the library states within `ftube`; `near`
            // (default), the nearest's by position and heading (`wd` blocks a radian), plus `fpen` ticks a block of
            // that distance. why not the least? it reads a state between flights as the best of them, whichever way
            // it heads, and the suffix fell 5-15 ticks behind the flight it started on (2026-12-08)
            let follow_score = |x: &X, ph: u8| -> f64 {
                let mut best = f64::INFINITY;
                let mut near = (f64::INFINITY, 0.0);
                let sx = speed(x).max(1e-9);
                near_states(x, ph, &mut |fl, t| {
                    let s = &lib_r[fl].x[t];
                    let p2 = (0..3).map(|q| (x[q] - s[q]).powi(2)).sum::<f64>();
                    if p2 > ftube * ftube {
                        return;
                    }
                    if fmin {
                        best = best.min(togo_at(x, fl, t));
                        return;
                    }
                    let ss = speed(s).max(1e-9);
                    let dd = (3..6).map(|q| (x[q] / sx - s[q] / ss).powi(2)).sum::<f64>();
                    let m = (p2 + wd * wd * dd).sqrt();
                    if m < near.0 {
                        near = (m, togo_at(x, fl, t));
                    }
                });
                if fmin { best } else { near.1 + fpen * near.0 }
            };
            // the chained suffix from `x` (phase `ph`), rejoined to flight `g` at tick `tt`: windows of `chainh`
            // ticks each solved to land on `g`'s position (velocity free; with `chaindir`, also its heading at the
            // speed `x` has) `k` ticks further on than it would be, the most `k` from `kmax` down that lands; until
            // the velocity agrees with `g`'s there within `vtol`, when a window lands on its whole state and `g`'s
            // controls finish; or a last solve to the finish. why? landing on a slower flight's whole state at once
            // sheds the speed a better dive won (the 527's at t16-20 landed at no shift), 2026-12-08
            let chain = |x0: X, g: usize, tt: usize, guess: Option<&[U]>| -> Result<(Vec<U>, String), (String, Vec<U>)> {
                let fl = &lib_r[g];
                let n = fl.u.len();
                let (mut x, mut idx) = (x0, tt);
                let mut u: Vec<U> = Vec::new();
                let mut ks: Vec<i64> = Vec::new();
                let mut kprev = kmax;
                let mut skip_exact = false;
                for _ in 0..200 {
                    let s = &fl.x[idx];
                    let dv = (3..6).map(|q| (x[q] - s[q]).powi(2)).sum::<f64>().sqrt();
                    let exact = dv < vtol && !skip_exact;
                    let h = chainh.min(n.saturating_sub(idx + 2));
                    if h < 4 {
                        break;
                    }
                    let top = if exact { kmax } else { (kprev + 2).min(kmax) };
                    let mut landed = None;
                    for k in (ckmin..=top).rev() {
                        let j = (idx + h) as i64 + k;
                        if j <= idx as i64 + 1 || j as usize >= n {
                            continue;
                        }
                        let j = j as usize;
                        let (target, scale) = if exact {
                            (fl.x[j], [1.0; 6])
                        } else if chaindir {
                            // position, and heading in radians over `dirscale` blocks
                            (fl.x[j], [1.0, 1.0, 1.0, 1.0 / dirscale, 1.0 / dirscale, 1.0 / dirscale])
                        } else {
                            (fl.x[j], [1.0, 1.0, 1.0, 1e6, 1e6, 1e6])
                        };
                        let pb = Problem {
                            kernel: Generic::default(),
                            walls: &walls,
                            x0: x,
                            goal: if chaindir && !exact { Goal::Aim { target, scale } } else { Goal::Reach { target, scale } },
                            opts: Opts { tol: 1e-6, margin: MARGIN, rate: Rate::new(0.0, DELTA), ..dopts.clone() },
                        };
                        let g0: &[U] = match guess {
                            Some(gs) if gs.len() >= u.len() + h => &gs[u.len()..u.len() + h],
                            _ => &fl.u[idx..idx + h],
                        };
                        let sol = pb.solve(g0);
                        if sol.feasible {
                            landed = Some((k, j, sol.plan));
                            break;
                        }
                    }
                    let Some((k, j, plan)) = landed else {
                        if exact {
                            // landing whole failed: go on by position
                            skip_exact = true;
                            ks.push(99);
                            continue;
                        }
                        return Err((format!("chain stuck at {g}@{idx} after {:?}", ks), u));
                    };
                    u.extend_from_slice(&plan.u);
                    x = *plan.x.last().unwrap();
                    idx = j;
                    ks.push(k);
                    kprev = k;
                    skip_exact = false;
                    if exact {
                        u.extend_from_slice(&fl.u[idx..]);
                        return Ok((u, format!(" {g}@{tt} chain {ks:?} joined at t{idx}")));
                    }
                }
                // the last stretch: to the finish
                let pb = Problem {
                    kernel: Generic::default(),
                    walls: &walls,
                    x0: x,
                    goal: gate_goal(&fin, n - idx + 60),
                    opts: Opts { tol: 1e-6, margin: MARGIN, rate: Rate::new(0.0, DELTA), ..dopts.clone() },
                };
                let sol = pb.solve(&fl.u[idx..]);
                if !sol.feasible {
                    return Err((format!("chain's end missed at {g}@{idx} after {ks:?}"), u));
                }
                u.extend_from_slice(&sol.plan.u);
                Ok((u, format!(" {g}@{tt} chain {ks:?} to the finish")))
            };
            // a flight from `s` under `us`: where it ends up, and if it finishes (holding the last control up to 40
            // ticks past `us`), its ticks from `s` (secant-timed) and the controls that takes
            let walk = |s: &Start, us: &[U]| -> (Start, Option<(f64, usize)>) {
                let (mut x, mut ph, mut near) = (s.x, s.ph, s.yaw);
                let mut looks = vec![[s.yaw, s.pitch], [s.yaw, s.pitch]];
                let mut end_s: Option<Start> = None;
                let n = us.len();
                for k in 0..n + 40 {
                    if k == n {
                        let (l1, l0) = (looks[looks.len() - 1], looks[looks.len() - 2]);
                        end_s = Some(Start { x, ph, yaw: l1[0], pitch: l1[1], rates: [l1[0] - l0[0], l1[1] - l0[1]] });
                        if n == 0 {
                            break;
                        }
                    }
                    let c = us[k.min(n - 1)];
                    let (inp, yaw) = input_at(&x, &c, near);
                    near = yaw;
                    looks.push([yaw, inp.pitch as f64]);
                    let nx = step(&Generic::default(), &x, c).0;
                    if ph >= last && past(&nx) > 0.0 && past(&x) <= 0.0 {
                        let v = (k + 1) as f64 - past(&nx) / (fin.sign * nx[3 + fin.axis]).max(0.05);
                        let e = end_s.unwrap_or(Start { x: nx, ph, yaw, pitch: inp.pitch as f64, rates: [0.0; 2] });
                        return (e, Some((v, k + 1)));
                    }
                    ph = advance(&x, &nx, ph);
                    x = nx;
                }
                (end_s.unwrap_or(*s), None)
            };
            let mut sub = so.clone();
            sub.width = subwidth;
            sub.cap = subseglen;
            sub.past_first = subseglen;
            let sub_end = |x: &X, nx: &X, ph: u8, tick: usize| -> End {
                if ph >= last && past(nx) > 0.0 && past(x) <= 0.0 {
                    if !fin.in_window(nx) {
                        return End::Die;
                    }
                    return End::Done(-past(nx) / (fin.sign * nx[3 + fin.axis]).max(0.05));
                }
                if tick < subminseg {
                    return End::Go;
                }
                join_dir(nx, advance(x, nx, ph)).map_or(End::Go, |j| End::Fork(j.0))
            };
            let sub_beam = |s: &Start| -> Vec<(Vec<U>, Vec<X>)> {
                let mut o = sub.clone();
                o.start = s.rates;
                let rep = beam_ends(&Generic::default(), &walls, s.x, s.ph, s.yaw, s.pitch, &o, score_s, advance, |_, _| Vec::new(), sub_end);
                if args.iter().any(|a| a == "growdebug") {
                    let st: Vec<String> = rep.steps.iter().zip(&rep.scores).map(|(q, sc)| format!("{}/{}/{} {:.0}", q[0], q[1], q[2], sc[0])).collect();
                    println!("      sub-beam steps (expanded/cleared/kept best-score): {}", st.join(", "));
                }
                rep.finishes
                    .into_iter()
                    .map(|f| (f.u, f.x))
                    .collect()
            };
            let chain_g = |x0: X, g: usize, tt: usize| chain(x0, g, tt, None).map(|c| c.0).map_err(|e| e.1);
            let gctx = Grow {
                beam: &sub_beam,
                chain: &chain_g,
                join: &join_dir,
                walk: &walk,
                pick: subpick,
                apart: stapart,
                backup,
                depth: gdepth,
                nrec,
                debug: args.iter().any(|a| a == "growdebug"),
            };
            // `rejointest T,...`: the 527's own state at tick T rejoined by heading and given the shifted seam, as a
            // segment's end would be: which flight, how far off, and what whole time it makes (the 527's: `arrive`)
            if let Some(i) = args.iter().position(|a| a == "rejointest") {
                for t in args[i + 1].split(',').map(|q| q.parse::<usize>().expect("rejointest T,...")) {
                    let x = r.x[t];
                    let ph = along[t].1;
                    let Some((est_g, g, tt)) = join_dir(&x, ph) else {
                        let mut near = (f64::INFINITY, 0usize, 0usize);
                        near_states(&x, ph, &mut |fl, tl| {
                            let s = &lib_r[fl].x[tl];
                            let p = (0..3).map(|q| (x[q] - s[q]).powi(2)).sum::<f64>().sqrt();
                            if p < near.0 {
                                near = (p, fl, tl);
                            }
                        });
                        let s = &lib_r[near.1].x[near.2];
                        let c = (3..6).map(|q| x[q] * s[q]).sum::<f64>() / (speed(&x) * speed(s)).max(1e-9);
                        println!("  rejointest t{t}: no rejoin; nearest {:.2} blocks, heading off {:.1} deg, speed {:.3} against {:.3}", near.0, c.min(1.0).acos().to_degrees(), speed(&x), speed(s));
                        continue;
                    };
                    let s = &lib_r[g].x[tt];
                    let c = (3..6).map(|q| x[q] * s[q]).sum::<f64>() / (speed(&x) * speed(s)).max(1e-9);
                    let n = lib[g].u.len();
                    let h = seam.min(n.saturating_sub(tt + 2 + kmax.max(0) as usize));
                    let mut found = None;
                    for k in (kmin..=kmax).rev() {
                        let idx = (tt + h) as i64 + k;
                        if idx <= tt as i64 + 2 || idx as usize >= n {
                            continue;
                        }
                        let idx = idx as usize;
                        let pb = Problem {
                            kernel: Generic::default(),
                            walls: &walls,
                            x0: x,
                            goal: Goal::Reach { target: lib[g].x[idx], scale: [1.0; 6] },
                            opts: Opts { tol: 1e-6, margin: MARGIN, rate: Rate::new(0.0, DELTA), ..dopts.clone() },
                        };
                        if pb.solve(&lib[g].u[tt..tt + h]).feasible {
                            found = Some((k, idx));
                            break;
                        }
                    }
                    let gs = args.iter().any(|a| a == "guess527").then(|| &r.u[t..]);
                    let ch = chain(x, g, tt, gs).map(|(cu, how)| {
                        let mut xs = x;
                        let mut k = 0;
                        let mut ph2 = ph;
                        let mut val = f64::NAN;
                        while k < cu.len() + 40 {
                            let c = cu.get(k).copied().unwrap_or(*cu.last().unwrap());
                            let nx = step(&Generic::default(), &xs, c).0;
                            if ph2 >= last && past(&nx) > 0.0 && past(&xs) <= 0.0 {
                                val = (t + k + 1) as f64 - past(&nx) / (fin.sign * nx[3 + fin.axis]).max(0.05);
                                break;
                            }
                            ph2 = advance(&xs, &nx, ph2);
                            xs = nx;
                            k += 1;
                        }
                        format!("{val:.2}{how}")
                    });
                    println!("  rejointest t{t}: chained {}", ch.unwrap_or_else(|e| e.0));
                    if args.iter().any(|a| a == "growtest") {
                        let (l1, l0) = (r.looks[from + 1 + t], r.looks[from + t]);
                        let s0 = Start { x, ph, yaw: l1[0], pitch: l1[1], rates: [l1[0] - l0[0], l1[1] - l0[1]] };
                        let tg = Instant::now();
                        match grow_from(&gctx, &s0, &[], 0, 0) {
                            Some((v, _, how)) => println!("  rejointest t{t}: grown {:.2} by {how} ({:.1}s)", t as f64 + v, tg.elapsed().as_secs_f64()),
                            None => println!("  rejointest t{t}: grown nothing ({:.1}s)", tg.elapsed().as_secs_f64()),
                        }
                    }
                    println!(
                        "  rejointest t{t}: flight {g} ({:.2}) at t{tt}, {:.2} blocks off, heading {:.1} deg, speed {:.3} against {:.3}; estimate {:.1}; shift {:?} -> whole {:.2} (the 527 {arrive:.2}, that flight {:.2})",
                        lib[g].value,
                        (0..3).map(|q| (x[q] - s[q]).powi(2)).sum::<f64>().sqrt(),
                        c.min(1.0).acos().to_degrees(),
                        speed(&x),
                        speed(s),
                        t as f64 + est_g,
                        found.map(|f| f.0),
                        found.map_or(f64::NAN, |(_, idx)| (t + h) as f64 + lib[g].value - idx as f64),
                        lib[g].value
                    );
                }
                return Ok(());
            }
            // the branch: a flight weighted by `exp(-(value - best) / temp)`, a tick uniform
            let best0 = lib[by_value[0]].value;
            let wsum: f64 = lib.iter().map(|f| (-(f.value - best0) / temp).exp()).sum();
            let mut pick = rand() * wsum;
            let mut fi = by_value[0];
            for (i, f) in lib.iter().enumerate() {
                pick -= (-(f.value - best0) / temp).exp();
                if pick <= 0.0 {
                    fi = i;
                    break;
                }
            }
            let fi = forced_r.map_or(fi, |f| f.0);
            let span = lib[fi].u.len().saturating_sub(minseg + 3).max(1);
            let a = 2 + ((rand() * span as f64) as usize).min(span - 1);
            // `bwin A,B`: the tick drawn in A..=B instead. why? to aim rounds at one stretch: where the 307.05 re-flew
            // p16k_s3's middle onto rtc20_s6's line (2026-12-10)
            let a = bwin.map_or(a, |(lo, hi)| {
                let hi = hi.min(span + 1).max(lo.max(2));
                let lo = lo.max(2).min(hi);
                lo + ((rand() * (hi - lo + 1) as f64) as usize).min(hi - lo)
            });
            let a = forced_r.map_or(a, |f| f.1);
            // `carry`: off a flight that rejoined faster, just before its rejoin
            let carried: Vec<usize> = (0..lib.len()).filter(|&i| lib[i].carry.as_ref().is_some_and(|c| c.1.load(Relaxed) < cuses)).collect();
            let changed: Vec<(usize, f64)> = (0..lib.len())
                .filter_map(|i| lib[i].changed.map(|c| (i, (-((it - c.2) as f64) / rtau - (lib[i].value - best0) / temp).exp())))
                .collect();
            let (fi, a, how_b) = if forced_r.is_none() && !changed.is_empty() && rand() < precent {
                let ws: f64 = changed.iter().map(|c| c.1).sum();
                let mut pick = rand() * ws;
                let mut ci = changed[0].0;
                for &(i, w) in &changed {
                    pick -= w;
                    if pick <= 0.0 {
                        ci = i;
                        break;
                    }
                }
                let (lo, hi, _) = lib[ci].changed.unwrap();
                let top = lib[ci].u.len().saturating_sub(minseg + 3).max(3);
                let hi = hi.min(top).max(3);
                let lo = lo.saturating_sub(rpad).max(2).min(hi - 1);
                (ci, lo + ((rand() * (hi - lo) as f64) as usize).min(hi - lo - 1), " recent")
            } else if forced_r.is_none() && !carried.is_empty() && rand() < pcarry {
                let cb = carried.iter().map(|&i| lib[i].value).fold(f64::INFINITY, f64::min);
                let ws: f64 = carried.iter().map(|&i| (-(lib[i].value - cb) / temp).exp()).sum();
                let mut pick = rand() * ws;
                let mut ci = carried[0];
                for &i in &carried {
                    pick -= (-(lib[i].value - cb) / temp).exp();
                    if pick <= 0.0 {
                        ci = i;
                        break;
                    }
                }
                let c = lib[ci].carry.as_ref().unwrap();
                c.1.fetch_add(1, Relaxed);
                let at = c.0.min(lib[ci].u.len().saturating_sub(minseg + 3)).max(3);
                let lo = at.saturating_sub(cback).max(2);
                (ci, lo + ((rand() * (at - lo) as f64) as usize).min(at - lo - 1), " carry")
            } else {
                (fi, a, "")
            };
            // `xaim P`: with chance P a crossing round: over pairs of the `xtop` (24) fastest flights, A to tick x and
            // then B from the same place reads B's value less B's lag behind A there (positions within `xnear` (1)
            // block); a pair drawn by `exp(gain / xtemp)` (0.5) among gains over the faster of the two above `xgmin`
            // (0.3), branched off A `xwin` (60,20) ticks before x, every path aimed at B. why? pooled libraries hold
            // stretches that add up to within half a tick of the 307.05, and random rounds join them 1-2 ticks
            // (2026-12-10); the 307.05's own cross branched 45-60 ticks before its crossover
            let mut xtarget: Option<usize> = None;
            let (fi, a, how_b) = if forced_r.is_none() && xaim > 0.0 && rand() < xaim {
                let top: Vec<usize> = by_value.iter().copied().take(xm).collect();
                let lagc = |ai: usize, bi: usize| -> Option<(usize, f64, f64)> {
                    let (ax, bx) = (&lib[ai].x, &lib[bi].x);
                    let mut best: Option<(usize, f64)> = None;
                    let mut k = 0usize;
                    for t in 0..ax.len() {
                        let p = &ax[t];
                        let d2 = |q: &X| (0..3).map(|i| (q[i] - p[i]).powi(2)).sum::<f64>();
                        let lo = k.saturating_sub(10);
                        let hi = (k + 40).min(bx.len() - 1);
                        let kk = (lo..=hi).min_by(|&i, &j| d2(&bx[i]).total_cmp(&d2(&bx[j]))).unwrap();
                        k = kk;
                        if d2(&bx[kk]) > xnear * xnear || t < 10 || t + 20 > ax.len() {
                            continue;
                        }
                        // the projection runs a tick either side of the nearest state: clamped to the segment ahead,
                        // a place just behind that state read as a whole tick (2026-12-11)
                        let k0 = kk.min(bx.len() - 2);
                        let sg: [f64; 3] = std::array::from_fn(|i| bx[k0 + 1][i] - bx[k0][i]);
                        let ss = sg.iter().map(|v| v * v).sum::<f64>().max(1e-12);
                        let f = ((0..3).map(|i| (p[i] - bx[k0][i]) * sg[i]).sum::<f64>() / ss).clamp(-1.0, 1.0);
                        let l = k0 as f64 + f - t as f64;
                        if best.is_none_or(|q| l > q.1) {
                            best = Some((t, l));
                        }
                    }
                    let (x, l) = best?;
                    let cross = lib[bi].value - l;
                    Some((x, l, lib[ai].value.min(lib[bi].value) - cross))
                };
                // `xpair A,B`: only that pair of library flights (by index), whatever its gain. why? to sweep `xwin` on
                // one pair (2026-12-11)
                let pairs: Vec<(usize, usize, usize, f64)> = match xpair {
                    Some((ai, bi)) => lagc(ai, bi).map(|(x, _, g)| vec![(ai, bi, x, g)]).unwrap_or_default(),
                    None => top
                        .par_iter()
                        .flat_map(|&ai| top.iter().filter(|&&bi| bi != ai).filter_map(|&bi| lagc(ai, bi).map(|(x, _, g)| (ai, bi, x, g))).collect::<Vec<_>>())
                        .filter(|q| q.3 > xgmin)
                        .collect(),
                };
                if pairs.is_empty() {
                    (fi, a, " xaim: no pair")
                } else {
                    let w: f64 = pairs.iter().map(|q| (q.3 / xtemp).exp()).sum();
                    let mut pick = rand() * w;
                    let mut ch = pairs[0];
                    for q in &pairs {
                        pick -= (q.3 / xtemp).exp();
                        if pick <= 0.0 {
                            ch = *q;
                            break;
                        }
                    }
                    let (ai, bi, x, g) = ch;
                    let span = lib[ai].u.len().saturating_sub(minseg + 3).max(3);
                    let hi = x.saturating_sub(xwin.1).clamp(2, span);
                    let lo = x.saturating_sub(xwin.0).clamp(2, hi);
                    let aa = lo + ((rand() * (hi - lo + 1) as f64) as usize).min(hi - lo);
                    xtarget = Some(bi);
                    xnote = format!(" xaim {ai}->{bi} at t{x} (+{g:.2}, of {} pairs)", pairs.len());
                    (ai, aa, "")
                }
            } else {
                (fi, a, how_b)
            };
            let how_b: String = if !xnote.is_empty() { std::mem::take(&mut xnote) } else if label_now.is_empty() { how_b.to_string() } else { label_now.clone() };
            let fl = &lib[fi];
            let fv = fl.value;
            let lk = looks_from(&fl.u, &fl.x, r.yaw);
            so.start = [lk[a - 1][0] - lk[a - 2][0], lk[a - 1][1] - lk[a - 2][1]];
            // a respawn starts with its kept flight's own look and rates
            let (y0, p0) = look_now.map_or((lk[a - 1][0], lk[a - 1][1]), |l| (l[0], l[1]));
            if let Some(l) = look_now {
                so.start = [l[2], l[3]];
            }
            let fin_end = |x: &X, nx: &X, ph: u8| -> Option<End> {
                if ph >= last && past(nx) > 0.0 && past(x) <= 0.0 {
                    if !fin.in_window(nx) {
                        return Some(End::Die);
                    }
                    return Some(End::Done(-past(nx) / (fin.sign * nx[3 + fin.axis]).max(0.05)));
                }
                None
            };
            let end = |x: &X, nx: &X, ph: u8, tick: usize| -> End {
                if let Some(e) = fin_end(x, nx, ph) {
                    return e;
                }
                if tick < minseg {
                    return End::Go;
                }
                let nph = advance(x, nx, ph);
                if follow {
                    join_dir(nx, nph).map_or(End::Go, |j| End::Fork(j.0))
                } else {
                    join_state(nx, nph, rejoin).map_or(End::Go, |j| End::Done(j.0))
                }
            };
            let rep = if rtables && !tgates.is_empty() {
                // the round: `paths` random paths from the branch, each to a gate among the `rtahead` next the branch
                // flight crosses, flown by pursuit and solved to that gate's table; the `stitch` best by what they
                // read (no worse than `gslack` behind the flight branched off) on stretch by stretch, each to the
                // next gate's table, from the better of the last table's cell plan nearest and the pursuit of the
                // best flight's line; the last to the finish
                let t_r = Instant::now();
                let empty = || etas::search::Report { finishes: Vec::new(), steps: Vec::new(), scores: Vec::new(), kept: Vec::new(), kept_score: Vec::new(), kept_outcome: Vec::new(), kept_parent: Vec::new(), kept_kids: Vec::new(), kept_u: Vec::new(), classes: Vec::new() };
                let cr = crossings(&tgates, &fl.x);
                let ng = tgates.len();
                let bcr = crossings(&tgates, &lib[by_value[0]].x);
                let pa = [fl.x[a][0], fl.x[a][1], fl.x[a][2]];
                let j0 = (0..ng).find(|&j| cr[j].is_some_and(|c| c > a + 3));
                let draws: Vec<(usize, u64)> = match j0 {
                    None => Vec::new(),
                    Some(j0) => (0..npaths).map(|_| (((j0 as f64 + rand() * rtahead as f64) as usize).min(ng - 1), (rand() * 2f64.powi(52)) as u64)).collect(),
                };
                let mut cands: Vec<U> = Vec::new();
                for &l in &pleads {
                    for &p in &ppitches {
                        cands.push([l.to_radians(), p.to_radians()]);
                    }
                }
                let line_of = |j: usize, more: usize| -> Option<Vec<[f64; 3]>> {
                    let b = &lib[by_value[0]];
                    let c0 = bcr.get(j).copied().flatten()?;
                    let c1 = if j + 1 < ng { bcr[j + 1].map_or(c0 + more, |c| c + 12) } else { b.x.len() };
                    Some(b.x[c0.saturating_sub(2)..c1.min(b.x.len())].iter().map(|q| [q[0], q[1], q[2]]).collect())
                };
                let stretch = |x0: X, j: usize, guesses: Vec<Vec<U>>| -> Option<(f64, Vec<U>, X)> {
                    guesses
                        .into_iter()
                        .filter(|u| !u.is_empty())
                        .filter_map(|u| {
                            let goal = if j < ng { Goal::Table { table: tgates[j].table.clone(), cap: u.len() + 40, time_weight: 1.0 } } else { gate_goal(&fin, u.len() + 60) };
                            let pb = Problem {
                                kernel: Generic::default(),
                                walls: &walls,
                                x0,
                                goal,
                                opts: Opts { tol: 1e-6, margin: seam_margin, rate: Rate::new(0.0, DELTA), ..dopts.clone() },
                            };
                            let sol = pb.solve(&u);
                            let ok = sol.feasible || Problem { opts: Opts { margin: MARGIN - LOOSE, ..pb.opts.clone() }, ..pb.clone() }.feasible(&sol.plan);
                            ok.then(|| (pb.value(&sol.plan.x), sol.plan.u, *sol.plan.x.last().unwrap()))
                        })
                        .min_by(|p, q| p.0.total_cmp(&q.0))
                };
                // first stretches: (whole flight it reads, controls, state past the gate, gate)
                let firsts: Vec<(f64, Vec<U>, X, usize)> = draws
                    .par_iter()
                    .filter_map(|&(ja, seed)| {
                        let mut path = paths::sample(&walls, pa, tgates[ja].point, &paths::Noise { seed, scale: pscale }, &popts)?;
                        if let Some(l) = line_of(ja, 30) {
                            path.extend(l);
                        }
                        let path = paths::resample(&path, 0.25);
                        let (us, _, _) = paths::follow(&walls, &fl.x[a], &path, &cands, 10, 1.0, phit, 0.0, so.margin, pcap);
                        let (v, u, xe) = stretch(fl.x[a], ja, vec![us])?;
                        Some((a as f64 + v, u, xe, ja))
                    })
                    .collect();
                let mut firsts = firsts;
                firsts.sort_by(|p, q| p.0.total_cmp(&q.0));
                let bound = fv + 0.5 + gslack;
                let tried: Vec<&(f64, Vec<U>, X, usize)> = firsts.iter().filter(|f| !cut || f.0 < bound).take(n_st).collect();
                let done: Vec<Result<etas::search::Finish, String>> = tried
                    .par_iter()
                    .map(|&&(est, ref u0, x0, ja)| {
                        let mut u = u0.clone();
                        let mut x = x0;
                        for j in ja + 1..=ng {
                            let prev = &tgates[j - 1];
                            let ci = nearest_cell(&prev.table, &x);
                            let mut guesses: Vec<Vec<U>> = prev.plans[ci].iter().cloned().collect();
                            if let Some(l) = line_of(j - 1, 40) {
                                guesses.push(paths::follow(&walls, &x, &paths::resample(&l, 0.25), &cands, 10, 1.0, phit, 0.0, so.margin, pcap).0);
                            }
                            let Some((_, su, xe)) = stretch(x, j, guesses) else {
                                return Err(format!("stuck before gate {j} of {ng} (read {est:.1})"));
                            };
                            u.extend_from_slice(&su);
                            x = xe;
                        }
                        let (mut xs_, mut ph) = (fl.x[a], phases[fi][a]);
                        let mut xs = vec![xs_];
                        for (k, c) in u.iter().enumerate() {
                            let nx = step(&Generic::default(), &xs_, *c).0;
                            let hit = fin_end(&xs_, &nx, ph);
                            ph = advance(&xs_, &nx, ph);
                            xs_ = nx;
                            xs.push(xs_);
                            if let Some(End::Done(more)) = hit {
                                u.truncate(k + 1);
                                return Ok(etas::search::Finish { value: (k + 1) as f64 + more, u, x: xs, class: 0, prims: Vec::new() });
                            }
                        }
                        Err(format!("missed the finish (read {est:.1})"))
                    })
                    .collect();
                let mut finishes = Vec::new();
                let mut why: Vec<String> = Vec::new();
                for d in done {
                    match d {
                        Ok(f) => finishes.push(f),
                        Err(e) => why.push(e),
                    }
                }
                finishes.sort_by(|p, q| p.value.total_cmp(&q.value));
                println!(
                    "    tables: {} paths to gates {:?}.., {} first stretches (best reads {:.2}), {} tried, {} finished (best {:.2}) ({:.1}s); {}",
                    draws.len(),
                    j0,
                    firsts.len(),
                    firsts.first().map_or(f64::NAN, |f| f.0),
                    tried.len(),
                    finishes.len(),
                    finishes.first().map_or(f64::NAN, |f| a as f64 + f.value),
                    t_r.elapsed().as_secs_f64(),
                    why.iter().take(3).cloned().collect::<Vec<_>>().join("; ")
                );
                let _ = &empty;
                etas::search::Report { finishes, ..empty() }
            } else if npaths > 0 {
                // `paths N`: the segment is not a beam but N random paths, each from the branch to a library
                // flight's state `plo` to `phi` ticks on (a flight drawn as the branch is), then on along that
                // flight `ptail` ticks; each followed by pursuit (every `ahead` of `pahead` and `cross` of
                // `pcross`), a flight's best rejoin on the way its finish. why aim at a library state? a seam lands
                // more often on a flight the path already lines up with (the user's idea, 2026-12-09)
                let pa = [fl.x[a][0], fl.x[a][1], fl.x[a][2]];
                let ph_a = phases[fi][a];
                // `pjoin gate`: the gate through flight `gi`'s state at tick `b`: its normal the mean heading of the
                // library's states within `gfam` blocks of there (its family), slightly behind the state so the flight
                // crosses it into tick `b`, its window `gwin` blocks each way. why the family's heading? the simplest
                // plane every flight through there crosses squarely (the user's idea, 2026-12-10)
                let gate_of = |gi: usize, b: usize| -> ([f64; 3], f64, [f64; 3], [f64; 3]) {
                    let s = lib[gi].x[b];
                    let p = [s[0], s[1], s[2]];
                    let mut m = [0.0; 3];
                    near_states(&s, phases[gi][b], &mut |fl, t| {
                        let q = &lib_r[fl].x[t];
                        if paths::dist(&p, &[q[0], q[1], q[2]]) <= gfam {
                            let v = speed(q).max(1e-9);
                            for i in 0..3 {
                                m[i] += q[3 + i] / v;
                            }
                        }
                    });
                    let n = (m[0] * m[0] + m[1] * m[1] + m[2] * m[2]).sqrt();
                    let mut nrm = if n > 1e-9 { m.map(|c| c / n) } else { let v = speed(&s).max(1e-9); [s[3] / v, s[4] / v, s[5] / v] };
                    // `gtable`: across the world axis nearest the family's heading. why? a value table's gate is
                    // axis-aligned
                    if gtab {
                        let ax = (0..3).max_by(|&i, &j| nrm[i].abs().total_cmp(&nrm[j].abs())).unwrap();
                        let sg = nrm[ax].signum();
                        nrm = [0.0; 3];
                        nrm[ax] = sg;
                    }
                    let at = (0..3).map(|i| nrm[i] * p[i]).sum::<f64>() - 1e-6;
                    (nrm, at, p.map(|c| c - gwin), p.map(|c| c + gwin))
                };
                // `gtable`: the gate's value table, each cell's crossing state read by `gval` (`score`: the round's
                // own estimate, `knn`: `est knn`'s), over the window (3 nodes a free axis), the family's mean
                // velocity `gdv` b/t each way (3 nodes an axis), and `tau` 0 and 1. why from the library? the old
                // tables were real solves, hundreds a gate, too many for a random gate every round; why a value
                // at all? the earliest crossing of a bare plane dove to the window's floor (70 of 172 at its
                // bound, 2026-12-10)
                let table_of_gate = |gi: usize, t: usize| -> Arc<etas::solve::gate::ValueTable> {
                    let (nrm, at, _, _) = gate_of(gi, t);
                    let ax = (0..3).find(|&i| nrm[i] != 0.0).unwrap();
                    let gate = Gate { axis: ax, sign: nrm[ax], at, lo: [0.0; 2], hi: [0.0; 2] };
                    let f = gate.free();
                    let s = lib[gi].x[t];
                    let ph = phases[gi][t];
                    let (mut mv, mut cnt) = ([0.0; 3], 0.0);
                    near_states(&s, ph, &mut |fl, tt| {
                        let q = &lib_r[fl].x[tt];
                        if paths::dist(&[s[0], s[1], s[2]], &[q[0], q[1], q[2]]) <= gfam {
                            for i in 0..3 {
                                mv[i] += q[3 + i];
                            }
                            cnt += 1.0;
                        }
                    });
                    let mv = if cnt > 0.0 { mv.map(|c| c / cnt) } else { [s[3], s[4], s[5]] };
                    let gate = Gate { lo: [s[f[0]] - gwin, s[f[1]] - gwin], hi: [s[f[0]] + gwin, s[f[1]] + gwin], ..gate };
                    let nodes: [Vec<f64>; etas::solve::gate::AXES] = [
                        vec![s[f[0]] - gwin, s[f[0]], s[f[0]] + gwin],
                        vec![s[f[1]] - gwin, s[f[1]], s[f[1]] + gwin],
                        vec![mv[0] - gdv, mv[0], mv[0] + gdv],
                        vec![mv[1] - gdv, mv[1], mv[1] + gdv],
                        vec![mv[2] - gdv, mv[2], mv[2] + gdv],
                        vec![0.0, 1.0],
                    ];
                    let mut values: Vec<f64> = etas::solve::gate::ValueTable::cells(&nodes)
                        .iter()
                        .map(|c| {
                            let k: [f64; etas::solve::gate::AXES] = std::array::from_fn(|a| nodes[a][c[a]]);
                            let x = gate.state(&k);
                            let v = if gval_knn { knn(&x, ph).unwrap_or(f64::INFINITY) } else { score_s(&x, ph) };
                            v
                        })
                        .collect();
                    if gtabdebug {
                        // the center cell, and each axis's step one node up from it
                        let cells = etas::solve::gate::ValueTable::cells(&nodes);
                        let at = |c: [usize; etas::solve::gate::AXES]| values[cells.iter().position(|q| *q == c).unwrap()];
                        let c0 = [1, 1, 1, 1, 1, 0];
                        let steps: Vec<String> = (0..5).map(|a| { let mut c = c0; c[a] = 2; let mut d = c0; d[a] = 0; format!("{:+.2}/{:+.2}", at(c) - at(c0), at(d) - at(c0)) }).collect();
                        println!(
                            "      table {gi}@{t} axis {ax}{}: center {:.2} (the flight's own {:.2}), {} of {} finite; up/down a node: free {} {}, v {} {} {}",
                            if nrm[ax] > 0.0 { "+" } else { "-" },
                            at(c0),
                            lib[gi].value - t as f64,
                            values.iter().filter(|v| v.is_finite()).count(),
                            values.len(),
                            steps[0], steps[1], steps[2], steps[3], steps[4]
                        );
                    }
                    let top = values.iter().copied().filter(|v| v.is_finite()).fold(f64::NEG_INFINITY, f64::max);
                    let top = if top.is_finite() { top + 5.0 } else { 1e3 };
                    for v in values.iter_mut() {
                        if !v.is_finite() {
                            *v = top;
                        }
                    }
                    Arc::new(etas::solve::gate::ValueTable { gate, nodes, values })
                };
                let draws: Vec<(usize, usize, usize, u64)> = (0..npaths)
                    .filter_map(|_| {
                        let mut pick = rand() * wsum;
                        let mut gi = by_value[0];
                        for (i, f) in lib.iter().enumerate() {
                            pick -= (-(f.value - best0) / temp).exp();
                            if pick <= 0.0 {
                                gi = i;
                                break;
                            }
                        }
                        let gi = xtarget.unwrap_or(gi);
                        let g = &lib[gi];
                        let n = g.u.len();
                        let near = |t: &usize| paths::dist(&pa, &[g.x[*t][0], g.x[*t][1], g.x[*t][2]]);
                        let ta = (0..n).filter(|&t| phases[gi][t] == ph_a).min_by(|p, q| near(p).total_cmp(&near(q)))?;
                        let top = n.checked_sub(seam + kmax.max(0) as usize + 10)?;
                        let b = (ta + plo + (rand() * (phi - plo) as f64) as usize).min(top);
                        let seed = (rand() * 2f64.powi(52)) as u64;
                        (b > ta + 4).then_some((gi, ta, b, seed))
                    })
                    .collect();
                let mut cands: Vec<U> = Vec::new();
                for &l in &pleads {
                    for &p in &ppitches {
                        cands.push([(l as f64).to_radians(), (p as f64).to_radians()]);
                    }
                }
                // `pathdump`: each round's paths and pursuits to runs/beam/plots/paths_NAME_ROUND.json
                let dump = std::sync::Mutex::new(Vec::<serde_json::Value>::new());
                type Seed = (f64, usize, usize, Vec<U>);
                let follows: Vec<(usize, Vec<etas::search::Finish>, usize, usize, Option<Seed>)> = draws
                    .par_iter()
                    .enumerate()
                    .map(|(pi, &(gi, _ta, b, seed))| {
                        let g = &lib[gi];
                        let aim = [g.x[b][0], g.x[b][1], g.x[b][2]];
                        // `pbump`: the aimed flight's own line from the branch's place to the aim, offset by one smooth
                        // bump across its velocity: amplitude `bamp` (0.2,3) blocks and width `bwid` (6,40) ticks, each
                        // log-uniform, a direction uniform about the velocity, its center uniform where it ends before the
                        // aim. why sizes over a range? the right size may differ by place, a turn or a dive (the user,
                        // 2026-12-11), and the bumps that land say which
                        let mut bump_note: Option<(f64, f64, f64, usize)> = None;
                        let sampled = if pbump {
                            let mut h = seed ^ 0xA076_1D64_78BD_642F;
                            let mut r = || { h = h.wrapping_add(0x9E37_79B9_7F4A_7C15); let mut z = h; z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9); z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB); ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64 };
                            let lu = |lo: f64, hi: f64, u: f64| (lo.ln() + u * (hi.ln() - lo.ln())).exp();
                            let amp = lu(bamp.0, bamp.1, r());
                            let wid = lu(bwid.0, bwid.1, r()).round().max(2.0) as usize;
                            let ang = r() * std::f64::consts::TAU;
                            let span = b.saturating_sub(_ta);
                            if span < wid + 6 {
                                None
                            } else {
                                let c = _ta + 2 + wid / 2 + ((r() * (span - wid - 4) as f64) as usize).min(span - wid - 4);
                                bump_note = Some((amp, wid as f64, ang.to_degrees(), c));
                                let pts: Vec<[f64; 3]> = (_ta..=b)
                                    .map(|t| {
                                        let q = g.x[t];
                                        let v = [q[3], q[4], q[5]];
                                        let sp = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt().max(1e-9);
                                        let vh = v.map(|c| c / sp);
                                        // across the velocity: horizontal side, and the up that completes them
                                        let hs = (vh[0] * vh[0] + vh[2] * vh[2]).sqrt().max(1e-6);
                                        let side = [-vh[2] / hs, 0.0, vh[0] / hs];
                                        let up = [vh[1] * side[2] - vh[2] * side[1], vh[2] * side[0] - vh[0] * side[2], vh[0] * side[1] - vh[1] * side[0]];
                                        let up = if up[1] < 0.0 { up.map(|c| -c) } else { up };
                                        let x = (t as f64 - c as f64) / (wid as f64 / 2.0);
                                        let w = if x.abs() < 1.0 { (std::f64::consts::FRAC_PI_2 * (1.0 + x)).sin().powi(2) } else { 0.0 };
                                        let d = amp * w;
                                        std::array::from_fn(|i| q[i] + d * (ang.cos() * side[i] + ang.sin() * up[i]))
                                    })
                                    .collect();
                                Some(paths::resample(&pts, 0.25))
                            }
                        } else { match &ref527 {
                            Some(rx) => {
                                let near = |q: [f64; 3]| (0..rx.len()).min_by(|&i, &j| paths::dist(&q, &[rx[i][0], rx[i][1], rx[i][2]]).total_cmp(&paths::dist(&q, &[rx[j][0], rx[j][1], rx[j][2]]))).unwrap();
                                let (i0, i1) = (near(pa), near(aim));
                                (i1 > i0 + 2).then(|| paths::resample(&rx[i0..=i1].iter().map(|s| [s[0], s[1], s[2]]).collect::<Vec<_>>(), 0.25))
                            }
                            None => paths::sample(&walls, pa, aim, &paths::Noise { seed, scale: pscale }, &popts),
                        } };
                        let Some(mut path) = sampled else {
                            return (pi, Vec::new(), 0, 0, None);
                        };
                        // rejoins count from `pearly` blocks before the aim on. why? the earliest rejoin onto a fast
                        // flight read best, and every flight kept rejoined 8 ticks in, before its path left (2026-12-09)
                        let aim_at = (path.len() as f64 - 1.0 - pearly / 0.25).max(0.0) as usize;
                        let tail_end = (b + ptail).min(g.x.len() - 1);
                        path.extend(g.x[b + 1..=tail_end].iter().map(|s| [s[0], s[1], s[2]]));
                        // the aim's index once resampled: the smoothed path is resampled every quarter block already
                        let path = paths::resample(&path, 0.25);
                        let plen = path.len();
                        let mut out = Vec::new();
                        let mut longest = 0;
                        // `pjoin seam`: this path's best pursuit as a seam's guess: (whole ticks it reads, if landed
                        // on the aimed flight's state nearest it, `pnear` blocks or nearer; that state's tick; the
                        // pursuit's controls up to there)
                        let mut seed: Option<Seed> = None;
                        for &ah in &paheads {
                            for &cr in &pcrosses {
                                let (us, xs, ats) = paths::follow(&walls, &fl.x[a], &path, &cands, ah, cr, phit, pspeed, so.margin, pcap);
                                longest = longest.max(us.len());
                                if pgate {
                                    let (nrm, at, lo, hi) = gate_of(gi, b);
                                    let side = |x: &X| (0..3).map(|q| nrm[q] * x[q]).sum::<f64>() - at;
                                    let cross = (1..xs.len()).find(|&i| side(&xs[i - 1]) <= 0.0 && side(&xs[i]) > 0.0 && (0..3).all(|q| xs[i][q] >= lo[q] && xs[i][q] <= hi[q]));
                                    if let Some(i) = cross {
                                        let est = (a + i) as f64 + g.value - b as f64;
                                        if seed.as_ref().is_none_or(|q| est < q.0) {
                                            seed = Some((est, gi, b, us.clone()));
                                        }
                                    }
                                } else if pseam {
                                    for i in 1..xs.len() {
                                        if ats[i] < aim_at {
                                            continue;
                                        }
                                        let p = [xs[i][0], xs[i][1], xs[i][2]];
                                        let (d, tt) = (b.saturating_sub(5)..=tail_end)
                                            .map(|t| (paths::dist(&p, &[g.x[t][0], g.x[t][1], g.x[t][2]]), t))
                                            .fold((f64::INFINITY, 0), |m, q| if q.0 < m.0 { q } else { m });
                                        let est = (a + i) as f64 + g.value - tt as f64;
                                        if d <= pnear && seed.as_ref().is_none_or(|q| est < q.0) {
                                            seed = Some((est, gi, tt, us[..i].to_vec()));
                                        }
                                    }
                                }
                                let mut ph = ph_a;
                                let mut best: Option<(f64, usize, bool)> = None;
                                for i in 0..us.len() {
                                    let e = if ats[i + 1] >= aim_at { end(&xs[i], &xs[i + 1], ph, i + 1) } else { fin_end(&xs[i], &xs[i + 1], ph).unwrap_or(End::Go) };
                                    ph = advance(&xs[i], &xs[i + 1], ph);
                                    match e {
                                        End::Go => {}
                                        End::Die => break,
                                        End::Done(more) => {
                                            let v = (i + 1) as f64 + more;
                                            if best.is_none_or(|q| v < q.0) {
                                                best = Some((v, i + 1, true));
                                            }
                                            break;
                                        }
                                        End::Fork(more) => {
                                            let v = (i + 1) as f64 + more;
                                            if best.is_none_or(|q| v < q.0) {
                                                best = Some((v, i + 1, false));
                                            }
                                        }
                                    }
                                }
                                if pathdump {
                                    let reached = ats.last().is_some_and(|&q| q >= aim_at);
                                    dump.lock().unwrap().push(serde_json::json!({
                                        "path": pi, "ahead": ah, "cross": cr, "reached": reached,
                                        "x": xs.iter().map(|s| [s[0], s[1], s[2], s[3], s[4], s[5]]).collect::<Vec<_>>(),
                                        "rejoin": best.map(|q| q.1),
                                    }));
                                }
                                if let Some((v, k, _)) = best {
                                    out.push(etas::search::Finish { value: v, u: us[..k].to_vec(), x: xs[..=k].to_vec(), class: 0, prims: Vec::new() });
                                }
                            }
                        }
                        if pathdump {
                            dump.lock().unwrap().push(serde_json::json!({
                                "path": pi, "flight": gi, "aim_tick": b, "aim_at": aim_at, "points": path, "bump": bump_note.map(|q| [q.0, q.1, q.2, q.3 as f64]),
                            }));
                        }
                        (pi, out, plen, longest, seed)
                    })
                    .collect();
                let mut finishes: Vec<etas::search::Finish> = Vec::new();
                let (mut n_path, mut n_fl) = (0, 0);
                let mut seeds: Vec<Seed> = Vec::new();
                for (_, fs, plen, _, sd) in follows {
                    n_path += (plen > 0) as usize;
                    n_fl += fs.len();
                    if !pseam {
                        finishes.extend(fs);
                    }
                    seeds.extend(sd);
                }
                // the seams: from the branch, the pursuit's controls as the guess, onto the aimed flight's state
                // `k` ticks on from the one the pursuit got to, the most `k` from `pkmax` down that lands, `cut`
                // below where the whole flight would not beat both flights it was made from; then that flight's
                // controls to the finish. why from the branch, not from the pursuit's end? pursuit flew 0-60 ticks
                // later than the flight it aimed at, and slower by up to 0.5 b/t (2026-12-09); the old routes too
                // used pursuit only to seed a solve
                let mut why_not: Vec<String> = Vec::new();
                if pseam {
                    seeds.sort_by(|p, q| p.0.total_cmp(&q.0));
                    let tried: Vec<&Seed> = seeds.iter().filter(|sd| sd.0 - (pkmax as f64) < fv.max(lib[sd.1].value) + 0.5).take(n_st).collect();
                    let done: Vec<Result<(etas::search::Finish, i64), String>> = tried
                        .par_iter()
                        .map(|&&(est, gi, tt, ref guess)| {
                            let g = &lib[gi];
                            let h = guess.len();
                            let bound = fv.max(g.value) + 0.5;
                            let finish_of = |mut u: Vec<U>, k: i64| -> Result<(etas::search::Finish, i64), String> {
                                let (mut x, mut ph) = (fl.x[a], ph_a);
                                let mut xs = vec![x];
                                for (j, c) in u.iter().enumerate() {
                                    let nx = step(&Generic::default(), &x, *c).0;
                                    let hit = fin_end(&x, &nx, ph);
                                    ph = advance(&x, &nx, ph);
                                    x = nx;
                                    xs.push(x);
                                    if let Some(End::Done(more)) = hit {
                                        u.truncate(j + 1);
                                        return Ok((etas::search::Finish { value: (j + 1) as f64 + more, u, x: xs, class: 0, prims: Vec::new() }, k));
                                    }
                                }
                                Err(format!("{gi}@{tt} missed the finish"))
                            };
                            if pgate {
                                let rec = std::sync::Mutex::new(Vec::<serde_json::Value>::new());
                                let res: Result<(etas::search::Finish, i64), String> = 'gate: {
                                // stretch by stretch along the aimed flight, from the branch: each solve to the gate
                                // after next, for its earliest crossing, kept up to the next gate's crossing; the first
                                // next gate is the aim's (tick `tt`), the rest every `gstep` ticks, the last solve to the
                                // finish. Nothing is asked of the state at a gate. why the gate after next? the
                                // earliest crossing of one gate came in heading into a wall, and every solve from
                                // there hit within 1-4 ticks (2026-12-10); why stretches? the old routes solved gate to
                                // gate, each from the last one's crossing, never landing on a stored state
                                let line_from = |t: usize| -> Vec<[f64; 3]> {
                                    paths::resample(&g.x[t.min(g.x.len() - 2)..].iter().map(|q| [q[0], q[1], q[2]]).collect::<Vec<_>>(), 0.25)
                                };
                                let cross_at = |t: usize, px: &[X]| -> Option<usize> {
                                    let (nrm, at, lo, hi) = gate_of(gi, t);
                                    let side = |x: &X| (0..3).map(|q| nrm[q] * x[q]).sum::<f64>() - at;
                                    (1..px.len()).find(|&i| side(&px[i - 1]) <= 0.0 && side(&px[i]) > 0.0 && (0..3).all(|q| px[i][q] >= lo[q] && px[i][q] <= hi[q]))
                                };
                                let mut u: Vec<U> = Vec::new();
                                let (mut x, mut near) = (fl.x[a], tt);
                                // the aimed flight's tick the flight is level with (for the guess's length)
                                let mut level = tt.saturating_sub(h);
                                let mut k = 0i64;
                                for stretch in 0.. {
                                    let far = near + gstep;
                                    // `gtable`: to the next gate, for time plus its table; else to the one after
                                    let target = if gtab { near } else { far };
                                    let last_one = target + 10 >= g.u.len();
                                    let goal = if last_one {
                                        gate_goal(&fin, g.u.len() - level + 60)
                                    } else if gtab {
                                        Goal::Table { table: table_of_gate(gi, near), cap: near - level + 40, time_weight: 1.0 }
                                    } else {
                                        let (nrm, at, lo, hi) = gate_of(gi, far);
                                        Goal::Gate { normal: nrm, at, cap: far - level + 40, lo, hi }
                                    };
                                    let want = if last_one { g.u.len() - level } else { target - level + 2 };
                                    let mut gu: Vec<U> = if stretch == 0 {
                                        guess.clone()
                                    } else {
                                        paths::follow(&walls, &x, &line_from(level), &cands, 10, 1.0, phit, 0.0, so.margin, want).0
                                    };
                                    if gu.is_empty() {
                                        gu.push(g.u[level.min(g.u.len() - 1)]);
                                    }
                                    gu.truncate(want);
                                    while gu.len() < want {
                                        gu.push(*gu.last().unwrap());
                                    }
                                    let sp = Problem {
                                        kernel: Generic::default(),
                                        walls: &walls,
                                        x0: x,
                                        goal,
                                        opts: Opts { tol: 1e-6, margin: seam_margin, rate: Rate::new(0.0, DELTA), ..dopts.clone() },
                                    };
                                    let mut s2 = sp.solve(&gu);
                                    // accepted at the library's margin. why? solved at the full one, it presses
                                    // against it and ends just under (0.0071-0.0080 of 0.008, 2026-12-10), and the
                                    // whole flight is polished and judged at the library's margin after
                                    if !s2.feasible {
                                        s2.feasible = Problem { opts: Opts { margin: MARGIN - LOOSE, ..sp.opts.clone() }, ..sp.clone() }.feasible(&s2.plan);
                                    }
                                    if pathdump {
                                        let gx = sp.rollout(&gu);
                                        let clear = |x: &[X], u: &[U]| (0..u.len()).map(|q| sp.worst(&x[q..=q + 1], &u[q..q + 1])).collect::<Vec<f64>>();
                                        let gate = |t: usize| { if t >= g.x.len() { return serde_json::Value::Null; } let (nrm, at, _, _) = gate_of(gi, t); let q = g.x[t]; serde_json::json!({ "p": [q[0], q[1], q[2]], "n": nrm, "at": at, "tick": t }) };
                                        rec.lock().unwrap().push(serde_json::json!({
                                            "stretch": stretch, "level": level, "feasible": s2.feasible,
                                            "near": gate(near), "far": if last_one { serde_json::Value::Null } else { gate(far) },
                                            "guess_x": gx.iter().map(|q| [q[0], q[1], q[2]]).collect::<Vec<_>>(), "guess_clear": clear(&gx, &gu),
                                            "x": s2.plan.x.iter().map(|q| [q[0], q[1], q[2]]).collect::<Vec<_>>(), "clear": clear(&s2.plan.x, &s2.plan.u),
                                        }));
                                    }
                                    if !s2.feasible {
                                        let gx = sp.rollout(&gu);
                                        break 'gate Err(format!(
                                            "{} {gi}@{tt}: stretch {stretch} from t{level} (worst {:.3}, its guess's {:.3})",
                                            if stretch == 0 { "no gate" } else { "no suffix" },
                                            sp.worst(&s2.plan.x, &s2.plan.u),
                                            sp.worst(&gx, &gu)
                                        ));
                                    }
                                    if last_one {
                                        u.extend_from_slice(&s2.plan.u);
                                        break;
                                    }
                                    let Some(m) = cross_at(near, &s2.plan.x) else {
                                        break 'gate Err(format!("{gi}@{tt}: stretch {stretch} missed the gate at t{near}"));
                                    };
                                    u.extend_from_slice(&s2.plan.u[..m]);
                                    x = s2.plan.x[m];
                                    if stretch == 0 {
                                        k = tt as i64 - (a + m) as i64;
                                        if cut && (a + m) as f64 + g.value - tt as f64 >= bound + gslack {
                                            break 'gate Err(format!("cut {gi}@{tt}: crossed at {k:+} (read {est:.1})"));
                                        }
                                    }
                                    level = near;
                                    near = far;
                                }
                                finish_of(u, k)
                                };
                                if pathdump {
                                    let xs = |v: &[X]| v.iter().map(|q| [q[0], q[1], q[2], q[3], q[4], q[5]]).collect::<Vec<_>>();
                                    dump.lock().unwrap().push(serde_json::json!({
                                        "seam": { "flight": gi, "aim_tick": tt, "est": est, "branch_tick": a,
                                            "aim_x": g.x.iter().map(|q| [q[0], q[1], q[2]]).collect::<Vec<_>>(),
                                            "branch_x": fl.x[..=a].iter().map(|q| [q[0], q[1], q[2]]).collect::<Vec<_>>(),
                                            "guess_x": xs(&{ let mut x = fl.x[a]; let mut v = vec![x]; for c in guess { x = step(&Generic::default(), &x, *c).0; v.push(x); } v }),
                                            "stretches": rec.into_inner().unwrap(),
                                            "result": match &res { Ok(_) => "ok".to_string(), Err(e) => e.clone() },
                                            "x": res.as_ref().map(|r| xs(&r.0.x)).unwrap_or_default() }
                                    }));
                                }
                                return res;
                            }
                            for k in (pkmin..=pkmax).rev() {
                                let idx = tt as i64 + k;
                                if idx < 1 || idx as usize + 1 >= g.u.len() {
                                    continue;
                                }
                                let idx = idx as usize;
                                if cut && (a + h) as f64 + g.value - idx as f64 >= bound {
                                    return Err(format!("cut {gi}@{tt} at {k:+} (read {est:.1})"));
                                }
                                let pb = Problem {
                                    kernel: Generic::default(),
                                    walls: &walls,
                                    x0: fl.x[a],
                                    goal: Goal::Reach { target: g.x[idx], scale: [1.0; 6] },
                                    opts: Opts { tol: 1e-6, margin: seam_margin, rate: Rate::new(0.0, DELTA), ..dopts.clone() },
                                };
                                let sol = pb.solve(guess);
                                if !sol.feasible {
                                    continue;
                                }
                                let mut u = sol.plan.u.clone();
                                u.extend_from_slice(&g.u[idx..]);
                                let (mut x, mut ph) = (fl.x[a], ph_a);
                                let mut xs = vec![x];
                                for (j, c) in u.iter().enumerate() {
                                    let nx = step(&Generic::default(), &x, *c).0;
                                    let hit = fin_end(&x, &nx, ph);
                                    ph = advance(&x, &nx, ph);
                                    x = nx;
                                    xs.push(x);
                                    if let Some(End::Done(more)) = hit {
                                        u.truncate(j + 1);
                                        return Ok((etas::search::Finish { value: (j + 1) as f64 + more, u, x: xs, class: 0, prims: Vec::new() }, k));
                                    }
                                }
                                return Err(format!("{gi}@{tt}{k:+} landed but missed the finish"));
                            }
                            Err(format!("no seam {gi}@{tt} (read {est:.1})"))
                        })
                        .collect();
                    let mut landed_k: Vec<i64> = Vec::new();
                    for d in done {
                        match d {
                            Ok((f, k)) => {
                                finishes.push(f);
                                landed_k.push(k);
                            }
                            Err(e) => why_not.push(e),
                        }
                    }
                    println!(
                        "    path seams: {} seeds (best reads {:.1}), {} tried, {} landed at shifts {:?}; {}",
                        seeds.len(),
                        seeds.first().map_or(f64::NAN, |s| s.0),
                        tried.len(),
                        finishes.len(),
                        landed_k,
                        why_not.iter().take(4).cloned().collect::<Vec<_>>().join("; ")
                    );
                }
                finishes.sort_by(|p, q| p.value.total_cmp(&q.value));
                if pathdump {
                    let v = serde_json::json!({ "branch": [fi, a], "items": dump.into_inner().unwrap() });
                    let _ = std::fs::create_dir_all(dir.join("runs/beam/plots"));
                    std::fs::write(dir.join(format!("runs/beam/plots/paths_{name}_{it}.json")), v.to_string()).map_err(|e| e.to_string())?;
                }
                println!(
                    "    paths: {} drawn, {n_path} found, {n_fl} flights rejoined, best reads {:.2}",
                    draws.len(),
                    finishes.first().map_or(f64::NAN, |f| a as f64 + f.value)
                );
                etas::search::Report {
                    finishes,
                    steps: Vec::new(),
                    scores: Vec::new(),
                    kept: Vec::new(),
                    kept_score: Vec::new(),
                    kept_outcome: Vec::new(),
                    kept_parent: Vec::new(),
                    kept_kids: Vec::new(),
                    kept_u: Vec::new(),
                    classes: Vec::new(),
                }
            } else {
                beam_ends(
                    &Generic::default(),
                    &walls,
                    fl.x[a],
                    phases[fi][a],
                    y0,
                    p0,
                    &so,
                    score_s,
                    advance,
                    |_, _| Vec::new(),
                    end,
                )
            };
            // `segsteps`: the segment beam's steps (expanded/cleared/kept and the best kept total)
            if args.iter().any(|a| a == "segsteps") {
                let st: Vec<String> = rep.steps.iter().zip(&rep.scores).enumerate().map(|(j, (q, sc))| format!("t{} {}/{}/{} {:.1}", a + (j + 1) * so.hold, q[0], q[1], q[2], a as f64 + ((j + 1) * so.hold) as f64 + sc[0])).collect();
                println!("    segment steps (expanded/cleared/kept best total): {}", st.join(", "));
                // each step: the best kept's total and the best finish descended from it; the best finish from any
                // kept, and that flight's rank and total; how many kept have a finishing descendant
                println!("    segment lineages: tick | best kept total -> its best finish | best finish of any kept (its rank, total) | kept with a finish");
                for (j, ks) in rep.kept_score.iter().enumerate() {
                    let tt = a + (j + 1) * so.hold;
                    let oc = &rep.kept_outcome[j];
                    let tot = |v: f64| a as f64 + ((j + 1) * so.hold) as f64 + v;
                    let (bi, bo) = oc.iter().enumerate().fold((0, f64::INFINITY), |b, (i, &v)| if v < b.1 { (i, v) } else { b });
                    println!(
                        "      t{tt:3} | {:6.1} -> {:6.1} | {:6.1} ({bi:4}, {:6.1}) | {}",
                        tot(ks[0].0),
                        oc[0] + a as f64,
                        bo + a as f64,
                        ks.get(bi).map_or(f64::NAN, |k| tot(k.0)),
                        oc.iter().filter(|v| v.is_finite()).count()
                    );
                }
            }
            // `complete T,...` (with `segsteps`): kept flights at tick T (ranks 0, 1, 2, 5, 20, 100, and the one with
            // the best finish) completed for real: their controls so far, then the nearest library state's (by
            // position and heading), cut at the finish, polished whole. why? to tell a score that reads too well
            // from a beam that can't fly what it reads
            if let Some(ci) = args.iter().position(|q| q == "complete") {
                let ts: Vec<usize> = args[ci + 1].split(',').map(|q| q.parse().expect("complete T,...")).collect();
                for &tc in &ts {
                    let Some(j) = (tc > a).then(|| (tc - a) / so.hold).and_then(|q| q.checked_sub(1)).filter(|&j| j < rep.kept_u.len()) else {
                        continue;
                    };
                    let oc = &rep.kept_outcome[j];
                    let bi = oc.iter().enumerate().fold((0, f64::INFINITY), |b, (i, &v)| if v < b.1 { (i, v) } else { b }).0;
                    let mut ranks: Vec<usize> = [0, 1, 2, 5, 20, 100].into_iter().filter(|&q| q < rep.kept_u[j].len()).collect();
                    if oc[bi].is_finite() && !ranks.contains(&bi) {
                        ranks.push(bi);
                    }
                    let tick = a + (j + 1) * so.hold;
                    println!("    complete at t{tick}: rank | reads | real (rolled out, polished) | library flight followed");
                    // one at a time. why? seven polishes at once ran a 14 GB node out of memory (2026-12-08)
                    let lines: Vec<String> = ranks
                        .iter()
                        .map(|&k| {
                            let mut parts = Vec::new();
                            let (mut l, mut i) = (j as i64, k);
                            while l >= 0 {
                                parts.push(rep.kept_u[l as usize][i].0.clone());
                                i = rep.kept_parent[l as usize][i] as usize;
                                l -= 1;
                            }
                            let mut u: Vec<U> = lib[fi].u[..a].to_vec();
                            u.extend(parts.into_iter().rev().flatten());
                            let mut xs = r.x[0];
                            let mut ph = 0u8;
                            for c in &u {
                                let nx = step(&Generic::default(), &xs, *c).0;
                                ph = advance(&xs, &nx, ph);
                                xs = nx;
                            }
                            let reads = tick as f64 + rep.kept_score[j][k].0;
                            let sx = speed(&xs).max(1e-9);
                            // every library state in its phase. why not `near_states`? the best-reading flights are
                            // more than a cell from every library flight
                            let mut near: Option<(f64, usize, usize)> = None;
                            for (fl, f) in lib.iter().enumerate() {
                                for (t, s) in f.x.iter().enumerate().take(f.u.len()) {
                                    if phases[fl][t] != ph {
                                        continue;
                                    }
                                    let p: f64 = (0..3).map(|q| (xs[q] - s[q]).powi(2)).sum::<f64>().sqrt();
                                    let c = (3..6).map(|q| xs[q] * s[q]).sum::<f64>() / (sx * speed(s)).max(1e-9);
                                    let d = p + wd * c.clamp(-1.0, 1.0).acos();
                                    if near.is_none_or(|b| d < b.0) {
                                        near = Some((d, fl, t));
                                    }
                                }
                            }
                            let Some((d, g, tg)) = near else {
                                return format!("      {k:4} | {reads:6.1} | no library state in its phase");
                            };
                            u.extend_from_slice(&lib[g].u[tg..]);
                            let mut xs = r.x[0];
                            let mut ph = 0u8;
                            let mut kk = 0;
                            let mut crossed = false;
                            while kk < u.len() + 40 {
                                if kk >= u.len() {
                                    u.push(*u.last().unwrap());
                                }
                                let nx = step(&Generic::default(), &xs, u[kk]).0;
                                let hit = ph >= last && past(&nx) > 0.0 && past(&xs) <= 0.0;
                                ph = advance(&xs, &nx, ph);
                                xs = nx;
                                kk += 1;
                                if hit {
                                    crossed = true;
                                    break;
                                }
                            }
                            u.truncate(kk);
                            let pb = problem(u.len() + 60);
                            let raw = DPlan { x: pb.rollout(&u), u: u.clone() };
                            let rv = if crossed && loose_ok(&pb, &raw) { format!("{:.2}", pb.value(&raw.x)) } else { "hits".into() };
                            let sol = polish(&pb, &u);
                            let pv = if loose_ok(&pb, &sol.plan) { format!("{:.2}", pb.value(&sol.plan.x)) } else { format!("{:.2} (hits)", pb.value(&sol.plan.x)) };
                            format!("      {k:4} | {reads:6.1} | {rv}, {pv} | {g}@{tg} ({d:.2} off)")
                        })
                        .collect();
                    for l in lines {
                        println!("{l}");
                    }
                }
            }
            // `knndebug T` (with `with527`): the library states `est knn` reads the 527's state at tick T by
            if let (Some(k5), Some(i)) = (i527, args.iter().position(|q| q == "knndebug")) {
                let tk: usize = args[i + 1].parse().expect("knndebug T");
                let x = lib[k5].x[tk];
                let ph = phases[k5][tk];
                let mut c: Vec<(f64, f64, f64, usize, usize, f64)> = Vec::new();
                for (fl, f) in lib.iter().enumerate() {
                    if !f.value.is_finite() {
                        continue;
                    }
                    for (t, s) in f.x.iter().enumerate().take(f.u.len()) {
                        if phases[fl][t] != ph {
                            continue;
                        }
                        let p: f64 = (0..3).map(|q| (x[q] - s[q]).powi(2)).sum();
                        let v: f64 = (3..6).map(|q| (x[q] - s[q]).powi(2)).sum();
                        c.push((p + wv * wv * v, p.sqrt(), v.sqrt(), fl, t, togo_at(&x, fl, t)));
                    }
                }
                c.sort_by(|a, b| a.0.total_cmp(&b.0));
                println!("    knndebug t{tk} (527 to go {:.1}, wv {wv}): metric, blocks, b/t, flight@tick, its ticks to go there, read", lib[k5].value - tk as f64);
                for q in c.iter().take(bk) {
                    println!("      {:.2} {:.2} {:.3} {}@{} {:.1} {:.1}", q.0.sqrt(), q.1, q.2, q.3, q.4, lib[q.3].value - q.4 as f64, q.5);
                }
                println!("      knn reads {:?}, blur {:?}", knn(&x, ph).map(|v| v + tk as f64), blur(&x, ph).map(|v| v + tk as f64));
            }
            if let (Some((tr, kr)), 0) = (respawn, it) {
                let j = (tr.saturating_sub(a) / so.hold).saturating_sub(1).min(rep.kept_u.len().saturating_sub(1));
                let tick = a + (j + 1) * so.hold;
                let mut chosen: Vec<usize> = Vec::new();
                for k in 0..rep.kept[j].len() {
                    if chosen.len() >= kr {
                        break;
                    }
                    let xk = &rep.kept[j][k];
                    if chosen.iter().all(|&c| (0..3).map(|q| (xk[q] - rep.kept[j][c][q]).powi(2)).sum::<f64>().sqrt() > 0.3) {
                        chosen.push(k);
                    }
                }
                for &k in &chosen {
                    let mut parts = Vec::new();
                    let (mut l, mut i) = (j as i64, k);
                    while l >= 0 {
                        parts.push(rep.kept_u[l as usize][i].0.clone());
                        i = rep.kept_parent[l as usize][i] as usize;
                        l -= 1;
                    }
                    let mut u: Vec<U> = lib[fi].u[..a].to_vec();
                    u.extend(parts.into_iter().rev().flatten());
                    let mut xs = r.x[0];
                    let mut ph = 0u8;
                    for c in &u {
                        let nx = step(&Generic::default(), &xs, *c).0;
                        ph = advance(&xs, &nx, ph);
                        xs = nx;
                    }
                    let sx = speed(&xs).max(1e-9);
                    let mut near: Option<(f64, usize, usize)> = None;
                    for (fl, f) in lib.iter().enumerate() {
                        for (t, s) in f.x.iter().enumerate().take(f.u.len()) {
                            if phases[fl][t] != ph || !f.value.is_finite() {
                                continue;
                            }
                            let p: f64 = (0..3).map(|q| (xs[q] - s[q]).powi(2)).sum::<f64>().sqrt();
                            let c = (3..6).map(|q| xs[q] * s[q]).sum::<f64>() / (sx * speed(s)).max(1e-9);
                            let d = p + wd * c.clamp(-1.0, 1.0).acos();
                            if near.is_none_or(|b| d < b.0) {
                                near = Some((d, fl, t));
                            }
                        }
                    }
                    if let Some((_, g, tg)) = near {
                        u.extend_from_slice(&lib[g].u[tg..]);
                    }
                    let off: f64 = (0..6).map(|q| (xs[q] - rep.kept[j][k][q]).powi(2)).sum::<f64>().sqrt();
                    if off > 1e-6 {
                        println!("    respawn: rank {k} rebuilt {off:.3} off the kept state");
                    }
                    let reads = tick as f64 + rep.kept_score[j][k].0;
                    pending.push((u, tick, format!(" respawn: rank {k} reads {reads:.1}"), rep.kept_u[j][k].1));
                }
                println!("    respawn: {} kept at t{tick} to start from: ranks {chosen:?}", chosen.len());
            }
            // `segdiag` (with `with527`): each step, the 527's state at the same tick scored among the kept, and the
            // nearest kept to it
            if let (Some(k5), true) = (i527, args.iter().any(|a| a == "segdiag")) {
                let f5 = &lib[k5];
                println!("    segdiag: tick | kept totals | the 527's total, rank | nearest kept (metric, blocks) | kept with a finish, best outcome | fastest kept within 1 block of the 527's line (its t-3..t+3), b/t past the 527 there");
                for (j, ks) in rep.kept_score.iter().enumerate() {
                    let t = (j + 1) * so.hold;
                    let Some(x5) = f5.x.get(a + t) else { break };
                    let tot = |v: f64| a as f64 + t as f64 + v;
                    let s5 = tot(score_s(x5, phases[k5][a + t]));
                    let rank = ks.iter().filter(|k| tot(k.0) < s5).count();
                    let (mut m, mut mp) = (f64::INFINITY, f64::INFINITY);
                    for x in &rep.kept[j] {
                        let p: f64 = (0..3).map(|q| (x[q] - x5[q]).powi(2)).sum();
                        let v: f64 = (3..6).map(|q| (x[q] - x5[q]).powi(2)).sum();
                        if (p + wv * wv * v).sqrt() < m {
                            m = (p + wv * wv * v).sqrt();
                            mp = p.sqrt();
                        }
                    }
                    // the kept states near the 527's line at a tick or three either side, and how much faster the
                    // fastest is than the 527 at its nearest. why? whether the beam makes the 527's speed at all
                    let mut fast = f64::NEG_INFINITY;
                    for x in &rep.kept[j] {
                        let mut best: Option<(f64, f64)> = None;
                        for d in (a + t).saturating_sub(3)..=a + t + 3 {
                            let Some(y) = f5.x.get(d) else { continue };
                            let p: f64 = (0..3).map(|q| (x[q] - y[q]).powi(2)).sum::<f64>().sqrt();
                            if p < 1.0 && best.is_none_or(|b| p < b.0) {
                                best = Some((p, speed(x) - speed(y)));
                            }
                        }
                        if let Some((_, dv)) = best {
                            fast = fast.max(dv);
                        }
                    }
                    let oc = &rep.kept_outcome[j];
                    let nf = oc.iter().filter(|v| v.is_finite()).count();
                    let bo = oc.iter().copied().fold(f64::INFINITY, f64::min) + a as f64;
                    println!(
                        "      t{:3} | {:6.1}..{:6.1} | {s5:6.1} {rank:5} | {m:5.2} {mp:5.2} | {nf} {bo:.1} | {fast:+.3}",
                        a + t,
                        tot(rep.scores[j][0]),
                        tot(rep.scores[j][1])
                    );
                }
            }
            // `followtest`: the suffix from the branch state itself (no segment), against the branch flight's ticks
            if args.iter().any(|a| a == "followtest") {
                let mut fo = so.clone();
                fo.spread.2 = 0;
                fo.width = fwidth;
                fo.cap = 600;
                fo.past_first = 2;
                fo.start = so.start;
                let score_f = |x: &X, ph: u8| follow_score(x, ph);
                let tails_f = |x: &X, ph: u8| -> Vec<Vec<U>> {
                    let mut c: Vec<(f64, usize, usize)> = Vec::new();
                    near_states(x, ph, &mut |fl, t| {
                        let s = &lib_r[fl].x[t];
                        let p: f64 = (0..3).map(|q| (x[q] - s[q]).powi(2)).sum::<f64>().sqrt();
                        if p <= snap && t + so.hold <= lib_r[fl].u.len() {
                            c.push((p, fl, t));
                        }
                    });
                    c.sort_by(|p, q| p.0.total_cmp(&q.0));
                    let mut seen_f = Vec::new();
                    let mut out = Vec::new();
                    for (_, fl, t) in c {
                        if out.len() >= n_tails || seen_f.contains(&fl) {
                            continue;
                        }
                        seen_f.push(fl);
                        out.push(lib_r[fl].u[t..t + so.hold].to_vec());
                    }
                    out
                };
                let fr = beam_ends(&Generic::default(), &walls, fl.x[a], phases[fi][a], lk[a - 1][0], lk[a - 1][1], &fo, score_f, advance, tails_f,
                    |x: &X, nx: &X, ph: u8, _: usize| fin_end(x, nx, ph).unwrap_or(End::Go));
                let tl = fr.finishes.first().map_or(0, |f| f.prims.iter().filter(|&&p| p == etas::search::TAIL).count());
                println!(
                    "  followtest from {fi} at t{a}: the flight {:.2}, followed {:.2} ({} finishes, tails on {tl} of {} steps)",
                    fv,
                    fr.finishes.first().map_or(f64::NAN, |f| a as f64 + f.value),
                    fr.finishes.len(),
                    fr.finishes.first().map_or(0, |f| f.prims.len())
                );
                continue;
            }
            // the best distinct rejoins
            let mut picked: Vec<usize> = Vec::new();
            for (i, f) in rep.finishes.iter().enumerate() {
                if picked.len() >= n_st {
                    break;
                }
                if picked.iter().all(|&j| apart(&f.x, &rep.finishes[j].x) > stapart) {
                    picked.push(i);
                }
            }
            // where each picked one rejoins, if faster than the flight it rejoins (`carry`)
            let joined: Vec<Option<(usize, f64, f64, usize)>> = picked
                .iter()
                .map(|&i| {
                    let f = &rep.finishes[i];
                    let xe = *f.x.last().unwrap();
                    let mut ph = phases[fi][a];
                    for k in 1..f.x.len() {
                        ph = advance(&f.x[k - 1], &f.x[k], ph);
                    }
                    let (_, g, tt) = join_dir(&xe, ph)?;
                    Some((a + f.u.len(), speed(&xe) - speed(&lib[g].x[tt]), lib[g].value, g))
                })
                .collect();
            let carry_of: Vec<Option<usize>> = joined.iter().map(|j| j.and_then(|j| (j.1 > cgain).then_some(j.0))).collect();
            // `cut`: the value to beat, the worse of the flights it was made from
            let made_of: Vec<f64> = joined.iter().map(|j| j.map_or(fv, |j| fv.max(j.2))).collect();
            // each a whole flight: the branch's prefix, the segment, and a suffix to the finish
            let t_suf = Instant::now();
            let whole: Vec<(f64, Option<(f64, Vec<U>)>, String)> = picked
                .par_iter()
                .map(|&i| {
                    let f = &rep.finishes[i];
                    let xe = *f.x.last().unwrap();
                    let mut ph = phases[fi][a];
                    for k in 1..f.x.len() {
                        ph = advance(&f.x[k - 1], &f.x[k], ph);
                    }
                    let mut u: Vec<U> = lib[fi].u[..a].to_vec();
                    u.extend_from_slice(&f.u);
                    let finished = ph >= last && past(&xe) > 0.0;
                    let pred = a as f64 + f.value;
                    let mut how = String::new();
                    if !finished && mode == "grow" {
                        let s0 = Start { x: fl.x[a], ph: phases[fi][a], yaw: lk[a - 1][0], pitch: lk[a - 1][1], rates: so.start };
                        let rank = picked.iter().position(|&p| p == i).unwrap_or(0);
                        match grow_from(&gctx, &s0, &f.u, rank, 0) {
                            Some((_, gu, h)) => {
                                u.truncate(a);
                                u.extend_from_slice(&gu);
                                how = format!(" {h}");
                            }
                            None => return (pred, None, "no suffix".into()),
                        }
                    } else if !finished && mode == "chain" {
                        let Some((_, g, tt)) = join_dir(&xe, ph) else {
                            return (pred, None, "no rejoin".into());
                        };
                        match chain(xe, g, tt, None) {
                            Ok((cu, h)) => {
                                u.extend_from_slice(&cu);
                                how = h;
                            }
                            Err(e) => return (pred, None, e.0),
                        }
                    } else if !finished && mode == "shift" {
                        // the seam onto a later state of the rejoined flight: `seam` ticks solved to land on its
                        // state `k` ticks on from where it would be, the most `k` (from `kmax` down to `kmin`) that
                        // lands; then its controls. why? a faster flight gets there sooner, and landing on a
                        // finished flight's state exactly gives a real suffix
                        let Some((_, g, tt)) = join_dir(&xe, ph) else {
                            return (pred, None, "no rejoin".into());
                        };
                        let n = lib[g].u.len();
                        let h = seam.min(n.saturating_sub(tt + 2 + kmax.max(0) as usize));
                        let mut found = None;
                        // `seamprobe`: past the shift `cut` stops at, still try every shift to `kmin`, to tell a seam
                        // that can't land from one `cut` stopped (the flight is then not kept)
                        let mut cut_k: Option<i64> = None;
                        // the nearest miss: (goal cost, worst clearance, shift)
                        let mut miss: Option<(f64, f64, i64)> = None;
                        if h >= 4 {
                            for k in (kmin..=kmax).rev() {
                                let idx = (tt + h) as i64 + k;
                                if idx <= tt as i64 + 2 || idx as usize >= n {
                                    continue;
                                }
                                // `cut`: the whole flight's ticks, were it to land here, against its parent's
                                if cut && cut_k.is_none() && (a + f.u.len()) as f64 - tt as f64 - k as f64 + lib[g].value >= fv.max(lib[g].value) + 0.5 {
                                    cut_k = Some(k);
                                    if !seamprobe {
                                        break;
                                    }
                                }
                                let idx = idx as usize;
                                let pb = Problem {
                                    kernel: Generic::default(),
                                    walls: &walls,
                                    x0: xe,
                                    goal: Goal::Reach { target: lib[g].x[idx], scale: [1.0; 6] },
                                    opts: Opts { tol: 1e-6, margin: seam_margin, rate: Rate::new(0.0, DELTA), ..dopts.clone() },
                                };
                                let guess: Vec<U> = if pursue == 0 {
                                    lib[g].u[tt..tt + h].to_vec()
                                } else {
                                    let mut gu: Vec<U> = Vec::new();
                                    let mut xw = xe;
                                    while gu.len() < h {
                                        let m0 = gu.len();
                                        let m1 = (m0 + pursue).min(h);
                                        // the rejoined flight's tick matching seam tick m1, from tt to idx
                                        let at = |m: usize| tt + ((m as f64) * (idx - tt) as f64 / h as f64).round() as usize;
                                        let (i0, i1) = (at(m0), at(m1));
                                        let mut wg: Vec<U> = lib[g].u[i0..i1.max(i0 + 1)].to_vec();
                                        wg.resize(m1 - m0, *wg.last().unwrap());
                                        let wp = Problem {
                                            kernel: Generic::default(),
                                            walls: &walls,
                                            x0: xw,
                                            goal: Goal::Reach { target: lib[g].x[i1], scale: [1.0; 6] },
                                            opts: Opts { tol: 1e-6, margin: seam_margin, rate: Rate::new(0.0, DELTA), ..dopts.clone() },
                                        };
                                        let ws = wp.solve(&wg);
                                        xw = *ws.plan.x.last().unwrap();
                                        gu.extend_from_slice(&ws.plan.u);
                                    }
                                    gu
                                };
                                let sol = pb.solve(&guess);
                                if sol.feasible {
                                    found = Some((k, sol.plan.u, idx));
                                    break;
                                }
                                let gv = pb.value(&sol.plan.x);
                                if miss.is_none_or(|m| gv < m.0) {
                                    miss = Some((gv, pb.worst(&sol.plan.x, &sol.plan.u), k));
                                }
                            }
                        }
                        let dv = speed(&xe) - speed(&lib[g].x[tt]);
                        match (found, cut_k) {
                            (Some((k, _, _)), Some(c)) if k <= c => {
                                return (pred, None, format!("cut {g}@{tt} {dv:+.2}b/t: lands at {k:+}, cut below {c:+}"));
                            }
                            (Some((k, su, idx)), _) => {
                                u.extend_from_slice(&su);
                                u.extend_from_slice(&lib[g].u[idx..]);
                                how = format!(" {g}@{tt}{k:+}");
                            }
                            (None, Some(c)) => {
                                return (pred, None, format!("{} {g}@{tt} {dv:+.2}b/t: cut below {c:+}{}", if seamprobe { "no seam" } else { "cut" }, miss.map_or(String::new(), |m| format!(", nearest miss {:.1e} at {:+}, clearance {:.4}", m.0, m.2, m.1))));
                            }
                            (None, None) => return (pred, None, format!("no seam {g}@{tt} {dv:+.2}b/t{}", miss.map_or(String::new(), |m| format!(", nearest miss {:.1e} at {:+}, clearance {:.4}", m.0, m.2, m.1)))),
                        }
                    } else if !finished && mode == "follow" {
                        // the suffix: a narrow beam held to the library's tube, scored by its ticks to go there
                        let sl = looks_from(&f.u, &f.x, lk[a - 1][0]);
                        let (l1, l0) = (sl[sl.len() - 1], if sl.len() > 1 { sl[sl.len() - 2] } else { lk[a - 1] });
                        let mut fo = so.clone();
                fo.spread.2 = 0;
                        fo.width = fwidth;
                        fo.cap = 600;
                        fo.past_first = 2;
                        fo.start = [l1[0] - l0[0], l1[1] - l0[1]];
                        let score_f = |x: &X, ph: u8| follow_score(x, ph);
                        let tails_f = |x: &X, ph: u8| -> Vec<Vec<U>> {
                            let mut c: Vec<(f64, usize, usize)> = Vec::new();
                            near_states(x, ph, &mut |fl, t| {
                                let s = &lib_r[fl].x[t];
                                let p: f64 = (0..3).map(|q| (x[q] - s[q]).powi(2)).sum::<f64>().sqrt();
                                if p <= snap && t + so.hold <= lib_r[fl].u.len() {
                                    c.push((p, fl, t));
                                }
                            });
                            c.sort_by(|p, q| p.0.total_cmp(&q.0));
                            let mut seen_f = Vec::new();
                            let mut out = Vec::new();
                            for (_, fl, t) in c {
                                if out.len() >= n_tails || seen_f.contains(&fl) {
                                    continue;
                                }
                                seen_f.push(fl);
                                out.push(lib_r[fl].u[t..t + so.hold].to_vec());
                            }
                            out
                        };
                        let fr = beam_ends(
                            &Generic::default(),
                            &walls,
                            xe,
                            ph,
                            l1[0],
                            l1[1],
                            &fo,
                            score_f,
                            advance,
                            tails_f,
                            |x: &X, nx: &X, ph: u8, _: usize| fin_end(x, nx, ph).unwrap_or(End::Go),
                        );
                        match fr.finishes.first() {
                            Some(s) => u.extend_from_slice(&s.u),
                            None => return (pred, None, "no suffix".into()),
                        }
                    } else if !finished {
                        if let Some((_, g, tt)) = join_state(&xe, ph, rejoin) {
                            // the seam: `seam` ticks from the rejoin solved to land on the flight's state there
                            // exactly, then its controls. why? its controls alone, from a state 0.15 off, drift
                            // into a wall within 10-35 ticks, too deep for the polish to come back from
                            let h = seam.min(lib[g].u.len().saturating_sub(tt + 2));
                            let mut from_t = tt;
                            if h >= 4 {
                                let pb = Problem {
                                    kernel: Generic::default(),
                                    walls: &walls,
                                    x0: xe,
                                    goal: Goal::Reach { target: lib[g].x[tt + h], scale: [1.0; 6] },
                                    opts: Opts { tol: 1e-6, margin: MARGIN, rate: Rate::new(0.0, DELTA), ..dopts.clone() },
                                };
                                let sol = pb.solve(&lib[g].u[tt..tt + h]);
                                if sol.feasible {
                                    u.extend_from_slice(&sol.plan.u);
                                    from_t = tt + h;
                                } else {
                                    how = format!(" seam missed by {:.1e}", pb.value(&sol.plan.x));
                                }
                            }
                            u.extend_from_slice(&lib[g].u[from_t..]);
                        }
                    }
                    // cut at the finish crossing, or carried on holding the last control to it. why? the gate goal
                    // wants the plan to end at the crossing
                    let mut xs = r.x[0];
                    let mut k = 0;
                    let mut ph = 0u8;
                    let mut crossed = false;
                    while k < u.len() + 40 {
                        if k >= u.len() {
                            u.push(*u.last().unwrap());
                        }
                        let nx = step(&Generic::default(), &xs, u[k]).0;
                        let hit = ph >= last && past(&nx) > 0.0 && past(&xs) <= 0.0;
                        ph = advance(&xs, &nx, ph);
                        xs = nx;
                        k += 1;
                        if hit {
                            crossed = true;
                            break;
                        }
                    }
                    u.truncate(k);
                    if !crossed {
                        return (pred, None, format!("no finish{how}"));
                    }
                    let pb = problem(u.len() + 60);
                    let raw = DPlan { x: pb.rollout(&u), u: u.clone() };
                    if !loose_ok(&pb, &raw) {
                        return (pred, None, format!("hits {:.3}{how}", pb.worst(&raw.x, &raw.u)));
                    }
                    (pred, Some((pb.value(&raw.x), u)), how)
                })
                .collect();
            let suf_s = t_suf.elapsed().as_secs_f64();
            // the best real ones polished, smoothed
            let mut real: Vec<usize> = (0..whole.len()).filter(|&i| whole[i].1.is_some()).collect();
            real.sort_by(|&p, &q| whole[p].1.as_ref().unwrap().0.total_cmp(&whole[q].1.as_ref().unwrap().0));
            real.truncate(npol);
            let polished: Vec<(usize, f64, DPlan, bool)> = real
                .par_iter()
                .map(|&i| {
                    let u = &whole[i].1.as_ref().unwrap().1;
                    let pb = problem(u.len() + 60);
                    let sol = polish(&pb, u);
                    let ok = loose_ok(&pb, &sol.plan);
                    if ok {
                        (i, pb.value(&sol.plan.x), sol.plan, true)
                    } else {
                        // the flight as followed, if the polish left it infeasible
                        let raw = DPlan { x: pb.rollout(u), u: u.clone() };
                        (i, pb.value(&raw.x), raw, false)
                    }
                })
                .collect();
            let worst = lib.iter().map(|f| f.value).fold(f64::NEG_INFINITY, f64::max);
            let mut notes = Vec::new();
            // flights to drop, marked by an infinite value until the round's end. why? indices stay put
            let n_lib0 = lib.len();
            let best_before = lib.iter().map(|f| f.value).fold(f64::INFINITY, f64::min);
            for (i, v, plan, smooth) in polished {
                let (pred, r0, how) = (&whole[i].0, whole[i].1.as_ref().unwrap().0, &whole[i].2);
                let mut note = format!("{pred:.1}->{r0:.2}->{v:.2}{}{how}", if smooth { "" } else { " (unpolished)" });
                let close = lib.iter().position(|g| apart(&g.x, &plan.x) <= sep);
                let add = match close {
                    Some(c) if v < lib[c].value - 1e-3 && (!cut || v < made_of[i] - 1e-3) => {
                        lib[c].value = f64::INFINITY;
                        true
                    }
                    Some(_) => false,
                    None if cut => v < made_of[i] - 1e-3 && (lib.len() < libmax || v < worst),
                    None => lib.len() < libmax || v < worst,
                };
                if add && evict && close.is_none() {
                    // the worse of the flights it was made from that it beat, and still here
                    let src = [Some(fi), joined[i].map(|j| j.3)];
                    let w = src.iter().flatten().filter(|&&q| q < n_lib0 && lib[q].value.is_finite() && v < lib[q].value - 1e-3).max_by(|&&p, &&q| lib[p].value.total_cmp(&lib[q].value));
                    if let Some(&w) = w {
                        lib[w].value = f64::INFINITY;
                        note.push('-');
                    }
                }
                if add {
                    let carry = (pcarry > 0.0).then_some(carry_of[i]).flatten().map(|c| (c, Arc::new(AtomicU32::new(0))));
                    let carried = carry.is_some();
                    // what it owes: the flights it was made from, or what its parent still owed, whichever is less.
                    // why? to count flights kept though worse that a later round improves past that (`late`)
                    let po = lib[fi].owed;
                    let due = po.map_or(made_of[i], |o| o.0.min(made_of[i]));
                    if let Some(o) = po
                        && v < o.0 - 1e-3
                    {
                        late.push((it, o.1, o.0 - v, v < best_before - 1e-3));
                        note.push_str(&format!(" late{}", o.1));
                    }
                    let owed = (v >= due - 1e-3).then(|| (due, po.map_or(1, |o| o.1 + 1)));
                    if owed.is_some() {
                        n_owed.push((it, joined[i].map_or(0.0, |j| j.1)));
                    }
                    let changed = Some((a, joined[i].map_or(a + seglen, |j| j.0) + seam, it));
                    lib.push(LibFlight { value: v, x: plan.x, u: plan.u, carry, owed, changed });
                    note.push(if carried { '*' } else { '+' });
                    if lib.iter().filter(|f| f.value.is_finite()).count() > libmax {
                        let w = (0..lib.len()).filter(|&q| lib[q].value.is_finite()).max_by(|&a, &b| lib[a].value.total_cmp(&lib[b].value)).unwrap();
                        lib[w].value = f64::INFINITY;
                    }
                }
                notes.push(note);
            }
            lib.retain(|f| f.value.is_finite());
            let fails: Vec<String> = whole.iter().filter(|w| w.1.is_none()).map(|w| w.2.clone()).collect();
            let best = lib.iter().map(|f| f.value).fold(f64::INFINITY, f64::min);
            println!(
                "  #{it:3} from {fi} ({fv:.2}) at t{a}{how_b}: {} finishes, {} followed ({suf_s:.1}s), {} failed {:?}, {:.1}s; {} | library {} best {best:.2}",
                rep.finishes.len(),
                picked.len(),
                fails.len(),
                &fails[..if args.iter().any(|q| q == "allfails") { fails.len() } else { fails.len().min(3) }],
                t_it.elapsed().as_secs_f64(),
                notes.join(", "),
                lib.len()
            );
            if (it + 1) % 10 == 0 || it + 1 == seg_iters {
                save(&lib)?;
            }
            // `ckpt K`: also the library every K rounds, to NAME_rN.json. why? to see where in the course the rounds
            // move the library over time, and whether what they leave is the same across seeds (2026-12-10)
            if ckpt > 0 && (it + 1) % ckpt == 0 {
                let mut v = lib.to_vec();
                v.sort_by(|a, b| a.value.total_cmp(&b.value));
                std::fs::write(
                    dir.join(format!("runs/beam/library/{name}_r{}.json", it + 1)),
                    serde_json::to_string(&Library { from, flights: v }).map_err(|e| e.to_string())?,
                )
                .map_err(|e| e.to_string())?;
            }
        }
        println!(
            "seg: {} kept no better than what they were made from ({} of them rejoined faster by {cgain}+ b/t); {} later improved past that ({} a new best): {:?}",
            n_owed.len(),
            n_owed.iter().filter(|o| o.1 > cgain).count(),
            late.len(),
            late.iter().filter(|l| l.3).count(),
            late
        );
        println!("seg: {:.0}s; library to runs/beam/library/{name}.json", t_all.elapsed().as_secs_f64());
        // `flyout`: the library's best flight, flown with port after the 527's way to the door and verified, as
        // runs/relax/beam_NAME.traj.jsonl
        if args.iter().any(|a| a == "flyout") {
            let b = lib.iter().min_by(|p, q| p.value.total_cmp(&q.value)).unwrap();
            let plan = DPlan { u: b.u.clone(), x: b.x.clone() };
            write_flight(dir, course, w, &problem(plan.u.len() + 60), &plan, &format!("beam_{name}"))?;
            println!("(its value {:.3})", b.value);
        }
        return Ok(());
    }
    let mut o = beam_opts(args, r.rates);
    o.finish_phase = last;
    o.cap = get("cap", 700.0) as usize;
    let t0 = Instant::now();
    let rep = beam_tails(
        &Generic::default(),
        &walls,
        &fin,
        r.x[0],
        r.yaw,
        r.pitch,
        &o,
        score,
        advance,
        tails,
    );
    let n_tail = rep.finishes.first().map_or(0, |f| f.prims.iter().filter(|&&p| p == etas::search::TAIL).count());
    println!("the best finish took a tail on {n_tail} of its steps");
    // `diag`: each step's kept flights' scores (as ticks in total, t + score) against how their lineages ended (the
    // best finish descended from them), and the library's best flight scored where it is at that tick
    if args.iter().any(|a| a == "diag") {
        let outcome = &rep.kept_outcome;
        let lb = libs.iter().enumerate().min_by(|a, b| a.1.value.total_cmp(&b.1.value)).map(|p| p.0);
        let mut lph = vec![0u8];
        if let Some(lb) = lb {
            for t in 1..libs[lb].x.len() {
                lph.push(advance(&libs[lb].x[t - 1], &libs[lb].x[t], lph[t - 1]));
            }
        }
        println!("diag: t | library: total, its truth, rank among kept | kept best total -> its outcome | kept best outcome <- its total, rank | kept with a finish");
        let every = get("every", 10.0) as usize;
        for (j, ks) in rep.kept_score.iter().enumerate() {
            if ks.is_empty() || (j % every != 0 && j + 1 != rep.kept_score.len()) {
                continue;
            }
            let t = (j + 1) * o.hold;
            let tot = |s: f64| s + t as f64;
            let lib = lb.filter(|&lb| t < libs[lb].x.len()).map(|lb| {
                let f = tot(score(&libs[lb].x[t], lph[t]));
                let rank = ks.iter().filter(|k| tot(k.0) < f).count();
                format!("{f:6.1} {:6.1} {rank:5}", libs[lb].value)
            });
            let oc = &outcome[j];
            let (bi, bo) = oc.iter().enumerate().min_by(|a, b| a.1.total_cmp(b.1)).map_or((0, f64::NAN), |p| (p.0, *p.1));
            let bt = tot(ks[bi].0);
            let brank = ks.iter().filter(|k| tot(k.0) < bt).count();
            let n_fin = oc.iter().filter(|v| v.is_finite()).count();
            println!(
                "  t{t:3} | {} | {:6.1} -> {:6.1} | {bo:6.1} <- {bt:6.1} {brank:5} | {n_fin}/{}",
                lib.unwrap_or_else(|| "-".into()),
                tot(ks[0].0),
                oc[0],
                ks.len()
            );
        }
        // `trace T,...`: the descendants of the step at tick T's best-scored kept flight, to where they end
        let ticks: Vec<usize> = args
            .iter()
            .position(|a| a == "trace")
            .map_or(Vec::new(), |i| args[i + 1].split(',').map(|v| v.parse().expect("trace T,...")).collect());
        let pos = |x: &X| format!("({:.1} {:.1} {:.1} | {:.2} {:.2} {:.2})", x[0], x[1], x[2], x[3], x[4], x[5]);
        for t0 in ticks {
            let j0 = t0 / o.hold - 1;
            println!("trace from t{t0}: the best kept, total {:.1}, outcome {:.1}", rep.kept_score[j0][0].0 + t0 as f64, outcome[j0][0]);
            let mut set = vec![0u32];
            for j in j0.. {
                let t = (j + 1) * o.hold;
                let lib = lb.and_then(|lb| libs[lb].x.get(t));
                let best = set.iter().min_by(|a, b| rep.kept_score[j][**a as usize].0.total_cmp(&rep.kept_score[j][**b as usize].0)).copied();
                if let Some(b) = best {
                    let x = &rep.kept[j][b as usize];
                    let d = lib.map_or(f64::NAN, |l| (0..3).map(|q| (x[q] - l[q]).powi(2)).sum::<f64>().sqrt());
                    println!(
                        "  t{t:3} {:4} kept, best total {:.1} (kept {:.1}..{:.1}) at {}; {d:.1} blocks from the library's {}",
                        set.len(),
                        rep.kept_score[j][b as usize].0 + t as f64,
                        rep.scores[j][0] + t as f64,
                        rep.scores[j][1] + t as f64,
                        pos(x),
                        lib.map_or("-".into(), |l| pos(l))
                    );
                }
                let kids: u32 = set.iter().map(|&i| rep.kept_kids[j].get(i as usize).copied().unwrap_or(0)).sum();
                let next: Vec<u32> = match rep.kept_parent.get(j + 1) {
                    Some(p) => (0..p.len() as u32).filter(|&i| set.contains(&p[i as usize])).collect(),
                    None => Vec::new(),
                };
                if next.is_empty() {
                    println!("  ends: {kids} children cleared the walls, none kept{}", if kids == 0 { " (walls or out of the fields)" } else { " (outscored)" });
                    break;
                }
                set = next;
            }
        }
    }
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

    let t1 = Instant::now();
    let pb_ref = problem(end + 60);
    let ref_sol = polish(&pb_ref, &r.u[..end + 2]);
    let ref_val = pb_ref.value(&ref_sol.plan.x);
    println!(
        "the 527's controls polished: {ref_val:.3} ({:.0}s)",
        t1.elapsed().as_secs_f64()
    );
    // `keep K`: the best K finishes at least `apart` blocks apart somewhere, polished, to `runs/beam/library/NAME.json`
    // (with `from`, the state they start from too). why? flights with known ticks to go, for a heuristic from
    // finished flights
    let keep = get("keep", 0.0) as usize;
    if keep > 0 {
        let sep = get("apart", 1.0);
        let mut lib: Vec<usize> = Vec::new();
        for (i, f) in rep.finishes.iter().enumerate() {
            if lib.len() >= keep {
                break;
            }
            if lib.iter().all(|&j| apart(&f.x, &rep.finishes[j].x) > sep) {
                lib.push(i);
            }
        }
        // polished, and only those feasible at the loose margin. why polished? an unpolished flight's ticks to go
        // are far above the best from its states: two within 0.1 blocks differed by 6 (2026-12-08)
        let flights: Vec<LibFlight> = lib
            .par_iter()
            .filter_map(|&i| {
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
                loose.feasible(&sol.plan).then(|| LibFlight {
                    value: pb.value(&sol.plan.x),
                    x: sol.plan.x,
                    u: sol.plan.u,
                    carry: None,
                    owed: None,
                    changed: None,
                })
            })
            .collect();
        std::fs::create_dir_all(dir.join("runs/beam/library")).map_err(|e| e.to_string())?;
        let p = dir.join(format!("runs/beam/library/{name}.json"));
        std::fs::write(
            &p,
            serde_json::to_string(&Library { from, flights }).map_err(|e| e.to_string())?,
        )
        .map_err(|e| e.to_string())?;
        println!("library: {} flights to {}", lib.len(), p.display());
    }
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
    // the tick the flight starts from: the door, or (a flight `from` a later tick) the base's state that is its start
    let at_x0 = |t: usize| {
        let x = etas::solve::bounces::flight(state_at(&base, t));
        (0..6).map(|i| (x[i] - pb.x0[i]).abs()).fold(0.0, f64::max)
    };
    let exit = (1..base.rows.len())
        .find(|&t| at_x0(t) <= 1e-5)
        .or_else(|| (1..base.rows.len()).find(|&t| state_at(&base, t).position[2] < super::DOOR_Z))
        .ok_or("no exit")?;
    let door = etas::solve::bounces::flight(state_at(&base, exit));
    let off = (0..6).map(|i| (door[i] - pb.x0[i]).abs()).fold(0.0, f64::max);
    if off > 1e-5 {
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

/// A beam's start: state, phase, look, and the look's change over the last tick (degrees).
#[derive(Clone, Copy)]
struct Start {
    x: X,
    ph: u8,
    yaw: f64,
    pitch: f64,
    rates: [f64; 2],
}

/// What `seg`'s `suffix grow` needs: a segment beam from a start (its finishes' controls and states, best first),
/// a chain onto a library flight (its controls to the finish, or as far as it got), the rejoin, and a walk.
struct Grow<'a> {
    beam: &'a (dyn Fn(&Start) -> Vec<(Vec<U>, Vec<X>)> + Sync),
    chain: &'a (dyn Fn(X, usize, usize) -> Result<Vec<U>, Vec<U>> + Sync),
    join: &'a (dyn Fn(&X, u8) -> Option<(f64, usize, usize)> + Sync),
    walk: &'a (dyn Fn(&Start, &[U]) -> (Start, Option<(f64, usize)>) + Sync),
    pick: usize,
    apart: f64,
    backup: usize,
    depth: usize,
    nrec: usize,
    debug: bool,
}

/// The best flight to the finish from `s` by a segment beam and what follows its rejoins ([`grow_from`]): its
/// ticks, controls, and how.
fn grow(g: &Grow, s: &Start, depth: usize) -> Option<(f64, Vec<U>, String)> {
    let fins = (g.beam)(s);
    if g.debug {
        println!("{:w$}grow at depth {depth}: {} finishes from ({:.1} {:.1} {:.1}), speed {:.2}", "", fins.len(), s.x[0], s.x[1], s.x[2], (s.x[3] * s.x[3] + s.x[4] * s.x[4] + s.x[5] * s.x[5]).sqrt(), w = 4 * depth + 4);
    }
    let mut picked: Vec<usize> = Vec::new();
    for (i, f) in fins.iter().enumerate() {
        if picked.len() >= g.pick {
            break;
        }
        if picked.iter().all(|&j| super::apart(&f.1, &fins[j].1) > g.apart) {
            picked.push(i);
        }
    }
    picked
        .par_iter()
        .enumerate()
        .filter_map(|(rank, &i)| grow_from(g, s, &fins[i].0, rank, depth))
        .min_by(|a, b| a.0.total_cmp(&b.0))
}

/// The rest of a flight from `s` whose first controls `fu` end at a rejoin (or the finish): the chain onto the
/// rejoined flight; or where the chain gets stuck, `backup` ticks back from there, another segment beam ([`grow`]),
/// if `depth` and the rejoin's `rank` allow. why? a beam search that takes existing flights where it can, and
/// searches again where it can't (a faster dive needs its own line through the next one, 2026-12-08).
fn grow_from(g: &Grow, s: &Start, fu: &[U], rank: usize, depth: usize) -> Option<(f64, Vec<U>, String)> {
    let (e, fin) = (g.walk)(s, fu);
    if let Some((v, n)) = fin {
        let mut u = fu.to_vec();
        while u.len() < n {
            u.push(*u.last().unwrap());
        }
        u.truncate(n);
        return Some((v, u, "finish".into()));
    }
    let Some((_, fl, tt)) = (g.join)(&e.x, e.ph) else {
        if g.debug {
            println!("{:w$}rank {rank}: no rejoin at the segment's end", "", w = 4 * depth + 6);
        }
        return None;
    };
    let mut u = fu.to_vec();
    let r = (g.chain)(e.x, fl, tt);
    if g.debug {
        println!("{:w$}rank {rank}: segment {} ticks, rejoins {fl}@{tt}, chain {}", "", fu.len(), match &r { Ok(c) => format!("ok, {} ticks", c.len()), Err(p) => format!("stuck after {} ticks", p.len()) }, w = 4 * depth + 6);
    }
    match r {
        Ok(cu) => {
            u.extend_from_slice(&cu);
            let (_, fin) = (g.walk)(s, &u);
            let (v, n) = fin?;
            while u.len() < n {
                u.push(*u.last().unwrap());
            }
            u.truncate(n);
            Some((v, u, format!("{fl}@{tt}")))
        }
        Err(part) => {
            if depth >= g.depth || rank >= g.nrec {
                return None;
            }
            u.extend_from_slice(&part);
            let keep = u.len().saturating_sub(g.backup).max(1);
            let (s2, _) = (g.walk)(s, &u[..keep]);
            let (v2, u2, how2) = grow(g, &s2, depth + 1)?;
            u.truncate(keep);
            u.extend_from_slice(&u2);
            Some((keep as f64 + v2, u, format!("{fl}@{tt} stuck after {} ticks, then ({how2})", keep)))
        }
    }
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

/// Finished flights: each its states, controls, and ticks from its first state to the finish.
#[derive(Serialize, Deserialize)]
pub struct Library {
    /// The 527's tick past the door the flights start at (`from`).
    pub from: usize,
    pub flights: Vec<LibFlight>,
}

#[derive(Serialize, Deserialize, Clone)]
pub struct LibFlight {
    pub value: f64,
    pub x: Vec<X>,
    pub u: Vec<U>,
    /// `seg carry`: the tick its segment rejoined at, faster than the flight it rejoined, and the times a round
    /// has branched there since
    #[serde(skip)]
    pub carry: Option<(usize, Arc<AtomicU32>)>,
    /// `seg nocut`: kept though no better than the flights it was made from, the value it has yet to beat and
    /// how many generations it has owed it
    #[serde(skip)]
    pub owed: Option<(f64, u32)>,
    /// `seg recent`: the ticks its segment and seam changed (from, to) and the round
    #[serde(skip)]
    pub changed: Option<(usize, usize, usize)>,
}

/// `seg ... tables N`: a gate of the fixed set, its value table (real solves), and each cell's plan to the next gate.
pub struct TGate {
    pub gate: Gate,
    pub point: [f64; 3],
    pub table: Arc<etas::solve::gate::ValueTable>,
    pub plans: Vec<Option<Vec<U>>>,
}

/// The first tick past `from` whose move crosses `g` from behind, inside its window.
fn gate_cross(g: &Gate, x: &[X], from: usize) -> Option<usize> {
    let side = |s: &X| g.sign * s[g.axis] - g.at;
    (from.max(1)..x.len()).find(|&k| side(&x[k - 1]) <= 0.0 && side(&x[k]) > 0.0 && g.in_window(&x[k]))
}

/// Each gate's crossing tick along `x`, in order: a gate missed is `None` and the next is sought from the last found.
fn crossings(gates: &[TGate], x: &[X]) -> Vec<Option<usize>> {
    let mut from = 1;
    gates
        .iter()
        .map(|tg| {
            let c = gate_cross(&tg.gate, x, from);
            if let Some(k) = c {
                from = k + 1;
            }
            c
        })
        .collect()
}

/// The cell of `t`'s table nearest the state `x` past its plane.
fn nearest_cell(t: &etas::solve::gate::ValueTable, x: &X) -> usize {
    let g = &t.gate;
    let past = g.sign * x[g.axis] - g.at;
    let rate = (g.sign * x[3 + g.axis]).max(0.05);
    let c = g.coords(x, past / rate);
    let at: [usize; etas::solve::gate::AXES] = std::array::from_fn(|a| {
        (0..t.nodes[a].len()).min_by(|&i, &j| (t.nodes[a][i] - c[a]).abs().total_cmp(&(t.nodes[a][j] - c[a]).abs())).unwrap()
    });
    etas::solve::gate::ValueTable::index(&t.nodes, &at)
}
