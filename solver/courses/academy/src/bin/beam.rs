//! Phase `beam`: route search from the start room's door to `g2` (the shaft after the turn east) by a beam
//! over the real dynamics ([`etas::search`]), with no human seed, then DDP from the flights it finds.
//!
//! - `field`: the free-space distance to `g2`, and along the 527 its distance, speed and the ticks it has
//!   left, to `runs/beam/along.csv`, for the time-to-go estimate.
//! - `run NAME [key value]...`: the beam and its polish, to `runs/beam/NAME.json`. Keys: `width`, `hold`,
//!   `quota` (cell blocks), `vquota` (its velocity cell), `per` (flights per cell), `pstep` (pitch degrees a tick), `speed` (the estimate's
//!   blocks a tick), `gain` (its ticks per block a tick of speed), `polish` (flights to polish), `prims`
//!   (`coarse` or `fine`), `energy` (flag: score by energy, `eff` its fraction), `rcell`, `slack`, `rfrac` (the
//!   reserve: see `etas::search::Opts::reserve`), `through K` (score by a field through the north wall's
//!   opening `K` only, as `field` lists them), `history` (flag) and `ahead T` (diversity by class, as
//!   `etas::search::Sides`; `reach`, `cper` flights a class, with `slack` and `rfrac`).
//!
//! As of 2026-12-07 (commit after 4606c42), from the 527's door state, margin 0.008, no server legs (as `door`), the
//! 527's own controls polished the same way reading 115.93:
//! - Scored by free distance at a cruising speed, the beam takes the shortest way, slit C/D (x about -12), and
//!   dives early: best 149 ticks, 141 polished. Scored by energy (`energy`, `eff` 0.54 fits the 527's distance
//!   to its ticks left at t0, t80 and t100 alike), 134 and 127.
//! - The 527's own states score better than anything the beam keeps at every step, so the score isn't what
//!   loses its route: the beam never threads slit A (x -43, a block wide), the long way round. Its nearest kept
//!   state drifts from the 527's past 2 blocks by t40-60 at every width, hold and primitive set tried.
//! - Held to one opening (`through`), slit A finds 117.6 and polishes to 115.37-115.70 (12 of 16 flights) with
//!   side basins at 116.3, 116.9 and 118; slit B 116.7-117.1; the doorway 140.9, C 134.5, D 137.9, as `door`
//!   found (20+ ticks slower). About 6 s a beam (`prims fine`, width 3000, hold 4) and 4 s a field.
//! - The beam's value ranks flights loosely (its 13th polishes best), and the polish keeps the primitives'
//!   steps in pitch: DDP moves controls that barely matter only a little (docs/optimizer-failure-modes.md, 6).
//! - Open (no `through`), diversified by class (`history`, `ahead`; 2026-12-07), slit A still dies: best polished
//!   131.9 by history, 135.7-138.5 ahead 30 or both, against 131.9 with neither, and the nearest kept state is 12
//!   blocks off the 527's by t40, sooner than with neither. Compared by conflicting sides, 1-6 classes a step are
//!   within the reserve's slack by history (hashed as sets, thousands, up to 125k among a step's children), 6-114
//!   ahead, which are mostly which block of the north wall a coast would hit. Before the wall a flight is in open
//!   air, so neither descriptor tells an A-bound flight from a C-bound one; what kept A alive under `through` was a
//!   score that wants A, so its flights line up.
//!
//! `cargo run --release -p academy --bin beam -- PHASE`

use std::path::Path;
use std::time::Instant;

use rayon::prelude::*;
use serde::Serialize;

use etas::course::Course;
use etas::search::{Field, Opts as BeamOpts, Prim, beam};
use etas::solve::bounces::{flight, state_at};
use etas::solve::ddp::{Goal, Opts, Problem, U, X, control, lead_of};
use etas::solve::gate::Gate;
use etas::solve::walls::Walls;
use etas::trajectory::Trajectory;
use sim::generic::Generic;
use world::World;

/// As `door`: the flight whose door state starts the search, the door plane, and the value solves' margin.
const REFERENCE: &str = "runs/slabland/f527_0.3.traj.jsonl";
const DOOR_Z: f64 = 205.0;
const MARGIN: f64 = 0.008;
const LOOSE: f64 = 0.003;
/// The field's cell, blocks. why 0.5? the hall's window slits are about a block wide.
const CELL: f64 = 0.5;

fn g2() -> Gate {
    Gate {
        axis: 1,
        sign: -1.0,
        at: -152.0,
        lo: [-17.0, 19.7],
        hi: [33.0, 69.7],
    }
}

struct Reference {
    x: Vec<X>,
    u: Vec<U>,
    yaw: f64,
    pitch: f64,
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
    // the look the door state was flown with: the tick before it
    let i = &rec.rows[exit - 1].input;
    Ok(Reference {
        x,
        u,
        yaw: i.yaw,
        pitch: i.pitch,
    })
}

fn walls_for(w: &World, r: &Reference) -> Walls {
    let pts: Vec<[f64; 3]> = r.x.iter().take(200).map(|x| [x[0], x[1], x[2]]).collect();
    Walls::around(w, &pts, 14.0, 1.0)
}

/// The hall's north wall, through its middle: every way from the hall to the shaft crosses it.
const WALL_Z: f64 = 100.5;

/// An opening in the hall's north wall: its bounds `[x0, y0, x1, y1]`, and its free cells as runs along x,
/// `[x0, x1, y]`.
struct Opening {
    bounds: [f64; 4],
    runs: Vec<[f64; 3]>,
}

const SCAN: f64 = 0.25;

/// The openings in the hall's north wall: connected free cells (4 neighbors, `SCAN` apart) on the plane
/// `z = WALL_Z`, west first.
fn openings(walls: &Walls) -> Vec<Opening> {
    let (x0, y0, h) = (-60.0, 170.0, SCAN);
    let (nx, ny) = (281, 141);
    let free: Vec<bool> = (0..nx * ny)
        .map(|k| {
            let p = [x0 + (k % nx) as f64 * h, y0 + (k / nx) as f64 * h, WALL_Z];
            walls.covers(p) && walls.clearance(p, p).0 >= MARGIN
        })
        .collect();
    let mut label = vec![usize::MAX; nx * ny];
    let mut n = 0;
    for k in 0..nx * ny {
        if !free[k] || label[k] != usize::MAX {
            continue;
        }
        let mut stack = vec![k];
        label[k] = n;
        while let Some(c) = stack.pop() {
            let (cx, cy) = (c % nx, c / nx);
            for (dx, dy) in [(1i64, 0i64), (-1, 0), (0, 1), (0, -1)] {
                let (mx, my) = (cx as i64 + dx, cy as i64 + dy);
                if mx < 0 || my < 0 || mx >= nx as i64 || my >= ny as i64 {
                    continue;
                }
                let m = my as usize * nx + mx as usize;
                if free[m] && label[m] == usize::MAX {
                    label[m] = n;
                    stack.push(m);
                }
            }
        }
        n += 1;
    }
    let mut out: Vec<Opening> = (0..n)
        .map(|_| Opening {
            bounds: [
                f64::INFINITY,
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::NEG_INFINITY,
            ],
            runs: vec![],
        })
        .collect();
    for cy in 0..ny {
        let mut cx = 0;
        while cx < nx {
            let l = label[cy * nx + cx];
            if l == usize::MAX {
                cx += 1;
                continue;
            }
            let start = cx;
            while cx < nx && label[cy * nx + cx] == l {
                cx += 1;
            }
            let (a, b, y) = (
                x0 + start as f64 * h,
                x0 + (cx - 1) as f64 * h,
                y0 + cy as f64 * h,
            );
            let o = &mut out[l];
            o.bounds = [
                o.bounds[0].min(a),
                o.bounds[1].min(y),
                o.bounds[2].max(b),
                o.bounds[3].max(y),
            ];
            o.runs.push([a, b, y]);
        }
    }
    out.sort_by(|a, b| a.bounds[0].total_cmp(&b.bounds[0]));
    out
}

/// `walls` with every opening of the north wall but `keep` shut by a thin slab over its free cells, for a field
/// held to one opening.
fn through(walls: &Walls, keep: usize) -> Walls {
    let h = SCAN / 2.0 + 0.01;
    let shut: Vec<world::Aabb> = openings(walls)
        .iter()
        .enumerate()
        .filter(|&(i, _)| i != keep)
        .flat_map(|(_, o)| {
            o.runs.iter().map(|r| world::Aabb {
                min: [r[0] - h, r[2] - h, WALL_Z - 0.05],
                max: [r[1] + h, r[2] + h, WALL_Z + 0.05],
            })
        })
        .collect();
    walls.with_boxes(&shut)
}

fn field(walls: &Walls) -> Field {
    let g = g2();
    let lo = walls.lo.map(|v| v as f64);
    let hi = walls.hi.map(|v| v as f64 + 1.0);
    Field::geodesic(walls, lo, hi, CELL, MARGIN, move |p| {
        -p[1] > g.at && p[0] >= g.lo[0] && p[0] <= g.hi[0] && p[2] >= g.lo[1] && p[2] <= g.hi[1]
    })
}

fn gate_problem<'a>(walls: &'a Walls, x0: X, cap: usize) -> Problem<'a> {
    let g = g2();
    let goal = Goal::Gate {
        normal: g.normal(),
        at: g.at,
        cap,
        lo: [g.lo[0], f64::NEG_INFINITY, g.lo[1]],
        hi: [g.hi[0], f64::INFINITY, g.hi[1]],
    };
    Problem {
        kernel: Generic::default(),
        walls,
        x0,
        goal,
        opts: Opts {
            tol: 1e-6,
            margin: MARGIN,
            ..Opts::default()
        },
    }
}

/// The field's downhill direction at `p`, unit, by central differences.
fn downhill(f: &Field, p: [f64; 3]) -> [f64; 3] {
    let e = 0.25;
    let g: [f64; 3] = std::array::from_fn(|i| {
        let (mut a, mut b) = (p, p);
        a[i] += e;
        b[i] -= e;
        let (fa, fb) = (f.at(a), f.at(b));
        if fa.is_finite() && fb.is_finite() {
            (fb - fa) / (2.0 * e)
        } else {
            0.0
        }
    });
    let n = g.iter().map(|v| v * v).sum::<f64>().sqrt().max(1e-9);
    g.map(|v| v / n)
}

fn along(dir: &Path, w: &World) -> Result<(), String> {
    let r = reference(dir)?;
    let walls = walls_for(w, &r);
    for (i, b) in openings(&walls).iter().map(|o| o.bounds).enumerate() {
        println!(
            "opening {i}: x {:.2}..{:.2}, y {:.2}..{:.2}",
            b[0], b[2], b[1], b[3]
        );
    }
    let t0 = Instant::now();
    let f = field(&walls);
    let finite = f.d.iter().filter(|v| v.is_finite()).count();
    println!(
        "field: dims {:?} ({} cells, {} reach the gate) in {:.1}s",
        f.dims,
        f.d.len(),
        finite,
        t0.elapsed().as_secs_f64()
    );
    let end = r.x.iter().position(|x| x[1] < 152.0).ok_or("no g2")?;
    let prev = &r.x[end - 1];
    let tau = (prev[1] - 152.0) / (prev[1] - r.x[end][1]);
    let arrive = (end - 1) as f64 + tau;
    println!("the 527 reaches g2 {arrive:.2} ticks after its door state");
    let mut csv = String::from("t,left,dist,speed,along,y\n");
    for (t, x) in r.x[..end].iter().enumerate() {
        let p = [x[0], x[1], x[2]];
        let d = f.at(p);
        let dh = downhill(&f, p);
        let sp = (x[3] * x[3] + x[4] * x[4] + x[5] * x[5]).sqrt();
        let al = x[3] * dh[0] + x[4] * dh[1] + x[5] * dh[2];
        csv += &format!(
            "{t},{:.3},{d:.3},{sp:.4},{al:.4},{:.3}\n",
            arrive - t as f64,
            x[1]
        );
        if t % 10 == 0 {
            println!(
                "t{t:3}: left {:6.2} dist {d:7.2} speed {sp:.3} along {al:.3} y {:.1}",
                arrive - t as f64,
                x[1]
            );
        }
    }
    std::fs::create_dir_all(dir.join("runs/beam")).map_err(|e| e.to_string())?;
    std::fs::write(dir.join("runs/beam/along.csv"), csv).map_err(|e| e.to_string())?;
    Ok(())
}

#[derive(Serialize)]
struct Flown {
    beam: f64,
    polished: Option<f64>,
    feasible: bool,
    path: Vec<[f64; 3]>,
    polished_path: Vec<[f64; 3]>,
    /// Polished controls as `[yaw, pitch]` degrees.
    look: Vec<[f64; 2]>,
}

#[derive(Serialize)]
struct Out {
    args: Vec<String>,
    reference: f64,
    reference_path: Vec<[f64; 3]>,
    finishes: usize,
    steps: Vec<[usize; 3]>,
    kept: Vec<Vec<X>>,
    hold: usize,
    seconds: f64,
    flights: Vec<Flown>,
}

fn prims(kind: &str) -> Vec<Prim> {
    let (rates, pitches): (Vec<f64>, Vec<f64>) = match kind {
        "coarse" => (
            vec![-12.0, -5.0, -2.0, 0.0, 2.0, 5.0, 12.0],
            vec![-40.0, -20.0, -8.0, 0.0, 10.0, 25.0, 45.0, 70.0],
        ),
        "fine" => (
            vec![
                -20.0, -12.0, -7.0, -4.0, -2.0, -1.0, 0.0, 1.0, 2.0, 4.0, 7.0, 12.0, 20.0,
            ],
            vec![
                -50.0, -35.0, -22.0, -12.0, -6.0, -2.0, 0.0, 4.0, 10.0, 18.0, 28.0, 40.0, 55.0,
                75.0,
            ],
        ),
        _ => panic!("prims {kind}?"),
    };
    rates
        .iter()
        .flat_map(|&rate| pitches.iter().map(move |&pitch| Prim { rate, pitch }))
        .collect()
}

fn path(x: &[X]) -> Vec<[f64; 3]> {
    x.iter().map(|x| [x[0], x[1], x[2]]).collect()
}

/// The greatest distance between two paths at equal ticks, over the shorter.
fn apart(a: &[X], b: &[X]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(p, q)| (0..3).map(|i| (p[i] - q[i]).powi(2)).sum::<f64>().sqrt())
        .fold(0.0, f64::max)
}

fn run(dir: &Path, w: &World, args: &[String]) -> Result<(), String> {
    let name = args.first().ok_or("run NAME")?;
    let get = |k: &str, d: f64| -> f64 {
        args.iter()
            .position(|a| a == k)
            .and_then(|i| args.get(i + 1))
            .and_then(|v| v.parse().ok())
            .unwrap_or(d)
    };
    let kind = args
        .iter()
        .position(|a| a == "prims")
        .and_then(|i| args.get(i + 1))
        .map_or("coarse", |s| s.as_str());
    let r = reference(dir)?;
    let walls = walls_for(w, &r);
    let f = match args
        .iter()
        .position(|a| a == "through")
        .and_then(|i| args.get(i + 1))
    {
        Some(k) => {
            let k: usize = k.parse().map_err(|_| "through K")?;
            let held = through(&walls, k);
            let f = field(&held);
            let p = [r.x[0][0], r.x[0][1], r.x[0][2]];
            println!(
                "through opening {k}: {:?}; the door state's distance {:.1} (all open: {:.1})",
                openings(&walls)[k].bounds,
                f.at(p),
                field(&walls).at(p)
            );
            f
        }
        None => field(&walls),
    };
    let o = BeamOpts {
        prims: prims(kind),
        hold: get("hold", 4.0) as usize,
        pitch_step: get("pstep", 90.0),
        margin: MARGIN,
        width: get("width", 3000.0) as usize,
        fine: [0.25, 0.02],
        quota: (
            get("quota", 2.0),
            get("vquota", 0.1),
            get("per", 4.0) as usize,
        ),
        reserve: (get("rcell", 4.0), get("slack", 15.0), get("rfrac", 0.5)),
        sides: {
            let (hist, ahead) = (
                args.iter().any(|a| a == "history"),
                get("ahead", 0.0) as usize,
            );
            (hist || ahead > 0).then(|| etas::search::Sides {
                reach: get("reach", 0.5),
                history: hist,
                ahead,
                per: get("cper", 2.0) as usize,
                slack: get("slack", 15.0),
                frac: get("rfrac", 0.5),
            })
        },
        past_first: 12,
        cap: 200,
    };
    let (speed, gain, eff) = (get("speed", 1.85), get("gain", 0.0), get("eff", 0.54));
    let energy = args.iter().any(|a| a == "energy");
    // ticks to go. `energy`: the free distance at a fraction `eff` of the speed the flight's energy is worth
    // at the gate's height, `sqrt(s^2 + 2 g (y - 152))`; else at a cruising speed, less a credit for speed
    // toward the gate
    let score = |x: &X| {
        let p = [x[0], x[1], x[2]];
        let d = f.at(p);
        if !d.is_finite() {
            return f64::INFINITY;
        }
        if energy {
            let s2 = x[3] * x[3] + x[4] * x[4] + x[5] * x[5];
            let se = (s2 + 2.0 * sim::generic::GRAVITY * (x[1] - 152.0))
                .max(0.01)
                .sqrt();
            return d / (eff * se);
        }
        let dh = downhill(&f, p);
        let al = x[3] * dh[0] + x[4] * dh[1] + x[5] * dh[2];
        d / speed - gain * al
    };
    let t0 = Instant::now();
    let rep = beam(
        &Generic::default(),
        &walls,
        &g2(),
        r.x[0],
        r.yaw,
        r.pitch,
        &o,
        score,
    );
    let secs = t0.elapsed().as_secs_f64();
    println!(
        "beam: {} finishes in {secs:.1}s; steps (expanded, clear, kept):",
        rep.finishes.len()
    );
    for (i, s) in rep.steps.iter().enumerate() {
        if i % 3 == 0 {
            let t = (i + 1) * o.hold;
            let mine = r.x.get(t).map_or(f64::NAN, &score);
            let [lo, hi] = rep.scores[i];
            // the kept state nearest the 527's, in position and in velocity
            let near = r.x.get(t).map_or((f64::NAN, f64::NAN), |rx| {
                rep.kept[i]
                    .iter()
                    .map(|x| {
                        let dp = (0..3).map(|j| (x[j] - rx[j]).powi(2)).sum::<f64>().sqrt();
                        let dv = (3..6).map(|j| (x[j] - rx[j]).powi(2)).sum::<f64>().sqrt();
                        (dp + 10.0 * dv, dp, dv)
                    })
                    .min_by(|a, b| a.0.total_cmp(&b.0))
                    .map_or((f64::NAN, f64::NAN), |m| (m.1, m.2))
            });
            println!(
                "  t{t:3} classes: {} among children, {} kept",
                rep.classes[i][0], rep.classes[i][1]
            );
            println!(
                "  t{t:3} nearest the 527: {:.2} blocks, {:.3} b/t",
                near.0, near.1
            );
            println!(
                "  t{t:3} {s:?}  kept scores {:.1}..{:.1} (+t {:.1}..{:.1}); the 527's {:.1} (+t {:.1})",
                lo,
                hi,
                lo + t as f64,
                hi + t as f64,
                mine,
                mine + t as f64
            );
        }
    }
    // the reference, polished the same way, for the comparison
    let pb_ref = gate_problem(&walls, r.x[0], 200);
    let end = r.x.iter().position(|x| x[1] < 152.0).unwrap();
    let ref_sol = pb_ref.solve(&r.u[..end + 2]);
    let ref_val = pb_ref.value(&ref_sol.plan.x);
    println!("the 527's controls polished: {ref_val:.3}");
    // the best finishes that differ: each at least `sep` blocks from every one picked before it
    let n_pol = get("polish", 24.0) as usize;
    let mut picked: Vec<usize> = Vec::new();
    for (i, fin) in rep.finishes.iter().enumerate() {
        if picked.len() >= n_pol {
            break;
        }
        if picked
            .iter()
            .all(|&j| apart(&fin.x, &rep.finishes[j].x) > 2.0)
        {
            picked.push(i);
        }
    }
    let flights: Vec<Flown> = picked
        .par_iter()
        .map(|&i| {
            let fin = &rep.finishes[i];
            let pb = gate_problem(&walls, r.x[0], fin.u.len() + 40);
            let sol = pb.solve(&fin.u);
            let loose = Problem {
                opts: Opts {
                    margin: MARGIN - LOOSE,
                    ..pb.opts.clone()
                },
                ..pb.clone()
            };
            let feasible = loose.feasible(&sol.plan);
            let mut near = r.yaw;
            let look = sol
                .plan
                .u
                .iter()
                .zip(&sol.plan.x)
                .map(|(u, x)| {
                    let (inp, yaw) = etas::solve::ddp::input_at(x, u, near);
                    near = yaw;
                    [yaw, inp.pitch as f64]
                })
                .collect();
            Flown {
                beam: fin.value,
                polished: Some(pb.value(&sol.plan.x)),
                feasible,
                path: path(&fin.x),
                polished_path: path(&sol.plan.x),
                look,
            }
        })
        .collect();
    let fin_classes: std::collections::HashSet<u64> =
        rep.finishes.iter().map(|f| f.class).collect();
    println!("finishes: {} classes", fin_classes.len());
    for (k, fl) in flights.iter().enumerate() {
        println!(
            "  #{k:2}: beam {:7.2}  polished {:7.2} {}",
            fl.beam,
            fl.polished.unwrap(),
            if fl.feasible { "" } else { "INFEASIBLE" }
        );
    }
    let out = Out {
        args: args.to_vec(),
        reference: ref_val,
        reference_path: path(&ref_sol.plan.x),
        finishes: rep.finishes.len(),
        steps: rep.steps,
        kept: rep
            .kept
            .into_iter()
            .map(|k| k.into_iter().take(400).collect())
            .collect(),
        hold: o.hold,
        seconds: secs,
        flights,
    };
    std::fs::create_dir_all(dir.join("runs/beam")).map_err(|e| e.to_string())?;
    let p = dir.join(format!("runs/beam/{name}.json"));
    std::fs::write(&p, serde_json::to_string(&out).map_err(|e| e.to_string())?)
        .map_err(|e| e.to_string())?;
    println!("wrote {}", p.display());
    Ok(())
}

fn main() -> Result<(), String> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let (_course, world): (Course, World) = Course::load(dir)?;
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(|a| a.as_str()) {
        Some("field") => along(dir, &world),
        Some("run") => run(dir, &world, &args[1..]),
        p => Err(format!("{p:?}?")),
    }
}
