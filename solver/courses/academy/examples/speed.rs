//! Microbenchmarks of the solver's reusable parts, single-threaded, on states from the academy tape
//! (`lqmbda_34.02.tas`): each gliding tick's position, its velocity as the tick's move, and the next tick's rotation as
//! a `(lead, pitch)` control; then `JITTER` copies of each with the position and velocity shaken, as a solver's trial
//! states would be.
//!
//! - `kernel`: a tick on the generic kernel in `f64` and `f32`, `ddp::step` in `f64`, `Jet<8>` and num-dual's
//!   `DualSVec64<8>`, and the backward pass's Hessian by hand and by second-order duals
//! - `clearance`: `Walls::clearance` against the implementation it replaced, on each tick's nine legs
//!
//! `cargo run --release -p academy --example speed -- kernel|clearance`

use std::hint::black_box;
use std::path::Path;
use std::time::Instant;

use etas::course::Course;
use etas::solve::ddp::{self, X};
use etas::solve::walls::Walls;
use etas::tape::Tape;
use sim::generic::ghost::l_move;
use sim::generic::num_dual::{Dual2SVec64, DualSVec64};
use sim::generic::{Generic, Jet};
use sim::state::{FlightState, Input};

const TAPE: &str = "lqmbda_34.02.tas";
const JITTER: usize = 20;

/// The best of five runs of `f`, over `n` operations: seconds an operation.
fn time<R>(name: &str, n: usize, mut f: impl FnMut() -> R) -> f64 {
    let mut best = f64::INFINITY;
    for _ in 0..5 {
        let t = Instant::now();
        black_box(f());
        best = best.min(t.elapsed().as_secs_f64());
    }
    println!("{name:>44}: {:8.1} ns", best / n as f64 * 1e9);
    best / n as f64
}

fn heading(x: &X) -> f64 {
    (-x[3]).atan2(x[5])
}

/// The tape's gliding ticks as states and controls, and their jittered copies.
fn ticks() -> Vec<(X, [f64; 2])> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let tape = Tape::read(&dir.join(TAPE)).unwrap();
    let r = &tape.rows;
    let mut out = Vec::new();
    for t in 1..r.len() - 1 {
        if r[t - 1].ground || r[t].ground || r[t + 1].ground {
            continue;
        }
        let p = r[t].pos;
        let x: X = [p[0], p[1], p[2], p[0] - r[t - 1].pos[0], p[1] - r[t - 1].pos[1], p[2] - r[t - 1].pos[2]];
        if x[3] * x[3] + x[5] * x[5] < 1e-6 {
            continue;
        }
        let u = [(r[t + 1].yaw as f64).to_radians() - heading(&x), (r[t + 1].pitch as f64).to_radians()];
        out.push((x, u));
    }
    // xorshift, so the inputs are the same every run
    let mut s = 0x9E3779B97F4A7C15u64;
    let mut r = move || {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        (s >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
    };
    let n = out.len();
    for i in 0..n * JITTER {
        let (mut x, mut u) = out[i % n];
        for v in &mut x[..3] {
            *v += 0.3 * r();
        }
        for v in &mut x[3..] {
            *v += 0.05 * r();
        }
        u[0] += 0.1 * r();
        u[1] = (u[1] + 0.1 * r()).clamp(-1.5, 1.5);
        out.push((x, u));
    }
    out
}

fn kernel() {
    let k = Generic::default();
    let xs = ticks();
    let n = xs.len();
    println!("{n} ticks");
    let ins64: Vec<(FlightState<f64>, Input<f64>)> = xs
        .iter()
        .map(|(x, u)| {
            (
                FlightState { pos: [x[0], x[1], x[2]], vel: [x[3], x[4], x[5]] },
                Input { yaw: (heading(x) + u[0]).to_degrees(), pitch: u[1].to_degrees() },
            )
        })
        .collect();
    let ins32: Vec<(FlightState<f32>, Input<f32>)> = ins64
        .iter()
        .map(|(s, i)| {
            (
                FlightState { pos: s.pos.map(|v| v as f32), vel: s.vel.map(|v| v as f32) },
                Input { yaw: i.yaw as f32, pitch: i.pitch as f32 },
            )
        })
        .collect();
    time("Generic::step f64 (yaw given)", n, || ins64.iter().map(|(s, i)| k.step(s, i).vel[0]).sum::<f64>());
    time("Generic::step f32 (yaw given)", n, || ins32.iter().map(|(s, i)| k.step(s, i).vel[0]).sum::<f32>());
    let s64 = time("ddp::step f64", n, || xs.iter().map(|(x, u)| ddp::step::<f64>(&k, x, *u).0[0]).sum::<f64>());
    let jet = time("ddp::step Jet<8>", n, || {
        xs.iter()
            .map(|(x, u)| {
                let z: [Jet<8>; 8] = std::array::from_fn(|i| Jet::var(if i < 6 { x[i] } else { u[i - 6] }, i));
                let xd: [Jet<8>; 6] = std::array::from_fn(|i| z[i]);
                ddp::step(&k, &xd, [z[6], z[7]]).0[3].re
            })
            .sum::<f64>()
    });
    let dual = time("ddp::step DualSVec64<8>", n, || {
        xs.iter()
            .map(|(x, u)| {
                let z: [DualSVec64<8>; 8] = std::array::from_fn(|i| {
                    DualSVec64::<8>::from_re(if i < 6 { x[i] } else { u[i - 6] }).derivative(i)
                });
                let xd: [DualSVec64<8>; 6] = std::array::from_fn(|i| z[i]);
                ddp::step(&k, &xd, [z[6], z[7]]).0[3].re
            })
            .sum::<f64>()
    });
    println!("Jet<8> {:.1}x the f64 step, DualSVec64<8> {:.1}x", jet / s64, dual / s64);
    let w = [1.0, 0.5, -0.7];
    let hand = time("vel_next_hess (by hand)", n, || {
        xs.iter()
            .map(|(x, u)| ddp::vel_next_hess(&k, [x[3], x[4], x[5]], *u, w).map_or(0.0, |h| h[0][4]))
            .sum::<f64>()
    });
    let duals = time("the same by Dual2SVec64<5>", n, || {
        xs.iter()
            .map(|(x, u)| {
                let z5 = [x[3], x[4], x[5], u[0], u[1]];
                let d: [Dual2SVec64<5>; 5] =
                    std::array::from_fn(|i| Dual2SVec64::<5>::from_re(z5[i]).derivative(i));
                let v = ddp::vel_next(&k, [d[0], d[1], d[2]], [d[3], d[4]]);
                (v[0] * w[0] + v[1] * w[1] + v[2] * w[2]).re
            })
            .sum::<f64>()
    });
    println!("Hessian by hand {:.1}x faster than by duals", duals / hand);
}

/// A tick's nine legs, as `ddp::tick_legs` makes them on the L: the move's, the server's by the new velocity, and by
/// the old one.
fn nine_legs(k: &Generic, x: &X, u: [f64; 2]) -> [[[f64; 3]; 2]; 9] {
    let (n, _) = ddp::step::<f64>(k, x, u);
    let pos = [x[0], x[1], x[2]];
    let npos = [n[0], n[1], n[2]];
    let (vn, vo) = ([n[3], n[4], n[5]], [x[3], x[4], x[5]]);
    let mut out = [[[0.0; 3]; 2]; 9];
    for (s, (p, v)) in [(pos, vn), (npos, vn), (npos, vo)].into_iter().enumerate() {
        let [a, b, e] = l_move(p, v);
        out[3 * s] = [p, a];
        out[3 * s + 1] = [a, b];
        out[3 * s + 2] = [b, e];
    }
    out
}

fn clearance() {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let (_, world) = Course::load(dir).unwrap();
    let k = Generic::default();
    let xs = ticks();
    let pts: Vec<[f64; 3]> = xs.iter().map(|(x, _)| [x[0], x[1], x[2]]).collect();
    let walls = Walls::around(&world, &pts, 14.0, 1.0);
    let legs: Vec<[[f64; 3]; 2]> = xs.iter().flat_map(|(x, u)| nine_legs(&k, x, *u)).collect();
    let n = legs.len();
    let at_range = legs.iter().filter(|[a, b]| walls.clearance(*a, *b).0 >= walls.range).count();
    println!("{n} legs, {:.0}% with nothing within range", 100.0 * at_range as f64 / n as f64);
    let bad = legs.iter().filter(|[a, b]| walls.clearance(*a, *b) != walls.clearance_reference(*a, *b)).count();
    assert_eq!(bad, 0, "clearance differs from the reference");
    let new = time("Walls::clearance", n, || legs.iter().map(|[a, b]| walls.clearance(*a, *b).0).sum::<f64>());
    let old = time("Walls::clearance_reference", n, || {
        legs.iter().map(|[a, b]| walls.clearance_reference(*a, *b).0).sum::<f64>()
    });
    println!("clearance {:.2}x faster than the reference", old / new);
}

fn main() {
    match std::env::args().nth(1).as_deref() {
        Some("kernel") => kernel(),
        Some("clearance") => clearance(),
        a => panic!("{a:?}? kernel or clearance"),
    }
}
