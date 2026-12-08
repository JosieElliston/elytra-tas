//! Route search over the real dynamics: a beam of flights, each tick's move swept through the walls as the
//! generic kernel's L-shaped move, so which side of a corner a flight passes on which tick is part of what it
//! searches. DDP then polishes the flights it finds ([`crate::solve::ddp`]).
//!
//! why not search positions and leave the dynamics to DDP? a position sketch knows which window a route goes
//! through but not how fast or how high it gets there, and DDP under single shooting can't move a flight
//! between basins: the variety has to come from the seeds (docs/optimizer-failure-modes.md).
//!
//! - [`Field`]: the free-space distance to a goal, by Dijkstra over a voxel grid
//! - [`beam`]: the beam over control primitives, a yaw rate held while pitch goes to a target

use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};

use rayon::prelude::*;
use sim::generic::Generic;

use crate::solve::ddp::{U, X, control, lead_of, step};
use crate::solve::gate::Gate;
use crate::solve::walls::Walls;

/// The shortest free path from each cell of a grid to a goal, through cells where the gliding box (feet at
/// the cell's point) clears every wall by `margin`.
pub struct Field {
    pub lo: [f64; 3],
    pub h: f64,
    pub dims: [usize; 3],
    /// Blocks; infinite in a wall or where the goal can't be reached.
    pub d: Vec<f32>,
}

impl Field {
    fn index(&self, c: [usize; 3]) -> usize {
        (c[2] * self.dims[1] + c[1]) * self.dims[0] + c[0]
    }

    /// By Dijkstra over 26 neighbors, Euclidean steps. why not exact? the grid's paths run up to 8% long
    /// off its diagonals, which a heuristic tolerates.
    pub fn geodesic(
        walls: &Walls,
        lo: [f64; 3],
        hi: [f64; 3],
        h: f64,
        margin: f64,
        goal: impl Fn([f64; 3]) -> bool + Sync,
    ) -> Field {
        let dims: [usize; 3] = std::array::from_fn(|i| ((hi[i] - lo[i]) / h).floor() as usize + 1);
        let n = dims[0] * dims[1] * dims[2];
        let point = |k: usize| -> [f64; 3] {
            let c = [
                k % dims[0],
                (k / dims[0]) % dims[1],
                k / (dims[0] * dims[1]),
            ];
            std::array::from_fn(|i| lo[i] + c[i] as f64 * h)
        };
        let free: Vec<bool> = (0..n)
            .into_par_iter()
            .map(|k| {
                let p = point(k);
                walls.covers(p) && walls.clearance(p, p).0 >= margin
            })
            .collect();
        let mut d = vec![f32::INFINITY; n];
        let mut heap = BinaryHeap::new();
        for k in 0..n {
            if free[k] && goal(point(k)) {
                d[k] = 0.0;
                heap.push(Reverse((0u32, k as u32)));
            }
        }
        let mut steps = Vec::new();
        for dz in -1i64..=1 {
            for dy in -1i64..=1 {
                for dx in -1i64..=1 {
                    if (dx, dy, dz) != (0, 0, 0) {
                        let len = ((dx * dx + dy * dy + dz * dz) as f64).sqrt() * h;
                        steps.push(([dx, dy, dz], len as f32));
                    }
                }
            }
        }
        while let Some(Reverse((dk, k))) = heap.pop() {
            let k = k as usize;
            let dk = f32::from_bits(dk);
            if dk > d[k] {
                continue;
            }
            let c = [
                k % dims[0],
                (k / dims[0]) % dims[1],
                k / (dims[0] * dims[1]),
            ];
            for (s, len) in &steps {
                let m: [i64; 3] = std::array::from_fn(|i| c[i] as i64 + s[i]);
                if (0..3).any(|i| m[i] < 0 || m[i] >= dims[i] as i64) {
                    continue;
                }
                let j = ((m[2] as usize * dims[1]) + m[1] as usize) * dims[0] + m[0] as usize;
                // why both ends free? a diagonal past a wall's corner would cut through it
                if !free[j] {
                    continue;
                }
                let nd = dk + len;
                if nd < d[j] {
                    d[j] = nd;
                    // why bits? nonnegative floats order as their bits do
                    heap.push(Reverse((nd.to_bits(), j as u32)));
                }
            }
        }
        Field { lo, h, dims, d }
    }

    /// At `p`: trilinear over the corners that are finite, each read plus its distance to `p`; infinite with
    /// none. why plus the distance? a corner in a wall reads infinite, and a point next to a wall still needs
    /// a value, which its free corners bound.
    pub fn at(&self, p: [f64; 3]) -> f64 {
        let g: [f64; 3] = std::array::from_fn(|i| (p[i] - self.lo[i]) / self.h);
        if (0..3).any(|i| g[i] < 0.0 || g[i] >= (self.dims[i] - 1) as f64) {
            return f64::INFINITY;
        }
        let c: [usize; 3] = std::array::from_fn(|i| g[i].floor() as usize);
        let f: [f64; 3] = std::array::from_fn(|i| g[i] - c[i] as f64);
        let (mut sum, mut wsum) = (0.0, 0.0);
        for corner in 0..8 {
            let o = [corner & 1, (corner >> 1) & 1, corner >> 2];
            let v = self.d[self.index(std::array::from_fn(|i| c[i] + o[i]))] as f64;
            if !v.is_finite() {
                continue;
            }
            let w: f64 = (0..3)
                .map(|i| if o[i] == 1 { f[i] } else { 1.0 - f[i] })
                .product();
            let dist = (0..3)
                .map(|i| ((o[i] as f64 - f[i]) * self.h).powi(2))
                .sum::<f64>()
                .sqrt();
            sum += w * (v + dist);
            wsum += w;
        }
        if wsum > 0.0 {
            sum / wsum
        } else {
            f64::INFINITY
        }
    }
}

/// A control held for [`Opts::hold`] ticks: yaw turning at `rate` degrees a tick, pitch going to `pitch`
/// degrees at most [`Opts::pitch_step`] a tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Prim {
    pub rate: f64,
    pub pitch: f64,
}

#[derive(Debug, Clone)]
pub struct Opts {
    pub prims: Vec<Prim>,
    pub hold: usize,
    /// Degrees a tick; 90 or more is a snap.
    pub pitch_step: f64,
    pub margin: f64,
    /// Flights kept each step.
    pub width: usize,
    /// Dedupe cells: a flight per cell of this size in position (blocks) and velocity (blocks a tick).
    pub fine: [f64; 2],
    /// Diversity: at most `quota.2` flights per cell of `quota.0` blocks in position and `quota.1` blocks a tick
    /// in velocity. why velocity too? early on every flight is in a few position cells, and a quota on position
    /// alone kept a tenth of them, whatever their speed.
    pub quota: (f64, f64, usize),
    /// Reserve: the best flight of each position cell of `reserve.0` blocks is kept whenever its score is within
    /// `reserve.1` of the step's best, up to `reserve.2` of `width`. why? the score is greedy: a route the long
    /// way round reads worse for most of it, and with no reserve the beam drops it before it pays.
    pub reserve: (f64, f64, f64),
    /// Stop once this many ticks past the first finish.
    pub past_first: usize,
    pub cap: usize,
}

/// A flight in the beam: its state, its look, and how it got here.
#[derive(Debug, Clone)]
struct Node {
    x: X,
    yaw: f64,
    pitch: f64,
    score: f64,
    parent: u32,
    /// The controls of the last step, `(lead, pitch)` radians.
    u: Vec<U>,
}

/// A flight that reached the gate.
#[derive(Debug, Clone)]
pub struct Finish {
    /// Ticks, secant-timed as `Problem::value` times a plane: `n - past / rate`.
    pub value: f64,
    pub u: Vec<U>,
    pub x: Vec<X>,
}

pub struct Report {
    pub finishes: Vec<Finish>,
    /// Per step: flights expanded, children that cleared the walls, kept.
    pub steps: Vec<[usize; 3]>,
    /// Per step: the best score kept, and the worst.
    pub scores: Vec<[f64; 2]>,
    /// Per step: the states kept, best first.
    pub kept: Vec<Vec<X>>,
}

fn past_of(gate: &Gate) -> impl Fn(&X) -> f64 + Sync {
    let normal = gate.normal();
    let at = gate.at;
    move |x: &X| normal[0] * x[0] + normal[1] * x[1] + normal[2] * x[2] - at
}

/// A child of a step: a flight still going, or one that crossed the gate during it, with its value and the
/// step's controls up to the crossing.
enum Kid {
    Live(Node),
    Done(f64, u32, Vec<U>),
}

/// The beam from `x0` (looking `yaw`, `pitch` degrees) to `gate`. `score` ranks flights at equal ticks: an
/// estimate of the ticks still to go.
#[allow(clippy::too_many_arguments)]
pub fn beam(
    k: &Generic,
    walls: &Walls,
    gate: &Gate,
    x0: X,
    yaw: f64,
    pitch: f64,
    o: &Opts,
    score: impl Fn(&X) -> f64 + Sync,
) -> Report {
    let score = &score;
    let past = &past_of(gate);
    let normal = gate.normal();
    let mut layers: Vec<Vec<Node>> = vec![vec![Node {
        x: x0,
        yaw,
        pitch,
        score: score(&x0),
        parent: 0,
        u: vec![],
    }]];
    // value, layer of the parent, parent, the last step's controls
    let mut done: Vec<(f64, usize, u32, Vec<U>)> = Vec::new();
    let mut steps = Vec::new();
    let mut scores = Vec::new();
    let mut kept_x = Vec::new();
    let mut first: Option<usize> = None;
    let mut t = 0;
    while t < o.cap && first.is_none_or(|f| t < f + o.past_first) {
        let live = layers.last().unwrap();
        if live.is_empty() {
            break;
        }
        let kids: Vec<Kid> = live
            .par_iter()
            .enumerate()
            .flat_map_iter(|(pi, n)| {
                o.prims.iter().filter_map(move |p| {
                    let (mut x, mut yaw, mut pitch) = (n.x, n.yaw, n.pitch);
                    let mut u = Vec::with_capacity(o.hold);
                    for i in 0..o.hold {
                        yaw += p.rate;
                        pitch += (p.pitch - pitch).clamp(-o.pitch_step, o.pitch_step);
                        let c = control(lead_of(&x, yaw), pitch);
                        let (nx, corners) = step(k, &x, c);
                        for l in corners.windows(2) {
                            if !walls.covers(l[1]) || walls.clearance(l[0], l[1]).0 < o.margin {
                                return None;
                            }
                        }
                        u.push(c);
                        if past(&nx) > 0.0 && past(&x) <= 0.0 {
                            if !gate.in_window(&nx) {
                                return None;
                            }
                            let rate = normal[0] * nx[3] + normal[1] * nx[4] + normal[2] * nx[5];
                            let value = (t + i + 1) as f64 - past(&nx) / rate.max(0.05);
                            return Some(Kid::Done(value, pi as u32, u));
                        }
                        x = nx;
                    }
                    let s = score(&x);
                    s.is_finite().then_some(Kid::Live(Node {
                        x,
                        yaw,
                        pitch,
                        score: s,
                        parent: pi as u32,
                        u,
                    }))
                })
            })
            .collect();
        let n_kids = kids.len();
        let mut next = Vec::new();
        for kid in kids {
            match kid {
                Kid::Live(n) => next.push(n),
                Kid::Done(v, pi, u) => {
                    first.get_or_insert(t);
                    done.push((v, layers.len() - 1, pi, u));
                }
            }
        }
        let kept = prune(next, o);
        steps.push([live.len(), n_kids, kept.len()]);
        let lo = kept.iter().map(|n| n.score).fold(f64::INFINITY, f64::min);
        let hi = kept
            .iter()
            .map(|n| n.score)
            .fold(f64::NEG_INFINITY, f64::max);
        scores.push([lo, hi]);
        kept_x.push(kept.iter().map(|n| n.x).collect());
        layers.push(kept);
        t += o.hold;
    }
    let mut finishes: Vec<Finish> = done
        .into_iter()
        .map(|(value, layer, pi, last)| {
            let mut parts = vec![last];
            let (mut l, mut i) = (layer, pi as usize);
            while l > 0 {
                let n = &layers[l][i];
                parts.push(n.u.clone());
                i = n.parent as usize;
                l -= 1;
            }
            let u: Vec<U> = parts.into_iter().rev().flatten().collect();
            let mut x = vec![x0];
            for c in &u {
                x.push(step(k, x.last().unwrap(), *c).0);
            }
            Finish { value, u, x }
        })
        .collect();
    finishes.sort_by(|a, b| a.value.total_cmp(&b.value));
    Report {
        finishes,
        steps,
        scores,
        kept: kept_x,
    }
}

/// A step's survivors: the best per fine cell, then at most the quota per coarse cell, then the best `width`.
fn prune(mut kids: Vec<Node>, o: &Opts) -> Vec<Node> {
    kids.sort_by(|a, b| a.score.total_cmp(&b.score));
    let cell = |x: &X, a: f64, b: f64| -> [i64; 6] {
        std::array::from_fn(|i| (x[i] / if i < 3 { a } else { b }).floor() as i64)
    };
    let mut fine: HashMap<[i64; 6], ()> = HashMap::new();
    let mut coarse: HashMap<[i64; 6], usize> = HashMap::new();
    let mut out = Vec::new();
    let mut taken = vec![false; kids.len()];
    if let Some(best) = kids.first().map(|n| n.score) {
        let mut seen: HashMap<[i64; 3], ()> = HashMap::new();
        let cap = (o.reserve.2 * o.width as f64) as usize;
        for (i, n) in kids.iter().enumerate() {
            if out.len() >= cap || n.score > best + o.reserve.1 {
                break;
            }
            let c = cell(&n.x, o.reserve.0, 1.0);
            if seen.insert([c[0], c[1], c[2]], ()).is_none() {
                fine.insert(cell(&n.x, o.fine[0], o.fine[1]), ());
                *coarse.entry(cell(&n.x, o.quota.0, o.quota.1)).or_insert(0) += 1;
                taken[i] = true;
                out.push(n.clone());
            }
        }
    }
    for (i, n) in kids.into_iter().enumerate() {
        if out.len() >= o.width {
            break;
        }
        if taken[i] || fine.insert(cell(&n.x, o.fine[0], o.fine[1]), ()).is_some() {
            continue;
        }
        let q = coarse.entry(cell(&n.x, o.quota.0, o.quota.1)).or_insert(0);
        if *q >= o.quota.2 {
            continue;
        }
        *q += 1;
        out.push(n);
    }
    out
}
