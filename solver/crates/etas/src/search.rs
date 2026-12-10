//! Route search over the real dynamics: a beam of flights, each tick's move swept through the walls as the
//! generic kernel's L-shaped move, so which side of a corner a flight passes on which tick is part of what it
//! searches. DDP then polishes the flights it finds ([`crate::solve::ddp`]).
//!
//! why not search positions and leave the dynamics to DDP? a position sketch knows which window a route goes
//! through but not how fast or how high it gets there, and DDP under single shooting can't move a flight
//! between basins: the variety has to come from the seeds (docs/tasing-tips/single-shooting-moves-everything.md).
//!
//! - [`Grid`], [`Field`]: the free-space distance to a goal, by Dijkstra over a voxel grid, and alternative routes
//!   by penalizing the cells near the routes found before
//! - [`beam`]: the beam over control primitives, a yaw rate held while pitch goes to a target
//! - [`Sides`]: a flight's class by which side of each nearby box it passes, for the beam's diversity
//! - [`taut`]: routes in position space, grid paths under random weights pulled taut and merged, for placing
//!   waypoints

use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};
use std::sync::Arc;

use rayon::prelude::*;
use sim::generic::Generic;
use sim::generic::ghost::{HALF_WIDTH, HEIGHT};
use world::Aabb;

use crate::solve::ddp::{U, X, absolute_yaw, control, input_at, lead_of, step};
use crate::solve::gate::Gate;
use crate::solve::walls::Walls;

pub mod taut;

/// The free cells of a voxel grid, where the gliding box (feet at the cell's point) clears every wall by
/// `margin`, and the goal's cells: what [`Field`]s are computed over.
pub struct Grid {
    pub lo: [f64; 3],
    pub h: f64,
    pub dims: [usize; 3],
    pub free: Vec<bool>,
    goal: Vec<bool>,
}

/// The 26 neighbor offsets and their lengths in cells.
fn neighbors() -> Vec<([i64; 3], f32)> {
    let mut steps = Vec::new();
    for dz in -1i64..=1 {
        for dy in -1i64..=1 {
            for dx in -1i64..=1 {
                if (dx, dy, dz) != (0, 0, 0) {
                    steps.push(([dx, dy, dz], ((dx * dx + dy * dy + dz * dz) as f32).sqrt()));
                }
            }
        }
    }
    steps
}

impl Grid {
    pub fn new(
        walls: &Walls,
        lo: [f64; 3],
        hi: [f64; 3],
        h: f64,
        margin: f64,
        goal: impl Fn([f64; 3]) -> bool + Sync,
    ) -> Grid {
        let dims: [usize; 3] = std::array::from_fn(|i| ((hi[i] - lo[i]) / h).floor() as usize + 1);
        let n = dims[0] * dims[1] * dims[2];
        let mut g = Grid {
            lo,
            h,
            dims,
            free: vec![],
            goal: vec![],
        };
        let free: Vec<bool> = (0..n)
            .into_par_iter()
            .map(|k| {
                let p = g.point(k);
                walls.covers(p) && walls.clearance(p, p).0 >= margin
            })
            .collect();
        let goal = (0..n)
            .into_par_iter()
            .map(|k| free[k] && goal(g.point(k)))
            .collect();
        g.free = free;
        g.goal = goal;
        g
    }

    fn cell(&self, k: usize) -> [usize; 3] {
        [
            k % self.dims[0],
            (k / self.dims[0]) % self.dims[1],
            k / (self.dims[0] * self.dims[1]),
        ]
    }

    fn point(&self, k: usize) -> [f64; 3] {
        let c = self.cell(k);
        std::array::from_fn(|i| self.lo[i] + c[i] as f64 * self.h)
    }

    fn index(&self, c: [usize; 3]) -> usize {
        (c[2] * self.dims[1] + c[1]) * self.dims[0] + c[0]
    }

    /// The neighbor of cell `k` by offset `s`, if on the grid.
    fn step(&self, k: usize, s: [i64; 3]) -> Option<usize> {
        let c = self.cell(k);
        let m: [i64; 3] = std::array::from_fn(|i| c[i] as i64 + s[i]);
        if (0..3).any(|i| m[i] < 0 || m[i] >= self.dims[i] as i64) {
            return None;
        }
        Some(self.index(std::array::from_fn(|i| m[i] as usize)))
    }

    /// The least cost from each cell to the goal, by Dijkstra over 26 neighbors through free cells, a step
    /// costing its length times the mean of its ends' `weight` (1 with none). why not exact? the grid's paths
    /// run up to 8% long off its diagonals, which a heuristic tolerates.
    pub fn field(&self, weight: Option<&[f32]>) -> Field {
        self.field_to(&self.goal, weight)
    }

    /// Weights that make steps near walls dearer: `1 + extra (1 - c / reach)` for a cell whose box clears the
    /// walls by `c` under `reach` blocks, else 1. why? a field's shortest ways hug walls, and a flight aimed along
    /// one is aimed at a wall.
    pub fn near_walls(&self, walls: &Walls, reach: f64, extra: f64) -> Vec<f32> {
        (0..self.free.len())
            .into_par_iter()
            .map(|k| {
                if !self.free[k] {
                    return 1.0;
                }
                let p = self.point(k);
                let c = walls.clearance(p, p).0;
                (1.0 + extra * (1.0 - c / reach).max(0.0)) as f32
            })
            .collect()
    }

    /// [`Grid::field`] to the cells of `goal` instead of the grid's own.
    pub fn field_to(&self, goal: &[bool], weight: Option<&[f32]>) -> Field {
        let seed: Vec<f32> = goal
            .iter()
            .map(|&g| if g { 0.0 } else { f32::INFINITY })
            .collect();
        self.field_seeded(&seed, weight)
    }

    /// The least cost to the goal through a cell of `ball`, then on by `next`. why not the distance to the ball's
    /// middle plus the middle's distance on? that aims every flight at the middle, wherever the best way through
    /// the ball is, so moving the middle a little reorders flights.
    pub fn through(&self, ball: &[bool], next: &Field, weight: Option<&[f32]>) -> Field {
        let seed: Vec<f32> = ball
            .iter()
            .zip(&next.d)
            .map(|(&b, &v)| if b { v } else { f32::INFINITY })
            .collect();
        self.field_seeded(&seed, weight)
    }

    /// [`Grid::field`] from cells already holding a cost to go, `seed` (infinite for none).
    pub fn field_seeded(&self, seed: &[f32], weight: Option<&[f32]>) -> Field {
        let n = self.free.len();
        let w = |k: usize| weight.map_or(1.0, |w| w[k]);
        let mut d = vec![f32::INFINITY; n];
        let mut heap = BinaryHeap::new();
        for k in 0..n {
            if seed[k].is_finite() && self.free[k] {
                d[k] = seed[k];
                heap.push(Reverse((seed[k].to_bits(), k as u32)));
            }
        }
        let steps = neighbors();
        while let Some(Reverse((dk, k))) = heap.pop() {
            let k = k as usize;
            let dk = f32::from_bits(dk);
            if dk > d[k] {
                continue;
            }
            for (s, len) in &steps {
                // why both ends free? a diagonal past a wall's corner would cut through it
                let Some(j) = self.step(k, *s).filter(|&j| self.free[j]) else {
                    continue;
                };
                let nd = dk + len * self.h as f32 * 0.5 * (w(k) + w(j));
                if nd < d[j] {
                    d[j] = nd;
                    // why bits? nonnegative floats order as their bits do
                    heap.push(Reverse((nd.to_bits(), j as u32)));
                }
            }
        }
        Field {
            lo: self.lo,
            h: self.h,
            dims: self.dims,
            d,
        }
    }

    /// The path down `f` from the free cell nearest `p` to the goal, by steepest descent over neighbors.
    pub fn path(&self, f: &Field, p: [f64; 3]) -> Vec<[f64; 3]> {
        let c: [usize; 3] = std::array::from_fn(|i| {
            (((p[i] - self.lo[i]) / self.h).round().max(0.0) as usize).min(self.dims[i] - 1)
        });
        let start = self.index(c);
        let steps = neighbors();
        // the finite cell nearest the start, within two cells
        let mut k = std::iter::once(start)
            .chain(steps.iter().filter_map(|(s, _)| self.step(start, *s)))
            .chain(
                steps
                    .iter()
                    .filter_map(|(s, _)| self.step(start, [2 * s[0], 2 * s[1], 2 * s[2]])),
            )
            .find(|&j| f.d[j].is_finite());
        let mut out = Vec::new();
        while let Some(j) = k {
            out.push(self.point(j));
            if self.goal[j] {
                break;
            }
            k = steps
                .iter()
                .filter_map(|(s, _)| self.step(j, *s))
                .filter(|&m| f.d[m] < f.d[j])
                .min_by(|&a, &b| f.d[a].total_cmp(&f.d[b]));
        }
        out
    }

    /// The fraction of cells within `radius` blocks of `p` that are free: low in a slit, about half beside a
    /// flat wall.
    pub fn free_fraction(&self, p: [f64; 3], radius: f64) -> f64 {
        let r = (radius / self.h).ceil() as i64;
        let c: [i64; 3] = std::array::from_fn(|i| ((p[i] - self.lo[i]) / self.h).round() as i64);
        let (mut free, mut all) = (0usize, 0usize);
        for dz in -r..=r {
            for dy in -r..=r {
                for dx in -r..=r {
                    let m = [c[0] + dx, c[1] + dy, c[2] + dz];
                    if (0..3).any(|i| m[i] < 0 || m[i] >= self.dims[i] as i64)
                        || ((dx * dx + dy * dy + dz * dz) as f64).sqrt() * self.h > radius
                    {
                        continue;
                    }
                    all += 1;
                    free +=
                        usize::from(self.free[self.index(std::array::from_fn(|i| m[i] as usize))]);
                }
            }
        }
        free as f64 / all.max(1) as f64
    }

    /// The cells within `radius` blocks of `p`.
    /// Seeds for [`Grid::field_seeded`]: `value` at each free goal cell, infinite elsewhere. why? a field to a
    /// gate whose crossings are worth different amounts, as the distance on from each, chains stretches.
    pub fn goal_seed(&self, value: impl Fn([f64; 3]) -> f64 + Sync) -> Vec<f32> {
        (0..self.free.len())
            .into_par_iter()
            .map(|k| {
                if self.goal[k] {
                    value(self.point(k)) as f32
                } else {
                    f32::INFINITY
                }
            })
            .collect()
    }

    pub fn ball(&self, p: [f64; 3], radius: f64) -> Vec<bool> {
        let mut w = vec![0.0f32; self.free.len()];
        self.penalize(&mut w, &[p], radius, 1.0);
        w.iter().map(|&v| v > 0.0).collect()
    }

    /// Weights for a field held near `path`: 1 within `radius` blocks of it, `outside` elsewhere. why not the
    /// penalized field a route was found in? that one also carries every earlier route's penalty downstream, where
    /// routes share the way, and steers a beam into detours it can't fly.
    pub fn corridor(&self, path: &[[f64; 3]], radius: f64, outside: f32) -> Vec<f32> {
        let mut w = vec![0.0f32; self.free.len()];
        self.penalize(&mut w, path, radius, 1.0);
        w.iter()
            .map(|&v| if v > 0.0 { 1.0 } else { outside })
            .collect()
    }

    /// Add `by` to `weight` at every cell within `radius` blocks of a point of `path`, once per cell.
    pub fn penalize(&self, weight: &mut [f32], path: &[[f64; 3]], radius: f64, by: f32) {
        let r = (radius / self.h).ceil() as i64;
        let mut hit = std::collections::HashSet::new();
        for p in path {
            let c: [i64; 3] =
                std::array::from_fn(|i| ((p[i] - self.lo[i]) / self.h).round() as i64);
            for dz in -r..=r {
                for dy in -r..=r {
                    for dx in -r..=r {
                        let m = [c[0] + dx, c[1] + dy, c[2] + dz];
                        if (0..3).any(|i| m[i] < 0 || m[i] >= self.dims[i] as i64) {
                            continue;
                        }
                        if ((dx * dx + dy * dy + dz * dz) as f64).sqrt() * self.h > radius {
                            continue;
                        }
                        hit.insert(self.index(std::array::from_fn(|i| m[i] as usize)));
                    }
                }
            }
        }
        for k in hit {
            weight[k] += by;
        }
    }
}

/// The least cost from each cell of a [`Grid`] to its goal.
pub struct Field {
    pub lo: [f64; 3],
    pub h: f64,
    pub dims: [usize; 3],
    /// Blocks (weighted); infinite in a wall or where the goal can't be reached.
    pub d: Vec<f32>,
}

impl Field {
    fn index(&self, c: [usize; 3]) -> usize {
        (c[2] * self.dims[1] + c[1]) * self.dims[0] + c[0]
    }

    /// The free distance: [`Grid::field`] unweighted.
    pub fn geodesic(
        walls: &Walls,
        lo: [f64; 3],
        hi: [f64; 3],
        h: f64,
        margin: f64,
        goal: impl Fn([f64; 3]) -> bool + Sync,
    ) -> Field {
        Grid::new(walls, lo, hi, h, margin, goal).field(None)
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
/// degrees at most [`Opts::pitch_step`] a tick; or, by [`Opts::carry`], both reached otherwise.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Prim {
    pub rate: f64,
    pub pitch: f64,
    /// Pitch jumps to `pitch` on the first tick, whatever `pitch_step` or `carry` say.
    pub snap: bool,
    /// Relative: `rate` and `pitch` are what the yaw rate and pitch rate change by each tick, degrees a tick
    /// a tick, from where the last step left them, whatever `carry` says. why? an absolute target far from
    /// the look is a big change wherever the look is, and these are small ones from anywhere; with
    /// [`Opts::rough`] the score picks between the two kinds.
    pub rel: bool,
    /// Look: hold the control itself, `rate` degrees of lead off the velocity's heading (taken each tick) and
    /// pitch `pitch` from the first tick, whatever `carry` says. why? jerky and simple: the polish smooths, and
    /// the 527's pull-out holds a look 55-180 degrees off its heading pointing down (a brake, t17-24) that no
    /// held yaw rate makes.
    pub look: bool,
}

/// The primitive index of a child that followed a tail ([`beam_tails`]).
pub const TAIL: u16 = u16::MAX;
const NO_PRIM: Prim = Prim {
    rate: 0.0,
    pitch: 0.0,
    snap: false,
    rel: false,
    look: false,
};

/// Finishes a [`Report`] keeps, the best.
pub const FINISHES: usize = 2000;


/// How a step's look goes from where the last step left it to its primitive's. why not always `Step`? flights
/// whose controls jump every step polish to blocky pitch, and the TAS's pitch is a slow wave.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Carry {
    /// The yaw rate at once, pitch by at most [`Opts::pitch_step`] a tick.
    Step,
    /// Pitch follows a critically damped response toward its target, the yaw rate a first-order lag, with a
    /// time constant of this many ticks: 10-90% of a held target's change takes about 3.4 of them in pitch and
    /// 2.2 in the yaw rate, whose constant shrinks with the cosine of pitch. Both keep a continuous rate.
    Damp(f64),
    /// Pitch and the yaw rate each in a straight line over the step, from where the last step ended to the
    /// primitive's, which they reach on its last tick: continuous, with kinks between steps.
    Ramp,
}

/// Pitch stays within the kernel's continuous range unless `Carry::Step`: all the way looking down, and short of
/// straight up, where the game's tables give a dead tick.
pub const PITCH_RANGE: (f64, f64) = (sim::generic::PITCH_MIN, sim::generic::PITCH_MAX);

fn clamp_pitch(p: f64) -> f64 {
    p.clamp(PITCH_RANGE.0, PITCH_RANGE.1)
}

/// A critically damped response with rate `w` per tick, over one tick: the offset from the target `e` and its
/// rate `v`, exactly.
fn damp(e: f64, v: f64, w: f64) -> (f64, f64) {
    let a = (-w).exp();
    let k = v + w * e;
    ((e + k) * a, (v - w * k) * a)
}

#[derive(Debug, Clone)]
pub struct Opts {
    pub prims: Vec<Prim>,
    pub hold: usize,
    /// Degrees a tick; 90 or more is a snap. Only for `Carry::Step`.
    pub pitch_step: f64,
    pub carry: Carry,
    /// The yaw rate and pitch rate at the start, degrees a tick.
    pub start: [f64; 2],
    /// Ticks the score charges per degree a tick of change in a rate: the summed `|change of pitch rate| +
    /// |cos pitch| |change of yaw rate|` so far, times this, joins the score that ranks flights (not the
    /// finishes' values). why? nothing else in the score tells a smooth flight from a jerky one, and the yaw
    /// rate's term fades to nothing as pitch nears vertical, where yaw hardly matters.
    pub rough: f64,
    /// Yaw rates are arcs: degrees a tick the look moves sideways on the sphere, the yaw changing by `rate / cos
    /// pitch` (at most 180). Pitch's steps stay as they are. why? horizontal and vertical velocity aren't
    /// symmetric, so pitch's step shouldn't depend on yaw, but near vertical yaw moves the look little, and a
    /// dive can come out facing any way (the 527 turns 98 degrees in a tick at its t241).
    pub arc: bool,
    /// The least cosine of pitch `arc` divides by. why? at 90 every arc rate is a half turn of yaw, and near it
    /// the step between rates is tens of degrees, while the 527 turns its heading a steady 20 degrees a tick
    /// pointing straight down (t17-21); a floor makes yaw rates there plain yaw degrees over the floor.
    pub arc_floor: f64,
    pub margin: f64,
    /// The clearance a tail ([`beam_tails`]) keeps. why less? a tail is a polished flight, which grazes walls at
    /// its own margin and is only held to a looser one.
    pub tail_margin: f64,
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
    /// Spread: for the beam's first `spread.2` ticks, survivors are taken round-robin over cells of `spread.0`
    /// blocks in position and `spread.1` blocks a tick in velocity: every cell's best, then every cell's second,
    /// and so on to `width`, in place of `quota` and `reserve`. 0 ticks is off. why? the beam keeps a few lines
    /// near the score's favorite, and a state as fast as the library's best a tick ahead of it reads no better;
    /// after the spread, plain ranking pulls the lines it found back toward a rejoin.
    pub spread: (f64, f64, usize),
    /// Diversity by class ([`Sides`]); replaces `reserve` when set.
    pub sides: Option<Sides>,
    /// Stop once this many ticks past the first finish.
    pub past_first: usize,
    /// The phase a flight must have reached for a crossing of the gate to finish it; before, a crossing is an
    /// ordinary move. why? on a long course the finish's plane is crossed elsewhere on the way.
    pub finish_phase: u8,
    pub cap: usize,
}

/// A flight's class: for each box its sweep comes within `reach` of, the face of the box it is outside of at its
/// closest approach. Two flights differ in class where they pass some box on different sides; a box no flight
/// came near says nothing, so a flight far from every wall is in no class yet. why this, not homotopy? paths over
/// and under a beam are homotopic, but DDP can't move one into the other: what separates its basins is which side
/// of each box a leg is on, corners of the L-shaped move included.
///
/// Comparing flights: they differ only if some box both came near is passed on different sides (`conflict`); a box
/// only one came near says nothing. why not a hash of the (box, side) set? which blocks of a wall a flight comes
/// within `reach` of varies flight to flight, and hashed as a set that made thousands of classes a step, up to 125k
/// among a step's children (2026-12-07). Conflict isn't transitive, so the beam picks representatives greedily, best
/// first: a flight starts a class if it conflicts with every representative so far, else joins the first it doesn't.
///
/// `history`: the sides the flight has passed ("why it is"). `ahead > 0`: the sides a coast holding its last look
/// for `ahead` ticks would pass, and the box it would hit ("where it's going"). The beam keeps the best `per`
/// flights of each class within `slack` of the step's best, up to `frac` of its width.
#[derive(Debug, Clone, Copy)]
pub struct Sides {
    pub reach: f64,
    pub history: bool,
    pub ahead: usize,
    pub per: usize,
    pub slack: f64,
    pub frac: f64,
}

/// Each box's side at closest approach and the distance there.
type SideMap = HashMap<u32, (u8, f32)>;

/// The side of `b` the gliding box at `p` (feet) is outside of most, `2 axis + (0 below, 1 above)`, and by how much.
fn side_at(b: &Aabb, p: [f64; 3]) -> (u8, f64) {
    let lo = [p[0] - HALF_WIDTH, p[1], p[2] - HALF_WIDTH];
    let hi = [p[0] + HALF_WIDTH, p[1] + HEIGHT, p[2] + HALF_WIDTH];
    let mut best = (0u8, f64::NEG_INFINITY);
    let mut second = f64::NEG_INFINITY;
    for i in 0..3 {
        for (sd, sep) in [(0u8, b.min[i] - hi[i]), (1, lo[i] - b.max[i])] {
            if sep > best.1 {
                second = best.1;
                best = (2 * i as u8 + sd, sep);
            } else if sep > second {
                second = sep;
            }
        }
    }
    // why ambiguous? past a box's edge diagonally, which face is "the" side flips with a hair's change
    if second > -AMBIGUOUS {
        (AMBIGUOUS_SIDE, best.1)
    } else {
        best
    }
}

/// Blocks: a side counts only when the runner-up face is at least this far behind; else the side is
/// `AMBIGUOUS_SIDE`, which conflicts with nothing.
const AMBIGUOUS: f64 = 0.1;
const AMBIGUOUS_SIDE: u8 = 7;

/// Whether two flights pass some box both came near on sides that differ, neither ambiguous.
fn conflict(a: &Node, b: &Node) -> bool {
    let get = |n: &Node, k: &u32| n.delta.get(k).or_else(|| n.sides.get(k)).map(|e| e.0);
    let differs = |x: &Node, y: &Node| {
        x.delta
            .keys()
            .chain(x.sides.keys())
            .any(|k| match (get(x, k), get(y, k)) {
                (Some(p), Some(q)) => p != q && p != AMBIGUOUS_SIDE && q != AMBIGUOUS_SIDE,
                _ => false,
            })
    };
    differs(a, b)
}

/// The point of an axis-aligned leg nearest `b`, along the axis it moves on.
fn nearest_on_leg(b: &Aabb, from: [f64; 3], to: [f64; 3]) -> [f64; 3] {
    let mut p = from;
    for i in 0..3 {
        if from[i] != to[i] {
            let off = if i == 1 { HEIGHT / 2.0 } else { 0.0 };
            let mid = (b.min[i] + b.max[i]) / 2.0 - off;
            p[i] = mid.clamp(from[i].min(to[i]), from[i].max(to[i]));
        }
    }
    p
}

fn mix(box_: u32, side: u8) -> u64 {
    let mut z = ((box_ as u64) << 3 | side as u64).wrapping_add(0x9e3779b97f4a7c15);
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d049bb133111eb);
    z ^ (z >> 31)
}

/// Record a leg's near boxes into `delta` over `base`, keeping each box's closest approach; `hash` follows the
/// (box, side) set.
fn note_leg(
    walls: &Walls,
    reach: f64,
    from: [f64; 3],
    to: [f64; 3],
    base: &SideMap,
    delta: &mut SideMap,
    hash: &mut u64,
) {
    for (d, n) in walls.near(from, to, reach) {
        if d >= reach {
            continue;
        }
        let b = walls.obstacle(n);
        let (side, _) = side_at(&b, nearest_on_leg(&b, from, to));
        let n = n as u32;
        let old = delta.get(&n).or_else(|| base.get(&n)).copied();
        if old.is_some_and(|o| o.1 <= d as f32) {
            continue;
        }
        if let Some(o) = old {
            *hash ^= mix(n, o.0);
        }
        *hash ^= mix(n, side);
        delta.insert(n, (side, d as f32));
    }
}

/// A flight in the beam: its state, its look, and how it got here.
#[derive(Debug, Clone)]
struct Node {
    x: X,
    yaw: f64,
    pitch: f64,
    /// The yaw rate and the change of pitch over the last tick, degrees a tick; and `Carry::Damp`'s pitch
    /// rate, which differs.
    rate: f64,
    dp: f64,
    dpitch: f64,
    /// The roughness so far, as [`Opts::rough`] charges it.
    rough: f64,
    /// The index of the last step's primitive.
    prim: u16,
    score: f64,
    /// The caller's phase: see [`beam`]'s `advance`.
    phase: u8,
    parent: u32,
    /// The controls of the last step, `(lead, pitch)` radians.
    u: Vec<U>,
    /// Its sides so far: its parent's, then this step's changes until it is kept.
    sides: Arc<SideMap>,
    delta: SideMap,
    /// The history's hash, and the class the beam diversifies on.
    hash: u64,
    class: u64,
    /// With `Sides::ahead`: the sides its coast passes, and the box it hits (side `HIT`).
    coast: SideMap,
}

/// A flight that reached the gate.
#[derive(Debug, Clone)]
pub struct Finish {
    /// Ticks, secant-timed as `Problem::value` times a plane: `n - past / rate`.
    pub value: f64,
    pub u: Vec<U>,
    pub x: Vec<X>,
    /// Its history class ([`Sides`]), 0 without.
    pub class: u64,
    /// The index in [`Opts::prims`] of each step's primitive.
    pub prims: Vec<u16>,
}

pub struct Report {
    pub finishes: Vec<Finish>,
    /// Per step: flights expanded, children that cleared the walls, kept.
    pub steps: Vec<[usize; 3]>,
    /// Per step: the best score kept, and the worst.
    pub scores: Vec<[f64; 2]>,
    /// Per step: the states kept, best first.
    pub kept: Vec<Vec<X>>,
    /// Per step: the kept flights' scores and phases.
    pub kept_score: Vec<Vec<(f64, u8)>>,
    /// Per step: the best finish descended from each kept flight (all of them, before [`FINISHES`]' cut), or
    /// infinity if its lineage died.
    pub kept_outcome: Vec<Vec<f64>>,
    /// Per step: each kept flight's parent among the step before's kept, and how many children it had that cleared
    /// the walls and scored finite (kept or not) in the step after.
    pub kept_parent: Vec<Vec<u32>>,
    pub kept_kids: Vec<Vec<u32>>,
    /// Per step: each kept flight's controls over the step, and its look (yaw, pitch) and rates at the end.
    pub kept_u: Vec<Vec<(Vec<U>, [f64; 4])>>,
    /// Per step: distinct class hashes among the children, and the classes kept (with `Sides::history`, the
    /// representatives found within the reserve's slack).
    pub classes: Vec<[usize; 2]>,
}

fn past_of(gate: &Gate) -> impl Fn(&X) -> f64 + Sync {
    let normal = gate.normal();
    let at = gate.at;
    move |x: &X| normal[0] * x[0] + normal[1] * x[1] + normal[2] * x[2] - at
}

/// A child of a step: a flight still going, or one that crossed the gate during it, with its value and the
/// step's controls up to the crossing.
enum Kid {
    /// A flight going on, and the finish it forked on the way ([`End::Fork`]): value, controls up to it.
    Live(Node, Option<(f64, usize)>),
    Done(f64, u32, Vec<U>, u64, u16),
}

/// The beam from `x0` (looking `yaw`, `pitch` degrees) to `gate`. `score` ranks flights at equal ticks: an
/// estimate of the ticks still to go, given the flight's phase. `advance` updates a flight's phase each tick from
/// its move (`from`, `to`): a waypoint passed, say. Phases start at 0.
#[allow(clippy::too_many_arguments)]
pub fn beam(
    k: &Generic,
    walls: &Walls,
    gate: &Gate,
    x0: X,
    yaw: f64,
    pitch: f64,
    o: &Opts,
    score: impl Fn(&X, u8) -> f64 + Sync,
    advance: impl Fn(&X, &X, u8) -> u8 + Sync,
) -> Report {
    beam_tails(k, walls, gate, x0, yaw, pitch, o, score, advance, |_, _| Vec::new())
}

/// [`beam`], with more children: from each flight (state, phase), each of `tails`' control sequences (at least
/// [`Opts::hold`] long) flown for a step, as a child whose primitive is [`TAIL`]. why? to let a flight carry on
/// along a finished flight passing near it, as one choice among the primitives.
#[allow(clippy::too_many_arguments)]
pub fn beam_tails(
    k: &Generic,
    walls: &Walls,
    gate: &Gate,
    x0: X,
    yaw: f64,
    pitch: f64,
    o: &Opts,
    score: impl Fn(&X, u8) -> f64 + Sync,
    advance: impl Fn(&X, &X, u8) -> u8 + Sync,
    tails: impl Fn(&X, u8) -> Vec<Vec<U>> + Sync,
) -> Report {
    let past = past_of(gate);
    let normal = gate.normal();
    let end = |x: &X, nx: &X, phase: u8, _: usize| {
        if phase >= o.finish_phase && past(nx) > 0.0 && past(x) <= 0.0 {
            if !gate.in_window(nx) {
                return End::Die;
            }
            let rate = normal[0] * nx[3] + normal[1] * nx[4] + normal[2] * nx[5];
            return End::Done(-past(nx) / rate.max(0.05));
        }
        End::Go
    };
    beam_ends(k, walls, x0, 0, yaw, pitch, o, score, advance, tails, end)
}

/// What a move `x` to `nx` (in phase `phase`, before the move, ending tick `tick` from the start) does to a flight in [`beam_ends`]: nothing, kills
/// it, or finishes it with this many ticks more after the move's tick (negative: the secant time back to a plane);
/// or `Fork`: a finish so valued, the flight going on too (at most one a step). why fork? a flight that rejoins a
/// finished one may find a better to rejoin later, so a poor flight in the library shouldn't end it.
pub enum End {
    Go,
    Die,
    Done(f64),
    Fork(f64),
}

/// [`beam_tails`] from a state in phase `phase0`, a flight ending where `end` says: e.g. at a gate, or on
/// rejoining a finished flight (a finish's value is then its ticks plus `end`'s).
#[allow(clippy::too_many_arguments)]
pub fn beam_ends(
    k: &Generic,
    walls: &Walls,
    x0: X,
    phase0: u8,
    yaw: f64,
    pitch: f64,
    o: &Opts,
    score: impl Fn(&X, u8) -> f64 + Sync,
    advance: impl Fn(&X, &X, u8) -> u8 + Sync,
    tails: impl Fn(&X, u8) -> Vec<Vec<U>> + Sync,
    end: impl Fn(&X, &X, u8, usize) -> End + Sync,
) -> Report {
    let tails = &tails;
    let advance = &advance;
    let score = &score;
    let end = &end;
    let mut layers: Vec<Vec<Node>> = vec![vec![Node {
        x: x0,
        yaw,
        pitch,
        rate: o.start[0],
        dp: o.start[1],
        dpitch: o.start[1],
        rough: 0.0,
        prim: 0,
        score: score(&x0, phase0),
        phase: phase0,
        parent: 0,
        u: vec![],
        sides: Arc::new(SideMap::new()),
        delta: SideMap::new(),
        hash: 0,
        class: 0,
        coast: SideMap::new(),
    }]];
    let mut classes = Vec::new();
    // value, layer of the parent, parent, the last step's controls
    let mut done: Vec<(f64, usize, u32, Vec<U>, u64, u16)> = Vec::new();
    let mut steps = Vec::new();
    let mut scores = Vec::new();
    let mut kept_x = Vec::new();
    let mut kept_score = Vec::new();
    let mut kept_u = Vec::new();
    let mut kids_of: Vec<Vec<u32>> = Vec::new();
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
                let tl = tails(&n.x, n.phase);
                let np = o.prims.len();
                (0..np + tl.len()).filter_map(move |pk| {
                    let p = o.prims.get(pk).copied().unwrap_or(NO_PRIM);
                    let tail = (pk >= np).then(|| &tl[pk - np]);
                    let pk = if tail.is_some() { TAIL as usize } else { pk };
                    let (mut x, mut yaw, mut pitch) = (n.x, n.yaw, n.pitch);
                    let (mut rate, mut dp, mut dpitch, mut rough) =
                        (n.rate, n.dp, n.dpitch, n.rough);
                    let (rate0, pitch0) = (n.rate, n.pitch);
                    let mut u = Vec::with_capacity(o.hold);
                    let mut delta = SideMap::new();
                    let mut hash = n.hash;
                    let mut phase = n.phase;
                    let mut fork: Option<(f64, usize)> = None;
                    for i in 0..o.hold {
                        let (last_pitch, last_rate) = (pitch, rate);
                        if let Some(tu) = tail {
                            let (inp, y) = input_at(&x, &tu[i], yaw);
                            rate = y - yaw;
                            yaw = y;
                            pitch = inp.pitch as f64;
                        } else if p.look {
                            let y = absolute_yaw(&x, p.rate.to_radians(), yaw);
                            rate = y - yaw;
                            yaw = y;
                            pitch = clamp_pitch(p.pitch);
                            dpitch = 0.0;
                        } else {
                            if p.snap && i == 0 {
                                pitch = p.pitch;
                                dpitch = 0.0;
                            }
                            if p.rel {
                                if i == 0 {
                                    dpitch = dp;
                                }
                                rate += p.rate;
                                dpitch += p.pitch;
                                pitch += dpitch;
                                if pitch != clamp_pitch(pitch) {
                                    pitch = clamp_pitch(pitch);
                                    dpitch = 0.0;
                                }
                            } else {
                                match o.carry {
                                    Carry::Step => {
                                        rate = p.rate;
                                        pitch += (p.pitch - pitch).clamp(-o.pitch_step, o.pitch_step);
                                    }
                                    Carry::Ramp => {
                                        let f = (i + 1) as f64 / o.hold as f64;
                                        rate = rate0 + (p.rate - rate0) * f;
                                        if !p.snap {
                                            let target = clamp_pitch(p.pitch);
                                            pitch = pitch0 + (target - pitch0) * f;
                                        }
                                    }
                                    Carry::Damp(tau) => {
                                        let w = 1.0 / tau;
                                        // the yaw rate settles faster as pitch nears vertical, where yaw matters
                                        // less, and at once there: no step in it as pitch passes
                                        let wy = w / pitch.to_radians().cos().abs().max(1e-3);
                                        rate = p.rate + (rate - p.rate) * (-wy).exp();
                                        let target = clamp_pitch(p.pitch);
                                        let (e, v) = damp(pitch - target, dpitch, w);
                                        pitch = target + e;
                                        dpitch = v;
                                        if pitch != clamp_pitch(pitch) {
                                            pitch = clamp_pitch(pitch);
                                            dpitch = 0.0;
                                        }
                                    }
                                }
                            }
                            // `arc`: the rate is the look's sideways move on the sphere, so the yaw it takes grows as
                            // pitch nears vertical
                            let c = pitch.to_radians().cos().abs();
                            yaw += if o.arc {
                                (rate / c.max(o.arc_floor).max(1e-9)).clamp(-180.0, 180.0)
                            } else {
                                rate
                            };
                        }
                        let d = pitch - last_pitch;
                        let c = if o.arc {
                            1.0
                        } else {
                            pitch.to_radians().cos().abs()
                        };
                        rough += (d - dp).abs() + c * (rate - last_rate).abs();
                        dp = d;
                        let c = match tail {
                            Some(tu) => tu[i],
                            None => control(lead_of(&x, yaw), pitch),
                        };
                        let (nx, corners) = step(k, &x, c);
                        let margin = if tail.is_some() { o.tail_margin } else { o.margin };
                        for l in corners.windows(2) {
                            if !walls.covers(l[1]) || walls.clearance(l[0], l[1]).0 < margin {
                                return None;
                            }
                        }
                        if let Some(sd) = o.sides.filter(|sd| sd.history) {
                            for l in corners.windows(2) {
                                note_leg(
                                    walls, sd.reach, l[0], l[1], &n.sides, &mut delta, &mut hash,
                                );
                            }
                        }
                        u.push(c);
                        match end(&x, &nx, phase, t + i + 1) {
                            End::Go => {}
                            End::Die => return None,
                            End::Done(more) => {
                                let value = (t + i + 1) as f64 + more;
                                return Some(Kid::Done(value, pi as u32, u, hash, pk as u16));
                            }
                            End::Fork(more) => {
                                if fork.is_none() {
                                    fork = Some(((t + i + 1) as f64 + more, u.len()));
                                }
                            }
                        }
                        phase = advance(&x, &nx, phase);
                        x = nx;
                    }
                    let s = score(&x, phase) + o.rough * rough;
                    if !s.is_finite() {
                        return fork.map(|(v, m)| {
                            u.truncate(m);
                            Kid::Done(v, pi as u32, u, hash, pk as u16)
                        });
                    }
                    let mut class = hash;
                    let mut ahead = SideMap::new();
                    if let Some(sd) = o.sides.filter(|sd| sd.ahead > 0) {
                        let (h, m) = coast(k, walls, sd, x, yaw, pitch);
                        class = class.rotate_left(17) ^ h;
                        ahead = m;
                    }
                    Some(Kid::Live(Node {
                        x,
                        yaw,
                        pitch,
                        rate,
                        dp,
                        dpitch,
                        rough,
                        prim: pk as u16,
                        score: s,
                        phase,
                        parent: pi as u32,
                        u,
                        sides: n.sides.clone(),
                        delta,
                        hash,
                        class,
                        coast: ahead,
                    }, fork))
                })
            })
            .collect();
        let n_kids = kids.len();
        let mut n_live = vec![0u32; live.len()];
        for kid in &kids {
            if let Kid::Live(n, _) = kid {
                n_live[n.parent as usize] += 1;
            }
        }
        kids_of.push(n_live);
        let mut next = Vec::new();
        for kid in kids {
            match kid {
                Kid::Live(n, fork) => {
                    if let Some((v, m)) = fork {
                        first.get_or_insert(t);
                        done.push((v, layers.len() - 1, n.parent, n.u[..m].to_vec(), n.hash, n.prim));
                    }
                    next.push(n)
                }
                Kid::Done(v, pi, u, h, pk) => {
                    first.get_or_insert(t);
                    done.push((v, layers.len() - 1, pi, u, h, pk));
                }
            }
        }
        let all: std::collections::HashSet<u64> = next.iter().map(|n| n.class).collect();
        let (mut kept, n_reps) = if t < o.spread.2 { (spread(next, o), 0) } else { prune(next, o) };
        let few: std::collections::HashSet<u64> = kept.iter().map(|n| n.class).collect();
        classes.push([
            all.len(),
            if o.sides.is_some() { n_reps } else { few.len() },
        ]);
        // the kept flights' sides, materialized: the parent's with this step's changes
        if o.sides.is_some_and(|sd| sd.history) {
            kept.par_iter_mut().for_each(|n| {
                if !n.delta.is_empty() {
                    let mut m = (*n.sides).clone();
                    m.extend(n.delta.drain());
                    n.sides = Arc::new(m);
                }
            });
        }
        steps.push([live.len(), n_kids, kept.len()]);
        let lo = kept.iter().map(|n| n.score).fold(f64::INFINITY, f64::min);
        let hi = kept
            .iter()
            .map(|n| n.score)
            .fold(f64::NEG_INFINITY, f64::max);
        scores.push([lo, hi]);
        kept_x.push(kept.iter().map(|n| n.x).collect());
        kept_score.push(kept.iter().map(|n| (n.score, n.phase)).collect());
        kept_u.push(kept.iter().map(|n| (n.u.clone(), [n.yaw, n.pitch, n.rate, n.dp])).collect());
        layers.push(kept);
        t += o.hold;
    }
    // only the best are rebuilt whole. why? on a long course every child past the first finish can finish too
    // (455k at academy's t222 to the finish, 2026-12-08), and each whole flight is hundreds of states: gigabytes
    let mut kept_outcome: Vec<Vec<f64>> = layers.iter().map(|l| vec![f64::INFINITY; l.len()]).collect();
    for d in &done {
        let b = &mut kept_outcome[d.1][d.2 as usize];
        *b = b.min(d.0);
    }
    for l in (1..layers.len()).rev() {
        for (i, n) in layers[l].iter().enumerate() {
            let v = kept_outcome[l][i];
            let b = &mut kept_outcome[l - 1][n.parent as usize];
            *b = b.min(v);
        }
    }
    kept_outcome.remove(0);
    let kept_parent: Vec<Vec<u32>> = layers[1..].iter().map(|l| l.iter().map(|n| n.parent).collect()).collect();
    // kids_of[l] counts layer l's children; a step's kept are layer l + 1
    let mut kept_kids: Vec<Vec<u32>> = kids_of.into_iter().skip(1).collect();
    kept_kids.resize_with(kept_parent.len(), Vec::new);
    for (k, p) in kept_kids.iter_mut().zip(&kept_parent) {
        k.resize(p.len(), 0);
    }
    done.sort_by(|a, b| a.0.total_cmp(&b.0));
    done.truncate(FINISHES);
    let mut finishes: Vec<Finish> = done
        .into_iter()
        .map(|(value, layer, pi, last, class, pk)| {
            let mut parts = vec![last];
            let mut prims = vec![pk];
            let (mut l, mut i) = (layer, pi as usize);
            while l > 0 {
                let n = &layers[l][i];
                parts.push(n.u.clone());
                prims.push(n.prim);
                i = n.parent as usize;
                l -= 1;
            }
            let u: Vec<U> = parts.into_iter().rev().flatten().collect();
            let mut x = vec![x0];
            for c in &u {
                x.push(step(k, x.last().unwrap(), *c).0);
            }
            prims.reverse();
            Finish {
                value,
                u,
                x,
                class,
                prims,
            }
        })
        .collect();
    finishes.sort_by(|a, b| a.value.total_cmp(&b.value));
    Report {
        finishes,
        steps,
        scores,
        kept: kept_x,
        kept_score,
        kept_outcome,
        kept_parent,
        kept_kids,
        kept_u,
        classes,
    }
}

/// The class hash of a coast from `x` holding the look `(yaw, pitch)` for `sd.ahead` ticks: the sides it passes,
/// and the box it would hit.
fn coast(k: &Generic, walls: &Walls, sd: Sides, mut x: X, yaw: f64, pitch: f64) -> (u64, SideMap) {
    let base = SideMap::new();
    let mut delta = SideMap::new();
    let mut hash = 0x5bd1e995u64;
    for _ in 0..sd.ahead {
        let c = control(lead_of(&x, yaw), pitch);
        let (nx, corners) = step(k, &x, c);
        for l in corners.windows(2) {
            if !walls.covers(l[1]) {
                return (hash, delta);
            }
            let (d, n) = walls.clearance(l[0], l[1]);
            if d < 0.0 {
                let n = n.unwrap_or(u32::MAX as usize) as u32;
                delta.insert(n, (HIT, 0.0));
                return (hash ^ mix(n, HIT), delta);
            }
            note_leg(walls, sd.reach, l[0], l[1], &base, &mut delta, &mut hash);
        }
        x = nx;
    }
    (hash, delta)
}

/// A coast's side for the box it hits.
const HIT: u8 = 6;

/// Whether two flights' coasts pass some box both came near on different sides, or one hits a box the other passes.
fn conflict_ahead(a: &Node, b: &Node) -> bool {
    a.coast.iter().any(|(k, e)| {
        b.coast
            .get(k)
            .is_some_and(|f| e.0 != f.0 && e.0 != AMBIGUOUS_SIDE && f.0 != AMBIGUOUS_SIDE)
    })
}

/// A step's survivors during [`Opts::spread`]: the best per fine cell, then round-robin over the spread's cells.
fn spread(mut kids: Vec<Node>, o: &Opts) -> Vec<Node> {
    kids.sort_by(|a, b| a.score.total_cmp(&b.score));
    let cell = |x: &X, a: f64, b: f64| -> [i64; 6] {
        std::array::from_fn(|i| (x[i] / if i < 3 { a } else { b }).floor() as i64)
    };
    let mut fine: HashMap<[i64; 6], ()> = HashMap::new();
    let mut count: HashMap<[i64; 6], usize> = HashMap::new();
    let mut ranked: Vec<(usize, usize)> = Vec::new();
    for (i, n) in kids.iter().enumerate() {
        if fine.insert(cell(&n.x, o.fine[0], o.fine[1]), ()).is_some() {
            continue;
        }
        let c = count.entry(cell(&n.x, o.spread.0, o.spread.1)).or_insert(0);
        ranked.push((*c, i));
        *c += 1;
    }
    // stable: within a rank, by score
    ranked.sort_by_key(|&(r, _)| r);
    ranked.truncate(o.width);
    let mut keep = vec![false; kids.len()];
    for &(_, i) in &ranked {
        keep[i] = true;
    }
    kids.into_iter().zip(keep).filter_map(|(n, k)| k.then_some(n)).collect()
}

/// A step's survivors: the best per fine cell, then at most the quota per coarse cell, then the best `width`.
fn prune(mut kids: Vec<Node>, o: &Opts) -> (Vec<Node>, usize) {
    kids.sort_by(|a, b| a.score.total_cmp(&b.score));
    let cell = |x: &X, a: f64, b: f64| -> [i64; 6] {
        std::array::from_fn(|i| (x[i] / if i < 3 { a } else { b }).floor() as i64)
    };
    let mut fine: HashMap<[i64; 6], ()> = HashMap::new();
    let mut coarse: HashMap<[i64; 6], usize> = HashMap::new();
    let mut out = Vec::new();
    let mut taken = vec![false; kids.len()];
    let mut n_reps = 0;
    if let Some(best) = kids.first().map(|n| n.score) {
        let mut seen: HashMap<[i64; 3], usize> = HashMap::new();
        let mut reps: Vec<usize> = Vec::new();
        let n_reps = &mut n_reps;
        let (per, slack, frac) = o.sides.map_or((1, o.reserve.1, o.reserve.2), |sd| {
            (sd.per, sd.slack, sd.frac)
        });
        let cap = (frac * o.width as f64) as usize;
        for (i, n) in kids.iter().enumerate() {
            if out.len() >= cap || n.score > best + slack {
                break;
            }
            let key = match o.sides {
                Some(sd) => {
                    let differ = |a: &Node, b: &Node| {
                        (sd.history && conflict(a, b)) || (sd.ahead > 0 && conflict_ahead(a, b))
                    };
                    let r = reps
                        .iter()
                        .position(|&j: &usize| !differ(&kids[j], n))
                        .unwrap_or_else(|| {
                            reps.push(i);
                            reps.len() - 1
                        });
                    [r as i64, 0, 0]
                }
                None => {
                    let c = cell(&n.x, o.reserve.0, 1.0);
                    [c[0], c[1], c[2]]
                }
            };
            *n_reps = reps.len();
            let q = seen.entry(key).or_insert(0);
            if *q < per && !fine.contains_key(&cell(&n.x, o.fine[0], o.fine[1])) {
                *q += 1;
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
    (out, n_reps)
}
