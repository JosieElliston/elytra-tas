//! Routes in position space, with no dynamics: shortest grid paths under random cell weights, each pulled taut
//! against the walls, and the taut paths that come out the same merged. For seeing which ways through a course
//! there are, and for placing a beam's waypoints along one.
//!
//! why pull taut before merging, rather than merge by homotopy class? pulling taut deforms a path continuously
//! and only ever shortens it, so each taut path is a locally shortest route, and two merge only if they are the
//! same minimum ([`between`]). Paths on two sides of a thin object stay apart even when one deforms into the other
//! over its edge (in 3D those are one class), since that deformation lengthens first.

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use rayon::prelude::*;

use super::{Grid, neighbors};
use crate::solve::walls::Walls;

/// splitmix64, and normals by Box-Muller: reproducible noise without a dependency.
pub struct Rng(pub u64);

impl Rng {
    pub fn bits(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    pub fn uniform(&mut self) -> f64 {
        (self.bits() >> 11) as f64 / (1u64 << 53) as f64
    }

    pub fn normal(&mut self) -> f64 {
        let u = self.uniform().max(1e-300);
        (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * self.uniform()).cos()
    }
}

/// How routes are sampled, pulled taut and merged.
#[derive(Clone, Debug)]
pub struct Opts {
    /// Grid paths, the first under no noise.
    pub samples: usize,
    /// The noise: a cell's weight is `exp(sigma n)`, `n` a standard normal on a lattice `scale` blocks apart,
    /// interpolated. why smooth? per-cell noise only jitters a path in place; a lattice coarser than the
    /// obstacles moves it to another way round them.
    pub sigma: f64,
    pub scale: f64,
    pub seed: u64,
    /// The least clearance of the gliding box swept along a taut path, blocks.
    pub margin: f64,
    /// Point spacing while pulling taut, blocks. why under the box's 0.6 width? between two neighboring points
    /// no obstacle fits past both sweeps, so a shortcut through the fan of them is a continuous deformation.
    pub spacing: f64,
    /// Rounds of shortcut-then-relax, and relax sweeps a round.
    pub rounds: usize,
    pub sweeps: usize,
    /// Taut paths with nothing this wide between them, blocks, are one route ([`between`]).
    pub width: f64,
}

impl Default for Opts {
    fn default() -> Opts {
        Opts {
            samples: 64,
            sigma: 1.0,
            scale: 6.0,
            seed: 1,
            margin: 0.05,
            spacing: 0.5,
            rounds: 12,
            sweeps: 8,
            width: 2.0,
        }
    }
}

/// A locally shortest route: its taut polyline's corners, its length, and how many samples came out on it.
#[derive(Clone, Debug, serde::Serialize)]
pub struct Route {
    pub path: Vec<[f64; 3]>,
    pub length: f64,
    /// The least clearance along `path`: `Opts::margin` unless pulling taut failed to clear a grid path.
    pub clearance: f64,
    pub count: usize,
    /// The first sample's grid path, before pulling taut.
    pub grid: Vec<[f64; 3]>,
}

fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|i| (a[i] - b[i]).powi(2)).sum::<f64>().sqrt()
}

fn lerp(a: [f64; 3], b: [f64; 3], t: f64) -> [f64; 3] {
    std::array::from_fn(|i| a[i] + (b[i] - a[i]) * t)
}

pub fn length(path: &[[f64; 3]]) -> f64 {
    path.windows(2).map(|w| dist(w[0], w[1])).sum()
}

/// `path` at `n` points evenly spaced along it.
pub fn resample(path: &[[f64; 3]], n: usize) -> Vec<[f64; 3]> {
    let total = length(path);
    let mut out = Vec::with_capacity(n);
    let (mut seg, mut before) = (0, 0.0);
    for k in 0..n {
        let s = total * k as f64 / (n - 1).max(1) as f64;
        while seg + 2 < path.len() && before + dist(path[seg], path[seg + 1]) < s {
            before += dist(path[seg], path[seg + 1]);
            seg += 1;
        }
        let l = dist(path[seg], path[seg + 1]).max(1e-12);
        out.push(lerp(
            path[seg],
            path[seg + 1],
            ((s - before) / l).clamp(0.0, 1.0),
        ));
    }
    out
}

/// Points at most `spacing` apart along `path`, its corners kept.
fn refine(path: &[[f64; 3]], spacing: f64) -> Vec<[f64; 3]> {
    let mut out = vec![path[0]];
    for w in path.windows(2) {
        let k = (dist(w[0], w[1]) / spacing).ceil().max(1.0) as usize;
        out.extend((1..=k).map(|j| lerp(w[0], w[1], j as f64 / k as f64)));
    }
    out
}

/// Weights `exp(sigma n)` over `grid`'s cells, `n` standard normals on a lattice `scale` blocks apart,
/// trilinear between.
pub fn noise(grid: &Grid, sigma: f64, scale: f64, rng: &mut Rng) -> Vec<f32> {
    let ext: [f64; 3] = std::array::from_fn(|i| grid.dims[i] as f64 * grid.h);
    let ld: [usize; 3] = std::array::from_fn(|i| (ext[i] / scale).ceil() as usize + 2);
    let lattice: Vec<f64> = (0..ld[0] * ld[1] * ld[2]).map(|_| rng.normal()).collect();
    let at = |c: [usize; 3]| lattice[(c[2] * ld[1] + c[1]) * ld[0] + c[0]];
    (0..grid.free.len())
        .into_par_iter()
        .map(|k| {
            let p = grid.point(k);
            let u: [f64; 3] = std::array::from_fn(|i| (p[i] - grid.lo[i]) / scale);
            let c: [usize; 3] = std::array::from_fn(|i| u[i].floor() as usize);
            let f: [f64; 3] = std::array::from_fn(|i| u[i] - c[i] as f64);
            let mut n = 0.0;
            for corner in 0..8 {
                let b: [usize; 3] = std::array::from_fn(|i| (corner >> i) & 1);
                let w: f64 = (0..3)
                    .map(|i| if b[i] == 1 { f[i] } else { 1.0 - f[i] })
                    .product();
                n += w * at(std::array::from_fn(|i| c[i] + b[i]));
            }
            (sigma * n).exp() as f32
        })
        .collect()
}

impl Grid {
    /// The least-cost path from the free cell nearest `start` to the goal, by A* over 26 neighbors that cut no
    /// corner, a step costing as in [`Grid::field`]. `heuristic` is a lower bound on the distance to the goal, in blocks; it is
    /// scaled by the least weight, so it stays one.
    pub fn shortest(
        &self,
        start: [f64; 3],
        weight: Option<&[f32]>,
        heuristic: impl Fn([f64; 3]) -> f64,
    ) -> Option<Vec<[f64; 3]>> {
        let w = |k: usize| weight.map_or(1.0, |w| w[k]);
        let wmin = weight.map_or(1.0, |w| w.iter().copied().fold(f32::INFINITY, f32::min)) as f64;
        let h = |k: usize| (heuristic(self.point(k)) * wmin) as f32;
        let c: [usize; 3] = std::array::from_fn(|i| {
            (((start[i] - self.lo[i]) / self.h).round().max(0.0) as usize).min(self.dims[i] - 1)
        });
        let s = self.index(c);
        let steps = neighbors();
        let s = std::iter::once(s)
            .chain(steps.iter().filter_map(|(d, _)| self.step(s, *d)))
            .find(|&j| self.free[j])?;
        let n = self.free.len();
        let mut g = vec![f32::INFINITY; n];
        let mut from = vec![u32::MAX; n];
        let mut heap = BinaryHeap::new();
        g[s] = 0.0;
        heap.push(Reverse((h(s).to_bits(), s as u32)));
        while let Some(Reverse((_, k))) = heap.pop() {
            let k = k as usize;
            if self.goal[k] {
                let mut out = vec![self.point(k)];
                let mut j = k;
                while from[j] != u32::MAX {
                    j = from[j] as usize;
                    out.push(self.point(j));
                }
                out.reverse();
                return Some(out);
            }
            for (d, len) in &steps {
                let Some(j) = self.step(k, *d).filter(|&j| self.free[j]) else {
                    continue;
                };
                // no cutting corners: every cell the step passes beside is free too. why enough? the gliding box is
                // wider than a cell on every axis, so the box swept along a step stays within the boxes at its cube's
                // corners
                let beside = (1..7u8).all(|m| {
                    let s: [i64; 3] =
                        std::array::from_fn(|i| if m >> i & 1 == 1 { d[i] } else { 0 });
                    s == [0; 3] || s == *d || self.step(k, s).is_some_and(|c| self.free[c])
                });
                if !beside {
                    continue;
                }
                let ng = g[k] + len * self.h as f32 * 0.5 * (w(k) + w(j));
                if ng < g[j] {
                    g[j] = ng;
                    from[j] = k as u32;
                    heap.push(Reverse(((ng + h(j)).to_bits(), j as u32)));
                }
            }
        }
        None
    }
}

/// `path` pulled taut against `walls`, keeping the gliding box swept along it `o.margin` clear of every wall (a
/// segment that starts under it, as a grid path's diagonal past a corner can, may only get clearer). Each round:
/// - relax: points at most `o.spacing` apart each move toward their neighbors' midpoint, which lets a corner split
///   in two to wrap a second edge;
/// - shortcut: from each kept point, on through every point whose segment from it is clear, stopping at the first
///   that isn't, leaving the corners;
/// - slide: each corner moves toward the chord between its neighbors. why this as well? a corner that has to slide
///   blocks along an edge moves only a fraction of the spacing a relax sweep, so dense points alone take thousands
///   of sweeps.
///
/// A move is at most 0.25 blocks, so the sweeps before and after it overlap and nothing is jumped; a move pressed
/// into a wall is tried along the wall too. `end(prev, last)` proposes where the last point may slide, given the
/// one before it. Returns the corners.
pub fn tighten(
    walls: &Walls,
    path: &[[f64; 3]],
    o: &Opts,
    end: impl Fn([f64; 3], [f64; 3]) -> [f64; 3],
) -> Vec<[f64; 3]> {
    let clear = |a: [f64; 3], b: [f64; 3]| walls.segment_clearance(a, b).0;
    // outside the cells read, a wall reads as nothing
    let covers = |p: [f64; 3]| walls.covers(p);
    // why the slack? two points at the margin along a face read a hair under it between them (`segment_sdf`
    // searches), which would keep every point of a path along a wall as a corner
    let sees = |a: [f64; 3], b: [f64; 3]| clear(a, b) >= o.margin - 1e-4;
    let shortcut = |pts: &[[f64; 3]]| {
        let mut corners = vec![pts[0]];
        let mut i = 0;
        while i + 1 < pts.len() {
            let mut j = i + 1;
            while j + 1 < pts.len() && sees(pts[i], pts[j + 1]) {
                j += 1;
            }
            corners.push(pts[j]);
            i = j;
        }
        corners
    };
    let mut corners = shortcut(path);
    let mut last_len = f64::INFINITY;
    for _ in 0..o.rounds {
        let mut pts = refine(&corners, o.spacing);
        sweep(
            &clear,
            &covers,
            &mut pts,
            o.sweeps,
            o.margin,
            &end,
            |a, _, b| lerp(a, b, 0.5),
        );
        corners = shortcut(&pts);
        // slide, until a sweep moves nothing; a corner whose neighbors see each other goes
        for _ in 0..o.sweeps * 10 {
            let before = corners.clone();
            sweep(&clear, &covers, &mut corners, 1, o.margin, &end, nearest_on);
            corners = shortcut(&corners);
            if corners == before {
                break;
            }
        }
        let len = length(&corners);
        if last_len - len < 1e-4 {
            break;
        }
        last_len = len;
    }
    corners
}

/// The point of the segment `a`-`b` nearest `p`.
fn nearest_on(a: [f64; 3], p: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    let ab: [f64; 3] = std::array::from_fn(|i| b[i] - a[i]);
    let l2 = ab.iter().map(|v| v * v).sum::<f64>().max(1e-12);
    let t = (0..3).map(|i| (p[i] - a[i]) * ab[i]).sum::<f64>() / l2;
    lerp(a, b, t.clamp(0.0, 1.0))
}

/// `sweeps` passes over the interior points of `pts` and its last, each moving at most 0.25 blocks toward its
/// target: `toward(prev, point, next)` for an interior point, `end(prev, last)` for the last.
fn sweep(
    clear: &impl Fn([f64; 3], [f64; 3]) -> f64,
    covers: &impl Fn([f64; 3]) -> bool,
    pts: &mut [[f64; 3]],
    sweeps: usize,
    margin: f64,
    end: &impl Fn([f64; 3], [f64; 3]) -> [f64; 3],
    toward: impl Fn([f64; 3], [f64; 3], [f64; 3]) -> [f64; 3],
) {
    let n = pts.len();
    for _ in 0..sweeps {
        for i in 1..n {
            let prev = pts[i - 1];
            let target = if i + 1 < n {
                toward(prev, pts[i], pts[i + 1])
            } else {
                end(prev, pts[i])
            };
            let before = clear(prev, pts[i]).min(if i + 1 < n {
                clear(pts[i], pts[i + 1])
            } else {
                f64::INFINITY
            });
            // a segment already under the margin (a grid path's diagonal past a corner) may only get clearer
            let ok = |a, b| {
                let c = clear(a, b);
                c >= margin || c > before + 1e-6
            };
            let d = dist(pts[i], target);
            if d < 1e-9 {
                continue;
            }
            let t = (0.25 / d).min(1.0);
            let step: [f64; 3] = std::array::from_fn(|k| (target[k] - pts[i][k]) * t);
            // the whole move, else slid along a box's face (two axes) or edge (one): walls are boxes on the axes,
            // so a point pressed against one still moves along it. Each at full length, then less.
            'tries: for scale in [1.0, 0.5, 0.25] {
                for mask in [7u8, 6, 5, 3, 1, 2, 4] {
                    let q: [f64; 3] = std::array::from_fn(|k| {
                        pts[i][k]
                            + if mask >> k & 1 == 1 {
                                step[k] * scale
                            } else {
                                0.0
                            }
                    });
                    // why only the point? the region read is a box, so a segment between two points in it is too
                    if covers(q) && ok(prev, q) && (i + 1 == n || ok(q, pts[i + 1])) {
                        pts[i] = q;
                        break 'tries;
                    }
                }
            }
        }
    }
}

/// The monotone matching of two point sequences with the least summed squared distance (dynamic time warping):
/// pairs `(i, j)` from `(0, 0)` to the ends, each step advancing `i`, `j` or both.
fn matching(a: &[[f64; 3]], b: &[[f64; 3]]) -> Vec<(usize, usize)> {
    let (n, m) = (a.len(), b.len());
    let d2 = |i: usize, j: usize| (0..3).map(|k| (a[i][k] - b[j][k]).powi(2)).sum::<f64>();
    let mut c = vec![f64::INFINITY; n * m];
    for i in 0..n {
        for j in 0..m {
            let best = if i == 0 && j == 0 {
                0.0
            } else {
                let up = if i > 0 {
                    c[(i - 1) * m + j]
                } else {
                    f64::INFINITY
                };
                let left = if j > 0 {
                    c[i * m + j - 1]
                } else {
                    f64::INFINITY
                };
                let diag = if i > 0 && j > 0 {
                    c[(i - 1) * m + j - 1]
                } else {
                    f64::INFINITY
                };
                up.min(left).min(diag)
            };
            c[i * m + j] = best + d2(i, j);
        }
    }
    let (mut i, mut j) = (n - 1, m - 1);
    let mut out = vec![(i, j)];
    while (i, j) != (0, 0) {
        let at = |i: usize, j: usize| c[i * m + j];
        (i, j) = if i == 0 {
            (0, j - 1)
        } else if j == 0 {
            (i - 1, 0)
        } else {
            let options = [(i - 1, j - 1), (i - 1, j), (i, j - 1)];
            *options
                .iter()
                .min_by(|x, y| at(x.0, x.1).total_cmp(&at(y.0, y.1)))
                .unwrap()
        };
        out.push((i, j));
    }
    out.reverse();
    out
}

/// How wide an obstacle lies between two taut paths: their points matched by [`matching`], the longest stretch
/// of a rung between matched points where the gliding box overlaps a wall. 0 when the surface between them is
/// free: neighboring rungs share an end and their other ends are closer than the box is wide, so they cover it.
///
/// why this, for telling routes apart? length is convex along the straight blend of two paths, so with the blend
/// free they are one minimum, apart only along a flat direction (a corner's contact sliding along an edge it
/// wraps, say). Anything between them blocks rungs, and how much of a rung it blocks says how big it is: a lantern
/// blocks about a block (its width and the box's), the wall between two windows the windows' spacing. A box's
/// depth wouldn't do: a rung is as deep into a lantern as into a wall.
pub fn between(walls: &Walls, a: &[[f64; 3]], b: &[[f64; 3]]) -> f64 {
    const RUNG: f64 = 0.4;
    const STEP: f64 = 0.1;
    let (a, b) = (
        resample(a, (length(a) / RUNG).ceil() as usize + 1),
        resample(b, (length(b) / RUNG).ceil() as usize + 1),
    );
    let mut widest = 0.0f64;
    for (i, j) in matching(&a, &b) {
        let (p, q) = (a[i], b[j]);
        if walls.segment_clearance(p, q).0 >= 0.0 {
            continue;
        }
        let k = (dist(p, q) / STEP).ceil().max(1.0) as usize;
        let mut run = 0usize;
        for s in 0..=k {
            let x = lerp(p, q, s as f64 / k as f64);
            if walls.clearance(x, x).0 < 0.0 {
                run += 1;
                widest = widest.max(run as f64 * dist(p, q) / k as f64);
            } else {
                run = 0;
            }
        }
    }
    widest
}

/// `o.samples` grid paths from `start`, each pulled taut, merged into routes, shortest first.
pub fn routes(
    grid: &Grid,
    walls: &Walls,
    start: [f64; 3],
    o: &Opts,
    heuristic: impl Fn([f64; 3]) -> f64 + Sync,
    end: impl Fn([f64; 3], [f64; 3]) -> [f64; 3] + Sync,
) -> Vec<Route> {
    // why the noise drawn up front? each sample's weights then depend only on the seed and its index
    // each sample's taut path and the grid path it came from
    type Pulled = (Vec<[f64; 3]>, Vec<[f64; 3]>);
    let mut taut: Vec<Pulled> = (0..o.samples)
        .into_par_iter()
        .filter_map(|s| {
            let weight = (s > 0).then(|| {
                noise(
                    grid,
                    o.sigma,
                    o.scale,
                    &mut Rng(o.seed.wrapping_mul(1_000_003) + s as u64),
                )
            });
            let g = grid.shortest(start, weight.as_deref(), &heuristic)?;
            let p: Vec<[f64; 3]> = std::iter::once(start).chain(g.iter().copied()).collect();
            Some((tighten(walls, &p, o, &end), g))
        })
        .collect();
    taut.sort_by(|a, b| length(&a.0).total_cmp(&length(&b.0)));
    let mut out: Vec<Route> = Vec::new();
    for (p, g) in taut {
        if let Some(r) = out
            .iter_mut()
            .find(|r| between(walls, &r.path, &p) < o.width)
        {
            r.count += 1;
            continue;
        }
        out.push(Route {
            clearance: p
                .windows(2)
                .map(|w| walls.segment_clearance(w[0], w[1]).0)
                .fold(f64::INFINITY, f64::min),
            length: length(&p),
            path: p,
            count: 1,
            grid: g,
        });
    }
    out
}
