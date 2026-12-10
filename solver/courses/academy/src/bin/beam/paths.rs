//! Path-guided segments: random short paths in position space between two states, and a pursuit that flies one.
//!
//! A path is a least-cost path through free voxels (`h` blocks a side, where the gliding box clears the walls by
//! `clear`), each step costing its length times `1 + amp * n`, `n` smooth noise in 0..1 over `scale` blocks, plus
//! `climb` a block climbed. why noise and not the old corridors made dearer? noise draws paths that bend in
//! different places, the way a sampler of short paths should, and needs no memory of the paths before it. why
//! smooth noise? cell-by-cell noise averages out along a path, and every draw is nearly the shortest one.

use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};

use etas::solve::ddp::{U, X, step};
use etas::solve::walls::Walls;
use sim::generic::Generic;

/// Value noise in 0..1: a hashed value on a lattice `scale` blocks apart, smoothly interpolated.
pub struct Noise {
    pub seed: u64,
    pub scale: f64,
}

impl Noise {
    fn lattice(&self, c: [i64; 3]) -> f64 {
        let mut h = self.seed ^ 0x9E37_79B9_7F4A_7C15;
        for v in c {
            h ^= (v as u64).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            h = (h ^ (h >> 31)).wrapping_mul(0x94D0_49BB_1331_11EB);
            h ^= h >> 29;
        }
        (h >> 11) as f64 / (1u64 << 53) as f64
    }

    pub fn at(&self, p: [f64; 3]) -> f64 {
        let q: [f64; 3] = std::array::from_fn(|i| p[i] / self.scale);
        let c: [i64; 3] = std::array::from_fn(|i| q[i].floor() as i64);
        let f: [f64; 3] = std::array::from_fn(|i| {
            let t = q[i] - c[i] as f64;
            t * t * (3.0 - 2.0 * t)
        });
        let mut s = 0.0;
        for corner in 0..8 {
            let d = [corner & 1, (corner >> 1) & 1, (corner >> 2) & 1];
            let w: f64 = (0..3).map(|i| if d[i] == 1 { f[i] } else { 1.0 - f[i] }).product();
            s += w * self.lattice(std::array::from_fn(|i| c[i] + d[i] as i64));
        }
        s
    }
}

pub struct PathOpts {
    pub h: f64,
    pub clear: f64,
    /// The search box: `a` and `b`'s box grown by this many blocks.
    pub pad: f64,
    pub amp: f64,
    pub climb: f64,
    /// Give up past this many cells expanded.
    pub max_exp: usize,
}

/// A least-cost path from `a` to `b` (positions, feet) under `noise`, smoothed over a block and resampled every
/// quarter block; `None` if either end has no free cell within two cells or no way was found.
pub fn sample(walls: &Walls, a: [f64; 3], b: [f64; 3], noise: &Noise, o: &PathOpts) -> Option<Vec<[f64; 3]>> {
    let lo: [f64; 3] = std::array::from_fn(|i| a[i].min(b[i]) - o.pad);
    let dims: [i64; 3] = std::array::from_fn(|i| ((a[i].max(b[i]) + o.pad - lo[i]) / o.h).ceil() as i64 + 1);
    let point = |c: [i64; 3]| -> [f64; 3] { std::array::from_fn(|i| lo[i] + c[i] as f64 * o.h) };
    let key = |c: [i64; 3]| -> u64 { ((c[2] * dims[1] + c[1]) * dims[0] + c[0]) as u64 };
    let unkey = |k: u64| -> [i64; 3] {
        let k = k as i64;
        [k % dims[0], (k / dims[0]) % dims[1], k / (dims[0] * dims[1])]
    };
    let mut free_memo: HashMap<u64, bool> = HashMap::new();
    let mut free = |c: [i64; 3]| -> bool {
        if (0..3).any(|i| c[i] < 0 || c[i] >= dims[i]) {
            return false;
        }
        *free_memo.entry(key(c)).or_insert_with(|| {
            let p = point(c);
            walls.covers(p) && walls.clearance(p, p).0 >= o.clear
        })
    };
    let cell_of = |p: [f64; 3]| -> [i64; 3] { std::array::from_fn(|i| ((p[i] - lo[i]) / o.h).round() as i64) };
    let nearest_free = |p: [f64; 3], free: &mut dyn FnMut([i64; 3]) -> bool| -> Option<[i64; 3]> {
        let c0 = cell_of(p);
        let mut best: Option<(i64, [i64; 3])> = None;
        for dz in -2i64..=2 {
            for dy in -2i64..=2 {
                for dx in -2i64..=2 {
                    let c = [c0[0] + dx, c0[1] + dy, c0[2] + dz];
                    let d = dx * dx + dy * dy + dz * dz;
                    if best.is_none_or(|b| d < b.0) && free(c) {
                        best = Some((d, c));
                    }
                }
            }
        }
        best.map(|b| b.1)
    };
    let s = nearest_free(a, &mut free)?;
    let g = nearest_free(b, &mut free)?;
    let gp = point(g);
    let heur = |c: [i64; 3]| -> f32 {
        let p = point(c);
        ((0..3).map(|i| (p[i] - gp[i]).powi(2)).sum::<f64>().sqrt()) as f32
    };
    let mut steps = Vec::new();
    for dz in -1i64..=1 {
        for dy in -1i64..=1 {
            for dx in -1i64..=1 {
                if (dx, dy, dz) != (0, 0, 0) {
                    steps.push(([dx, dy, dz], ((dx * dx + dy * dy + dz * dz) as f64).sqrt() * o.h));
                }
            }
        }
    }
    // cost so far, and the cell it came from
    let mut seen: HashMap<u64, (f32, u64)> = HashMap::new();
    let mut heap = BinaryHeap::new();
    seen.insert(key(s), (0.0, u64::MAX));
    heap.push(Reverse((heur(s).to_bits(), key(s))));
    let mut expanded = 0usize;
    let gk = key(g);
    let mut done = false;
    while let Some(Reverse((pri, k))) = heap.pop() {
        if k == gk {
            done = true;
            break;
        }
        let c = unkey(k);
        let dk = seen[&k].0;
        // a stale entry: the cell was reached more cheaply since
        if f32::from_bits(pri) > dk + heur(c) {
            continue;
        }
        expanded += 1;
        if expanded > o.max_exp {
            break;
        }
        for (d, len) in &steps {
            let n = [c[0] + d[0], c[1] + d[1], c[2] + d[2]];
            if !free(n) {
                continue;
            }
            let w = 1.0 + o.amp * noise.at(point(n));
            let nd = dk + (len * w + o.climb * (d[1].max(0) as f64) * o.h) as f32;
            let nk = key(n);
            if seen.get(&nk).is_none_or(|e| nd < e.0) {
                seen.insert(nk, (nd, k));
                heap.push(Reverse(((nd + heur(n)).to_bits(), nk)));
            }
        }
    }
    if !done {
        return None;
    }
    let mut cells = Vec::new();
    let mut k = gk;
    while k != u64::MAX {
        cells.push(point(unkey(k)));
        k = seen[&k].1;
    }
    cells.reverse();
    // the grid's stairs out: a moving mean over a block
    let w = (0.5 / o.h).round().max(1.0) as usize;
    let smooth: Vec<[f64; 3]> = (0..cells.len())
        .map(|i| {
            let (p, q) = (i.saturating_sub(w), (i + w + 1).min(cells.len()));
            std::array::from_fn(|m| cells[p..q].iter().map(|c| c[m]).sum::<f64>() / (q - p) as f64)
        })
        .collect();
    Some(resample(&smooth, 0.25))
}

/// `x` resampled every `ds` blocks of arc length.
pub fn resample(x: &[[f64; 3]], ds: f64) -> Vec<[f64; 3]> {
    if x.len() < 2 {
        return x.to_vec();
    }
    let mut d = vec![0.0];
    for w in x.windows(2) {
        d.push(d.last().unwrap() + dist(&w[0], &w[1]));
    }
    let total = *d.last().unwrap();
    let n = (total / ds).ceil().max(1.0) as usize;
    let mut j = 0;
    (0..=n)
        .map(|k| {
            let s = total * k as f64 / n as f64;
            while j + 2 < d.len() && d[j + 1] < s {
                j += 1;
            }
            let t = if d[j + 1] > d[j] { (s - d[j]) / (d[j + 1] - d[j]) } else { 0.0 };
            std::array::from_fn(|m| x[j][m] + t * (x[j + 1][m] - x[j][m]))
        })
        .collect()
}

pub fn dist(a: &[f64; 3], b: &[f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

/// Whether the step from `x` under `c` clears the walls by `margin`: the next state if so.
pub fn clear_step(walls: &Walls, x: &X, c: U, margin: f64) -> Option<X> {
    let (n, corners) = step(&Generic::default(), x, c);
    corners
        .windows(2)
        .all(|l| walls.covers(l[1]) && walls.clearance(l[0], l[1]).0 >= margin)
        .then_some(n)
}

/// Pursuit of `path` from `x0`: each tick the control of `cands` that, held `ahead` ticks, gets furthest along the
/// path less `cross` per block off it, plus `vw` blocks per block a tick of speed, a hit costing `hit` blocks per
/// tick it comes early. why the speed? pursuit for progress alone braked to 0.3-1.0 b/t, and a flight slower than
/// the library rejoins none of it (2026-12-09); up to `cap` ticks, the
/// path's end, or a step that hits (the flight stops before it). The controls, the states (one more), and each
/// state's nearest path point.
pub fn follow(
    walls: &Walls,
    x0: &X,
    path: &[[f64; 3]],
    cands: &[U],
    ahead: usize,
    cross: f64,
    hit: f64,
    vw: f64,
    margin: f64,
    cap: usize,
) -> (Vec<U>, Vec<X>, Vec<usize>) {
    let mut arc = vec![0.0];
    for w in path.windows(2) {
        arc.push(arc.last().unwrap() + dist(&w[0], &w[1]));
    }
    // the path point nearest `p`, searching on from `from`. why forward only? a path near itself further on
    // (a hairpin) would otherwise jump ahead
    const SPAN: usize = 48;
    let nearest = |p: &[f64; 3], from: usize| -> usize {
        (from..(from + SPAN).min(path.len())).min_by(|&a, &b| dist(&path[a], p).total_cmp(&dist(&path[b], p))).unwrap_or(from)
    };
    let mut x = *x0;
    let mut at = nearest(&[x[0], x[1], x[2]], 0);
    let (mut us, mut xs, mut ats) = (Vec::new(), vec![x], vec![at]);
    while us.len() < cap && at + 2 < path.len() {
        let mut best = (f64::NEG_INFINITY, cands[0]);
        for &c in cands {
            let (mut s, mut j) = (x, at);
            let mut score = f64::NEG_INFINITY;
            let mut clear = 0;
            for t in 0..ahead {
                let Some(n) = clear_step(walls, &s, c, margin) else {
                    break;
                };
                s = n;
                let p = [s[0], s[1], s[2]];
                j = nearest(&p, j);
                clear = t + 1;
                score = arc[j] - cross * dist(&path[j], &p) + vw * (s[3] * s[3] + s[4] * s[4] + s[5] * s[5]).sqrt();
            }
            let total = score - hit * (ahead - clear) as f64;
            if total > best.0 {
                best = (total, c);
            }
        }
        let Some(n) = clear_step(walls, &x, best.1, margin) else {
            break;
        };
        x = n;
        at = nearest(&[x[0], x[1], x[2]], at);
        us.push(best.1);
        xs.push(x);
        ats.push(at);
    }
    (us, xs, ats)
}
