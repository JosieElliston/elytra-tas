//! Course-local DDP through perfect ebounces. No changes to shared flight physics.
//! Continuous state: position, velocity, previous two pitches. Controls: absolute
//! yaw and pitch in radians. Discrete ground/jump/timer modes follow each rollout.
//! Full second derivatives include clipped landing and jump dynamics, rather than
//! assuming that position increments always equal the next stored velocity.
mod physics;
#[cfg(test)]
mod tests;
use etas::course::Bounds;
pub use physics::Mode;
use sim::generic::{
    Scalar,
    ghost::{l_move, leg_sdf},
    num_dual::Dual2SVec64,
};
use world::{Aabb, World};
pub const D2R: f64 = std::f64::consts::PI / 180.;
pub type X = [f64; 8];
pub type U = [f64; 2];
const NZ: usize = 10;
type Gain = [[f64; 8]; 2];
/// Next-state Jacobian, weighted gradient, and weighted Hessian in (state, control).
type Quadratic = ([[f64; NZ]; 8], [f64; NZ], [[f64; NZ]; NZ]);

#[derive(Clone, Copy, Debug)]
pub struct Options {
    pub iterations: usize,
    pub stages: usize,
    pub mu: f64,
    pub margin: f64,
    pub cap: usize,
}
impl Default for Options {
    fn default() -> Self {
        Self {
            iterations: 40,
            stages: 4,
            mu: 1e-4,
            margin: 0.02,
            cap: 400,
        }
    }
}
pub struct Problem<'a> {
    pub world: &'a World,
    pub start: &'a Bounds,
    pub finish: &'a Bounds,
    pub initial: X,
    pub mode: Mode,
    pub forward: Vec<bool>,
    pub opts: Options,
}
#[derive(Clone, Debug)]
pub struct Plan {
    pub states: Vec<X>,
    pub controls: Vec<U>,
    pub modes: Vec<Mode>,
    pub objective: f64,
    pub cost: f64,
    pub finished: bool,
}
#[derive(Clone, Debug, Default)]
pub struct Stats {
    pub iterations: usize,
    pub accepted: usize,
    pub landing_schedule_changes: usize,
}

fn contains<T: Scalar>(b: &Bounds, p: [T; 3]) -> bool {
    b.contains(p.map(|v| v.re()))
}
/// First exit fraction, differentiated through the face selected by this rollout.
fn exit<T: Scalar>(b: &Bounds, p: [T; 3], q: [T; 3]) -> Option<T> {
    if !contains(b, p) {
        return Some(T::cst(0.));
    }
    let mut first = None;
    for i in 0..3 {
        let face = if b.min[i].is_some_and(|v| q[i].re() < v) {
            b.min[i]
        } else if b.max[i].is_some_and(|v| q[i].re() > v) {
            b.max[i]
        } else {
            None
        };
        if let Some(face) = face {
            let f = (T::cst(face) - p[i]) / (q[i] - p[i]);
            if first.is_none_or(|old: T| f.re() < old.re()) {
                first = Some(f);
            }
        }
    }
    first
}
fn positive<T: Scalar>(v: T) -> T {
    if v.re() > 0. { v } else { T::cst(0.) }
}

impl Problem<'_> {
    fn forward_key(&self, k: usize) -> bool {
        *self.forward.get(k).or(self.forward.last()).unwrap_or(&true)
    }
    fn tick<T: Scalar>(
        &self,
        k: usize,
        x: &[T; 8],
        u: [T; 2],
        m: Mode,
        bs: &[Aabb],
        rho: f64,
    ) -> ([T; 8], Mode, T, T) {
        let (next, mut nm, legs) = physics::step(x, u, m, self.forward_key(k), bs, self.start);
        let mut elapsed = if m.timed { T::cst(1.) } else { T::cst(0.) };
        if !m.timed
            && let Some(f) = exit(self.start, legs[0], legs[3])
        {
            elapsed = T::cst(1.) - f;
            nm.timed = true;
        }
        let curve = if k >= 2 {
            (u[1] - x[6] * T::cst(2.) + x[7]) * T::cst(1. / D2R)
        } else {
            T::cst(0.)
        };
        let objective = elapsed + curve * curve * T::cst(self.opts.mu / 4.);
        let mut penalty = T::cst(0.);
        // Constrain each nearby box separately: a permitted touching floor must
        // not hide a different wall that is within the positive clearance margin.
        let end = [next[0], next[1], next[2]];
        let server = l_move(end, [next[3], next[4], next[5]]);
        let behind = l_move(end, [x[3], x[4], x[5]]);
        let sets = [
            legs,
            [end, server[0], server[1], server[2]],
            [end, behind[0], behind[1], behind[2]],
        ];
        for b in bs {
            let floor = physics::floor(b, self.start) && legs[0][1].re() >= b.max[1] - 1e-7;
            for (copy, ps) in sets.iter().enumerate() {
                // The server can clip downward into the intended support without
                // wall damage. Client floor contact is explicitly modeled above.
                if floor && copy > 0 {
                    continue;
                }
                let margin = if floor { 0. } else { self.opts.margin };
                for leg in ps.windows(2) {
                    let over = positive(T::cst(margin) - leg_sdf(leg[0], leg[1], b));
                    penalty = penalty + over * over * T::cst(0.5 * rho);
                }
            }
        }
        (next, nm, objective + penalty, objective)
    }
    fn terminal<T: Scalar>(&self, x: &[T; 8], rho: f64) -> (T, T) {
        let vz = if x[5].re() > 0.05 { x[5] } else { T::cst(0.05) };
        let remaining = (T::cst(self.finish.min[2].unwrap()) - x[2]) / vz;
        let mut penalty = T::cst(0.);
        for (i, &coordinate) in x.iter().enumerate().take(2) {
            if let Some(lo) = self.finish.min[i] {
                let e = positive(T::cst(lo + self.opts.margin) - coordinate);
                penalty = penalty + e * e * T::cst(rho / 2.);
            }
            if let Some(hi) = self.finish.max[i] {
                let e = positive(coordinate - T::cst(hi - self.opts.margin));
                penalty = penalty + e * e * T::cst(rho / 2.);
            }
        }
        (remaining + penalty, remaining)
    }
    fn crossed(&self, a: &X, b: &X) -> bool {
        a[2] <= self.finish.min[2].unwrap() && b[2] > self.finish.min[2].unwrap()
    }
    pub fn rollout(&self, u: &[U], rho: f64) -> Option<Plan> {
        self.forward_rollout(u, None, rho)
    }
    fn forward_rollout(
        &self,
        u: &[U],
        feedback: Option<(&Plan, &[U], &[Gain], f64)>,
        rho: f64,
    ) -> Option<Plan> {
        if u.is_empty() {
            return None;
        }
        let mut p = Plan {
            states: vec![self.initial],
            controls: Vec::new(),
            modes: vec![self.mode],
            objective: 0.,
            cost: 0.,
            finished: false,
        };
        for k in 0..self.opts.cap {
            let x = p.states[k];
            let mode = p.modes[k];
            let mut uk = *u.get(k).unwrap_or(u.last().unwrap());
            if let Some((reference, steps, gains, alpha)) = feedback
                && k < steps.len()
            {
                for a in 0..2 {
                    let dx: f64 = (0..8)
                        .map(|i| gains[k][a][i] * (x[i] - reference.states[k][i]))
                        .sum();
                    uk[a] += (alpha * steps[k][a] + dx).clamp(-0.3, 0.3);
                }
            }
            uk[1] = uk[1].clamp(-89.9 * D2R, 89.9 * D2R);
            let bs = physics::boxes(self.world, &x, uk, mode, self.forward_key(k))?;
            let (next, nm, cost, obj) = self.tick(k, &x, uk, mode, &bs, rho);
            if !next.iter().all(|v| v.is_finite()) || !cost.is_finite() {
                return None;
            }
            p.controls.push(uk);
            p.states.push(next);
            p.modes.push(nm);
            p.cost += cost;
            p.objective += obj;
            if self.crossed(&x, &next) {
                p.finished = nm.timed;
                break;
            }
        }
        let (c, o) = self.terminal(p.states.last().unwrap(), rho);
        p.cost += c;
        p.objective += o;
        (p.cost.is_finite() && p.objective.is_finite()).then_some(p)
    }
    /// AD of a complete tick. Weighted next-state Hessians supply the true DDP
    /// second-order dynamics, including the clipped landing's position update.
    fn quadratic(&self, k: usize, p: &Plan, rho: f64, vx: &X) -> Option<Quadratic> {
        let x = p.states[k];
        let u = p.controls[k];
        let m = p.modes[k];
        let bs = physics::boxes(self.world, &x, u, m, self.forward_key(k))?;
        let z: [Dual2SVec64<NZ>; NZ] = std::array::from_fn(|i| {
            Dual2SVec64::from_re(if i < 8 { x[i] } else { u[i - 8] }).derivative(i)
        });
        let (next, _, cost, _) =
            self.tick(k, &std::array::from_fn(|i| z[i]), [z[8], z[9]], m, &bs, rho);
        let mut weighted = cost;
        for i in 0..8 {
            weighted += next[i] * vx[i];
        }
        Some((
            next.map(|d| gradient(&d)),
            gradient(&weighted),
            hessian(&weighted),
        ))
    }
    #[allow(clippy::needless_range_loop)] // Small dense matrix algebra and symmetric writes.
    fn backward(&self, p: &Plan, rho: f64, regularization: f64) -> Option<(Vec<U>, Vec<Gain>)> {
        let n = p.controls.len();
        let last = p.states[n];
        let d: [Dual2SVec64<8>; 8] =
            std::array::from_fn(|i| Dual2SVec64::from_re(last[i]).derivative(i));
        let t = self.terminal(&d, rho).0;
        let mut vx = gradient(&t);
        let mut vxx = hessian(&t);
        let mut steps = vec![[0.; 2]; n];
        let mut gains = vec![[[0.; 8]; 2]; n];
        for k in (0..n).rev() {
            let (f, q, mut h) = self.quadratic(k, p, rho, &vx)?;
            for i in 0..NZ {
                for j in 0..NZ {
                    h[i][j] += (0..8)
                        .map(|a| f[a][i] * (0..8).map(|b| vxx[a][b] * f[b][j]).sum::<f64>())
                        .sum::<f64>();
                }
            }
            let r = [
                [h[8][8] + regularization, h[8][9]],
                [h[9][8], h[9][9] + regularization],
            ];
            let det = r[0][0] * r[1][1] - r[0][1] * r[1][0];
            if r[0][0] <= 0. || det <= 0. || !det.is_finite() {
                return None;
            }
            let inv = [
                [r[1][1] / det, -r[0][1] / det],
                [-r[1][0] / det, r[0][0] / det],
            ];
            let mut kk: U = std::array::from_fn(|a| -(inv[a][0] * q[8] + inv[a][1] * q[9]));
            let mut gain: Gain = std::array::from_fn(|a| {
                std::array::from_fn(|i| -(inv[a][0] * h[8][i] + inv[a][1] * h[9][i]))
            });
            let pitch = (p.controls[k][1] + kk[1]).clamp(-89.9 * D2R, 89.9 * D2R);
            if pitch != p.controls[k][1] + kk[1] {
                kk[1] = pitch - p.controls[k][1];
                kk[0] = -(q[8] + r[0][1] * kk[1]) / r[0][0];
                gain[1] = [0.; 8];
                gain[0] = std::array::from_fn(|i| -h[8][i] / r[0][0]);
            }
            let nv: X = std::array::from_fn(|i| {
                q[i] + (0..2)
                    .map(|a| {
                        gain[a][i] * q[8 + a]
                            + h[i][8 + a] * kk[a]
                            + (0..2)
                                .map(|b| gain[a][i] * h[8 + a][8 + b] * kk[b])
                                .sum::<f64>()
                    })
                    .sum::<f64>()
            });
            let mut nh: [[f64; 8]; 8] = std::array::from_fn(|i| {
                std::array::from_fn(|j| {
                    h[i][j]
                        + (0..2)
                            .map(|a| {
                                gain[a][i] * h[8 + a][j]
                                    + h[i][8 + a] * gain[a][j]
                                    + (0..2)
                                        .map(|b| gain[a][i] * h[8 + a][8 + b] * gain[b][j])
                                        .sum::<f64>()
                            })
                            .sum::<f64>()
                })
            });
            for i in 0..8 {
                for j in 0..i {
                    let a = (nh[i][j] + nh[j][i]) * 0.5;
                    nh[i][j] = a;
                    nh[j][i] = a;
                }
            }
            if !nv.iter().all(|v| v.is_finite()) || !nh.iter().flatten().all(|v| v.is_finite()) {
                return None;
            }
            vx = nv;
            vxx = nh;
            steps[k] = kk;
            gains[k] = gain;
        }
        Some((steps, gains))
    }
    /// Line search always resimulates modes and refits the finish horizon. Accepted
    /// candidates are exposed for independent exact-kernel acceptance by the caller.
    pub fn solve(&self, u: &[U], mut candidate: impl FnMut(&Plan)) -> Option<(Plan, Stats)> {
        let mut p = self.rollout(u, 100.)?;
        let mut stats = Stats::default();
        candidate(&p);
        for stage in 0..self.opts.stages {
            let rho = 100. * 10f64.powi(stage as i32);
            p = self.rollout(&p.controls, rho)?;
            let mut reg = 1e-3;
            for _ in 0..self.opts.iterations {
                stats.iterations += 1;
                let Some((steps, gains)) = self.backward(&p, rho, reg) else {
                    reg *= 10.;
                    if reg > 1e12 {
                        break;
                    }
                    continue;
                };
                let mut accepted = None;
                for j in 0..14 {
                    let alpha = 0.5f64.powi(j);
                    if let Some(trial) =
                        self.forward_rollout(&p.controls, Some((&p, &steps, &gains, alpha)), rho)
                        && trial.cost < p.cost - 1e-9
                    {
                        accepted = Some(trial);
                        break;
                    }
                }
                if let Some(next) = accepted {
                    let gain = p.cost - next.cost;
                    if schedule(&p) != schedule(&next) {
                        stats.landing_schedule_changes += 1;
                    }
                    p = next;
                    stats.accepted += 1;
                    reg = (reg * 0.3).max(1e-8);
                    candidate(&p);
                    if gain < 1e-7 {
                        break;
                    }
                } else {
                    reg *= 10.;
                    if reg > 1e12 {
                        break;
                    }
                }
            }
        }
        Some((p, stats))
    }
}
fn schedule(p: &Plan) -> Vec<usize> {
    (1..p.modes.len())
        .filter(|&i| p.modes[i].ground && !p.modes[i - 1].ground)
        .collect()
}
fn gradient<const N: usize>(d: &Dual2SVec64<N>) -> [f64; N] {
    d.v1.0
        .as_ref()
        .map_or([0.; N], |v| std::array::from_fn(|i| v[i]))
}
fn hessian<const N: usize>(d: &Dual2SVec64<N>) -> [[f64; N]; N] {
    d.v2.0.as_ref().map_or([[0.; N]; N], |v| {
        std::array::from_fn(|i| std::array::from_fn(|j| v[(i, j)]))
    })
}
