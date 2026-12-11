//! The second derivatives of the dynamics the backward pass needs, by hand: the Hessian of `w . vel_next(v, u)` in
//! `(v_x, v_y, v_z, lead, pitch)`.
//!
//! why by hand? second-order duals took 46 times the `f64` step for it (1.1 us a tick, M5, 2026-12-10), most of a
//! DDP iteration. Weighted by `w`, the update is one scalar,
//!
//! `phi = 0.9 (a x + c z) + b y1 + k1 (0.9 D + b) + k2 (3.2 b - 0.9 D) + 0.1 H D`
//!
//! with `(a, b, c)` the weights times the drags, `y1` the velocity after gravity, `k1 = -0.1 y1 L` (lift to speed,
//! when `y1 < 0`), `k2 = 0.04 H S` (nose up, when pitch < 0), `H` the horizontal speed, `L = cos^2 pitch`,
//! `S = -sin pitch`, and `D = a dx + c dz` the weights along the look's horizontal direction, which is the
//! velocity's heading turned by the lead. Each factor depends on two or three of the five inputs, and its own
//! derivatives are short closed forms; the products go through [`J`], a dense value-gradient-Hessian triple.
//! It matches `vel_next`'s branches (the zeroing, `y1 < 0`, pitch < 0) as the duals take them, on values.

use sim::generic::{DRAG_XZ, DRAG_Y, GRAVITY, Generic, LiftShape, ZERO_XZ_SQR, ZERO_Y};

/// A value, gradient and Hessian over the five inputs.
#[derive(Clone, Copy)]
struct J {
    v: f64,
    g: [f64; 5],
    h: [[f64; 5]; 5],
}

const VX: usize = 0;
const VY: usize = 1;
const VZ: usize = 2;
const LEAD: usize = 3;
const PITCH: usize = 4;

impl J {
    fn cst(v: f64) -> J {
        J {
            v,
            g: [0.0; 5],
            h: [[0.0; 5]; 5],
        }
    }

    fn var(v: f64, i: usize) -> J {
        let mut j = J::cst(v);
        j.g[i] = 1.0;
        j
    }

    fn add(self, o: J) -> J {
        J {
            v: self.v + o.v,
            g: std::array::from_fn(|i| self.g[i] + o.g[i]),
            h: std::array::from_fn(|i| std::array::from_fn(|j| self.h[i][j] + o.h[i][j])),
        }
    }

    fn scale(self, s: f64) -> J {
        J {
            v: self.v * s,
            g: self.g.map(|x| x * s),
            h: self.h.map(|r| r.map(|x| x * s)),
        }
    }

    fn plus(self, c: f64) -> J {
        J { v: self.v + c, ..self }
    }

    fn mul(self, o: J) -> J {
        J {
            v: self.v * o.v,
            g: std::array::from_fn(|i| self.g[i] * o.v + o.g[i] * self.v),
            h: std::array::from_fn(|i| {
                std::array::from_fn(|j| {
                    self.h[i][j] * o.v + o.h[i][j] * self.v + self.g[i] * o.g[j] + o.g[i] * self.g[j]
                })
            }),
        }
    }
}

/// `D = a dx + c dz`, where `(dx, dz)` is the unit heading of `(vx, vz)` turned by `lead`:
/// `dx = (vx cos l - vz sin l) / h`, `dz = (vz cos l + vx sin l) / h`. None at `h = 0`.
fn along(vx: f64, vz: f64, lead: f64, a: f64, c: f64) -> Option<J> {
    let h = (vx * vx + vz * vz).sqrt();
    if h <= 0.0 {
        return None;
    }
    let n = [vx / h, vz / h];
    let (sl, cl) = lead.sin_cos();
    // D = q . n with q = (alpha, beta); turning q by the lead: alpha' = beta, beta' = -alpha
    let (alpha, beta) = (a * cl + c * sl, c * cl - a * sl);
    let d = alpha * n[0] + beta * n[1];
    let dl = beta * n[0] - alpha * n[1];
    // d/dv of q . n is (q - (q . n) n) / h; its Hessian -(g n' + n g') / h - (q . n)(I - n n') / h^2
    let gv = [(alpha - d * n[0]) / h, (beta - d * n[1]) / h];
    let glv = [(beta - dl * n[0]) / h, (-alpha - dl * n[1]) / h];
    let mut j = J::cst(d);
    let at = [VX, VZ];
    for i in 0..2 {
        j.g[at[i]] = gv[i];
        j.h[at[i]][LEAD] = glv[i];
        j.h[LEAD][at[i]] = glv[i];
        for k in 0..2 {
            let delta = if i == k { 1.0 } else { 0.0 };
            j.h[at[i]][at[k]] = -(gv[i] * n[k] + n[i] * gv[k]) / h - d * (delta - n[i] * n[k]) / (h * h);
        }
    }
    j.g[LEAD] = dl;
    j.h[LEAD][LEAD] = -d;
    Some(j)
}

/// The Hessian of `w . vel_next(k, v, u)` in `(v, u)`, or None where this doesn't cover the kernel: lift hooks, the
/// dead tick at pitch -90, no horizontal velocity (where the heading is undefined).
pub fn vel_next_hess(k: &Generic, v: [f64; 3], u: [f64; 2], w: [f64; 3]) -> Option<[[f64; 5]; 5]> {
    if k.hooks.lift_shape != LiftShape::Vanilla || u[1] <= -std::f64::consts::FRAC_PI_2 {
        return None;
    }
    let (a, b, c) = (w[0] * DRAG_XZ, w[1] * DRAG_Y, w[2] * DRAG_XZ);
    let d = along(v[0], v[2], u[0], a, c)?;
    // the zeroing: a zeroed component is a constant 0
    let zero_xz = k.zero_small_velocity && v[0] * v[0] + v[2] * v[2] < ZERO_XZ_SQR;
    let zero_y = k.zero_small_velocity && v[1].abs() < ZERO_Y;
    let (x, z) = if zero_xz {
        (J::cst(0.0), J::cst(0.0))
    } else {
        (J::var(v[0], VX), J::var(v[2], VZ))
    };
    let y = if zero_y { J::cst(0.0) } else { J::var(v[1], VY) };
    let hor = x.v * x.v + z.v * z.v;
    let big_h = if hor > 0.0 {
        let s = hor.sqrt();
        let n = [x.v / s, z.v / s];
        let mut j = J::cst(s);
        let at = [VX, VZ];
        for i in 0..2 {
            j.g[at[i]] = n[i];
            for kk in 0..2 {
                let delta = if i == kk { 1.0 } else { 0.0 };
                j.h[at[i]][at[kk]] = (delta - n[i] * n[kk]) / s;
            }
        }
        j
    } else {
        J::cst(0.0)
    };
    let (sp, cp) = u[1].sin_cos();
    let mut lift = J::cst(cp * cp);
    lift.g[PITCH] = -2.0 * sp * cp;
    lift.h[PITCH][PITCH] = -2.0 * (cp * cp - sp * sp);

    let y1 = y.add(lift.scale(0.75 * GRAVITY)).plus(-GRAVITY);
    let mut phi = x.scale(0.9 * a).add(z.scale(0.9 * c)).add(y1.scale(b)).add(big_h.mul(d).scale(0.1));
    if y1.v < 0.0 {
        let k1 = y1.mul(lift).scale(-0.1);
        phi = phi.add(k1.mul(d.scale(0.9).plus(b)));
    }
    if u[1] < 0.0 {
        let mut s = J::cst(-sp);
        s.g[PITCH] = -cp;
        s.h[PITCH][PITCH] = sp;
        let k2 = big_h.mul(s).scale(0.04);
        phi = phi.add(k2.mul(d.scale(-0.9).plus(3.2 * b)));
    }
    Some(phi.h)
}

#[cfg(test)]
mod tests {
    use super::super::{hess, vel_next};
    use super::*;

    /// Against second-order duals, over random states: both signs of pitch and of `v_y` after gravity, the
    /// zeroing bands, near-vertical pitch, and slow and fast flight.
    #[test]
    fn matches_duals() {
        let k = Generic::default();
        let mut s = 0x2545F4914F6CDD1Du64;
        let mut r = |lo: f64, hi: f64| {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            lo + (hi - lo) * ((s >> 11) as f64 / (1u64 << 53) as f64)
        };
        let mut worst = 0.0f64;
        for t in 0..200_000 {
            let scale = [3.0, 0.3, 0.01, 0.002][t % 4];
            let yscale = [3.0, 0.3, 0.004, 0.002][(t / 4) % 4];
            let v = [r(-1.0, 1.0) * scale, r(-1.0, 1.0) * yscale, r(-1.0, 1.0) * scale];
            let u = [r(-3.2, 3.2), r(-89.99f64.to_radians(), 90f64.to_radians())];
            let w = [r(-2.0, 2.0), r(-2.0, 2.0), r(-2.0, 2.0)];
            let Some(got) = vel_next_hess(&k, v, u, w) else {
                continue;
            };
            let z5 = [v[0], v[1], v[2], u[0], u[1]];
            let (_, _, want) = hess(
                |z| {
                    let n = vel_next(&k, [z[0], z[1], z[2]], [z[3], z[4]]);
                    n[0] * w[0] + n[1] * w[1] + n[2] * w[2]
                },
                &z5,
            );
            let size = want.iter().flatten().fold(1e-3f64, |m, x| m.max(x.abs()));
            for i in 0..5 {
                for j in 0..5 {
                    let e = (got[i][j] - want[i][j]).abs() / size;
                    worst = worst.max(e);
                    assert!(e < 1e-9, "{v:?} {u:?} {w:?}: [{i}][{j}] {} against {}", got[i][j], want[i][j]);
                }
            }
        }
        println!("worst relative error {worst:e}");
    }
}
