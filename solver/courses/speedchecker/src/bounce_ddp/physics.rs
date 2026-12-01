//! Smooth vanilla flight with perfect jumps on Speedchecker's start surfaces.
//! Contacts select branches on real values; duals differentiate the selected branch.
//! Horizontal/ceiling collision remains a constraint, as in the flight DDP. We do
//! not model step-ups, walking, lost glide, or setup alignment in this clean suffix.
use super::{D2R, U, X};
use etas::course::Bounds;
use sim::generic::{
    Generic, Scalar,
    ghost::{HALF_WIDTH, HEIGHT, l_move},
};
use sim::state::Input;
use world::{Aabb, World};

#[derive(Clone, Copy, Debug, Default)]
pub struct Mode {
    pub ground: bool,
    pub sprint: bool,
    pub delay: i32,
    pub timed: bool,
}

pub fn floor(b: &Aabb, start: &Bounds) -> bool {
    b.max[1] >= start.min[1].unwrap()
        && b.max[1] <= start.max[1].unwrap()
        && b.min[0] >= start.min[0].unwrap() - 1.
        && b.max[0] <= start.max[0].unwrap() + 1.
        && b.min[2] >= start.min[2].unwrap() - 1.
        && b.max[2] <= start.max[2].unwrap()
}

pub fn velocity<T: Scalar>(x: &[T; 8], u: [T; 2], m: Mode, forward: bool) -> [T; 3] {
    let k = Generic::default();
    let mut v = k.zero_small([x[3], x[4], x[5]]);
    if m.ground && (m.delay - 1).max(0) == 0 {
        if v[1].re() < 0.42_f32 as f64 {
            v[1] = T::cst(0.42_f32 as f64);
        }
        if m.sprint && forward {
            let (s, c) = u[0].sin_cos();
            v[0] = v[0] - s * T::cst(0.2);
            v[2] = v[2] + c * T::cst(0.2);
        }
    }
    let input = Input {
        yaw: u[0] * T::cst(1. / D2R),
        pitch: u[1] * T::cst(1. / D2R),
    };
    // Zeroing precedes the jump; do not zero the jump-adjusted velocity again.
    Generic {
        zero_small_velocity: false,
        ..k
    }
    .velocity(v, &k.look(&input))
}

pub fn boxes(w: &World, x: &X, u: U, m: Mode, forward: bool) -> Option<Vec<Aabb>> {
    let v = velocity(x, u, m, forward);
    // Include the client and both server copies, with space for clearance margins.
    let p = [x[0], x[1], x[2]];
    let points = [
        p,
        std::array::from_fn(|i| p[i] + v[i]),
        std::array::from_fn(|i| p[i] + 2. * v[i]),
        std::array::from_fn(|i| p[i] + v[i] + x[i + 3]),
    ];
    let area = Aabb {
        min: std::array::from_fn(|i| {
            points.iter().map(|p| p[i]).fold(f64::INFINITY, f64::min)
                - if i == 1 { 0.08 } else { HALF_WIDTH + 0.08 }
        }),
        max: std::array::from_fn(|i| {
            points
                .iter()
                .map(|p| p[i])
                .fold(f64::NEG_INFINITY, f64::max)
                + if i == 1 {
                    HEIGHT + 0.08
                } else {
                    HALF_WIDTH + 0.08
                }
        }),
    };
    w.collision_boxes(area).ok()
}

/// Return next continuous state, next discrete mode, and the actual move's L.
/// A landing clips Y first, before the horizontal legs, matching vanilla order.
pub fn step<T: Scalar>(
    x: &[T; 8],
    u: [T; 2],
    mut m: Mode,
    forward: bool,
    bs: &[Aabb],
    start: &Bounds,
) -> ([T; 8], Mode, [[T; 3]; 4]) {
    let p = [x[0], x[1], x[2]];
    let mut v = velocity(x, u, m, forward);
    let mut dy = v[1];
    if dy.re() < 0. {
        for b in bs.iter().filter(|b| floor(b, start)) {
            let overlap = [0, 2].into_iter().all(|i| {
                p[i].re() + HALF_WIDTH > b.min[i] + 1e-7 && p[i].re() - HALF_WIDTH < b.max[i] - 1e-7
            });
            let gap = T::cst(b.max[1]) - p[1];
            if overlap && gap.re() <= 1e-7 && gap.re() > dy.re() {
                dy = gap;
            }
        }
    }
    let landed = dy.re() != v[1].re() && v[1].re() < 0.;
    let moving = [v[0], dy, v[2]];
    let [a, b, end] = l_move(p, moving);
    if landed {
        v[1] = T::cst(0.);
    }
    m.delay = if m.ground {
        if (m.delay - 1).max(0) == 0 {
            10
        } else {
            (m.delay - 1).max(0)
        }
    } else {
        0
    };
    m.ground = landed;
    m.sprint &= forward;
    (
        [end[0], end[1], end[2], v[0], v[1], v[2], u[1], x[6]],
        m,
        [p, a, b, end],
    )
}
