//! DDP (iLQR with the dynamics' second-order terms) through ghost walls under an
//! augmented Lagrangian, on the generic kernel. First derivatives come from `Jet`s, the
//! dynamics' second derivatives are written out (`curv`), and the goal's come from
//! second-order duals.
//! Ported in method from elytrasim's corner-time `ilqr.rs`, not in structure.
//!
//! The state is position and velocity. The control is `(lead, pitch)` in radians:
//! lead is the yaw less the heading of the velocity the tick starts with. why lead?
//! corner-time found it conditions the solve better than absolute yaw, and the
//! feedback a re-solve gives is then relative to the flown velocity. [`Plan::inputs`]
//! turns a plan back into absolute rotations.
//!
//! Walls are the PHR price of the clearance of each of the L-shaped move's three legs
//! (`ghost::leg_sdf`: exact for a leg, where its points alone miss boxes thinner than
//! a leg), Gauss-Newton, one multiplier per leg. The goal ([`Goal`]) is a terminal
//! cost. Second derivatives of the dynamics enter `Q`, which a time objective needs:
//! its cost is all terminal, so the curvature that makes an optimum interior
//! (turning bleeds speed) is in the dynamics alone. Dual numbers take the branch the value takes, so at the kernel's kinks
//! (pitch 0, `v_y = 0` after gravity) the derivative is one-sided, never a stencil
//! straddling the kink, which corner-time found pins pitch at 0.
//!
//! An optional price on the rotation's change per tick ([`Rate`]) couples consecutive
//! ticks, so the backward pass's state is `(x, previous yaw, previous pitch)`. It's off by
//! default; off, those two rows are zero and the solve is the same.

use std::f64::consts::PI;
use std::sync::Arc;

use sim::generic::ghost::{l_move, leg_sdf, relaxed_move, segment_sdf};
use sim::generic::num_dual::{Dual2SVec64, DualNum};
use sim::generic::{Generic, Jet, PITCH_MAX, PITCH_MIN, Scalar};
use sim::state::Input;

use super::gate::ValueTable;

mod curv;
pub use curv::vel_next_hess;
use super::walls::Walls;

/// Position, velocity.
pub type X = [f64; 6];
/// `[lead, pitch]`, radians.
pub type U = [f64; 2];

pub const D2R: f64 = PI / 180.0;
/// Constraints per tick: the legs of the L-shaped move.
pub const NP: usize = 3;
/// Legs priced per tick: the move's, then the server's two ([`Opts::server`]).
pub const NL: usize = 3 * NP;
/// The plane goal's floor on the rate toward the plane, so a horizon that never
/// reaches it and turns away isn't worth minus a lot.
const RATE_MIN: f64 = 0.05;

/// Where a stretch ends.
#[derive(Debug, Clone, PartialEq)]
pub enum Goal {
    /// Cross the plane `normal . pos = at` in least time, timed by secant: with the
    /// horizon cut to the first tick past it, `N - past_N / rate_N`, which is exact
    /// because the last move is `v_N`. The horizon grows by holding the last control,
    /// up to `cap` ticks.
    Plane {
        normal: [f64; 3],
        at: f64,
        cap: usize,
    },
    /// [`Goal::Plane`]'s secant time, for a plane the route passes more than once and a
    /// finish that is a box on it: only a crossing from behind the plane to past it counts,
    /// and the state past it is held to `lo ..= hi` (a quadratic price at the walls' `rho`,
    /// so it closes as the price grows). why rising only? academy's route starts past its
    /// finish plane and crosses it the wrong way first. Use an infinite bound for a free
    /// axis.
    Gate {
        normal: [f64; 3],
        at: f64,
        cap: usize,
        lo: [f64; 3],
        hi: [f64; 3],
    },
    /// Be at `target` after exactly the horizon's ticks. Each coordinate's error over
    /// `scale` is held to 0 under the augmented Lagrangian; min time is a search over
    /// the horizon outside the solve.
    Reach { target: X, scale: X },
    /// As [`Goal::Reach`], but velocity by its direction: the error in each velocity coordinate is the unit
    /// velocity's against the target's, over `scale`; the speed is free. why? to land on a flight's position and
    /// heading while keeping a speed it doesn't have
    Aim { target: X, scale: X },
    /// Cross the gate of `table` from behind, inside its window, for the best time spent plus
    /// what the rest of the course is worth from there: `time_weight * (N - past_N / rate_N)`
    /// plus the table at the crossing. why a weight? ticks before a course's timer starts cost
    /// nothing, so a stretch that ends at the timer's plane takes 0. The horizon grows as for
    /// [`Goal::Plane`].
    Table {
        table: Arc<ValueTable>,
        cap: usize,
        time_weight: f64,
    },
}

/// A price on how far the rotation moves in a tick, yaw and pitch each, in radians: the
/// pseudo-Huber `weight * delta^2 * (sqrt(1 + (d / delta)^2) - 1)`, so `weight * d^2 / 2`
/// under `delta` and about `weight * delta * |d|` over it. why not plain quadratic? one big
/// snap costs what the same travel costs in chatter, so with a small `delta` chatter goes
/// and the snaps a route needs stay. For continuation: solve with it, shrink it, end at 0.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Rate {
    /// 0 turns the price off.
    pub weight: f64,
    pub delta: f64,
    /// The rotation before the first tick, `[yaw, pitch]` in radians, to price the first
    /// tick's change too. None leaves the first tick free.
    pub from: Option<[f64; 2]>,
    /// The rotation after the last tick, `[yaw, pitch]` in radians, to price the change into
    /// it too. why? a reach's last control is where its end state's error is cheapest to pay,
    /// so without this it snaps there and back.
    pub to: Option<[f64; 2]>,
    /// Price a change of yaw times the cosine of the mean of its two ticks' pitches. why? near vertical, yaw
    /// hardly moves the flight, so a quick turn there should cost little, and with no step as pitch passes.
    pub fade: bool,
}

impl Rate {
    pub fn new(weight: f64, delta: f64) -> Self {
        Rate {
            weight,
            delta,
            from: None,
            to: None,
            fade: false,
        }
    }

    /// The price of a change `d`, its slope, and its slope over `d` (a Gauss-Newton
    /// curvature that majorizes the price, so never negative).
    fn price(&self, d: f64) -> (f64, f64, f64) {
        let r = (1.0 + (d / self.delta).powi(2)).sqrt();
        let curv = self.weight / r;
        (
            self.weight * self.delta * self.delta * (r - 1.0),
            curv * d,
            curv,
        )
    }
}

/// The augmented Lagrangian's schedule and the solve's tolerances.
#[derive(Debug, Clone, PartialEq)]
pub struct Opts {
    /// Clearance margin, blocks: every leg keeps at least this.
    pub margin: f64,
    /// First price, its growth per stage, at most this many stages. The default
    /// starts at 100. why not 1? the cost is in ticks, and at 1 the first stage
    /// tunnels through a thin wall for a tick's gain, then can't get back: the wall's
    /// gradient inside points along its thickness (the toy test did this).
    pub c0: f64,
    pub grow: f64,
    pub stages: usize,
    /// DDP iterations per stage, at most.
    pub iters: usize,
    /// Reach: the goal's price over the walls'.
    pub goal_weight: f64,
    /// Reach: done when every scaled error is under this.
    pub tol: f64,
    pub rate: Rate,
    /// Keep the server's copy of the player clear too. The server moves its copy once per
    /// tick, from the pose the client just sent, by a velocity it evolves itself, which in a
    /// clean flight is the client's: `p_t + v_t` (singleplayer log, to 2e-4), a box the client
    /// never flies through in a turn. A hit there zeroes that axis of its velocity, and one
    /// losing over 0.3 b/t of horizontal speed comes back as damage and a `set_entity_motion`
    /// that throws the client off the plan (academy, 2026-11-05: all three aborts). Also holds
    /// `p_t + v_(t-1)`, a copy a tick behind. why? all 8 aborts of 25 flown on the server
    /// (2026-11-05 03:14) were at ticks only that box hit. The horizon's last tick isn't held:
    /// its end is a pin or past the finish.
    pub server: bool,
    /// What to add to the kernel's next state, per tick from `x0`: the faithful kernel's step less the generic's along a
    /// flown plan. why? with these a whole solve flies as planned under the game, so it needs no windows of re-solves to
    /// follow it, and their seams. Constant for the derivatives, since the gap barely moves with the state.
    pub defects: Option<Arc<Vec<X>>>,
    /// Hold each tick's legs off the L, per tick from `x0`, as `ghost::relaxed_move`'s `s`; past the end, the last.
    /// why? a line clear by chords stays clear when its ticks slide along it, where an L's corners land somewhere new at
    /// every sub-tick phase, so a solve here can look for lines the L's can't reach, to carry back by moving `s` to 0. Not
    /// physics: only a plan at `s = 0` flies. None is the L.
    pub relax: Option<Arc<Vec<[f64; 2]>>>,
    /// Hold every tick clear under each of these `ghost::relaxed_move` weights at once, in place of `relax`: each leg reads its
    /// worst. why? a plan clear this way has lines of both kinds, so it needs no carrying back to the L. Not physics either.
    pub joint: Option<Arc<Vec<[f64; 2]>>>,
    /// Least pitch, degrees, per tick from `x0`, over the kernel's own; past the end, the kernel's. why? to ask
    /// whether a stretch needs to look up (pitch under 0): solve it with this at 0 and compare.
    pub pitch_lo: Option<Arc<Vec<f64>>>,
    /// How a leg's clearance combines the boxes near it. Only for the L (no `relax` or `joint`).
    pub clearance: Clearance,
    /// Blocks past the margin within which an inactive leg still gives the backward pass its curvature, `rho g g'`.
    /// why? PHR's price is flat until a leg reaches the margin, so DDP can't see a wall it is about to hit: it steps
    /// into it and the line search halves to nothing (academy's 527 under `EachBox`, 2026-12-07: 352 of 362 failed
    /// searches were on a leg inactive before the step). The cost is unchanged; only the model is warier.
    pub anticipate: f64,
    /// The most curvature an `anticipate` leg borrows, in place of `rho`. why? `rho` grows to 1e10 over the stages, and
    /// at that a wall in the band reads rigid and the steps go tiny (0.02 blocks of band: 600.9656 against 600.9317).
    pub anticipate_rho: f64,
}

/// How a leg's clearance combines the boxes near it.
///
/// why not always the nearest? a sweep's distance to one box has a continuous gradient while it's clear, but the least
/// over boxes kinks wherever the nearest box changes: at a seam between two boxes not flush, or between two obstacles.
/// There DDP's model holds only for a tiny step, and the solve crawls (academy's 527, 2026-12-07: 656 of 1662
/// iterations spent every halving of the line search; most blamed a nearest box switching).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum Clearance {
    /// The least over boxes, one constraint per leg.
    #[default]
    Min,
    /// `-T ln sum exp(-d_i / T)` over the boxes within `6 T` of the least: smooth, and never over the least (by at most
    /// `T ln n` under it), so a plan clear by it is clear.
    Soft(f64),
    /// Each box within `reach` of the margin its own constraint, with its own multiplier: exact, and no kink.
    EachBox { reach: f64 },
    /// Each box within `reach` of the margin priced by a truncated log barrier, `mu (-ln z + z - 1)` for
    /// `z = (d - margin) / reach` under 1, `mu = 1 / rho`, in place of the augmented Lagrangian. why? PHR's price is
    /// flat until the margin, so DDP can't see a wall before it touches it; a barrier's curvature, `mu / (z reach)^2`, is
    /// there before contact and grows toward it. The plan must start strictly clear of the margin.
    Barrier { reach: f64 },
}

impl Default for Opts {
    fn default() -> Self {
        Opts {
            defects: None,
            relax: None,
            joint: None,
            pitch_lo: None,
            clearance: Clearance::Min,
            anticipate: 0.0,
            anticipate_rho: f64::INFINITY,
            margin: 0.02,
            c0: 100.0,
            grow: 10.0,
            stages: 8,
            iters: 60,
            goal_weight: 100.0,
            tol: 1e-7,
            rate: Rate::default(),
            server: false,
        }
    }
}

/// One stretch to solve.
#[derive(Debug, Clone)]
pub struct Problem<'a> {
    pub kernel: Generic,
    pub walls: &'a Walls,
    pub x0: X,
    pub goal: Goal,
    pub opts: Opts,
}

/// The augmented Lagrangian's price and multipliers, kept for warm re-solves.
#[derive(Debug, Clone, PartialEq)]
pub struct Multipliers {
    pub rho: f64,
    /// Per tick, per leg.
    pub walls: Vec<[f64; NL]>,
    /// Reach: per coordinate.
    pub goal: X,
    /// [`Clearance::EachBox`]: per tick, `(leg, box, multiplier)` for each box near a leg with a multiplier over 0.
    pub each_box: Vec<Vec<(usize, usize, f64)>>,
}

impl Multipliers {
    pub fn new(rho: f64, n: usize) -> Self {
        Multipliers {
            rho,
            walls: vec![[0.0; NL]; n],
            goal: [0.0; 6],
            each_box: vec![Vec::new(); n],
        }
    }

    /// Drop the first `k` ticks (a receding horizon's shift).
    pub fn shifted(&self, k: usize) -> Self {
        Multipliers {
            rho: self.rho,
            walls: self.walls[k.min(self.walls.len())..].to_vec(),
            goal: self.goal,
            each_box: self.each_box[k.min(self.each_box.len())..].to_vec(),
        }
    }

    /// [`Clearance::EachBox`]: tick `k`'s multiplier for leg `l` against box `b`.
    fn box_multiplier(&self, k: usize, l: usize, b: usize) -> f64 {
        self.each_box
            .get(k)
            .and_then(|v| v.iter().find(|p| p.0 == l && p.1 == b))
            .map_or(0.0, |p| p.2)
    }
}

/// Controls and the states they fly through the walls (`x.len() == u.len() + 1`).
#[derive(Debug, Clone, PartialEq)]
pub struct Plan {
    pub u: Vec<U>,
    pub x: Vec<X>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Stage {
    pub rho: f64,
    /// Plane: the secant time; Reach: the largest scaled error.
    pub value: f64,
    pub worst: f64,
    pub iters: usize,
}

#[derive(Debug, Clone)]
pub struct Solved {
    pub plan: Plan,
    pub mult: Multipliers,
    pub stages: Vec<Stage>,
    /// Clear of every wall to the margin, and the goal met (Plane: crossed; Reach:
    /// within `tol`).
    pub feasible: bool,
}

/// The velocity heading, radians, in yaw's convention (look = `(-sin yaw, cos yaw)`).
fn heading<D: Scalar>(v: &[D; 3]) -> D {
    (-v[0]).atan2(v[2])
}

/// The kernel's velocity update under a `(lead, pitch)` control.
///
/// The look's direction is the velocity's unit heading turned by the lead, not `sin_cos(atan2(..) + lead)`: the same
/// in exact arithmetic, and half the trig (as of 2026-12-10 the trig was most of an `f64` tick). With no horizontal
/// velocity there's no heading to turn, and the yaw is `atan2`'s of the signed zeros, as before.
pub fn vel_next<D: Scalar>(k: &Generic, v: [D; 3], u: [D; 2]) -> [D; 3] {
    let h2 = v[0] * v[0] + v[2] * v[2];
    let dir = if h2.re() > 0.0 {
        let h = h2.sqrt();
        let (sl, cl) = u[0].sin_cos();
        [(v[0] * cl - v[2] * sl) / h, (v[2] * cl + v[0] * sl) / h]
    } else {
        let (s, c) = (heading(&v) + u[0]).sin_cos();
        [-s, c]
    };
    k.velocity(v, &k.look_dir(dir, u[1]))
}

/// One tick through the walls: the next state and the corners of its move (the start,
/// then [`l_move`]'s points), whose consecutive pairs are its legs.
pub fn step<D: Scalar>(
    k: &Generic,
    x: &[D; 6],
    u: [D; 2],
) -> ([D; 6], [[D; 3]; NP + 1]) {
    let pos = [x[0], x[1], x[2]];
    let v = vel_next(k, [x[3], x[4], x[5]], u);
    let [a, b, e] = l_move(pos, v);
    ([e[0], e[1], e[2], v[0], v[1], v[2]], [pos, a, b, e])
}

/// The legs of the server's move from `pos` by `v`: [`step`]'s shape, the same L.
fn server_legs<D: Scalar>(
    pos: [D; 3],
    v: [D; 3],
    s: [f64; 2],
) -> [[[D; 3]; 2]; NP] {
    let [a, b, e] = if s == [0.0; 2] {
        l_move(pos, v)
    } else {
        relaxed_move(pos, v, s)
    };
    [[pos, a], [a, b], [b, e]]
}

/// The legs of a tick: the move's, then the server's from where the move ended, by the new
/// velocity and by the one before it.
fn tick_legs<D: Scalar>(
    k: &Generic,
    x: &[D; 6],
    u: [D; 2],
    s: [f64; 2],
) -> ([D; 6], [[[D; 3]; 2]; NL]) {
    let (n, _) = step(k, x, u);
    let moved = server_legs([x[0], x[1], x[2]], [n[3], n[4], n[5]], s);
    let server = server_legs([n[0], n[1], n[2]], [n[3], n[4], n[5]], s);
    let behind = server_legs([n[0], n[1], n[2]], [x[3], x[4], x[5]], s);
    let legs = std::array::from_fn(|l| match l / NP {
        0 => moved[l],
        1 => server[l - NP],
        _ => behind[l - 2 * NP],
    });
    (n, legs)
}

/// The states the server's box would hit a wall from, and the clearance: what
/// [`Opts::server`] keeps away from.
pub fn server_hits(walls: &Walls, x: &[X]) -> Vec<(usize, f64)> {
    x.iter()
        .enumerate()
        .filter_map(|(t, s)| {
            let pos = [s[0], s[1], s[2]];
            let clear = |v: [f64; 3]| {
                server_legs(pos, v, [0.0; 2])
                    .iter()
                    .map(|[a, b]| walls.clearance(*a, *b).0)
                    .fold(f64::INFINITY, f64::min)
            };
            let behind = t
                .checked_sub(1)
                .map_or(f64::INFINITY, |p| clear([x[p][3], x[p][4], x[p][5]]));
            let c = clear([s[3], s[4], s[5]]).min(behind);
            (c < 0.0).then_some((t, c))
        })
        .collect()
}

/// The PHR price of clearance `c` under `margin`, and `a`, its derivative in `-c`.
fn phr(c: f64, lam: f64, rho: f64, margin: f64) -> (f64, f64) {
    let a = (lam + rho * (margin - c)).max(0.0);
    ((a * a - lam * lam) / (2.0 * rho), a)
}

fn grad<const N: usize>(d: &Jet<N>) -> [f64; N] {
    d.eps
}

/// Value, gradient and Hessian of `f` at `z`, from one pass of second-order duals.
fn hess<const N: usize>(
    f: impl Fn(&[Dual2SVec64<N>; N]) -> Dual2SVec64<N>,
    z: &[f64; N],
) -> (f64, [f64; N], [[f64; N]; N]) {
    let d: [Dual2SVec64<N>; N] =
        std::array::from_fn(|i| Dual2SVec64::<N>::from_re(z[i]).derivative(i));
    let r = f(&d);
    let g = match &r.v1.0 {
        Some(m) => std::array::from_fn(|i| m[i]),
        None => [0.0; N],
    };
    let h = match &r.v2.0 {
        Some(m) => std::array::from_fn(|i| std::array::from_fn(|j| m[(i, j)])),
        None => [[0.0; N]; N],
    };
    (r.re, g, h)
}

/// A tick's clearances: each leg's, its nearest box, and the collision model it reads worst under.
type Clr = [(f64, Option<usize>, u8); NL];

/// The backward pass's state: the position, the velocity, the previous yaw and pitch.
const NS: usize = 8;
/// [`NS`] and the control.
const NZ: usize = NS + 2;
/// `z`'s index of the lead; the pitch is next.
const UZ: usize = NS;

/// `(v_x, v_z)`'s partials of the velocity heading. 0 for no horizontal velocity, where
/// it's undefined.
fn heading_grad(x: &X) -> [f64; 2] {
    let h = x[3] * x[3] + x[5] * x[5];
    if h > 0.0 {
        [-x[5] / h, x[3] / h]
    } else {
        [0.0; 2]
    }
}

/// The absolute yaw a control flies, radians, on no particular branch.
fn yaw_rad(x: &X, u: &U) -> f64 {
    heading(&[x[3], x[4], x[5]]) + u[0]
}

/// A tick's rotation, `[yaw, pitch]` in radians: what [`Rate::from`] wants.
pub fn rotation(x: &X, u: &U) -> [f64; 2] {
    [yaw_rad(x, u), u[1]]
}

/// Radians, into [-pi, pi).
fn wrap(d: f64) -> f64 {
    (d + PI).rem_euclid(2.0 * PI) - PI
}

/// A tick's first derivatives in `z = (x, u)`: the next state's Jacobian, and per
/// leg its PHR slope `a` and clearance gradient (zero where inactive).
struct TickDerivs {
    fz: [[f64; 8]; 6],
    walls: Vec<(f64, [f64; 8])>,
    /// Per entry of `walls`, its curvature weight where it isn't PHR's.
    curv: Vec<Option<f64>>,
}

/// `z = (x, prev, u)`'s index of an index into `(x, u)`.
fn lift(i: usize) -> usize {
    if i < 6 { i } else { i + 2 }
}

impl TickDerivs {
    /// The Jacobian of the lifted state's next value in `z`.
    fn lifted(&self, x: &X) -> [[f64; NZ]; NS] {
        let mut f = [[0.0; NZ]; NS];
        for r in 0..6 {
            for i in 0..8 {
                f[r][lift(i)] = self.fz[r][i];
            }
        }
        let hg = heading_grad(x);
        f[6][3] = hg[0];
        f[6][5] = hg[1];
        f[6][UZ] = 1.0;
        f[7][UZ + 1] = 1.0;
        f
    }
}

impl Plan {
    /// The rotations this plan flies, degrees, as the game holds them. Yaw is unwrapped
    /// to within 180 of the previous tick's, starting from `yaw_from`. why unwrap? the
    /// game's yaw is unbounded and the faithful kernel sees its float bits, so the
    /// branch is part of the plan.
    pub fn inputs(&self, yaw_from: f64) -> Vec<Input<f32>> {
        let mut prev = yaw_from;
        self.u
            .iter()
            .zip(&self.x)
            .map(|(u, x)| {
                let (input, yaw) = input_at(x, u, prev);
                prev = yaw;
                input
            })
            .collect()
    }
}

/// The rotation control `u` flies from state `x`, as the game holds it, with its yaw
/// (degrees, unrounded) on the branch nearest `near`.
pub fn input_at(x: &X, u: &U, near: f64) -> (Input<f32>, f64) {
    let yaw = absolute_yaw(x, u[0], near);
    (
        Input {
            yaw: yaw as f32,
            pitch: (u[1] / D2R).clamp(PITCH_MIN, PITCH_MAX) as f32,
        },
        yaw,
    )
}

/// Degrees: the yaw of `lead` (radians) off `x`'s velocity heading, on the branch
/// nearest `near`.
pub fn absolute_yaw(x: &X, lead: f64, near: f64) -> f64 {
    let yaw = (heading(&[x[3], x[4], x[5]]) + lead) / D2R;
    yaw + 360.0 * ((near - yaw) / 360.0).round()
}

/// Radians, in [-pi, pi): the lead of a yaw (degrees) off `x`'s velocity heading.
pub fn lead_of(x: &X, yaw: f64) -> f64 {
    let l = yaw * D2R - heading(&[x[3], x[4], x[5]]);
    (l + PI).rem_euclid(2.0 * PI) - PI
}

/// A control from degrees.
pub fn control(lead: f64, pitch_deg: f64) -> U {
    [lead, pitch_deg.clamp(PITCH_MIN, PITCH_MAX) * D2R]
}

/// `ETAS_DDP_TRACE=1`: print each DDP iteration's line search to stderr.
fn trace() -> bool {
    static T: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *T.get_or_init(|| std::env::var_os("ETAS_DDP_TRACE").is_some())
}

impl<'a> Problem<'a> {
    /// Tick `k`'s pitch bounds, radians.
    fn pitch_bounds(&self, k: usize) -> (f64, f64) {
        let lo = self
            .opts
            .pitch_lo
            .as_ref()
            .and_then(|v| v.get(k))
            .map_or(PITCH_MIN, |&p| p.max(PITCH_MIN));
        (lo * D2R, PITCH_MAX * D2R)
    }

    fn clamp_pitch_at(&self, k: usize, u: &mut U) {
        let (lo, hi) = self.pitch_bounds(k);
        u[1] = u[1].clamp(lo, hi);
    }

    /// The kernel's next state from `x` under `u`, tick `k` from `x0`, with its defect.
    fn advance(&self, k: usize, x: &X, u: U) -> X {
        let mut n = step(&self.kernel, x, u).0;
        if let Some(d) = self.opts.defects.as_ref().and_then(|d| d.get(k)) {
            for i in 0..6 {
                n[i] += d[i];
            }
        }
        n
    }

    pub fn rollout(&self, u: &[U]) -> Vec<X> {
        let mut x = Vec::with_capacity(u.len() + 1);
        x.push(self.x0);
        for (k, &uk) in u.iter().enumerate() {
            let n = self.advance(k, x.last().unwrap(), uk);
            x.push(n);
        }
        x
    }

    /// Tick `k`'s `ghost::relaxed_move` weights.
    fn relax_at(&self, k: usize) -> [f64; 2] {
        self.opts
            .relax
            .as_ref()
            .and_then(|r| r.get(k).or(r.last()).copied())
            .unwrap_or([0.0; 2])
    }

    /// Whether legs can run off the axes, so `leg_sdf` isn't exact.
    fn off_axis(&self) -> bool {
        self.opts.relax.is_some() || self.opts.joint.is_some()
    }

    /// The clearance of a leg and the nearest box.
    fn leg_clearance(&self, from: [f64; 3], to: [f64; 3]) -> (f64, Option<usize>) {
        if self.off_axis() {
            self.walls.segment_clearance(from, to)
        } else {
            self.walls.clearance(from, to)
        }
    }

    /// [`Clearance::Soft`]: the boxes it reads for a leg, and its value.
    fn soft(&self, t: f64, from: [f64; 3], to: [f64; 3]) -> (f64, Vec<(f64, usize)>) {
        let near = self.walls.near(from, to, f64::INFINITY);
        let least = near.iter().map(|n| n.0).fold(f64::INFINITY, f64::min);
        let near: Vec<_> = near.into_iter().filter(|n| n.0 < least + 6.0 * t).collect();
        let sum: f64 = near.iter().map(|n| (-(n.0 - least) / t).exp()).sum();
        (least - t * sum.ln(), near)
    }

    /// [`Clearance::EachBox`]: the boxes a leg of tick `k` is priced against: those within `reach` of the margin, and any
    /// with a multiplier.
    fn near_boxes(
        &self,
        m: &Multipliers,
        k: usize,
        l: usize,
        from: [f64; 3],
        to: [f64; 3],
        reach: f64,
    ) -> Vec<(f64, usize)> {
        let mut near = self.walls.near(from, to, self.opts.margin + reach);
        if let Some(v) = m.each_box.get(k) {
            for p in v.iter().filter(|p| p.0 == l && p.2 > 0.0) {
                if !near.iter().any(|n| n.1 == p.1) {
                    near.push((leg_sdf(from, to, &self.walls.obstacle(p.1)), p.1));
                }
            }
        }
        near
    }

    /// Tick `k`'s wall price under `m`, by the clearance mode.
    fn wall_cost(&self, m: &Multipliers, k: usize, n: usize, x: &X, u: U) -> f64 {
        match self.opts.clearance {
            Clearance::Min => self.wall_min(m, k, &self.clearances_by(k, n, x, u)),
            Clearance::Soft(t) => {
                let (_, legs) = tick_legs(&self.kernel, x, u, self.relax_at(k));
                (0..NL)
                    .filter(|&l| self.leg_held(l, k, n))
                    .map(|l| {
                        phr(
                            self.soft(t, legs[l][0], legs[l][1]).0,
                            m.walls[k][l],
                            m.rho,
                            self.opts.margin,
                        )
                        .0
                    })
                    .sum()
            }
            Clearance::Barrier { reach } => {
                let (_, legs) = tick_legs(&self.kernel, x, u, self.relax_at(k));
                let mu = 1.0 / m.rho;
                let mut j = 0.0;
                for l in (0..NL).filter(|&l| self.leg_held(l, k, n)) {
                    for (d, _) in self
                        .walls
                        .near(legs[l][0], legs[l][1], self.opts.margin + reach)
                    {
                        let z = (d - self.opts.margin) / reach;
                        if z <= 0.0 {
                            return f64::INFINITY;
                        }
                        if z < 1.0 {
                            j += mu * (-z.ln() + z - 1.0);
                        }
                    }
                }
                j
            }
            Clearance::EachBox { reach } => {
                let (_, legs) = tick_legs(&self.kernel, x, u, self.relax_at(k));
                (0..NL)
                    .filter(|&l| self.leg_held(l, k, n))
                    .flat_map(|l| {
                        self.near_boxes(m, k, l, legs[l][0], legs[l][1], reach)
                            .into_iter()
                            .map(move |(d, b)| (l, d, b))
                    })
                    .map(|(l, d, b)| phr(d, m.box_multiplier(k, l, b), m.rho, self.opts.margin).0)
                    .sum()
            }
        }
    }

    /// Whether a leg of tick `k` of `n` is held.
    fn leg_held(&self, l: usize, k: usize, n: usize) -> bool {
        l < NP || (self.opts.server && k + 1 < n)
    }

    /// The clearance of each leg of tick `k` of `n` from `x` under `u`, and the nearest box.
    fn clearances(&self, k: usize, n: usize, x: &X, u: U) -> [(f64, Option<usize>); NL] {
        self.clearances_by(k, n, x, u).map(|(c, b, _)| (c, b))
    }

    /// [`Problem::clearances`], and for each leg the collision model (of [`Opts::joint`]) it reads worst under.
    fn clearances_by(&self, k: usize, n: usize, x: &X, u: U) -> Clr {
        let one = [self.relax_at(k)];
        let models = self.opts.joint.as_ref().map_or(&one[..], |j| &j[..]);
        let mut out = [(f64::INFINITY, None, 0u8); NL];
        for (mi, &s) in models.iter().enumerate() {
            let (_, legs) = tick_legs(&self.kernel, x, u, s);
            for l in (0..NL).filter(|&l| self.leg_held(l, k, n)) {
                let c = self.leg_clearance(legs[l][0], legs[l][1]);
                if c.0 < out[l].0 {
                    out[l] = (c.0, c.1, mi as u8);
                }
            }
        }
        out
    }

    /// Every tick's [`Problem::clearances_by`], taking a tick's from `old` (states, controls, clearances of an earlier
    /// pass) where the tick is the same, bit for bit, and its legs are held the same. why? a DDP iteration reads the
    /// plan the last line search accepted three times over (its cost, the next iteration's cost, the backward pass),
    /// and as of 2026-12-10 the walls were the largest part of a tick.
    fn clearances_all(&self, x: &[X], u: &[U], old: Option<(&[X], &[U], &[Clr])>) -> Vec<Clr> {
        let n = u.len();
        let same = |a: &[f64], b: &[f64]| a.iter().zip(b).all(|(p, q)| p.to_bits() == q.to_bits());
        (0..n)
            .map(|k| {
                if let Some((ox, ou, oc)) = old {
                    let on = ou.len();
                    let held_same = on == n || k + 1 < on.min(n);
                    if k < on && held_same && same(&x[k], &ox[k]) && same(&u[k], &ou[k]) {
                        return oc[k];
                    }
                }
                self.clearances_by(k, n, &x[k], u[k])
            })
            .collect()
    }

    /// [`Clearance::Min`]'s price of tick `k` from its clearances.
    fn wall_min(&self, m: &Multipliers, k: usize, c: &Clr) -> f64 {
        c.iter()
            .enumerate()
            .map(|(p, (c, _, _))| phr(*c, m.walls[k][p], m.rho, self.opts.margin).0)
            .sum()
    }

    /// The least clearance over every leg of the plan's moves.
    pub fn worst(&self, x: &[X], u: &[U]) -> f64 {
        (0..u.len())
            .flat_map(|k| self.clearances(k, u.len(), &x[k], u[k]))
            .map(|c| c.0)
            .fold(f64::INFINITY, f64::min)
    }

    /// Plane: how far past the plane, and the rate toward it.
    fn plane<D: DualNum<Primitive = f64> + Copy>(&self, x: &[D; 6]) -> Option<(D, D)> {
        let (n, at) = match &self.goal {
            Goal::Plane { normal, at, .. } | Goal::Gate { normal, at, .. } => (*normal, *at),
            Goal::Table { table, .. } => (table.gate.normal(), table.gate.at),
            Goal::Reach { .. } | Goal::Aim { .. } => return None,
        };
        let past = x[0] * n[0] + x[1] * n[1] + x[2] * n[2] - D::from(at);
        let rate = x[3] * n[0] + x[4] * n[1] + x[5] * n[2];
        Some((past, rate))
    }

    /// Whether a move from `prev` to `x` ends the flight: past the plane, and for a
    /// [`Goal::Gate`] from behind it. Never for [`Goal::Reach`].
    pub fn crossed(&self, prev: &X, x: &X) -> bool {
        let past = |x: &X| self.plane(x).map_or(0.0, |p| p.0);
        match &self.goal {
            Goal::Plane { .. } => past(x) > 0.0,
            Goal::Gate { .. } => past(x) > 0.0 && past(prev) <= 0.0,
            Goal::Table { table, .. } => {
                past(x) > 0.0 && past(prev) <= 0.0 && table.gate.in_window(x)
            }
            Goal::Reach { .. } | Goal::Aim { .. } => false,
        }
    }

    /// The goal's part of the cost at the horizon `n`.
    fn goal_cost<D: DualNum<Primitive = f64> + Copy>(
        &self,
        m: &Multipliers,
        x: &[D; 6],
        n: usize,
    ) -> D {
        match &self.goal {
            Goal::Plane { .. } | Goal::Gate { .. } => {
                let (past, rate) = self.plane(x).unwrap();
                let rate = if rate.re() > RATE_MIN {
                    rate
                } else {
                    D::from(RATE_MIN)
                };
                let mut c = D::from(n as f64) - past / rate;
                if let Goal::Gate { lo, hi, .. } = &self.goal {
                    for i in 0..3 {
                        for over in [x[i] - D::from(hi[i]), D::from(lo[i]) - x[i]] {
                            let over = over + D::from(self.opts.margin);
                            if over.re() > 0.0 {
                                c = c + over * over * D::from(0.5 * m.rho);
                            }
                        }
                    }
                }
                c
            }
            Goal::Table {
                table, time_weight, ..
            } => {
                let (past, rate) = self.plane(x).unwrap();
                let rate = if rate.re() > RATE_MIN {
                    rate
                } else {
                    D::from(RATE_MIN)
                };
                let tau = past / rate;
                (D::from(n as f64) - tau) * D::from(*time_weight)
                    + table.read(&table.gate.coords(x, tau))
            }
            Goal::Reach { target, scale } | Goal::Aim { target, scale } => {
                let aim = matches!(self.goal, Goal::Aim { .. });
                let rho = m.rho * self.opts.goal_weight;
                let mut c = D::from(0.0);
                for i in 0..6 {
                    let e = reach_err(x, target, scale, aim, i);
                    c = c + e * D::from(m.goal[i]) + e * e * D::from(0.5 * rho);
                }
                c
            }
        }
    }

    /// Plane: the secant time of `x`'s horizon. Reach: the largest scaled error.
    pub fn value(&self, x: &[X]) -> f64 {
        let n = x.len() - 1;
        match &self.goal {
            Goal::Plane { .. } | Goal::Gate { .. } => {
                let (past, rate) = self.plane(&x[n]).unwrap();
                n as f64 - past / rate.max(RATE_MIN)
            }
            Goal::Table {
                table, time_weight, ..
            } => {
                let (past, rate) = self.plane(&x[n]).unwrap();
                let tau = past / rate.max(RATE_MIN);
                (n as f64 - tau) * time_weight + table.read(&table.gate.coords(&x[n], tau))
            }
            Goal::Reach { target, scale } | Goal::Aim { target, scale } => {
                let aim = matches!(self.goal, Goal::Aim { .. });
                (0..6)
                    .map(|i| reach_err(&x[n], target, scale, aim, i).abs())
                    .fold(0.0, f64::max)
            }
        }
    }

    /// The augmented cost of a rollout.
    pub fn cost(&self, m: &Multipliers, x: &[X], u: &[U]) -> f64 {
        self.cost_with(m, x, u, None)
    }

    /// [`Problem::cost`], under [`Clearance::Min`] from the ticks' clearances if given.
    fn cost_with(&self, m: &Multipliers, x: &[X], u: &[U], clr: Option<&[Clr]>) -> f64 {
        let n = u.len();
        let mut j = self.goal_cost(m, &x[n], n);
        for k in 0..n {
            j += match (clr, &self.opts.clearance) {
                (Some(c), Clearance::Min) => self.wall_min(m, k, &c[k]),
                _ => self.wall_cost(m, k, n, &x[k], u[k]),
            };
            for d in self.rate_changes(k, x, u).into_iter().flatten() {
                j += self.opts.rate.price(d).0;
            }
            for d in self.rate_exit(k, x, u).into_iter().flatten() {
                j += self.opts.rate.price(d).0;
            }
        }
        j
    }

    /// The rotation before tick `k`, `[yaw, pitch]`, where [`Rate`] prices tick `k`.
    fn rate_prev(&self, k: usize, x: &[X], u: &[U]) -> Option<[f64; 2]> {
        if self.opts.rate.weight <= 0.0 {
            None
        } else if k == 0 {
            self.opts.rate.from
        } else {
            Some([yaw_rad(&x[k - 1], &u[k - 1]), u[k - 1][1]])
        }
    }

    /// Tick `k`'s change in yaw and pitch, where [`Rate`] prices it.
    fn rate_changes(&self, k: usize, x: &[X], u: &[U]) -> Option<[f64; 2]> {
        self.rate_prev(k, x, u).map(|p| {
            let dy = wrap(yaw_rad(&x[k], &u[k]) - p[0]);
            [dy * self.fade(p[1], u[k][1]).0, u[k][1] - p[1]]
        })
    }

    /// [`Rate::fade`]'s factor on a change of yaw between ticks pitched `a` and `b`, and its slope in each.
    fn fade(&self, a: f64, b: f64) -> (f64, f64) {
        if self.opts.rate.fade {
            let m = 0.5 * (a + b);
            (m.cos(), -0.5 * m.sin())
        } else {
            (1.0, 0.0)
        }
    }

    /// The change from the last tick's rotation into [`Rate::to`], where it's priced.
    fn rate_exit(&self, k: usize, x: &[X], u: &[U]) -> Option<[f64; 2]> {
        let to = self
            .opts
            .rate
            .to
            .filter(|_| self.opts.rate.weight > 0.0 && k + 1 == u.len())?;
        let dy = wrap(to[0] - yaw_rad(&x[k], &u[k]));
        Some([dy * self.fade(u[k][1], to[1]).0, to[1] - u[k][1]])
    }

    /// Tick `k`'s price in `z`: its gradient, and its Gauss-Newton Hessian if `hess`.
    fn rate_terms(
        &self,
        k: usize,
        x: &[X],
        u: &[U],
        qz: &mut [f64; NZ],
        mut qzz: Option<&mut [[f64; NZ]; NZ]>,
    ) {
        let hg = heading_grad(&x[k]);
        // a faded change `c d`: `c` times the change's gradient, and `d` times `c`'s slope in each pitch
        if let (Some([dy, dp]), Some(p)) = (self.rate_changes(k, x, u), self.rate_prev(k, x, u)) {
            let (c, s) = self.fade(p[1], u[k][1]);
            let raw = wrap(yaw_rad(&x[k], &u[k]) - p[0]);
            let dyaw = [
                (3, c * hg[0]),
                (5, c * hg[1]),
                (6, -c),
                (UZ, c),
                (7, raw * s),
                (UZ + 1, raw * s),
            ];
            let dpitch = [(7, -1.0), (UZ + 1, 1.0)];
            self.rate_term(dy, &dyaw, qz, qzz.as_deref_mut());
            self.rate_term(dp, &dpitch, qz, qzz.as_deref_mut());
        }
        if let Some([dy, dp]) = self.rate_exit(k, x, u) {
            let to = self.opts.rate.to.unwrap();
            let (c, s) = self.fade(u[k][1], to[1]);
            let raw = wrap(to[0] - yaw_rad(&x[k], &u[k]));
            let dyaw = [
                (3, -c * hg[0]),
                (5, -c * hg[1]),
                (UZ, -c),
                (UZ + 1, raw * s),
            ];
            let dpitch = [(UZ + 1, -1.0)];
            self.rate_term(dy, &dyaw, qz, qzz.as_deref_mut());
            self.rate_term(dp, &dpitch, qz, qzz);
        }
    }

    /// One change `d`'s price in `z`, `grad` its nonzero derivatives.
    fn rate_term(
        &self,
        d: f64,
        grad: &[(usize, f64)],
        qz: &mut [f64; NZ],
        qzz: Option<&mut [[f64; NZ]; NZ]>,
    ) {
        let (_, s, c) = self.opts.rate.price(d);
        for &(i, g) in grad {
            qz[i] += s * g;
        }
        if let Some(q) = qzz {
            for &(i, a) in grad {
                for &(j, b) in grad {
                    q[i][j] += c * a * b;
                }
            }
        }
    }

    /// The plan's whole [`Rate`] price.
    pub fn rate_price(&self, x: &[X], u: &[U]) -> f64 {
        (0..u.len())
            .flat_map(|k| {
                let enter = self.rate_changes(k, x, u).into_iter().flatten();
                enter.chain(self.rate_exit(k, x, u).into_iter().flatten())
            })
            .map(|d| self.opts.rate.price(d).0)
            .sum()
    }

    /// How far a plan's rotation travels, degrees: yaw, pitch, summed over its ticks, and
    /// the same sums of the changes under 15 degrees. why those? a snap and chatter can
    /// travel the same distance; the second pair reads the chatter without the snaps.
    pub fn travel(&self, x: &[X], u: &[U]) -> [f64; 4] {
        let mut t = [0.0; 4];
        for k in 1..u.len() {
            let dy = wrap(yaw_rad(&x[k], &u[k]) - yaw_rad(&x[k - 1], &u[k - 1])).abs() / D2R;
            let dp = (u[k][1] - u[k - 1][1]).abs() / D2R;
            t[0] += dy;
            t[1] += dp;
            if dy < 15.0 {
                t[2] += dy;
            }
            if dp < 15.0 {
                t[3] += dp;
            }
        }
        t
    }

    fn derivs(&self, m: &Multipliers, k: usize, x: &X, u: U, clr: Option<&Clr>) -> TickDerivs {
        let z: [Jet<8>; 8] = std::array::from_fn(|i| Jet::var(if i < 6 { x[i] } else { u[i - 6] }, i));
        let one = [self.relax_at(k)];
        let models = self.opts.joint.as_ref().map_or(&one[..], |j| &j[..]);
        // the tick as `tick_legs` flies it, each leg built when it's read. why not all nine up front? only a leg near
        // a wall needs its derivatives, and as of 2026-12-10 building and copying every tick's legs as `Jet`s was a
        // tenth of a seg run
        let pos = [z[0], z[1], z[2]];
        let (vo, vn) = ([z[3], z[4], z[5]], vel_next(&self.kernel, [z[3], z[4], z[5]], [z[6], z[7]]));
        let npos: [Jet<8>; 3] = std::array::from_fn(|i| pos[i] + vn[i]);
        let fz: [[f64; 8]; 6] = std::array::from_fn(|i| if i < 3 { npos[i].eps } else { vn[i - 3].eps });
        let leg = |mi: usize, l: usize| -> [[Jet<8>; 3]; 2] {
            let (p, v) = match l / NP {
                0 => (pos, vn),
                1 => (npos, vn),
                _ => (npos, vo),
            };
            server_legs(p, v, models[mi])[l % NP]
        };
        let n = m.walls.len();
        let held = (0..NL).filter(|&l| self.leg_held(l, k, n));
        let re = |p: &[Jet<8>; 3]| p.map(|d| d.re);
        let mut curv = Vec::new();
        let walls: Vec<(f64, [f64; 8])> = match self.opts.clearance {
            Clearance::Barrier { reach } => {
                let mu = 1.0 / m.rho;
                let mut out = Vec::new();
                for l in held {
                    let [from, to] = leg(0, l);
                    for (d, b) in self
                        .walls
                        .near(re(&from), re(&to), self.opts.margin + reach)
                    {
                        let z = ((d - self.opts.margin) / reach).max(1e-9);
                        if z < 1.0 {
                            out.push((
                                mu * (1.0 / z - 1.0) / reach,
                                grad(&leg_sdf(from, to, &self.walls.obstacle(b))),
                            ));
                            curv.push(Some(mu / (z * z * reach * reach)));
                        }
                    }
                }
                out
            }
            Clearance::Min => held
                .map(|l| {
                    // the model this leg reads worst under, as `clearances` picks it
                    let (c, nearest, mi) = match clr {
                        Some(cl) => (cl[l].0, cl[l].1, cl[l].2 as usize),
                        None => {
                            let (mut c, mut nearest, mut mi) = (f64::INFINITY, None, 0);
                            for j in 0..models.len() {
                                let [from, to] = leg(j, l);
                                let (d, b) = self.leg_clearance(re(&from), re(&to));
                                if d < c {
                                    (c, nearest, mi) = (d, b, j);
                                }
                            }
                            (c, nearest, mi)
                        }
                    };
                    let (_, a) = phr(c, m.walls[k][l], m.rho, self.opts.margin);
                    match nearest {
                        Some(b) if a > 0.0 || c < self.opts.margin + self.opts.anticipate => {
                            let [from, to] = leg(mi, l);
                            let b = &self.walls.obstacle(b);
                            let d = if self.off_axis() {
                                segment_sdf(from, to, b)
                            } else {
                                leg_sdf(from, to, b)
                            };
                            (a, grad(&d))
                        }
                        _ => (0.0, [0.0; 8]),
                    }
                })
                .collect(),
            Clearance::Soft(t) => held
                .map(|l| {
                    let [from, to] = leg(0, l);
                    let (c, near) = self.soft(t, re(&from), re(&to));
                    let (_, a) = phr(c, m.walls[k][l], m.rho, self.opts.margin);
                    if a <= 0.0 && c >= self.opts.margin + self.opts.anticipate {
                        return (0.0, [0.0; 8]);
                    }
                    // d soft / d d_i is the softmax weight of box i
                    let least = near.iter().map(|n| n.0).fold(f64::INFINITY, f64::min);
                    let w: Vec<f64> = near.iter().map(|n| (-(n.0 - least) / t).exp()).collect();
                    let sum: f64 = w.iter().sum();
                    let mut g = [0.0; 8];
                    for (wi, (_, b)) in w.iter().zip(&near) {
                        let gi = grad(&leg_sdf(from, to, &self.walls.obstacle(*b)));
                        for j in 0..8 {
                            g[j] += wi / sum * gi[j];
                        }
                    }
                    (a, g)
                })
                .collect(),
            Clearance::EachBox { reach } => held
                .flat_map(|l| {
                    let [from, to] = leg(0, l);
                    self.near_boxes(m, k, l, re(&from), re(&to), reach)
                        .into_iter()
                        .filter_map(move |(d, b)| {
                            let (_, a) = phr(d, m.box_multiplier(k, l, b), m.rho, self.opts.margin);
                            (a > 0.0 || d < self.opts.margin + self.opts.anticipate)
                                .then(|| (a, grad(&leg_sdf(from, to, &self.walls.obstacle(b)))))
                        })
                        .collect::<Vec<_>>()
                })
                .collect(),
        };
        curv.resize(walls.len(), None);
        TickDerivs { fz, walls, curv }
    }

    /// The augmented cost of `u` and its gradient, by the adjoint of the rollout (the
    /// first-order half of the backward pass). For checking the derivatives.
    pub fn gradient(&self, m: &Multipliers, u: &[U]) -> (f64, Vec<U>) {
        let x = self.rollout(u);
        let n = u.len();
        let (_, vx6, _) = hess(|d| self.goal_cost(m, d, n), &x[n]);
        let mut vx = [0.0; NS];
        vx[..6].copy_from_slice(&vx6);
        let mut g = vec![[0.0; 2]; n];
        for k in (0..n).rev() {
            let d = self.derivs(m, k, &x[k], u[k], None);
            let f = d.lifted(&x[k]);
            let mut qz = [0.0; NZ];
            for (i, q) in qz.iter_mut().enumerate() {
                *q = (0..NS).map(|r| f[r][i] * vx[r]).sum::<f64>();
            }
            for (a, gw) in &d.walls {
                for i in 0..8 {
                    qz[lift(i)] -= a * gw[i];
                }
            }
            self.rate_terms(k, &x, u, &mut qz, None);
            g[k] = [qz[UZ], qz[UZ + 1]];
            vx = std::array::from_fn(|i| qz[i]);
        }
        (self.cost(m, &x, u), g)
    }

    /// One backward pass with regularization `mu`: per tick the step and gain, and the
    /// expected reduction's linear and quadratic parts. None if some `Q_uu` isn't
    /// positive definite.
    // small dense matrices, indexed
    #[allow(clippy::type_complexity, clippy::needless_range_loop)]
    fn backward(
        &self,
        m: &Multipliers,
        x: &[X],
        u: &[U],
        mu: f64,
        clr: Option<&[Clr]>,
    ) -> Option<(Vec<U>, Vec<[[f64; NS]; 2]>, f64, f64)> {
        let n = u.len();
        let rho = m.rho;
        let (_, vx6, vxx6) = hess(|d| self.goal_cost(m, d, n), &x[n]);
        let mut vx = [0.0; NS];
        vx[..6].copy_from_slice(&vx6);
        let mut vxx = [[0.0; NS]; NS];
        for i in 0..6 {
            vxx[i][..6].copy_from_slice(&vxx6[i]);
        }
        let mut ks = vec![[0.0; 2]; n];
        let mut gains = vec![[[0.0; NS]; 2]; n];
        let (mut dv1, mut dv2) = (0.0, 0.0);
        for k in (0..n).rev() {
            let (lo, hi) = self.pitch_bounds(k);
            let (xk, uk) = (&x[k], u[k]);
            let d = self.derivs(m, k, xk, uk, clr.map(|c| &c[k]));
            let f = d.lifted(xk);
            // Q_z = f_z' V_x, Q_zz = f_z' V_xx f_z (z = (x, prev, u))
            let mut qz = [0.0; NZ];
            let mut qzz = [[0.0; NZ]; NZ];
            let mut vf = [[0.0; NZ]; NS]; // V_xx f_z
            for r in 0..NS {
                for j in 0..NZ {
                    vf[r][j] = (0..NS).map(|s| vxx[r][s] * f[s][j]).sum();
                }
            }
            for i in 0..NZ {
                qz[i] = (0..NS).map(|r| f[r][i] * vx[r]).sum();
                for j in 0..NZ {
                    qzz[i][j] = (0..NS).map(|r| f[r][i] * vf[r][j]).sum();
                }
            }
            // second-order dynamics: V_x weighs the new velocity through both the
            // position and the velocity, and the new velocity depends on (v, u) only.
            // The heading's own curvature, through the yaw's row, is left out: it blows up
            // as the horizontal speed goes to 0, and the rate price is Gauss-Newton anyway.
            let w = [vx[0] + vx[3], vx[1] + vx[4], vx[2] + vx[5]];
            let z5 = [xk[3], xk[4], xk[5], uk[0], uk[1]];
            let h2 = curv::vel_next_hess(&self.kernel, [xk[3], xk[4], xk[5]], uk, w).unwrap_or_else(|| {
                hess(
                    |z| {
                        let v = vel_next(&self.kernel, [z[0], z[1], z[2]], [z[3], z[4]]);
                        v[0] * w[0] + v[1] * w[1] + v[2] * w[2]
                    },
                    &z5,
                )
                .2
            });
            let at5 = [3, 4, 5, UZ, UZ + 1];
            for i in 0..5 {
                for j in 0..5 {
                    qzz[at5[i]][at5[j]] += h2[i][j];
                }
            }
            // walls, Gauss-Newton
            // an inactive leg in `anticipate`'s band comes with its gradient and a slope of 0: curvature only
            for ((a, g), c) in d.walls.iter().zip(&d.curv) {
                // a leg in the band, not yet priced: `anticipate_rho` caps its borrowed curvature
                let r = c.unwrap_or(if *a > 0.0 {
                    rho
                } else {
                    rho.min(self.opts.anticipate_rho)
                });
                for i in 0..8 {
                    qz[lift(i)] -= a * g[i];
                    for j in 0..8 {
                        qzz[lift(i)][lift(j)] += r * g[i] * g[j];
                    }
                }
            }
            self.rate_terms(k, x, u, &mut qz, Some(&mut qzz));
            let qu = [qz[UZ], qz[UZ + 1]];
            let quu = [
                [qzz[UZ][UZ], qzz[UZ][UZ + 1]],
                [qzz[UZ + 1][UZ], qzz[UZ + 1][UZ + 1]],
            ];
            let qux: [[f64; NS]; 2] =
                std::array::from_fn(|a| std::array::from_fn(|j| qzz[UZ + a][j]));
            // regularized, boxed solve for the step
            let r = [[quu[0][0] + mu, quu[0][1]], [quu[1][0], quu[1][1] + mu]];
            let det = r[0][0] * r[1][1] - r[0][1] * r[1][0];
            if !(r[0][0] > 0.0 && det > 0.0) {
                return None;
            }
            let inv = [
                [r[1][1] / det, -r[0][1] / det],
                [-r[1][0] / det, r[0][0] / det],
            ];
            let mut kk = [
                -(inv[0][0] * qu[0] + inv[0][1] * qu[1]),
                -(inv[1][0] * qu[0] + inv[1][1] * qu[1]),
            ];
            let mut gk = [[0.0; NS]; 2];
            let p_new = uk[1] + kk[1];
            if p_new > hi || p_new < lo {
                // pitch on its bound: no pitch feedback, lead solved given the pitch step
                kk[1] = p_new.clamp(lo, hi) - uk[1];
                kk[0] = -(qu[0] + r[0][1] * kk[1]) / r[0][0];
                for j in 0..NS {
                    gk[0][j] = -qux[0][j] / r[0][0];
                }
            } else {
                for i in 0..2 {
                    for j in 0..NS {
                        gk[i][j] = -(inv[i][0] * qux[0][j] + inv[i][1] * qux[1][j]);
                    }
                }
            }
            // the value at k
            let mut nvx: [f64; NS] = std::array::from_fn(|i| qz[i]);
            let mut nvxx: [[f64; NS]; NS] =
                std::array::from_fn(|i| std::array::from_fn(|j| qzz[i][j]));
            for i in 0..NS {
                for a in 0..2 {
                    nvx[i] += gk[a][i] * qu[a] + qux[a][i] * kk[a];
                    for b in 0..2 {
                        nvx[i] += gk[a][i] * quu[a][b] * kk[b];
                    }
                }
                for j in 0..NS {
                    for a in 0..2 {
                        nvxx[i][j] += gk[a][i] * qux[a][j] + qux[a][i] * gk[a][j];
                        for b in 0..2 {
                            nvxx[i][j] += gk[a][i] * quu[a][b] * gk[b][j];
                        }
                    }
                }
            }
            for i in 0..NS {
                for j in 0..i {
                    let s = 0.5 * (nvxx[i][j] + nvxx[j][i]);
                    nvxx[i][j] = s;
                    nvxx[j][i] = s;
                }
            }
            vx = nvx;
            vxx = nvxx;
            dv1 += kk[0] * qu[0] + kk[1] * qu[1];
            for a in 0..2 {
                for b in 0..2 {
                    dv2 += 0.5 * kk[a] * quu[a][b] * kk[b];
                }
            }
            ks[k] = kk;
            gains[k] = gk;
        }
        Some((ks, gains, dv1, dv2))
    }

    /// Fly `u + alpha k + K (x - x_ref)` from `x0`, pitch clamped.
    fn forward(
        &self,
        x: &[X],
        u: &[U],
        ks: &[U],
        gains: &[[[f64; NS]; 2]],
        alpha: f64,
    ) -> (Vec<X>, Vec<U>) {
        let mut nx = Vec::with_capacity(x.len());
        nx.push(self.x0);
        let mut nu = Vec::with_capacity(u.len());
        for k in 0..u.len() {
            let mut dx = [0.0; NS];
            for i in 0..6 {
                dx[i] = nx[k][i] - x[k][i];
            }
            if k > 0 && self.opts.rate.weight > 0.0 {
                dx[6] = wrap(yaw_rad(&nx[k - 1], &nu[k - 1]) - yaw_rad(&x[k - 1], &u[k - 1]));
                dx[7] = nu[k - 1][1] - u[k - 1][1];
            }
            let mut uk: U = std::array::from_fn(|a| {
                u[k][a] + alpha * ks[k][a] + (0..NS).map(|j| gains[k][a][j] * dx[j]).sum::<f64>()
            });
            self.clamp_pitch_at(k, &mut uk);
            nu.push(uk);
            let n = self.advance(k, &nx[k], uk);
            nx.push(n);
        }
        (nx, nu)
    }

    /// Plane, Gate: cut the horizon at the first tick past the plane, or grow it by holding
    /// the last control up to `cap`. Resizes the multipliers either way.
    pub fn refit(&self, m: &mut Multipliers, u: &mut Vec<U>) -> Vec<X> {
        let x = self.rollout(u);
        self.refit_rolled(m, u, x)
    }

    /// [`Problem::refit`], where `kx` are the states `ku` flies to: the rollout is `kx` as far as `u` is `ku`.
    fn refit_from(&self, m: &mut Multipliers, u: &mut Vec<U>, kx: &[X], ku: &[U]) -> Vec<X> {
        let same = |a: &[f64], b: &[f64]| a.iter().zip(b).all(|(p, q)| p.to_bits() == q.to_bits());
        let mut x = Vec::with_capacity(u.len() + 1);
        x.push(self.x0);
        let mut on = true;
        for (k, &uk) in u.iter().enumerate() {
            on = on && k < ku.len() && same(&uk, &ku[k]) && same(&x[k], &kx[k]);
            let n = if on { kx[k + 1] } else { self.advance(k, &x[k], uk) };
            x.push(n);
        }
        self.refit_rolled(m, u, x)
    }

    fn refit_rolled(&self, m: &mut Multipliers, u: &mut Vec<U>, mut x: Vec<X>) -> Vec<X> {
        if let Goal::Plane { cap, .. } | Goal::Gate { cap, .. } | Goal::Table { cap, .. } =
            self.goal
        {
            if let Some(k) = (1..x.len()).find(|&k| self.crossed(&x[k - 1], &x[k])) {
                u.truncate(k);
                x.truncate(k + 1);
            } else {
                while u.len() < cap {
                    let l = *u.last().unwrap();
                    u.push(l);
                    let n = self.advance(x.len() - 1, x.last().unwrap(), l);
                    let done = self.crossed(x.last().unwrap(), &n);
                    x.push(n);
                    if done {
                        break;
                    }
                }
            }
        }
        m.walls.resize(u.len(), [0.0; NL]);
        m.each_box.resize(u.len(), Vec::new());
        x
    }

    /// DDP iterations at one price until a step gains under `tol`: the plan and the
    /// iterations spent.
    pub fn solve_stage(&self, m: &mut Multipliers, u0: &[U], tol: f64) -> (Plan, usize) {
        let mut u = u0.to_vec();
        let mut mu = 1e-6;
        let mut it = 0;
        // under Clearance::Min, the plan the last iteration ended on (the line search's accepted trial, or the
        // iterate it kept): its states and clearances, which the next iteration reads again
        let carry = matches!(self.opts.clearance, Clearance::Min);
        let mut kept: Option<(Vec<X>, Vec<U>, Vec<Clr>)> = None;
        while it < self.opts.iters {
            it += 1;
            let x = match kept.as_ref() {
                Some((kx, ku, _)) => self.refit_from(m, &mut u, kx, ku),
                None => self.refit(m, &mut u),
            };
            let clr = carry.then(|| {
                self.clearances_all(&x, &u, kept.as_ref().map(|(a, b, c)| (&a[..], &b[..], &c[..])))
            });
            let j = self.cost_with(m, &x, &u, clr.as_deref());
            let Some((ks, gains, dv1, dv2)) = self.backward(m, &x, &u, mu, clr.as_deref()) else {
                mu = (mu * 10.0).max(1e-6);
                if mu > 1e10 {
                    break;
                }
                continue;
            };
            let mut accepted = None;
            let mut alpha = 1.0;
            let mut tried = Vec::new();
            for _ in 0..12 {
                let (nx, nu) = self.forward(&x, &u, &ks, &gains, alpha);
                let nclr = carry.then(|| self.clearances_all(&nx, &nu, None));
                let nj = self.cost_with(m, &nx, &nu, nclr.as_deref());
                let expected = -(alpha * dv1 + alpha * alpha * dv2);
                if trace() {
                    tried.push((alpha, j - nj, expected));
                }
                if nj < j && (expected <= 0.0 || (j - nj) > 1e-4 * expected) {
                    if let Some(c) = nclr {
                        kept = Some((nx, nu.clone(), c));
                    }
                    accepted = Some((nu, nj));
                    break;
                }
                alpha *= 0.5;
            }
            if trace() {
                let last = tried.last().copied().unwrap_or_default();
                eprintln!(
                    "ddp rho {:.0e} it {it} mu {mu:.0e} j {j:.6} tries {} alpha {:.2e} got {:.3e} expected {:.3e} (full step expected {:.3e})",
                    m.rho,
                    tried.len(),
                    last.0,
                    last.1,
                    last.2,
                    -(dv1 + dv2)
                );
            }
            match accepted {
                Some((nu, nj)) => {
                    u = nu;
                    mu = (mu * 0.3).max(1e-9);
                    if j - nj < tol {
                        break;
                    }
                }
                None => {
                    if trace() {
                        self.trace_blame(m, &x, &u, &ks, &gains);
                    }
                    if let Some(c) = clr {
                        kept = Some((x.clone(), u.clone(), c));
                    }
                    mu *= 10.0;
                    if mu > 1e10 {
                        break;
                    }
                }
            }
        }
        let x = self.refit(m, &mut u);
        (Plan { u, x }, it)
    }

    /// For a failed line search: which ticks' walls a small step made dearer than the model said, and whether the
    /// nearest box changed under them.
    #[allow(clippy::type_complexity)]
    fn trace_blame(&self, m: &Multipliers, x: &[X], u: &[U], ks: &[U], gains: &[[[f64; NS]; 2]]) {
        let alpha = 1.0 / 64.0;
        let (nx, nu) = self.forward(x, u, ks, gains, alpha);
        let n = u.len();
        // the model's own prediction of the step's states: the linearized dynamics fed the controls the pass flew, against
        // what the rollout did; and each tick's one-step residual, the dynamics' own nonlinearity there
        let mut dl = vec![[0.0f64; 6]; n + 1];
        let mut resid: Vec<(f64, usize)> = Vec::with_capacity(n);
        for k in 0..n {
            let fz = self.derivs(m, k, &x[k], u[k], None).fz;
            let dx: [f64; 6] = std::array::from_fn(|i| nx[k][i] - x[k][i]);
            let du = [nu[k][0] - u[k][0], nu[k][1] - u[k][1]];
            let lin = |d: &[f64; 6], r: usize| {
                (0..6).map(|i| fz[r][i] * d[i]).sum::<f64>() + fz[r][6] * du[0] + fz[r][7] * du[1]
            };
            dl[k + 1] = std::array::from_fn(|r| lin(&dl[k], r));
            let one: [f64; 6] = std::array::from_fn(|r| nx[k + 1][r] - x[k + 1][r] - lin(&dx, r));
            resid.push((
                (0..3).map(|i| one[i] * one[i]).sum::<f64>().sqrt()
                    + (3..6).map(|i| one[i] * one[i]).sum::<f64>().sqrt(),
                k,
            ));
        }
        let pos = |v: &[f64]| (0..3).map(|i| v[i] * v[i]).sum::<f64>().sqrt();
        let first_off = (1..=n).find(|&k| {
            let act: [f64; 6] = std::array::from_fn(|i| nx[k][i] - x[k][i]);
            let e: [f64; 6] = std::array::from_fn(|i| act[i] - dl[k][i]);
            pos(&e) > 1e-4 && pos(&e) > 0.5 * pos(&act)
        });
        resid.sort_by(|p, q| q.0.total_cmp(&p.0));
        let top: Vec<String> = resid
            .iter()
            .take(3)
            .map(|r| {
                format!(
                    "tick {} {:.1e} (pitch {:.2}°, dpitch {:.3}°)",
                    r.1,
                    r.0,
                    u[r.1][1] / D2R,
                    (nu[r.1][1] - u[r.1][1]) / D2R
                )
            })
            .collect();
        eprintln!(
            "  model: first tick off by half {first_off:?}; worst one-step residuals {}",
            top.join(", ")
        );
        let order = |x: &X, nx: &X| ((nx[0] - x[0]).abs() >= (nx[2] - x[2]).abs()) as u8;
        let mut rows: Vec<(f64, usize)> = (0..n)
            .map(|k| {
                (
                    self.wall_cost(m, k, n, &nx[k], nu[k]) - self.wall_cost(m, k, n, &x[k], u[k]),
                    k,
                )
            })
            .collect();
        rows.sort_by(|p, q| q.0.total_cmp(&p.0));
        let goal =
            self.goal_cost(m, &nx[nx.len().min(n + 1) - 1], nu.len()) - self.goal_cost(m, &x[n], n);
        eprintln!("  goal dcost {goal:.3e}");
        for &(d, k) in rows.iter().take(3) {
            let a = self.clearances(k, n, &x[k], u[k]);
            let b = self.clearances(k, n, &nx[k], nu[k]);
            let l = (0..NL)
                .min_by(|&i, &j| (b[i].0 - a[i].0).total_cmp(&(b[j].0 - a[j].0)))
                .unwrap();
            // how many axes the sweep is apart from the box on: 1 a face, 2 an edge, 3 a corner
            let gaps = a[l].1.map_or(0, |bx| {
                let bx = self.walls.obstacle(bx);
                let (_, legs) = tick_legs(&self.kernel, &x[k], u[k], self.relax_at(k));
                let [from, to] = legs[l];
                let (lo, hi) = ([-0.3, 0.0, -0.3], [0.3, 0.6, 0.3]);
                (0..3)
                    .filter(|&i| {
                        let (n, f) = (from[i].min(to[i]), from[i].max(to[i]));
                        (bx.min[i] - hi[i] - f).max(n + lo[i] - bx.max[i]) > 0.0
                    })
                    .count()
            });
            eprintln!(
                "  blame tick {k} dcost {d:.3e} slope before {:.2e} (multiplier {:.2e}, rho {:.0e}) predicted move {:.2e} axes {gaps} leg {l} clear {:.5} -> {:.5} box {:?} -> {:?} xfirst {} -> {} moved {:.2e} at {:.2?}",
                {
                    let lam = match (self.opts.clearance, a[l].1) {
                        (Clearance::EachBox { .. }, Some(bx)) => m.box_multiplier(k, l, bx),
                        _ => m.walls[k][l],
                    };
                    phr(a[l].0, lam, m.rho, self.opts.margin).1
                },
                match (self.opts.clearance, a[l].1) {
                    (Clearance::EachBox { .. }, Some(bx)) => m.box_multiplier(k, l, bx),
                    _ => m.walls[k][l],
                },
                m.rho,
                pos(&dl[k]),
                a[l].0,
                b[l].0,
                a[l].1
                    .map(|b| self.walls.obstacle(b))
                    .map(|b| (b.min, b.max)),
                b[l].1
                    .map(|b| self.walls.obstacle(b))
                    .map(|b| (b.min, b.max)),
                order(&x[k], &x[k + 1]),
                order(&nx[k], &nx[k + 1]),
                (0..3)
                    .map(|i| (nx[k][i] - x[k][i]).powi(2))
                    .sum::<f64>()
                    .sqrt(),
                &x[k][..3]
            );
        }
    }

    /// Update the multipliers after a stage.
    fn update(&self, m: &mut Multipliers, plan: &Plan) {
        let n = plan.u.len();
        for k in 0..n {
            match self.opts.clearance {
                Clearance::Min => {
                    for (p, (c, _)) in self
                        .clearances(k, n, &plan.x[k], plan.u[k])
                        .iter()
                        .enumerate()
                    {
                        let l = &mut m.walls[k][p];
                        *l = (*l + m.rho * (self.opts.margin - c)).max(0.0);
                    }
                }
                Clearance::Soft(t) => {
                    let (_, legs) =
                        tick_legs(&self.kernel, &plan.x[k], plan.u[k], self.relax_at(k));
                    for l in (0..NL).filter(|&l| self.leg_held(l, k, n)) {
                        let c = self.soft(t, legs[l][0], legs[l][1]).0;
                        let lam = &mut m.walls[k][l];
                        *lam = (*lam + m.rho * (self.opts.margin - c)).max(0.0);
                    }
                }
                Clearance::Barrier { .. } => {}
                Clearance::EachBox { reach } => {
                    let (_, legs) =
                        tick_legs(&self.kernel, &plan.x[k], plan.u[k], self.relax_at(k));
                    let mut next = Vec::new();
                    for l in (0..NL).filter(|&l| self.leg_held(l, k, n)) {
                        for (d, b) in self.near_boxes(m, k, l, legs[l][0], legs[l][1], reach) {
                            let lam = (m.box_multiplier(k, l, b) + m.rho * (self.opts.margin - d))
                                .max(0.0);
                            if lam > 0.0 {
                                next.push((l, b, lam));
                            }
                        }
                    }
                    m.each_box[k] = next;
                }
            }
        }
        if let Goal::Reach { target, scale } | Goal::Aim { target, scale } = &self.goal {
            let aim = matches!(self.goal, Goal::Aim { .. });
            let rho = m.rho * self.opts.goal_weight;
            for i in 0..6 {
                m.goal[i] += rho * reach_err(&plan.x[n], target, scale, aim, i);
            }
        }
    }

    /// Whether a plan is clear to the margin and meets the goal.
    pub fn feasible(&self, plan: &Plan) -> bool {
        let goal = match &self.goal {
            Goal::Plane { .. } => self.plane(plan.x.last().unwrap()).unwrap().0 > 0.0,
            Goal::Gate { lo, hi, .. } => {
                let n = plan.x.len() - 1;
                let e = &plan.x[n];
                n > 0
                    && self.crossed(&plan.x[n - 1], e)
                    && (0..3).all(|i| e[i] >= lo[i] && e[i] <= hi[i])
            }
            Goal::Table { .. } => {
                let n = plan.x.len() - 1;
                n > 0 && self.crossed(&plan.x[n - 1], &plan.x[n])
            }
            Goal::Reach { .. } | Goal::Aim { .. } => self.value(&plan.x) < self.opts.tol,
        };
        goal && self.worst(&plan.x, &plan.u) >= self.opts.margin - 1e-9
    }

    /// The whole augmented Lagrangian from `m`, controls `u0` as the first guess: the
    /// price grows by `grow` per stage until the plan is feasible and (Plane) its time
    /// stops moving.
    pub fn solve_from(&self, mut m: Multipliers, u0: &[U]) -> Solved {
        let mut u: Vec<U> = u0.to_vec();
        for (k, x) in u.iter_mut().enumerate() {
            self.clamp_pitch_at(k, x);
        }
        let mut stages = Vec::new();
        let mut last = f64::INFINITY;
        let mut plan = None;
        for _ in 0..self.opts.stages {
            let (p, it) = self.solve_stage(&mut m, &u, 1e-12);
            let value = self.value(&p.x);
            let worst = self.worst(&p.x, &p.u);
            stages.push(Stage {
                rho: m.rho,
                value,
                worst,
                iters: it,
            });
            let done = self.feasible(&p)
                && match self.goal {
                    Goal::Plane { .. } | Goal::Gate { .. } | Goal::Table { .. } => {
                        (value - last).abs() < 1e-9
                    }
                    Goal::Reach { .. } | Goal::Aim { .. } => true,
                };
            self.update(&mut m, &p);
            u = p.u.clone();
            plan = Some(p);
            if done {
                break;
            }
            last = value;
            m.rho *= self.opts.grow;
        }
        let plan = plan.expect("at least one stage");
        Solved {
            feasible: self.feasible(&plan),
            plan,
            mult: m,
            stages,
        }
    }

    /// [`Problem::solve_from`] with fresh multipliers at `c0`.
    pub fn solve(&self, u0: &[U]) -> Solved {
        self.solve_from(Multipliers::new(self.opts.c0, u0.len()), u0)
    }
}

/// [`Goal::Reach`]'s scaled error in coordinate `i`; with `aim`, a velocity coordinate's is the unit velocity's.
fn reach_err<D: DualNum<Primitive = f64> + Copy>(x: &[D; 6], target: &X, scale: &X, aim: bool, i: usize) -> D {
    if aim && i >= 3 {
        let s = (x[3] * x[3] + x[4] * x[4] + x[5] * x[5]).sqrt();
        let ts = (target[3] * target[3] + target[4] * target[4] + target[5] * target[5]).sqrt().max(1e-9);
        (x[i] / s - D::from(target[i] / ts)) * D::from(1.0 / scale[i])
    } else {
        (x[i] - D::from(target[i])) * D::from(1.0 / scale[i])
    }
}
