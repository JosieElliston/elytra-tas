use super::*;
use etas::course::Course;
use sim::{
    generic::{Generic, num_dual::DualSVec64},
    state::{FlightState, Input},
};
use world::BlockPos;
fn start() -> Bounds {
    Bounds {
        min: [Some(-7.7), Some(20.), Some(-7.7)],
        max: [Some(22.7), Some(31.), Some(3.)],
    }
}
fn support() -> Aabb {
    Aabb {
        min: [-7., 26., -7.],
        max: [22., 27., -2.],
    }
}
fn world() -> World {
    let mut w = World::air(
        BlockPos {
            x: -16,
            y: -64,
            z: -16,
        },
        BlockPos {
            x: 31,
            y: 63,
            z: 175,
        },
    );
    for x in -7..22 {
        for z in -7..-2 {
            w.set(BlockPos { x, y: 26, z }, "minecraft:stone");
        }
    }
    w
}
#[test]
fn landing_clips_vertical_derivatives_and_next_tick_sprint_jumps() {
    let x = [0., 27.03, -5., 0.2, -0.18, 0.08, 0., 0.];
    let u = [-1.2, 0.3];
    let z: [DualSVec64<10>; 10] = std::array::from_fn(|i| {
        DualSVec64::from_re(if i < 8 { x[i] } else { u[i - 8] }).derivative(i)
    });
    let (n, m, _) = physics::step(
        &std::array::from_fn(|i| z[i]),
        [z[8], z[9]],
        Mode {
            sprint: true,
            ..Mode::default()
        },
        true,
        &[support()],
        &start(),
    );
    assert!(m.ground);
    assert_eq!(n[1].re, 27.);
    assert_eq!(n[4].re, 0.);
    for i in 0..10 {
        assert_eq!(n[1].eps.0.as_ref().map_or(0., |v| v[i]), 0.);
        assert_eq!(n[4].eps.0.as_ref().map_or(0., |v| v[i]), 0.);
    }
    let landed = n.map(|v| v.re);
    let (jumped, jm, _) = physics::step(&landed, u, m, true, &[support()], &start());
    assert!(!jm.ground);
    assert_eq!(jm.delay, 10);
    assert!(jumped[1] > 27.);
    let (s, c) = u[0].sin_cos();
    let expected = Generic::default().step(
        &FlightState {
            pos: [landed[0], 27., landed[2]],
            vel: [landed[3] - 0.2 * s, 0.42_f32 as f64, landed[5] + 0.2 * c],
        },
        &Input {
            yaw: u[0] / D2R,
            pitch: u[1] / D2R,
        },
    );
    for i in 0..3 {
        assert!((jumped[i] - expected.pos[i]).abs() < 1e-12);
        assert!((jumped[i + 3] - expected.vel[i]).abs() < 1e-12);
    }
}
#[test]
fn jump_delay_and_sprint_release_follow_actual_ground_policy() {
    let x = [0., 27., -5., 0.2, 0., 0.1, 0., 0.];
    let u = [0.5, 0.2];
    let m = Mode {
        ground: true,
        sprint: true,
        delay: 3,
        timed: false,
    };
    let (n, m, _) = physics::step(&x, u, m, true, &[support()], &start());
    assert!(m.ground);
    assert_eq!(m.delay, 2);
    assert_eq!(n[1], 27.);
    let (n, m, _) = physics::step(&x, u, Mode { delay: 0, ..m }, false, &[support()], &start());
    let expected = Generic::default().velocity(
        [x[3], 0.42_f32 as f64, x[5]],
        &Generic::default().look(&Input {
            yaw: u[0] / D2R,
            pitch: u[1] / D2R,
        }),
    );
    assert!(!m.sprint);
    for i in 0..3 {
        assert!((n[i + 3] - expected[i]).abs() < 1e-12);
    }
}
#[test]
fn timer_faces_and_pitch_curvature_are_differentiated() {
    let b = start();
    let p: [f64; 3] = [0., 30.9, 2.8];
    let q = [0., 31.3, 3.4];
    assert!((exit(&b, p, q).unwrap() - 0.25).abs() < 1e-12); // ceiling before forward face
    let w = world();
    let f = Bounds {
        min: [None, None, Some(147.)],
        max: [None, None, None],
    };
    let pb = Problem {
        world: &w,
        start: &b,
        finish: &f,
        initial: [0.; 8],
        mode: Mode::default(),
        forward: vec![true],
        opts: Options::default(),
    };
    let x = [0., 25., 2.95, 0.1, -0.2, 0.4, 0.1, -0.2];
    let u = [0., 0.3];
    let (n, m, c, _) = pb.tick(2, &x, u, Mode::default(), &[], 0.);
    assert!(m.timed);
    let expected = 1. - (3. - x[2]) / (n[2] - x[2])
        + pb.opts.mu * ((u[1] - 2. * x[6] + x[7]) / D2R).powi(2) / 4.;
    assert!((c - expected).abs() < 1e-12);
}
#[test]
fn full_ddp_tick_gradient_and_hessian_match_finite_differences() {
    let w = world();
    let b = start();
    let f = Bounds {
        min: [None, None, Some(147.)],
        max: [None, None, None],
    };
    // Test both a landing and the following sprint jump, with curvature history.
    for ground in [false, true] {
        let x = [
            0.,
            if ground { 27. } else { 27.03 },
            -5.,
            0.2,
            if ground { 0. } else { -0.18 },
            0.08,
            0.1,
            -0.2,
        ];
        let u = [-1.2, 0.3];
        let mode = Mode {
            ground,
            sprint: true,
            ..Mode::default()
        };
        let pb = Problem {
            world: &w,
            start: &b,
            finish: &f,
            initial: x,
            mode,
            forward: vec![true],
            opts: Options::default(),
        };
        let p = Plan {
            states: vec![x; 3],
            controls: vec![u; 3],
            modes: vec![mode; 3],
            objective: 0.,
            cost: 0.,
            finished: false,
        };
        let vx = [0.2, -0.4, 0.7, 1.1, -0.3, 0.6, 0.02, 0.03];
        let (_, g, h) = pb.quadratic(2, &p, 0., &vx).unwrap();
        let bs = physics::boxes(&w, &x, u, mode, true).unwrap();
        let value = |z: [f64; 10]| {
            let (n, _, c, _) = pb.tick(
                2,
                &std::array::from_fn(|i| z[i]),
                [z[8], z[9]],
                mode,
                &bs,
                0.,
            );
            c + (0..8).map(|i| vx[i] * n[i]).sum::<f64>()
        };
        let z: [f64; 10] = std::array::from_fn(|i| if i < 8 { x[i] } else { u[i - 8] });
        let eps = 1e-4;
        let mid = value(z);
        for i in 0..10 {
            let mut a = z;
            let mut c = z;
            a[i] += eps;
            c[i] -= eps;
            let fd = (value(a) - value(c)) / (2. * eps);
            assert!(
                (g[i] - fd).abs() < 2e-6,
                "ground={ground} gradient {i}: {} != {fd}",
                g[i]
            );
            let fd2 = (value(a) - 2. * mid + value(c)) / (eps * eps);
            assert!(
                (h[i][i] - fd2).abs() < 2e-5,
                "ground={ground} Hessian {i}: {} != {fd2}",
                h[i][i]
            );
        }
        for i in 0..10 {
            for j in 0..i {
                let mut pp = z;
                let mut pm = z;
                let mut mp = z;
                let mut mm = z;
                pp[i] += eps;
                pp[j] += eps;
                pm[i] += eps;
                pm[j] -= eps;
                mp[i] -= eps;
                mp[j] += eps;
                mm[i] -= eps;
                mm[j] -= eps;
                let mixed = (value(pp) - value(pm) - value(mp) + value(mm)) / (4. * eps * eps);
                assert!(
                    (h[i][j] - mixed).abs() < 2e-5,
                    "ground={ground} mixed Hessian {i}/{j}: {} != {mixed}",
                    h[i][j]
                );
            }
        }
    }
}
#[test]
fn smooth_bounce_tick_can_change_during_a_rollout() {
    let b = start();
    let u = [0., 0.3];
    let mut x = [0., 27.03, -5., 0.2, -0.18, 0.08, 0., 0.];
    let (_, low, _) = physics::step(&x, u, Mode::default(), true, &[support()], &b);
    x[1] = 27.5;
    let (_, high, _) = physics::step(&x, u, Mode::default(), true, &[support()], &b);
    assert!(low.ground);
    assert!(!high.ground);
}
#[test]
fn whole_rollout_adjoint_matches_control_finite_differences() {
    let w = world();
    let b = start();
    let f = Bounds {
        min: [None, None, Some(5.)],
        max: [None, None, None],
    };
    let pb = Problem {
        world: &w,
        start: &b,
        finish: &f,
        initial: [0., 27.1, -5., 0.02, -0.15, 0.3, 0., 0.],
        mode: Mode {
            sprint: true,
            ..Mode::default()
        },
        forward: vec![true; 100],
        opts: Options {
            cap: 100,
            ..Options::default()
        },
    };
    let mut u = vec![[0.05, 0.15]; 100];
    let p = pb.rollout(&u, 0.).unwrap();
    assert!(p.finished);
    assert!(!schedule(&p).is_empty());
    u = p.controls.clone();
    let last = p.states[p.controls.len()];
    let d: [Dual2SVec64<8>; 8] =
        std::array::from_fn(|i| Dual2SVec64::from_re(last[i]).derivative(i));
    let mut vx = gradient(&pb.terminal(&d, 0.).0);
    let mut g = vec![[0.; 2]; u.len()];
    for k in (0..u.len()).rev() {
        let (_, q, _) = pb.quadratic(k, &p, 0., &vx).unwrap();
        g[k] = [q[8], q[9]];
        vx = std::array::from_fn(|i| q[i]);
    }
    for k in [0, 1, 2, u.len() / 2, u.len() - 1] {
        for axis in 0..2 {
            let eps = 1e-5;
            let mut a = u.clone();
            let mut c = u.clone();
            a[k][axis] += eps;
            c[k][axis] -= eps;
            let ap = pb.rollout(&a, 0.).unwrap();
            let cp = pb.rollout(&c, 0.).unwrap();
            assert_eq!(ap.controls.len(), p.controls.len());
            assert_eq!(cp.controls.len(), p.controls.len());
            let fd = (ap.cost - cp.cost) / (2. * eps);
            assert!(
                (g[k][axis] - fd).abs() < 2e-4,
                "control {k}/{axis}: {} != {fd}",
                g[k][axis]
            );
        }
    }
}
#[test]
fn real_course_start_platform_is_ordinary_jump_geometry() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let (c, w) = Course::load(dir).unwrap();
    let bs = w.collision_boxes(support()).unwrap();
    assert!(
        bs.iter()
            .any(|b| physics::floor(b, &c.region("start_area").unwrap().working))
    );
}

#[test]
fn ddp_improves_fractional_timed_cost_through_a_bounce() {
    let w = world();
    let b = start();
    let f = Bounds {
        min: [None, None, Some(5.)],
        max: [None, None, None],
    };
    let pb = Problem {
        world: &w,
        start: &b,
        finish: &f,
        initial: [0., 27.1, -5., 0.02, -0.15, 0.3, 0., 0.],
        mode: Mode {
            sprint: true,
            ..Mode::default()
        },
        forward: vec![true; 100],
        opts: Options {
            cap: 100,
            iterations: 12,
            stages: 2,
            ..Options::default()
        },
    };
    let seed = vec![[0.05, 0.15]; 100];
    let initial = pb.rollout(&seed, 1000.).unwrap();
    assert!(!schedule(&initial).is_empty());
    let mut best = initial.objective;
    let (_, stats) = pb
        .solve(&seed, |p| {
            if p.finished {
                best = best.min(p.objective);
            }
        })
        .unwrap();
    assert!(stats.accepted > 0);
    assert!(
        best < initial.objective - 1e-3,
        "{} -> {best}",
        initial.objective
    );
}

#[test]
fn wall_constraint_gradient_matches_finite_differences() {
    let w = world();
    let b = start();
    let f = Bounds {
        min: [None, None, Some(147.)],
        max: [None, None, None],
    };
    let pb = Problem {
        world: &w,
        start: &b,
        finish: &f,
        initial: [0.; 8],
        mode: Mode::default(),
        forward: vec![true],
        opts: Options::default(),
    };
    let x = [0., 28., -4., 0.02, 0.1, 0.08, 0.1, 0.2];
    let u = [-0.2, 0.1];
    let wall = Aabb {
        min: [0.31, 27., -6.],
        max: [1., 31., 0.],
    };
    let z: [f64; 10] = std::array::from_fn(|i| if i < 8 { x[i] } else { u[i - 8] });
    let d: [Dual2SVec64<10>; 10] =
        std::array::from_fn(|i| Dual2SVec64::from_re(z[i]).derivative(i));
    let cost = pb
        .tick(
            2,
            &std::array::from_fn(|i| d[i]),
            [d[8], d[9]],
            Mode::default(),
            &[wall],
            100.,
        )
        .2;
    let g = gradient(&cost);
    let value = |v: [f64; 10]| {
        pb.tick(
            2,
            &std::array::from_fn(|i| v[i]),
            [v[8], v[9]],
            Mode::default(),
            &[wall],
            100.,
        )
        .2
    };
    for i in 0..10 {
        let mut a = z;
        let mut c = z;
        a[i] += 1e-6;
        c[i] -= 1e-6;
        let fd = (value(a) - value(c)) / 2e-6;
        assert!(
            (g[i] - fd).abs() < 1e-5,
            "wall gradient {i}: {} != {fd}",
            g[i]
        );
    }
}

#[test]
fn elevated_start_surface_can_be_landed_on_and_jumped_from() {
    let x = [10.5, 28.6, -4.5, 0.1, -0.2, 0.05, 0., 0.];
    let u = [0.2, 0.3];
    let slab = Aabb {
        min: [10., 28., -5.],
        max: [11., 28.5, -4.],
    };
    let (n, m, _) = physics::step(&x, u, Mode::default(), true, &[slab], &start());
    assert_eq!(n[1], 28.5);
    assert!(m.ground);
    let (n, m, _) = physics::step(&n, u, m, true, &[slab], &start());
    assert!(n[1] > 28.5);
    assert!(!m.ground);
}
