//! The in-place ebounce: jump, open the elytra in the air, land, and jump again on the
//! landing tick while the client still glides. The server ended the glide on the
//! landing, so its glide-off arrives `g` ticks after the landing tick and the rest of
//! the jump is a plain one. How high does the bounce jump go, for which pitches?
//!
//! `cargo run --release -p port --example inplace_bounce [MODE]`: no mode optimizes
//! every pitch per glide-off delay `g` from a standstill (about 5 minutes); `video`
//! replays the 2026-12-06 clip (open 2 ticks before landing, `g` = 2); `deploy` holds one
//! pitch, by opening tick; `multi` chains bounces. With a run-up (W + sprint held):
//! `runup` optimizes per start state (about 7 minutes on all cores), `runup2` is flat
//! then one bounce pitch, by opening tick, and `multirun` chains sprint bounces.

use port::level::block_info;
use port::{BlockMap, BlockPos, Input, LocalPlayer, Pose, TickInput, Vec3, tick};
use world::Aabb;

const R: i32 = 64;

fn floor() -> BlockMap {
    let mut map = BlockMap::default();
    let stone = block_info(
        "minecraft:stone",
        &[Aabb {
            min: [0.0; 3],
            max: [1.0; 3],
        }],
    );
    for x in -R..R {
        for z in -R..(10 * R) {
            map.set(BlockPos { x, y: -1, z }, stone.clone());
        }
    }
    map
}

#[derive(Clone, Debug)]
struct Plan {
    /// the state before the first jump's tick: at rest, or after a run-up
    start: LocalPlayer,
    /// tick (0 = the first jump) whose jump press opens the elytra
    deploy: usize,
    /// pitch for each tick from `deploy` on, until the landing tick
    descent: Vec<f32>,
    /// pitch for each glide tick after the bounce jump (ticks L+1 ..)
    bounce: Vec<f32>,
    /// W held, sprint key held (the bounce jump then gets the sprint boost)
    forward: bool,
}

#[derive(Clone, Copy, Debug, Default)]
struct Out {
    apex: f64,
    landing_tick: usize,
    /// glide ticks in the air after the bounce
    air_glide: usize,
    /// horizontal speed at the bounce jump's tick start
    hs_land: f64,
    /// horizontal distance from the start at the apex
    dist: f64,
    /// ticks from the first jump to the apex
    apex_tick: usize,
    /// horizontal speed after the first unglided tick
    hs_exit: f64,
    ok: bool,
}

/// Plays the plan with the glide-off applied before tick `landing + g`.
fn run(map: &BlockMap, plan: &Plan, g: usize, trace: bool) -> Out {
    let mut p = plan.start.clone();
    let origin = p.position;
    let mut out = Out::default();
    let mut landing: Option<usize> = None;
    let mut glided = 0;
    let mut apex = f64::MIN;
    let mut bounced = false;
    for t in 0..200 {
        if let Some(l) = landing {
            if t == l + g && p.fall_flying {
                p.handle_glide_off(Pose::Standing);
            }
        }
        let jump = match t {
            0 => true,
            _ if t < plan.deploy => false,
            _ => true, // press at deploy, then hold: the bounce jump fires on landing
        };
        let pitch = match landing {
            None if t >= plan.deploy => *plan.descent.get(t - plan.deploy).unwrap_or(&0.0),
            Some(l) if t > l => *plan.bounce.get(t - l - 1).unwrap_or(&0.0),
            Some(_) => *plan.descent.last().unwrap_or(&0.0),
            None => 0.0,
        };
        let keys = Input {
            jump,
            forward: plan.forward,
            sprint: plan.forward,
            ..Input::EMPTY
        };
        if landing.is_some() && t == landing.unwrap() + 1 {
            out.hs_land = p.delta_movement.horizontal_distance();
        }
        if tick(
            &mut p,
            &TickInput {
                y_rot: 0.0,
                x_rot: pitch,
                keys,
            },
            map,
        )
        .is_err()
        {
            return out;
        }
        if trace {
            eprintln!(
                "t={t:3} pitch={pitch:7.2} ff={} og={} y={:.5} vy={:.5} hs={:.5}",
                p.fall_flying as u8,
                p.on_ground as u8,
                p.position.y,
                p.delta_movement.y,
                p.delta_movement.horizontal_distance()
            );
        }
        match landing {
            None => {
                if t >= plan.deploy && p.on_ground {
                    if !p.fall_flying {
                        return out; // never opened
                    }
                    landing = Some(t);
                    out.landing_tick = t;
                }
            }
            Some(l) => {
                if t == l + 1 {
                    bounced = !p.on_ground;
                    if !bounced {
                        return out;
                    }
                }
                if p.fall_flying && !p.on_ground {
                    glided += 1;
                }
                if t == l + g {
                    out.hs_exit = p.delta_movement.horizontal_distance();
                }
                if p.position.y > apex {
                    apex = p.position.y;
                    out.dist = ((p.position.x - origin.x).powi(2) + (p.position.z - origin.z).powi(2)).sqrt();
                    out.apex_tick = t;
                }
                if t > l + 1 && p.on_ground {
                    break;
                }
            }
        }
    }
    out.apex = apex;
    out.air_glide = glided;
    out.ok = bounced;
    out
}

fn score(map: &BlockMap, plan: &Plan, g: usize) -> f64 {
    let o = run(map, plan, g, false);
    if o.ok { o.apex } else { f64::MIN }
}

/// Coordinate descent over every pitch, from a few starts.
fn optimize(map: &BlockMap, deploy: usize, g: usize, forward: bool) -> (Plan, f64) {
    optimize_from(map, &rest(), deploy, g, forward)
}

fn optimize_from(map: &BlockMap, start: &LocalPlayer, deploy: usize, g: usize, forward: bool) -> (Plan, f64) {
    let nb = g.saturating_sub(1).max(1);
    let mut best: Option<(Plan, f64)> = None;
    for &(d0, b0) in &[(0.0f32, -30.0f32), (0.0, -60.0), (20.0, -45.0), (-10.0, -20.0), (0.0, 0.0)] {
        let mut plan = Plan { start: start.clone(),
            deploy,
            descent: vec![d0; 40],
            bounce: vec![b0; nb],
            forward,
        };
        let mut s = score(map, &plan, g);
        for &step in &[16.0f32, 8.0, 4.0, 2.0, 1.0, 0.5, 0.25, 0.1, 0.03] {
            loop {
                let mut improved = false;
                let nd = run(map, &plan, g, false).landing_tick.saturating_sub(deploy) + 1;
                for i in 0..(nd.min(40) + nb) {
                    for dir in [-1.0f32, 1.0] {
                        let mut q = plan.clone();
                        let v = if i < nd.min(40) { &mut q.descent[i] } else { &mut q.bounce[i - nd.min(40)] };
                        *v = (*v + dir * step).clamp(-90.0, 90.0);
                        let sq = score(map, &q, g);
                        if sq > s + 1e-12 {
                            plan = q;
                            s = sq;
                            improved = true;
                        }
                    }
                }
                if !improved {
                    break;
                }
            }
        }
        if best.as_ref().is_none_or(|b| s > b.1) {
            best = Some((plan, s));
        }
    }
    best.unwrap()
}

/// Best single pitch held from the deploy to the glide-off, over a grid.
fn single(map: &BlockMap, deploy: usize, g: usize, forward: bool) -> (f32, f64) {
    let mut best = (0.0, f64::MIN);
    let mut a = -90.0f32;
    while a <= 90.0 {
        let plan = Plan { start: rest(),
            deploy,
            descent: vec![a; 40],
            bounce: vec![a; g.max(2)],
            forward,
        };
        let s = score(map, &plan, g);
        if s > best.1 {
            best = (a, s);
        }
        a += 0.5;
    }
    best
}

/// Standing still on the floor. `LocalPlayer::new` leaves `on_ground` unconfirmed and the
/// first tick's move of 0 clears it, so one standing tick makes it a real ground state.
fn rest() -> LocalPlayer {
    let mut p = LocalPlayer::new(Vec3::new(0.5, 0.0, 0.5), 0.0, 0.0);
    tick(&mut p, &TickInput { y_rot: 0.0, x_rot: 0.0, keys: Input::EMPTY }, &floor_small()).unwrap();
    p
}

fn floor_small() -> BlockMap {
    let mut map = BlockMap::default();
    let stone = block_info("minecraft:stone", &[Aabb { min: [0.0; 3], max: [1.0; 3] }]);
    for x in -2..3 {
        for z in -2..3 {
            map.set(BlockPos { x, y: -1, z }, stone.clone());
        }
    }
    map
}

/// From rest: W + sprint for `walk` ticks on the ground, then `hops` sprint-jumps
/// with jump held; returns the state on the ground after the last hop's landing
/// (or after the walk), ready for the trick's first jump.
fn runup(map: &BlockMap, walk: usize, hops: usize) -> LocalPlayer {
    let mut p = rest();
    let k = |jump| TickInput { y_rot: 0.0, x_rot: 0.0, keys: Input { forward: true, sprint: true, jump, ..Input::EMPTY } };
    for _ in 0..walk {
        tick(&mut p, &k(false), map).unwrap();
    }
    let mut done = 0;
    while done < hops {
        let was = p.on_ground;
        tick(&mut p, &k(true), map).unwrap();
        if !was && p.on_ground {
            done += 1;
        }
    }
    p
}

fn runup_main(map: &BlockMap) {
    let starts: Vec<(String, LocalPlayer)> = [(0, 0), (1, 0), (3, 0), (10, 0), (30, 0), (10, 1), (10, 3), (10, 10)]
        .iter()
        .map(|&(w, h)| (format!("walk {w:2} hop {h:2}"), runup(map, w, h)))
        .collect();
    let gs = [2usize, 3, 4, 6];
    let results: Vec<_> = std::thread::scope(|sc| {
        let hs: Vec<_> = starts
            .iter()
            .flat_map(|(name, st)| gs.iter().map(move |&g| (name, st, g)))
            .map(|(name, st, g)| {
                sc.spawn(move || {
                    let mut best: Option<(Plan, f64)> = None;
                    for d in 2..13 {
                        let r = optimize_from(map, st, d, g, true);
                        if best.as_ref().is_none_or(|b| r.1 > b.1) {
                            best = Some(r);
                        }
                    }
                    let mut sb = (0.0f32, f64::MIN, 0usize);
                    for d in 2..13 {
                        let mut a = -60.0f32;
                        while a <= 10.0 {
                            let plan = Plan { start: st.clone(), deploy: d, descent: vec![a; 40], bounce: vec![a; 8], forward: true };
                            let s = score(map, &plan, g);
                            if s > sb.1 { sb = (a, s, d); }
                            a += 0.5;
                        }
                    }
                    (name.clone(), st.delta_movement.horizontal_distance(), g, best.unwrap(), sb)
                })
            })
            .collect();
        hs.into_iter().map(|h| h.join().unwrap()).collect()
    });
    println!("start             hs0    g  open  apex   land  hs_bnc  hs_exit  dist  ticks | 1 pitch  apex  open");
    for (name, hs0, g, (plan, s), sb) in results {
        let o = run(map, &plan, g, false);
        let nd = o.landing_tick + 1 - plan.deploy;
        let f = |v: &[f32]| v.iter().map(|a| format!("{a:.1}")).collect::<Vec<_>>().join(" ");
        println!(
            "{name}  {hs0:.3}  {g}  {:4}  {s:.3}  {:4}  {:.3}   {:.3}   {:5.2}  {:4} | {:6.1}  {:.3}  {}",
            plan.deploy, o.landing_tick, o.hs_land, o.hs_exit, o.dist, o.apex_tick, sb.0, sb.1, sb.2
        );
        println!("        descent [{}]  bounce [{}]", f(&plan.descent[..nd.min(40)]), f(&plan.bounce[..g - 1]));
    }
}

fn main() {
    let map = floor();
    let args: Vec<String> = std::env::args().collect();
    if args.get(1).map(String::as_str) == Some("runup2") {
        // after a sprint-jump run-up: flat (0) until landing, then one bounce pitch
        let st = runup(&map, 10, 3);
        println!("open  land  dist |  g=2 pitch apex | g=3 | g=4 | g=6");
        for d in 2..13 {
            let o = run(&map, &Plan { start: st.clone(), deploy: d, descent: vec![0.0; 40], bounce: vec![-40.0; 8], forward: true }, 4, false);
            print!("{d:4}  {:4}  {:4.1} |", o.landing_tick, o.dist);
            for g in [2usize, 3, 4, 6] {
                let mut best = (0.0f32, f64::MIN);
                let mut a = -89.5f32;
                while a <= 0.0 {
                    let s = score(&map, &Plan { start: st.clone(), deploy: d, descent: vec![0.0; 40], bounce: vec![a; 8], forward: true }, g);
                    if s > best.1 { best = (a, s); }
                    a += 0.5;
                }
                print!(" {:6.1} {:.3} |", best.0, best.1);
            }
            println!();
        }
        for a in [-30.0f32, -35.0, -40.0, -45.0, -50.0] {
            print!("bounce pitch {a:5.1}, open 2:");
            for g in [2usize, 3, 4, 6] {
                print!(" g={g} {:.3}", score(&map, &Plan { start: st.clone(), deploy: 2, descent: vec![0.0; 40], bounce: vec![a; 8], forward: true }, g));
            }
            println!();
        }
        return;
    }
    if args.get(1).map(String::as_str) == Some("multirun") {
        multi_from(&map, &runup(&map, 10, 3), true, &[2, 3, 4, 6], 5);
        return;
    }
    if args.get(1).map(String::as_str) == Some("runup") {
        runup_main(&map);
        return;
    }
    if args.get(1).map(String::as_str) == Some("deploy") {
        // one pitch held from opening to glide-off, by opening tick
        println!("open  land |  g=2 pitch apex | g=3 | g=4 | g=5 | g=6");
        for d in 2..13 {
            let land = run(&map, &Plan { start: rest(), deploy: d, descent: vec![-10.0; 40], bounce: vec![-10.0; 8], forward: false }, 3, false).landing_tick;
            print!("{d:4}  {land:4} |");
            for g in 2..=6 {
                let mut best = (0.0f32, f64::MIN);
                let mut a = -40.0f32;
                while a <= 10.0 {
                    let s = score(&map, &Plan { start: rest(), deploy: d, descent: vec![a; 40], bounce: vec![a; 8], forward: false }, g);
                    if s > best.1 { best = (a, s); }
                    a += 0.25;
                }
                print!(" {:6.2} {:.3} |", best.0, best.1);
            }
            println!();
        }
        // a few fixed pitches for a human, opening at tick 2
        for a in [-5.0f32, -8.0, -10.0, -12.0, -15.0, -20.0] {
            print!("pitch {a:5.1}, open 2:");
            for g in 2..=6 {
                print!(" g={g} {:.3}", score(&map, &Plan { start: rest(), deploy: 2, descent: vec![a; 40], bounce: vec![a; 8], forward: false }, g));
            }
            println!();
        }
        return;
    }
    if args.get(1).map(String::as_str) == Some("multi") {
        multi_main(&map);
        return;
    }
    if args.get(1).map(String::as_str) == Some("video") {
        // the first video: deploy 2 ticks before landing, 1 glide tick after the bounce
        for d in 9..12 {
            let plan = Plan { start: rest(), deploy: d, descent: vec![0.0; 40], bounce: vec![0.0; 4], forward: false };
            let o = run(&map, &plan, 2, true);
            eprintln!("deploy {d}: {o:?}\n");
        }
        return;
    }
    for forward in [false, true] {
        println!("== {} ==", if forward { "W + sprint held" } else { "no keys but jump" });
        println!(" g  deploy  apex(opt)  land  airglide  hs_land  dist | single pitch  apex  (deploy)");
        for g in 1..=8 {
            let mut best: Option<(Plan, f64)> = None;
            for d in 2..13 {
                let r = optimize(&map, d, g, forward);
                if best.as_ref().is_none_or(|b| r.1 > b.1) {
                    best = Some(r);
                }
            }
            let (plan, s) = best.unwrap();
            let o = run(&map, &plan, g, false);
            let mut sb = (0.0, f64::MIN, 0);
            for d in 2..13 {
                let (a, v) = single(&map, d, g, forward);
                if v > sb.1 {
                    sb = (a, v, d);
                }
            }
            let nd = o.landing_tick + 1 - plan.deploy;
            println!(
                "{g:2}  {:5}  {s:9.5}  {:4}  {:8}  {:7.4}  {:4.2} | {:6.1}  {:9.5}  ({})",
                plan.deploy, o.landing_tick, o.air_glide, o.hs_land, o.dist, sb.0, sb.1, sb.2
            );
            let f = |v: &[f32]| v.iter().map(|a| format!("{a:.1}")).collect::<Vec<_>>().join(" ");
            println!("      descent [{}]  bounce [{}]", f(&plan.descent[..nd]), f(&plan.bounce[..g.saturating_sub(1)]));
        }
    }
}

/// Several bounces: after each glide-off, press jump again to reopen, glide down at
/// `descent[k]`, bounce. Returns the last bounce's apex (above the floor), the
/// horizontal speed at each bounce, and the ticks from the first jump to the last apex.
fn run_multi(map: &BlockMap, descent: &[f32], bounces: &[Vec<f32>], g: usize) -> (f64, Vec<f64>, usize, f64) {
    run_multi_from(map, &rest(), false, descent, bounces, g)
}

fn run_multi_from(map: &BlockMap, start: &LocalPlayer, forward: bool, descent: &[f32], bounces: &[Vec<f32>], g: usize) -> (f64, Vec<f64>, usize, f64) {
    let n = bounces.len();
    let mut p = start.clone();
    let z0 = p.position.z;
    let mut cycle = 0;
    let mut landing: Option<usize> = None;
    let mut deploy_at = 2usize;
    let mut hs = vec![];
    let mut apex = f64::MIN;
    let mut apex_t = 0;
    let mut dist = 0.0;
    for t in 0..400 {
        if let Some(l) = landing {
            if t == l + g && p.fall_flying {
                p.handle_glide_off(Pose::Standing);
            }
        }
        let jump = if t == 0 { true } else if t + 1 == deploy_at || (cycle == 0 && t < deploy_at) { false } else { true };
        let pitch = match landing {
            Some(l) if t > l => *bounces[cycle].get(t - l - 1).unwrap_or(&0.0),
            _ => descent[cycle],
        };
        if let Some(l) = landing { if t == l + 1 { hs.push(p.delta_movement.horizontal_distance()); } }
        if tick(&mut p, &TickInput { y_rot: 0.0, x_rot: pitch, keys: Input { jump, forward, sprint: forward, ..Input::EMPTY } }, map).is_err() {
            return (f64::MIN, hs, 0, 0.0);
        }
        match landing {
            None => {
                if t >= deploy_at && p.on_ground {
                    if !p.fall_flying { return (f64::MIN, hs, 0, 0.0); }
                    landing = Some(t);
                }
            }
            Some(l) => {
                if t == l + 1 && p.on_ground { return (f64::MIN, hs, 0, 0.0); }
                if cycle == n - 1 {
                    if p.position.y > apex { apex = p.position.y; apex_t = t; dist = (p.position.z - z0).abs(); }
                    if t > l + 1 && p.on_ground { break; }
                } else if t >= l + g.max(2) && !p.fall_flying {
                    // release next tick, reopen the tick after
                    deploy_at = t + 2;
                    landing = None;
                    cycle += 1;
                }
            }
        }
    }
    (apex, hs, apex_t, dist)
}

fn multi_main(map: &BlockMap) {
    multi_from(map, &rest(), false, &[2, 3, 4, 5, 6], 4);
}

fn multi_from(map: &BlockMap, start: &LocalPlayer, forward: bool, gs: &[usize], nmax: usize) {
    let jobs: Vec<(usize, usize)> = gs.iter().flat_map(|&g| (1..=nmax).map(move |n| (g, n))).collect();
    let lines: Vec<String> = std::thread::scope(|sc| {
        let hs: Vec<_> = jobs.iter().map(|&(g, n)| sc.spawn(move || multi_one(map, start, forward, g, n))).collect();
        hs.into_iter().map(|h| h.join().unwrap()).collect()
    });
    println!(" g  bounces  apex     ticks  dist  hs at each bounce / final bounce pitches");
    for l in lines {
        println!("{l}");
    }
}

fn multi_one(map: &BlockMap, start: &LocalPlayer, forward: bool, g: usize, n: usize) -> String {
    let sc = |d: &[f32], b: &[Vec<f32>]| run_multi_from(map, start, forward, d, b, g).0;
    let mut best: Option<(Vec<f32>, Vec<Vec<f32>>, f64)> = None;
    for &b0 in &[-10.0f32, -30.0, -45.0] {
        let mut descent = vec![0.0f32; n];
        let mut bounces = vec![vec![b0; g - 1]; n];
        let mut s = sc(&descent, &bounces);
        for &step in &[16.0f32, 8.0, 4.0, 2.0, 1.0, 0.5, 0.25, 0.1] {
            loop {
                let mut imp = false;
                for k in 0..n {
                    for i in 0..=(g - 1) {
                        for dir in [-1.0f32, 1.0] {
                            let (mut d2, mut b2) = (descent.clone(), bounces.clone());
                            let v = if i == g - 1 { &mut d2[k] } else { &mut b2[k][i] };
                            *v = (*v + dir * step).clamp(-90.0, 90.0);
                            let s2 = sc(&d2, &b2);
                            if s2 > s + 1e-12 { descent = d2; bounces = b2; s = s2; imp = true; }
                        }
                    }
                }
                if !imp { break; }
            }
        }
        if best.as_ref().is_none_or(|b| s > b.2) {
            best = Some((descent, bounces, s));
        }
    }
    let (descent, bounces, _) = best.unwrap();
    let (a, hs, t, dist) = run_multi_from(map, start, forward, &descent, &bounces, g);
    let f = |v: &[f32]| v.iter().map(|a| format!("{a:.1}")).collect::<Vec<_>>().join(" ");
    let h = hs.iter().map(|a| format!("{a:.3}")).collect::<Vec<_>>().join(" ");
    format!("{g:2}  {n:7}  {a:.4}  {t:5}  {dist:5.1}  [{h}] / [{}] descent [{}]", f(&bounces[n - 1]), f(&descent))
}

#[allow(dead_code)]
fn multi_main_old(map: &BlockMap) {
    println!(" g  bounces  apex     ticks  dist  hs at each bounce / final bounce pitches");
    for g in [2usize, 3, 4, 5, 6] {
        for n in 1..=4 {
            let mut descent = vec![0.0f32; n];
            let mut bounces = vec![vec![0.0f32; g - 1]; n];
            for b in bounces.iter_mut() { for v in b.iter_mut() { *v = -10.0; } }
            let sc = |d: &[f32], b: &[Vec<f32>]| run_multi(map, d, b, g).0;
            let mut s = sc(&descent, &bounces);
            for &step in &[16.0f32, 8.0, 4.0, 2.0, 1.0, 0.5, 0.25, 0.1] {
                loop {
                    let mut imp = false;
                    for k in 0..n {
                        for i in 0..=(g - 1) {
                            for dir in [-1.0f32, 1.0] {
                                let (mut d2, mut b2) = (descent.clone(), bounces.clone());
                                let v = if i == g - 1 { &mut d2[k] } else { &mut b2[k][i] };
                                *v = (*v + dir * step).clamp(-90.0, 90.0);
                                let s2 = sc(&d2, &b2);
                                if s2 > s + 1e-12 { descent = d2; bounces = b2; s = s2; imp = true; }
                            }
                        }
                    }
                    if !imp { break; }
                }
            }
            let (a, hs, t, dist) = run_multi(map, &descent, &bounces, g);
            let f = |v: &[f32]| v.iter().map(|a| format!("{a:.1}")).collect::<Vec<_>>().join(" ");
            let h = hs.iter().map(|a| format!("{a:.3}")).collect::<Vec<_>>().join(" ");
            println!("{g:2}  {n:7}  {a:.4}  {t:5}  {dist:4.1}  [{h}] / [{}] descent [{}]", f(&bounces[n - 1]), f(&descent));
        }
    }
}
