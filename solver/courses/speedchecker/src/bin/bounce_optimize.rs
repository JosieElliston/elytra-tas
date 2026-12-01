//! Smooth DDP through recorded starts' clean perfect-bounce suffixes.
//! cargo run --release -p speedchecker --bin bounce_optimize -- 35 60 61
//! ETAS_BOUNCE_{ITERS,STAGES,PASSES,OUTPUT}; ETAS_SUFFIX_MU (default 1e-4).
//! Existing collections remain untouched. Ranking uses fractional timed duration
//! plus pitch curvature, with every accepted output independently verified.
use etas::{
    course::{Course, Observed, Region},
    solve::bounces::state_at,
    state::{FullState, keys_to_string},
    trajectory::{InputRow, Row, Trajectory},
    verify::{GLIDE_OFF_NATURAL, Plan as VerifyPlan, verify},
};
use serde::{Deserialize, Serialize};
use speedchecker::bounce_ddp::{D2R, Mode, Options, Plan, Problem};
use std::{path::Path, time::Instant};
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
struct Score {
    ticks: usize,
    secant_ticks: f64,
    timer: usize,
    finish: usize,
    pitch_curvature: f64,
    objective: f64,
}
fn observed(s: &FullState) -> Observed {
    Observed {
        pos: s.position,
        on_ground: s.on_ground,
        fall_flying: s.fall_flying,
    }
}
fn score(t: &Trajectory, c: &Course, clean: usize, mu: f64) -> Option<Score> {
    let obs: Vec<_> = (0..=t.rows.len())
        .map(|k| observed(state_at(t, k)))
        .collect();
    let first = |rule: &etas::course::Rule, from: usize, region: &Region, enter: bool| {
        let tick = (from..obs.len()).find(|&k| c.fires(rule, &obs[k - 1], &obs[k]))?;
        let at = (from..tick)
            .find(|&k| c.eval(&rule.when, &obs[k]))
            .unwrap_or(tick);
        let fraction = region
            .crossing(obs[at - 1].pos, obs[at].pos, enter)
            .unwrap_or(1.);
        Some((tick, (at - 1) as f64 + fraction))
    };
    let start = c.region("start_area").ok()?;
    let reset = t
        .arrivals
        .iter()
        .filter(
            |a| matches!(a.event,etas::server::ServerEvent::Teleport{pos} if start.contains(pos)),
        )
        .map(|a| a.tick)
        .max()
        .unwrap_or(0);
    let (a, sa) = first(&c.rules.timer_start, reset + 1, start, false)?;
    let (b, sb) = first(&c.rules.finish, a + 1, c.region("finish").ok()?, true)?;
    let pitch: Vec<_> = t.rows[clean..b].iter().map(|r| r.input.pitch).collect();
    let curvature = pitch
        .windows(3)
        .map(|p| (p[2] - 2. * p[1] + p[0]).powi(2) / 4.)
        .sum::<f64>();
    Some(Score {
        ticks: b - a,
        secant_ticks: sb - sa,
        timer: a,
        finish: b,
        pitch_curvature: curvature,
        objective: sb - sa + mu * curvature,
    })
}
fn valid(t: &Trajectory, c: &Course, w: &world::World, clean: usize) -> bool {
    let r = verify(c, w, VerifyPlan::Trajectory(t));
    r.ok()
        && r.finish_tick().is_some()
        && !r
            .contacts
            .iter()
            .any(|k| k.tick > clean && k.before_finish && k.damage > 0.)
        && r.bounces
            .iter()
            .filter(|b| b.landing >= clean && b.landing < r.finish_tick().unwrap())
            .all(|b| {
                b.jump == Some(b.landing + 1)
                    && GLIDE_OFF_NATURAL
                        .iter()
                        .all(|d| b.rescuable.contains(&(b.landing + d)))
            })
}
fn refly(
    base: &Trajectory,
    clean: usize,
    p: &Plan,
    c: &Course,
    w: &world::World,
) -> Option<Trajectory> {
    let mut player = state_at(base, clean).to_player().ok()?;
    let mut t = base.clone();
    t.rows.truncate(clean);
    let forward: Vec<_> = base.rows[clean..].iter().map(|r| r.input.clone()).collect();
    let mut previous = observed(&FullState::from(&player));
    // Continue past the geometric finish to the block-changing finish trigger.
    for k in 0..p.controls.len() + 16 {
        let u = *p.controls.get(k).unwrap_or(p.controls.last()?);
        let original = forward.get(k).or(forward.last())?;
        let mut ti = original.tick_input().ok()?;
        let yaw = u[0] / D2R;
        // Preserve the input's float yaw branch; table trig reads those bits.
        let near = original.yaw;
        ti.y_rot = (yaw + 360. * ((near - yaw) / 360.).round()) as f32;
        ti.x_rot = (u[1] / D2R) as f32;
        ti.keys.jump = player.on_ground && player.fall_flying;
        if !player.sprinting {
            ti.keys.sprint = false;
        }
        port::tick(&mut player, &ti, w).ok()?;
        if !player.fall_flying {
            return None;
        }
        let state = FullState::from(&player);
        let current = observed(&state);
        let finish = c.fires(&c.rules.finish, &previous, &current);
        if player.on_ground
            && !c.ground_allowed(state.position)
            && !c.region("finish").ok()?.contains(state.position)
            && !finish
        {
            return None;
        }
        previous = current;
        t.rows.push(Row {
            t: t.rows.len() + 1,
            input: InputRow {
                yaw: ti.y_rot as f64,
                pitch: ti.x_rot as f64,
                keys: keys_to_string(ti.keys),
            },
            state,
        });
        if finish {
            t.header.objective = "min_fractional_time_plus_pitch_curvature_bounce_ddp".into();
            return Some(t);
        }
    }
    None
}
fn env_usize(name: &str, default: usize) -> usize {
    std::env::var(name)
        .ok()
        .map(|v| v.parse().expect(name))
        .unwrap_or(default)
}
fn one(
    i: usize,
    dir: &Path,
    c: &Course,
    w: &world::World,
    out: &Path,
    mu: f64,
) -> Result<(), String> {
    let start = Instant::now();
    let metadata: serde_json::Value = serde_json::from_str(
        &std::fs::read_to_string(dir.join(format!("runs/suffix_regularized/{i:03}.json")))
            .map_err(|e| e.to_string())?,
    )
    .unwrap();
    let clean = metadata["clean_boundary"].as_u64().unwrap() as usize;
    let source = Trajectory::read(&dir.join(format!("runs/suffix_regularized/{i:03}.traj.jsonl")))?;
    if source.arrivals.iter().any(|a| a.tick > clean) {
        return Err("server event in mutable suffix".into());
    }
    if !valid(&source, c, w, clean) {
        return Err("invalid regularized seed".into());
    }
    let before = score(&source, c, clean, mu).ok_or("seed has no timed finish")?;
    let mut best = source.clone();
    let mut bs = before;
    let path = out.join(format!("{i:03}.traj.jsonl"));
    if path.exists() {
        let old = Trajectory::read(&path)?;
        if old.initial == source.initial
            && old.arrivals == source.arrivals
            && old.rows.len() >= clean
            && old.rows[..clean] == source.rows[..clean]
            && let Some(s) = score(&old, c, clean, mu)
            && s.objective < bs.objective
            && valid(&old, c, w, clean)
        {
            best = old;
            bs = s;
        }
    }
    let mut passes = Vec::new();
    let mut verified_gains = 0;
    for pass in 0..env_usize("ETAS_BOUNCE_PASSES", 2) {
        let base = best.clone();
        let s = state_at(&base, clean);
        let initial = [
            s.position[0],
            s.position[1],
            s.position[2],
            s.delta_movement[0],
            s.delta_movement[1],
            s.delta_movement[2],
            0.,
            0.,
        ];
        let u: Vec<_> = base.rows[clean..bs.finish]
            .iter()
            .map(|r| [r.input.yaw * D2R, r.input.pitch * D2R])
            .collect();
        let problem = Problem {
            world: w,
            start: &c.region("start_area")?.working,
            finish: &c.region("finish")?.working,
            initial,
            mode: Mode {
                ground: s.on_ground,
                sprint: s.sprinting,
                delay: s.no_jump_delay,
                timed: bs.timer <= clean || !c.region("start_area")?.contains(s.position),
            },
            forward: base.rows[clean..]
                .iter()
                .map(|r| r.input.keys.contains('W'))
                .collect(),
            opts: Options {
                iterations: env_usize("ETAS_BOUNCE_ITERS", 40),
                stages: env_usize("ETAS_BOUNCE_STAGES", 4),
                mu,
                cap: u.len() + 64,
                ..Options::default()
            },
        };
        let old = bs;
        let mut candidates = 0;
        let mut playable = 0;
        let result = problem.solve(&u, |p| {
            candidates += 1;
            if !p.finished {
                return;
            }
            let Some(t) = refly(&base, clean, p, c, w) else {
                return;
            };
            let Some(s) = score(&t, c, clean, mu) else {
                return;
            };
            if s.objective < bs.objective - 1e-7 && valid(&t, c, w, clean) {
                playable += 1;
                verified_gains += 1;
                best = t;
                bs = s;
                println!(
                    "{i:03} pass{pass}: {:.6} -> {:.6} ticks, curvature {:.3}, objective {:.6}",
                    old.secant_ticks, bs.secant_ticks, bs.pitch_curvature, bs.objective
                );
            }
        });
        let Some((p, stats)) = result else {
            return Err("smooth rollout failed".into());
        };
        passes.push(serde_json::json!({"pass":pass,"before":old,"after":bs,"ddp_iterations":stats.iterations,
            "smooth_accepted":stats.accepted,"landing_schedule_changes":stats.landing_schedule_changes,
            "candidates":candidates,"verified_gains":playable,"smooth_objective":p.objective,"smooth_penalized_cost":p.cost}));
        best.write(&path)?;
        if playable == 0 {
            break;
        }
    }
    if !valid(&best, c, w, clean)
        || best.initial != source.initial
        || best.arrivals != source.arrivals
        || best.rows[..clean] != source.rows[..clean]
    {
        return Err("final verification or frozen-prefix identity failed".into());
    }
    let report = verify(c, w, VerifyPlan::Trajectory(&best));
    std::fs::write(
        out.join(format!("{i:03}.verify.json")),
        serde_json::to_string_pretty(&report).unwrap(),
    )
    .map_err(|e| e.to_string())?;
    let result = serde_json::json!({"index":i,"clean_boundary":clean,"objective":"fractional_timed_ticks_plus_pitch_curvature",
        "pitch_penalty_mu":mu,"before":before,"after":bs,"passes":passes,"verified_gains":verified_gains,
        "prefix_unchanged":true,"verified":true,"perfect_bounces":true,"elapsed_seconds":start.elapsed().as_secs_f64()});
    std::fs::write(
        out.join(format!("{i:03}.json")),
        serde_json::to_string_pretty(&result).unwrap(),
    )
    .map_err(|e| e.to_string())?;
    println!(
        "{i:03} verified: {:.6} -> {:.6} objective, {} -> {} timed ticks ({:.1}s)",
        before.objective,
        bs.objective,
        before.ticks,
        bs.ticks,
        start.elapsed().as_secs_f64()
    );
    Ok(())
}
fn main() -> Result<(), String> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let (c, w) = Course::load(dir)?;
    let out = dir.join(std::env::var("ETAS_BOUNCE_OUTPUT").unwrap_or("runs/bounce_ddp".into()));
    std::fs::create_dir_all(&out).map_err(|e| e.to_string())?;
    let mu = std::env::var("ETAS_SUFFIX_MU")
        .ok()
        .map(|v| v.parse::<f64>().expect("ETAS_SUFFIX_MU"))
        .unwrap_or(1e-4);
    if !mu.is_finite() || mu < 0. {
        return Err("invalid pitch price".into());
    }
    let mut ids: Vec<usize> = std::env::args()
        .skip(1)
        .map(|v| v.parse().expect("run index"))
        .collect();
    if ids.is_empty() {
        ids = (1..=81).filter(|i| ![68, 71, 78].contains(i)).collect();
    }
    for i in ids {
        one(i, dir, &c, &w, &out, mu)?;
    }
    Ok(())
}
