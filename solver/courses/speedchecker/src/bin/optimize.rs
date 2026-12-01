//! Optimize every completed run, searching shorter final redeploy delays.
//! Results start at recorded final takeoffs; the reset-to-takeoff prefix is not solved.
//! cargo run --release -p speedchecker --bin optimize [INDEX ...]
use etas::{
    course::Course,
    server::{Arrival, ServerEvent},
    solve::{
        bounces::{SCALE, flight, fly, state_at},
        ddp::{Goal, Opts, Plan, Problem, Rate, control, lead_of},
        refly::track,
        stretch::resample,
        walls::Walls,
    },
    state::FullState,
    tape::Tape,
    trajectory::{Header, InputRow, Trajectory, flight_from_tape},
    verify::{Plan as VPlan, verify},
};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};
use sim::generic::Generic;
use std::{path::Path, time::Instant};
use world::World;
#[derive(Deserialize)]
struct Run {
    index: usize,
    player: String,
    time: f64,
    timer_i: usize,
    t: Vec<usize>,
    xyz: Vec<[f64; 3]>,
    ground: Vec<u8>,
    glide: Vec<u8>,
}
#[derive(Serialize)]
struct ResultRow {
    index: usize,
    player: String,
    recorded: f64,
    variant: String,
    ticks: usize,
    seconds: f64,
    secant_seconds: Option<f64>,
    generic_ticks: f64,
    timer: usize,
    finish: usize,
    elapsed: f64,
    trajectory: String,
    start_kind: String,
}
struct Seed {
    name: String,
    traj: Trajectory,
}
fn opts() -> Opts {
    Opts {
        margin: 0.02,
        server: true,
        tol: 1e-6,
        ..Opts::default()
    }
}
fn goal(c: &Course, cap: usize) -> Goal {
    let f = &c.region("finish").unwrap().working;
    Goal::Gate {
        normal: [0., 0., 1.],
        at: f.min[2].unwrap(),
        cap,
        lo: [
            f.min[0].unwrap_or(f64::NEG_INFINITY),
            f.min[1].unwrap_or(f64::NEG_INFINITY),
            f64::NEG_INFINITY,
        ],
        hi: f.max.map(|x| x.unwrap_or(f64::INFINITY)),
    }
}
fn variants(r: &Run, tape: &Tape, c: &Course, w: &World) -> Result<Vec<Seed>, String> {
    let mut out = Vec::new();
    if let Ok(f) = flight_from_tape(tape, w, c, "recorded final deploy", None) {
        out.push(Seed {
            name: "recorded_deploy".into(),
            traj: f.traj,
        });
    }
    let g = (0..r.timer_i)
        .rev()
        .find(|&i| r.ground[i] != 0)
        .ok_or("no final ground pose")?;
    let j = g + 1;
    if j >= r.t.len() || r.t[j] != r.t[g] + 1 {
        return Err("nonconsecutive takeoff poses".into());
    }
    let ts: usize = tape
        .get("start_tick")
        .or_else(|| tape.get("reset_tick"))
        .ok_or("no tape start")?
        .parse()
        .map_err(|_| "bad tape start")?;
    let tj = r.t[j].checked_sub(ts).ok_or("takeoff precedes tape")?;
    let row = tape.rows.get(tj - 1).ok_or("takeoff outside tape")?;
    let mut p = port::LocalPlayer::new(
        port::Vec3::new(r.xyz[j][0], r.xyz[j][1], r.xyz[j][2]),
        row.yaw,
        row.pitch,
    );
    let mut v: [f64; 3] = std::array::from_fn(|k| r.xyz[j][k] - r.xyz[g][k]);
    let gliding = r.glide[j] != 0;
    // The jump tick starts grounded: normal travel uses ground friction, then gravity.
    if !gliding {
        let drag = (0.6_f32 * 0.91_f32) as f64;
        v[0] *= drag;
        v[1] = (v[1] - 0.08) * 0.98_f32 as f64;
        v[2] *= drag;
    }
    p.delta_movement = port::Vec3::new(v[0], v[1], v[2]);
    p.on_ground = false;
    p.fall_flying = gliding;
    p.pose = if gliding {
        port::Pose::FallFlying
    } else {
        port::Pose::Standing
    };
    p.set_sprinting(row.keys.contains('R'));
    p.jumping = true;
    p.input.key_presses.jump = true;
    let initial = FullState::from(&p);
    let original_off = (j + 1..r.timer_i)
        .find(|&i| r.glide[i] == 0)
        .map(|i| r.t[i] - r.t[g]);
    let mut offs = if gliding { vec![2, 3, 4] } else { vec![0] };
    if let Some(n) = original_off {
        if !offs.contains(&n) {
            offs.push(n);
        }
    }
    for off in offs {
        for gap in 0..=2 {
            // Jump at landing+1, release at +2, next press no sooner than +3.
            let deploy = if gliding { off.max(3) + gap } else { 3 + gap };
            let name = format!("off{off}_deploy{deploy}");
            let inputs: Vec<_> = tape.rows[tj..]
                .iter()
                .enumerate()
                .map(|(i, row)| {
                    let mut keys = row.keys.replace('J', "");
                    if i + 2 == deploy {
                        keys.push('J');
                    }
                    if keys.is_empty() {
                        keys.push('-');
                    }
                    InputRow {
                        yaw: row.yaw as f64,
                        pitch: row.pitch as f64,
                        keys,
                    }
                })
                .collect();
            let arrivals = if gliding {
                vec![Arrival {
                    tick: off - 1,
                    event: ServerEvent::GlideOff,
                }]
            } else {
                vec![]
            };
            let (traj, stopped) = fly(
                &initial,
                &inputs,
                &arrivals,
                w,
                Header::new(Some(c), "redeploy_seed", &name),
            );
            let a = deploy - 1;
            if stopped.is_none() && traj.rows.len() > a && state_at(&traj, a).fall_flying {
                out.push(Seed { name, traj });
            }
        }
    }
    Ok(out)
}
fn controls(t: &Trajectory, a: usize, b: usize) -> Vec<[f64; 2]> {
    (a..b)
        .map(|k| {
            control(
                lead_of(&flight(state_at(t, k)), t.rows[k].input.yaw),
                t.rows[k].input.pitch,
            )
        })
        .collect()
}
fn acceptable(pb: &Problem, p: &Plan) -> bool {
    let n = p.u.len();
    n > 0
        && pb.crossed(&p.x[n - 1], &p.x[n])
        && pb.worst(&p.x, &p.u) >= 0.015
        && match &pb.goal {
            Goal::Gate { lo, hi, .. } => {
                (0..3).all(|k| p.x[n][k] >= lo[k] - 0.003 && p.x[n][k] <= hi[k] + 0.003)
            }
            _ => true,
        }
}
fn solve(pb: &Problem, u: &[[f64; 2]]) -> Option<Plan> {
    let mut best = None;
    let mut seed = u.to_vec();
    for weight in [0., 0.1, 0.] {
        let p = Problem {
            opts: Opts {
                rate: Rate::new(weight, 0.2),
                ..pb.opts.clone()
            },
            ..pb.clone()
        };
        let s = p.solve(&seed);
        seed = s.plan.u.clone();
        if acceptable(pb, &s.plan)
            && best
                .as_ref()
                .is_none_or(|b: &Plan| pb.value(&s.plan.x) < pb.value(&b.x))
        {
            best = Some(s.plan);
        }
    }
    best
}
fn polish(pb: &Problem, mut best: Plan) -> Plan {
    for round in 0..3 {
        let before = pb.value(&best.x);
        for len in [25, 50, 80] {
            let mut u = Vec::new();
            let mut a = 0;
            let off = (round * 11) % len;
            while a < best.u.len() {
                let b = if a == 0 && off > 0 {
                    off.min(best.u.len())
                } else {
                    (a + len).min(best.u.len())
                };
                if b == best.u.len() {
                    u.extend_from_slice(&best.u[a..]);
                    break;
                }
                let reach = Problem {
                    x0: best.x[a],
                    goal: Goal::Reach {
                        target: best.x[b],
                        scale: SCALE,
                    },
                    ..pb.clone()
                };
                let mut piece = best.u[a..b].to_vec();
                for n in (piece.len().saturating_sub(3).max(2)..piece.len()).rev() {
                    let s = reach.solve(&resample(&piece, n));
                    if reach.feasible(&s.plan) {
                        piece = s.plan.u;
                    } else {
                        break;
                    }
                }
                u.extend(piece);
                a = b;
            }
            if let Some(new) = solve(pb, &u) {
                if pb.value(&new.x) < pb.value(&best.x) {
                    best = new;
                }
            }
        }
        if before - pb.value(&best.x) < 0.02 {
            break;
        }
    }
    best
}
struct Candidate {
    variant: String,
    initial: FullState,
    prefix: Vec<InputRow>,
    arrivals: Vec<Arrival>,
    header: Header,
    plan: Plan,
    score: f64,
}
fn one(r: &Run, c: &Course, w: &World, walls: &Walls, dir: &Path) -> Result<ResultRow, String> {
    let clock = Instant::now();
    let name = format!("{:03}_{}_{:.2}", r.index, r.player, r.time);
    let tape = Tape::read(&dir.join(format!("runs/seeds/{name}.tas")))?;
    let seeds = variants(r, &tape, c, w)?;
    // Optional cross-seed: a verified flight's timed tail can escape a recording's
    // infeasible local basin without changing this run's initial state.
    let template = std::env::var_os("ETAS_TEMPLATE")
        .map(|path| Trajectory::read(Path::new(&path)))
        .transpose()?;
    let template_u = template.as_ref().and_then(|t| {
        let report = verify(c, w, VPlan::Trajectory(t));
        if !report.ok() {
            return None;
        }
        let (a, b) = report.timer_tick().zip(report.finish_tick())?;
        Some(controls(t, a - 1, b - 1))
    });
    let at = c.region("finish")?.working.min[2].unwrap();
    let start = &c.region("start_area")?.working;
    let mut candidates = Vec::new();
    for seed in seeds {
        let t = &seed.traj;
        let Some(timer) = start.exit_move((0..=t.rows.len()).map(|k| state_at(t, k).position))
        else {
            continue;
        };
        // A failed raw rollout can miss the finish's height; use its z crossing as the seed horizon.
        let end = (timer..=t.rows.len())
            .find(|&k| state_at(t, k).position[2] >= at)
            .unwrap_or(t.rows.len().min(timer + 200));
        let deploy = (0..timer)
            .rev()
            .find(|&k| !state_at(t, k).fall_flying)
            .map_or(0, |k| k + 1);
        for a in [timer - 1, deploy] {
            if a >= end || !state_at(t, a).fall_flying {
                continue;
            }
            let pb = Problem {
                kernel: Generic::default(),
                walls,
                x0: flight(state_at(t, a)),
                goal: goal(c, end - a + 100),
                opts: opts(),
            };
            if let Some(plan) = solve(&pb, &controls(t, a, end)).or_else(|| {
                template_u
                    .as_ref()
                    .and_then(|u| solve(&pb, &resample(u, end - a)))
            }) {
                let prefix: Vec<_> = t.rows[..a].iter().map(|row| row.input.clone()).collect();
                let mut poses = vec![t.initial.position];
                poses.extend(t.rows[..a].iter().map(|row| row.state.position));
                poses.extend(plan.x.iter().skip(1).map(|s| [s[0], s[1], s[2]]));
                let timer = start.exit_move(poses.iter().copied()).unwrap_or(0);
                let score = a as f64 + pb.value(&plan.x) + 1. - timer as f64;
                candidates.push(Candidate {
                    variant: format!("{}:from{a}", seed.name),
                    initial: t.initial.clone(),
                    prefix,
                    arrivals: t.arrivals.iter().filter(|x| x.tick <= a).copied().collect(),
                    header: Header::new(
                        Some(c),
                        "speedchecker_min_time",
                        &format!("{name}: conditional recorded final takeoff"),
                    ),
                    plan,
                    score,
                });
            }
        }
    }
    candidates.sort_by(|a, b| a.score.total_cmp(&b.score));
    let cutoff = candidates.first().map_or(f64::INFINITY, |x| x.score + 2.);
    let mut results = Vec::new();
    // Never replace a verified recording with a slower result or lose an attempted run.
    let base = Trajectory::read(&dir.join(format!("runs/flights/{name}.traj.jsonl")))?;
    let report = verify(c, w, VPlan::Trajectory(&base));
    if report.ok() {
        if let Some((a, b)) = report.timer_tick().zip(report.finish_tick()) {
            results.push((
                b - a,
                report.secant_seconds(),
                "recorded_fallback".into(),
                (b - a) as f64,
                a,
                b,
                base,
            ));
        }
    }
    for candidate in candidates.into_iter().filter(|x| x.score <= cutoff) {
        let Candidate {
            variant,
            initial,
            prefix,
            arrivals,
            header,
            plan,
            ..
        } = candidate;
        let pb = Problem {
            kernel: Generic::default(),
            walls,
            x0: plan.x[0],
            goal: goal(c, plan.u.len() + 100),
            opts: opts(),
        };
        let plan = polish(&pb, plan);
        let generic = pb.value(&plan.x);
        let (pre, _) = fly(&initial, &prefix, &arrivals, w, header.clone());
        let yaw = state_at(&pre, pre.rows.len()).y_rot;
        for window in [24, 6] {
            let rep = track(w, &pb, &plan, yaw, window, SCALE);
            if !rep.clean() {
                continue;
            }
            let mut inputs = prefix.clone();
            inputs.extend(rep.inputs.iter().map(|u| InputRow {
                yaw: u.yaw as f64,
                pitch: u.pitch as f64,
                keys: "WR".into(),
            }));
            if let Some(last) = inputs.last().cloned() {
                inputs.extend(std::iter::repeat_n(last, 8));
            }
            let (traj, stopped) = fly(&initial, &inputs, &arrivals, w, header.clone());
            let report = verify(c, w, VPlan::Trajectory(&traj));
            if stopped.is_some() || !report.ok() {
                eprintln!(
                    "{:03} {} track{window}: {:?} {:?}",
                    r.index,
                    variant,
                    stopped,
                    report.failures.first()
                );
                continue;
            }
            let Some((timer, finish)) = report.timer_tick().zip(report.finish_tick()) else {
                continue;
            };
            results.push((
                finish - timer,
                report.secant_seconds(),
                variant.clone(),
                generic,
                timer,
                finish,
                traj,
            ));
            break;
        }
    }
    results.sort_by(|a, b| {
        a.0.cmp(&b.0).then_with(|| {
            a.1.unwrap_or(f64::INFINITY)
                .total_cmp(&b.1.unwrap_or(f64::INFINITY))
        })
    });
    let (ticks, secant, variant, generic, timer, finish, traj) =
        results.into_iter().next().ok_or("no verified candidate")?;
    let output = format!("runs/optimize/{name}.traj.jsonl");
    traj.write(&dir.join(&output))?;
    Ok(ResultRow {
        index: r.index,
        player: r.player.clone(),
        recorded: r.time,
        variant,
        ticks,
        seconds: ticks as f64 * 0.05,
        secant_seconds: secant,
        generic_ticks: generic,
        timer,
        finish,
        elapsed: clock.elapsed().as_secs_f64(),
        trajectory: output,
        start_kind: "recorded final takeoff; reset prefix not solved".into(),
    })
}
fn main() -> Result<(), String> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let (c, w) = Course::load(dir)?;
    let mut runs: Vec<Run> = serde_json::from_str(
        &std::fs::read_to_string(dir.join("runs/completed.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let only: Vec<usize> = std::env::args()
        .skip(1)
        .map(|s| s.parse().expect("INDEX"))
        .collect();
    if !only.is_empty() {
        runs.retain(|r| only.contains(&r.index));
    }
    let pts: Vec<_> = runs.iter().flat_map(|r| r.xyz.iter().copied()).collect();
    let walls = Walls::around(&w, &pts, 12., 2.);
    std::fs::create_dir_all(dir.join("runs/optimize")).map_err(|e| e.to_string())?;
    runs.par_iter()
        .for_each(|r| match one(r, &c, &w, &walls, dir) {
            Ok(row) => {
                std::fs::write(
                    dir.join(format!("runs/optimize/{:03}.json", r.index)),
                    serde_json::to_string_pretty(&row).unwrap(),
                )
                .unwrap();
                println!(
                    "{:03} {} {:.2} -> {:.2} ({}, {}) {:.1}s",
                    r.index, r.player, r.time, row.seconds, row.ticks, row.variant, row.elapsed
                );
            }
            Err(e) => {
                std::fs::write(dir.join(format!("runs/optimize/{:03}.error", r.index)), &e)
                    .unwrap();
                eprintln!("{:03} FAIL {e}", r.index);
            }
        });
    Ok(())
}
