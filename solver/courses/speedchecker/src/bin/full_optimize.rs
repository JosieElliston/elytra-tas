//! Search reset-to-finish runs, walking every pre-timer jump/redeploy edge backward.
//! Natural glide-off delays 3 and 4 are separate modeled scenarios.
//! cargo run --release -p speedchecker --bin full_optimize [INDEX ...]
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
    trajectory::{Header, InputRow, Trajectory},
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
    xyz: Vec<[f64; 3]>,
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
// Roll every candidate from the checkpoint. Glide-off times follow the candidate's
// actual landings, rather than the recording's now-obsolete packet tick numbers.
pub(crate) fn rollout(
    tape: &Tape,
    inputs: &[InputRow],
    delay: usize,
    c: &Course,
    w: &World,
    name: &str,
) -> Result<Trajectory, String> {
    let mut p = c.start_state()?;
    let initial = FullState::from(&p);
    let mut arrivals = Vec::new();
    let mut rows = Vec::new();
    let mut pending = None;
    let delays: Vec<usize> = tape
        .get("natural_delays")
        .unwrap_or("")
        .split(',')
        .filter_map(|s| s.parse().ok())
        .collect();
    let mut landing_i = 0;
    for (i, input) in inputs.iter().enumerate() {
        let t = i + 1;
        if pending == Some(t) {
            let event = ServerEvent::GlideOff;
            etas::server::apply(&mut p, &event, w);
            arrivals.push(Arrival { tick: t, event });
            pending = None;
        }
        let was_ground = p.on_ground;
        port::tick(&mut p, &input.tick_input()?, w).map_err(|e| format!("tick {t}: {e:?}"))?;
        if p.on_ground && !was_ground && p.fall_flying && pending.is_none() {
            let d = if delay == 0 {
                delays.get(landing_i).copied().unwrap_or(3)
            } else {
                delay
            };
            pending = Some(t + d);
            landing_i += 1;
        }
        rows.push(etas::trajectory::Row {
            t,
            input: input.clone(),
            state: FullState::from(&p),
        });
    }
    Ok(Trajectory {
        header: {
            static HEADER: std::sync::OnceLock<Header> = std::sync::OnceLock::new();
            let mut h = HEADER
                .get_or_init(|| Header::new(Some(c), "full_reset_search", name))
                .clone();
            h.source = name.to_owned();
            h
        },
        initial,
        arrivals,
        rows,
    })
}
fn variants(_r: &Run, tape: &Tape, c: &Course, w: &World) -> Result<Vec<Seed>, String> {
    let inputs: Vec<_> = tape
        .rows
        .iter()
        .map(|r| InputRow {
            yaw: r.yaw as f64,
            pitch: r.pitch as f64,
            keys: r.keys.clone(),
        })
        .collect();
    let timer = tape
        .get("timer_tick")
        .and_then(|s| s.parse::<usize>().ok())
        .unwrap_or(inputs.len());
    let jumps: Vec<_> = (0..timer.min(inputs.len()))
        .filter(|&i| inputs[i].keys.contains('J') && (i == 0 || !inputs[i - 1].keys.contains('J')))
        .collect();
    let mut schedules = vec![("recorded_keys".to_string(), inputs.clone())];
    // Walk redeploy edges backward, both individually and cumulatively, all the way
    // back to the first grounded jump. The port decides whether each press is legal.
    for shift in 1..=8 {
        let mut cumulative = inputs.clone();
        for &j in jumps.iter().rev() {
            if j < shift {
                continue;
            }
            for (kind, mut u) in [
                ("single", inputs.clone()),
                ("cumulative", cumulative.clone()),
            ] {
                u[j].keys = u[j].keys.replace('J', "");
                u[j - shift].keys.push('J');
                if kind == "cumulative" {
                    cumulative = u.clone();
                }
                schedules.push((format!("{kind}_jump{}_back{shift}", j + 1), u));
            }
        }
    }
    // Search the walking heading and jump timing jointly with the entire rollout.
    let first = jumps.first().copied().unwrap_or(0);
    for yaw in [
        -12., -6., -3., -1., -0.3, -0.1, -0.03, -0.01, 0.01, 0.03, 0.1, 0.3, 1., 3., 6., 12.,
    ] {
        let mut u = inputs.clone();
        for r in &mut u[..first] {
            r.yaw += yaw;
        }
        schedules.push((format!("walk_yaw{yaw}"), u));
    }
    for a in (first..timer.min(inputs.len())).step_by(16) {
        let b = (a + 16).min(timer).min(inputs.len());
        for axis in 0..2 {
            for delta in [-6., 6.] {
                let mut u = inputs.clone();
                for row in &mut u[a..b] {
                    if axis == 0 {
                        row.yaw += delta;
                    } else {
                        row.pitch = (row.pitch + delta).clamp(-90., 90.);
                    }
                }
                schedules.push((format!("prefix{a}_{b}_axis{axis}_{delta}"), u));
            }
        }
    }
    let mut out = Vec::new();
    let mut seen = std::collections::HashSet::new();
    for delay in [0, 3, 4] {
        for (name, u) in &schedules {
            if !seen.insert((delay, serde_json::to_string(u).unwrap())) {
                continue;
            }
            let name = format!("delay{delay}:{name}");
            if let Ok(traj) = rollout(tape, u, delay, c, w, &name) {
                out.push(Seed { name, traj });
            }
        }
    }
    let mut states = std::collections::HashSet::new();
    out.retain(|seed| {
        let t = &seed.traj;
        let Some(timer) = c
            .region("start_area")
            .unwrap()
            .working
            .exit_move((0..=t.rows.len()).map(|k| state_at(t, k).position))
        else {
            return false;
        };
        let deploy = (0..timer)
            .rev()
            .find(|&k| !state_at(t, k).fall_flying)
            .map_or(0, |k| k + 1);
        states.insert(
            serde_json::to_string(&(state_at(t, timer - 1), state_at(t, deploy), timer - deploy))
                .unwrap(),
        )
    });
    // A bounded beam: every prefix is rolled out; only the most promising states
    // receive the expensive continuous solve. This is a local search, not a bound.
    out.sort_by_cached_key(|seed| {
        let r = verify(c, w, VPlan::Trajectory(&seed.traj));
        let timer = r.timer.map_or(0., |x| x.secant);
        let finish = r.finish.map_or_else(
            || {
                let last = seed.traj.rows.last().unwrap().state.position;
                seed.traj.rows.len() as f64 + (147. - last[2]).max(0.) * 3.
            },
            |x| x.secant,
        );
        (
            !seed.name.ends_with(":recorded_keys"),
            (finish - timer + r.failures.len() as f64 * 20.)
                .max(0.)
                .to_bits(),
        )
    });
    out.truncate(24);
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
    let mut tape = Tape::read(&dir.join(format!("runs/seeds_full/{name}.tas")))?;
    let (recorded, _) = etas::trajectory::from_tape(&tape, w, Some(c), &name);
    let delays: Vec<_> = (1..=recorded.rows.len())
        .filter(|&t| {
            let before = state_at(&recorded, t - 1);
            let after = state_at(&recorded, t);
            !before.on_ground && after.on_ground && before.fall_flying
        })
        .map(|landing| {
            recorded
                .arrivals
                .iter()
                .find(|a| {
                    a.event == ServerEvent::GlideOff
                        && a.tick >= landing + 2
                        && a.tick <= landing + 8
                })
                .map_or(3, |a| (a.tick - landing).clamp(3, 4))
                .to_string()
        })
        .collect();
    tape.set("natural_delays", delays.join(","));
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
    for (seed_i, seed) in seeds.into_iter().enumerate() {
        eprintln!("{:03} seed {seed_i}: {}", r.index, seed.name);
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
                    arrivals: t
                        .arrivals
                        .iter()
                        .filter(|x| x.tick <= timer)
                        .copied()
                        .collect(),
                    header: Header::new(
                        Some(c),
                        "speedchecker_min_time",
                        &format!("{name}: reset-to-finish timing search"),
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
    for candidate in candidates.into_iter().filter(|x| x.score <= cutoff).take(8) {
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
            let delay = if variant.starts_with("delay0:") {
                0
            } else if variant.starts_with("delay3:") {
                3
            } else {
                4
            };
            let Ok(mut traj) = rollout(&tape, &inputs, delay, c, w, &variant) else {
                continue;
            };
            traj.header = header.clone();
            let stopped: Option<(usize, String)> = None;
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
    let mut winner = None;
    for result in results {
        let traj = &result.6;
        let (header, _) = etas::plan::plan_from(c, w, traj);
        let tape = traj.to_tape();
        let mut h = header.tape.clone();
        h.arrivals.clear();
        let Ok(mut plan) = etas::plan::branched(
            &h,
            vec![],
            &[etas::plan::PathTape {
                rows: tape.rows,
                arrivals: traj.arrivals.clone(),
            }],
        ) else {
            continue;
        };
        let mut placed = true;
        for react in header.reacts {
            if react.t1 < 1 + plan.tape.rows.len() {
                plan.reacts.push(react);
            } else if let Some(segment) = plan
                .segments
                .iter_mut()
                .find(|s| s.start < react.t0 && react.t1 < s.start + s.rows.len())
            {
                segment.reacts.push(react);
            } else {
                placed = false;
            }
        }
        if !placed {
            continue;
        }
        let Ok(plan) = etas::plan::Plan::parse(&plan.write()) else {
            continue;
        };
        let reports = etas::plan::verify_paths(c, w, &plan);
        if reports.is_empty() || reports.iter().any(|(_, r)| !r.ok()) {
            continue;
        }
        std::fs::write(
            dir.join(format!("runs/full_optimize/{name}.tas")),
            plan.write(),
        )
        .map_err(|e| e.to_string())?;
        winner = Some(result);
        break;
    }
    let (ticks, secant, variant, generic, timer, finish, traj) =
        winner.ok_or("no verified playable candidate")?;
    let output = format!("runs/full_optimize/{name}.traj.jsonl");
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
        start_kind: "checkpoint rest; full prefix simulated; natural delay scenario".into(),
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
    std::fs::create_dir_all(dir.join("runs/full_optimize")).map_err(|e| e.to_string())?;
    runs.par_iter()
        .for_each(|r| match one(r, &c, &w, &walls, dir) {
            Ok(row) => {
                std::fs::write(
                    dir.join(format!("runs/full_optimize/{:03}.json", r.index)),
                    serde_json::to_string_pretty(&row).unwrap(),
                )
                .unwrap();
                println!(
                    "{:03} {} {:.2} -> {:.2} ({}, {}) {:.1}s",
                    r.index, r.player, r.time, row.seconds, row.ticks, row.variant, row.elapsed
                );
            }
            Err(e) => {
                std::fs::write(
                    dir.join(format!("runs/full_optimize/{:03}.error", r.index)),
                    &e,
                )
                .unwrap();
                eprintln!("{:03} FAIL {e}", r.index);
            }
        });
    Ok(())
}
