//! Build an observed-event playback plan from an optimized recorded-prefix run.
//! Replays from checkpoint rest; tries small setup-angle repairs if alignment
//! would cause wall damage. Every completed plan path must verify before writing.
use etas::{
    course::Course,
    plan::{self, PathTape},
    server::{Arrival, ServerEvent},
    state::FullState,
    trajectory::{InputRow, Row, Trajectory},
    verify::{Plan as VPlan, verify},
};
use std::path::Path;
fn replay(
    source: &Trajectory,
    inputs: &[InputRow],
    arrivals: &[Arrival],
    c: &Course,
    w: &world::World,
) -> Result<Trajectory, String> {
    let mut p = c.start_state()?;
    let mut t = source.clone();
    t.initial = FullState::from(&p);
    t.rows.clear();
    t.arrivals = arrivals.to_vec();
    for (k, input) in inputs.iter().enumerate() {
        let tick = k + 1;
        etas::server::apply_at(&mut p, arrivals, tick, w);
        port::tick(&mut p, &input.tick_input()?, w).map_err(|e| format!("tick {tick}: {e:?}"))?;
        t.rows.push(Row {
            t: tick,
            input: input.clone(),
            state: FullState::from(&p),
        });
    }
    t.header.source = source.header.source.clone();
    t.header.tas_header = None;
    Ok(t)
}
fn playable(t: &Trajectory, c: &Course, w: &world::World) -> Result<plan::Plan, String> {
    let report = verify(c, w, VPlan::Trajectory(t));
    if !report.ok()
        || report.finish_tick().is_none()
        || report.contacts.iter().any(|k| k.damage > 0.)
    {
        return Err("trajectory unfinished or damaging".into());
    }
    // Explicit setup glide-offs must still occur at natural delays after landings.
    for a in &t.arrivals {
        if matches!(a.event, ServerEvent::GlideOff)
            && !report.bounces.iter().any(|b| {
                [3, 4].contains(&a.tick.saturating_sub(b.landing)) && b.lost == Some(a.tick)
            })
        {
            return Err("setup arrival no longer matches a natural landing delay".into());
        }
    }
    let (mut reactive, _) = plan::plan_from(c, w, t);
    // A bounce whose loss is already an observed-event branch needs no perfect
    // reaction for hypothetical later arrivals on that now-unreachable path.
    reactive.reacts.retain(|r| {
        !report
            .bounces
            .iter()
            .any(|b| b.lost.is_some() && b.window_to_plan() == Some((r.t0, r.t1)))
    });
    let mut h = reactive.tape.clone();
    h.arrivals.clear();
    let mut p = plan::branched(
        &h,
        vec![],
        &[PathTape {
            rows: t.to_tape().rows,
            arrivals: t.arrivals.clone(),
        }],
    )?;
    for react in reactive.reacts {
        if react.t1 < 1 + p.tape.rows.len() {
            p.reacts.push(react);
        } else if let Some(s) = p
            .segments
            .iter_mut()
            .find(|s| s.start < react.t0 && react.t1 < s.start + s.rows.len())
        {
            s.reacts.push(react);
        } else {
            return Err("reaction crosses a segment boundary".into());
        }
    }
    let p = plan::Plan::parse(&p.write())?;
    let reports = plan::verify_paths(c, w, &p);
    if reports.is_empty()
        || reports
            .iter()
            .any(|(_, r)| !r.ok() || !r.starts_at_course_start)
    {
        return Err("playback plan failed verification".into());
    }
    Ok(p)
}
fn main() -> Result<(), String> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    let mut source =
        Trajectory::read(Path::new(args.first().ok_or("source trajectory required")?))?;
    source.header.source = format!("Speedchecker playback from {}", args[0]);
    let out = Path::new(args.get(1).ok_or("output plan required")?);
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let (c, w) = Course::load(dir)?;
    let reset = source
        .arrivals
        .iter()
        .filter(|a| matches!(a.event, ServerEvent::Teleport { .. }))
        .map(|a| a.tick)
        .max()
        .unwrap_or(0);
    let from = reset.saturating_sub(1);
    let arrivals: Vec<_> = source
        .arrivals
        .iter()
        .filter(|a| a.tick > reset)
        .map(|a| Arrival {
            tick: a.tick - from,
            event: a.event,
        })
        .collect();
    let inputs: Vec<_> = source.rows[from..]
        .iter()
        .map(|r| r.input.clone())
        .collect();
    let baseline = replay(&source, &inputs, &arrivals, &c, &w)?;
    let r = verify(&c, &w, VPlan::Trajectory(&baseline));
    println!("{r}");
    let target = r
        .finish_tick()
        .zip(r.timer_tick())
        .map(|(b, a)| b - a)
        .ok_or("baseline does not finish")?;
    let damage: Vec<_> = r
        .contacts
        .iter()
        .filter(|k| k.damage > 0.)
        .map(|k| k.tick)
        .collect();
    let mut winner = playable(&baseline, &c, &w)
        .ok()
        .map(|p| (baseline, p, String::from("unchanged inputs")));
    'search: for hit in damage {
        for at in hit.saturating_sub(4)..=hit {
            for span in 1..=4 {
                for axis in ["pitch", "yaw"] {
                    for delta in [-0.1, 0.1, -0.3, 0.3, -1., 1., -3., 3., -8., 8., -15., 15.] {
                        let mut u = inputs.clone();
                        for i in at.saturating_sub(1)..(at + span - 1).min(u.len()) {
                            if axis == "pitch" {
                                u[i].pitch = (u[i].pitch + delta).clamp(-89.9, 89.9);
                            } else {
                                u[i].yaw += delta;
                            }
                        }
                        let t = replay(&source, &u, &arrivals, &c, &w)?;
                        let r = verify(&c, &w, VPlan::Trajectory(&t));
                        if r.finish_tick().zip(r.timer_tick()).map(|(b, a)| b - a) != Some(target) {
                            continue;
                        }
                        if let Ok(p) = playable(&t, &c, &w) {
                            winner = Some((
                                t,
                                p,
                                format!(
                                    "{axis} {delta:+} degrees at ticks {at}..{}",
                                    at + span - 1
                                ),
                            ));
                            break 'search;
                        }
                    }
                }
            }
        }
    }
    let (t, p, repair) = winner.ok_or("no verified playback plan, including setup repairs")?;
    t.write(&out.with_extension("traj.jsonl"))?;
    std::fs::write(out, p.write()).map_err(|e| e.to_string())?;
    let r = verify(&c, &w, VPlan::Trajectory(&t));
    println!(
        "setup repair: {repair}\nverified {} timed ticks from checkpoint; {} plan paths including aborts",
        r.finish_tick().unwrap() - r.timer_tick().unwrap(),
        p.path_count()
    );
    Ok(())
}
