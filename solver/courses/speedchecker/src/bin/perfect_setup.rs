//! Replace the first setup bounce with a perfect ebounce, then settle in the corner.
//! Rebuild all corner glide-off delays 2..8; verify every completed playback path.
use etas::{
    course::Course,
    plan::{self, PathTape},
    server::{self, Arrival, ServerEvent},
    state::FullState,
    trajectory::{Row, Trajectory},
    verify::{Plan, verify},
};
use std::path::Path;

fn main() -> Result<(), String> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let (c, w) = Course::load(dir)?;
    let source = Trajectory::read(&dir.join("runs/bounce_ddp_pilot/061.playback.traj.jsonl"))?;
    let mut paths = Vec::new();
    let mut baseline = None;
    for loss in 53..=59 {
        let mut t = source.clone();
        t.rows.clear();
        t.arrivals = vec![Arrival {
            tick: loss,
            event: ServerEvent::GlideOff,
        }];
        t.header.source =
            "Speedchecker 126: perfect setup bounce, corner glide-off delays 2..8".into();
        let mut p = c.start_state()?;
        for row in &source.rows {
            server::apply_at(&mut p, &t.arrivals, row.t, &w);
            let mut input = row.input.clone();
            // Keep gliding acceleration directed into both walls while waiting
            // for the server to end the glide; turn away only after settling.
            if (51..=63).contains(&row.t) {
                input.yaw = 135.;
                input.pitch = 45.;
            }
            // Bounce immediately at the first landing; don't retain the recorded
            // redeployment jump, which would block the reaction's jump edge.
            if row.t < 48 && p.fall_flying {
                let mut ti = input.tick_input()?;
                ti.keys.jump = p.on_ground;
                input.keys = etas::state::keys_to_string(ti.keys);
            }
            port::tick(&mut p, &input.tick_input()?, &w).map_err(|e| format!("{e:?}"))?;
            t.rows.push(Row {
                t: row.t,
                input,
                state: FullState::from(&p),
            });
        }
        let r = verify(&c, &w, Plan::Trajectory(&t));
        if !r.ok()
            || r.finish_tick().zip(r.timer_tick()).map(|(b, a)| b - a) != Some(126)
            || r.contacts.iter().any(|k| k.damage > 0.)
        {
            return Err(format!("corner loss {loss}: {r}"));
        }
        let corner = &t.rows[62].state;
        if corner.position != [-6.699999988079071, 27., -6.699999988079071]
            || corner.delta_movement[0] != 0.
            || corner.delta_movement[2] != 0.
            || !corner.on_ground
            || corner.fall_flying
        {
            return Err(format!("corner loss {loss}: did not settle: {corner:?}"));
        }
        println!("corner glide-off {loss}: verified 126 timed ticks; corner settled");
        paths.push(PathTape {
            rows: t.to_tape().rows,
            arrivals: t.arrivals.clone(),
        });
        if loss == 54 {
            baseline = Some(t);
        }
    }
    let t = baseline.unwrap();
    let (reactive, _) = plan::plan_from(&c, &w, &t);
    let mut header = reactive.tape.clone();
    header.arrivals.clear();
    let mut p = plan::branched(&header, vec![], &paths)?;
    for react in reactive.reacts {
        if react.t1 < p.tape.rows.len() + 1 {
            p.reacts.push(react);
        } else {
            let mut added = false;
            for s in &mut p.segments {
                if s.start < react.t0 && react.t1 < s.start + s.rows.len() {
                    s.reacts.push(react.clone());
                    added = true;
                }
            }
            if !added {
                return Err("reaction crosses segment boundary".into());
            }
        }
    }
    let p = plan::Plan::parse(&p.write())?;
    let reports = plan::verify_paths(&c, &w, &p);
    if reports.len() != 7
        || reports
            .iter()
            .any(|(_, r)| !r.ok() || !r.starts_at_course_start)
    {
        return Err(format!("completed path verification failed: {reports:?}"));
    }
    let out = dir.join("runs/bounce_ddp_pilot/061.perfect-setup.tas");
    t.write(&out.with_extension("traj.jsonl"))?;
    std::fs::write(&out, p.write()).map_err(|e| e.to_string())?;
    std::fs::write(
        out.with_extension("verify.txt"),
        reports
            .iter()
            .map(|(path, r)| format!("{:?}\n{r}\n", path.segments))
            .collect::<String>(),
    )
    .map_err(|e| e.to_string())?;
    println!("wrote {}; all 7 completed paths verified", out.display());
    Ok(())
}
