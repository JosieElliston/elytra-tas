//! Probes of the ground kill at canyon's finish: plans that touch the floor a chosen number
//! of ticks before the finish box, for `/etas queue`.
//!
//! The question (docs/emc-course-rules.md, "A ground touch outside the finish box"): the
//! server kills a few ticks after a ground touch, and a run with a pose in the finish by then
//! lives. 1 tick from the touch to the box always survived, 5 or more never did, 2-4 went
//! either way. These plans fly each gap several times, logged, to see what decides it.
//!
//! 1. Base: `deftenvy_18.34.tas` (2026-10-20T00_16_51_canyon run 9, deftenvy, 18.34 s), the
//!    only completed run whose glide holds from the deploy to the finish. Its reset left it at
//!    x -281.402 still moving, so its inputs from the course start (rest at -281.5) fly 0.1
//!    blocks off and into a wall. Ticks `A..B` after the deploy are re-solved (DDP on the
//!    generic kernel, repaired under the faithful one) from that state to the recording's
//!    state at `B`, and the recording's own inputs fly on from there.
//! 2. Endings: from tick [`END_FROM`], the base's rotation plus a sharp yaw swing (which
//!    drains speed) and a pitch, so it lands on the y -9 floor at different distances from
//!    the box. Each variant is flown with port to its touch, its first pose in the finish,
//!    and the finish move; the table lists them by ticks from touch to box.
//!
//! `cargo run --release -p canyon --bin probe [A B]` writes `runs/probe_base.traj.jsonl` and
//! `runs/probe_ends.tsv`, and with `--write GAP:COUNT ...`, `runs/probe_GAP_K.traj.jsonl`
//! for the chosen variants (feed each to `etas plan`).

use std::path::Path;
use std::process::ExitCode;

use etas::course::Course;
use etas::solve::ddp::{Goal, Opts, Problem, X};
use etas::solve::refly::repair;
use etas::solve::stretch::{splice, stretch};
use etas::solve::walls::Walls;
use etas::state::{FullState, keys_of};
use etas::tape::Tape;
use etas::trajectory::{Header, InputRow, Row, Trajectory, from_tape};
use etas::verify::{Plan as VPlan, verify};
use port::{TickInput, tick};
use sim::generic::Generic;
use world::World;

/// The re-solved stretch: after the start-room bounce (landing 16, jump 17), before anything
/// near a wall.
const A: usize = 18;
const B: usize = 58;
/// Position in blocks, velocity in blocks per 20 ticks.
const SCALE: X = [1.0, 1.0, 1.0, 0.05, 0.05, 0.05];
/// The endings start here: x ~460 on the base, over the y -9 floor.
const END_FROM: usize = 370;

fn flight(s: &FullState) -> X {
    let (p, v) = (s.position, s.delta_movement);
    [p[0], p[1], p[2], v[0], v[1], v[2]]
}

fn base(
    dir: &Path,
    course: &Course,
    world: &World,
    a: usize,
    b: usize,
) -> Result<Trajectory, String> {
    let tape = Tape::read(&dir.join("deftenvy_18.34.tas"))?;
    let (rec, err) = from_tape(&tape, world, Some(course), "deftenvy_18.34.tas");
    if let Some((t, u)) = err {
        return Err(format!("the recording stops in port at tick {t}: {u:?}"));
    }
    let mut moved = tape.clone();
    let s = course.start_state()?;
    moved.start_pos = [s.position.x, s.position.y, s.position.z];
    moved.start_yaw = s.y_rot;
    moved.start_pitch = s.x_rot;
    moved.arrivals.clear();
    let (reb, _) = from_tape(
        &moved,
        world,
        Some(course),
        "deftenvy_18.34.tas from the course start",
    );
    let mut st = stretch(&reb, a, b)?;
    st.target = flight(&rec.rows[b - 1].state);
    let gap0: f64 = (0..3)
        .map(|i| (st.x0[i] - flight(&rec.rows[a - 1].state)[i]).powi(2))
        .sum::<f64>()
        .sqrt();
    let walls = Walls::around(world, &st.path, 4.0, 1.0);
    let pb = Problem {
        kernel: Generic::default(),
        walls: &walls,
        x0: st.x0,
        goal: Goal::Reach {
            target: st.target,
            scale: SCALE,
        },
        opts: Opts {
            tol: 1e-6,
            ..Opts::default()
        },
    };
    let solved = pb.solve(&st.seed);
    let rep = repair(world, &pb, &solved, st.yaw_from, 100.0, 3);
    let end = *rep.flown.last().unwrap();
    let err: f64 = (0..6)
        .map(|i| ((end[i] - st.target[i]) / SCALE[i]).abs())
        .fold(0.0, f64::max);
    println!(
        "base: ticks {a}..{b} re-solved from {gap0:.3} blocks off the recording: feasible {}, {} ticks flown, \
         end error {err:.1e}, contacts {:?}, event {:?}",
        solved.feasible,
        rep.inputs.len(),
        rep.contacts,
        rep.event
    );
    let mut h = Header::new(
        Some(course),
        "probe_base",
        &format!(
            "deftenvy_18.34.tas from the course start, ticks {a}..{b} re-solved to its recorded state at {b}"
        ),
    );
    h.tas_header = reb.header.tas_header.clone();
    let (traj, err) = splice(&reb, a, b, &rep.inputs, world, h);
    if let Some((t, u)) = err {
        return Err(format!("the base stops in port at tick {t}: {u:?}"));
    }
    Ok(traj)
}

/// The base's inputs to `from`, then `ending`'s rotations, flown with port.
fn fly(
    base: &Trajectory,
    world: &World,
    from: usize,
    ending: &[(f64, f64, String)],
) -> Option<Trajectory> {
    let mut p = base.initial.to_player().ok()?;
    let mut rows = Vec::new();
    let inputs = base.rows[..from]
        .iter()
        .map(|r| r.input.clone())
        .chain(ending.iter().map(|(y, pi, k)| InputRow {
            yaw: *y,
            pitch: *pi,
            keys: k.clone(),
        }));
    for (i, input) in inputs.enumerate() {
        let ti = TickInput {
            y_rot: input.yaw as f32,
            x_rot: input.pitch as f32,
            keys: keys_of(&input.keys).ok()?,
        };
        tick(&mut p, &ti, world).ok()?;
        rows.push(Row {
            t: i + 1,
            input,
            state: FullState::from(&p),
        });
    }
    let mut t = base.clone();
    t.rows = rows;
    t.arrivals.clear();
    Some(t)
}

struct End {
    name: String,
    traj: Trajectory,
    touch: usize,
    entry: usize,
    gap: usize,
    touch_x: f64,
    speed: f64,
    finish: Option<usize>,
    walls: usize,
    /// It climbs the slab ramp at x 493 (z 43-45) after entering, as recorded finishes do.
    ramp: bool,
    touch_z: f64,
}

fn measure(course: &Course, name: String, traj: Trajectory, from: usize) -> Option<End> {
    let fin = &course.regions["finish"];
    let rows = &traj.rows;
    let touch = (from..rows.len())
        .find(|&i| rows[i].state.on_ground && !fin.contains(rows[i].state.position))?;
    let entry = (touch..rows.len()).find(|&i| fin.contains(rows[i].state.position))?;
    let v = rows[touch].state.delta_movement;
    // set from verify's damaging contacts (`run`): stepping into the slab at x 493 is a contact too
    let walls = 0;
    let ramp = (entry..rows.len()).any(|i| {
        let p = rows[i].state.position;
        (493.0..494.0).contains(&p[0]) && p[1] > -9.0 && p[1] <= -8.5 && rows[i].state.on_ground
    });
    Some(End {
        ramp,
        touch_z: rows[touch].state.position[2],
        name,
        touch_x: rows[touch].state.position[0],
        speed: (v[0] * v[0] + v[2] * v[2]).sqrt(),
        touch: touch + 1,
        entry: entry + 1,
        gap: entry - touch,
        finish: None,
        walls,
        traj,
    })
}

/// Usable: no damaging hit while it may still glide, and it slides up the slab ramp at x 493
/// (z 43-45), as recorded finishes do. why? elsewhere it stops against the x 494 wall on the
/// y -9 floor, where the probe of 2026-11-07 04:36 EST stood with neither finish nor kill.
fn clean(e: &End) -> bool {
    e.walls == 0 && e.ramp
}

fn run() -> Result<bool, String> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let (course, world) = Course::load(&dir.join("course.json"))?;
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (a, b) = match args.as_slice() {
        [x, y, ..] if !x.starts_with("--") => (
            x.parse().map_err(|e| format!("{e}"))?,
            y.parse().map_err(|e| format!("{e}"))?,
        ),
        _ => (A, B),
    };
    let base = base(dir, &course, &world, a, b)?;
    std::fs::create_dir_all(dir.join("runs")).map_err(|e| e.to_string())?;
    base.write(&dir.join("runs/probe_base.traj.jsonl"))?;
    let r = verify(&course, &world, VPlan::Trajectory(&base));
    println!(
        "base: {} ticks, timer {:?}, finish {:?}; failures: {}",
        base.rows.len(),
        r.timer_tick(),
        r.finish_tick(),
        if r.failures.is_empty() {
            "none".into()
        } else {
            r.failures.join("; ")
        }
    );
    if r.finish_tick().is_none() {
        return Ok(false);
    }

    // endings: hold a pitch and a yaw off the base's from k0 on, keys as the base's
    let mut ends = Vec::new();
    for k0 in (END_FROM..=400).step_by(3) {
        for pitch in [-10.0, 0.0, 10.0, 20.0, 35.0, 50.0, 70.0, 90.0] {
            for swing in [
                0.0, -5.0, -10.0, -15.0, -20.0, -25.0, -35.0, -45.0, -60.0, 10.0, 25.0,
            ] {
                let ending: Vec<(f64, f64, String)> = (k0..base.rows.len() + 30)
                    .map(|t| {
                        let keys = base
                            .rows
                            .get(t)
                            .map_or("-".into(), |r| r.input.keys.clone());
                        (-90.0 + swing, pitch, keys)
                    })
                    .collect();
                let name = format!("k{k0}_p{pitch}_y{swing}");
                if let Some(traj) = fly(&base, &world, k0, &ending) {
                    if let Some(e) = measure(&course, name, traj, k0) {
                        ends.push(e);
                    }
                }
            }
        }
    }
    for e in ends.iter_mut() {
        let r = verify(&course, &world, VPlan::Trajectory(&e.traj));
        e.finish = r.finish_tick();
        // a hit that deals damage while the glide may still be on (the glide-off comes 3-6
        // ticks after the touch) echoes a velocity the plan doesn't list, and could kill.
        // why not `before_finish`? the modeled finish fires on ground moves in the box,
        // and the real one doesn't (finish_test.rs)
        e.walls = r
            .contacts
            .iter()
            .filter(|c| c.damage > 0.0 && c.tick <= e.touch + 6)
            .count();
    }
    let mut tsv =
        String::from("name\ttouch\tentry\tgap\ttouch_x\ttouch_z\tspeed\tfinish\twalls\tramp\n");
    for e in &ends {
        tsv += &format!(
            "{}\t{}\t{}\t{}\t{:.3}\t{:.3}\t{:.3}\t{}\t{}\t{}\n",
            e.name,
            e.touch,
            e.entry,
            e.gap,
            e.touch_x,
            e.touch_z,
            e.speed,
            e.finish.map_or("-".into(), |f| f.to_string()),
            e.walls,
            e.ramp
        );
    }
    std::fs::write(dir.join("runs/probe_ends.tsv"), tsv).map_err(|e| e.to_string())?;
    let mut by_gap = std::collections::BTreeMap::<usize, usize>::new();
    for e in ends.iter().filter(|e| clean(e)) {
        *by_gap.entry(e.gap).or_default() += 1;
    }
    println!(
        "{} endings flown; clean ones that finish, by gap: {by_gap:?}",
        ends.len()
    );

    // --write GAP:COUNT ...: that many clean endings per gap, spread over touch x
    let mut wrote = Vec::new();
    for w in args.iter().skip_while(|a| *a != "--write").skip(1) {
        let (g, n) = w.split_once(':').ok_or(format!("{w}: want GAP:COUNT"))?;
        let (g, n): (usize, usize) = (
            g.parse().map_err(|e| format!("{e}"))?,
            n.parse().map_err(|e| format!("{e}"))?,
        );
        let mut c: Vec<&End> = ends.iter().filter(|e| clean(e) && e.gap == g).collect();
        c.sort_by(|x, y| x.touch_x.total_cmp(&y.touch_x));
        for k in 0..n.min(c.len()) {
            let e = c[k * (c.len() - 1) / (n.max(2) - 1).max(1)];
            let mut t = e.traj.clone();
            t.header.source = format!(
                "probe: base {}, ending {}, touch {} ticks before the finish box",
                "probe_base", e.name, g
            );
            let out = dir.join(format!("runs/probe_{g}_{k}.traj.jsonl"));
            t.write(&out)?;
            wrote.push(format!(
                "{} ({}, touch x {:.2}, speed {:.2})",
                out.display(),
                e.name,
                e.touch_x,
                e.speed
            ));
        }
    }
    for w in wrote {
        println!("wrote {w}");
    }
    Ok(true)
}

fn main() -> ExitCode {
    match run() {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::from(1),
        Err(e) => {
            eprintln!("probe: {e}");
            ExitCode::from(2)
        }
    }
}
