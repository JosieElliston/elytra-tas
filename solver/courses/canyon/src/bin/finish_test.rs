//! Plans for `/etas queue` that test what fires canyon's finish after a ground touch.
//!
//! The question: probe c000 (2026-11-07 04:36 EST) touched the y -9 floor 1 tick short of
//! the finish box, slid into the box and against the x 494 wall at z 49, and made
//! block-changing moves from inside the box on the ground. It got neither "Course
//! complete!" nor a kill, and a jump from where it stood finished it. In the logger's
//! recorded ground-touch finishes, the chat follows the one move the client sends with
//! onGround false right after the glide-off.
//!
//! Each plan flies c000's lines (`runs/plans/c000_g1_0.tas`, flown on the plan to its
//! glide-off) to the touch at tick [`TOUCH`]. It then branches on the glide-off at every
//! tick from `TOUCH + 1` to `TOUCH + LAG`, and each child runs one sequence of separate
//! actions from the tick the glide-off arrives. The first action that brings "Course
//! complete!" names what fires the finish.
//!
//! `cargo run --release -p canyon --bin finish_test -- SEQ...` writes
//! `runs/plans/finish_SEQ.tas` for each sequence named (see [`sequence`]).

use std::path::Path;
use std::process::ExitCode;

use etas::course::Course;
use etas::plan::{PathTape, Plan, branched};
use etas::server::{Arrival, ServerEvent};
use etas::tape::{Tape, TapeRow};
use etas::trajectory::from_tape;
use etas::verify::{Plan as VPlan, verify};
use world::World;

/// c000's touch: on the floor at x 491.30, z 48.94 after this tick.
const TOUCH: usize = 401;
/// Ticks from the touch to the glide-off's arrival: 3-4 at normal ping (c000's came
/// before line 405), 5-6 for Luna.
const LAG: usize = 8;
/// Yaws facing +z (south) and -z (north).
const SOUTH: f32 = 0.0;
const NORTH: f32 = 180.0;
/// Yaw facing -x (west).
const WEST: f32 = 90.0;

/// One step of a sequence: `n` ticks of `keys` at `yaw`, pitch 0.
#[derive(Clone, Copy)]
struct Step {
    n: usize,
    yaw: f32,
    keys: &'static str,
}

const fn s(n: usize, yaw: f32, keys: &'static str) -> Step {
    Step { n, yaw, keys }
}

/// The sequences, by name. After each action comes a rest long enough for the chat to
/// come back (it took 2-5 ticks in the recorded finishes) before the next. From where c000
/// stood (x 493.7, z 49.1), 8 ticks of walking cross the z 50 line on the floor.
fn sequence(name: &str) -> Option<Vec<Step>> {
    Some(match name {
        // stand through the glide-off, walk south across z 50 on the floor, walk back north
        // across it, jump
        "walk" => vec![
            s(30, SOUTH, "-"),
            s(8, SOUTH, "W"),
            s(30, SOUTH, "-"),
            s(8, NORTH, "W"),
            s(30, NORTH, "-"),
            s(1, NORTH, "J"),
            s(40, NORTH, "-"),
        ],
        // stand through the glide-off, jump
        "jump" => vec![s(30, SOUTH, "-"), s(1, SOUTH, "J"), s(40, SOUTH, "-")],
        // walk south across z 50 N ticks after the glide-off (crossing about 5 ticks into
        // the walk), back north, jump: does the finish ignore moves for a while after it?
        w if w.starts_with('w') && w[1..].parse::<usize>().is_ok() => {
            let n: usize = w[1..].parse().ok()?;
            vec![
                s(n, SOUTH, "-"),
                s(8, SOUTH, "W"),
                s(30, SOUTH, "-"),
                s(8, NORTH, "W"),
                s(30, NORTH, "-"),
                s(1, NORTH, "J"),
                s(40, NORTH, "-"),
            ]
        }
        // from x 493.7 at z 49.1, walk west across x 493, then x 492: where is the finish's
        // west face at z 49? (moves from x 492.14 and 492.98 there didn't fire)
        "west" => vec![
            s(10, WEST, "-"),
            s(10, WEST, "W"),
            s(30, WEST, "-"),
            s(1, WEST, "J"),
            s(40, WEST, "-"),
        ],
        // along x 493.7, walk north across z 49, then z 48, to the wall at z 47.3
        "north" => vec![
            s(10, NORTH, "-"),
            s(14, NORTH, "W"),
            s(30, NORTH, "-"),
            s(1, NORTH, "J"),
            s(40, NORTH, "-"),
        ],
        _ => return None,
    })
}

/// Flown with port, with the first tick of a damaging wall hit.
fn fly(
    world: &World,
    course: &Course,
    head: &Tape,
    rows: Vec<TapeRow>,
    arrivals: Vec<Arrival>,
) -> Result<(Tape, Option<usize>), String> {
    let mut t = head.clone();
    t.rows = rows;
    t.arrivals = arrivals;
    let (traj, err) = from_tape(&t, world, Some(course), "finish_test");
    if let Some((tk, u)) = err {
        return Err(format!("port stops at tick {tk}: {u:?}"));
    }
    let hit = verify(course, world, VPlan::Trajectory(&traj))
        .contacts
        .iter()
        .find(|c| c.damage > 0.0)
        .map(|c| c.tick);
    let mut out = traj.to_tape();
    out.header = head.header.clone();
    out.arrivals.clear();
    Ok((out, hit))
}

fn row(t: usize, yaw: f32, keys: &str) -> TapeRow {
    TapeRow {
        t,
        yaw,
        pitch: 0.0,
        keys: keys.into(),
        pos: [0.0; 3],
        ground: false,
    }
}

fn run() -> Result<(), String> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let (course, world) = Course::load(&dir.join("course.json"))?;
    let fin = &course.regions["finish"];
    let base = Plan::read(&dir.join("runs/plans/c000_g1_0.tas"))?;
    let mut head = base.tape.clone();
    head.rows.clear();
    head.header.retain(|(k, _)| {
        !matches!(
            k.as_str(),
            "glide_mismatch" | "start_tick" | "source" | "ticks" | "format"
        )
    });
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() {
        return Err("name a sequence: walk, jump, wN, west, north".into());
    }
    // c000's own lines, flown again: they must reproduce the plan's poses
    let (again, hit) = fly(
        &world,
        &course,
        &head,
        base.tape.rows[..TOUCH + LAG].to_vec(),
        vec![],
    )?;
    let off = again
        .rows
        .iter()
        .zip(&base.tape.rows)
        .map(|(a, b)| {
            (0..3)
                .map(|k| (a.pos[k] - b.pos[k]).abs())
                .fold(0.0, f64::max)
        })
        .fold(0.0, f64::max);
    println!(
        "c000's lines to {}: {off:.1e} off the plan; damaging hit at {hit:?}",
        TOUCH + LAG
    );
    let c000_hit = hit;
    let p = again.rows[TOUCH - 1].pos;
    if !again.rows[TOUCH - 1].ground || fin.contains(p) {
        return Err(format!("tick {TOUCH} isn't a touch outside the box: {p:?}"));
    }
    for name in &args {
        let seq = sequence(name).ok_or(format!("{name}: no such sequence"))?;
        let mut paths = Vec::new();
        for g in TOUCH + 1..=TOUCH + LAG {
            let mut rows: Vec<TapeRow> = base.tape.rows[..g - 1].to_vec();
            let mut t = g;
            for st in &seq {
                for _ in 0..st.n {
                    rows.push(row(t, st.yaw, st.keys));
                    t += 1;
                }
            }
            let off = vec![Arrival {
                tick: g,
                event: ServerEvent::GlideOff,
            }];
            let (tape, hit) = fly(&world, &course, &head, rows, off.clone())?;
            // c000's own bump into the x 494 wall at 404 (5 damage, survived) is allowed
            if hit.is_some_and(|h| Some(h) != c000_hit) {
                return Err(format!(
                    "{name}, glide-off before {g}: a damaging wall hit at tick {hit:?}"
                ));
            }
            let left = tape.rows[g - 1..].iter().find(|r| !fin.contains(r.pos));
            let zs: Vec<String> = tape.rows[g - 1..]
                .iter()
                .step_by(10)
                .map(|r| format!("{:.2}", r.pos[2]))
                .collect();
            println!(
                "  {name}, glide-off before {g}: ends at {:.3} {:.3} {:.3}{}; z every 10 ticks {}",
                tape.rows.last().unwrap().pos[0],
                tape.rows.last().unwrap().pos[1],
                tape.rows.last().unwrap().pos[2],
                left.map_or(String::new(), |r| format!(
                    " (leaves the box at tick {})",
                    r.t
                )),
                zs.join(" ")
            );
            paths.push(PathTape {
                rows: tape.rows,
                arrivals: off,
            });
        }
        // no glide-off yet: c000's lines to the last branch tick
        paths.push(PathTape {
            rows: again.rows.clone(),
            arrivals: vec![],
        });
        let mut h = head.clone();
        h.header
            .insert(0, ("format".into(), etas::plan::FORMAT.into()));
        h.set(
            "source",
            format!(
                "finish_test {name}: c000_g1_0's lines to its touch outside the finish at {TOUCH}, \
                 then on the glide-off (branches at {}..={}) the {name} sequence",
                TOUCH + 1,
                TOUCH + LAG
            ),
        );
        let plan = branched(&h, base.reacts.clone(), &paths)?;
        let text = plan.write();
        Plan::parse(&text)?;
        let out = dir.join(format!("runs/plans/finish_{name}.tas"));
        std::fs::write(&out, text).map_err(|e| e.to_string())?;
        println!("wrote {}", out.display());
    }
    Ok(())
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("finish_test: {e}");
            ExitCode::from(2)
        }
    }
}
