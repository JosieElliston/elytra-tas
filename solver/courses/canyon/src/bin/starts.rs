//! Rotation-only, contact-relative Canyon startup repair.
//!
//! cargo run --release -p canyon --bin starts -- INPUT.{tas,traj.jsonl} OUTDIR [ITERS]
//! Preserves deliberate corner setup and starts from its clean launch, or the
//! first clean deployed state. Ramps contact-relative jump and lost-glide delays
//! down, optimizing rotations with numerical iLQR; no game actions are taken.

use etas::{
    course::{Bounds, Course},
    record::full_state,
    server::{self, Arrival, ServerEvent},
    solve::bounces::{fly, normal_flight, state_at},
    state::{FullState, keys_to_string},
    tape::Tape,
    trajectory::{Header, InputRow, Trajectory, from_tape},
};
use nalgebra::{SMatrix, SVector};
use port::{LocalPlayer, Vec3, tick};
use serde::Serialize;
use sim::{faithful::Faithful, state::Input};
use std::path::Path;
use world::World;

type X = SVector<f64, 6>;
type U = SVector<f64, 2>;
type UX = SMatrix<f64, 2, 6>;
type UU = SMatrix<f64, 2, 2>;
type R = SVector<f64, 10>;

fn x(p: &LocalPlayer) -> X {
    X::from_row_slice(&[
        p.position.x,
        p.position.y,
        p.position.z,
        p.delta_movement.x,
        p.delta_movement.y,
        p.delta_movement.z,
    ])
}
fn set_x(p: &mut LocalPlayer, v: X) {
    p.position = Vec3::new(v[0], v[1], v[2]);
    p.delta_movement = Vec3::new(v[3], v[4], v[5]);
}
fn unit(v: [f64; 3]) -> [f64; 3] {
    let n = v.iter().map(|a| a * a).sum::<f64>().sqrt().max(1e-9);
    v.map(|a| a / n)
}
fn position(p: &LocalPlayer) -> [f64; 3] {
    [p.position.x, p.position.y, p.position.z]
}
fn direction(p: &LocalPlayer) -> [f64; 3] {
    unit([p.delta_movement.x, p.delta_movement.y, p.delta_movement.z])
}

fn closest_on_segment(p: [f64; 3], a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    let delta: [f64; 3] = std::array::from_fn(|j| b[j] - a[j]);
    let len = delta.iter().map(|v| v * v).sum::<f64>();
    let t = if len > 1e-12 {
        (0..3).map(|j| (p[j] - a[j]) * delta[j]).sum::<f64>() / len
    } else {
        0.
    };
    std::array::from_fn(|j| a[j] + t.clamp(0., 1.) * delta[j])
}

#[derive(Clone, Serialize)]
struct Bounce {
    tick: usize,
    position: [f64; 3],
    direction: [f64; 3],
    jump_after: usize,
    off_after: Option<usize>,
    lost_ticks: usize,
}
#[derive(Clone, Copy, Default)]
struct Phase {
    bounce: usize,
    age: usize,
    armed: bool,
    landing_y: f64,
}
#[derive(Clone)]
struct Node {
    player: LocalPlayer,
    phase: Phase,
}
#[derive(Clone)]
struct Move {
    node: Node,
    input: InputRow,
    arrival: bool,
    residual: R,
}
#[derive(Clone)]
struct Rollout {
    nodes: Vec<Node>,
    moves: Vec<Move>,
    u: Vec<U>,
    cost: f64,
}

struct Repair<'a> {
    world: &'a World,
    bounds: &'a Bounds,
    guide: &'a Trajectory,
    from: usize,
    exit: usize,
    bounces: Vec<Bounce>,
    delays: Vec<usize>,
}

impl Repair<'_> {
    fn initial(&self) -> Node {
        Node {
            player: state_at(self.guide, self.from).to_player().unwrap(),
            phase: Phase::default(),
        }
    }
    fn outside(&self, p: &LocalPlayer) -> bool {
        !self.bounds.contains(position(p))
    }

    // Discrete state is carried by the real rollout. Local iLQR models linearize
    // position/velocity on the nominal branch; line search re-evaluates all branches.
    fn advance(&self, n: &Node, u: U, k: usize) -> Option<Move> {
        if !u.iter().all(|v| v.is_finite()) {
            return None;
        }
        let mut p = n.player.clone();
        let mut phase = n.phase;
        let spec = phase
            .bounce
            .checked_sub(1)
            .and_then(|i| self.bounces.get(i));
        let src = spec
            .map_or(self.from + k, |b| b.tick + phase.age)
            .min(self.exit - 1);
        let mut keys = self.guide.rows[src].input.tick_input().ok()?.keys;
        keys.shift = false;
        keys.jump = false;
        let mut arrival = false;
        if let Some(b) = spec {
            let delay = self.delays[phase.bounce - 1];
            if delay > 0 && b.off_after == Some(phase.age + 1) {
                server::apply(&mut p, &ServerEvent::GlideOff, self.world);
                arrival = true;
            }
            let off = b.off_after.unwrap_or(0);
            // A ground jump is always relative to contact; deployment is relative
            // to the synthetic glide-off. Zero lost ticks removes the off entirely.
            keys.jump = p.on_ground && phase.age + 1 >= b.jump_after;
            if delay > 0 && phase.age + 1 == off + delay && !p.on_ground {
                keys.jump = true;
            }
        }
        let input = InputRow {
            yaw: u[0].to_degrees(),
            pitch: u[1].to_degrees().clamp(-89., 89.),
            keys: keys_to_string(keys),
        };
        tick(&mut p, &input.tick_input().ok()?, self.world).ok()?;
        if !x(&p).iter().all(|v| v.is_finite()) {
            return None;
        }
        let landed = p.on_ground && !n.player.on_ground && (phase.bounce == 0 || phase.armed);
        if !p.on_ground && p.position.y > phase.landing_y + 0.2 {
            phase.armed = true;
        }
        let mut r = R::zeros();
        // Spatial guidance, independently within each flight leg. No penalty on
        // speed or elapsed time, and no fixed landing ticks.
        let lo = if phase.bounce == 0 {
            self.from
        } else {
            self.bounces
                .get(phase.bounce - 1)
                .or_else(|| self.bounces.last())
                .map_or(self.from, |b| b.tick)
        };
        let hi = self.bounces.get(phase.bounce).map_or(self.exit, |b| b.tick);
        let nearest = (lo..hi)
            .map(|t| {
                let a = state_at(self.guide, t).position;
                let b = state_at(self.guide, t + 1).position;
                closest_on_segment(position(&p), a, b)
            })
            .min_by(|a, b| {
                let d = |a: &[f64; 3]| {
                    (0..3)
                        .map(|j| (position(&p)[j] - a[j]).powi(2))
                        .sum::<f64>()
                };
                d(a).total_cmp(&d(b))
            })
            .unwrap_or(state_at(self.guide, hi).position);
        for j in 0..3 {
            r[j] = (position(&p)[j] - nearest[j]) / 8.;
        }
        if landed {
            if let Some(b) = self.bounces.get(phase.bounce) {
                for j in 0..3 {
                    r[j + 3] = (position(&p)[j] - b.position[j]) / 2.;
                    r[j + 6] = (direction(&n.player)[j] - b.direction[j]) * 2.;
                }
            } else {
                r[9] += 20.;
            }
            phase.bounce += 1;
            phase.age = 0;
            phase.armed = false;
            phase.landing_y = p.position.y;
        } else if phase.bounce > 0 {
            phase.age += 1;
        }
        // A clipped horizontal move supplies a continuous lost-movement penalty
        // inside its contact branch, alongside the spatial landing guides.
        if p.horizontal_collision {
            r[9] += 10.
                * ((n.player.delta_movement.x - p.delta_movement.x).powi(2)
                    + (n.player.delta_movement.z - p.delta_movement.z).powi(2))
                .sqrt();
        }
        Some(Move {
            node: Node { player: p, phase },
            input,
            arrival,
            residual: r,
        })
    }

    fn terminal(&self, n: &Node) -> R {
        let mut r = R::zeros();
        let target = state_at(self.guide, self.exit);
        for j in 0..3 {
            // Only a broad exit neighborhood: fitting the original crossing
            // would erase the very state variation this experiment needs.
            let d = position(&n.player)[j] - target.position[j];
            r[j] = d.signum() * (d.abs() - 8.).max(0.) / 4.;
        }
        r[6] = 20. * (n.phase.bounce as f64 - self.bounces.len() as f64);
        if !self.outside(&n.player) {
            r[7] = 10.;
        }
        if !n.player.fall_flying || n.player.on_ground {
            r[8] = 10.;
        }
        r
    }

    fn rollout(&self, u: &[U], feedback: Option<(&Rollout, &[U], &[UX], f64)>) -> Option<Rollout> {
        let mut nodes = vec![self.initial()];
        let mut moves = Vec::new();
        let mut controls = Vec::new();
        let mut cost = 0.;
        for k in 0..(u.len() + 20).min(self.exit - self.from + 80) {
            let base = &u[k.min(u.len() - 1)];
            let mut uk = *base;
            if let Some((old, steps, gains, alpha)) = feedback
                && k < steps.len()
            {
                uk += steps[k] * alpha + gains[k] * (x(&nodes[k].player) - x(&old.nodes[k].player));
            }
            uk[1] = uk[1].clamp(-89_f64.to_radians(), 89_f64.to_radians());
            let m = self.advance(&nodes[k], uk, k)?;
            cost += 0.5 * m.residual.norm_squared();
            let done = self.outside(&m.node.player);
            nodes.push(m.node.clone());
            moves.push(m);
            controls.push(uk);
            if done {
                break;
            }
        }
        cost += 0.5 * self.terminal(nodes.last()?).norm_squared();
        Some(Rollout {
            nodes,
            moves,
            u: controls,
            cost,
        })
    }

    fn solve(&self, seed: &[U], iters: usize) -> Option<Rollout> {
        let mut best = self.rollout(seed, None)?;
        let mut mu = 1e-2;
        for _ in 0..iters {
            let n = best.u.len();
            let end = best.nodes.last()?;
            let r = self.terminal(end);
            let mut c = SMatrix::<f64, 10, 6>::zeros();
            for j in 0..6 {
                let h = if j < 3 { 0.002 } else { 0.001 };
                let mut p = end.clone();
                let mut v = x(&p.player);
                v[j] += h;
                set_x(&mut p.player, v);
                c.set_column(j, &((self.terminal(&p) - r) / h));
            }
            let mut vx = c.transpose() * r;
            let mut vxx = c.transpose() * c;
            let mut steps = vec![U::zeros(); n];
            let mut gains = vec![UX::zeros(); n];
            let mut valid = true;
            for k in (0..n).rev() {
                let node = &best.nodes[k];
                let uk = best.u[k];
                let m = &best.moves[k];
                let mut f = SMatrix::<f64, 6, 8>::zeros();
                let mut c = SMatrix::<f64, 10, 8>::zeros();
                for j in 0..8 {
                    let h = if j < 3 {
                        0.002
                    } else if j < 6 {
                        0.001
                    } else {
                        0.003
                    };
                    let mut p = node.clone();
                    let mut v = x(&p.player);
                    let mut u = uk;
                    if j < 6 {
                        v[j] += h;
                        set_x(&mut p.player, v);
                    } else {
                        u[j - 6] += h;
                    }
                    let Some(plus) = self.advance(&p, u, k) else {
                        valid = false;
                        break;
                    };
                    // One-sided local derivatives avoid averaging opposite contact
                    // branches. The nonlinear line search decides whether to cross.
                    f.set_column(j, &((x(&plus.node.player) - x(&m.node.player)) / h));
                    c.set_column(j, &((plus.residual - m.residual) / h));
                }
                if !valid {
                    break;
                }
                let q = c.transpose() * m.residual + f.transpose() * vx;
                let qq = c.transpose() * c + f.transpose() * vxx * f;
                let qu = q.fixed_rows::<2>(6).into_owned();
                let qux = qq.fixed_view::<2, 6>(6, 0).into_owned();
                let quu = qq.fixed_view::<2, 2>(6, 6).into_owned() + UU::identity() * mu;
                let Some(chol) = quu.cholesky() else {
                    valid = false;
                    break;
                };
                let step = -chol.solve(&qu);
                let gain = -chol.solve(&qux);
                vx = q.fixed_rows::<6>(0).into_owned()
                    + gain.transpose() * qu
                    + qux.transpose() * step
                    + gain.transpose() * quu * step;
                vxx = qq.fixed_view::<6, 6>(0, 0).into_owned()
                    + gain.transpose() * qux
                    + qux.transpose() * gain
                    + gain.transpose() * quu * gain;
                vxx = (vxx + vxx.transpose()) * 0.5;
                steps[k] = step;
                gains[k] = gain;
            }
            let mut accepted = None;
            if valid {
                for ls in 0..12 {
                    if let Some(p) =
                        self.rollout(&best.u, Some((&best, &steps, &gains, 0.5_f64.powi(ls))))
                        && p.cost < best.cost - 1e-9
                    {
                        accepted = Some(p);
                        break;
                    }
                }
            }
            if let Some(p) = accepted {
                best = p;
                mu = (mu * 0.5).max(1e-6);
            } else {
                mu *= 10.;
                if mu > 1e8 {
                    break;
                }
            }
        }
        Some(best)
    }
}

fn json(path: &Path, v: &impl Serialize) -> Result<(), String> {
    std::fs::write(
        path,
        serde_json::to_vec_pretty(v).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())
}

fn main() {
    if let Err(e) = run() {
        eprintln!("{e}");
        std::process::exit(1);
    }
}
fn run() -> Result<(), String> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    if args.len() < 2 || args.len() > 3 {
        return Err("usage: starts INPUT.{tas,traj.jsonl} OUTDIR [ITERS]".into());
    }
    let root = Path::new(env!("CARGO_MANIFEST_DIR"));
    let (course, world) = Course::load(&root.join("course.json"))?;
    let input = Path::new(&args[0]);
    let dir = Path::new(&args[1]);
    std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    json(
        &dir.join("augmented.json"),
        &Vec::<serde_json::Value>::new(),
    )?;
    json(&dir.join("summary.json"), &Vec::<serde_json::Value>::new())?;
    let rec = if input.extension().is_some_and(|s| s == "tas") {
        let mut tape = Tape::read(input)?;
        let changed = etas::record::refit(&mut tape, &world);
        eprintln!("refitted {changed} input rows against the world");
        let (rec, err) = from_tape(&tape, &world, Some(&course), &input.display().to_string());
        if let Some(e) = err {
            return Err(format!("recording failed: {e:?}"));
        }
        let max_error = rec
            .rows
            .iter()
            .zip(&tape.rows)
            .map(|(a, b)| {
                (0..3)
                    .map(|j| (a.state.position[j] - b.pos[j]).abs())
                    .fold(0_f64, f64::max)
            })
            .fold(0_f64, f64::max);
        if max_error > 0.002 {
            return Err(format!(
                "input tape does not reproduce the recorded startup ({max_error:.6} blocks)"
            ));
        }
        rec
    } else {
        Trajectory::read(input)?
    };
    let bounds = &course
        .regions
        .get("start_area")
        .ok_or("missing start area")?
        .working;
    let exit = (1..=rec.rows.len())
        .find(|&t| {
            bounds.contains(state_at(&rec, t - 1).position)
                && !bounds.contains(state_at(&rec, t).position)
        })
        .ok_or("no startbox exit")?;
    let mut from = (1..exit)
        .find(|&t| normal_flight(state_at(&rec, t)) && normal_flight(state_at(&rec, t + 1)))
        .ok_or("no clean deployed state")?;
    // A deliberate corner alignment is a setup, not an ebounce failure. Once
    // several consecutive poses settle there, preserve that setup and launch.
    let alignment = (from + 3..exit).rfind(|&t| {
        (t - 3..=t).all(|k| {
            let a = state_at(&rec, k).position;
            let b = state_at(&rec, k - 1).position;
            (0..3).map(|j| (a[j] - b[j]).powi(2)).sum::<f64>() < 1e-8
        })
    });
    if let Some(t) = alignment {
        from = (t + 1..exit)
            .find(|&k| normal_flight(state_at(&rec, k)) && normal_flight(state_at(&rec, k + 1)))
            .ok_or("no clean launch after corner alignment")?;
    }
    let mut contacts = Vec::new();
    for t in from + 1..exit {
        let s = state_at(&rec, t);
        let p = state_at(&rec, t - 1);
        if !s.on_ground || p.on_ground {
            continue;
        }
        if let Some(&last) = contacts.last() {
            let base = state_at(&rec, last).position;
            if !(last + 1..t).any(|k| state_at(&rec, k).position[1] > base[1] + 0.2) {
                continue;
            }
        }
        contacts.push(t);
    }
    let mut bounces = Vec::new();
    for (i, &t) in contacts.iter().enumerate() {
        let s = state_at(&rec, t);
        let p = state_at(&rec, t - 1);
        let next = contacts.get(i + 1).copied().unwrap_or(exit);
        let off = rec
            .arrivals
            .iter()
            .find(|a| a.tick > t && a.tick < next && a.event == ServerEvent::GlideOff)
            .map(|a| a.tick);
        let redeploy = off.and_then(|off| (off..next).find(|&k| state_at(&rec, k).fall_flying));
        let jump = (t + 1..=next)
            .find(|&k| {
                state_at(&rec, k - 1).on_ground
                    && state_at(&rec, k).position[1] > state_at(&rec, k - 1).position[1] + 0.05
            })
            .map_or(1, |k| k - t);
        bounces.push(Bounce {
            tick: t,
            position: s.position,
            direction: unit(p.delta_movement),
            jump_after: jump,
            off_after: off.map(|k| k - t),
            lost_ticks: off.zip(redeploy).map_or(0, |(a, b)| b - a),
        });
    }
    if rec
        .arrivals
        .iter()
        .any(|a| a.tick > from && a.tick <= exit && a.event != ServerEvent::GlideOff)
    {
        return Err(
            "startup contains a velocity or teleport event; reconstruct it before repair".into(),
        );
    }
    let iters = args
        .get(2)
        .map_or(Ok(60), |s| s.parse::<usize>())
        .map_err(|e| e.to_string())?;
    let delays: Vec<_> = bounces.iter().map(|b| b.lost_ticks).collect();
    let mut pb = Repair {
        world: &world,
        bounds,
        guide: &rec,
        from,
        exit,
        bounces,
        delays,
    };
    json(
        &dir.join("method.json"),
        &serde_json::json!({"source":args[0],"from":from,"preserved_corner_alignment":alignment,"exit":exit,"bounces":pb.bounces,"iters":iters,"note":"Conditional on the recorded deployed full state; rotation-only contact-relative repair, soft landing position and direction guides, broad exit neighborhood, no crossing direction or speed target."}),
    )?;
    let mut seed: Vec<_> = rec.rows[from..exit]
        .iter()
        .map(|r| U::new(r.input.yaw.to_radians(), r.input.pitch.to_radians()))
        .collect();
    seed.extend(std::iter::repeat_n(*seed.last().unwrap(), 40));
    let mut stages = Vec::new();
    let mut augmented = Vec::new();
    // Fit the event-driven baseline before ramping one lost interval down at a time.
    let mut jumps: Vec<_> = pb.bounces.iter().map(|b| b.jump_after).collect();
    let mut lost = pb.delays.clone();
    let mut schedules = vec![(lost.clone(), jumps.clone())];
    for i in 0..lost.len() {
        while jumps[i] > 1 {
            jumps[i] -= 1;
            schedules.push((lost.clone(), jumps.clone()));
        }
        while lost[i] > 0 {
            lost[i] -= 1;
            schedules.push((lost.clone(), jumps.clone()));
        }
    }
    for (stage, (delays, jumps)) in schedules.into_iter().enumerate() {
        pb.delays = delays.clone();
        for (b, j) in pb.bounces.iter_mut().zip(&jumps) {
            b.jump_after = *j;
        }
        let initial_cost = pb.rollout(&seed, None).map(|p| p.cost);
        let Some(p) = pb.solve(&seed, iters) else {
            return Err(format!("stage {stage}: unsupported rollout"));
        };
        let end = &p.nodes.last().unwrap().player;
        let non_gliding = p
            .moves
            .iter()
            .filter(|m| !m.node.player.fall_flying)
            .count();
        let valid = non_gliding == delays.iter().sum::<usize>()
            && pb.outside(end)
            && end.fall_flying
            && !end.on_ground
            && end.delta_movement.x > 0.3
            && p.nodes.last().unwrap().phase.bounce == pb.bounces.len()
            && p.moves.iter().all(|m| !m.node.player.horizontal_collision);
        let mut inputs: Vec<_> = rec.rows[..from].iter().map(|r| r.input.clone()).collect();
        inputs.extend(p.moves.iter().map(|m| m.input.clone()));
        let mut arrivals: Vec<_> = rec
            .arrivals
            .iter()
            .filter(|a| a.tick <= from)
            .copied()
            .collect();
        arrivals.extend(
            p.moves
                .iter()
                .enumerate()
                .filter(|(_, m)| m.arrival)
                .map(|(i, _)| Arrival {
                    tick: from + i + 1,
                    event: ServerEvent::GlideOff,
                }),
        );
        let (traj, stopped) = fly(
            &rec.initial,
            &inputs,
            &arrivals,
            &world,
            Header::new(Some(&course), "canyon_start_repair", &args[0]),
        );
        let expected = FullState::from(end);
        let port_exact = stopped.is_none() && traj.rows.last().is_some_and(|r| r.state == expected);
        let faithful_exact = faithful_check(&traj, &world)?;
        let row = serde_json::json!({"stage":stage,"delays":delays,"jump_after":jumps,"non_gliding_ticks":non_gliding,"initial_cost":initial_cost,"cost":p.cost,"valid":valid&&port_exact&&faithful_exact,"outside":pb.outside(end),"landings":p.nodes.last().unwrap().phase.bounce,"horizontal_contacts":p.moves.iter().filter(|m|m.node.player.horizontal_collision).count(),"port_exact":port_exact,"faithful_exact":faithful_exact,"crossing":x(end).as_slice()});
        println!("{row}");
        stages.push(row);
        traj.write(&dir.join(format!("stage_{stage:03}.traj.jsonl")))?;
        json(&dir.join("summary.json"), &stages)?;
        if valid && port_exact && faithful_exact {
            augmented.push(serde_json::json!({"id":format!("{}:repair:{stage}",args[0]),"state":x(end).as_slice(),"yaw":end.y_rot,"pitch":end.x_rot,"provenance":"contact_relative_rotation_repair","delays":delays,"jump_after":jumps,"trajectory":dir.join(format!("stage_{stage:03}.traj.jsonl")),"full_state":expected}));
            json(&dir.join("augmented.json"), &augmented)?;
        }
        // A rejected ramp never becomes a seed for the next schedule.
        if !valid || !port_exact || !faithful_exact {
            return Err(format!(
                "stage {stage} rejected; retained {} accepted crossing samples in {}",
                augmented.len(),
                dir.display()
            ));
        }
        seed = p.u;
        seed.extend(std::iter::repeat_n(*seed.last().unwrap(), 40));
    }
    Ok(())
}

fn faithful_check(traj: &Trajectory, world: &World) -> Result<bool, String> {
    let mut s = full_state(&traj.initial.to_player()?);
    for row in &traj.rows {
        for a in traj.arrivals.iter().filter(|a| a.tick == row.t) {
            match a.event {
                ServerEvent::GlideOff => {
                    let pose = Faithful
                        .server_pose(world, &s)
                        .map_err(|e| format!("{e:?}"))?;
                    s.apply_glide_off(pose);
                }
                _ => return Ok(false),
            }
        }
        let ti = row.input.tick_input()?;
        let k = ti.keys;
        let keys = sim::state::Keys {
            forward: k.forward,
            backward: k.backward,
            left: k.left,
            right: k.right,
            jump: k.jump,
            sneak: k.shift,
            sprint: k.sprint,
        };
        let Ok(next) = Faithful.step_full(
            world,
            &s,
            &Input {
                yaw: ti.y_rot,
                pitch: ti.x_rot,
            },
            keys,
        ) else {
            return Ok(false);
        };
        s = next.state;
        if s != full_state(&row.state.to_player()?) {
            return Ok(false);
        }
    }
    Ok(true)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fixture() -> (Course, World, Trajectory) {
        let root = Path::new(env!("CARGO_MANIFEST_DIR"));
        let (course, world) = Course::load(&root.join("course.json")).unwrap();
        let tape = Tape::read(&root.join("deftenvy_18.34.tas")).unwrap();
        let (rec, err) = from_tape(&tape, &world, Some(&course), "test");
        assert!(err.is_none());
        (course, world, rec)
    }

    fn problem<'a>(
        course: &'a Course,
        world: &'a World,
        rec: &'a Trajectory,
        delay: usize,
    ) -> Repair<'a> {
        let bounds = &course.regions["start_area"].working;
        let from = (1..rec.rows.len())
            .find(|&t| normal_flight(state_at(rec, t)))
            .unwrap();
        let exit = (from + 1..rec.rows.len())
            .find(|&t| !bounds.contains(state_at(rec, t).position))
            .unwrap();
        let contact = (from + 1..exit)
            .find(|&t| state_at(rec, t).on_ground && !state_at(rec, t - 1).on_ground)
            .unwrap();
        Repair {
            world,
            bounds,
            guide: rec,
            from,
            exit,
            bounces: vec![Bounce {
                tick: contact,
                position: state_at(rec, contact).position,
                direction: unit(state_at(rec, contact - 1).delta_movement),
                jump_after: 1,
                off_after: Some(3),
                lost_ticks: delay,
            }],
            delays: vec![delay],
        }
    }

    fn controls(pb: &Repair<'_>) -> Vec<U> {
        pb.guide.rows[pb.from..pb.exit]
            .iter()
            .map(|r| U::new(r.input.yaw.to_radians(), r.input.pitch.to_radians()))
            .collect()
    }

    #[test]
    fn spatial_guide_does_not_pin_recorded_tick_positions() {
        assert_eq!(
            closest_on_segment([0.75, 0., 0.], [0., 0., 0.], [1., 0., 0.]),
            [0.75, 0., 0.]
        );
    }

    #[test]
    fn perfect_bounce_matches_recorded_startup() {
        let (course, world, rec) = fixture();
        let pb = problem(&course, &world, &rec, 0);
        let p = pb.rollout(&controls(&pb), None).unwrap();
        assert_eq!(
            FullState::from(&p.nodes.last().unwrap().player),
            *state_at(&rec, pb.exit)
        );
        assert!(!p.moves.iter().any(|m| m.arrival));
        let landing = p
            .moves
            .iter()
            .position(|m| m.node.player.on_ground)
            .unwrap();
        assert!(p.moves[landing + 1].input.keys.contains('J'));
    }

    #[test]
    fn unexpected_landing_with_no_reference_bounces_is_rejected_without_panicking() {
        let (course, world, rec) = fixture();
        let mut pb = problem(&course, &world, &rec, 0);
        pb.bounces.clear();
        pb.delays.clear();
        let p = pb.rollout(&controls(&pb), None).unwrap();
        assert!(p.nodes.last().unwrap().phase.bounce > 0);
        assert!(p.cost.is_finite());
    }

    #[test]
    fn ground_jump_delay_is_relative_to_contact() {
        let (course, world, rec) = fixture();
        let mut pb = problem(&course, &world, &rec, 0);
        pb.bounces[0].jump_after = 3;
        let p = pb.rollout(&controls(&pb), None).unwrap();
        let landing = p
            .moves
            .iter()
            .position(|m| m.node.player.on_ground)
            .unwrap();
        assert!(!p.moves[landing + 1].input.keys.contains('J'));
        assert!(!p.moves[landing + 2].input.keys.contains('J'));
        assert!(p.moves[landing + 3].input.keys.contains('J'));
    }

    #[test]
    fn glide_loss_is_relative_to_actual_contact() {
        let (course, world, rec) = fixture();
        let pb = problem(&course, &world, &rec, 2);
        let seed = controls(&pb);
        let original = pb.rollout(&seed, None).unwrap();
        let first = original
            .moves
            .iter()
            .position(|m| m.node.player.on_ground)
            .unwrap();
        let mut shifted = false;
        for degrees in [-120_f64, -100., -80., -60., 20.] {
            let mut seed = seed.clone();
            for u in &mut seed[..first] {
                u[1] += degrees.to_radians();
            }
            let Some(p) = pb.rollout(&seed, None) else {
                continue;
            };
            let Some(landing) = p.moves.iter().position(|m| m.node.player.on_ground) else {
                continue;
            };
            if landing + 5 >= p.moves.len() {
                continue;
            }
            assert!(p.moves[landing + 3].arrival);
            assert!(!p.moves[landing + 3].node.player.fall_flying);
            assert!(!p.moves[landing + 4].node.player.fall_flying);
            assert!(p.moves[landing + 5].node.player.fall_flying);
            shifted |= landing != first;
        }
        assert!(shifted, "test must move the contact to a different tick");
    }

    #[test]
    fn terminal_guide_does_not_target_speed() {
        let (course, world, rec) = fixture();
        let pb = problem(&course, &world, &rec, 0);
        let p = pb.rollout(&controls(&pb), None).unwrap();
        let mut n = p.nodes.last().unwrap().clone();
        let before = pb.terminal(&n);
        n.player.delta_movement = n.player.delta_movement.scale(2.);
        assert!((pb.terminal(&n) - before).norm() < 1e-12);
    }
}
