//! Backward continuation: freeze a shrinking prefix, optimize only its clean tail.
//! cargo run --release -p speedchecker --bin suffix_optimize [INDEX ...]
//! ETAS_SUFFIX_TRIALS controls exact-port trials per stage (default 2400).
//! ETAS_SUFFIX_MU defaults to 1e-4 ticks per l2:2 pitch-curvature unit; 0 reproduces
//! the time-only objective. Yaw has no regularization term.
use etas::{
    course::{Course, Observed, Region},
    solve::{
        bounces::{flight, normal_flight, state_at},
        ddp::{Goal, Opts, Problem, control, lead_of},
        refly::repair,
        walls::Walls,
    },
    state::{FullState, keys_to_string},
    trajectory::{InputRow, Row, Trajectory},
    verify::{GLIDE_OFF_NATURAL, Plan, Report, verify},
};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};
use std::{path::Path, time::Instant};
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
struct Score {
    ticks: usize,
    secant_ticks: f64,
    finish: usize,
    #[serde(default)]
    timer: usize,
    #[serde(default)]
    pitch_curvature: f64,
    #[serde(default)]
    pitch_d2_rms: f64,
    #[serde(default)]
    pitch_reversals: usize,
}
impl Score {
    fn objective(self) -> f64 {
        self.ticks as f64 + mu() * self.pitch_curvature
    }
    fn better(self, b: Self) -> bool {
        // Once priced, verifying sub-microsecond changes to the score dominates
        // the search. A 1e-5-tick objective tolerance is 0.1 raw curvature units
        // at mu=1e-4; it leaves the large smoothing/retiming moves untouched.
        let tol = if mu() > 0. { 1e-5 } else { 1e-9 };
        self.objective() < b.objective() - tol
            || ((self.objective() - b.objective()).abs() <= 1e-9
                && self.objective() <= b.objective()
                && self.secant_ticks < b.secant_ticks - 1e-7)
    }
}
fn mu() -> f64 {
    static MU: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
    *MU.get_or_init(|| {
        let v = std::env::var("ETAS_SUFFIX_MU")
            .ok()
            .map(|v| v.parse::<f64>().expect("ETAS_SUFFIX_MU"))
            .unwrap_or(1e-4);
        assert!(
            v.is_finite() && v >= 0.,
            "ETAS_SUFFIX_MU must be finite and nonnegative"
        );
        v
    })
}
fn output_dir(dir: &Path) -> std::path::PathBuf {
    std::env::var("ETAS_SUFFIX_OUTPUT")
        .map(|s| dir.join(s))
        .unwrap_or_else(|_| {
            dir.join(if mu() > 0. {
                "runs/suffix_regularized"
            } else {
                "runs/suffix_optimize"
            })
        })
}
/// Elytrasim's l2:2 price: sum (p[t+1]-2p[t]+p[t-1])^2 / 4, in degrees.
/// Only clean-suffix pitch is charged. Yaw and the frozen setup are unpriced.
fn measured(t: &Trajectory, c: &Course, clean: usize) -> Option<Score> {
    let mut s = crossing(t, c)?;
    let (cost, rms, reversals) = pitch_stats(t.rows[clean..s.finish].iter().map(|r| &r.input));
    s.pitch_curvature = cost;
    s.pitch_d2_rms = rms;
    s.pitch_reversals = reversals;
    Some(s)
}
fn pitch_stats<'a>(inputs: impl Iterator<Item = &'a InputRow>) -> (f64, f64, usize) {
    let p: Vec<_> = inputs.map(|r| r.pitch).collect();
    let squares: f64 = p
        .windows(3)
        .map(|w| (w[2] - 2. * w[1] + w[0]).powi(2))
        .sum();
    let rms = (squares / (p.len().saturating_sub(2).max(1)) as f64).sqrt();
    let reversals = p
        .windows(3)
        .filter(|w| {
            let a = w[1] - w[0];
            let b = w[2] - w[1];
            a * b < 0. && a.abs() > 2. && b.abs() > 2.
        })
        .count();
    (squares / 4., rms, reversals)
}
fn observed(s: &FullState) -> Observed {
    Observed {
        pos: s.position,
        on_ground: s.on_ground,
        fall_flying: s.fall_flying,
    }
}
fn crossing(t: &Trajectory, c: &Course) -> Option<Score> {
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
    // Replay extraction can include the previous attempt's pose before reset.
    // A checkpoint teleport resets the course clock; never time that old pose.
    let start = c.region("start_area").ok()?;
    let reset = t
        .arrivals
        .iter()
        .filter(|a| {
            matches!(a.event,
        etas::server::ServerEvent::Teleport{pos} if start.contains(pos))
        })
        .map(|a| a.tick)
        .max()
        .unwrap_or(0);
    let (a, sa) = first(&c.rules.timer_start, reset + 1, start, false)?;
    let (b, sb) = first(&c.rules.finish, a + 1, c.region("finish").ok()?, true)?;
    Some(Score {
        ticks: b - a,
        secant_ticks: sb - sa,
        finish: b,
        timer: a,
        ..Score::default()
    })
}
fn score(r: &Report, t: &Trajectory, c: &Course, clean: usize) -> Option<Score> {
    r.finish_tick()?;
    measured(t, c, clean)
}
fn perfect(r: &Report, clean: usize) -> bool {
    r.bounces
        .iter()
        .filter(|b| b.landing >= clean && b.landing < r.finish_tick().unwrap_or(usize::MAX))
        .all(|b| {
            b.jump == Some(b.landing + 1)
                && GLIDE_OFF_NATURAL
                    .iter()
                    .all(|d| b.rescuable.contains(&(b.landing + d)))
        })
}
fn rollout(
    base: &Trajectory,
    freeze: usize,
    u: &[InputRow],
    c: &Course,
    w: &world::World,
) -> Option<Trajectory> {
    let mut p = state_at(base, freeze).to_player().ok()?;
    let mut rows = base.rows[..freeze].to_vec();
    let mut timer = false;
    for k in 1..=freeze {
        if c.fires(
            &c.rules.timer_start,
            &observed(state_at(base, k - 1)),
            &observed(state_at(base, k)),
        ) {
            timer = true;
        }
    }
    for input in u {
        let before = FullState::from(&p);
        let mut ti = input.tick_input().ok()?;
        // Perfect bounce policy follows actual landings, never the recording's schedule.
        ti.keys.jump = p.on_ground && p.fall_flying;
        // A rescued glide-off must not start a sprint absent on the ideal path.
        if !p.sprinting {
            ti.keys.sprint = false;
        }
        port::tick(&mut p, &ti, w).ok()?;
        if !p.fall_flying {
            return None;
        }
        let state = FullState::from(&p);
        let prev = observed(&before);
        let cur = observed(&state);
        let finish = timer && c.fires(&c.rules.finish, &prev, &cur);
        if !timer && c.fires(&c.rules.timer_start, &prev, &cur) {
            timer = true;
        }
        if p.on_ground
            && !c.ground_allowed(state.position)
            && !c.region("finish").ok()?.contains(state.position)
            && !finish
        {
            return None;
        }
        let t = rows.len() + 1;
        rows.push(Row {
            t,
            input: InputRow {
                yaw: ti.y_rot as f64,
                pitch: ti.x_rot as f64,
                keys: keys_to_string(ti.keys),
            },
            state,
        });
        if finish {
            let mut header = base.header.clone();
            header.objective = if mu() > 0. {
                "min_time_plus_pitch_curvature"
            } else {
                "min_time_clean_suffix_backward_continuation"
            }
            .into();
            return Some(Trajectory {
                header,
                initial: base.initial.clone(),
                arrivals: base.arrivals.clone(),
                rows,
            });
        }
    }
    None
}
fn accept(
    candidate: Trajectory,
    best: &mut Trajectory,
    bscore: &mut Score,
    clean: usize,
    c: &Course,
    w: &world::World,
) -> bool {
    let Some(fast) = measured(&candidate, c, clean) else {
        return false;
    };
    if !fast.better(*bscore) {
        return false;
    }
    let r = verify(c, w, Plan::Trajectory(&candidate));
    let Some(s) = score(&r, &candidate, c, clean) else {
        return false;
    };
    if r.ok()
        && perfect(&r, clean)
        && s.better(*bscore)
        && !r
            .contacts
            .iter()
            .any(|k| k.tick > clean && k.before_finish && k.damage > 0.)
    {
        *best = candidate;
        *bscore = s;
        true
    } else {
        false
    }
}
fn ddp(
    best: &mut Trajectory,
    bscore: &mut Score,
    a: usize,
    clean: usize,
    c: &Course,
    w: &world::World,
) -> bool {
    if !normal_flight(state_at(best, a))
        || best.rows[a..bscore.finish]
            .iter()
            .any(|r| r.state.on_ground)
    {
        return false;
    }
    let pts: Vec<_> = best.rows[a..].iter().map(|r| r.state.position).collect();
    let walls = Walls::around(w, &pts, 5., 2.);
    let f = &c.region("finish").unwrap().working;
    let pb = Problem {
        kernel: sim::generic::Generic::default(),
        walls: &walls,
        x0: flight(state_at(best, a)),
        goal: Goal::Gate {
            normal: [0., 0., 1.],
            at: f.min[2].unwrap(),
            cap: bscore.finish - a + 50,
            lo: [f.min[0].unwrap(), f.min[1].unwrap(), f64::NEG_INFINITY],
            hi: f.max.map(|v| v.unwrap_or(f64::INFINITY)),
        },
        opts: Opts {
            margin: 0.02,
            server: true,
            tol: 1e-5,
            stages: 6,
            iters: 40,
            ..Opts::default()
        },
    };
    let u: Vec<_> = (a..bscore.finish)
        .map(|k| {
            control(
                lead_of(&flight(state_at(best, k)), best.rows[k].input.yaw),
                best.rows[k].input.pitch,
            )
        })
        .collect();
    let solved = pb.solve(&u);
    if !solved.feasible {
        return false;
    }
    let rep = repair(w, &pb, &solved, state_at(best, a).y_rot, 100., 3);
    if !rep.clean() {
        return false;
    }
    let mut inputs: Vec<_> = rep
        .inputs
        .iter()
        .map(|r| InputRow {
            yaw: r.yaw as f64,
            pitch: r.pitch as f64,
            keys: best.rows[a].input.keys.clone(),
        })
        .collect();
    if let Some(last) = inputs.last().cloned() {
        inputs.extend(std::iter::repeat_n(last, 16));
    }
    rollout(best, a, &inputs, c, w).is_some_and(|t| accept(t, best, bscore, clean, c, w))
}
struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn unit(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
    fn index(&mut self, n: usize) -> usize {
        self.next() as usize % n
    }
}
#[derive(Serialize, Deserialize)]
struct Stage {
    freeze: usize,
    before: Score,
    after: Score,
    accepted: usize,
    trials: usize,
    ddp_gain: bool,
}
#[derive(Serialize, Deserialize)]
struct ResultRow {
    index: usize,
    clean_boundary: usize,
    original_departure: usize,
    before: Score,
    after: Score,
    stages: Vec<Stage>,
    prefix_unchanged: bool,
    perfect_bounces: bool,
    verified: bool,
    elapsed_seconds: f64,
    pitch_penalty_mu: f64,
    pitch_penalty_shape: String,
}
/// Local mean projection, as in elytrasim::opt::smooth_box. The frozen prefix
/// never enters this mutable input slice. A projection is a proposal, not a filter
/// on the saved answer: it must improve the same priced objective and verify.
fn smooth_pitch(u: &mut [InputRow], lo: usize, hi: usize, width: usize, blend: f64) {
    let p: Vec<_> = u.iter().map(|r| r.pitch).collect();
    let half = width / 2;
    for i in lo..hi {
        let mean = (-(half as isize)..=half as isize)
            .map(|d| p[(i as isize + d).clamp(0, p.len() as isize - 1) as usize])
            .sum::<f64>()
            / (2 * half + 1) as f64;
        u[i].pitch = (p[i] + blend * (mean - p[i])).clamp(-89.9, 89.9);
    }
}
fn one(
    index: usize,
    dir: &Path,
    c: &Course,
    w: &world::World,
    setups: &serde_json::Value,
) -> Result<ResultRow, String> {
    let start = Instant::now();
    let source = Trajectory::read(&dir.join(format!("runs/repair/height/{index:03}.traj.jsonl")))?;
    let m: serde_json::Value = serde_json::from_str(
        &std::fs::read_to_string(dir.join(format!("runs/repair/height/{index:03}.json")))
            .map_err(|e| e.to_string())?,
    )
    .unwrap();
    let departure = m["freeze"].as_u64().unwrap() as usize;
    let setup = setups
        .as_array()
        .unwrap()
        .iter()
        .find(|r| r["index"] == index)
        .unwrap()["setup_end"]
        .as_u64()
        .unwrap() as usize;
    let deploy = (0..departure)
        .rev()
        .find(|&k| !state_at(&source, k).fall_flying)
        .map_or(0, |k| k + 1);
    let initial_report = verify(c, w, Plan::Trajectory(&source));
    // Corner alignment can remain gliding. Its last wall/ceiling contact is
    // part of the unclean setup even when no glide-off was observed.
    let last_alignment = initial_report
        .contacts
        .iter()
        .filter(|k| k.tick <= departure && (k.horizontal || k.ceiling))
        .map(|k| k.tick)
        .max()
        .unwrap_or(0);
    let last_setup_event = source
        .arrivals
        .iter()
        .filter(|a| a.tick <= departure)
        .map(|a| a.tick)
        .max()
        .unwrap_or(0);
    let clean = setup.max(deploy).max(last_alignment).max(last_setup_event);
    if source.arrivals.iter().any(|a| a.tick > clean) {
        return Err("server event in clean suffix".into());
    }
    if !state_at(&source, clean).fall_flying {
        return Err("clean boundary isn't gliding".into());
    }
    let mut before = score(&initial_report, &source, c, clean).ok_or("source doesn't finish")?;
    if !initial_report.ok() {
        return Err(format!("source not valid: {:?}", initial_report.failures));
    }
    let mut canonical_u: Vec<_> = source.rows[clean..]
        .iter()
        .map(|r| r.input.clone())
        .collect();
    if let Some(last) = canonical_u.last().cloned() {
        canonical_u.extend(std::iter::repeat_n(last, 16));
    }
    let mut canonical = rollout(&source, clean, &canonical_u, c, w)
        .ok_or("perfect-bounce normalization lost finish")?;
    if mu() > 0. {
        canonical =
            Trajectory::read(&dir.join(format!("runs/suffix_optimize/{index:03}.traj.jsonl")))?;
        if canonical.rows[..clean] != source.rows[..clean] {
            return Err("baseline changed frozen prefix".into());
        }
        before = measured(&canonical, c, clean).ok_or("optimized baseline doesn't finish")?;
    }
    let canonical_report = verify(c, w, Plan::Trajectory(&canonical));
    if !canonical_report.ok() || !perfect(&canonical_report, clean) {
        return Err(format!(
            "normalization not perfect: {:?} {:?}",
            canonical_report.failures,
            canonical_report
                .bounces
                .iter()
                .filter(|b| b.landing > clean
                    && !GLIDE_OFF_NATURAL
                        .iter()
                        .all(|d| b.rescuable.contains(&(b.landing + d))))
                .collect::<Vec<_>>()
        ));
    }
    let out = output_dir(dir);
    let path = out.join(format!("{index:03}.traj.jsonl"));
    let mut bscore = score(&canonical_report, &canonical, c, clean).unwrap();
    let mut best = canonical;
    if path.exists() {
        let t = Trajectory::read(&path)?;
        let r = verify(c, w, Plan::Trajectory(&t));
        if r.ok()
            && perfect(&r, clean)
            && t.rows[..clean] == source.rows[..clean]
            && score(&r, &t, c, clean).is_some_and(|s| s.better(bscore))
        {
            bscore = score(&r, &t, c, clean).unwrap();
            best = t;
        }
    }
    // A penalty sweep can find different basins. Compare those seeds under this
    // run's stated objective, not the price under which a seed was generated.
    if let Ok(folders) = std::env::var("ETAS_SUFFIX_SEEDS") {
        for folder in folders.split(':').filter(|s| !s.is_empty()) {
            let seed = dir.join(folder).join(format!("{index:03}.traj.jsonl"));
            if seed.exists() {
                let t = Trajectory::read(&seed)?;
                if t.initial == source.initial
                    && t.arrivals == source.arrivals
                    && t.rows.len() >= clean
                    && t.rows[..clean] == source.rows[..clean]
                {
                    accept(t, &mut best, &mut bscore, clean, c, w);
                }
            }
        }
    }
    let trials = std::env::var("ETAS_SUFFIX_TRIALS")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(2400);
    let mut rng = Rng(0x32a738a9b77 ^ index as u64 * 7919);
    let mut stages = Vec::new();
    // Fixed original boundaries: optimizing an earlier stage cannot move an old
    // boundary forward or accidentally unfreeze any of the unclean setup.
    let mut freezes = Vec::new();
    let mut a = before.finish.saturating_sub(24).max(clean);
    loop {
        freezes.push(a);
        if a == clean {
            break;
        }
        a = a.saturating_sub(24).max(clean);
    }
    for a in freezes {
        if a >= bscore.finish {
            continue;
        }
        let stage_before = bscore;
        let mut accepted = 0;
        // The flight DDP currently prices first differences. It must not solve a
        // different objective and reintroduce chatter during curvature continuation.
        let ddp_gain = mu() == 0. && ddp(&mut best, &mut bscore, a, clean, c, w);
        if ddp_gain {
            accepted += 1;
            best.write(&path)?;
        }
        if mu() > 0. {
            for width in [3, 5, 9, 15] {
                for blend in [0.05, 0.15, 0.4, 1.] {
                    let mut u: Vec<_> = best.rows[a..].iter().map(|r| r.input.clone()).collect();
                    let n = u.len();
                    smooth_pitch(&mut u, 0, n, width, blend);
                    if let Some(last) = u.last().cloned() {
                        u.extend(std::iter::repeat_n(last, 12));
                    }
                    if let Some(t) = rollout(&best, a, &u, c, w) {
                        if accept(t, &mut best, &mut bscore, clean, c, w) {
                            accepted += 1;
                        }
                    }
                }
            }
        }
        for trial in 0..trials {
            let mut u: Vec<_> = best.rows[a..].iter().map(|r| r.input.clone()).collect();
            let n = u.len();
            if n < 2 {
                break;
            }
            let at = rng.index(n);
            let mode = trial % 10;
            if mu() > 0. && mode < 5 {
                // Focus some coupled proposals on high-curvature coordinates.
                let at = if mode < 3 && n > 4 {
                    (0..5)
                        .map(|_| 1 + rng.index(n - 2))
                        .max_by(|&i, &j| {
                            let curv = |k: usize| {
                                (u[k + 1].pitch - 2. * u[k].pitch + u[k - 1].pitch).abs()
                            };
                            curv(i).total_cmp(&curv(j))
                        })
                        .unwrap()
                } else {
                    at
                };
                let span = [1, 3, 5, 9, 17, 33, n][rng.index(7)];
                let lo = at.saturating_sub(span / 2);
                let hi = (lo + span).min(n);
                let width = [3, 5, 9][rng.index(3)];
                let blend = [0.05, 0.15, 0.4, 1.][rng.index(4)];
                smooth_pitch(&mut u, lo, hi, width, blend);
            } else if (mode == 0 || (mu() > 0. && mode == 9)) && n > 4 {
                // Retiming can move ehops as well as turns; the bounce policy is state based.
                let count = (1 + rng.index(3)).min(n - at);
                u.drain(at..at + count);
            } else {
                let axis = rng.index(2);
                let span = [1, 2, 4, 8, 16, 32, 64, n][rng.index(8)].min(n);
                let lo = at.saturating_sub(span / 2);
                let hi = if mu() > 0. && mode == 8 {
                    n
                } else {
                    (lo + span).min(n)
                };
                let amplitude = [0.03, 0.1, 0.3, 1., 3., 8.][rng.index(6)] * (2. * rng.unit() - 1.);
                for (k, r) in u.iter_mut().enumerate().take(hi).skip(lo) {
                    let weight = if mode < 5 {
                        1.
                    } else {
                        let x = (k - lo) as f64 / (hi - lo) as f64;
                        (std::f64::consts::PI * x).sin()
                    };
                    if axis == 0 {
                        r.yaw += amplitude * weight;
                    } else {
                        r.pitch = (r.pitch + amplitude * weight).clamp(-89.9, 89.9);
                    }
                }
            }
            if let Some(last) = u.last().cloned() {
                u.extend(std::iter::repeat_n(last, 12));
            }
            if let Some(t) = rollout(&best, a, &u, c, w) {
                if accept(t, &mut best, &mut bscore, clean, c, w) {
                    accepted += 1;
                }
            }
        }
        best.write(&path)?;
        println!(
            "{index:03} freeze{a}: {:.2} -> {:.2} ({accepted} gains, DDP {ddp_gain}), pitch RMS {:.2} -> {:.2}, objective {:.4}",
            stage_before.ticks as f64 * 0.05,
            bscore.ticks as f64 * 0.05,
            stage_before.pitch_d2_rms,
            bscore.pitch_d2_rms,
            bscore.objective()
        );
        stages.push(Stage {
            freeze: a,
            before: stage_before,
            after: bscore,
            accepted,
            trials,
            ddp_gain,
        });
    }
    let report = verify(c, w, Plan::Trajectory(&best));
    let prefix_unchanged = best.initial == source.initial
        && best.arrivals == source.arrivals
        && best.rows[..clean] == source.rows[..clean];
    if !report.ok() || !perfect(&report, clean) || !prefix_unchanged {
        return Err("final invariant failed".into());
    }
    let result = ResultRow {
        index,
        clean_boundary: clean,
        original_departure: departure,
        before,
        after: bscore,
        stages,
        prefix_unchanged,
        perfect_bounces: perfect(&report, clean),
        verified: report.ok(),
        elapsed_seconds: start.elapsed().as_secs_f64(),
        pitch_penalty_mu: mu(),
        pitch_penalty_shape: "l2:2".into(),
    };
    std::fs::write(
        out.join(format!("{index:03}.json")),
        serde_json::to_string_pretty(&result).unwrap(),
    )
    .map_err(|e| e.to_string())?;
    Ok(result)
}
fn main() -> Result<(), String> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let (c, w) = Course::load(dir)?;
    std::fs::create_dir_all(output_dir(dir)).map_err(|e| e.to_string())?;
    let setups: serde_json::Value = serde_json::from_str(
        &std::fs::read_to_string(dir.join("runs/perfect_bounces_after_alignment.json"))
            .map_err(|e| e.to_string())?,
    )
    .unwrap();
    let only: Vec<usize> = std::env::args()
        .skip(1)
        .map(|s| s.parse().unwrap())
        .collect();
    let ids: Vec<_> = (1..=81)
        .filter(|i| {
            let p = dir.join(format!("runs/repair/height/{i:03}.json"));
            let m: serde_json::Value =
                serde_json::from_str(&std::fs::read_to_string(p).unwrap()).unwrap();
            m["finish"] == true && (only.is_empty() || only.contains(i))
        })
        .collect();
    let results: Vec<_> = ids
        .par_iter()
        .map(|&i| {
            let r = one(i, dir, &c, &w, &setups);
            match &r {
                Ok(r) => println!(
                    "{i:03} DONE {:.2} -> {:.2}, clean{} {:.1}s",
                    r.before.ticks as f64 * 0.05,
                    r.after.ticks as f64 * 0.05,
                    r.clean_boundary,
                    r.elapsed_seconds
                ),
                Err(e) => eprintln!("{i:03} ERROR {e}"),
            };
            r
        })
        .collect();
    if results.iter().any(|r| r.is_err()) {
        return Err("one or more runs failed audit/optimization".into());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    fn inputs(p: &[f64]) -> Vec<InputRow> {
        p.iter()
            .map(|&pitch| InputRow {
                pitch,
                yaw: 0.,
                keys: "W".into(),
            })
            .collect()
    }
    #[test]
    fn affine_pitch_is_free_even_with_chattering_yaw() {
        let mut u = inputs(&[2., 5., 8., 11., 14., 17.]);
        let before = pitch_stats(u.iter());
        for (i, r) in u.iter_mut().enumerate() {
            r.yaw = if i % 2 == 0 { 720. } else { -180. };
        }
        assert_eq!(before, (0., 0., 0));
        assert_eq!(pitch_stats(u.iter()), before);
    }
    #[test]
    fn alternating_pitch_pays_the_elytrasim_l2_two_price() {
        let u = inputs(&[0., 90., 0., 90., 0., 90.]);
        assert_eq!(pitch_stats(u.iter()), (32400., 180., 4));
    }
}

#[cfg(test)]
mod score_tests {
    use super::*;
    #[test]
    fn a_better_secant_cannot_raise_the_priced_objective() {
        let old = Score {
            ticks: 130,
            secant_ticks: 129.,
            pitch_curvature: 10.,
            ..Score::default()
        };
        let candidate = Score {
            secant_ticks: 128.,
            pitch_curvature: 10. + 1e-7,
            ..old
        };
        assert!(!candidate.better(old));
    }
}
