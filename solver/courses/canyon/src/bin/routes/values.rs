//! Conditional value samples at startbox crossings. Prefix reachability is not a
//! prerequisite: each observed or augmented state gets its own full-map solves.
use super::*;

#[derive(Deserialize)]
struct Sample {
    id: String,
    state: X,
    yaw: f64,
    pitch: f64,
    #[serde(default)]
    provenance: String,
    #[serde(default)]
    check: Vec<Check>,
    #[serde(default)]
    full_state: Option<etas::state::FullState>,
}
#[derive(Deserialize)]
struct Check {
    position: [f64; 3],
    yaw: f64,
    pitch: f64,
}

fn follow(donor: &Saved, w: &Walls, start: X) -> Option<Plan> {
    let mut state = start;
    let mut controls = Vec::new();
    while controls.len() < 650 {
        let from = donor
            .x
            .partition_point(|x| x[0] < state[0])
            .min(donor.u.len() - 1);
        if state[0] > 450. || from + 24 >= donor.u.len() {
            let pb = gate(w, state);
            let tail = pb.solve(&donor.u[from..]);
            if !feasible(&pb, &tail.plan) {
                return None;
            }
            controls.extend(tail.plan.u);
            let pb = gate(w, start);
            let p = roll(&pb, &controls);
            return feasible(&pb, &p).then_some(p);
        }
        let mut got = None;
        for width in [24, 48] {
            let to = (from + width).min(donor.u.len());
            let target = donor.x[to];
            let pb = Problem {
                kernel: Generic::default(),
                walls: w,
                x0: state,
                goal: Goal::Reach {
                    target,
                    scale: [1., 1., 1., 1e9, 1e9, 1e9],
                },
                opts: opts(),
            };
            let guess = ((target[0] - state[0]) / (0.5 * (state[3] + target[3])).max(0.3))
                .round()
                .max(4.) as usize;
            for extra in [0, 2, 5, 10] {
                let p = pb.solve(&resample(&donor.u[from..to], guess + extra));
                if feasible(&pb, &p.plan) {
                    got = Some(p.plan);
                    break;
                }
            }
            if got.is_some() {
                break;
            }
        }
        let p = got?;
        // Replan before reaching the pin, allowing speed and timing to differ.
        let keep = p.u.len().div_ceil(2);
        if p.x[keep][0] <= state[0] {
            return None;
        }
        state = p.x[keep];
        controls.extend_from_slice(&p.u[..keep]);
    }
    None
}

pub fn run(course: &Course, world: &World, runs: &Path, count: usize) -> Result<(), String> {
    let input = std::env::var("START_VALUES_INPUT")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|_| runs.join("start-values/observed.json"));
    let samples: Vec<Sample> =
        serde_json::from_slice(&std::fs::read(&input).map_err(|e| e.to_string())?)
            .map_err(|e| e.to_string())?;
    let offset = std::env::var("START_VALUES_OFFSET")
        .ok()
        .map_or(Ok(0), |s| s.parse::<usize>())
        .map_err(|e| e.to_string())?;
    let rounds = std::env::var("START_VALUES_ROUNDS")
        .ok()
        .map_or(Ok(3), |s| s.parse::<usize>())
        .map_err(|e| e.to_string())?;
    let bank: serde_json::Value = serde_json::from_slice(
        &std::fs::read(runs.join("fullmap-bank.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let mut donors = Vec::new();
    for row in bank["flights"].as_array().ok_or("missing donor flights")? {
        let path = row["generic_plan"].as_str().ok_or("missing donor plan")?;
        let mut donor = read_saved(&runs.join(path))?;
        donor.name = path.to_string();
        donors.push(donor);
    }
    if donors.is_empty() {
        return Err("no donor flights".into());
    }
    let points: Vec<_> = donors
        .iter()
        .flat_map(|s| s.x.iter().map(|x| [x[0], x[1], x[2]]))
        .chain(samples.iter().map(|s| [s.state[0], s.state[1], s.state[2]]))
        .collect();
    let walls = Walls::around(world, &points, 16., 1.);
    let dir = runs.join(
        std::env::var("START_VALUES_OUTPUT").unwrap_or_else(|_| "start-values/evaluated".into()),
    );
    std::fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
    write_json(
        &dir.join(format!("method_{offset:04}.json")),
        &serde_json::json!({"input":input,"offset":offset,"count":count,"rounds":rounds,"donor_flights":donors.len(),"seed_budget":2,"finish_faces":fullmap::finish_goals(course)?.len(),"conditional_on_crossing":true,"note":"Minimum verified full-map time found per fixed crossing; unresolved continuations are not assigned slow values."}),
    )?;
    let mut rows = Vec::new();
    for (index, sample) in samples.iter().enumerate().skip(offset).take(count) {
        let subdir = dir.join(format!("sample_{index:04}"));
        std::fs::create_dir_all(&subdir).map_err(|e| e.to_string())?;
        let mut player = port::LocalPlayer::new(
            port::Vec3::new(sample.state[0], sample.state[1], sample.state[2]),
            sample.yaw as f32,
            sample.pitch as f32,
        );
        player.delta_movement = port::Vec3::new(sample.state[3], sample.state[4], sample.state[5]);
        player.on_ground = false;
        player.fall_flying = true;
        player.pose = port::Pose::FallFlying;
        if let Some(state) = &sample.full_state {
            player = state.to_player()?;
            if flight(state) != sample.state || !etas::solve::bounces::normal_flight(state) {
                return Err(format!(
                    "{}: full state does not match its crossing",
                    sample.id
                ));
            }
        }
        let mut check = player.clone();
        let mut miss = 0_f64;
        let mut check_error = None;
        for pose in &sample.check {
            let input = InputRow {
                yaw: pose.yaw,
                pitch: pose.pitch,
                keys: "-".into(),
            };
            if let Err(e) = port::tick(&mut check, &input.tick_input()?, world) {
                check_error = Some(format!("snapshot check: {e:?}"));
                break;
            }
            for (a, b) in [check.position.x, check.position.y, check.position.z]
                .iter()
                .zip(pose.position)
            {
                miss = miss.max((a - b).abs());
            }
        }
        if miss > 0.002 || check_error.is_some() {
            let row = serde_json::json!({"index":index,"id":sample.id,"status":"invalid_snapshot","max_pose_error":miss,"error":check_error});
            write_json(&subdir.join("result.json"), &row)?;
            rows.push(row);
            write_json(&dir.join(format!("summary_{offset:04}.json")), &rows)?;
            continue;
        }
        let rec = Trajectory {
            header: Header::new(Some(course), "conditional_crossing_value", &sample.id),
            initial: etas::state::FullState::from(&player),
            arrivals: vec![],
            rows: vec![],
        };
        rec.write(&subdir.join("entry.traj.jsonl"))?;
        let pb = gate(&walls, sample.state);
        let distance = |s: &Saved| {
            (0..6)
                .map(|i| ((s.x[0][i] - sample.state[i]) / if i < 3 { 3. } else { 0.2 }).powi(2))
                .sum::<f64>()
        };
        let mut ordered: Vec<_> = donors.iter().collect();
        ordered.sort_by(|a, b| distance(a).total_cmp(&distance(b)));
        // Nearest donors plus a fast donor. Reject redundant early trajectories
        // rather than spending the whole budget on polished copies of one route.
        let mut selected: Vec<&Saved> = Vec::new();
        for donor in &ordered {
            if !selected.iter().any(|s| s.x[0] == donor.x[0]) {
                selected.push(donor);
            }
        }
        for donor in ordered.into_iter().chain(donors.iter().take(1)) {
            if selected.iter().any(|s| {
                let a = reference(s, -150.);
                let b = reference(donor, -150.);
                (0..6)
                    .map(|j| ((a[j] - b[j]) / if j < 3 { 1. } else { 0.1 }).powi(2))
                    .sum::<f64>()
                    < 0.5
            }) {
                continue;
            }
            selected.push(donor);
            if selected.len() >= 6 {
                break;
            }
        }
        let mut seeds = Vec::new();
        let mut attempts = Vec::new();
        for donor in &selected {
            // Reusing its entire control sequence is a cheap first proposal.
            let mut direct = None;
            for goal in fullmap::finish_goals(course)? {
                let finish = Problem {
                    goal: goal.clone(),
                    ..pb.clone()
                };
                let p = roll(&finish, &donor.u);
                if feasible(&finish, &p)
                    && direct
                        .as_ref()
                        .is_none_or(|(score, _, _)| finish.value(&p.x) < *score)
                {
                    direct = Some((finish.value(&p.x), p, goal));
                }
            }
            if let Some((_, p, goal)) = direct {
                seeds.push((format!("direct:{}", donor.name), p, goal));
            } else {
                for at in [-240., -150.] {
                    let to = donor.x.partition_point(|x| x[0] < at).min(donor.u.len());
                    if to < 4 {
                        continue;
                    }
                    let target = donor.x[to];
                    let guess = ((target[0] - sample.state[0])
                        / (0.5 * (sample.state[3] + target[3])).max(0.2))
                    .round()
                    .max(4.) as usize;
                    let seed = resample(&donor.u[..to], guess);
                    let bridge = reach(&walls, sample.state, target, &seed, 16, 0);
                    attempts.push(
                        serde_json::json!({"donor":donor.name,"at":at,"joined":bridge.is_some()}),
                    );
                    if let Some(bridge) = bridge {
                        let mut u = bridge.u;
                        u.extend_from_slice(&donor.u[to..]);
                        let p = roll(&pb, &u);
                        if feasible(&pb, &p) {
                            seeds.push((format!("bridge:{at}:{}", donor.name), p, pb.goal.clone()));
                            break;
                        }
                    }
                }
            }
            if seeds.len() >= 2 {
                break;
            }
        }
        if seeds.is_empty() {
            for donor in &selected {
                // First try repairing the whole donor at the changed initial
                // state, then feedback tracking with free endpoint velocities.
                let solved = pb.solve(&donor.u);
                if feasible(&pb, &solved.plan) {
                    seeds.push((
                        format!("whole_repair:{}", donor.name),
                        solved.plan,
                        pb.goal.clone(),
                    ));
                } else if let Some(p) = follow(donor, &walls, sample.state) {
                    seeds.push((format!("feedback:{}", donor.name), p, pb.goal.clone()));
                }
                attempts.push(
                    serde_json::json!({"donor":donor.name,"fallback_complete":!seeds.is_empty()}),
                );
                if !seeds.is_empty() {
                    break;
                }
            }
        }
        write_json(&subdir.join("construction.json"), &attempts)?;
        let mut trials = Vec::new();
        write_json(&subdir.join("trials.json"), &trials)?;
        for (trial, (source, seed, seed_goal)) in seeds.into_iter().enumerate() {
            let seed_problem = Problem {
                goal: seed_goal.clone(),
                ..pb.clone()
            };
            let p = improve(&seed_problem, &seed, rounds);
            let saved = Saved {
                name: format!("trial_{trial:02}"),
                start_tick: 0,
                u: p.u,
                x: p.x,
                signature: vec![],
            };
            saved.write(&subdir)?;
            let mut result = export_goal(&saved, &rec, course, world, &walls, &subdir, seed_goal)?;
            result["seed_source"] = serde_json::json!(source);
            trials.push(result);
            write_json(&subdir.join("trials.json"), &trials)?;
            for (face, goal) in fullmap::finish_goals(course)?.into_iter().enumerate() {
                let finish = Problem {
                    goal: goal.clone(),
                    ..pb.clone()
                };
                let solved = finish.solve(&saved.u);
                if !feasible(&finish, &solved.plan) {
                    continue;
                }
                let candidate = Saved {
                    name: format!("trial_{trial:02}_face_{face}"),
                    start_tick: 0,
                    u: solved.plan.u,
                    x: solved.plan.x,
                    signature: vec![],
                };
                candidate.write(&subdir)?;
                let mut result =
                    export_goal(&candidate, &rec, course, world, &walls, &subdir, goal)?;
                result["seed_source"] = serde_json::json!(source);
                trials.push(result);
                write_json(&subdir.join("trials.json"), &trials)?;
            }
        }
        let best = trials
            .iter()
            .filter(|r| r["verified"] == true)
            .min_by_key(|r| r["timed_ticks"].as_u64().unwrap_or(u64::MAX));
        let row = serde_json::json!({"index":index,"id":sample.id,"provenance":sample.provenance,"state":sample.state,
            "trials":trials.len(),"verified_trials":trials.iter().filter(|r|r["verified"]==true).count(),
            "best_timed_ticks":best.and_then(|r|r["timed_ticks"].as_u64()),"best_finish_ticks":best.and_then(|r|r["finish_tick"].as_u64()),
            "status":if best.is_some(){"verified_upper_bound"}else{"unresolved"},"conditional_on_crossing":true});
        println!("start value: {row}");
        write_json(&subdir.join("result.json"), &row)?;
        rows.push(row);
        write_json(&dir.join(format!("summary_{offset:04}.json")), &rows)?;
    }
    Ok(())
}
