//! Segment construction between open cuts; obstacle patches live inside segments.
use super::*;

pub(super) fn survey(base: &Saved, world: &World, dir: &Path) -> Result<(), String> {
    use view::{Camera, Color, Image, Marker, Scene, TextStyle, WorldStyle};
    std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    let w = Walls::region(world, [25, 20, 20], [175, 100, 100], 8.);
    let mut rows = Vec::new();
    for at in 45..=155 {
        let r = reference(base, at as f64);
        let p = [r[0], r[1], r[2]];
        let clearance = w.clearance(p, p).0;
        // A short longitudinal neighborhood discourages cutting just beside a branch.
        let neighborhood = (-3..=3)
            .map(|dx| {
                let r = reference(base, at as f64 + dx as f64);
                w.clearance([r[0], r[1], r[2]], [r[0], r[1], r[2]]).0
            })
            .fold(f64::INFINITY, f64::min);
        rows.push(serde_json::json!({"x":at,"position":p,"clearance":clearance,"neighborhood":neighborhood}));
    }
    write_json(&dir.join("survey.json"), &rows)?;
    let selected: Vec<_> = [(48, 62), (80, 88), (103, 117), (140, 145)]
        .iter()
        .map(|&(lo, hi)| {
            rows.iter()
                .filter(|r| (lo..=hi).contains(&r["x"].as_i64().unwrap()))
                .max_by(|a, b| {
                    a["neighborhood"]
                        .as_f64()
                        .unwrap()
                        .total_cmp(&b["neighborhood"].as_f64().unwrap())
                })
                .unwrap()
                .clone()
        })
        .collect();
    write_json(&dir.join("cuts.json"), &selected)?;
    println!(
        "candidate cuts: {}",
        serde_json::to_string(&selected).unwrap()
    );
    let scene = Scene::new(world)?;
    let mut panels = Vec::new();
    for row in &selected {
        let at = row["x"].as_f64().unwrap();
        let r = reference(base, at);
        let cam = Camera::side(
            &[[at, r[1] - 10., r[2] - 10.], [at, r[1] + 10., r[2] + 10.]],
            -90.,
        )
        .margin(24.);
        let mut f = scene.frame(&cam, 700, 600);
        f.style(WorldStyle::new().collision().slice(0, at - 3., at + 3.));
        f.point(
            [at - 4., r[1], r[2]],
            Marker::circle(Color::hex(0x22dfff), 8.).occluded(1.),
        );
        f.text(
            [15., 15.],
            format!(
                "x={at}: +/-3-block slab; clearance {:.2}",
                row["neighborhood"].as_f64().unwrap()
            ),
            TextStyle::default(),
        );
        view::tools::rulers(&mut f);
        panels.push(f.finish());
    }
    Image::grid(&panels, 2).save(dir.join("cuts.png"))?;
    Ok(())
}

fn sketch(base: &Saved, beam: &Saved, at: f64) -> X {
    let last = *beam.x.last().unwrap();
    if at <= last[0] {
        reference(beam, at)
    } else {
        let target = reference(base, 165.);
        let t = ((at - last[0]) / (165. - last[0])).clamp(0., 1.);
        let mut x = std::array::from_fn(|i| last[i] + t * (target[i] - last[i]));
        x[0] = at;
        x
    }
}

/// The old opening patches are internal route constraints, not segment endpoints.
fn masked(w: &Walls, beam: &Saved, from: f64, to: f64) -> Walls {
    let mut boxes = Vec::new();
    for (&at, cell) in BOUNDARIES.iter().zip(&beam.signature) {
        if at <= from || at >= to {
            continue;
        }
        let y = cell[0] as f64 * 4.;
        let z = cell[1] as f64 * 4.;
        for (lo, hi) in [
            ([-1000., -1000.], [y - 1., 1000.]),
            ([y + 5., -1000.], [1000., 1000.]),
            ([-1000., -1000.], [1000., z - 1.]),
            ([-1000., z + 5.], [1000., 1000.]),
        ] {
            boxes.push(Aabb {
                min: [at - 0.01, lo[0], lo[1]],
                max: [at + 0.01, hi[0], hi[1]],
            });
        }
    }
    w.with_boxes(&boxes)
}

/// Ghost pursuit toward a point ahead on an x-monotone sketch. Unlike a tracking
/// constraint, this only supplies controls; DDP may change every state afterward.
fn pursuit(
    base: &Saved,
    beam: &Saved,
    start: X,
    end: f64,
    ahead: f64,
    pitch: f64,
    n: usize,
) -> Vec<U> {
    let mut x = start;
    let mut u = Vec::new();
    for _ in 0..n {
        let target = sketch(base, beam, (x[0] + ahead).min(end + 10.));
        let yaw = (-(target[0] - x[0]).atan2(target[2] - x[2])).to_degrees();
        let uk = control(
            lead_of(&x, yaw).clamp(-65_f64.to_radians(), 65_f64.to_radians()),
            pitch,
        );
        x = ddp::step(&Generic::default(), &x, uk).0;
        u.push(uk);
    }
    u
}

fn terminal(base: &Saved, beam: &Saved, at: f64, bias: f64) -> ValueTable {
    let r = sketch(base, beam, at);
    let nodes = [
        vec![r[1] - 4., r[1], r[1] + 4.],
        vec![r[2] - 4., r[2], r[2] + 4.],
        vec![1.3, 2.3, 3.3],
        vec![-1.4, -0.5, 0.3],
        vec![-1.4, -0.5, 0.3],
        vec![0.],
    ];
    let gate = Gate {
        axis: 0,
        sign: 1.,
        at,
        lo: [r[1] - 4., r[2] - 4.],
        hi: [r[1] + 4., r[2] + 4.],
    };
    let values = ValueTable::cells(&nodes)
        .iter()
        .map(|cell| {
            let q: [f64; 6] = std::array::from_fn(|i| nodes[i][cell[i]]);
            // A heuristic potential, not a fitted value or a feasibility certificate.
            25. / q[2]
                + 0.035 * (q[0] - r[1]).powi(2)
                + 0.05 * (q[1] - r[2]).powi(2)
                + bias * ((q[3] - r[4]).powi(2) + (q[4] - r[5]).powi(2))
        })
        .collect();
    ValueTable {
        gate,
        nodes,
        values,
    }
}

#[derive(Clone)]
struct Partial {
    u: Vec<U>,
    x: Vec<X>,
    // Tick indices immediately after crossing each completed cut.
    seams: Vec<usize>,
    rank: f64,
}

fn exits(
    base: &Saved,
    beam: &Saved,
    walls: &Walls,
    parent: &Partial,
    at: f64,
    bias: f64,
) -> Vec<Partial> {
    let start = *parent.x.last().unwrap();
    let w = masked(walls, beam, start[0], at);
    let table = terminal(base, beam, at, bias);
    let pb = Problem {
        kernel: Generic::default(),
        walls: &w,
        x0: start,
        goal: Goal::Table {
            table: Arc::new(table),
            cap: 90,
            time_weight: 1.,
        },
        opts: opts(),
    };
    let n = (((at - start[0]) / start[3].max(1.)).ceil() as usize).max(4) + 3;
    let mut seeds = Vec::new();
    for ahead in [6., 12.] {
        for pitch in [0., 20., 45.] {
            seeds.push(pursuit(base, beam, start, at, ahead, pitch, n));
        }
    }
    // The known beam controls give a useful extra warm start, but all candidates
    // must be solved from this parent's actual state, not the beam's state.
    let from = beam
        .x
        .partition_point(|x| x[0] < start[0])
        .min(beam.u.len() - 1);
    let to = beam
        .x
        .partition_point(|x| x[0] < at)
        .clamp(from + 1, beam.u.len());
    seeds.push(resample(&beam.u[from..to], n));
    let mut out = Vec::new();
    for seed in seeds {
        let p = pb.solve(&seed).plan;
        if !feasible(&pb, &p) {
            continue;
        }
        let mut next = parent.clone();
        next.rank = parent.u.len() as f64 + pb.value(&p.x);
        next.u.extend(&p.u);
        next.x.extend(&p.x[1..]);
        next.seams.push(next.u.len());
        out.push(next);
    }
    out
}

fn retain(mut candidates: Vec<Partial>, width: usize) -> Vec<Partial> {
    candidates.sort_by(|a, b| a.rank.total_cmp(&b.rank));
    let mut bins = HashSet::new();
    candidates
        .into_iter()
        .filter(|p| {
            let x = p.x.last().unwrap();
            bins.insert([
                (x[1] / 0.75).floor() as i32,
                (x[2] / 0.75).floor() as i32,
                (x[3] / 0.15).floor() as i32,
                (x[4] / 0.15).floor() as i32,
                (x[5] / 0.15).floor() as i32,
            ])
        })
        .take(width)
        .collect()
}

/// Repair an overlapping window, including one or two complete obstacle
/// segments. Only the far downstream position is pinned; velocity is free, so
/// the old exit can move without having to recover the baseline's exact energy.
fn bridge(base: &Saved, beam: &Saved, w: &Walls, p: &Partial) -> Option<(Vec<U>, usize, X)> {
    let target_i = base.x.partition_point(|x| x[0] < 205.).min(base.u.len());
    let target = base.x[target_i];
    for seam in [2usize, 1, 0] {
        let k = if seam == 0 { 0 } else { p.seams[seam - 1] };
        let start = p.x[k];
        let walls = masked(w, beam, start[0], target[0]);
        let pb = Problem {
            kernel: Generic::default(),
            walls: &walls,
            x0: start,
            goal: Goal::Reach {
                target,
                scale: [1., 1., 1., 1e8, 1e8, 1e8],
            },
            opts: opts(),
        };
        let from = base
            .x
            .partition_point(|x| x[0] < p.x.last().unwrap()[0])
            .min(target_i - 1);
        let mut initial = p.u[k..].to_vec();
        initial.extend(&base.u[from..target_i]);
        let n = initial.len();
        for offset in [0isize, -1, 1, -2, 2, -3, 3, -4, 4, 6, 10] {
            let plan = pb
                .solve(&resample(&initial, n.saturating_add_signed(offset).max(4)))
                .plan;
            if std::env::var_os("SEGMENTS_DEBUG").is_some() {
                eprintln!(
                    "bridge seam={seam} horizon={} value={:.6} clearance={:.5}",
                    plan.u.len(),
                    pb.value(&plan.x),
                    pb.worst(&plan.x, &plan.u)
                );
            }
            if !feasible(&pb, &plan) {
                continue;
            }
            let mut u = p.u[..k].to_vec();
            u.extend(plan.u);
            return Some((u, seam, *plan.x.last().unwrap()));
        }
    }
    None
}

pub(super) fn run(
    base: &Saved,
    rec: &Trajectory,
    w: &Walls,
    course: &Course,
    world: &World,
    source: &Path,
    count: usize,
) -> Result<(), String> {
    let dir = source.parent().unwrap().join("segments");
    survey(base, world, &dir)?;
    let cuts: Vec<serde_json::Value> =
        serde_json::from_slice(&std::fs::read(dir.join("cuts.json")).map_err(|e| e.to_string())?)
            .map_err(|e| e.to_string())?;
    let entry = 40.;
    let ends: Vec<f64> = cuts.iter().map(|r| r["x"].as_f64().unwrap()).collect();
    let a = base.x.partition_point(|x| x[0] < entry);
    let manifest: serde_json::Value = serde_json::from_slice(
        &std::fs::read(source.join("search.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    if manifest["boundaries"] != serde_json::json!(BOUNDARIES) {
        return Err("search boundaries changed; rerun search".into());
    }
    let beams: Vec<Saved> = manifest["candidates"]
        .as_array()
        .ok_or("missing candidates")?
        .iter()
        .take(count)
        .map(|r| read_saved(&source.join(format!("{}.plan.json", r["name"].as_str().unwrap()))))
        .collect::<Result<_, _>>()?;
    let trials: Vec<_> = beams
        .iter()
        .enumerate()
        .flat_map(|(i, b)| [0.5, 3.].into_iter().map(move |bias| (i, b, bias)))
        .collect();
    let rows: Vec<serde_json::Value> = trials
        .par_iter()
        .map(|&(i, beam, bias)| {
            let start = Instant::now();
            let name = format!(
                "segment_{i:02}_{}",
                if bias < 1. { "loose" } else { "guided" }
            );
            let mut row = serde_json::json!({"name":name,"beam":beam.name,"bias":bias});
            let mut frontier = vec![Partial {
                u: vec![],
                x: vec![base.x[a]],
                seams: vec![],
                rank: 0.,
            }];
            let mut counts = Vec::new();
            for &at in &ends {
                let candidates = frontier
                    .iter()
                    .flat_map(|p| exits(base, beam, w, p, at, bias))
                    .collect::<Vec<_>>();
                counts.push(candidates.len());
                frontier = retain(candidates, 6);
                if frontier.is_empty() {
                    break;
                }
            }
            row["segment_successes"] = serde_json::json!(counts);
            let pb = gate(w, base.x[0]);
            let mut assembled = None;
            let mut bridge_successes = 0;
            for (j, p) in frontier.iter().enumerate() {
                let saved = Saved {
                    name: format!("{name}_exit{j}"),
                    start_tick: a,
                    u: p.u.clone(),
                    x: p.x.clone(),
                    signature: beam.signature.clone(),
                };
                if let Err(e) = saved.write(&dir) {
                    row["error"] = serde_json::json!(e);
                    return row;
                }
                let Some((joined, seam, end)) = bridge(base, beam, w, p) else {
                    continue;
                };
                bridge_successes += 1;
                // Construct the remaining suffix from the actual bridge state.
                // Failed suffixes must not discard the other retained exits.
                let Some(tail) = continuation(base, w, end, 0) else {
                    continue;
                };
                let mut u = base.u[..a].to_vec();
                u.extend(joined);
                u.extend(tail);
                let p = roll(&pb, &u);
                if feasible(&pb, &p) {
                    assembled = Some((p, seam, j));
                    break;
                }
            }
            row["bridge_successes"] = serde_json::json!(bridge_successes);
            row["construction_seconds"] = serde_json::json!(start.elapsed().as_secs_f64());
            let Some((p, seam, j)) = assembled else {
                row["status"] = serde_json::json!(if frontier.is_empty() {
                    "segment_failed"
                } else if bridge_successes == 0 {
                    "bridge_failed"
                } else {
                    "suffix_failed"
                });
                println!("{name}: {} {:?}", row["status"], row["segment_successes"]);
                return row;
            };
            row["bridge_start_seam"] = serde_json::json!(seam);
            row["exit_index"] = serde_json::json!(j);
            let saved = Saved {
                name: format!("{name}_seed"),
                start_tick: base.start_tick,
                u: p.u.clone(),
                x: p.x.clone(),
                signature: beam.signature.clone(),
            };
            if let Err(e) = saved.write(&dir) {
                row["error"] = serde_json::json!(e);
                return row;
            }
            row["seed_ticks"] = serde_json::json!(pb.value(&p.x));
            let p = improve(&pb, &p, 3);
            let saved = Saved {
                name: name.clone(),
                start_tick: base.start_tick,
                u: p.u,
                x: p.x,
                signature: beam.signature.clone(),
            };
            match saved
                .write(&dir)
                .and_then(|_| export(&saved, rec, course, world, w, &dir))
            {
                Ok(result) => {
                    row["result"] = result;
                    row["status"] = serde_json::json!("refined");
                }
                Err(e) => row["error"] = serde_json::json!(e),
            }
            row["seconds"] = serde_json::json!(start.elapsed().as_secs_f64());
            println!(
                "{name}: {} generic={} verified={}",
                row["status"], row["result"]["generic_ticks"], row["result"]["verified"]
            );
            row
        })
        .collect();
    write_json(&dir.join("summary.json"), &rows)?;
    polish(base, rec, w, course, world, &dir)?;
    render(base, world, &dir)?;
    Ok(())
}

pub(super) fn polish(
    base: &Saved,
    rec: &Trajectory,
    w: &Walls,
    course: &Course,
    world: &World,
    dir: &Path,
) -> Result<(), String> {
    let rows: Vec<serde_json::Value> = serde_json::from_slice(
        &std::fs::read(dir.join("summary.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    seed_bank(dir, &rows)?;
    let Some(best) = rows
        .iter()
        .filter(|r| r["result"]["verified"] == true)
        .min_by(|a, b| {
            a["result"]["generic_ticks"]
                .as_f64()
                .unwrap()
                .total_cmp(&b["result"]["generic_ticks"].as_f64().unwrap())
        })
    else {
        return Ok(());
    };
    let source = read_saved(&dir.join(format!("{}.plan.json", best["name"].as_str().unwrap())))?;
    let pb = gate(w, base.x[0]);
    let p = improve(&pb, &source.plan(), 3);
    let saved = Saved {
        name: "segment_best".into(),
        start_tick: base.start_tick,
        u: p.u,
        x: p.x,
        signature: source.signature,
    };
    saved.write(dir)?;
    let mut result = export(&saved, rec, course, world, w, dir)?;
    result["source"] = serde_json::json!(source.name);
    write_json(&dir.join("best-result.json"), &result)?;
    println!("segment best: {result}");
    Ok(())
}

/// Both constructors miss proposals the other finds. Keep their successful
/// flights together, with paths relative to this index's directory.
fn seed_bank(dir: &Path, rows: &[serde_json::Value]) -> Result<(), String> {
    let old_path = dir.parent().unwrap().join("routes/summary.json");
    let old: Vec<serde_json::Value> = if old_path.exists() {
        serde_json::from_slice(&std::fs::read(old_path).map_err(|e| e.to_string())?)
            .map_err(|e| e.to_string())?
    } else {
        Vec::new()
    };
    let mut flights = Vec::new();
    let mut proposals = HashSet::new();
    for (method, prefix, source) in [
        ("prefix", "../routes/", old.as_slice()),
        ("segments", "", rows),
    ] {
        for row in source {
            let result = if method == "segments" {
                &row["result"]
            } else {
                row
            };
            if result["verified"] != true {
                continue;
            }
            let name = result["name"]
                .as_str()
                .ok_or("verified result missing name")?;
            proposals.insert(
                row["beam"]
                    .as_str()
                    .ok_or("verified result missing proposal")?
                    .to_owned(),
            );
            flights.push(serde_json::json!({"method":method,"name":name,"proposal":row["beam"],
                "generic_plan":format!("{prefix}{name}.plan.json"),"trajectory":format!("{prefix}{name}.traj.jsonl"),
                "generic_ticks":result["generic_ticks"],"timed_ticks":result["timed_ticks"]}));
        }
    }
    write_json(
        &dir.join("seed-bank.json"),
        &serde_json::json!({"verified_flights":flights.len(),"successful_proposals":proposals.len(),"flights":flights}),
    )
}

pub(super) fn render(base: &Saved, world: &World, dir: &Path) -> Result<(), String> {
    use view::{Camera, Color, LabelStyle, Scene, Stroke, WorldStyle};
    let rows: Vec<serde_json::Value> = serde_json::from_slice(
        &std::fs::read(dir.join("summary.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let cuts: Vec<serde_json::Value> =
        serde_json::from_slice(&std::fs::read(dir.join("cuts.json")).map_err(|e| e.to_string())?)
            .map_err(|e| e.to_string())?;
    let scene = Scene::new(world)?;
    let cam = Camera::fit(&[[40., 69., 73.], [155., 45., 50.]])
        .from(-65., 35.)
        .ortho()
        .margin(45.);
    let mut f = scene.frame(&cam, 1400, 900);
    f.style(
        WorldStyle::new()
            .inside([30., 35., 35.], [165., 85., 95.])
            .desaturate(0.35),
    );
    for row in rows.iter().step_by(4) {
        let path = dir.join(format!("{}_exit0.plan.json", row["name"].as_str().unwrap()));
        if let Ok(s) = read_saved(&path) {
            for (j, pair) in s.x.windows(2).enumerate() {
                let segment = cuts
                    .iter()
                    .filter(|r| s.x[j][0] > r["x"].as_f64().unwrap())
                    .count();
                let pts: Vec<_> = pair.iter().map(|x| [x[0], x[1], x[2]]).collect();
                f.polyline(
                    &pts,
                    Stroke::new(view::color::series(segment), 1.).occluded(0.6),
                );
            }
        }
    }
    let pts: Vec<_> = base
        .x
        .iter()
        .filter(|x| (40. ..=155.).contains(&x[0]))
        .map(|x| [x[0], x[1], x[2]])
        .collect();
    f.polyline(&pts, Stroke::new(Color::hex(0x22dfff), 2.).occluded(0.7));
    for row in cuts {
        let at = row["x"].as_f64().unwrap();
        let r = reference(base, at);
        let pts = [
            [at, r[1] - 4., r[2] - 4.],
            [at, r[1] + 4., r[2] - 4.],
            [at, r[1] + 4., r[2] + 4.],
            [at, r[1] - 4., r[2] + 4.],
            [at, r[1] - 4., r[2] - 4.],
        ];
        f.polyline(&pts, Stroke::new(Color::hex(0xffffff), 1.5).occluded(0.8));
        f.label(pts[1], format!("cut x={at}"), LabelStyle::default());
    }
    f.finish().save(dir.join("segments.png"))?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line() -> Saved {
        Saved {
            name: "line".into(),
            start_tick: 0,
            u: vec![[0., 0.]],
            x: vec![[40., 5., 2., 2.5, 0., 0.], [130., 5., 20., 2.5, 0., 0.]],
            signature: vec![[0, 0]; 4],
        }
    }

    #[test]
    fn pursuit_turns_toward_the_sketch_with_bounded_lead() {
        let b = line();
        let start = [54., 5., 2., 2.5, 0., 0.];
        let u = pursuit(&b, &b, start, 85., 12., 0., 10);
        let mut x = start;
        for uk in u {
            assert!(uk[0].abs() <= 65_f64.to_radians());
            x = ddp::step(&Generic::default(), &x, uk).0;
        }
        assert!(x[0] > start[0]);
        assert!(x[2] > start[2] + 1.);
    }

    #[test]
    fn masks_constrain_internal_openings_only() {
        let world = World::air(
            world::BlockPos {
                x: 20,
                y: -10,
                z: -10,
            },
            world::BlockPos {
                x: 150,
                y: 30,
                z: 30,
            },
        );
        let w = Walls::region(&world, [30, -5, -5], [135, 20, 25], 1.);
        let w = masked(&w, &line(), 85., 113.);
        assert!(w.clearance([94., 10., 2.], [94., 10., 2.]).0 < 0.);
        assert!(w.clearance([75., 10., 2.], [75., 10., 2.]).0 > 0.);
        assert!(w.clearance([94., 2., 2.], [94., 2., 2.]).0 > 0.);
    }

    #[test]
    fn exit_selection_keeps_velocity_alternatives() {
        let p = Partial {
            u: vec![],
            x: vec![[85., 60., 62., 2.5, -0.5, -0.5]],
            seams: vec![],
            rank: 1.,
        };
        let mut duplicate = p.clone();
        duplicate.rank = 2.;
        let mut other = p.clone();
        other.x[0][5] = -0.9;
        other.rank = 3.;
        let kept = retain(vec![duplicate, other, p], 3);
        assert_eq!(kept.len(), 2);
        assert_eq!(kept[0].rank, 1.);
        assert_eq!(kept[1].x[0][5], -0.9);
    }
}
