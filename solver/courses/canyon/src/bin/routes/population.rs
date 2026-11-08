//! Forward empirical segment populations. Broad exploration selects local
//! geometry and exit coverage; density refinement adds empirical suffix values.
//! Earlier geometry is retained for reconstruction, not diversity quotas.
use super::*;
use std::io::Write;
#[path = "density.rs"]
mod density;

#[derive(Clone, Serialize, Deserialize)]
struct Node {
    id: usize,
    parent: Option<usize>,
    root: usize,
    elapsed: usize,
    guide: String,
    plan: Saved,
}

fn exit_vector(s: &Saved) -> Vec<f64> {
    let e = s.x.last().unwrap();
    // Actual tick-end states, including their velocities, are the support samples.
    vec![e[1] / 2., e[2] / 2., e[3] / 0.2, e[4] / 0.2, e[5] / 0.2]
}
fn local_vector(s: &Saved, lo: f64, hi: f64) -> Vec<f64> {
    if s.x.len() == 1 {
        return (0..7)
            .flat_map(|_| [s.x[0][1] / 2., s.x[0][2] / 2.])
            .collect();
    }
    path_vector(s, lo, hi).into_iter().map(|v| v / 2.).collect()
}

/// Alternate exit support and local route coverage, without origin/history/time
/// quotas. Near-duplicates have no extra weight. Runtime is O(N * width).
fn select(nodes: &[Node], lo: f64, hi: f64, width: usize) -> Vec<usize> {
    if nodes.is_empty() {
        return vec![];
    }
    let ev: Vec<_> = nodes.iter().map(|n| exit_vector(&n.plan)).collect();
    let pv: Vec<_> = nodes
        .iter()
        .map(|n| local_vector(&n.plan, lo, hi))
        .collect();
    let first = (0..nodes.len())
        .min_by_key(|&i| nodes[i].plan.u.len())
        .unwrap();
    let mut out = vec![first];
    let mut de = vec![f64::INFINITY; nodes.len()];
    let mut dp = de.clone();
    while out.len() < width.min(nodes.len()) {
        let last = *out.last().unwrap();
        for i in 0..nodes.len() {
            de[i] = de[i].min(distance(&ev[i], &ev[last]));
            dp[i] = dp[i].min(distance(&pv[i], &pv[last]));
        }
        let next = (0..nodes.len())
            .filter(|i| !out.contains(i) && (de[*i] >= 0.0001 || dp[*i] >= 0.0001))
            .max_by(|&a, &b| {
                let scores = if out.len() % 2 == 1 { &de } else { &dp };
                scores[a]
                    .total_cmp(&scores[b])
                    .then_with(|| nodes[b].plan.u.len().cmp(&nodes[a].plan.u.len()))
            });
        let Some(i) = next else {
            break;
        };
        if de[i] < 0.0001 && dp[i] < 0.0001 {
            break;
        }
        out.push(i);
    }
    out
}

/// Smoothly align a sparse bootstrap guide to a reachable entrance. This is
/// painting, not a dynamically feasible state interpolation.
fn aligned(source: &Saved, entrance: X, at: f64) -> Saved {
    let lo = entrance[0];
    let initial = reference(source, lo);
    let n = (((at - lo) / entrance[3].max(0.6)).ceil() as usize).clamp(5, 160);
    let mut x: Vec<X> = (0..=n)
        .map(|i| {
            let t = i as f64 / n as f64;
            let mut p = reference(source, lo + t * (at - lo));
            p[0] = lo + t * (at - lo);
            let dt = t * (at - lo) / entrance[3].max(0.6);
            let memory = (-dt / 12.).exp();
            for j in [1, 2] {
                let dv = entrance[j + 3] - initial[j + 3];
                p[j] += entrance[j] - initial[j] + 12. * dv * (1. - memory);
                p[j + 3] += dv * memory;
            }
            p
        })
        .collect();
    x[0] = entrance;
    let u = resample(&tape_between(source, lo, at), n);
    Saved {
        name: "aligned".into(),
        start_tick: 0,
        x,
        u,
        signature: vec![],
    }
}
fn augment(source: &Saved, by: f64, bz: f64, ey: f64, ez: f64, v: f64) -> Saved {
    let mut s = source.clone();
    s.name = format!("augment_{by}_{bz}_{ey}_{ez}_{v}");
    let lo = s.x[0][0];
    let len = s.x.last().unwrap()[0] - lo;
    for x in &mut s.x {
        let t = (x[0] - lo) / len;
        let bump = (std::f64::consts::PI * t).sin().powi(2);
        let smooth = t * t * (3. - 2. * t);
        x[1] += by * bump + ey * smooth;
        x[2] += bz * bump + ez * smooth;
        x[3] = (x[3] + v * smooth).max(0.4);
    }
    s
}

#[derive(Clone)]
struct Sketch {
    points: Vec<X>,
    cost: f64,
    cell: (i32, i32),
}
/// Layered free-space search around an aligned guide. Endpoint spread is grown
/// from geometry, not copied from completed recordings. The generous geometric
/// slope bounds are only initializers; DDP must find actual inputs afterward.
fn geometric(s: &Saved, w: &Walls) -> Vec<Saved> {
    let lo = s.x[0][0];
    let hi = s.x.last().unwrap()[0];
    let steps = (((hi - lo) / 5.).ceil() as usize).max(2);
    let mut front = vec![Sketch {
        points: vec![s.x[0]],
        cost: 0.,
        cell: (0, 0),
    }];
    for k in 1..=steps {
        let at = lo + (hi - lo) * k as f64 / steps as f64;
        let center = reference(s, at);
        let mut next: HashMap<(i32, i32), Sketch> = HashMap::new();
        for p in &front {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let cell = (p.cell.0 + dy, p.cell.1 + dz);
                    if cell.0.abs() > 6 || cell.1.abs() > 6 {
                        continue;
                    }
                    let mut x = center;
                    x[1] += 2. * cell.0 as f64;
                    x[2] += 2. * cell.1 as f64;
                    let a = *p.points.last().unwrap();
                    let from = [a[0], a[1], a[2]];
                    let to = [x[0], x[1], x[2]];
                    if !w.covers(to) || w.segment_clearance(from, to).0 < 0.08 {
                        continue;
                    }
                    let cost = p.cost
                        + (x[1] - a[1]).powi(2)
                        + (x[2] - a[2]).powi(2)
                        + 0.02 * ((cell.0 * cell.0 + cell.1 * cell.1) as f64);
                    if next.get(&cell).is_some_and(|q| q.cost <= cost) {
                        continue;
                    }
                    let mut points = p.points.clone();
                    points.push(x);
                    next.insert(cell, Sketch { points, cost, cell });
                }
            }
        }
        front = next.into_values().collect();
        // Hash iteration must not make experiments nondeterministic.
        front.sort_by_key(|p| p.cell);
        if front.is_empty() {
            return vec![];
        }
    }
    let mut chosen = vec![
        front
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| a.cost.total_cmp(&b.cost))
            .unwrap()
            .0,
    ];
    while chosen.len() < 6.min(front.len()) {
        let i = (0..front.len())
            .filter(|i| !chosen.contains(i))
            .max_by(|&a, &b| {
                let score = |i: usize| {
                    chosen
                        .iter()
                        .map(|&j| {
                            front[i]
                                .points
                                .iter()
                                .zip(&front[j].points)
                                .map(|(a, b)| (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2))
                                .sum::<f64>()
                        })
                        .fold(f64::INFINITY, f64::min)
                };
                score(a).total_cmp(&score(b))
            })
            .unwrap();
        chosen.push(i);
    }
    chosen
        .into_iter()
        .enumerate()
        .map(|(i, j)| {
            let x = front[j].points.clone();
            Saved {
                name: format!("geometry_{i}"),
                u: resample(&s.u, x.len() - 1),
                x,
                start_tick: 0,
                signature: vec![],
            }
        })
        .collect()
}

fn reconstruct(arena: &[Node], id: usize, starts: &[Saved]) -> Result<Saved, String> {
    let mut chain = vec![];
    let mut cursor = &arena[id];
    let root = cursor.root;
    while let Some(parent) = cursor.parent {
        chain.push(cursor);
        cursor = &arena[parent];
    }
    let mut full = Saved {
        name: format!("population_{id:05}"),
        start_tick: starts[root].start_tick,
        u: vec![],
        x: vec![starts[root].x[0]],
        signature: vec![],
    };
    for n in chain.into_iter().rev() {
        full = join(&full, &n.plan.plan(), full.name.clone())
            .ok_or("disconnected population transition")?;
    }
    Ok(full)
}

fn checkpoint(dir: &Path, name: &str, data: &impl Serialize) -> Result<(), String> {
    let temporary = dir.join(format!("{name}.json.tmp"));
    write_json(&temporary, data)?;
    std::fs::rename(temporary, dir.join(format!("{name}.json"))).map_err(|e| e.to_string())
}

fn bootstrap(
    base: &Saved,
    rec: &Trajectory,
    course: &Course,
    world: &World,
    runs: &Path,
) -> Result<(Vec<Saved>, Vec<Trajectory>), String> {
    // Four bootstrap references, not the 277-flight bank. Their interiors are
    // only rough centerlines; every entrance comes from an actual parent exit.
    let mut starts = vec![
        base.clone(),
        read_saved(&runs.join("fullmap-entry/baseline.plan.json"))?,
    ];
    let fast_rec = Trajectory::read(&runs.join("fullmap-entry/entry.traj.jsonl"))?;
    let mut records = vec![rec.clone(), fast_rec];
    for name in ["sample_1", "sample_2"] {
        let (r, s) = sample_entry(name, course, world, runs)?;
        starts.push(s);
        records.push(r);
    }
    Ok((starts, records))
}

pub(super) fn densify(
    base: &Saved,
    rec: &Trajectory,
    course: &Course,
    world: &World,
    runs: &Path,
    width: usize,
) -> Result<(), String> {
    let (starts, records) = bootstrap(base, rec, course, world, runs)?;
    density::run(&starts, &records, course, world, runs, width)
}

pub(super) fn run(
    base: &Saved,
    rec: &Trajectory,
    course: &Course,
    world: &World,
    runs: &Path,
    width: usize,
    refine_only: bool,
) -> Result<(), String> {
    let dir = runs.join(std::env::var("POPULATION_OUTPUT").unwrap_or_else(|_| "population".into()));
    std::fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
    let (starts, records) = bootstrap(base, rec, course, world, runs)?;
    if refine_only {
        return refine(course, world, &dir, &starts, &records, width);
    }
    let mut arena: Vec<Node> = starts
        .iter()
        .enumerate()
        .map(|(root, s)| Node {
            id: root,
            parent: None,
            root,
            elapsed: 0,
            guide: "observed_start".into(),
            plan: Saved {
                name: format!("start_{root}"),
                start_tick: s.start_tick,
                u: vec![],
                x: vec![s.x[0]],
                signature: vec![],
            },
        })
        .collect();
    let mut front: Vec<usize> = (0..starts.len()).collect();
    let mut reports: Vec<serde_json::Value> = vec![];
    if std::env::var_os("POPULATION_RESUME").is_some() {
        arena = serde_json::from_slice(
            &std::fs::read(dir.join("nodes.json")).map_err(|e| e.to_string())?,
        )
        .map_err(|e| e.to_string())?;
        reports = serde_json::from_slice(
            &std::fs::read(dir.join("construction.json")).map_err(|e| e.to_string())?,
        )
        .map_err(|e| e.to_string())?;
        if arena.len() < starts.len()
            || arena.iter().enumerate().any(|(i, n)| n.id != i)
            || starts
                .iter()
                .enumerate()
                .any(|(i, s)| arena[i].plan.x[0] != s.x[0])
        {
            return Err("population checkpoint does not match the bootstrap starts".into());
        }
        if let Some(last) = reports.last() {
            front = serde_json::from_value(last["retained"].clone()).map_err(|e| e.to_string())?;
        }
    }
    if front.iter().any(|&id| id >= arena.len()) {
        return Err("population checkpoint has missing predecessor nodes".into());
    }
    let completed = reports.len();
    for (stage, &at) in CUTS.iter().enumerate().skip(completed) {
        let begun = Instant::now();
        let lo = if stage == 0 {
            starts
                .iter()
                .map(|s| s.x[0][0])
                .fold(f64::INFINITY, f64::min)
        } else {
            CUTS[stage - 1]
        };
        let points: Vec<_> = starts
            .iter()
            .flat_map(|s| {
                (0..=30).map(move |k| {
                    let p = reference(s, lo + (at - lo) * k as f64 / 30.);
                    [p[0], p[1], p[2]]
                })
            })
            .chain(front.iter().map(|&i| {
                let x = arena[i].plan.x.last().unwrap();
                [x[0], x[1], x[2]]
            }))
            .collect();
        let walls = Walls::around(world, &points, 26., 1.);
        let generated: Vec<Node> = front
            .par_iter()
            .flat_map_iter(|&parent| {
                let root = arena[parent].root;
                let elapsed = arena[parent].elapsed;
                let entrance = *arena[parent].plan.x.last().unwrap();
                let reference_id = (0..starts.len())
                    .min_by(|&a, &b| {
                        let dist = |i| {
                            let r = reference(&starts[i], entrance[0]);
                            (r[1] - entrance[1]).powi(2) + (r[2] - entrance[2]).powi(2)
                        };
                        dist(a).total_cmp(&dist(b))
                    })
                    .unwrap();
                let guide = aligned(&starts[reference_id], entrance, at);
                let mut sketches = vec![guide.clone()];
                sketches.extend(geometric(&guide, &walls));
                for (by, bz, ey, ez, v) in [
                    (4., 0., 4., 0., 0.2),
                    (-4., 0., -4., 0., -0.2),
                    (0., 6., 0., 6., 0.2),
                    (0., -6., 0., -6., -0.2),
                    (6., 6., 4., 4., 0.),
                    (6., -6., 4., -4., 0.),
                    (-6., 6., -4., 4., 0.),
                    (-6., -6., -4., -4., 0.),
                    (10., 0., 8., 0., -0.3),
                    (0., 10., 0., 10., 0.),
                    (0., -10., 0., -10., 0.),
                ] {
                    sketches.push(augment(&guide, by, bz, ey, ez, v));
                }
                let empty = Prefix {
                    plan: Saved {
                        name: "entrance".into(),
                        start_tick: 0,
                        u: vec![],
                        x: vec![entrance],
                        signature: vec![],
                    },
                    choices: vec![],
                    parent: String::new(),
                    rank: 0.,
                    anchor: false,
                };
                sketches
                    .into_iter()
                    .enumerate()
                    .flat_map(|(j, s)| {
                        extend_seeds(&empty, &s, &walls, at, stage, parent * 32 + j, j == 0)
                            .into_iter()
                            .map(move |p| Node {
                                id: 0,
                                parent: Some(parent),
                                root,
                                elapsed: elapsed + p.plan.u.len(),
                                guide: s.name.clone(),
                                plan: p.plan,
                            })
                            .collect::<Vec<_>>()
                    })
                    .collect::<Vec<_>>()
            })
            .collect();
        let ids = select(&generated, lo, at, width);
        let selected_set: HashSet<_> = ids.iter().copied().collect();
        let file = std::fs::File::create(dir.join(format!("stage_{stage:02}.jsonl.gz")))
            .map_err(|e| e.to_string())?;
        let mut archive = flate2::write::GzEncoder::new(file, flate2::Compression::fast());
        for (i, n) in generated.iter().enumerate() {
            serde_json::to_writer(
                &mut archive,
                &serde_json::json!({"index":i,"candidate":n,"propagated":selected_set.contains(&i)}),
            )
            .map_err(|e| e.to_string())?;
            archive.write_all(b"\n").map_err(|e| e.to_string())?;
        }
        archive.finish().map_err(|e| e.to_string())?;
        let entrances = front.clone();
        front.clear();
        for i in ids {
            let mut n = generated[i].clone();
            n.id = arena.len();
            front.push(n.id);
            arena.push(n);
        }
        let mut roots = [0; 4];
        for &i in &front {
            roots[arena[i].root] += 1;
        }
        reports.push(serde_json::json!({"stage":stage,"from":lo,"to":at,"entrances":entrances,"feasible":generated.len(),"retained":front,"roots":roots,"seconds":begun.elapsed().as_secs_f64()}));
        // Publish nodes first; the report is the checkpoint commit marker.
        checkpoint(&dir, "nodes", &arena)?;
        checkpoint(&dir, "construction", &reports)?;
        println!(
            "population stage {stage} {lo}..{at}: {} feasible, {} retained, roots {roots:?} ({:.1}s)",
            generated.len(),
            front.len(),
            begun.elapsed().as_secs_f64()
        );
        if front.is_empty() {
            return Err(format!("population empty at {at}"));
        }
    }
    let complete: Vec<_> = front
        .iter()
        .map(|&id| {
            let s = reconstruct(&arena, id, &starts)?;
            if !dynamic(&s) {
                return Err("reconstructed population flight violates generic dynamics".into());
            }
            s.write(&dir)?;
            Ok(serde_json::json!({"id":id,"root":arena[id].root,"plan":s.name}))
        })
        .collect::<Result<_, String>>()?;
    write_json(&dir.join("complete.json"), &complete)?;
    refine(course, world, &dir, &starts, &records, width)
}

fn refine(
    course: &Course,
    world: &World,
    dir: &Path,
    starts: &[Saved],
    records: &[Trajectory],
    count: usize,
) -> Result<(), String> {
    let complete: Vec<serde_json::Value> = serde_json::from_slice(
        &std::fs::read(dir.join("complete.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let all: Vec<_> = complete
        .iter()
        .map(|row| read_saved(&dir.join(format!("{}.plan.json", row["plan"].as_str().unwrap()))))
        .collect::<Result<_, _>>()?;
    let nodes: Vec<_> = all
        .iter()
        .enumerate()
        .map(|(i, s)| Node {
            id: i,
            parent: None,
            root: 0,
            elapsed: s.u.len(),
            guide: String::new(),
            plan: s.clone(),
        })
        .collect();
    let chosen = select(&nodes, -240., 495., count);
    let rows: Vec<_> = chosen
        .par_iter()
        .map(|&i| {
            let source = &all[i];
            let root = complete[i]["root"].as_u64().unwrap() as usize;
            let pts: Vec<_> = source.x.iter().map(|x| [x[0], x[1], x[2]]).collect();
            let walls = Walls::around(world, &pts, 18., 1.);
            let pb = gate(&walls, source.x[0]);
            let p = improve(&pb, &source.plan(), 3);
            let saved = Saved {
                name: format!("refined_{i:03}"),
                start_tick: starts[root].start_tick,
                u: p.u,
                x: p.x,
                signature: vec![],
            };
            let result = saved
                .write(dir)
                .and_then(|_| export(&saved, &records[root], course, world, &walls, dir));
            let mut row = result.unwrap_or_else(
                |e| serde_json::json!({"name":saved.name,"verified":false,"error":e}),
            );
            row["root"] = serde_json::json!(root);
            row["source"] = serde_json::json!(source.name);
            println!(
                "population refined {}: {} ticks, verified {}",
                saved.name, row["timed_ticks"], row["verified"]
            );
            row
        })
        .collect();
    write_json(&dir.join("summary.json"), &rows)?;
    if let Some(best) = rows
        .iter()
        .filter(|r| r["verified"] == true)
        .min_by(|a, b| {
            a["generic_ticks"]
                .as_f64()
                .unwrap()
                .total_cmp(&b["generic_ticks"].as_f64().unwrap())
        })
    {
        let root = best["root"].as_u64().unwrap() as usize;
        let source =
            read_saved(&dir.join(format!("{}.plan.json", best["name"].as_str().unwrap())))?;
        let points: Vec<_> = source.x.iter().map(|x| [x[0], x[1], x[2]]).collect();
        let walls = Walls::around(world, &points, 18., 1.);
        let p = improve(&gate(&walls, source.x[0]), &source.plan(), 4);
        let saved = Saved {
            name: "population_best".into(),
            start_tick: source.start_tick,
            u: p.u,
            x: p.x,
            signature: vec![],
        };
        saved.write(dir)?;
        let mut row = export(&saved, &records[root], course, world, &walls, dir)?;
        row["root"] = serde_json::json!(root);
        row["source"] = best["name"].clone();
        write_json(&dir.join("best-result.json"), &row)?;
        println!(
            "population best polished: {} ticks, verified {}",
            row["timed_ticks"], row["verified"]
        );
    }
    Ok(())
}

pub(super) fn render(world: &World, runs: &Path) -> Result<(), String> {
    let dir = runs.join(std::env::var("POPULATION_OUTPUT").unwrap_or_else(|_| "population".into()));
    let reports: Vec<serde_json::Value> = serde_json::from_slice(
        &std::fs::read(dir.join("construction.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let scene = Scene::new(world)?;
    let mut data = vec![];
    for report in &reports {
        let stage = report["stage"].as_u64().unwrap() as usize;
        let hi = report["to"].as_f64().unwrap();
        let file = std::fs::File::open(dir.join(format!("stage_{stage:02}.jsonl.gz")))
            .map_err(|e| e.to_string())?;
        let decoder = flate2::read::GzDecoder::new(file);
        let mut candidates: Vec<(Node, bool)> = vec![];
        for line in std::io::BufRead::lines(std::io::BufReader::new(decoder)) {
            let row: serde_json::Value = serde_json::from_str(&line.map_err(|e| e.to_string())?)
                .map_err(|e| e.to_string())?;
            let node: Node =
                serde_json::from_value(row["candidate"].clone()).map_err(|e| e.to_string())?;
            candidates.push((node, row["propagated"].as_bool().unwrap()));
        }
        let selected: Vec<_> = candidates.iter().filter(|(_, yes)| *yes).collect();
        let points: Vec<_> = selected
            .iter()
            .flat_map(|(n, _)| n.plan.x.iter().map(|x| [x[0], x[1], x[2]]))
            .collect();
        let crosses: Vec<_> = candidates
            .iter()
            .map(|(n, _)| {
                crossing_at(&n.plan, hi).unwrap_or_else(|| {
                    let x = n.plan.x.last().unwrap();
                    [hi, x[1], x[2]]
                })
            })
            .collect();
        let ylo = crosses.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min) - 3.;
        let yhi = crosses
            .iter()
            .map(|p| p[1])
            .fold(f64::NEG_INFINITY, f64::max)
            + 3.;
        let zlo = crosses.iter().map(|p| p[2]).fold(f64::INFINITY, f64::min) - 3.;
        let zhi = crosses
            .iter()
            .map(|p| p[2])
            .fold(f64::NEG_INFINITY, f64::max)
            + 3.;
        let measured_walls = Walls::around(world, &points, 4., 1.);
        let near_wall = selected
            .iter()
            .filter(|(n, _)| gate(&measured_walls, n.plan.x[0]).worst(&n.plan.x, &n.plan.u) < 0.2)
            .count();
        let cameras = [
            Camera::fit(&points).from(-65., 25.).ortho().margin(25.),
            Camera::side(&[[hi, ylo, zlo], [hi, yhi, zhi]], -90.).margin(25.),
        ];
        let mut views = vec![];
        for (mode, cam) in cameras.iter().enumerate() {
            let mut frame = scene.frame(cam, 900, 540);
            let mut style = WorldStyle::new().desaturate(0.65);
            if mode == 1 {
                style = style
                    .collision()
                    .slice(0, hi - 0.5, hi + 0.5)
                    .inside([hi - 1., ylo - 2., zlo - 2.], [hi + 1., yhi + 2., zhi + 2.]);
            } else {
                let min: [f64; 3] = std::array::from_fn(|i| {
                    points.iter().map(|p| p[i]).fold(f64::INFINITY, f64::min) - 5.
                });
                let max: [f64; 3] = std::array::from_fn(|i| {
                    points
                        .iter()
                        .map(|p| p[i])
                        .fold(f64::NEG_INFINITY, f64::max)
                        + 5.
                });
                style = style.inside(min, max);
            }
            frame.style(style);
            let view = frame.view().clone();
            let project = |p: [f64; 3]| {
                view.project(p)
                    .map(|q| [(q[0] * 2.).round() as i32, (q[1] * 2.).round() as i32])
            };
            let cloud: Vec<_> = crosses
                .iter()
                .zip(&candidates)
                .filter_map(|(&p, (n, sel))| {
                    project(p).map(|p| serde_json::json!([p[0], p[1], n.root, *sel]))
                })
                .collect();
            let paths:Vec<_>=selected.iter().map(|(n,_)|{
                let mut legs=vec![[n.plan.x[0][0],n.plan.x[0][1],n.plan.x[0][2]]];
                for (k,&u) in n.plan.u.iter().enumerate(){let (_,ps)=ddp::step(&Generic::default(),&n.plan.x[k],u);legs.extend(ps.into_iter().skip(1));}
                let line:Vec<_>=legs.into_iter().filter_map(project).collect();
                serde_json::json!({"root":n.root,"parent":n.parent,"guide":n.guide,"points":line})
            }).collect();
            let image = dir.join(format!("stage_{stage:02}_{mode}.png"));
            frame.finish().save(&image)?;
            views.push(
                serde_json::json!({"image":image.to_string_lossy(),"cloud":cloud,"paths":paths}),
            );
        }
        data.push(serde_json::json!({"report":report,"views":views,"near_wall":near_wall}));
    }
    let summary: serde_json::Value = std::fs::read(dir.join("summary.json"))
        .ok()
        .and_then(|b| serde_json::from_slice(&b).ok())
        .unwrap_or(serde_json::json!([]));
    write_json(
        &dir.join("viewer-data.json"),
        &serde_json::json!({"stages":data,"summary":summary}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    fn node(id: usize, y: f64, z: f64) -> Node {
        let x = vec![[0., y, z, 1., 0., 0.], [10., y, z, 1., 0., 0.]];
        Node {
            id,
            parent: None,
            root: 0,
            elapsed: 1,
            guide: String::new(),
            plan: Saved {
                name: id.to_string(),
                start_tick: 0,
                x,
                u: vec![[0., 0.]],
                signature: vec![],
            },
        }
    }
    #[test]
    fn root_entrances_can_be_selected_before_any_controls_exist() {
        let mut nodes = vec![node(0, 0., 0.), node(1, 10., 0.), node(2, 0., 10.)];
        for n in &mut nodes {
            n.plan.u.clear();
            n.plan.x.truncate(1);
        }
        assert_eq!(select(&nodes, 0., 10., 3).len(), 3);
    }
    #[test]
    fn selection_ignores_ancestry_and_elapsed_time() {
        let mut ns = vec![
            node(0, 0., 0.),
            node(1, 0., 8.),
            node(2, 8., 0.),
            node(3, 8., 8.),
        ];
        let a = select(&ns, 0., 10., 3);
        for n in &mut ns {
            n.root = 3;
            n.parent = Some(999);
            n.elapsed = 10000 - n.id;
        }
        assert_eq!(a, select(&ns, 0., 10., 3));
    }
    #[test]
    fn duplicates_do_not_occupy_population() {
        let ns = vec![node(0, 0., 0.), node(1, 0., 0.), node(2, 0., 8.)];
        assert_eq!(select(&ns, 0., 10., 8).len(), 2);
    }
    #[test]
    fn alignment_carries_the_empirical_position_offset_forward() {
        let n = node(0, 0., 0.);
        let mut entrance = n.plan.x[0];
        entrance[1] = 7.;
        entrance[2] = -5.;
        let s = aligned(&n.plan, entrance, 10.);
        assert_eq!(s.x[0], entrance);
        assert_eq!(s.x.last().unwrap()[1], 7.);
        assert_eq!(s.x.last().unwrap()[2], -5.);
    }
    #[test]
    fn reconstructed_transitions_are_dynamically_continuous() {
        let x0 = [0., 50., 0., 1., -0.1, 0.];
        let u = [0., 0.2];
        let x1 = ddp::step(&Generic::default(), &x0, u).0;
        let x2 = ddp::step(&Generic::default(), &x1, u).0;
        let make = |id, parent, xs: Vec<X>, us: Vec<U>| Node {
            id,
            parent,
            root: 0,
            elapsed: id,
            guide: String::new(),
            plan: Saved {
                name: id.to_string(),
                start_tick: 0,
                x: xs,
                u: us,
                signature: vec![],
            },
        };
        let mut arena = vec![
            make(0, None, vec![x0], vec![]),
            make(1, Some(0), vec![x0, x1], vec![u]),
            make(2, Some(1), vec![x1, x2], vec![u]),
        ];
        let starts = vec![arena[0].plan.clone()];
        let full = reconstruct(&arena, 2, &starts).unwrap();
        assert_eq!(full.x, vec![x0, x1, x2]);
        assert!(dynamic(&full));
        arena[2].plan.x[0][3] += 0.01;
        assert!(reconstruct(&arena, 2, &starts).is_err());
    }

    #[test]
    fn augmentation_changes_exit_without_changing_entrance() {
        let n = node(0, 0., 0.);
        let s = augment(&n.plan, 4., 6., 8., 10., 0.3);
        assert_eq!(s.x[0], n.plan.x[0]);
        assert_eq!(s.x[1][1], 8.);
        assert_eq!(s.x[1][2], 10.);
    }
}
