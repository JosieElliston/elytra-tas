//! Value-guided adaptive refinement of the exploratory empirical populations.
use super::*;

#[derive(Clone, Serialize)]
struct Sample {
    state: X,
    remaining: f64,
    source: String,
}
struct Values {
    cuts: Vec<Vec<Sample>>,
}
fn state_distance(a: &X, b: &X) -> f64 {
    let scales = [1.5, 3., 3., 0.25, 0.25, 0.25];
    (0..6)
        .map(|j| ((a[j] - b[j]) / scales[j]).powi(2))
        .sum::<f64>()
        / 6.
}
impl Values {
    fn new(guides: &[Saved]) -> Self {
        let cuts = CUTS
            .iter()
            .map(|&at| {
                guides
                    .iter()
                    .filter_map(|s| {
                        let i = s.x.iter().position(|x| x[0] >= at)?;
                        Some(Sample {
                            state: s.x[i],
                            remaining: (s.u.len() - i) as f64,
                            source: s.name.clone(),
                        })
                    })
                    .collect()
            })
            .collect();
        Self { cuts }
    }
    fn estimate(&self, stage: usize, state: &X) -> f64 {
        if stage >= CUTS.len() - 1 {
            return 0.;
        }
        // Three nearest observed states. This is a heuristic value estimate,
        // never an assertion that an interpolated state or suffix is feasible.
        let mut near: Vec<_> = self.cuts[stage]
            .iter()
            .map(|s| (state_distance(state, &s.state), s.remaining))
            .collect();
        near.sort_by(|a, b| a.0.total_cmp(&b.0));
        if near.is_empty() {
            return (495. - state[0]).max(0.) / state[3].max(0.5);
        }
        let mut value = 0.;
        let mut mass = 0.;
        for &(d, v) in near.iter().take(3) {
            if d < 1e-10 {
                return v;
            }
            let w = 1. / (0.05 + d);
            value += w * v;
            mass += w;
        }
        value / mass + 2. * near[0].0.sqrt()
    }
    fn score(&self, stage: usize, n: &Node) -> f64 {
        n.elapsed as f64 - [1., 1., 1., 2.][n.root] + self.estimate(stage, n.plan.x.last().unwrap())
    }
}

/// A fixed total augmentation budget, allocated by soft empirical value.
/// Every entrance still receives the broad base proposals; the cap prevents one
/// promising sample from consuming all new density.
fn budgets(scores: &[f64], total: usize, cap: usize) -> Vec<usize> {
    if scores.is_empty() {
        return vec![];
    }
    let best = scores.iter().copied().fold(f64::INFINITY, f64::min);
    let weights: Vec<_> = scores
        .iter()
        .map(|s| 0.05 + (-(s - best) / 8.).exp())
        .collect();
    let mut out = vec![0; scores.len()];
    for _ in 0..total.min(scores.len() * cap) {
        let i = (0..scores.len())
            .filter(|&i| out[i] < cap)
            .max_by(|&a, &b| {
                (weights[a] / (out[a] + 1) as f64)
                    .total_cmp(&(weights[b] / (out[b] + 1) as f64))
                    .then_with(|| b.cmp(&a))
            })
            .unwrap();
        out[i] += 1;
    }
    out
}
fn weighted_select(nodes: &[Node], scores: &[f64], lo: f64, hi: f64, width: usize) -> Vec<usize> {
    let ev: Vec<_> = nodes.iter().map(|n| exit_vector(&n.plan)).collect();
    let mut out = vec![];
    // Three quarters of the next entrance set lies in promising neighborhoods.
    // A soft crowding price retains density without repeatedly retaining the
    // same solution; one quarter remains devoted to broad local exploration.
    for _ in 0..(3 * width / 4).min(nodes.len()) {
        let next = (0..nodes.len())
            .filter(|i| !out.contains(i))
            .filter(|&i| out.iter().all(|&j| distance(&ev[i], &ev[j]) >= 0.0001))
            .min_by(|&a, &b| {
                let rank = |i: usize| {
                    scores[i]
                        + 1.5
                            * out
                                .iter()
                                .map(|&j| (-distance(&ev[i], &ev[j]) / 0.5).exp())
                                .sum::<f64>()
                };
                rank(a).total_cmp(&rank(b)).then_with(|| a.cmp(&b))
            });
        let Some(i) = next else {
            break;
        };
        out.push(i);
    }
    for i in select(nodes, lo, hi, nodes.len().min(width * 2)) {
        if out.len() >= width {
            break;
        }
        if !out.contains(&i)
            && out.iter().all(|&j| {
                distance(&ev[i], &ev[j]) >= 0.0001
                    || distance(
                        &local_vector(&nodes[i].plan, lo, hi),
                        &local_vector(&nodes[j].plan, lo, hi),
                    ) >= 0.0001
            })
        {
            out.push(i);
        }
    }
    out
}
fn guide_distance(s: &Saved, state: &X) -> f64 {
    state_distance(&reference(s, state[0]), state)
}
fn mutate(s: &Saved, j: usize) -> Saved {
    // Deterministic low-discrepancy positions cover the small neighborhood
    // instead of making identical copies of the valuable entrance.
    let phase = |a: f64| ((j + 1) as f64 * a).fract() * 2. - 1.;
    let scale = if j.is_multiple_of(3) {
        0.5
    } else if j % 3 == 1 {
        1.0
    } else {
        2.0
    };
    let mut out = augment(
        s,
        scale * phase(0.61803398875),
        scale * phase(0.41421356237),
        scale * phase(0.73205080757),
        scale * phase(0.2360679775),
        0.12 * phase(0.64575131106),
    );
    out.name = format!("density_{j}");
    let count = out.u.len();
    for (k, u) in out.u.iter_mut().enumerate() {
        let t = k as f64 / count as f64;
        u[0] = (u[0] + 0.04 * phase(0.32471795724) * (std::f64::consts::PI * t).sin())
            .clamp(-0.9, 0.9);
        u[1] = (u[1] + 0.04 * phase(0.46557123187) * (std::f64::consts::PI * t).cos())
            .clamp(-1.57, 1.57);
    }
    out
}

pub(super) fn run(
    starts: &[Saved],
    records: &[Trajectory],
    course: &Course,
    world: &World,
    runs: &Path,
    width: usize,
) -> Result<(), String> {
    let dir = runs
        .join(std::env::var("POPULATION_OUTPUT").unwrap_or_else(|_| "population-density".into()));
    std::fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
    let mut guides = vec![];
    // Four incumbent flights ensure that valuable regions absent from the broad
    // pass (especially the faster start) can inform the value estimate. They are
    // proposal guides, not reserved feasible-prefix anchors.
    for (root, experiment) in [
        "fullmap-wide",
        "fullmap-entry",
        "fullmap-sample_1",
        "fullmap-sample_2",
    ]
    .iter()
    .enumerate()
    {
        let mut s = read_saved(&runs.join(experiment).join("finish_polished.plan.json"))?;
        if s.x[0] != starts[root].x[0] || !dynamic(&s) {
            return Err("incumbent guide has mismatched start or inconsistent dynamics".into());
        }
        s.name = format!("incumbent_{root}");
        guides.push(s);
    }
    let previous: Vec<serde_json::Value> = serde_json::from_slice(
        &std::fs::read(runs.join("population/summary.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    for row in previous.iter().filter(|r| r["verified"] == true) {
        let mut s = read_saved(
            &runs
                .join("population")
                .join(format!("{}.plan.json", row["name"].as_str().unwrap())),
        )?;
        s.name = format!("learned_{}", s.name);
        guides.push(s);
    }
    let values = Values::new(&guides);
    write_json(&dir.join("value-samples.json"), &values.cuts)?;
    write_json(
        &dir.join("method.json"),
        &serde_json::json!({"method":"value-density","guide_flights":guides.len(),"incumbent_guides":4,"learned_guides":guides.len()-4,"temperature_ticks":8,"density_budget_per_entrance":4,"max_extra_sketches":16,"valuable_selection_fraction":0.75,"no_reserved_anchors":true}),
    )?;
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
            return Err("density checkpoint start mismatch".into());
        }
        if let Some(r) = reports.last() {
            front = serde_json::from_value(r["retained"].clone()).map_err(|e| e.to_string())?;
        }
        if front.iter().any(|&i| i >= arena.len()) {
            return Err("density checkpoint has missing parents".into());
        }
    }
    let completed = reports.len();
    for (stage, &at) in CUTS.iter().enumerate().skip(completed) {
        let start = Instant::now();
        let lo = if stage == 0 {
            starts
                .iter()
                .map(|s| s.x[0][0])
                .fold(f64::INFINITY, f64::min)
        } else {
            CUTS[stage - 1]
        };
        let scores: Vec<_> = front
            .iter()
            .map(|&i| {
                if stage == 0 {
                    // Match each actual start to its incumbent's observed completion.
                    guides[arena[i].root].u.len() as f64 - [1., 1., 1., 2.][arena[i].root]
                } else {
                    values.score(stage - 1, &arena[i])
                }
            })
            .collect();
        let allocation = budgets(&scores, front.len() * 4, 16);
        let exploratory = select(
            &front.iter().map(|&i| arena[i].clone()).collect::<Vec<_>>(),
            lo,
            at,
            front.len() / 4 + 1,
        );
        let points: Vec<_> = guides
            .iter()
            .flat_map(|s| {
                (0..=20).map(move |k| {
                    let p = reference(s, lo + (at - lo) * k as f64 / 20.);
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
            .enumerate()
            .flat_map_iter(|(f, &parent)| {
                let n = &arena[parent];
                let entrance = *n.plan.x.last().unwrap();
                let guide_id = (0..guides.len())
                    .min_by(|&a, &b| {
                        guide_distance(&guides[a], &entrance)
                            .total_cmp(&guide_distance(&guides[b], &entrance))
                    })
                    .unwrap();
                let guide = aligned(&guides[guide_id], entrance, at);
                let mut sketches = vec![guide.clone()];
                // A few broad proposals survive at every entrance, regardless of value.
                for j in 0..3 {
                    let angle = 2. * std::f64::consts::PI * (j as f64 / 3. + stage as f64 * 0.137);
                    sketches.push(augment(
                        &guide,
                        4. * angle.sin(),
                        6. * angle.cos(),
                        4. * angle.sin(),
                        6. * angle.cos(),
                        0.,
                    ));
                }
                if exploratory.contains(&f) {
                    sketches.extend(geometric(&guide, &walls));
                }
                for j in 0..allocation[f] {
                    sketches.push(mutate(&guide, j + stage * 19 + f * 7));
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
                        extend_seeds(&empty, &s, &walls, at, stage, parent * 64 + j, j == 0)
                            .into_iter()
                            .map(|p| Node {
                                id: 0,
                                parent: Some(parent),
                                root: n.root,
                                elapsed: n.elapsed + p.plan.u.len(),
                                guide: s.name.clone(),
                                plan: p.plan,
                            })
                            .collect::<Vec<_>>()
                    })
                    .collect::<Vec<_>>()
            })
            .collect();
        let candidate_scores: Vec<_> = generated.iter().map(|n| values.score(stage, n)).collect();
        let chosen = weighted_select(&generated, &candidate_scores, lo, at, width);
        let selected: HashSet<_> = chosen.iter().copied().collect();
        let mut archive = flate2::write::GzEncoder::new(
            std::fs::File::create(dir.join(format!("stage_{stage:02}.jsonl.gz")))
                .map_err(|e| e.to_string())?,
            flate2::Compression::fast(),
        );
        for (i, n) in generated.iter().enumerate() {
            serde_json::to_writer(&mut archive,&serde_json::json!({"index":i,"candidate":n,"propagated":selected.contains(&i),"estimated_finish":candidate_scores[i]})).map_err(|e|e.to_string())?;
            archive.write_all(b"\n").map_err(|e| e.to_string())?;
        }
        archive.finish().map_err(|e| e.to_string())?;
        let entrances = front.clone();
        front.clear();
        for i in chosen {
            let mut n = generated[i].clone();
            n.id = arena.len();
            front.push(n.id);
            arena.push(n);
        }
        let mut roots = [0; 4];
        for &i in &front {
            roots[arena[i].root] += 1;
        }
        let best = candidate_scores
            .iter()
            .copied()
            .fold(f64::INFINITY, f64::min);
        reports.push(serde_json::json!({"stage":stage,"from":lo,"to":at,"entrances":entrances,"entrance_scores":scores,"extra_sketches":allocation,"feasible":generated.len(),"retained":front,"roots":roots,"best_estimated_finish":best,"seconds":start.elapsed().as_secs_f64()}));
        checkpoint(&dir, "nodes", &arena)?;
        checkpoint(&dir, "construction", &reports)?;
        println!(
            "density stage {stage} x={at}: {} feasible, {} retained, roots {roots:?}, predicted best {best:.2} ({:.1}s)",
            generated.len(),
            front.len(),
            start.elapsed().as_secs_f64()
        );
        if front.is_empty() {
            return Err(format!("density population empty at {at}"));
        }
    }
    let complete: Vec<_> = front
        .iter()
        .map(|&id| {
            let mut s = reconstruct(&arena, id, starts)?;
            s.name = format!("density_{id:05}");
            if !dynamic(&s) {
                return Err("density reconstruction violates dynamics".into());
            }
            s.write(&dir)?;
            Ok(serde_json::json!({"id":id,"root":arena[id].root,"plan":s.name}))
        })
        .collect::<Result<_, String>>()?;
    write_json(&dir.join("complete.json"), &complete)?;
    refine(course, world, &dir, starts, records, width)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn valuable_entrances_get_more_density_without_zeroing_exploration() {
        let b = budgets(&[325., 330., 345., 380.], 16, 16);
        assert_eq!(b.iter().sum::<usize>(), 16);
        assert!(b[0] > b[1]);
        assert!(b[1] > b[3]);
    }
    #[test]
    fn density_caps_prevent_one_entrance_from_absorbing_budget() {
        let b = budgets(&[0., 100., 200., 300.], 32, 12);
        assert_eq!(b.iter().sum::<usize>(), 32);
        assert_eq!(b[0], 12);
        assert!(b.iter().all(|&n| n <= 12));
    }
    #[test]
    fn value_selection_keeps_dense_good_states_and_an_exploratory_outlier() {
        let nodes: Vec<_> = [0., 0.4, 0.8, 10., 30., 100.]
            .into_iter()
            .enumerate()
            .map(|(id, y)| Node {
                id,
                parent: None,
                root: 0,
                elapsed: 1,
                guide: String::new(),
                plan: Saved {
                    name: id.to_string(),
                    start_tick: 0,
                    u: vec![[0., 0.]],
                    x: vec![[0., y, 0., 1., 0., 0.], [10., y, 0., 1., 0., 0.]],
                    signature: vec![],
                },
            })
            .collect();
        let selected = weighted_select(&nodes, &[300., 305., 310., 350., 400., 500.], 0., 10., 4);
        assert_eq!(&selected[..3], &[0, 1, 2]);
        assert!(selected.contains(&5));
    }
    #[test]
    fn suffix_value_reproduces_a_sample_without_using_optimized_cost_on_old_states() {
        let state = [10., 30., 40., 2., -0.3, 0.];
        let v = Values {
            cuts: vec![vec![Sample {
                state,
                remaining: 100.,
                source: "actual".into(),
            }]],
        };
        assert_eq!(v.estimate(0, &state), 100.);
    }
}
