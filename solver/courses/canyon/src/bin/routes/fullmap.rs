//! Full-course route sketches, open cuts, and construction from the startbox.
use super::*;
#[path = "population.rs"]
mod population;
use std::io::{BufRead, BufReader};
use view::{Camera, Color, Image, Scene, Stroke, TextStyle, WorldStyle};

#[derive(Clone, Deserialize, Serialize)]
struct Recorded {
    id: String,
    player: String,
    outcome: String,
    time: Option<f64>,
    end_i: usize,
    timer_i: usize,
    t: Vec<usize>,
    xyz: Vec<[f64; 3]>,
    yaw: Vec<f64>,
    pitch: Vec<f64>,
}
fn records(runs: &Path) -> Result<Vec<Recorded>, String> {
    let f = std::fs::File::open(runs.join("timer_runs.jsonl.gz")).map_err(|e| e.to_string())?;
    let mut out = Vec::new();
    for line in BufReader::new(flate2::read::GzDecoder::new(f)).lines() {
        let r: Recorded =
            serde_json::from_str(&line.map_err(|e| e.to_string())?).map_err(|e| e.to_string())?;
        if r.outcome == "finish" {
            out.push(r);
        }
    }
    out.sort_by(|a, b| a.time.unwrap_or(999.).total_cmp(&b.time.unwrap_or(999.)));
    Ok(out)
}
fn point(path: &[[f64; 3]], at: f64) -> Option<[f64; 3]> {
    path.windows(2).find_map(|p| {
        if p[0][0] <= at && p[1][0] > at {
            let t = (at - p[0][0]) / (p[1][0] - p[0][0]);
            Some(std::array::from_fn(|i| p[0][i] + t * (p[1][i] - p[0][i])))
        } else {
            None
        }
    })
}
fn survey(base: &Saved, world: &World, runs: &Path, dir: &Path) -> Result<(), String> {
    let rs = records(runs)?;
    let scene = Scene::new(world)?;
    let mut panels = Vec::new();
    for (lo, hi) in [
        (-270_f64, -180_f64),
        (-180., -70.),
        (-70., 54.),
        (54., 145.),
        (145., 245.),
        (245., 340.),
        (340., 430.),
        (430., 500.),
    ] {
        let ps: Vec<_> = base
            .x
            .iter()
            .filter(|x| x[0] >= lo && x[0] <= hi)
            .map(|x| [x[0], x[1], x[2]])
            .collect();
        let min: [f64; 3] =
            std::array::from_fn(|i| ps.iter().map(|p| p[i]).fold(f64::INFINITY, f64::min) - 18.);
        let max: [f64; 3] = std::array::from_fn(|i| {
            ps.iter().map(|p| p[i]).fold(f64::NEG_INFINITY, f64::max) + 18.
        });
        let w = Walls::region(
            world,
            min.map(|v| v.floor() as i32),
            max.map(|v| v.ceil() as i32),
            8.,
        );
        let mut rows = Vec::new();
        for at in lo.ceil() as i32 + 5..hi.floor() as i32 - 4 {
            let mut clears = Vec::new();
            for r in &rs {
                if let Some(p) = point(&r.xyz[r.timer_i..=r.end_i], at as f64) {
                    let c = (-3..=3)
                        .map(|dx| {
                            let p = point(&r.xyz[r.timer_i..=r.end_i], at as f64 + dx as f64)
                                .unwrap_or(p);
                            if w.covers(p) { w.clearance(p, p).0 } else { 0. }
                        })
                        .fold(f64::INFINITY, f64::min);
                    clears.push(c);
                }
            }
            clears.sort_by(f64::total_cmp);
            let p = reference(base, at as f64);
            let c = (-3..=3)
                .map(|dx| {
                    let p = reference(base, at as f64 + dx as f64);
                    w.clearance([p[0], p[1], p[2]], [p[0], p[1], p[2]]).0
                })
                .fold(f64::INFINITY, f64::min);
            rows.push(serde_json::json!({"x":at,"baseline":c,"p25":clears.get(clears.len()/4),"median":clears.get(clears.len()/2),"position":&p[..3]}));
        }
        write_json(&dir.join(format!("survey_{}.json", lo as i32)), &rows)?;
        for (name, cam) in [
            (
                "perspective",
                Camera::fit(&ps).from(-45., 25.).ortho().margin(45.),
            ),
            ("side", Camera::side(&ps, 0.).margin(45.)),
        ] {
            let mut f = scene.frame(&cam, 1200, 650);
            f.style(WorldStyle::new().inside(min, max).desaturate(0.65));
            for (i, r) in rs.iter().enumerate() {
                let path: Vec<_> = r.xyz[r.timer_i..=r.end_i]
                    .iter()
                    .copied()
                    .filter(|p| p[0] >= lo && p[0] <= hi)
                    .collect();
                f.polyline(
                    &path,
                    Stroke::new(view::color::series(i % 6).alpha(0.35), 1.).occluded(0.8),
                );
            }
            f.polyline(&ps, Stroke::new(Color::hex(0x20eaff), 3.).occluded(1.));
            f.text(
                [15., 15.],
                format!("x {lo}..{hi}: {name}; 141 completed records + baseline (cyan)"),
                TextStyle::default(),
            );
            view::tools::rulers(&mut f);
            let img = f.finish();
            img.save(dir.join(format!("map_{}_{}.png", lo as i32, name)))?;
            panels.push(img);
        }
    }
    Image::grid(&panels, 2).save(dir.join("map-survey.png"))?;
    Ok(())
}

const CUTS: [f64; 14] = [
    -240., -150., -40., 54., 85., 113., 160., 203., 235., 260., 330., 416., 464., 495.,
];

fn guides(runs: &Path) -> Result<Vec<Saved>, String> {
    let mut out = Vec::new();
    let bank: serde_json::Value = serde_json::from_slice(
        &std::fs::read(runs.join("segments/seed-bank.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    for row in bank["flights"].as_array().ok_or("missing seed bank")? {
        out.push(read_saved(
            &runs
                .join("segments")
                .join(row["generic_plan"].as_str().ok_or("missing plan")?),
        )?);
    }
    out.push(read_saved(&runs.join("segments/segment_best.plan.json"))?);
    out.push(read_saved(&runs.join("routes/baseline.plan.json"))?);
    for r in records(runs)? {
        let mut x = Vec::new();
        let mut u = Vec::new();
        for i in r.timer_i.max(1)..=r.end_i.min(r.xyz.len() - 2) {
            let p = r.xyz[i];
            if x.last().is_some_and(|v: &X| v[0] >= p[0]) {
                continue;
            }
            let dt = (r.t[i] - r.t[i - 1]).max(1) as f64;
            let state = [
                p[0],
                p[1],
                p[2],
                (p[0] - r.xyz[i - 1][0]) / dt,
                (p[1] - r.xyz[i - 1][1]) / dt,
                (p[2] - r.xyz[i - 1][2]) / dt,
            ];
            u.push(control(lead_of(&state, r.yaw[i + 1]), r.pitch[i + 1]));
            x.push(state);
            if p[0] > 496. {
                break;
            }
        }
        if x.len() < 2 {
            continue;
        }
        u.pop();
        out.push(Saved {
            name: format!("record_{}", r.id),
            start_tick: 0,
            x,
            u,
            signature: vec![],
        });
    }
    Ok(out)
}
fn path_vector(s: &Saved, lo: f64, hi: f64) -> Vec<f64> {
    (1..=7)
        .flat_map(|i| {
            let x = reference(s, lo + (hi - lo) * i as f64 / 8.);
            [x[1], x[2]]
        })
        .collect()
}
fn distance(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(a, b)| (a - b).powi(2)).sum::<f64>() / a.len() as f64
}
/// Farthest-first geometry selection, with one fast reference always present.
fn diverse(sources: &[Saved], lo: f64, hi: f64, n: usize) -> Vec<usize> {
    let vectors: Vec<_> = sources.iter().map(|s| path_vector(s, lo, hi)).collect();
    let mut selected = vec![
        sources
            .iter()
            .position(|s| s.name == "segment_best")
            .unwrap_or(0),
    ];
    while selected.len() < n.min(sources.len()) {
        let next = (0..sources.len())
            .filter(|i| !selected.contains(i))
            .max_by(|&a, &b| {
                let score = |i: usize| {
                    selected
                        .iter()
                        .map(|&j| distance(&vectors[i], &vectors[j]))
                        .fold(f64::INFINITY, f64::min)
                };
                score(a).total_cmp(&score(b))
            })
            .unwrap();
        let delta = selected
            .iter()
            .map(|&j| distance(&vectors[next], &vectors[j]))
            .fold(f64::INFINITY, f64::min);
        if delta < 0.3 {
            break;
        }
        selected.push(next);
    }
    selected
}
fn tape_between(s: &Saved, lo: f64, hi: f64) -> Vec<U> {
    let a = s.x.partition_point(|x| x[0] < lo).min(s.u.len() - 1);
    let b = s.x.partition_point(|x| x[0] < hi).clamp(a + 1, s.u.len());
    s.u[a..b].to_vec()
}
fn pursue(s: &Saved, start: X, end: f64, n: usize, ahead: f64) -> Vec<U> {
    let mut x = start;
    let mut out = Vec::new();
    for _ in 0..n {
        let target = reference(s, (x[0] + ahead).min(end + 6.));
        let yaw = (-(target[0] - x[0]).atan2(target[2] - x[2])).to_degrees();
        let horizontal = ((target[0] - x[0]).powi(2) + (target[2] - x[2]).powi(2)).sqrt();
        let pitch = (-(target[1] - x[1]).atan2(horizontal))
            .to_degrees()
            .clamp(-20., 65.);
        let u = control(lead_of(&x, yaw).clamp(-0.9, 0.9), pitch);
        x = ddp::step(&Generic::default(), &x, u).0;
        out.push(u);
    }
    out
}
/// Temporary six-block sketch corridors, removed for global time refinement.
fn corridor(w: &Walls, s: &Saved, lo: f64, hi: f64) -> Walls {
    let mut boxes = Vec::new();
    let mut at = (lo / 8.).ceil() * 8.;
    while at < hi - 4. {
        if at > lo + 4. {
            let p = reference(s, at);
            for (low, high) in [
                ([-1000., -1000.], [p[1] - 3., 1000.]),
                ([p[1] + 3., -1000.], [1000., 1000.]),
                ([-1000., -1000.], [1000., p[2] - 3.]),
                ([-1000., p[2] + 3.], [1000., 1000.]),
            ] {
                boxes.push(Aabb {
                    min: [at - 0.01, low[0], low[1]],
                    max: [at + 0.01, high[0], high[1]],
                });
            }
        }
        at += 8.;
    }
    w.with_boxes(&boxes)
}
fn potential(s: &Saved, at: f64) -> ValueTable {
    let r = reference(s, at);
    let nodes = [
        vec![r[1] - 4., r[1], r[1] + 4.],
        vec![r[2] - 4., r[2], r[2] + 4.],
        vec![(r[3] - 0.5).max(0.3), r[3].max(0.4), r[3].max(0.4) + 0.5],
        vec![r[4] - 0.5, r[4], r[4] + 0.5],
        vec![r[5] - 0.5, r[5], r[5] + 0.5],
        vec![0.],
    ];
    let values = ValueTable::cells(&nodes)
        .iter()
        .map(|c| {
            let q: [f64; 6] = std::array::from_fn(|i| nodes[i][c[i]]);
            20. / q[2]
                + 0.15 * (q[0] - r[1]).powi(2)
                + 0.15 * (q[1] - r[2]).powi(2)
                + 6. * ((q[2] - r[3]).powi(2) + (q[3] - r[4]).powi(2) + (q[4] - r[5]).powi(2))
        })
        .collect();
    ValueTable {
        gate: Gate {
            axis: 0,
            sign: 1.,
            at,
            lo: [r[1] - 4., r[2] - 4.],
            hi: [r[1] + 4., r[2] + 4.],
        },
        nodes,
        values,
    }
}
#[derive(Clone, Serialize, Deserialize)]
struct Prefix {
    plan: Saved,
    choices: Vec<String>,
    parent: String,
    rank: f64,
    anchor: bool,
}
fn extend(
    parent: &Prefix,
    s: &Saved,
    w: &Walls,
    at: f64,
    stage: usize,
    serial: usize,
) -> Vec<Prefix> {
    extend_seeds(parent, s, w, at, stage, serial, false)
}
fn extend_seeds(
    parent: &Prefix,
    s: &Saved,
    w: &Walls,
    at: f64,
    stage: usize,
    serial: usize,
    augment_controls: bool,
) -> Vec<Prefix> {
    let start = *parent.plan.x.last().unwrap();
    let walls = corridor(w, s, start[0], at);
    let goal = if at == 495. {
        gate(w, start).goal
    } else {
        Goal::Table {
            table: Arc::new(potential(s, at)),
            cap: 180,
            time_weight: 1.,
        }
    };
    let pb = Problem {
        kernel: Generic::default(),
        walls: &walls,
        x0: start,
        goal,
        opts: opts(),
    };
    let donor = tape_between(s, start[0], at);
    let ref_end = reference(s, at);
    let n =
        (((at - start[0]) / ((start[3] + ref_end[3]) / 2.).max(0.5)).ceil() as usize).clamp(4, 160);
    let mut seeds = vec![resample(&donor, n), pursue(s, start, at, n, 10.)];
    if augment_controls {
        let phase = (serial % 7) as f64 * 0.9;
        let mut perturbed = seeds[0].clone();
        for (i, u) in perturbed.iter_mut().enumerate() {
            let t = i as f64 / n as f64;
            u[0] = (u[0] + 0.15 * (phase + 2. * std::f64::consts::PI * t).sin()).clamp(-0.9, 0.9);
            u[1] = (u[1] + 0.12 * (phase + std::f64::consts::PI * t).cos())
                .clamp(-std::f64::consts::FRAC_PI_2, std::f64::consts::FRAC_PI_2);
        }
        seeds.push(perturbed);
    }
    let mut out = Vec::new();
    for (k, seed) in seeds.iter().enumerate() {
        let p = pb.solve(seed).plan;
        if !feasible(&pb, &p) {
            continue;
        }
        let Some(plan) = join(&parent.plan, &p, format!("cut{stage:02}_{serial:05}_{k}")) else {
            continue;
        };
        let mut choices = parent.choices.clone();
        choices.push(s.name.clone());
        out.push(Prefix {
            rank: parent.plan.u.len() as f64 + pb.value(&p.x),
            parent: parent.plan.name.clone(),
            plan,
            choices,
            anchor: false,
        });
    }
    out
}
fn join(parent: &Saved, tail: &Plan, name: String) -> Option<Saved> {
    if parent.x.last() != tail.x.first() {
        return None;
    }
    let mut out = parent.clone();
    out.name = name;
    out.u.extend(&tail.u);
    out.x.extend(&tail.x[1..]);
    Some(out)
}
fn state_bin(x: &X) -> [i32; 5] {
    [
        (x[1] / 0.75).floor() as i32,
        (x[2] / 0.75).floor() as i32,
        (x[3] / 0.12).floor() as i32,
        (x[4] / 0.12).floor() as i32,
        (x[5] / 0.12).floor() as i32,
    ]
}
fn history_vector(p: &Prefix) -> Vec<f64> {
    let end = p.plan.x.last().unwrap();
    let mut v: Vec<_> = [
        -230., -175., -70., 24., 75., 94., 125., 186., 216., 246., 282., 306., 350., 440.,
    ]
    .into_iter()
    .filter(|&at| at < end[0])
    .flat_map(|at| {
        let x = reference(&p.plan, at);
        [x[1], x[2]]
    })
    .collect();
    v.extend([end[1], end[2], 6. * end[3], 6. * end[4], 6. * end[5]]);
    v
}
fn retain_prefix(mut ps: Vec<Prefix>, width: usize) -> Vec<Prefix> {
    ps.sort_by(|a, b| a.rank.total_cmp(&b.rank));
    let mut seen = HashSet::new();
    ps.retain(|p| {
        let history: Vec<_> = history_vector(p)
            .iter()
            .map(|x| (x / 1.5).floor() as i32)
            .collect();
        seen.insert((history, state_bin(p.plan.x.last().unwrap())))
    });
    let mut out = Vec::new();
    while out.len() < width && !ps.is_empty() {
        let i = if out.len() < width / 3 {
            0
        } else {
            let best = ps[0].rank;
            (0..ps.len())
                .filter(|&i| ps[i].rank <= best + 20.)
                .max_by(|&a, &b| {
                    let score = |i: usize| {
                        let v = history_vector(&ps[i]);
                        out.iter()
                            .map(|p| distance(&v, &history_vector(p)))
                            .fold(f64::INFINITY, f64::min)
                    };
                    score(a).total_cmp(&score(b))
                })
                .unwrap_or(0)
        };
        out.push(ps.remove(i));
    }
    out
}
fn painted(reference: &Saved, lo: f64, hi: f64, dy: f64, dz: f64, stage: usize) -> Saved {
    let mut s = reference.clone();
    s.name = format!("paint_{stage}_{dy}_{dz}");
    for x in &mut s.x {
        if x[0] <= lo || x[0] >= hi {
            continue;
        }
        let t = (x[0] - lo) / (hi - lo);
        let a = std::f64::consts::PI * t;
        let f = a.sin().powi(2);
        let df = 2. * a.sin() * a.cos() * std::f64::consts::PI * x[3] / (hi - lo);
        x[1] += dy * f;
        x[2] += dz * f;
        x[4] += dy * df;
        x[5] += dz * df;
    }
    s
}
fn dynamic(s: &Saved) -> bool {
    s.u.iter().enumerate().all(|(k, &u)| {
        let x = ddp::step(&Generic::default(), &s.x[k], u).0;
        (0..6).all(|j| (x[j] - s.x[k + 1][j]).abs() < 1e-6)
    })
}
fn anchors(sources: &[Saved], base: &Saved, w: &Walls, at: f64, stage: usize) -> Vec<Prefix> {
    let mut out = Vec::new();
    for s in sources.iter().filter(|s| !s.name.starts_with("record_")) {
        if s.start_tick != base.start_tick || s.x[0] != base.x[0] || !dynamic(s) {
            continue;
        }
        let b = s.x.partition_point(|x| x[0] <= at).min(s.u.len());
        if b == 0 || s.x[b][0] < at {
            continue;
        }
        let plan = Saved {
            name: format!("anchor{stage:02}_{}", s.name),
            start_tick: base.start_tick,
            u: s.u[..b].to_vec(),
            x: s.x[..=b].to_vec(),
            signature: vec![],
        };
        if !covered(w, &plan.x) {
            continue;
        }
        out.push(Prefix {
            rank: b as f64 + 20. / s.x[b][3].max(0.3),
            choices: vec![format!("known:{}", s.name); stage + 1],
            parent: s.name.clone(),
            plan,
            anchor: true,
        });
    }
    // Reserve genuinely different complete-route prefixes, rather than letting
    // one fast lineage consume the fallback bank.
    out.sort_by(|a, b| a.rank.total_cmp(&b.rank));
    let mut selected = Vec::new();
    if !out.is_empty() {
        selected.push(out.remove(0));
    }
    while selected.len() < 6 && !out.is_empty() {
        let i = (0..out.len())
            .max_by(|&a, &b| {
                let score = |i: usize| {
                    let v = path_vector(&out[i].plan, 54_f64.min(at - 10.), at);
                    selected
                        .iter()
                        .map(|p| distance(&v, &path_vector(&p.plan, 54_f64.min(at - 10.), at)))
                        .fold(f64::INFINITY, f64::min)
                };
                score(a).total_cmp(&score(b))
            })
            .unwrap();
        selected.push(out.remove(i));
    }
    selected
}
#[allow(clippy::too_many_arguments)]
fn construct(
    base: &Saved,
    rec: &Trajectory,
    w: &Walls,
    course: &Course,
    world: &World,
    runs: &Path,
    dir: &Path,
    width: usize,
) -> Result<(), String> {
    let mut sources = guides(runs)?;
    let mut entry_reference = base.clone();
    entry_reference.name = "entry_reference".into();
    sources.push(entry_reference);
    let ref_id = sources
        .iter()
        .enumerate()
        .filter(|(_, s)| s.start_tick == base.start_tick && s.x[0] == base.x[0])
        .min_by(|(_, a), (_, b)| {
            gate(w, base.x[0])
                .value(&a.x)
                .total_cmp(&gate(w, base.x[0]).value(&b.x))
        })
        .map(|(i, _)| i)
        .ok_or("no matching entry reference")?;
    write_json(
        &dir.join("cuts.json"),
        &serde_json::json!({"first":"startbox: fixed state immediately before the existing timer start","start_tick":base.start_tick,"start_state":base.x[0],"x_cuts":CUTS,"finish_x":495.}),
    )?;
    let mut frontier = vec![Prefix {
        plan: Saved {
            name: "startbox".into(),
            start_tick: base.start_tick,
            u: vec![],
            x: vec![base.x[0]],
            signature: vec![],
        },
        choices: vec![],
        parent: String::new(),
        rank: 0.,
        anchor: false,
    }];
    let mut stages = Vec::new();
    for (stage, &at) in CUTS.iter().enumerate() {
        let lo = if stage == 0 {
            base.x[0][0]
        } else {
            CUTS[stage - 1]
        };
        let mut local_sources = sources.clone();
        let mut ids = diverse(&sources, lo, at, 8);
        if !ids.contains(&ref_id) {
            ids.insert(0, ref_id);
        }
        for i in sources
            .iter()
            .enumerate()
            .filter(|(_, s)| s.name.starts_with("record_"))
            .take(4)
            .map(|(i, _)| i)
        {
            if !ids.contains(&i) {
                ids.push(i);
            }
        }
        let paint_reference = &sources[ref_id];
        for (dy, dz) in [
            (4., 0.),
            (-4., 0.),
            (0., 6.),
            (0., -6.),
            (3., 4.),
            (3., -4.),
            (-3., 4.),
            (-3., -4.),
        ] {
            ids.push(local_sources.len());
            local_sources.push(painted(paint_reference, lo, at, dy, dz, stage));
        }
        let n_guides = ids.len();
        let jobs: Vec<_> = frontier
            .iter()
            .enumerate()
            .flat_map(|(i, p)| {
                ids.iter()
                    .enumerate()
                    .map(move |(j, &g)| (i * n_guides + j, p, g))
            })
            .collect();
        let sources_ref = &local_sources;
        let pts: Vec<_> = ids
            .iter()
            .flat_map(|&g| {
                (0..=20).map(move |k| {
                    let x = reference(&sources_ref[g], lo + (at - lo) * k as f64 / 20.);
                    [x[0], x[1], x[2]]
                })
            })
            .chain(frontier.iter().map(|p| {
                let x = p.plan.x.last().unwrap();
                [x[0], x[1], x[2]]
            }))
            .collect();
        let local_w = Walls::around(world, &pts, 12., 1.);
        let start = Instant::now();
        let generated: Vec<_> = jobs
            .par_iter()
            .flat_map_iter(|&(n, p, g)| extend(p, &local_sources[g], &local_w, at, stage, n))
            .collect();
        let count = generated.len();
        let attempts = jobs.len() * 2;
        frontier = retain_prefix(generated, width);
        let retained = frontier.len();
        let fallbacks = anchors(&sources, base, w, at, stage);
        let nanchors = fallbacks.len();
        frontier.extend(fallbacks);
        let mut paths = Vec::new();
        for p in &frontier {
            p.plan.write(dir)?;
            paths.push(serde_json::json!({"name":p.plan.name,"parent":p.parent,"choices":p.choices,"rank":p.rank,"anchor":p.anchor,"exit":p.plan.x.last().unwrap()}));
        }
        stages.push(serde_json::json!({"stage":stage,"from":lo,"to":at,"guide_ids":ids.iter().map(|&i|&local_sources[i].name).collect::<Vec<_>>(),"attempts":attempts,"feasible":count,"retained_new":retained,"retained_anchors":nanchors,"seconds":start.elapsed().as_secs_f64(),"paths":paths}));
        write_json(&dir.join("construction.json"), &stages)?;
        println!(
            "fullmap cut {stage} x={at}: {count}/{} solves feasible, {retained} new + {nanchors} anchors ({:.1}s)",
            attempts,
            start.elapsed().as_secs_f64()
        );
        if frontier.is_empty() {
            return Err(format!("no prefixes at x={at}"));
        }
    }
    let mut final_pool = Vec::new();
    for p in frontier {
        if feasible(&gate(w, base.x[0]), &p.plan.plan()) {
            final_pool.push(p);
        }
    }
    // Also retain every previously verified flight as a full-course optimizer seed.
    for s in sources.iter().filter(|s| !s.name.starts_with("record_")) {
        if s.start_tick != base.start_tick || s.x[0] != base.x[0] || !dynamic(s) {
            continue;
        }
        final_pool.push(Prefix {
            plan: s.clone(),
            choices: vec![format!("known:{}", s.name)],
            parent: s.name.clone(),
            rank: gate(w, base.x[0]).value(&s.x),
            anchor: true,
        });
    }
    write_json(&dir.join("completed-seeds.json"), &final_pool)?;
    optimize(base, rec, w, course, world, dir, &final_pool, width)
}
#[allow(clippy::too_many_arguments)]
fn optimize(
    base: &Saved,
    rec: &Trajectory,
    w: &Walls,
    course: &Course,
    world: &World,
    dir: &Path,
    pool: &[Prefix],
    width: usize,
) -> Result<(), String> {
    let pb = gate(w, base.x[0]);
    let mut ordered: Vec<_> = pool.iter().collect();
    ordered.sort_by(|a, b| pb.value(&a.plan.x).total_cmp(&pb.value(&b.plan.x)));
    let mut tapes = HashSet::new();
    ordered.retain(|p| {
        tapes.insert(
            p.plan
                .u
                .iter()
                .map(|u| u.map(f64::to_bits))
                .collect::<Vec<_>>(),
        )
    });
    let mut selected: Vec<_> = ordered
        .iter()
        .filter(|p| !p.anchor)
        .take(width)
        .copied()
        .collect();
    if let Some(p) = ordered.first()
        && !selected.iter().any(|s| s.plan.name == p.plan.name)
    {
        selected.push(*p);
    }
    // Alternate fastest candidates with geometry diversity, across all sections.
    while selected.len() < (width * 2).min(ordered.len()) {
        let next = if selected.len() % 2 == 0 {
            ordered
                .iter()
                .find(|p| !selected.iter().any(|s| s.plan.name == p.plan.name))
                .copied()
        } else {
            ordered
                .iter()
                .filter(|p| !selected.iter().any(|s| s.plan.name == p.plan.name))
                .max_by(|a, b| {
                    let score = |p: &&Prefix| {
                        let v = path_vector(&p.plan, -240., 490.);
                        selected
                            .iter()
                            .map(|s| distance(&v, &path_vector(&s.plan, -240., 490.)))
                            .fold(f64::INFINITY, f64::min)
                    };
                    score(a).total_cmp(&score(b))
                })
                .copied()
        };
        if let Some(p) = next {
            selected.push(p);
        } else {
            break;
        }
    }
    let rows: Vec<serde_json::Value> = selected
        .par_iter()
        .enumerate()
        .map(|(i, seed)| {
            let begin = Instant::now();
            let p = improve(&pb, &seed.plan.plan(), 3);
            let saved = Saved {
                name: format!("full_{i:03}"),
                start_tick: base.start_tick,
                u: p.u,
                x: p.x,
                signature: vec![],
            };
            let mut row = match saved
                .write(dir)
                .and_then(|_| export(&saved, rec, course, world, w, dir))
            {
                Ok(r) => r,
                Err(e) => serde_json::json!({"name":saved.name,"error":e,"verified":false}),
            };
            row["source"] = serde_json::json!(seed.plan.name);
            row["seed_generic_ticks"] = serde_json::json!(pb.value(&seed.plan.x));
            row["choices"] = serde_json::json!(seed.choices);
            row["seconds"] = serde_json::json!(begin.elapsed().as_secs_f64());
            println!(
                "fullmap result {}: {} ticks, verified {} ({:.1}s)",
                saved.name,
                row["generic_ticks"],
                row["verified"],
                begin.elapsed().as_secs_f64()
            );
            row
        })
        .collect();
    write_json(&dir.join("summary.json"), &rows)?;
    let best = rows
        .iter()
        .filter(|r| r["verified"] == true)
        .min_by(|a, b| {
            a["generic_ticks"]
                .as_f64()
                .unwrap()
                .total_cmp(&b["generic_ticks"].as_f64().unwrap())
        })
        .ok_or("no verified fullmap routes")?;
    let source = read_saved(&dir.join(format!("{}.plan.json", best["name"].as_str().unwrap())))?;
    let p = improve(&pb, &source.plan(), 4);
    let saved = Saved {
        name: "full_best".into(),
        start_tick: base.start_tick,
        u: p.u,
        x: p.x,
        signature: vec![],
    };
    saved.write(dir)?;
    let result = export(&saved, rec, course, world, w, dir)?;
    write_json(&dir.join("best-result.json"), &result)?;
    println!("fullmap best: {result}");
    Ok(())
}
#[allow(clippy::too_many_arguments)]
pub(super) fn run(
    mode: &str,
    base: &Saved,
    rec: &Trajectory,
    w: &Walls,
    course: &Course,
    world: &World,
    runs: &Path,
    count: usize,
) -> Result<(), String> {
    let dir = runs.join(std::env::var("FULLMAP_OUTPUT").unwrap_or_else(|_| "fullmap".into()));
    std::fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
    if mode == "full-population-density" {
        return population::densify(base, rec, course, world, runs, count);
    }
    if mode == "full-population-render" {
        return population::render(world, runs);
    }
    if mode == "full-population" || mode == "full-population-refine" {
        return population::run(
            base,
            rec,
            course,
            world,
            runs,
            count,
            mode == "full-population-refine",
        );
    }
    if mode == "full-cuts" {
        return cutview::run(course, world, runs);
    }
    if mode == "full-bank" {
        return bank(runs);
    }
    if mode == "full-start-check" {
        for name in ["sample_1", "sample_2"] {
            sample_entry(name, course, world, runs)?;
        }
        return Ok(());
    }
    let alternate_rec;
    let alternate_base;
    let entry = std::env::var("FULLMAP_ENTRY").unwrap_or_default();
    let (base, rec) = if entry.starts_with("sample_") {
        let (r, b) = sample_entry(&entry, course, world, runs)?;
        alternate_rec = r;
        alternate_base = b;
        alternate_rec.write(&dir.join("entry.traj.jsonl"))?;
        alternate_base.write(&dir)?;
        (&alternate_base, &alternate_rec)
    } else if entry == "lqmbda" {
        let tape = etas::tape::Tape::read(&course.dir.join("lqmbda_16.38.tas"))?;
        let (r, stopped) = etas::trajectory::from_tape(
            &tape,
            world,
            Some(course),
            "unchanged lqmbda 16.38 startup; no start optimization",
        );
        if let Some(e) = stopped {
            return Err(format!("entry tape stopped: {e:?}"));
        }
        alternate_rec = r;
        alternate_rec.write(&dir.join("entry.traj.jsonl"))?;
        let path = dir.join("baseline.plan.json");
        alternate_base = if path.exists() {
            read_saved(&path)?
        } else {
            baseline(&alternate_rec, w, course, world, &dir)?
        };
        (&alternate_base, &alternate_rec)
    } else {
        (base, rec)
    };
    if mode == "full-survey" {
        return survey(base, world, runs, &dir);
    }
    if mode == "fullmap" {
        return construct(base, rec, w, course, world, runs, &dir, count);
    }
    if mode == "full-render" {
        return render_full(base, world, runs, &dir);
    }
    if mode == "full-finish" {
        return finishes(base, rec, w, course, world, &dir, count);
    }
    if mode == "full-optimize" {
        let pool: Vec<Prefix> = serde_json::from_slice(
            &std::fs::read(dir.join("completed-seeds.json")).map_err(|e| e.to_string())?,
        )
        .map_err(|e| e.to_string())?;
        return optimize(base, rec, w, course, world, &dir, &pool, count);
    }
    Err("unknown fullmap mode".into())
}

pub(super) fn finish_goals(course: &Course) -> Result<Vec<Goal>, String> {
    Ok(course
        .region("finish")?
        .boxes()
        .map(|b| Goal::Gate {
            normal: [1., 0., 0.],
            at: b.min[0].unwrap_or(f64::NEG_INFINITY),
            cap: 600,
            lo: [
                b.min[0].unwrap_or(f64::NEG_INFINITY),
                b.min[1].unwrap_or(f64::NEG_INFINITY).max(-7.8),
                b.min[2].unwrap_or(f64::NEG_INFINITY) + 0.4,
            ],
            hi: [
                b.max[0].unwrap_or(f64::INFINITY) - 0.1,
                b.max[1].unwrap_or(f64::INFINITY) - 0.5,
                b.max[2].unwrap_or(f64::INFINITY) - 0.4,
            ],
        })
        .collect())
}
#[allow(clippy::too_many_arguments)]
fn finishes(
    base: &Saved,
    rec: &Trajectory,
    w: &Walls,
    course: &Course,
    world: &World,
    dir: &Path,
    count: usize,
) -> Result<(), String> {
    let rows: Vec<serde_json::Value> = serde_json::from_slice(
        &std::fs::read(dir.join("summary.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let mut sources: Vec<_> = rows.iter().filter(|r| r["verified"] == true).collect();
    sources.sort_by(|a, b| {
        a["generic_ticks"]
            .as_f64()
            .unwrap()
            .total_cmp(&b["generic_ticks"].as_f64().unwrap())
    });
    let mut plans = Vec::new();
    for r in sources.into_iter().take(count) {
        plans.push(read_saved(
            &dir.join(format!("{}.plan.json", r["name"].as_str().unwrap())),
        )?);
    }
    let old = read_saved(
        &dir.parent()
            .unwrap()
            .join("segments/segment_best.plan.json"),
    )?;
    let control = if old.start_tick == base.start_tick && old.x[0] == base.x[0] {
        old
    } else {
        base.clone()
    };
    if dynamic(&control) {
        plans.push(control);
    }
    let goals = finish_goals(course)?;
    let jobs: Vec<_> = plans
        .iter()
        .enumerate()
        .flat_map(|(i, s)| goals.iter().enumerate().map(move |(j, g)| (i, s, j, g)))
        .collect();
    let result:Vec<_>=jobs.par_iter().map(|&(i,s,j,g)|{
        let pb=Problem{goal:g.clone(),..gate(w,base.x[0])};
        let initial=pb.solve(&s.u).plan;
        if !feasible(&pb,&initial) {return serde_json::json!({"source":s.name,"finish_face":j,"verified":false,"stage":"finish construction"});}
        let p=improve(&pb,&initial,3);
        let saved=Saved{name:format!("finish_{i:02}_{j}"),start_tick:base.start_tick,x:p.x,u:p.u,signature:vec![]};
        let mut r=match saved.write(dir).and_then(|_|export_goal(&saved,rec,course,world,w,dir,g.clone())) {Ok(r)=>r,Err(e)=>serde_json::json!({"name":saved.name,"verified":false,"error":e})};
        r["source"]=serde_json::json!(s.name);r["finish_face"]=serde_json::json!(j);
        println!("finish result {}: {} ticks / {} timed / verified {}",saved.name,r["generic_ticks"],r["timed_ticks"],r["verified"]);
        r
    }).collect();
    write_json(&dir.join("finish-summary.json"), &result)?;
    // Rank the actual verified timer before the continuous surrogate.
    let best = result
        .iter()
        .filter(|r| r["verified"] == true)
        .min_by(|a, b| {
            a["timed_ticks"]
                .as_u64()
                .unwrap()
                .cmp(&b["timed_ticks"].as_u64().unwrap())
                .then_with(|| {
                    a["generic_ticks"]
                        .as_f64()
                        .unwrap()
                        .total_cmp(&b["generic_ticks"].as_f64().unwrap())
                })
        })
        .ok_or("no verified finish variants")?;
    let mut saved = read_saved(&dir.join(format!("{}.plan.json", best["name"].as_str().unwrap())))?;
    let g = goals[best["finish_face"].as_u64().unwrap() as usize].clone();
    let pb = Problem {
        goal: g.clone(),
        ..gate(w, base.x[0])
    };
    let p = improve(&pb, &saved.plan(), 4);
    saved.name = "finish_polished".into();
    saved.x = p.x;
    saved.u = p.u;
    saved.write(dir)?;
    let r = export_goal(&saved, rec, course, world, w, dir, g)?;
    write_json(&dir.join("finish-polished-result.json"), &r)?;
    let best = if r["verified"] == true && r["timed_ticks"].as_u64() <= best["timed_ticks"].as_u64()
    {
        r
    } else {
        best.clone()
    };
    write_json(&dir.join("overall-best.json"), &best)?;
    Ok(())
}

fn render_full(base: &Saved, world: &World, runs: &Path, dir: &Path) -> Result<(), String> {
    use view::Marker;
    let scene = Scene::new(world)?;
    let rs = records(runs)?;
    let rows: Vec<serde_json::Value> = serde_json::from_slice(
        &std::fs::read(dir.join("summary.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let plans: Vec<_> = rows
        .iter()
        .filter(|r| r["verified"] == true)
        .map(|r| read_saved(&dir.join(format!("{}.plan.json", r["name"].as_str().unwrap()))))
        .collect::<Result<_, _>>()?;
    let best_path = dir.join("overall-best.json");
    let best = if best_path.exists() {
        let r: serde_json::Value =
            serde_json::from_slice(&std::fs::read(best_path).map_err(|e| e.to_string())?)
                .map_err(|e| e.to_string())?;
        read_saved(&dir.join(format!(
            "{}.plan.json",
            r["name"].as_str().ok_or("no best name")?
        )))?
    } else {
        read_saved(&dir.join("full_best.plan.json"))?
    };
    let mut panels = Vec::new();
    let mut metadata = Vec::new();
    for (idx, (lo, hi)) in [
        (-270., -150.),
        (-150., 54.),
        (54., 160.),
        (160., 260.),
        (260., 416.),
        (416., 500.),
    ]
    .into_iter()
    .enumerate()
    {
        let ps: Vec<_> = best
            .x
            .iter()
            .filter(|x| x[0] >= lo && x[0] <= hi)
            .map(|x| [x[0], x[1], x[2]])
            .collect();
        let min: [f64; 3] =
            std::array::from_fn(|i| ps.iter().map(|p| p[i]).fold(f64::INFINITY, f64::min) - 14.);
        let max: [f64; 3] = std::array::from_fn(|i| {
            ps.iter().map(|p| p[i]).fold(f64::NEG_INFINITY, f64::max) + 14.
        });
        let cam = Camera::fit(&ps).from(-60., 30.).ortho().margin(50.);
        let mut f = scene.frame(&cam, 1200, 650);
        f.style(WorldStyle::new().inside(min, max).desaturate(0.7));
        for r in &rs {
            let p: Vec<_> = r.xyz[r.timer_i..=r.end_i]
                .iter()
                .copied()
                .filter(|p| p[0] >= lo && p[0] <= hi)
                .collect();
            f.polyline(
                &p,
                Stroke::new(Color::hex(0xaab3bf).alpha(0.2), 0.8).occluded(0.6),
            );
        }
        for s in &plans {
            let p: Vec<_> =
                s.x.iter()
                    .filter(|x| x[0] >= lo && x[0] <= hi)
                    .map(|x| [x[0], x[1], x[2]])
                    .collect();
            f.polyline(
                &p,
                Stroke::new(Color::hex(0x22dfff).alpha(0.45), 1.).occluded(0.8),
            );
        }
        f.polyline(&ps, Stroke::new(Color::hex(0xffbc48), 3.).occluded(1.));
        for at in std::iter::once(base.x[0][0]).chain(CUTS) {
            if at < lo || at > hi {
                continue;
            }
            let p = reference(&best, at);
            let xyz = [p[0], p[1], p[2]];
            f.polyline(
                &[[at, p[1] - 6., p[2]], [at, p[1] + 6., p[2]]],
                Stroke::new(Color::hex(0xff80cc), 1.5).occluded(1.),
            );
            f.point(xyz, Marker::circle(Color::hex(0xff80cc), 4.).occluded(1.));
            f.label(
                [at, p[1] + 7., p[2]],
                format!("x={at:.0}"),
                view::LabelStyle::default(),
            );
        }
        f.text(
            [15., 15.],
            format!("x {lo}..{hi}: recorded completions / optimized routes (cyan) / best (gold)"),
            TextStyle::default(),
        );
        view::tools::rulers(&mut f);
        let image = f.finish();
        let file = format!("routes_{idx}.png");
        image.save(dir.join(&file))?;
        panels.push(image);
        metadata.push(serde_json::json!({"file":file,"from":lo,"to":hi}));
    }
    let ps: Vec<_> = best.x.iter().map(|x| [x[0], x[1], x[2]]).collect();
    let mut overview = Vec::new();
    for cam in [Camera::top(&ps), Camera::side(&ps, 0.)] {
        let mut f = scene.frame(&cam, 1400, 420);
        let tube = view::TubeCut::new(f.view(), &ps, 5., 4.);
        f.style(
            WorldStyle::new()
                .desaturate(0.7)
                .keep(move |b, _| tube.keeps(b)),
        );
        for r in &rs {
            f.polyline(
                &r.xyz[r.timer_i..=r.end_i],
                Stroke::new(Color::hex(0xaab3bf).alpha(0.2), 0.8).occluded(0.6),
            );
        }
        for s in &plans {
            let p: Vec<_> = s.x.iter().map(|x| [x[0], x[1], x[2]]).collect();
            f.polyline(
                &p,
                Stroke::new(Color::hex(0x22dfff).alpha(0.45), 1.).occluded(0.8),
            );
        }
        f.polyline(&ps, Stroke::new(Color::hex(0xffbc48), 2.5).occluded(1.));
        for at in CUTS {
            let p = reference(&best, at);
            f.point(
                [p[0], p[1], p[2]],
                Marker::circle(Color::hex(0xff80cc), 4.).occluded(1.),
            );
        }
        view::tools::rulers(&mut f);
        overview.push(f.finish());
    }
    Image::grid(&overview, 1).save(dir.join("overview.png"))?;
    metadata.insert(0,serde_json::json!({"file":"overview.png","from":-270,"to":500,"name":"Whole course: top + side"}));
    Image::grid(&panels, 2).save(dir.join("routes.png"))?;
    write_json(&dir.join("views.json"), &metadata)?;
    for v in &mut metadata {
        v["image"] = serde_json::json!(dir.join(v["file"].as_str().unwrap()).to_string_lossy());
    }
    let mut stages: serde_json::Value = serde_json::from_slice(
        &std::fs::read(dir.join("construction.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let result_path = if dir.join("overall-best.json").exists() {
        dir.join("overall-best.json")
    } else {
        dir.join("best-result.json")
    };
    let result: serde_json::Value =
        serde_json::from_slice(&std::fs::read(result_path).map_err(|e| e.to_string())?)
            .map_err(|e| e.to_string())?;
    if let Some(stages) = stages.as_array_mut() {
        for stage in stages {
            if let Some(row) = stage.as_object_mut() {
                row.remove("paths");
                row.remove("guide_ids");
            }
        }
    }
    let data = serde_json::json!({"views":metadata,"stages":stages,"summary":rows,"best":result,"cuts":CUTS,"entry":base.x[0],"start_tick":base.start_tick,"conditional":base.start_tick==0});
    write_json(&dir.join("viewer-data.json"), &data)?;
    let html = include_str!("fullmap.html").replace(
        "__DATA__",
        &serde_json::to_string(&data).map_err(|e| e.to_string())?,
    );
    std::fs::write(dir.join("explorer.html"), html).map_err(|e| e.to_string())?;

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    fn line() -> Saved {
        Saved {
            name: "line".into(),
            start_tick: 38,
            u: vec![control(0., 20.); 20],
            x: (0..=20)
                .map(|i| [i as f64, 60. - i as f64 / 4., 50., 1., -0.25, 0.])
                .collect(),
            signature: vec![],
        }
    }
    #[test]
    fn joining_requires_velocity_as_well_as_position() {
        let parent = line();
        let start = *parent.x.last().unwrap();
        let mut tail = Plan {
            x: vec![start, start],
            u: vec![control(0., 0.)],
        };
        let joined = join(&parent, &tail, "joined".into()).unwrap();
        assert_eq!(joined.x.len(), joined.u.len() + 1);
        tail.x[0][4] += 0.01;
        assert!(join(&parent, &tail, "bad".into()).is_none());
    }
    #[test]
    fn painted_sketch_preserves_both_boundary_states() {
        let source = line();
        let s = painted(&source, 0., 20., 4., -6., 0);
        assert_eq!(s.x[0], source.x[0]);
        assert_eq!(s.x[20], source.x[20]);
        assert!((s.x[10][1] - source.x[10][1] - 4.).abs() < 1e-10);
        assert!((s.x[10][2] - source.x[10][2] + 6.).abs() < 1e-10);
        assert!((s.x[10][4] - source.x[10][4]).abs() < 1e-10);
    }
    #[test]
    fn retention_keeps_different_histories_at_the_same_exit() {
        let s = line();
        let mut other = s.clone();
        other.x[10][2] += 8.;
        let prefix = |s| Prefix {
            plan: s,
            choices: vec!["same".into()],
            parent: String::new(),
            rank: 10.,
            anchor: false,
        };
        let a = prefix(s);
        let b = prefix(other);
        // This short prefix only has the exit in its history vector. Move into
        // the x=24 obstacle station to exercise the intermediate-position key.
        let mut a = a;
        let mut b = b;
        for p in [&mut a, &mut b] {
            for x in &mut p.plan.x {
                x[0] += 20.;
            }
        }
        b.plan.x[4][2] += 6.;
        b.plan.x[5][2] += 6.;
        assert_eq!(a.plan.x.last(), b.plan.x.last());
        assert_eq!(retain_prefix(vec![a.clone(), a, b], 3).len(), 2);
    }
}

fn bank(runs: &Path) -> Result<(), String> {
    let mut rows = Vec::new();
    let previous: serde_json::Value = serde_json::from_slice(
        &std::fs::read(runs.join("segments/seed-bank.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    for r in previous["flights"]
        .as_array()
        .ok_or("old seed bank has no flights")?
    {
        let mut r = r.clone();
        r["generic_plan"] =
            serde_json::json!(format!("segments/{}", r["generic_plan"].as_str().unwrap()));
        r["trajectory"] =
            serde_json::json!(format!("segments/{}", r["trajectory"].as_str().unwrap()));
        r["verified"] = serde_json::json!(true);
        r["experiment"] = serde_json::json!("earlier-prefix-search");
        rows.push(r);
    }
    for experiment in [
        "fullmap",
        "fullmap-wide",
        "fullmap-entry",
        "fullmap-sample_1",
        "fullmap-sample_2",
        "population",
        "population-density",
    ] {
        for file in [
            "summary.json",
            "finish-summary.json",
            "best-result.json",
            "finish-polished-result.json",
        ] {
            let path = runs.join(experiment).join(file);
            if !path.exists() {
                continue;
            }
            let data: serde_json::Value =
                serde_json::from_slice(&std::fs::read(path).map_err(|e| e.to_string())?)
                    .map_err(|e| e.to_string())?;
            let mut rs = if let Some(a) = data.as_array() {
                a.clone()
            } else {
                vec![data]
            };
            for r in &mut rs {
                if r["verified"] != true {
                    continue;
                }
                let name = r["name"]
                    .as_str()
                    .ok_or("verified row has no name")?
                    .to_string();
                r["generic_plan"] = serde_json::json!(format!("{experiment}/{name}.plan.json"));
                r["trajectory"] = serde_json::json!(format!("{experiment}/{name}.traj.jsonl"));
                r["experiment"] = serde_json::json!(experiment);
                rows.push(r.clone());
            }
        }
    }
    let mut tapes = HashSet::new();
    let mut selected = Vec::new();
    let mut cohorts: HashMap<String, usize> = HashMap::new();
    for mut r in rows {
        let s = read_saved(&runs.join(r["generic_plan"].as_str().unwrap()))?;
        if !runs.join(r["trajectory"].as_str().unwrap()).exists() {
            return Err("verified trajectory missing".into());
        }
        let key = (
            s.x[0].map(f64::to_bits),
            s.u.iter().map(|u| u.map(f64::to_bits)).collect::<Vec<_>>(),
        );
        if !tapes.insert(key) {
            continue;
        }
        let cohort = if s.start_tick == 38 {
            "probe-startbox-exit".to_string()
        } else if s.start_tick == 0
            && (r["experiment"] == "population" || r["experiment"] == "population-density")
        {
            match r["root"].as_u64() {
                Some(2) => "fullmap-sample_1".to_string(),
                Some(3) => "fullmap-sample_2".to_string(),
                _ => return Err("unknown conditional population start".into()),
            }
        } else if s.start_tick == 0 {
            r["experiment"]
                .as_str()
                .unwrap_or("sampled-entry")
                .to_string()
        } else {
            "lqmbda-recorded-startbox-exit".to_string()
        };
        *cohorts.entry(cohort.clone()).or_default() += 1;
        r["entry"] = serde_json::json!({"cohort":cohort,"start_tick":s.start_tick,"state":s.x[0]});
        selected.push(r);
    }
    selected.sort_by(|a, b| {
        a["timed_ticks"]
            .as_u64()
            .unwrap()
            .cmp(&b["timed_ticks"].as_u64().unwrap())
    });
    let path = runs.join("fullmap-bank.json");
    write_json(
        &path,
        &serde_json::json!({"verified_flights":selected.len(),"entry_cohorts":cohorts,"path_base":"runs/","note":"Distinct generic control tapes and entry states; not counts of basins. Existing startup inputs are unchanged; sample_* flights begin at observed boundary snapshots.","flights":selected}),
    )?;
    let mut views = Vec::new();
    for (name, label) in [
        ("fullmap-wide", "Original slower entry"),
        ("fullmap-entry", "Recorded 16.38 entry"),
        ("fullmap-sample_1", "Incomplete run: early drop"),
        ("fullmap-sample_2", "Incomplete run: higher exit"),
    ] {
        let file = runs.join(name).join("viewer-data.json");
        if !file.exists() {
            continue;
        }
        let mut d: serde_json::Value =
            serde_json::from_slice(&std::fs::read(file).map_err(|e| e.to_string())?)
                .map_err(|e| e.to_string())?;
        d["label"] = serde_json::json!(label);
        views.push(d);
    }
    if !views.is_empty() {
        let html = include_str!("fullmap.html").replace(
            "__DATA__",
            &serde_json::to_string(&serde_json::json!({"cohorts":views}))
                .map_err(|e| e.to_string())?,
        );
        std::fs::write(runs.join("fullmap-explorer.html"), html).map_err(|e| e.to_string())?;
    }
    println!("wrote {}", path.display());
    Ok(())
}

fn sample_entry(
    name: &str,
    course: &Course,
    _world: &World,
    runs: &Path,
) -> Result<(Trajectory, Saved), String> {
    let data: serde_json::Value = serde_json::from_slice(
        &std::fs::read(runs.join("fullmap-starts/selected.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let row = data["entries"]
        .as_array()
        .ok_or("no entry samples")?
        .iter()
        .find(|r| r["name"] == name)
        .ok_or("unknown entry sample")?;
    let state: X = serde_json::from_value(row["state"].clone()).map_err(|e| e.to_string())?;
    let mut player = port::LocalPlayer::new(
        port::Vec3::new(state[0], state[1], state[2]),
        row["yaw"].as_f64().unwrap() as f32,
        row["pitch"].as_f64().unwrap() as f32,
    );
    player.delta_movement = port::Vec3::new(state[3], state[4], state[5]);
    player.fall_flying = true;
    player.pose = port::Pose::FallFlying;
    player.on_ground = false;
    let observed: Vec<[f64; 3]> =
        serde_json::from_value(row["xyz"].clone()).map_err(|e| e.to_string())?;
    let observed_yaw: Vec<f64> =
        serde_json::from_value(row["yaw_path"].clone()).map_err(|e| e.to_string())?;
    let observed_pitch: Vec<f64> =
        serde_json::from_value(row["pitch_path"].clone()).map_err(|e| e.to_string())?;
    let mut check = player.clone();
    let mut miss = 0_f64;
    for i in 1..=2 {
        let input = InputRow {
            yaw: observed_yaw[i],
            pitch: observed_pitch[i],
            keys: "-".into(),
        };
        port::tick(&mut check, &input.tick_input()?, _world)
            .map_err(|e| format!("snapshot validation: {e:?}"))?;
        for (actual, expected) in [check.position.x, check.position.y, check.position.z]
            .iter()
            .zip(observed[i])
        {
            miss = miss.max((actual - expected).abs());
        }
    }
    println!("entry {name}: two-tick faithful reproduction error {miss:.8} blocks");
    if miss > 0.002 {
        return Err(format!(
            "{name}: observed entry does not reproduce adjacent poses ({miss} blocks)"
        ));
    }
    let rec = Trajectory {
        header: Header::new(
            Some(course),
            "conditional_startbox_snapshot",
            &format!(
                "{}: observed local exit; no startup prefix reconstructed",
                row["id"].as_str().unwrap()
            ),
        ),
        initial: etas::state::FullState::from(&player),
        arrivals: vec![],
        rows: vec![],
    };
    let reference = &row["reference"];
    let xyz: Vec<[f64; 3]> =
        serde_json::from_value(reference["xyz"].clone()).map_err(|e| e.to_string())?;
    let t: Vec<usize> =
        serde_json::from_value(reference["t"].clone()).map_err(|e| e.to_string())?;
    let yaw: Vec<f64> =
        serde_json::from_value(reference["yaw_path"].clone()).map_err(|e| e.to_string())?;
    let pitch: Vec<f64> =
        serde_json::from_value(reference["pitch_path"].clone()).map_err(|e| e.to_string())?;
    let mut x = vec![state];
    let mut u = Vec::new();
    for i in 1..xyz.len() {
        if xyz[i][0] <= x.last().unwrap()[0] {
            continue;
        }
        let dt = (t[i] - t[i - 1]).max(1) as f64;
        let next = [
            xyz[i][0],
            xyz[i][1],
            xyz[i][2],
            (xyz[i][0] - xyz[i - 1][0]) / dt,
            (xyz[i][1] - xyz[i - 1][1]) / dt,
            (xyz[i][2] - xyz[i - 1][2]) / dt,
        ];
        u.push(control(lead_of(x.last().unwrap(), yaw[i]), pitch[i]));
        x.push(next);
        if next[0] > 496. {
            break;
        }
    }
    let base = Saved {
        name: "sample_reference".into(),
        start_tick: 0,
        x,
        u,
        signature: vec![],
    };
    Ok((rec, base))
}
