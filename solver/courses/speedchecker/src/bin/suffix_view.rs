//! Render the optimized collection with a shared completion-time palette.
use etas::{course::Course, solve::bounces::state_at, trajectory::Trajectory};
use serde_json::{Value, json};
use std::path::Path;
use view::{Camera, Color, Marker, Scene, Stroke, tools};
const COLORS: [(f64, u32); 6] = [
    (6.45, 0x1565c0),
    (6.7, 0x00a6a6),
    (7., 0x53a548),
    (7.5, 0xe6a319),
    (8.5, 0xd74b42),
    (12., 0x8c1c44),
];
fn color(t: f64) -> Color {
    for p in COLORS.windows(2) {
        if t <= p[1].0 {
            return Color::hex(p[0].1).lerp(
                Color::hex(p[1].1),
                ((t - p[0].0) / (p[1].0 - p[0].0)).clamp(0., 1.) as f32,
            );
        }
    }
    Color::hex(COLORS[5].1)
}
fn distance(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let d = [b[0] - a[0], b[1] - a[1]];
    let q = ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-20);
    let q = q.clamp(0., 1.);
    (p[0] - a[0] - q * d[0]).hypot(p[1] - a[1] - q * d[1])
}
fn simplify(p: &[[f64; 2]]) -> Vec<[f64; 2]> {
    if p.len() < 3 {
        return p.to_vec();
    }
    let (i, d) = (1..p.len() - 1)
        .map(|i| (i, distance(p[i], p[0], p[p.len() - 1])))
        .max_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap();
    if d < 0.45 {
        return vec![p[0], p[p.len() - 1]];
    }
    let mut a = simplify(&p[..=i]);
    a.pop();
    a.extend(simplify(&p[i..]));
    a
}
fn main() -> Result<(), String> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let regularized = std::env::args().any(|a| a == "--regularized");
    let ddp = std::env::args().any(|a| a == "--ddp");
    let (collection, summary, views) = if ddp {
        ("bounce_ddp", "bounce_ddp/summary", "bounce_ddp_views")
    } else if regularized {
        (
            "suffix_regularized",
            "suffix_regularization_summary",
            "regularized_views",
        )
    } else {
        (
            "suffix_optimize",
            "suffix_optimization_summary",
            "suffix_views",
        )
    };
    let (c, w) = Course::load(dir)?;
    let scene = Scene::new(&w)?;
    let data: Value = serde_json::from_str(
        &std::fs::read_to_string(dir.join(format!("runs/{summary}.json")))
            .map_err(|e| e.to_string())?,
    )
    .unwrap();
    let mut runs: Vec<_> = data["results"]
        .as_array()
        .unwrap()
        .iter()
        .map(|r| {
            let i = r["index"].as_u64().unwrap() as usize;
            (
                r.clone(),
                Trajectory::read(&dir.join(format!("runs/{collection}/{i:03}.traj.jsonl")))
                    .unwrap(),
            )
        })
        .collect();
    runs.sort_by(|a, b| {
        b.0["after"]["ticks"]
            .as_u64()
            .cmp(&a.0["after"]["ticks"].as_u64())
    });
    let out = dir.join(format!("runs/{views}"));
    std::fs::create_dir_all(&out).map_err(|e| e.to_string())?;
    let all = [[-9., -34., -9.], [25., 35., 152.]];
    let start = [[-9., 19., -9.], [25., 35., 17.]];
    let panels = [
        ("course_top", Camera::top(&all), 480, 1600, true),
        ("course_side", Camera::side(&all, 90.), 1500, 680, false),
        ("start_top", Camera::top(&start), 1100, 810, true),
        ("start_side", Camera::side(&start, 90.), 1100, 650, false),
    ];
    let mut projection = Vec::new();
    for (name, camera, width, height, top) in panels {
        let style = || {
            if top {
                view::WorldStyle::new()
                    .desaturate(0.94)
                    .keep(|b, _| b.y < 30)
            } else {
                view::WorldStyle::new()
                    .desaturate(0.94)
                    .keep(|b, _| b.x < 10)
            }
        };
        let mut background = scene.frame(&camera, width, height);
        background.style(style());
        tools::rulers(&mut background);
        tools::compass(&mut background, None);
        background
            .finish()
            .save(out.join(format!("{name}_background.png")))?;
        let mut f = scene.frame(&camera, width, height);
        f.style(style());
        let mut paths = Vec::new();
        for (meta, t) in &runs {
            let i = meta["index"].as_u64().unwrap() as usize;
            let clean = meta["clean_boundary"].as_u64().unwrap() as usize;
            let finish = meta["after"]["finish"].as_u64().unwrap() as usize;
            let seconds = meta["after"][if ddp { "secant_ticks" } else { "ticks" }]
                .as_f64()
                .unwrap()
                * 0.05;
            let col = color(seconds);
            let reset = t
                .arrivals
                .iter()
                .filter(|a| matches!(a.event, etas::server::ServerEvent::Teleport { .. }))
                .map(|a| a.tick)
                .max()
                .unwrap_or(0);
            let prefix: Vec<_> = (reset..=clean).map(|k| state_at(t, k).position).collect();
            let suffix: Vec<_> = (clean..=finish).map(|k| state_at(t, k).position).collect();
            f.polyline(
                &prefix,
                Stroke::new(col.alpha(0.20), 1.2).halo(0.).occluded(1.),
            );
            f.polyline(
                &suffix,
                Stroke::new(col.alpha(0.62), 1.8).halo(0.2).occluded(1.),
            );
            let clean_pos = state_at(t, clean).position;
            f.point(
                clean_pos,
                Marker::circle(col, 4.)
                    .ring(Color::hex(0xffffff))
                    .occluded(1.),
            );
            let report: Value = serde_json::from_str(
                &std::fs::read_to_string(dir.join(format!("runs/{collection}/{i:03}.verify.json")))
                    .map_err(|e| e.to_string())?,
            )
            .unwrap();
            let bounces: Vec<_> = report["bounces"]
                .as_array()
                .unwrap()
                .iter()
                .filter(|b| {
                    let k = b["landing"].as_u64().unwrap() as usize;
                    k >= clean && k < finish
                })
                .map(|b| state_at(t, b["landing"].as_u64().unwrap() as usize).position)
                .collect();
            for &p in &bounces {
                f.point(
                    p,
                    Marker::circle(col, 2.2)
                        .ring(Color::hex(0xffffff))
                        .occluded(1.),
                );
            }
            let project = |points: &[[f64; 3]]| {
                let p: Vec<_> = points
                    .iter()
                    .filter_map(|&p| {
                        f.project(p)
                            .map(|q| [(q[0] * 10.).round() / 10., (q[1] * 10.).round() / 10.])
                    })
                    .collect();
                simplify(&p)
            };
            let baseline = if ddp {
                let old = Trajectory::read(
                    &dir.join(format!("runs/suffix_regularized/{i:03}.traj.jsonl")),
                )?;
                let finish = meta["before"]["finish"].as_u64().unwrap() as usize;
                project(
                    &(clean..=finish)
                        .map(|k| state_at(&old, k).position)
                        .collect::<Vec<_>>(),
                )
            } else {
                Vec::new()
            };
            let p = state_at(t, clean);
            let v = p.delta_movement;
            let projected_clean = f.project(clean_pos).unwrap();
            paths.push(json!({"index":i,"seconds":seconds,"baseline":baseline,"color":format!("#{:02x}{:02x}{:02x}",(col.r*255.)as u8,(col.g*255.)as u8,(col.b*255.)as u8),"prefix":project(&prefix),"suffix":project(&suffix),"clean":[projected_clean[0],projected_clean[1]],"bounces":bounces.iter().filter_map(|&p|f.project(p).map(|q|[q[0],q[1]])).collect::<Vec<_>>(),"clean_position":p.position,"clean_speed":v[0].hypot(v[2]),"hops":bounces.len()}));
        }
        tools::rulers(&mut f);
        tools::compass(&mut f, None);
        let legend: Vec<_> = COLORS
            .iter()
            .map(|&(s, _)| (format!("{s:.2}s"), color(s)))
            .collect();
        tools::legend(
            &mut f,
            &legend
                .iter()
                .map(|(s, c)| (s.as_str(), *c))
                .collect::<Vec<_>>(),
        );
        f.finish().save(out.join(format!("{name}.png")))?;
        let region = &c.region("start_area")?.working;
        let corners: Vec<_> = if top {
            vec![
                [region.min[0].unwrap(), 27., region.min[2].unwrap()],
                [region.max[0].unwrap(), 27., region.min[2].unwrap()],
                [region.max[0].unwrap(), 27., region.max[2].unwrap()],
                [region.min[0].unwrap(), 27., region.max[2].unwrap()],
            ]
        } else {
            vec![
                [7.5, region.min[1].unwrap(), region.min[2].unwrap()],
                [7.5, region.max[1].unwrap(), region.min[2].unwrap()],
                [7.5, region.max[1].unwrap(), region.max[2].unwrap()],
                [7.5, region.min[1].unwrap(), region.max[2].unwrap()],
            ]
        };
        let border: Vec<_> = corners
            .iter()
            .map(|&p| {
                let q = scene.frame(&camera, width, height).project(p).unwrap();
                [q[0], q[1]]
            })
            .collect();
        projection
            .push(json!({"name":name,"width":width,"height":height,"paths":paths,"border":border}));
        println!("rendered {name}");
    }
    std::fs::write(
        out.join("projection.json"),
        serde_json::to_string(&json!({"panels":projection,"colors":COLORS})).unwrap(),
    )
    .map_err(|e| e.to_string())?;
    Ok(())
}
