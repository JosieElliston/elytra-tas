//! Perspective of DDP starts, ending at each run's reset-aware timer trigger tick.
use etas::{course::Course, solve::bounces::state_at, trajectory::Trajectory};
use serde_json::{Value, json};
use std::path::Path;
use view::{Camera, Color, Marker, Scene, Stroke, WorldStyle, tools};
const COLORS: [u32; 6] = [0x1565c0, 0x00a6a6, 0x53a548, 0xe6a319, 0xd74b42, 0x8c1c44];
fn color(t: f64, palette: &[(f64, u32)]) -> Color {
    for p in palette.windows(2) {
        if t <= p[1].0 {
            return Color::hex(p[0].1).lerp(
                Color::hex(p[1].1),
                ((t - p[0].0) / (p[1].0 - p[0].0)).clamp(0., 1.) as f32,
            );
        }
    }
    Color::hex(palette.last().unwrap().1)
}
fn main() -> Result<(), String> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let (course, w) = Course::load(dir)?;
    let scene = Scene::new(&w)?;
    let summary: Value = serde_json::from_str(
        &std::fs::read_to_string(dir.join("runs/bounce_ddp/summary.json"))
            .map_err(|e| e.to_string())?,
    )
    .unwrap();
    let out = dir.join("runs/bounce_ddp_views");
    std::fs::create_dir_all(&out).map_err(|e| e.to_string())?;
    // Look from the left toward the dense start cluster, rather than centering
    // the camera on the full platform and its lone far-right setup.
    let camera = Camera::look_at([-4., 35., 16.], [1., 26., -2.]).fov(52.);
    let (width, height) = (1500, 950);
    let mut background = scene.frame(&camera, width, height);
    // Remove the roof and distant course so the start room is open to the camera.
    background.style(
        WorldStyle::new()
            .desaturate(0.9)
            .keep(|b, _| b.y >= 19 && b.y < 31 && b.z < 6),
    );
    tools::compass(&mut background, None);
    background
        .finish()
        .save(out.join("start_perspective_background.png"))?;
    let mut f = scene.frame(&camera, width, height);
    f.style(
        WorldStyle::new()
            .desaturate(0.9)
            .keep(|b, _| b.y >= 19 && b.y < 31 && b.z < 6),
    );
    let bounds = &course.region("start_area")?.working;
    let corners: Vec<[f64; 3]> = (0..8)
        .map(|mask| {
            std::array::from_fn(|axis| {
                if mask & (1 << axis) == 0 {
                    bounds.min[axis].unwrap()
                } else {
                    bounds.max[axis].unwrap()
                }
            })
        })
        .collect();
    let mut box_edges = Vec::new();
    for i in 0..8 {
        for axis in 0..3 {
            if i & (1 << axis) == 0 {
                let edge = [corners[i], corners[i | (1 << axis)]];
                f.polyline(
                    &edge,
                    Stroke::new(Color::hex(0xffffff).alpha(0.75), 1.4)
                        .halo(0.7)
                        .occluded(1.),
                );
                box_edges.push(edge.map(|p| {
                    let q = f.project(p).unwrap();
                    [q[0], q[1]]
                }));
            }
        }
    }
    let mut paths = Vec::new();
    let mut results: Vec<_> = summary["results"]
        .as_array()
        .unwrap()
        .iter()
        .cloned()
        .collect();
    let fastest = results
        .iter()
        .map(|r| r["after"]["secant_ticks"].as_f64().unwrap() * 0.05)
        .fold(f64::INFINITY, f64::min);
    let slowest = (results
        .iter()
        .map(|r| r["after"]["secant_ticks"].as_f64().unwrap() * 0.05)
        .fold(7., f64::max)
        * 100.)
        .ceil()
        / 100.;
    // Up to 7 s uses 90% of the same continuous color ramp. Slower runs
    // remain visible in the final 10%, rather than flattening the fast starts.
    let mut palette: Vec<(f64, u32)> = (0..6)
        .map(|i| {
            let q = i as f64 / 5.;
            (
                if q <= 0.9 {
                    fastest + (7. - fastest) * q / 0.9
                } else {
                    slowest
                },
                COLORS[i],
            )
        })
        .collect();
    let at_seven = Color::hex(COLORS[4]).lerp(Color::hex(COLORS[5]), 0.5);
    let seven_rgb = ((at_seven.r * 255.).round() as u32) << 16
        | ((at_seven.g * 255.).round() as u32) << 8
        | (at_seven.b * 255.).round() as u32;
    palette.insert(5, (7., seven_rgb));
    results.sort_by(|a, b| {
        b["after"]["secant_ticks"]
            .as_f64()
            .unwrap()
            .total_cmp(&a["after"]["secant_ticks"].as_f64().unwrap())
    });
    for meta in results {
        let i = meta["index"].as_u64().unwrap();
        let clean = meta["clean_boundary"].as_u64().unwrap() as usize;
        let timer = meta["after"]["timer"].as_u64().unwrap() as usize;
        let t = Trajectory::read(&dir.join(format!("runs/bounce_ddp/{i:03}.traj.jsonl")))?;
        let reset = meta["clock_reset_tick"].as_u64().unwrap() as usize;
        assert!(reset <= timer && timer <= t.rows.len());
        let prefix: Vec<_> = (reset..=clean.min(timer))
            .map(|k| state_at(&t, k).position)
            .collect();
        let suffix: Vec<_> = if clean <= timer {
            (clean..=timer).map(|k| state_at(&t, k).position).collect()
        } else {
            Vec::new()
        };
        let seconds = meta["after"]["secant_ticks"].as_f64().unwrap() * 0.05;
        let col = color(seconds, &palette);
        f.polyline(
            &prefix,
            Stroke::new(col.alpha(0.24), 1.3).halo(0.).occluded(1.),
        );
        f.polyline(
            &suffix,
            Stroke::new(col.alpha(0.68), 2.).halo(0.15).occluded(1.),
        );
        let end = state_at(&t, timer).position;
        f.point(
            end,
            Marker::circle(col, 3.2)
                .ring(Color::hex(0xffffff))
                .occluded(1.),
        );
        let project = |p: &[[f64; 3]]| {
            p.iter()
                .map(|&p| f.project(p).unwrap())
                .map(|p| [(p[0] * 10.).round() / 10., (p[1] * 10.).round() / 10.])
                .collect::<Vec<_>>()
        };
        let end = f.project(end).unwrap();
        paths.push(json!({"index":i,"seconds":seconds,"timer":timer,"reset":reset,"prefix":project(&prefix),"suffix":project(&suffix),"endpoint":[end[0],end[1]],"color":format!("#{:02x}{:02x}{:02x}",(col.r*255.)as u8,(col.g*255.)as u8,(col.b*255.)as u8)}));
    }
    tools::compass(&mut f, None);
    let labels: Vec<_> = palette
        .iter()
        .map(|&(s, _)| (format!("{s:.2}s"), color(s, &palette)))
        .collect();
    tools::legend(
        &mut f,
        &labels
            .iter()
            .map(|(s, c)| (s.as_str(), *c))
            .collect::<Vec<_>>(),
    );
    f.finish().save(out.join("start_perspective.png"))?;
    std::fs::write(
        out.join("start_perspective.json"),
        serde_json::to_string(
            &json!({"width":width,"height":height,"paths":paths,"colors":palette,"start_box":box_edges,"maximum":slowest}),
        )
        .unwrap(),
    )
    .map_err(|e| e.to_string())?;
    println!("{}", out.join("start_perspective.png").display());
    Ok(())
}
