//! cargo run --release -p speedchecker --bin plot_runs
//! Draw recorded paths directly, without claiming fitted course rules.
use std::path::Path;
use view::color::series;
use view::{Camera, Color, Image, Marker, Scene, Stroke, TubeCut, V3, WorldStyle, tools};
struct Run {
    index: usize,
    label: String,
    player: String,
    xyz: Vec<V3>,
}
fn color(r: &Run) -> Color {
    series(match r.player.as_str() {
        "lqmbda" => 0,
        "sonicpineapple" => 1,
        _ => 2,
    })
}
fn sheet(scene: &Scene, runs: &[&Run], frame: &[V3], title: &str, path: &Path, width: u32) {
    let points: Vec<V3> = runs
        .iter()
        .flat_map(|r| r.xyz.iter().step_by(2).copied())
        .collect();
    let mut imgs = Vec::new();
    for (name, camera) in [
        ("top", Camera::top(frame)),
        ("side, looking toward +x", Camera::side(frame, 90.0)),
        ("perspective", Camera::fit(frame).from(155.0, 30.0)),
    ] {
        let height = width * 5 / 9;
        let viewport = scene.frame(&camera, width, height).view().clone();
        let cut = TubeCut::new(&viewport, &points, 5.0, 4.0);
        let mut f = scene.frame(&camera, width, height);
        f.style(WorldStyle::new().desaturate(0.8).keep(|b, _| cut.keeps(b)));
        for r in runs {
            f.polyline(
                &r.xyz,
                Stroke::new(color(r).alpha(if runs.len() > 1 { 0.35 } else { 1.0 }), 1.7)
                    .occluded(0.7),
            );
            f.point(r.xyz[0], Marker::circle(color(r), 3.0).occluded(0.7));
        }
        tools::rulers(&mut f);
        tools::compass(&mut f, None);
        tools::title(&mut f, &format!("{title} | {name}"));
        if runs.len() > 1 {
            let labels: Vec<_> = ["lqmbda", "sonicpineapple", "deftenvy"]
                .iter()
                .enumerate()
                .map(|(i, p)| {
                    (
                        format!(
                            "{p}: {} completed",
                            runs.iter().filter(|r| r.player == *p).count()
                        ),
                        series(i),
                    )
                })
                .collect();
            tools::legend(
                &mut f,
                &labels
                    .iter()
                    .map(|(s, c)| (s.as_str(), *c))
                    .collect::<Vec<_>>(),
            );
        }
        imgs.push(f.finish());
    }
    Image::grid(&imgs, 1).save(path).unwrap();
    println!("wrote {}", path.display());
}
fn main() {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let data: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(dir.join("runs/completed.json")).unwrap())
            .unwrap();
    let runs: Vec<Run> = data
        .as_array()
        .unwrap()
        .iter()
        .map(|r| Run {
            index: r["index"].as_u64().unwrap() as usize,
            label: r["label"].as_str().unwrap().into(),
            player: r["player"].as_str().unwrap().into(),
            xyz: serde_json::from_value(r["xyz"].clone()).unwrap(),
        })
        .collect();
    let world = world::World::load(&dir.join("speedchecker.world.gz")).unwrap();
    let scene = Scene::new(&world).unwrap();
    eprintln!("{:?}", scene.warnings());
    let out = dir.join("runs/plots");
    std::fs::create_dir_all(&out).unwrap();
    let all: Vec<_> = runs.iter().collect();
    let points: Vec<V3> = runs.iter().flat_map(|r| r.xyz.iter().copied()).collect();
    sheet(
        &scene,
        &all,
        &points,
        &format!("Speedchecker: all {} completed runs", runs.len()),
        &out.join("all.png"),
        1600,
    );
    let start: Vec<_> = points.iter().filter(|p| p[2] < 15.0).copied().collect();
    sheet(
        &scene,
        &all,
        &start,
        "Speedchecker: start close-up",
        &out.join("start.png"),
        1600,
    );
    for r in &runs {
        sheet(
            &scene,
            &[r],
            &r.xyz,
            &r.label,
            &out.join(format!("{:03}.png", r.index)),
            1100,
        );
    }
}
