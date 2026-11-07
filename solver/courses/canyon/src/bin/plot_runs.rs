//! Every canyon run that started the timer, drawn together, from `tools/timer_runs.py`.
//!
//! usage: cargo run --release -p canyon --bin plot_runs
//!
//! Writes these to `courses/canyon/runs/plots/`: `all.png` (top, side, perspective), `by_player.png`
//! and `ends.png` (the start and finish, close up). A dot is where a run that didn't finish
//! ended. Lines go from the reset before the timer to the finish or the end of the attempt.

use std::collections::BTreeMap;
use std::io::{BufRead, BufReader};
use std::path::Path;

use serde::Deserialize;
use view::color::{INK, series};
use view::{
    Camera, Color, Image, Marker, Scene, Stroke, TextStyle, TubeCut, V3, WorldStyle, tools,
};
use world::World;

const DIR: &str = env!("CARGO_MANIFEST_DIR");
const WIDTH: u32 = 1800;
/// Fixed so a player keeps one color on every sheet.
const PLAYERS: [&str; 3] = ["sonicpineapple", "lqmbda", "deftenvy"];

#[derive(Deserialize)]
struct Run {
    player: String,
    outcome: String,
    time: Option<f64>,
    end_i: usize,
    xyz: Vec<V3>,
}

impl Run {
    fn path(&self) -> &[V3] {
        &self.xyz[..=self.end_i]
    }
    fn color(&self) -> Color {
        series(
            PLAYERS
                .iter()
                .position(|p| *p == self.player)
                .expect("a player without a color"),
        )
    }
}

fn load() -> Vec<Run> {
    let path = Path::new(DIR).join("runs/timer_runs.jsonl.gz");
    let f = std::fs::File::open(&path).expect("run tools/timer_runs.py first");
    let mut runs: Vec<Run> = BufReader::new(flate2::read::GzDecoder::new(f))
        .lines()
        .map(|l| serde_json::from_str(&l.unwrap()).unwrap())
        .collect();
    // most runs first, so the biggest pile doesn't bury the rest
    let count = |p: &str| runs.iter().filter(|r| r.player == p).count();
    let counts: BTreeMap<String, usize> =
        PLAYERS.iter().map(|p| (p.to_string(), count(p))).collect();
    runs.sort_by_key(|r| std::cmp::Reverse(counts[&r.player]));
    runs
}

fn legend_lines(runs: &[&Run]) -> Vec<(String, Color)> {
    PLAYERS
        .iter()
        .enumerate()
        .filter_map(|(i, p)| {
            let of: Vec<_> = runs.iter().filter(|r| r.player == *p).collect();
            if of.is_empty() {
                return None;
            }
            let done: Vec<f64> = of
                .iter()
                .filter(|r| r.outcome == "finish")
                .filter_map(|r| r.time)
                .collect();
            let best = done.iter().cloned().fold(f64::MAX, f64::min);
            let best = if done.is_empty() {
                String::new()
            } else {
                format!(", best {best:.2}")
            };
            Some((
                format!("{p}: {} runs, {} finished{best}", of.len(), done.len()),
                series(i),
            ))
        })
        .collect()
}

struct Panel<'a> {
    name: String,
    camera: Camera,
    runs: Vec<&'a Run>,
    height: u32,
}

fn draw(scene: &Scene, p: &Panel, cut: &[V3]) -> Image {
    let view_only = scene.frame(&p.camera, WIDTH, p.height).view().clone();
    let tube = TubeCut::new(&view_only, cut, 5.0, 4.0);
    let mut f = scene.frame(&p.camera, WIDTH, p.height);
    f.style(
        WorldStyle::new()
            .desaturate(0.75)
            .keep(|b, _| tube.keeps(b)),
    );
    let many = p.runs.len() > 100;
    for r in &p.runs {
        let finished = r.outcome == "finish";
        let a = if finished {
            if many { 0.4 } else { 0.6 }
        } else if many {
            0.22
        } else {
            0.4
        };
        f.polyline(r.path(), Stroke::new(r.color().alpha(a), 1.2).occluded(0.7));
    }
    for r in &p.runs {
        if r.outcome != "finish" {
            f.point(
                *r.path().last().unwrap(),
                Marker::circle(r.color().alpha(0.85), 3.0).occluded(0.7),
            );
        }
    }
    tools::rulers(&mut f);
    tools::compass(&mut f, None);
    tools::title(&mut f, &p.name);
    let lines = legend_lines(&p.runs);
    let legend: Vec<(&str, Color)> = lines.iter().map(|(s, c)| (s.as_str(), *c)).collect();
    tools::legend(&mut f, &legend);
    f.finish()
}

fn header(scene: &Scene, text: &str) -> Image {
    let height = text.lines().count() as u32 * 17 + 14;
    let mut f = scene.frame(&Camera::look_at([0.0; 3], [0.0, 0.0, 1.0]), WIDTH, height);
    f.style(WorldStyle::new().hidden().background(INK));
    f.samples(1);
    f.text(
        [6.0, 6.0],
        text,
        TextStyle::default().size(13.0).background(None),
    );
    f.finish()
}

fn sheet(scene: &Scene, title: &str, panels: Vec<Panel>, cut: &[V3], out: &Path) {
    let mut images = vec![header(scene, title)];
    images.extend(panels.iter().map(|p| draw(scene, p, cut)));
    Image::grid(&images, 1).save(out).unwrap();
    println!("wrote {}", out.display());
}

fn main() {
    let world = World::load(&Path::new(DIR).join("canyon.world.gz")).unwrap();
    let scene = Scene::new(&world).unwrap();
    let runs = load();
    let all: Vec<&Run> = runs.iter().collect();
    let points: Vec<V3> = runs.iter().flat_map(|r| r.path().iter().copied()).collect();
    // thinned: the cut only needs where the paths go
    let cut: Vec<V3> = points.iter().step_by(3).copied().collect();
    let out = Path::new(DIR).join("runs/plots");
    std::fs::create_dir_all(&out).unwrap();

    let finished = runs.iter().filter(|r| r.outcome == "finish").count();
    let note = format!(
        "canyon: all {} recorded runs that started the timer, {finished} finished; lines from the reset to the finish or the attempt's end\n\
         dots: where a run that didn't finish ended. Blocks hiding the paths are cut away.",
        runs.len()
    );
    sheet(
        &scene,
        &note,
        vec![
            Panel {
                name: "top".into(),
                camera: Camera::top(&points),
                runs: all.clone(),
                height: 620,
            },
            Panel {
                name: "side, looking toward +z".into(),
                camera: Camera::side(&points, 0.0),
                runs: all.clone(),
                height: 620,
            },
            Panel {
                name: "perspective".into(),
                camera: Camera::fit(&points).from(25.0, 30.0).fov(40.0),
                runs: all.clone(),
                height: 900,
            },
        ],
        &cut,
        &out.join("all.png"),
    );

    let mut by: BTreeMap<usize, Vec<&Run>> = BTreeMap::new();
    for r in &runs {
        by.entry(PLAYERS.iter().position(|p| *p == r.player).unwrap())
            .or_default()
            .push(r);
    }
    let mut panels = vec![];
    for (i, of) in &by {
        panels.push(Panel {
            name: format!("{}, top", PLAYERS[*i]),
            camera: Camera::top(&points),
            runs: of.clone(),
            height: 500,
        });
        panels.push(Panel {
            name: format!("{}, side", PLAYERS[*i]),
            camera: Camera::side(&points, 0.0),
            runs: of.clone(),
            height: 500,
        });
    }
    sheet(&scene, &note, panels, &cut, &out.join("by_player.png"));

    let near =
        |f: &dyn Fn(&V3) -> bool| -> Vec<V3> { points.iter().filter(|p| f(p)).copied().collect() };
    let start = near(&|p| p[0] < -225.0);
    let finish = near(&|p| p[0] > 420.0);
    let start_panels = |name: &str, frame: &[V3]| {
        vec![
            Panel {
                name: format!("{name}, top"),
                camera: Camera::top(frame),
                runs: all.clone(),
                height: 800,
            },
            Panel {
                name: format!("{name}, side"),
                camera: Camera::side(frame, 0.0),
                runs: all.clone(),
                height: 700,
            },
        ]
    };
    let mut panels = start_panels("start", &start);
    panels.extend(start_panels("finish", &finish));
    sheet(&scene, &note, panels, &cut, &out.join("ends.png"));
}
