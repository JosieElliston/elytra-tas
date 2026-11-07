//! Renders of `partition.py`'s probes, to catch a real run wrongly thrown out.
//!
//! usage: cargo run --release -p canyon --bin plot_partition
//!
//! Writes `runs/plots/rejected_start.png` and `rejected_end.png`: all of them together, then a panel
//! per attempt, over the kept runs in gray and the start area or finish as a white box. The
//! dot on each attempt is the move that fired the timer.

use std::io::{BufRead, BufReader};
use std::path::Path;

use serde::Deserialize;
use view::color::{INK, WHITE, series};
use view::{
    Camera, Color, Image, Marker, Scene, Stroke, TextStyle, TubeCut, V3, WorldStyle, tools,
};
use world::World;

const DIR: &str = env!("CARGO_MANIFEST_DIR");
const WIDTH: u32 = 1800;

#[derive(Deserialize, Clone)]
struct Run {
    id: String,
    probe: Option<String>,
    player: String,
    outcome: String,
    time: Option<f64>,
    end_i: usize,
    fire_i: usize,
    xyz: Vec<V3>,
}

impl Run {
    fn path(&self) -> &[V3] {
        &self.xyz[..=self.end_i]
    }
    fn label(&self) -> String {
        let mut parts = self.id.split(':');
        let source = parts.next().and_then(|s| s.get(5..10)).unwrap_or("");
        let tick = parts.next_back().unwrap_or("");
        let time = self
            .time
            .map_or("no time".to_string(), |t| format!("{t:.2} s"));
        format!("{} {source} @{tick}\n{} {time}", self.player, self.outcome)
    }
}

/// The probes of one sort (partition.py's "probe" field).
fn probes(all: &[Run], probe: &str) -> Vec<Run> {
    all.iter()
        .filter(|r| r.probe.as_deref() == Some(probe))
        .cloned()
        .collect()
}

fn load(kind: &str) -> Vec<Run> {
    let path = Path::new(DIR).join(format!("runs/partition/{kind}.jsonl.gz"));
    let Ok(f) = std::fs::File::open(&path) else {
        return vec![];
    };
    BufReader::new(flate2::read::GzDecoder::new(f))
        .lines()
        .map(|l| serde_json::from_str(&l.unwrap()).unwrap())
        .collect()
}

fn region(name: &str) -> (V3, V3) {
    let text = std::fs::read_to_string(Path::new(DIR).join("course.json")).unwrap();
    let c: serde_json::Value = serde_json::from_str(&text).unwrap();
    let w = &c["regions"][name]["working"];
    let v = |k: &str| -> V3 { std::array::from_fn(|i| w[k][i].as_f64().unwrap()) };
    (v("min"), v("max"))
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

/// What every panel of a sheet shares.
struct Area<'a> {
    scene: &'a Scene<'a>,
    kept: &'a [&'a Run],
    tube: Vec<V3>,
    bounds: (V3, V3),
}

impl Area<'_> {
    fn cut(&self, cam: &Camera, w: u32, h: u32) -> TubeCut {
        TubeCut::new(
            &self.scene.frame(cam, w, h).view().clone(),
            &self.tube,
            5.0,
            4.0,
        )
    }

    fn panel(
        &self,
        cam: &Camera,
        cut: &TubeCut,
        (w, h): (u32, u32),
        runs: &[(&Run, Color)],
        text: &str,
        big: bool,
    ) -> Image {
        let mut f = self.scene.frame(cam, w, h);
        f.style(WorldStyle::new().desaturate(0.85).keep(|b, _| cut.keeps(b)));
        if !big {
            f.samples(1);
        }
        for r in self.kept {
            f.polyline(
                r.path(),
                Stroke::new(WHITE.alpha(if big { 0.08 } else { 0.05 }), 1.0).occluded(0.5),
            );
        }
        f.aabb(
            self.bounds.0,
            self.bounds.1,
            Stroke::new(WHITE.alpha(0.9), 1.5).occluded(0.6),
            None,
        );
        for (r, c) in runs {
            f.polyline(
                r.path(),
                Stroke::new(*c, if big { 1.5 } else { 2.2 }).occluded(0.85),
            );
            f.point(
                r.xyz[r.fire_i.min(r.end_i)],
                Marker::circle(*c, if big { 4.0 } else { 7.0 })
                    .ring(WHITE)
                    .occluded(0.85),
            );
        }
        if big {
            tools::rulers(&mut f);
            tools::compass(&mut f, None);
            tools::title(&mut f, text);
        } else {
            f.text([3.0, 3.0], text, TextStyle::default().size(11.0));
        }
        f.finish()
    }
}

fn sheet(
    a: &Area,
    title: &str,
    groups: &[(&str, Vec<&Run>, Color)],
    frame: &[V3],
    side_panels: bool,
    cols: usize,
    out: &Path,
) {
    let top = Camera::top(frame);
    let side = Camera::side(frame, 0.0);
    let all: Vec<(&Run, Color)> = groups
        .iter()
        .flat_map(|(_, of, c)| of.iter().map(move |r| (*r, *c)))
        .collect();
    let mut images = vec![header(a.scene, title)];
    for (name, cam, h) in [
        ("top", &top, 720u32),
        ("side, looking toward +z", &side, 620),
    ] {
        let cut = a.cut(cam, WIDTH, h);
        images.push(a.panel(cam, &cut, (WIDTH, h), &all, name, true));
    }
    let w = WIDTH / cols as u32;
    let h = if side_panels { w * 5 / 8 } else { w * 3 / 4 };
    let (top_cut, side_cut) = (a.cut(&top, w, h), a.cut(&side, w, h));
    let mut cells = vec![];
    for (name, of, c) in groups {
        for r in of {
            let text = format!("{name}\n{}", r.label());
            let one = [(*r, *c)];
            if side_panels {
                let t = a.panel(&top, &top_cut, (w, h), &one, &text, false);
                let s = a.panel(&side, &side_cut, (w, h), &one, "", false);
                cells.push(Image::grid(&[t, s], 1));
            } else {
                cells.push(a.panel(&top, &top_cut, (w, h), &one, &text, false));
            }
        }
    }
    while cells.len() % cols != 0 {
        let blank = if side_panels { (w, 2 * h + 2) } else { (w, h) };
        cells.push(Image::new(blank.0, blank.1, [20, 23, 26, 255]));
    }
    images.push(Image::grid(&cells, cols));
    Image::grid(&images, 1).save(out).unwrap();
    println!("wrote {}", out.display());
}

fn main() {
    let world = World::load(&Path::new(DIR).join("canyon.world.gz")).unwrap();
    let scene = Scene::new(&world).unwrap();
    let (completed, incomplete) = (load("completed"), load("incomplete"));
    let kept: Vec<&Run> = completed.iter().chain(&incomplete).collect();
    let points: Vec<V3> = kept
        .iter()
        .flat_map(|r| r.path().iter().copied())
        .step_by(3)
        .collect();
    let out = Path::new(DIR).join("runs/plots");

    let all_probes = load("probes");
    let (start_probes, false_starts, failed) = (
        probes(&all_probes, "start_probe"),
        probes(&all_probes, "false_start"),
        probes(&all_probes, "failed_deploy"),
    );
    let rejected: Vec<V3> = start_probes
        .iter()
        .chain(&false_starts)
        .chain(&failed)
        .flat_map(|r| r.path().iter().copied())
        .collect();
    let tube: Vec<V3> = points.iter().chain(&rejected).copied().collect();
    let a = Area {
        scene: &scene,
        kept: &kept,
        tube,
        bounds: region("start_area"),
    };
    let frame: Vec<V3> = rejected.iter().copied().filter(|p| p[1] > 150.0).collect();
    let text = format!(
        "canyon, rejected at the start: {} start probes (blue, flown to find the faces), {} false starts (red, the timer started near the room), \
         {} failed deploys (purple). {} kept runs behind in gray.\nWhite box: the start area. Dot: the move that fired the timer. A line from the reset to the attempt's end.",
        start_probes.len(),
        false_starts.len(),
        failed.len(),
        kept.len()
    );
    let groups = [
        ("start probe", start_probes.iter().collect(), series(1)),
        ("false start", false_starts.iter().collect(), series(0)),
        ("failed deploy", failed.iter().collect(), series(3)),
    ];
    sheet(
        &a,
        &text,
        &groups,
        &frame,
        false,
        6,
        &out.join("rejected_start.png"),
    );

    let ends = probes(&all_probes, "end_probe");
    let rejected: Vec<V3> = ends.iter().flat_map(|r| r.path().iter().copied()).collect();
    let tube: Vec<V3> = points.iter().chain(&rejected).copied().collect();
    let a = Area {
        scene: &scene,
        kept: &kept,
        tube,
        bounds: region("finish"),
    };
    let frame: Vec<V3> = rejected.iter().copied().filter(|p| p[0] > 420.0).collect();
    let text = format!(
        "canyon, rejected at the finish: {} end probes, 60 ticks or more past x = 440, or 20 blocks off the line there. {} kept runs behind in gray.\nWhite box: the finish. \
         Each panel: top above, side below.",
        ends.len(),
        kept.len()
    );
    let groups = [("end probe", ends.iter().collect(), series(2))];
    sheet(
        &a,
        &text,
        &groups,
        &frame,
        true,
        4,
        &out.join("rejected_end.png"),
    );
}
