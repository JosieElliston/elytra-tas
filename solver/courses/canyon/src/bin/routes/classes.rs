//! Obstacle activity and avoidance faces, with inactive obstacles left unpartitioned.
use super::*;
type P = [f64; 3];

fn sub(a: P, b: P) -> P {
    std::array::from_fn(|i| a[i] - b[i])
}
fn dot(a: P, b: P) -> f64 {
    (0..3).map(|i| a[i] * b[i]).sum()
}
fn lerp(a: P, b: P, t: f64) -> P {
    std::array::from_fn(|i| a[i] + t * (b[i] - a[i]))
}

/// Clip the actual continuous L-move path, not chords between tick states.
fn path(s: &Saved, lo: f64, hi: f64) -> Option<Vec<P>> {
    if s.x.first()?[0] > lo || s.x.last()?[0] < hi {
        return None;
    }
    let mut out = Vec::new();
    for k in 0..s.u.len() {
        let (_, legs) = ddp::step(&Generic::default(), &s.x[k], s.u[k]);
        for pair in legs.windows(2) {
            let [a, b] = [pair[0], pair[1]];
            if b[0] < a[0] - 1e-9 {
                return None;
            }
            if b[0] < lo || a[0] > hi {
                continue;
            }
            let delta = b[0] - a[0];
            let (a, b) = if delta > 1e-10 {
                (
                    lerp(a, b, ((lo - a[0]) / delta).clamp(0., 1.)),
                    lerp(a, b, ((hi - a[0]) / delta).clamp(0., 1.)),
                )
            } else {
                (a, b)
            };
            for p in [a, b] {
                if out
                    .last()
                    .is_none_or(|&q| dot(sub(q, p), sub(q, p)) > 1e-18)
                {
                    out.push(p);
                }
            }
        }
    }
    (out.len() > 1).then_some(out)
}

struct Route {
    name: String,
    source: String,
    saved: Saved,
}

/// Clearance and dominant separating face of an axis-aligned L leg. The face
/// is a visual proxy for the constraint normal, not an optimization multiplier.
fn relation(path: &[P], b: &Aabb) -> (f64, usize) {
    let mut best = (f64::INFINITY, 0);
    let lo = [b.min[0] - 0.3, b.min[1] - 0.6, b.min[2] - 0.3];
    let hi = [b.max[0] + 0.3, b.max[1], b.max[2] + 0.3];
    for pair in path.windows(2) {
        let distance = sim::generic::ghost::leg_sdf(pair[0], pair[1], b);
        if distance >= best.0 {
            continue;
        }
        let mut gap = (f64::NEG_INFINITY, 0);
        for axis in 0..3 {
            let minus = lo[axis] - pair[0][axis].max(pair[1][axis]);
            let plus = pair[0][axis].min(pair[1][axis]) - hi[axis];
            for (g, face) in [(minus, axis * 2), (plus, axis * 2 + 1)] {
                if g > gap.0 {
                    gap = (g, face);
                }
            }
        }
        best = (distance, gap.1);
    }
    best
}

// Merge vertical runs with an identical footprint: a post's shaft is one
// feature, so clearing its top does not assign a side of every block below it.
fn columns(boxes: &[Aabb]) -> Vec<Aabb> {
    let mut groups = std::collections::BTreeMap::<[i32; 4], Vec<Aabb>>::new();
    for &b in boxes {
        let key = [b.min[0], b.max[0], b.min[2], b.max[2]].map(|x| (x * 4096.).round() as i32);
        groups.entry(key).or_default().push(b);
    }
    let mut out = Vec::new();
    for mut group in groups.into_values() {
        group.sort_by(|a, b| a.min[1].total_cmp(&b.min[1]));
        let mut run = group[0];
        for b in group.into_iter().skip(1) {
            if b.min[1] <= run.max[1] + 1e-8 {
                run.max[1] = run.max[1].max(b.max[1]);
            } else {
                out.push(run);
                run = b;
            }
        }
        out.push(run);
    }
    out
}

pub(super) fn run(_base: &Saved, world: &World, runs: &Path) -> Result<(), String> {
    let dir = runs.join("classes");
    std::fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
    let mut routes = Vec::new();
    let manifest: serde_json::Value = serde_json::from_slice(
        &std::fs::read(runs.join("routes/search.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    for row in manifest["candidates"].as_array().ok_or("no proposals")? {
        let name = row["name"].as_str().unwrap();
        routes.push(Route {
            name: name.into(),
            source: "proposal".into(),
            saved: read_saved(&runs.join(format!("routes/{name}.plan.json")))?,
        });
    }
    let mut files = std::fs::read_dir(runs.join("segments"))
        .map_err(|e| e.to_string())?
        .map(|e| e.map(|e| e.path()).map_err(|e| e.to_string()))
        .collect::<Result<Vec<_>, _>>()?;
    files.sort();
    for file in files {
        if file
            .file_name()
            .unwrap()
            .to_string_lossy()
            .contains("_exit")
            && file.extension().is_some_and(|e| e == "json")
        {
            let saved = read_saved(&file)?;
            routes.push(Route {
                name: saved.name.clone(),
                source: "local".into(),
                saved,
            });
        }
    }
    let bank: serde_json::Value = serde_json::from_slice(
        &std::fs::read(runs.join("segments/seed-bank.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    for row in bank["flights"].as_array().ok_or("no verified bank")? {
        routes.push(Route {
            name: row["name"].as_str().unwrap().into(),
            source: "verified".into(),
            saved: read_saved(
                &runs
                    .join("segments")
                    .join(row["generic_plan"].as_str().unwrap()),
            )?,
        });
    }
    let paths: Vec<_> = routes
        .iter()
        .map(|r| path(&r.saved, 54., 130.).ok_or(format!("{} misses span", r.name)))
        .collect::<Result<_, _>>()?;
    let w = Walls::region(world, [45, 25, 25], [145, 90, 95], 1.);
    let mut features: Vec<_> = columns(&w.boxes)
        .into_iter()
        .filter_map(|b| {
            if b.max[0] < 65. || b.min[0] > 130. {
                return None;
            }
            let relations: Vec<_> = paths.iter().map(|p| relation(p, &b)).collect();
            let close = relations.iter().filter(|r| r.0 < 0.5).count();
            (close > 0).then_some((b, relations, close))
        })
        .collect();
    features.sort_by_key(|(_, _, n)| std::cmp::Reverse(*n));
    let mut data = serde_json::json!({"method":"active obstacle-face signatures; clearance threshold chosen in viewer; inactive obstacles contribute no left/right label; clearance is a geometric relevance proxy, not a shadow price","faces":["-x","+x","below","above","-z","+z"],"routes":routes.iter().map(|r|serde_json::json!({"name":r.name,"source":r.source})).collect::<Vec<_>>()});
    data["features"]=serde_json::json!(features.iter().enumerate().map(|(i,(b,relations,count))|serde_json::json!({"id":i,"min":b.min,"max":b.max,"near_count":count,"relations":relations})).collect::<Vec<_>>());
    println!(
        "{} routes, {} relevant obstacle columns",
        routes.len(),
        features.len()
    );
    write_json(&dir.join("classes.json"), &data)?;
    render(
        world,
        &routes,
        &features.iter().map(|r| r.0).collect::<Vec<_>>(),
        &dir,
    )?;
    let views: serde_json::Value =
        serde_json::from_slice(&std::fs::read(dir.join("views.json")).map_err(|e| e.to_string())?)
            .map_err(|e| e.to_string())?;
    data["views"] = views;
    let backgrounds = [dir.join("overview.png"), dir.join("branches.png")];
    let html = include_str!("classes.html")
        .replace(
            "const D=DATA;",
            &format!(
                "const D={};",
                serde_json::to_string(&data).map_err(|e| e.to_string())?
            ),
        )
        .replace(
            "const BG=BACKGROUNDS;",
            &format!(
                "const BG={};",
                serde_json::to_string(&backgrounds).map_err(|e| e.to_string())?
            ),
        );
    std::fs::write(dir.join("explorer.html"), html).map_err(|e| e.to_string())?;
    Ok(())
}

fn render(world: &World, routes: &[Route], features: &[Aabb], dir: &Path) -> Result<(), String> {
    use view::{Camera, Scene, WorldStyle};
    let scene = Scene::new(world)?;
    let cameras = [
        (
            "overview",
            Camera::fit(&[[54., 68., 71.], [140., 48., 50.]])
                .from(-65., 35.)
                .ortho()
                .margin(35.),
        ),
        (
            "branches",
            Camera::look_at([107., 59., 65.], [129., 54., 56.]).fov(65.),
        ),
    ];
    let mut views = Vec::new();
    for (name, cam) in cameras {
        let mut f = scene.frame(&cam, 1400, 950);
        let bounds = if name == "branches" {
            ([113., 43., 38.], [138., 76., 78.])
        } else {
            ([50., 35., 35.], [145., 85., 95.])
        };
        f.style(
            WorldStyle::new()
                .inside(bounds.0, bounds.1)
                .desaturate(0.85),
        );
        let projected: Vec<_> = routes
            .iter()
            .map(|r| {
                let p = path(&r.saved, if name == "branches" { 113. } else { 54. }, 130.).unwrap();
                let points: Vec<_> = p
                    .iter()
                    .filter_map(|&p| f.project(p).map(|p| format!("{:.1},{:.1}", p[0], p[1])))
                    .collect();
                serde_json::json!({"name":r.name,"source":r.source,"points":points.join(" ")})
            })
            .collect();
        let outlines: Vec<_> = features
            .iter()
            .map(|b| {
                let vertices: Vec<P> = (0..8)
                    .map(|k| {
                        std::array::from_fn(|axis| {
                            if k & (1 << axis) == 0 {
                                b.min[axis]
                            } else {
                                b.max[axis]
                            }
                        })
                    })
                    .collect();
                let mut lines = Vec::new();
                for k in 0..8 {
                    for axis in 0..3 {
                        let j = k ^ (1 << axis);
                        if k < j
                            && let (Some(a), Some(b)) =
                                (f.project(vertices[k]), f.project(vertices[j]))
                        {
                            lines.push([[a[0], a[1]], [b[0], b[1]]]);
                        }
                    }
                }
                lines
            })
            .collect();
        f.finish().save(dir.join(format!("{name}.png")))?;
        views.push(serde_json::json!({"name":name,"width":1400,"height":950,"routes":projected,"outlines":outlines}));
    }
    write_json(&dir.join("views.json"), &views)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn post_does_not_split_high_paths_by_side() {
        let post = Aabb {
            min: [0., 0., 0.],
            max: [1., 3., 1.],
        };
        let left = relation(&[[-2., 1., -0.4], [3., 1., -0.4]], &post);
        let right = relation(&[[-2., 1., 1.4], [3., 1., 1.4]], &post);
        let high_left = relation(&[[-2., 5., -0.4], [3., 5., -0.4]], &post);
        let high_right = relation(&[[-2., 5., 1.4], [3., 5., 1.4]], &post);
        assert!(left.0 < 0.2 && right.0 < 0.2);
        assert_eq!(left.1, 4);
        assert_eq!(right.1, 5);
        assert!(high_left.0 > 0.5 && high_right.0 > 0.5);
    }
    #[test]
    fn contiguous_post_blocks_form_one_feature() {
        let a = Aabb {
            min: [0., 0., 0.],
            max: [1., 1., 1.],
        };
        let b = Aabb {
            min: [0., 1., 0.],
            max: [1., 2., 1.],
        };
        let c = columns(&[a, b]);
        assert_eq!(c.len(), 1);
        assert_eq!(c[0].max[1], 2.);
    }
}
