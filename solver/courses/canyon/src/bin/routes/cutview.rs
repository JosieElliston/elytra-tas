//! Local map views of the entire verified route bank at every construction cut.
use super::*;
use view::{Camera, Scene, WorldStyle};
type P = [f64; 3];
const PLANES: [f64; 13] = [
    -240., -150., -40., 54., 85., 113., 160., 203., 235., 260., 330., 416., 464.,
];
fn lerp(a: P, b: P, t: f64) -> P {
    std::array::from_fn(|i| a[i] + t * (b[i] - a[i]))
}
fn legs(s: &Saved) -> Vec<P> {
    let mut out = vec![[s.x[0][0], s.x[0][1], s.x[0][2]]];
    for (k, &u) in s.u.iter().enumerate() {
        let (_, ps) = ddp::step(&Generic::default(), &s.x[k], u);
        for p in ps.iter().skip(1) {
            if out.last() != Some(p) {
                out.push(*p);
            }
        }
    }
    out
}
fn clip(path: &[P], lo: f64, hi: f64) -> Vec<P> {
    let mut out = Vec::new();
    for p in path.windows(2) {
        let (a, b) = (p[0], p[1]);
        let d = b[0] - a[0];
        let range = if d.abs() < 1e-10 {
            if a[0] < lo || a[0] > hi {
                continue;
            }
            (0., 1.)
        } else {
            let u = (lo - a[0]) / d;
            let v = (hi - a[0]) / d;
            (u.min(v).max(0.), u.max(v).min(1.))
        };
        if range.0 > range.1 {
            continue;
        }
        for t in [range.0, range.1] {
            let p = lerp(a, b, t);
            if out.last() != Some(&p) {
                out.push(p);
            }
        }
    }
    out
}
fn project(v: &view::View, p: P) -> Option<[f64; 2]> {
    v.project(p)
        .map(|q| [(q[0] * 10.).round() / 10., (q[1] * 10.).round() / 10.])
}
pub(super) fn run(course: &Course, world: &World, runs: &Path) -> Result<(), String> {
    let bank: serde_json::Value = serde_json::from_slice(
        &std::fs::read(runs.join("fullmap-bank.json")).map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())?;
    let rows = bank["flights"].as_array().ok_or("no bank")?;
    let saved: Vec<_> = rows
        .iter()
        .map(|r| read_saved(&runs.join(r["generic_plan"].as_str().unwrap())))
        .collect::<Result<_, _>>()?;
    let paths: Vec<_> = saved.iter().map(legs).collect();
    let scene = Scene::new(world)?;
    let dir = runs.join("cut-pool");
    std::fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
    let finish = course.region("finish")?;
    let mut views = Vec::new();
    let mut geometry = Vec::new();
    for cut in 0..15 {
        let crossings: Vec<Option<P>> = paths
            .iter()
            .map(|p| {
                if cut == 0 {
                    p.first().copied()
                } else if cut == 14 {
                    p.windows(2).find_map(|p| {
                        finish
                            .crossing(p[0], p[1], true)
                            .map(|t| lerp(p[0], p[1], t))
                    })
                } else {
                    let at = PLANES[cut - 1];
                    p.windows(2).find_map(|p| {
                        (p[0][0] <= at && p[1][0] > at)
                            .then(|| lerp(p[0], p[1], (at - p[0][0]) / (p[1][0] - p[0][0])))
                    })
                }
            })
            .collect();
        let ps: Vec<_> = crossings.iter().flatten().copied().collect();
        if ps.is_empty() {
            return Err(format!("cut {cut} has no crossings"));
        }
        let mut xs: Vec<_> = ps.iter().map(|p| p[0]).collect();
        xs.sort_by(f64::total_cmp);
        let at = xs[xs.len() / 2];
        let ylo = ps.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min) - 4.;
        let yhi = ps.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max) + 4.;
        let zlo = ps.iter().map(|p| p[2]).fold(f64::INFINITY, f64::min) - 4.;
        let zhi = ps.iter().map(|p| p[2]).fold(f64::NEG_INFINITY, f64::max) + 4.;
        let bounds = [[at - 12., ylo, zlo], [at + 12., yhi, zhi]];
        let cams = [
            Camera::fit(&bounds).from(-65., 25.).ortho().margin(30.),
            Camera::side(&[[at, ylo, zlo], [at, yhi, zhi]], -90.).margin(30.),
        ];
        let clipped: Vec<_> = paths.iter().map(|p| clip(p, at - 12., at + 12.)).collect();
        let mut panels = Vec::new();
        let mut projected = Vec::new();
        for (mode, cam) in cams.iter().enumerate() {
            let mut f = scene.frame(cam, 900, 540);
            let style = WorldStyle::new().desaturate(0.65).inside(
                [at - 16., ylo - 6., zlo - 6.],
                [at + 16., yhi + 6., zhi + 6.],
            );
            f.style(if mode == 1 {
                style.collision().slice(
                    0,
                    if cut == 0 { at - 6. } else { at - 0.5 },
                    if cut == 0 { at + 6. } else { at + 0.5 },
                )
            } else {
                style
            });
            let v = f.view().clone();
            let outlines: Vec<_> = [[
                [at, ylo, zlo],
                [at, yhi, zlo],
                [at, yhi, zhi],
                [at, ylo, zhi],
                [at, ylo, zlo],
            ]]
            .iter()
            .map(|ps| {
                ps.iter()
                    .filter_map(|&p| project(&v, p))
                    .collect::<Vec<_>>()
            })
            .collect();
            let tracks:Vec<_>=clipped.iter().zip(&crossings).map(|(p,c)|serde_json::json!({"line":p.iter().filter_map(|&p|project(&v,p)).collect::<Vec<_>>(),"crossing":c.and_then(|p|project(&v,p))})).collect();
            let file = format!("cut_{cut:02}_{mode}.png");
            f.finish().save(dir.join(&file))?;
            panels.push(serde_json::json!({"image":dir.join(file).to_string_lossy(),"width":900,"height":540}));
            projected.push(serde_json::json!({"tracks":tracks,"outline":outlines}));
        }
        let label = if cut == 0 {
            "Startbox samples".into()
        } else if cut == 14 {
            "Finish gates (x=492–495)".into()
        } else {
            format!("x={at:.0}")
        };
        views.push(serde_json::json!({"label":label,"at":at,"crossings":ps.len(),"panels":panels}));
        geometry.push(projected);
        println!("cut pool {label}: {}/{} crossings", ps.len(), rows.len());
    }
    let routes:Vec<_>=rows.iter().zip(&saved).map(|(r,s)|serde_json::json!({"name":r["name"],"cohort":r["entry"]["cohort"],"ticks":r["timed_ticks"],"file":r["generic_plan"],"entry":s.x[0]})).collect();
    write_json(
        &dir.join("data.json"),
        &serde_json::json!({"cuts":views,"geometry":geometry,"routes":routes}),
    )?;
    Ok(())
}
