//! `beam libtest LIB TEST [key value]...`: how well finished flights predict other flights' ticks to go. The
//! library is `runs/beam/library/LIB.json`'s flights; each state of `TEST`'s flights (every 4th tick) is predicted
//! by each estimator, and the errors are binned by the state's distance to the nearest library state (blocks, with
//! velocity weighted by `w` blocks per block a tick, 10).
//!
//! Estimators, from the nearest library state `j` (on flight `f`, `tau` ticks to go):
//! - `near`: `tau`.
//! - `shift`: `tau` less the offset along `f`'s velocity, in ticks.
//! - `energy`: `shift` and the energy correction of `full`'s score, against the height `f` reaches `horizon` ticks on.
//! - `knn`: a linear fit of ticks to go on the state over the `k` nearest library states (ridge `ridge`), read at
//!   the state: derivatives from the data.

use std::path::Path;

use rayon::prelude::*;

use etas::solve::ddp::X;

use super::arg;
use super::full::{LibFlight, Library};

fn load(dir: &Path, name: &str) -> Result<Library, String> {
    serde_json::from_str(
        &std::fs::read_to_string(dir.join(format!("runs/beam/library/{name}.json")))
            .map_err(|e| e.to_string())?,
    )
    .map_err(|e| e.to_string())
}

/// A library state: flight, tick.
#[derive(Clone, Copy)]
struct At {
    f: usize,
    t: usize,
}

fn metric(a: &X, b: &X, w: f64) -> f64 {
    let p: f64 = (0..3).map(|i| (a[i] - b[i]).powi(2)).sum();
    let v: f64 = (3..6).map(|i| (a[i] - b[i]).powi(2)).sum();
    (p + w * w * v).sqrt()
}

fn speed(x: &X) -> f64 {
    (x[3] * x[3] + x[4] * x[4] + x[5] * x[5]).sqrt()
}

/// Solve `a z = b` for small `n`, by Gaussian elimination with partial pivoting.
fn solve(mut a: Vec<Vec<f64>>, mut b: Vec<f64>) -> Option<Vec<f64>> {
    let n = b.len();
    for c in 0..n {
        let p = (c..n).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs()))?;
        if a[p][c].abs() < 1e-12 {
            return None;
        }
        a.swap(c, p);
        b.swap(c, p);
        for r in c + 1..n {
            let m = a[r][c] / a[c][c];
            for k in c..n {
                a[r][k] -= m * a[c][k];
            }
            b[r] -= m * b[c];
        }
    }
    let mut z = vec![0.0; n];
    for r in (0..n).rev() {
        z[r] = (b[r] - (r + 1..n).map(|k| a[r][k] * z[k]).sum::<f64>()) / a[r][r];
    }
    Some(z)
}

pub fn libtest(dir: &Path, args: &[String]) -> Result<(), String> {
    let lib = load(dir, args.first().ok_or("libtest LIB TEST")?)?;
    let test = load(dir, args.get(1).ok_or("libtest LIB TEST")?)?;
    let get = |k: &str, d: f64| arg(args, k, d);
    let (w, k, ridge, horizon) = (
        get("w", 10.0),
        get("k", 30.0) as usize,
        get("ridge", 1e-3),
        get("horizon", 115.0),
    );
    let gg = sim::generic::GRAVITY;
    let fl: &[LibFlight] = &lib.flights;
    let pts: Vec<At> = fl
        .iter()
        .enumerate()
        .flat_map(|(f, x)| (0..x.x.len() - 1).map(move |t| At { f, t }))
        .collect();
    let tau = |a: At| fl[a.f].value - a.t as f64;
    let st = |a: At| &fl[a.f].x[a.t];
    // the test states: every 4th tick of every test flight, with its ticks to go
    // the same set: each flight from the others only (leave one out)
    let same = args[0] == args[1];
    let queries: Vec<(X, f64, usize)> = test
        .flights
        .iter()
        .enumerate()
        .flat_map(|(q, f)| {
            (0..f.x.len() - 1)
                .step_by(4)
                .map(move |t| (f.x[t], f.value - t as f64, q))
        })
        .collect();
    println!(
        "library {} flights, {} states; {} test states",
        fl.len(),
        pts.len(),
        queries.len()
    );
    const NAMES: [&str; 4] = ["near", "shift", "energy", "knn"];
    let rows: Vec<(f64, [f64; 4])> = queries
        .par_iter()
        .map(|(x, truth, q)| {
            let mut d: Vec<(f64, At)> = pts
                .iter()
                .filter(|a| !same || a.f != *q)
                .map(|&a| (metric(x, st(a), w), a))
                .collect();
            let kk = k.min(d.len());
            d.select_nth_unstable_by(kk - 1, |a, b| a.0.total_cmp(&b.0));
            d.truncate(kk);
            d.sort_by(|a, b| a.0.total_cmp(&b.0));
            let (r, j) = (d[0].0, d[0].1);
            let xj = st(j);
            let near = tau(j);
            let vj = [xj[3], xj[4], xj[5]];
            let v2 = vj.iter().map(|v| v * v).sum::<f64>().max(1e-9);
            let along = (0..3).map(|i| (x[i] - xj[i]) * vj[i]).sum::<f64>() / v2;
            let shift = near - along;
            // the height the library flight reaches `horizon` ticks on, or at its end
            let f = &fl[j.f];
            let yref = f.x[(j.t + horizon as usize).min(f.x.len() - 1)][1];
            let se = |x: &X| (speed(x).powi(2) + 2.0 * gg * (x[1] - yref)).max(1e-4).sqrt();
            let energy = shift + shift.min(horizon) * (se(xj) / se(x) - 1.0);
            // ridge linear fit over the k nearest: tau = c + g . (s - x)
            let n = 7;
            let mut a = vec![vec![0.0; n]; n];
            let mut b = vec![0.0; n];
            for &(_, at) in &d {
                let s = st(at);
                let mut z = vec![1.0];
                z.extend((0..6).map(|i| s[i] - x[i]));
                for p in 0..n {
                    for q in 0..n {
                        a[p][q] += z[p] * z[q];
                    }
                    b[p] += z[p] * tau(at);
                }
            }
            for p in 1..n {
                a[p][p] += ridge * kk as f64;
            }
            let knn = solve(a, b).map_or(near, |z| z[0]);
            (r, [near, shift, energy, knn].map(|e| e - truth))
        })
        .collect();
    let bins = [0.0, 0.1, 0.3, 1.0, 3.0, 10.0, f64::INFINITY];
    println!("distance       n    rms error (ticks) / median |error|: {NAMES:?}");
    for b in bins.windows(2) {
        let sel: Vec<&[f64; 4]> = rows
            .iter()
            .filter(|(r, _)| *r >= b[0] && *r < b[1])
            .map(|(_, e)| e)
            .collect();
        if sel.is_empty() {
            continue;
        }
        let stats: Vec<String> = (0..4)
            .map(|m| {
                let rms = (sel.iter().map(|e| e[m] * e[m]).sum::<f64>() / sel.len() as f64).sqrt();
                let mut a: Vec<f64> = sel.iter().map(|e| e[m].abs()).collect();
                a.sort_by(f64::total_cmp);
                format!("{rms:6.2}/{:5.2}", a[a.len() / 2])
            })
            .collect();
        println!("{:4}-{:<5} {:6}  {}", b[0], b[1], sel.len(), stats.join("  "));
    }
    Ok(())
}
