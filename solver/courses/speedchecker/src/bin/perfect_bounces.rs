//! Counterfactual: replace recorded ebounces with perfect bounces; no optimization.
use etas::{
    course::Course,
    tape::Tape,
    trajectory::{from_tape, seed_perfect_bounces},
    verify::{Plan, verify},
};
use serde::Serialize;
use std::path::Path;
#[derive(Serialize)]
struct Row {
    tape: String,
    original_finish: bool,
    original_valid: bool,
    finish: Option<usize>,
    timer: Option<usize>,
    seconds: Option<f64>,
    valid: bool,
    failures: Vec<String>,
    stopped: Option<String>,
}
fn main() -> Result<(), String> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let (c, w) = Course::load(dir)?;
    for collection in ["seeds", "seeds_full"] {
        let mut paths: Vec<_> = std::fs::read_dir(dir.join(format!("runs/{collection}")))
            .map_err(|e| e.to_string())?
            .filter_map(|e| e.ok().map(|e| e.path()))
            .filter(|p| p.extension().is_some_and(|e| e == "tas"))
            .collect();
        paths.sort();
        let mut results = Vec::new();
        for path in paths {
            let mut tape = Tape::read(&path)?;
            // Reset's stale glide flag is not a bounce. Clear it before the first input;
            // otherwise dropping its tick-1 packet would create a different initial glide.
            if tape
                .get("start_flags")
                .is_some_and(|v| u8::from_str_radix(v, 16).unwrap_or(0) & 0x80 != 0)
            {
                let flags = u8::from_str_radix(tape.get("start_flags").unwrap(), 16).unwrap();
                if tape
                    .arrivals
                    .iter()
                    .any(|a| a.tick == 1 && a.event == etas::server::ServerEvent::GlideOff)
                {
                    tape.set("start_flags", format!("{:x}", flags & !0x80));
                }
            }
            let name = path.file_name().unwrap().to_string_lossy().into_owned();
            let (orig, _) = from_tape(&tape, &w, Some(&c), &name);
            let baseline = verify(&c, &w, Plan::Trajectory(&orig));
            let (t, err) = seed_perfect_bounces(&tape, &w, Some(&c), &name);
            let r = verify(&c, &w, Plan::Trajectory(&t));
            results.push(Row {
                tape: name,
                original_finish: baseline.finish_tick().is_some(),
                original_valid: baseline.ok(),
                finish: r.finish_tick(),
                timer: r.timer_tick(),
                seconds: r.timer_seconds(),
                valid: r.ok(),
                failures: r.failures,
                stopped: err.map(|e| format!("{e:?}")),
            });
        }
        let n = results.len();
        let hits = results.iter().filter(|r| r.finish.is_some()).count();
        let valid = results.iter().filter(|r| r.valid).count();
        println!(
            "{collection}: {hits}/{n} hit finish; {valid}/{n} pass course verification; baseline {}/{} hit finish, {}/{} valid",
            results.iter().filter(|r| r.original_finish).count(),
            n,
            results.iter().filter(|r| r.original_valid).count(),
            n
        );
        for r in results.iter().filter(|r| r.finish.is_some()) {
            println!("  {}: {:?} seconds valid={}", r.tape, r.seconds, r.valid);
        }
        std::fs::write(
            dir.join(format!("runs/perfect_bounces_{collection}.json")),
            serde_json::to_string_pretty(&results).unwrap(),
        )
        .map_err(|e| e.to_string())?;
    }
    Ok(())
}
