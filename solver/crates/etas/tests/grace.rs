//! Canyon's finish grace under both eras: slides that touch the floor 1 and 2 ticks before
//! the finish (`courses/canyon/src/bin/probe.rs`, `probe_1_0` and `probe_2_0`). On EMC,
//! 2026-12-01, every 1-tick slide finished and every 2-tick one was killed; before the fix
//! a 2-tick slide survived 4 in 5 (docs/emc-course-rules.md).

use std::path::Path;

use etas::course::{Course, Era};
use etas::plan::Plan;
use etas::verify::{self, Report};

fn run(era: Era, ticks: usize) -> Report {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let (mut c, w) = Course::load(&dir.join("../../courses/canyon")).unwrap();
    c.era = era;
    let plan =
        Plan::read(&dir.join(format!("tests/data/canyon_slides/slide_{ticks}.tas"))).unwrap();
    verify::verify(&c, &w, verify::Plan::Reactive(&plan))
}

#[test]
fn one_tick_slide_finishes_in_both_eras() {
    for era in [Era::Current, Era::Old] {
        let r = run(era, 1);
        assert!(r.ok(), "{era:?}: {:?}", r.failures);
        assert!(r.kills.is_empty());
        assert!(
            r.graced.iter().any(|g| g.ticks == 1 && g.plans_may),
            "{era:?}"
        );
    }
}

#[test]
fn two_tick_slide_dies_now() {
    let r = run(Era::Current, 2);
    assert!(!r.ok());
    assert!(!r.kills.is_empty(), "{:?}", r.failures);
    assert!(r.graced.is_empty());
}

/// The old 5-tick check could spare it, so it's graced, but canyon's `plans: always` doesn't
/// let a plan rely on 2 ticks.
#[test]
fn two_tick_slide_was_spared_by_chance() {
    let r = run(Era::Old, 2);
    assert!(r.kills.is_empty(), "{:?}", r.kills);
    let g = r.graced.iter().find(|g| g.ticks == 2).expect("graced");
    assert!(!g.sure && !g.plans_may);
    assert!(!r.ok());
}
