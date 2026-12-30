//! Complete repeated coordinate/derivative queries, including prepared graphs.
use hypercurve::{
    Aabb2, HomogeneousControl2, Point2, RationalBezier2,
    interval_ranges::{RationalBezierRangeEnclosure, prepare_rational_bezier_ranges},
};
use hyperinterval::{DyadicBudget, DyadicInterval};
use hyperreal::Real;
use hypersolve::expression_program::ExpressionBudget;
use std::{hint::black_box, time::Instant};
/// Construct (2t,t²), (t,1)/(1+t), or the degree-eight polynomial (t,t⁸) on the unit interval.
fn source(case: usize) -> RationalBezier2 {
    match case {
        0 => RationalBezier2::try_new(
            vec![
                Point2::from_values(0, 0),
                Point2::from_values(1, 0),
                Point2::from_values(2, 1),
            ],
            vec![Real::one(); 3],
        )
        .unwrap(),
        1 => RationalBezier2::from_homogeneous_controls(vec![
            HomogeneousControl2::new(Real::from(0), Real::from(1), Real::from(1)),
            HomogeneousControl2::new(Real::from(1), Real::from(1), Real::from(2)),
        ])
        .unwrap(),
        _ => {
            let n = 8;
            RationalBezier2::try_new(
                (0..=n)
                    .map(|i| {
                        Point2::new(
                            (Real::from(i) / Real::from(n)).unwrap(),
                            Real::from(i32::from(i == n)),
                        )
                    })
                    .collect(),
                vec![Real::one(); n as usize + 1],
            )
            .unwrap()
        }
    }
}
/// Retain all sixteen coordinate and derivative reports after checking their local boxes against a distant square.
/// Share one preparation or rebuild it for each cell using the same cumulative budgets.
fn complete(
    source: &RationalBezier2,
    shared: bool,
    graph: &mut ExpressionBudget,
    arithmetic: &mut DyadicBudget,
) -> Vec<RationalBezierRangeEnclosure> {
    let prepared = shared.then(|| prepare_rational_bezier_ranges(source, graph).unwrap());
    let mut reports = Vec::new();
    for i in 0..16 {
        let parameters = DyadicInterval::new(i.into(), (i + 1).into(), -4).unwrap();
        let report = match prepared.as_ref() {
            Some(p) => p.enclose(&parameters, -32, graph, arithmetic).unwrap(),
            None => prepare_rational_bezier_ranges(source, graph)
                .unwrap()
                .enclose(&parameters, -32, graph, arithmetic)
                .unwrap(),
        };
        assert_eq!(report.parameters(), &parameters);
        let projected = report.native_bounds(graph, arithmetic).unwrap();
        let query = Aabb2::new_unchecked(Point2::from_values(3, 3), Point2::from_values(4, 4));
        assert!(
            !projected
                .bounds()
                .expect("nonempty cell")
                .overlaps(&query)
                .unwrap()
        );
        reports.push(report);
    }
    reports
}
/// Compare independent and shared preparation on three sources. Discard two warmup pairs,
/// alternate which mode runs first and time report creation, comparison and destruction.
/// Both environment overrides must parse as positive u32 counts. Reject zero
/// before warmup so no empty workload can produce a timing row.
fn main() {
    let iterations: u32 = std::env::var("CURVE_RANGE_ITERATIONS")
        .map(|s| s.parse().unwrap())
        .unwrap_or(32);
    let samples: u32 = std::env::var("CURVE_RANGE_SAMPLES")
        .map(|s| s.parse().unwrap())
        .unwrap_or(30);
    assert!(iterations > 0, "CURVE_RANGE_ITERATIONS must be positive");
    assert!(samples > 0, "CURVE_RANGE_SAMPLES must be positive");
    for (case, name) in ["polynomial", "rational", "degree8"]
        .into_iter()
        .enumerate()
    {
        let source = source(case);
        let expected = complete(
            &source,
            false,
            &mut ExpressionBudget::new(1_000_000, 100_000_000),
            &mut DyadicBudget::new(16384, 1_000_000_000_000),
        );
        let check = complete(
            &source,
            true,
            &mut ExpressionBudget::new(1_000_000, 100_000_000),
            &mut DyadicBudget::new(16384, 1_000_000_000_000),
        );
        assert_eq!(expected.len(), 16);
        assert_eq!(check.len(), expected.len());
        for (a, b) in expected.iter().zip(check.iter()) {
            assert_eq!(
                a.evidence().program().program().definition(),
                b.evidence().program().program().definition()
            );
            assert_eq!(a.evidence().arguments(), b.evidence().arguments());
            assert_eq!(a.evidence().values(), b.evidence().values());
        }
        for sample in perf_atlas::sample_indices(2, samples) {
            for shared in if sample % 2 == 0 {
                [false, true]
            } else {
                [true, false]
            } {
                let start = Instant::now();
                for _ in 0..iterations {
                    let reports = complete(
                        black_box(&source),
                        shared,
                        &mut ExpressionBudget::new(1_000_000, 100_000_000),
                        &mut DyadicBudget::new(16384, 1_000_000_000_000),
                    );
                    assert_eq!(reports.len(), expected.len());
                    for (r, e) in reports.iter().zip(&expected) {
                        assert_eq!(r.evidence().values(), e.evidence().values());
                    }
                    drop(black_box(reports));
                }
                if sample >= 0 {
                    println!(
                        "{name}/{} sample={sample} iterations={iterations} total_ns={}",
                        if shared { "shared" } else { "independent" },
                        start.elapsed().as_nanos()
                    );
                }
            }
        }
    }
}
