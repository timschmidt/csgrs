//! Native circular-arc timing fixtures for chart conversion, angular queries,
//! path intersection and region containment. Cold promotion includes fixture
//! construction. Cached rows reuse immutable geometry. Counts and checksums
//! keep results observable. Pass `--test` for one iteration of each individual
//! query. The chain fixtures have separate size and repetition settings.
#[path = "../tests/support/mod.rs"]
mod support;
use std::hint::black_box;
use std::time::Instant;

use hypercurve::{
    CircularArc2, Classification, Contour2, Curve2, CurveGeometry2, CurvePath2, CurveRegion2,
    LineSeg2, Point2, PredicatePolicy, Real, Segment2,
};

/// Embed a small fixture integer exactly.
fn r(value: i32) -> Real {
    value.into()
}

/// Construct a Cartesian point from exact integers.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Build an exact ratio for nonzero fixture denominators.
fn q(numerator: i32, denominator: i32) -> Real {
    (r(numerator) / r(denominator)).expect("benchmark denominator is nonzero")
}

/// Read the chain length, defaulting to 256 and clamping to the representable endpoint range.
fn large_arc_count() -> usize {
    std::env::var("HYPERCURVE_BENCH_ARC_COUNT")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(256)
        .clamp(1, i32::MAX as usize / 2)
}

/// Read the repeat count, defaulting to ten and running at least once.
fn large_arc_iterations() -> u32 {
    std::env::var("HYPERCURVE_BENCH_ARC_ITERATIONS")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(10)
        .max(1)
}

/// Use the midpoint of an even-width horizontal diameter as the circle center.
fn semicircle(start_x: i32, end_x: i32, y: i32, clockwise: bool) -> Curve2 {
    Curve2::try_from(
        CircularArc2::try_from_center(
            p(start_x, y),
            p(end_x, y),
            p(start_x.midpoint(end_x), y),
            clockwise,
        )
        .expect("benchmark semicircle is valid"),
    )
    .unwrap()
}

/// Build a connected path with alternating half turns and successive width-two diameters.
fn large_arc_chain(arc_count: usize, y: i32) -> CurvePath2 {
    CurvePath2::try_new(
        (0..arc_count)
            .map(|index| {
                let start_x = i32::try_from(index * 2).unwrap();
                semicircle(start_x, start_x + 2, y, index.is_multiple_of(2))
            })
            .collect(),
    )
    .expect("benchmark arc chain is connected")
}

/// Close two opposite chains around a row of touching disks and apply even-odd fill.
fn large_arc_region(arc_count: usize) -> CurveRegion2 {
    let mut curves = (0..arc_count)
        .map(|index| {
            let start_x = i32::try_from(index * 2).unwrap();
            semicircle(start_x, start_x + 2, 0, true)
        })
        .collect::<Vec<_>>();
    curves.extend((0..arc_count).rev().map(|index| {
        let start_x = i32::try_from(index * 2).unwrap();
        semicircle(start_x + 2, start_x, 0, true)
    }));
    let path = CurvePath2::try_new(curves).expect("benchmark arc boundary is connected");
    CurveRegion2::try_from_boundary_paths(&[path], hypercurve::FillRule::EvenOdd)
        .expect("benchmark arc region is closed")
}

/// Time fresh and reused chart promotion, separated chain intersections and repeated disk containment.
fn bench_large_arcs() {
    // Exercise the final diameter admitted by large_arc_count before timing.
    // Its midpoint fits even though the sum of its endpoints overflows i32.
    semicircle(i32::MAX - 3, i32::MAX - 1, 0, true);
    let arc_count = large_arc_count();
    let iterations = large_arc_iterations();
    let policy = PredicatePolicy::STRICT;
    let first = large_arc_chain(arc_count, 0);
    let second = large_arc_chain(arc_count, 10_000);

    let started = Instant::now();
    let mut cold_checksum = 0_usize;
    for _ in 0..iterations {
        let path = large_arc_chain(arc_count, 0);
        cold_checksum ^= black_box(
            crate::support::under(&policy, || path.native_bezier_fragments())
                .unwrap()
                .into_value()
                .len(),
        );
    }
    let elapsed = started.elapsed();
    println!(
        "arc_large_cold_native_promotion_{arc_count}_arcs: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={cold_checksum}",
        elapsed / iterations
    );

    crate::support::under(&policy, || first.native_bezier_fragments()).unwrap();
    let started = Instant::now();
    let mut cached_checksum = 0_usize;
    for _ in 0..iterations {
        cached_checksum ^= black_box(
            crate::support::under(&policy, || first.native_bezier_fragments())
                .unwrap()
                .into_value()
                .len(),
        );
    }
    let elapsed = started.elapsed();
    println!(
        "arc_large_cached_native_promotion_{arc_count}_arcs: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={cached_checksum}",
        elapsed / iterations
    );

    let started = Instant::now();
    let mut intersection_checksum = 0_usize;
    for _ in 0..iterations {
        let evidence = crate::support::under(&policy, || first.intersect_path(&second))
            .unwrap()
            .into_value();
        intersection_checksum ^= black_box(
            evidence.candidate_curve_pair_count()
                + evidence.contacts().len()
                + evidence.overlaps().len(),
        );
    }
    let elapsed = started.elapsed();
    println!(
        "arc_large_sparse_path_intersection_{arc_count}_arcs: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={intersection_checksum}",
        elapsed / iterations
    );

    let region = large_arc_region(arc_count);
    let query = hypercurve::CurvePoint2::from(Point2::new(r(1), q(1, 2)));
    let warm_location = crate::support::under(&policy, || region.classify_point(&query)).unwrap();
    assert_eq!(warm_location.value, hypercurve::RegionPointLocation::Inside);
    let started = Instant::now();
    let mut containment_checksum = 0_usize;
    for _ in 0..iterations {
        containment_checksum ^= black_box(usize::from(
            crate::support::under(&policy, || region.classify_point(&query))
                .unwrap()
                .into_value()
                == hypercurve::RegionPointLocation::Inside,
        ));
    }
    let elapsed = started.elapsed();
    println!(
        "arc_large_region_containment_{arc_count}_arcs: {iterations} iterations in {elapsed:?} ({:?}/iter), warm={warm_location:?}, checksum={containment_checksum}",
        elapsed / iterations
    );
}

/// Run the query and chain fixtures. Setting `HYPERCURVE_BENCH_ARC_ONLY` selects just the chains.
fn main() {
    if std::env::var_os("HYPERCURVE_BENCH_ARC_ONLY").is_some() {
        bench_large_arcs();
        return;
    }

    let arc = CircularArc2::try_from_center(p(5, 0), p(0, 5), p(0, 0), true)
        .expect("benchmark arc is valid");
    let (iterations, cached_query_iterations, decomposition_point_iterations) =
        if std::env::args_os().any(|arg| arg == "--test") {
            (1, 1, 1)
        } else {
            (20_000_u32, 2_000_000_u32, 100_000_u32)
        };

    let started = Instant::now();
    let mut raw_checksum = 0_usize;
    for _ in 0..cached_query_iterations {
        raw_checksum = raw_checksum.wrapping_add(black_box(
            black_box(&arc)
                .rational_bezier_decomposition()
                .expect("arc decomposition remains exact")
                .spans()
                .len(),
        ));
    }
    let elapsed = started.elapsed();
    println!(
        "arc_cached_rational_decomposition: {cached_query_iterations} iterations in {elapsed:?} ({:?}/iter), checksum={raw_checksum}",
        elapsed / cached_query_iterations
    );

    let started = Instant::now();
    let mut sweep_checksum = 0_usize;
    for _ in 0..cached_query_iterations {
        black_box(
            black_box(&arc)
                .directed_sweep_angle()
                .expect("major sweep magnitude"),
        );
        sweep_checksum = sweep_checksum.wrapping_add(1);
    }
    let elapsed = started.elapsed();
    println!(
        "arc_cached_directed_sweep: {cached_query_iterations} iterations in {elapsed:?} ({:?}/iter), checksum={sweep_checksum}",
        elapsed / cached_query_iterations
    );

    let decomposition = arc
        .rational_bezier_decomposition()
        .expect("arc decomposition remains exact");
    let decomposition_parameter = q(1, 3);
    let started = Instant::now();
    let mut decomposition_point_count = 0_u32;
    for _ in 0..decomposition_point_iterations {
        black_box(
            black_box(decomposition)
                .point_at(black_box(&decomposition_parameter))
                .expect("arc decomposition evaluation remains exact"),
        );
        decomposition_point_count += 1;
    }
    let elapsed = started.elapsed();
    println!(
        "arc_decomposition_point_evaluation: {decomposition_point_iterations} iterations in {elapsed:?} ({:?}/iter), count={decomposition_point_count}",
        elapsed / decomposition_point_iterations
    );

    let started = Instant::now();
    let mut facts_checksum = 0_usize;
    for _ in 0..iterations {
        let facts = black_box(&arc).structural_facts();
        facts_checksum ^= facts.scalar_exact.exact_rational_count;
        facts_checksum ^= facts.scalar_exact.exact_power_of_two_count.rotate_left(7);
    }
    let elapsed = started.elapsed();
    println!(
        "arc_structural_facts_replay: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={facts_checksum}",
        elapsed / iterations
    );

    let major_start = p(4, 0);
    let major_end = p(0, 4);
    let major = Contour2::try_new(vec![
        Segment2::Arc(
            CircularArc2::try_from_center(major_start.clone(), major_end.clone(), p(0, 0), true)
                .expect("major benchmark arc is valid"),
        ),
        Segment2::Line(
            LineSeg2::try_new(major_end, major_start).expect("major benchmark chord is valid"),
        ),
    ])
    .expect("major benchmark contour is valid");
    let policy = PredicatePolicy::STRICT;
    let major_query = p(-1, 0);
    assert_eq!(
        crate::support::under(&policy, || major.classify_point(&major_query))
            .unwrap()
            .into_value(),
        hypercurve::ContourPointLocation::Inside,
    );
    let started = Instant::now();
    for _ in 0..iterations {
        black_box(
            crate::support::under(&policy, || major.classify_point(black_box(&major_query)))
                .expect("major arc containment must decide"),
        );
    }
    let elapsed = started.elapsed();
    println!(
        "major_arc_cached_containment: {iterations} iterations in {elapsed:?} ({:?}/iter)",
        elapsed / iterations
    );

    let retained = Curve2::try_from(CurveGeometry2::CircularArc(arc)).unwrap();
    crate::support::under(&policy, || retained.native_bezier_fragments())
        .expect("initial arc promotion remains exact");
    let started = Instant::now();
    let mut retained_checksum = 0_usize;
    for _ in 0..cached_query_iterations {
        retained_checksum = retained_checksum.wrapping_add(black_box(
            crate::support::under(&policy, || black_box(&retained).native_bezier_fragments())
                .expect("retained arc promotion remains exact")
                .into_value()
                .len(),
        ));
    }
    let elapsed = started.elapsed();
    println!(
        "arc_cached_native_promotion: {cached_query_iterations} iterations in {elapsed:?} ({:?}/iter), checksum={retained_checksum}",
        elapsed / cached_query_iterations
    );

    let parameter = (r(1) / r(3)).expect("three is nonzero");
    let started = Instant::now();
    let mut evaluation_count = 0_u32;
    for _ in 0..iterations {
        let point = retained
            .point_at(&parameter.clone().into())
            .expect("retained arc evaluation remains exact");
        black_box(point);
        evaluation_count += 1;
    }
    let elapsed = started.elapsed();
    println!(
        "arc_cached_top_level_evaluation: {iterations} iterations in {elapsed:?} ({:?}/iter), count={evaluation_count}",
        elapsed / iterations
    );

    let inverse_arc = CircularArc2::try_from_center(
        Point2::new(r(3), q(13, 3)),
        p(5, 3),
        Point2::new(r(3), q(13, 6)),
        false,
    )
    .expect("inverse-witness benchmark arc is valid");
    let retained_clone = inverse_arc.clone();
    let witness = p(3, 0);
    let Classification::Decided(parameter) =
        crate::support::under_classified_result(&policy, || inverse_arc.sweep_fraction(&witness))
            .expect("inverse-witness parameterization remains exact")
    else {
        panic!("inverse-witness benchmark parameter must be decided");
    };
    let started = Instant::now();
    let mut witness_count = 0_u32;
    for _ in 0..iterations {
        let Classification::Decided(point) =
            crate::support::under_classified_result(&policy, || {
                retained_clone.point_at_sweep_fraction(black_box(&parameter))
            })
            .expect("retained inverse witness remains exact")
        else {
            panic!("retained inverse witness replay must remain decided");
        };
        black_box(point);
        witness_count += 1;
    }
    let elapsed = started.elapsed();
    println!(
        "arc_retained_inverse_witness_replay: {iterations} iterations in {elapsed:?} ({:?}/iter), count={witness_count}",
        elapsed / iterations
    );

    bench_large_arcs();
}
