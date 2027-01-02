//! Timings for directed offsets, retained normal parallels and their consumers.
//!
//! Each timed loop takes a positive iteration count. Region lanes consume the
//! resulting boundaries. Contact lanes consume report fields, including the
//! completeness flag, so their checksums alone cannot certify an intersection.

#![warn(missing_docs, clippy::missing_docs_in_private_items)]

#[path = "../tests/support/mod.rs"]
mod support;
use std::hint::black_box;
use std::time::Instant;

use hypercurve::{
    BezierAlgebraicParameter2, BezierParallelVerificationOptions, BezierParameter2,
    BezierParameterInterval, BezierParameterPolynomial, BezierParameterRange2, CircularArc2,
    Classification, CubicBezier2, Curve2, CurveParameterRange2, CurvePath2, CurveRegion2,
    CurveRegionLoopRole, CurveResult, FillRule, LineSeg2, OffsetCap, OffsetCornerStyle2, Point2,
    PredicatePolicy, QuadraticBezier2, RationalBezier2, Real, Segment2, Similarity2,
};

/// Lifts a signed fixture integer into an exact scalar.
fn s(value: i32) -> Real {
    value.into()
}

/// Builds a Cartesian fixture point with exact integer coordinates.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(s(x), s(y))
}

/// Forms an exact rational fixture coordinate. A zero denominator panics.
fn q(numerator: i32, denominator: i32) -> Real {
    (s(numerator) / s(denominator)).expect("nonzero benchmark denominator")
}

/// Retains an analytic parallel over its unit source range as a general curve.
fn unit_parallel_curve(parallel: &hypercurve::BezierParallel2) -> CurveResult<Curve2> {
    let Classification::Decided(range) =
        crate::support::under_classified_result(&PredicatePolicy::STRICT, || {
            BezierParameterRange2::try_new(
                BezierParameter2::Exact(Real::zero()),
                BezierParameter2::Exact(Real::one()),
            )
        })
        .expect("benchmark fixture remains exact")
    else {
        panic!("the unit benchmark range must be decided");
    };
    let curve = Curve2::try_analytic_parallel(parallel.clone(), range)
        .expect("the benchmark parallel must be exact");
    Ok(curve)
}

/// Translates the segment from (0, 0) to (3, 4) five units left and counts successful
/// floating-point conversions of the new start abscissa.
fn bench_line_offset(iterations: u32) -> CurveResult<()> {
    let line = LineSeg2::try_new(p(0, 0), p(3, 4))?;
    let started = Instant::now();
    let mut checksum = 0_usize;

    for _ in 0..iterations {
        let offset = line.offset_left(s(5))?;
        checksum += black_box(offset.start().x().to_f64_lossy().is_some() as usize);
    }

    let elapsed = started.elapsed();
    println!(
        "line_offset_left: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / iterations
    );
    Ok(())
}

/// Offsets the supplied segment one unit left under strict predicates. Each decided result
/// contributes the availability of its end ordinate as a float.
fn bench_arc_offset(name: &str, segment: &Segment2, iterations: u32) -> CurveResult<()> {
    let policy = PredicatePolicy::STRICT;
    let started = Instant::now();
    let mut checksum = 0_usize;

    for _ in 0..iterations {
        let Classification::Decided(offset) =
            crate::support::under_classified_result(&policy, || segment.offset_left(s(1)))
                .expect("benchmark fixture remains exact")
        else {
            panic!("{name} became uncertain during benchmark");
        };
        checksum += black_box(offset.end().y().to_f64_lossy().is_some() as usize);
    }

    let elapsed = started.elapsed();
    println!(
        "{name}: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / iterations
    );
    Ok(())
}

/// Strokes an open three-edge path of alternating right-angle turns with unit half-width, round
/// joins and round caps. Counts the returned boundary loops.
fn bench_curve_region_path_stroke(iterations: u32) -> CurveResult<()> {
    let path = CurvePath2::try_new(vec![
        Curve2::try_from(LineSeg2::try_new(p(0, 0), p(4, 0))?).unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(4, 0), p(4, 3))?).unwrap(),
        Curve2::try_from(LineSeg2::try_new(p(4, 3), p(7, 3))?).unwrap(),
    ])
    .expect("benchmark path is exactly connected");
    let policy = PredicatePolicy::STRICT;
    let started = Instant::now();
    let mut total_loops = 0_usize;
    for _ in 0..iterations {
        let stroke = crate::support::under(&policy, || {
            CurveRegion2::stroke_path(&path, s(1), &OffsetCornerStyle2::Round, OffsetCap::Round)
        })
        .expect("exact path stroke completes");
        total_loops += black_box(stroke.value.boundary_loops().len());
    }
    let elapsed = started.elapsed();
    println!(
        "curve_region_path_stroke: {iterations} iterations in {elapsed:?} ({:?}/iter), total loops={total_loops}",
        elapsed / iterations
    );
    Ok(())
}

/// Evaluates a cubic's retained left parallel at 7/13 under strict predicates. The timer
/// includes projecting the resulting abscissa to a float.
fn bench_exact_bezier_parallel_evaluation(iterations: u32) -> CurveResult<()> {
    let source = CubicBezier2::new(p(0, 0), p(1, 2), p(3, -1), p(4, 0));
    let parallel = source.parallel_left(q(1, 10))?;
    let policy = PredicatePolicy::STRICT;
    let parameter = q(7, 13);
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..iterations {
        let Classification::Decided(point) =
            crate::support::under_classified_result(&policy, || parallel.point_at(&parameter))
                .expect("benchmark fixture remains exact")
        else {
            panic!("exact Bezier parallel evaluation became uncertain");
        };
        checksum += black_box(point.x().to_f64_lossy().is_some() as usize);
    }
    let elapsed = started.elapsed();
    println!(
        "bezier_parallel_exact_eval: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / iterations
    );
    Ok(())
}

/// Constructs the cubic's left parallel at distance 1/10 and observes its stored distance
/// without evaluating a point.
fn bench_exact_bezier_parallel_construction(iterations: u32) -> CurveResult<()> {
    let source = CubicBezier2::new(p(0, 0), p(1, 2), p(3, -1), p(4, 0));
    let distance = q(1, 10);
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..iterations {
        let parallel = source.parallel_left(distance.clone())?;
        checksum += black_box(parallel.distance().to_f64_lossy().is_some() as usize);
    }
    let elapsed = started.elapsed();
    println!(
        "bezier_parallel_exact_construct: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / iterations
    );
    Ok(())
}

/// Rotates, scales by two and translates quadratic, cubic and rational cubic parallels. Reports
/// time per transformed carrier and consumes its source degree and distance.
fn bench_exact_bezier_parallel_similarity(iterations: u32) -> CurveResult<()> {
    let transform = Similarity2::try_from_real_affine(s(0), s(-2), s(2), s(0), s(5), s(-7))?;
    let carriers = [
        QuadraticBezier2::new(p(0, 0), p(1, 2), p(3, 1)).parallel_left(q(1, 2))?,
        CubicBezier2::new(p(0, 0), p(1, 2), p(3, -1), p(4, 0)).parallel_left(q(1, 10))?,
        RationalBezier2::try_new(
            vec![p(0, 0), p(1, 2), p(3, -1), p(4, 0)],
            vec![s(2), s(3), s(3), s(2)],
        )?
        .parallel_left(q(2, 5))?,
    ];
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..iterations {
        for carrier in &carriers {
            let transformed = black_box(carrier.transform_similarity(black_box(&transform))?);
            checksum += black_box(
                transformed.source_degree()
                    + usize::from(transformed.distance().to_f64_lossy().is_some()),
            );
        }
    }
    let elapsed = started.elapsed();
    let transformations = iterations * carriers.len() as u32;
    println!(
        "bezier_parallel_exact_similarity: {transformations} transformations in {elapsed:?} ({:?}/transform), checksum={checksum}",
        elapsed / transformations
    );
    Ok(())
}

/// Counts cusp parameters reported on the unit domain of the unit-distance parallel of (t, t²).
/// An undecided singularity analysis fails the run.
fn bench_bezier_parallel_cusp_isolation(iterations: u32) -> CurveResult<()> {
    let source = QuadraticBezier2::new(p(0, 0), Point2::new(q(1, 2), s(0)), p(1, 1));
    let parallel = source.parallel_left(s(1))?;
    let policy = PredicatePolicy::STRICT;
    let started = Instant::now();
    let mut roots = 0_usize;
    for _ in 0..iterations {
        let Classification::Decided(analysis) =
            crate::support::under_classified_result(&policy, || {
                parallel.singularity_analysis(&CurveParameterRange2::unit())
            })
            .expect("benchmark fixture remains exact")
        else {
            panic!("Bezier parallel cusp isolation became uncertain");
        };
        roots += black_box(analysis.parallel_cusps().len());
    }
    let elapsed = started.elapsed();
    println!(
        "bezier_parallel_cusp_isolation: {iterations} iterations in {elapsed:?} ({:?}/iter), roots={roots}",
        elapsed / iterations
    );
    Ok(())
}

/// Requires recognition of the cubic's Pythagorean hodograph and accumulates the degree of its
/// rational offset at distance 1/5.
fn bench_exact_ph_offset_construction(iterations: u32) -> CurveResult<()> {
    let source = CubicBezier2::new(
        p(0, 0),
        Point2::new(q(1, 3), s(0)),
        Point2::new(q(2, 3), q(1, 3)),
        Point2::new(q(2, 3), s(1)),
    );
    let parallel = source.parallel_left(q(1, 5))?;
    let policy = PredicatePolicy::STRICT;
    let started = Instant::now();
    let mut degree = 0_usize;
    for _ in 0..iterations {
        let Classification::Decided(Some(offset)) =
            crate::support::under_classified_result(&policy, || {
                parallel.exact_pythagorean_hodograph_offset()
            })
            .expect("benchmark fixture remains exact")
        else {
            panic!("PH benchmark source was not recognized");
        };
        degree += black_box(offset.rational_degree());
    }
    let elapsed = started.elapsed();
    println!(
        "bezier_parallel_exact_ph: {iterations} iterations in {elapsed:?} ({:?}/iter), degree checksum={degree}",
        elapsed / iterations
    );
    Ok(())
}

/// Intersects a unit-domain parallel with a rational span under strict predicates. An incomplete
/// report adds one to the contact and overlap count.
fn bench_bezier_parallel_intersections(
    name: &str,
    parallel: &hypercurve::BezierParallel2,
    other: &RationalBezier2,
    iterations: u32,
) -> CurveResult<()> {
    let policy = PredicatePolicy::STRICT;
    let parallel_curve = unit_parallel_curve(parallel)?;
    let other_curve = Curve2::try_from(other.clone()).unwrap();
    let started = Instant::now();
    let mut contact_count = 0_usize;
    for _ in 0..iterations {
        let contacts = crate::support::under(black_box(&policy), || {
            parallel_curve.intersect_curve(black_box(&other_curve))
        })
        .expect("the benchmark contact replay must remain exact")
        .value;
        contact_count += black_box(
            contacts.contacts().len()
                + contacts.overlaps().len()
                + usize::from(!contacts.is_complete()),
        );
    }
    let contact_elapsed = started.elapsed();
    println!(
        "{name}_contacts: {iterations} iterations in {contact_elapsed:?} ({:?}/iter), checksum={contact_count}",
        contact_elapsed / iterations
    );
    Ok(())
}

/// Intersect two regular unit spans. Require the expected counts of
/// isolated contacts and common intervals separately. A blocker or
/// point-image parameter family invalidates the measurement.
fn bench_bezier_parallel_pair_intersections(
    name: &str,
    first: &hypercurve::BezierParallel2,
    second: &hypercurve::BezierParallel2,
    iterations: u32,
    expected: (usize, usize),
) -> CurveResult<()> {
    use crate::support::IntoCertified;
    let policy = PredicatePolicy::STRICT;
    let first_curve = unit_parallel_curve(first)?;
    let second_curve = unit_parallel_curve(second)?;
    let started = Instant::now();
    let mut contact_count = 0_usize;
    for _ in 0..iterations {
        let contacts = crate::support::under(black_box(&policy), || {
            first_curve.intersect_curve(black_box(&second_curve))
        })
        .expect("the benchmark contact replay must remain exact")
        .into_certified();
        assert!(contacts.is_complete(), "{name}");
        assert!(contacts.parameter_components().is_empty(), "{name}");
        let counts = (contacts.contacts().len(), contacts.overlaps().len());
        assert_eq!(counts, expected, "{name}");
        contact_count += black_box(counts.0 + counts.1);
    }
    let contact_elapsed = started.elapsed();
    println!(
        "{name}_contacts: {iterations} iterations in {contact_elapsed:?} ({:?}/iter), checksum={contact_count}",
        contact_elapsed / iterations
    );
    Ok(())
}

/// Intersects the unit left parallels of two distinct quadratic sources with differently
/// directed starting tangents.
fn bench_bezier_parallel_pair_general_contact() -> CurveResult<()> {
    let general_first = QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 1)).parallel_left(s(1))?;
    let general_second = QuadraticBezier2::new(p(1, 1), p(1, 2), p(2, 3)).parallel_left(s(1))?;
    bench_bezier_parallel_pair_intersections(
        "bezier_parallel_pair_general_contact",
        &general_first,
        &general_second,
        100,
        (1, 0),
    )
}

/// Exercises distinct supports, a trimmed shared source and unequal distances on shared
/// quadratic and cubic sources.
fn bench_bezier_parallel_pair_intersection_lanes() -> CurveResult<()> {
    bench_bezier_parallel_pair_general_contact()?;

    let shared_source = QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 1));
    let subcurve = shared_source
        .subcurve_between_exact(&q(1, 4), &q(3, 4))
        .expect("benchmark fixture remains exact");
    let shared_first = shared_source.parallel_left(s(1))?;
    let shared_partial = subcurve.parallel_left(s(1))?;
    bench_bezier_parallel_pair_intersections(
        "bezier_parallel_pair_partial_overlap",
        &shared_first,
        &shared_partial,
        100,
        (0, 1),
    )?;
    let shared_unequal = shared_source.parallel_left(s(2))?;
    bench_bezier_parallel_pair_intersections(
        "bezier_parallel_pair_false_source_component",
        &shared_first,
        &shared_unequal,
        25,
        (0, 0),
    )?;

    let residual_source = CubicBezier2::new(p(0, 0), p(1, 2), p(2, -2), p(3, 0));
    let residual_first = residual_source.parallel_left(s(1))?;
    let residual_second = residual_source.parallel_left(s(2))?;
    bench_residual_parallel_paths(&residual_first, &residual_second, 3);
    Ok(())
}

/// Build the complete unit path for one of the two cubic offsets.
/// Each has two interior cusps. Keep those exact parameters as shared
/// endpoints so every open span has a regular parallel tangent.
fn cubic_parallel_path(parallel: &hypercurve::BezierParallel2) -> CurvePath2 {
    let analysis = parallel
        .singularity_analysis(&CurveParameterRange2::unit())
        .expect("regular cubic source");
    assert!(analysis.source_is_regular());
    let [a, b] = analysis.parallel_cusps() else {
        panic!("expected two interior cubic cusps")
    };
    let cuts = [
        BezierParameter2::Exact(Real::zero()),
        a.clone(),
        b.clone(),
        BezierParameter2::Exact(Real::one()),
    ];
    let pieces = cuts
        .windows(2)
        .map(|w| {
            let range = BezierParameterRange2::try_new(w[0].clone(), w[1].clone())
                .expect("ordered cubic cuts");
            Curve2::try_analytic_parallel(parallel.clone(), range).expect("regular cubic span")
        })
        .collect();
    CurvePath2::try_new(pieces).expect("cusp cuts join exactly")
}

/// Time complete path intersection after splitting both cubics outside
/// the timer. Removing the shared source must leave exactly one isolated
/// visit with two algebraic parameters and no overlapping interval.
fn bench_residual_parallel_paths(
    first: &hypercurve::BezierParallel2,
    second: &hypercurve::BezierParallel2,
    iterations: u32,
) {
    use crate::support::IntoCertified;
    let first = cubic_parallel_path(first);
    let second = cubic_parallel_path(second);
    let started = Instant::now();
    let mut count = 0;
    for _ in 0..iterations {
        let hits = crate::support::under(black_box(&PredicatePolicy::STRICT), || {
            first.intersect_path(black_box(&second))
        })
        .expect("exact cubic path intersection")
        .into_certified();
        assert!(hits.is_complete());
        assert!(hits.overlaps().is_empty() && hits.parameter_components().is_empty());
        let [hit] = hits.contacts() else {
            panic!("one residual cubic contact")
        };
        // The crossing lies at 0.34 < t < 0.35 and 0.85 < u < 0.87.
        // These are respectively before the first cusp of the unit
        // offset and between the two cusps of the double offset.
        assert_eq!((hit.first_curve_index(), hit.second_curve_index()), (0, 1));
        for location in [hit.contact().first(), hit.contact().second()] {
            assert!(
                location
                    .parameter()
                    .expect("retained contact")
                    .scalar()
                    .is_none()
            );
        }
        count += black_box(hits.contacts().len());
    }
    let elapsed = started.elapsed();
    println!(
        "bezier_parallel_pair_residual_algebraic_contact_contacts: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={count}",
        elapsed / iterations
    );
}

/// Builds the degree-six rational target used to test overlap with the unit left parallel of a
/// parabolic span.
fn rationalized_parabola_parallel_target() -> CurveResult<RationalBezier2> {
    RationalBezier2::try_new(
        vec![
            Point2::new(s(0), s(1)),
            Point2::new(q(-1, 18), s(1)),
            Point2::new(q(-15, 134), q(133, 134)),
            Point2::new(q(-43, 264), q(43, 44)),
            Point2::new(q(-117, 580), q(1111, 1160)),
            Point2::new(q(-25, 112), q(211, 224)),
            Point2::new(q(-9, 40), q(301, 320)),
        ],
        vec![
            s(1),
            q(3, 4),
            q(67, 120),
            q(33, 80),
            q(29, 96),
            q(7, 32),
            q(5, 32),
        ],
    )
}

/// Encodes a parabolic span with five equal-weight controls. Its nonlinear parameterization
/// exercises the implicit component of the overlap calculation.
fn nonlinearly_reparameterized_parabola() -> CurveResult<RationalBezier2> {
    RationalBezier2::try_new(
        vec![
            p(0, 0),
            Point2::new(q(3, 64), s(0)),
            Point2::new(q(1, 8), q(3, 512)),
            Point2::new(q(15, 64), q(9, 256)),
            Point2::new(q(3, 8), q(9, 64)),
        ],
        vec![s(1); 5],
    )
}

/// Builds two retraced parabolic spans with symmetric quartic control polygons for the
/// turning-graph intersection workload.
fn two_turning_graph_parabolas() -> CurveResult<(RationalBezier2, RationalBezier2)> {
    let source = RationalBezier2::try_new(
        vec![
            Point2::new(q(9, 128), q(81, 16_384)),
            Point2::new(q(1, 16), q(63, 16_384)),
            Point2::new(q(23, 384), q(179, 49_152)),
            Point2::new(q(1, 16), q(63, 16_384)),
            Point2::new(q(9, 128), q(81, 16_384)),
        ],
        vec![s(1); 5],
    )?;
    let target = RationalBezier2::try_new(
        vec![
            p(0, 0),
            Point2::new(q(1, 4), s(0)),
            Point2::new(q(1, 3), q(1, 6)),
            Point2::new(q(1, 4), s(0)),
            p(0, 0),
        ],
        vec![s(1); 5],
    )?;
    Ok((source, target))
}

/// Builds two quartic parameterizations of parabolic arcs whose contact relation exercises a
/// closed oval in parameter space.
fn closed_implicit_oval_parabolas() -> CurveResult<(RationalBezier2, RationalBezier2)> {
    let source = RationalBezier2::try_new(
        vec![
            Point2::new(q(1, 4), q(1, 16)),
            Point2::new(s(0), q(-1, 16)),
            Point2::new(q(-1, 12), q(1, 16)),
            Point2::new(s(0), q(-1, 16)),
            Point2::new(q(1, 4), q(1, 16)),
        ],
        vec![s(1); 5],
    )?;
    let target = RationalBezier2::try_new(
        vec![
            Point2::new(q(-3, 16), q(9, 256)),
            Point2::new(q(1, 16), q(-15, 256)),
            Point2::new(q(7, 48), q(59, 768)),
            Point2::new(q(1, 16), q(-15, 256)),
            Point2::new(q(-3, 16), q(9, 256)),
        ],
        vec![s(1); 5],
    )?;
    Ok((source, target))
}

/// Pairs degree-six and degree-four parabolic parameterizations for the cusp in the parameter
/// correspondence.
fn implicit_cusp_parabolas() -> CurveResult<(RationalBezier2, RationalBezier2)> {
    let source = RationalBezier2::try_new(
        vec![
            Point2::new(q(-1, 8), q(1, 64)),
            Point2::new(s(0), q(-1, 64)),
            Point2::new(q(1, 40), q(1, 64)),
            Point2::new(s(0), q(-1, 64)),
            Point2::new(q(-1, 40), q(1, 64)),
            Point2::new(s(0), q(-1, 64)),
            Point2::new(q(1, 8), q(1, 64)),
        ],
        vec![s(1); 7],
    )?;
    let target = RationalBezier2::try_new(
        vec![
            Point2::new(q(1, 4), q(1, 16)),
            Point2::new(s(0), q(-1, 16)),
            Point2::new(q(-1, 12), q(1, 16)),
            Point2::new(s(0), q(-1, 16)),
            Point2::new(q(1, 4), q(1, 16)),
        ],
        vec![s(1); 5],
    )?;
    Ok((source, target))
}

/// Intersects a horizontal parallel with a constant span at its endpoint. The checksum also
/// observes whether the report is complete and whether it is disjoint.
fn bench_bezier_parallel_boundary_parameter_fiber(iterations: u32) -> CurveResult<()> {
    let parallel = QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 0)).parallel_left(s(1))?;
    let constant = RationalBezier2::try_new(vec![p(0, 1); 5], vec![s(1); 5])?;
    let policy = PredicatePolicy::STRICT;

    let parallel_curve = unit_parallel_curve(&parallel)?;
    let constant_curve = Curve2::try_from(constant.clone()).unwrap();
    let started = Instant::now();
    let mut contact_count = 0_usize;
    for _ in 0..iterations {
        let contacts = crate::support::under(black_box(&policy), || {
            parallel_curve.intersect_curve(black_box(&constant_curve))
        })
        .expect("the boundary parameter-fiber replay must remain exact")
        .value;
        contact_count += black_box(
            contacts.contacts().len()
                + contacts.overlaps().len()
                + usize::from(!contacts.is_complete())
                + usize::from(!contacts.is_disjoint()),
        );
    }
    let contact_elapsed = started.elapsed();
    println!(
        "bezier_parallel_boundary_parameter_fiber_contacts: {iterations} iterations in {contact_elapsed:?} ({:?}/iter), checksum={contact_count}",
        contact_elapsed / iterations
    );
    Ok(())
}

/// Runs strict intersections covering isolated contacts, shared components and degenerate
/// parameter fibers. The final lane rebuilds the PH parallel and counts complete single-overlap
/// reports.
fn bench_bezier_parallel_intersection_lanes() -> CurveResult<()> {
    let exact_parallel = QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 0)).parallel_left(s(1))?;
    let exact_target = RationalBezier2::try_new(vec![p(1, 0), p(1, 2)], vec![s(1), s(1)])?;
    bench_bezier_parallel_intersections(
        "bezier_parallel_exact_intersection",
        &exact_parallel,
        &exact_target,
        1_000,
    )?;

    let algebraic_source = QuadraticBezier2::new(p(0, 0), Point2::new(q(1, 2), s(0)), p(1, 1));
    let lifted_target = RationalBezier2::try_new(vec![p(0, 1), p(2, 0)], vec![s(1), s(1)])?;
    bench_bezier_parallel_intersections(
        "bezier_parallel_algebraic_lift",
        &algebraic_source.parallel_left(s(0))?,
        &lifted_target,
        100,
    )?;

    let selected_branch_target =
        RationalBezier2::try_new(vec![p(-1, 1), p(1, 1)], vec![s(1), s(1)])?;
    bench_bezier_parallel_intersections(
        "bezier_parallel_algebraic_selected_branch",
        &algebraic_source.parallel_left(s(1))?,
        &selected_branch_target,
        100,
    )?;

    let higher_nullity_parallel =
        QuadraticBezier2::new(p(0, 0), Point2::new(q(1, 2), s(0)), p(2, 0)).parallel_left(s(1))?;
    let higher_nullity_target =
        RationalBezier2::try_new(vec![p(1, 0), p(1, 0), p(1, 2)], vec![s(1), s(1), s(1)])?;
    bench_bezier_parallel_intersections(
        "bezier_parallel_higher_nullity_fiber",
        &higher_nullity_parallel,
        &higher_nullity_target,
        100,
    )?;

    let factored_parabola = RationalBezier2::try_new(
        vec![
            p(0, 0),
            Point2::new(q(2, 7), s(0)),
            Point2::new(q(5, 8), q(1, 4)),
            p(1, 1),
        ],
        vec![s(2), q(7, 3), q(8, 3), s(3)],
    )?;
    let ordinary_vertical = RationalBezier2::try_new(vec![p(0, 0), p(0, 2)], vec![s(1), s(1)])?;
    bench_bezier_parallel_intersections(
        "bezier_parallel_rootless_source_axis_factor",
        &factored_parabola.parallel_left(s(1))?,
        &ordinary_vertical,
        10,
    )?;

    let ordinary_parabola = QuadraticBezier2::new(p(0, 0), Point2::new(q(1, 2), s(0)), p(1, 1));
    let factored_vertical = RationalBezier2::try_new(
        vec![p(0, 0), Point2::new(s(0), q(4, 5)), p(0, 2)],
        vec![s(2), q(5, 2), s(3)],
    )?;
    bench_bezier_parallel_intersections(
        "bezier_parallel_rootless_target_axis_factor",
        &ordinary_parabola.parallel_left(s(1))?,
        &factored_vertical,
        10,
    )?;

    let line_overlap_parallel =
        QuadraticBezier2::new(p(0, 0), p(1, 0), p(2, 0)).parallel_left(s(1))?;
    let line_overlap_target = RationalBezier2::try_new(vec![p(0, 1), p(2, 1)], vec![s(1), s(1)])?;
    bench_bezier_parallel_intersections(
        "bezier_parallel_line_overlap",
        &line_overlap_parallel,
        &line_overlap_target,
        1_000,
    )?;

    let ph_overlap_source = CubicBezier2::new(
        p(0, 0),
        Point2::new(q(1, 3), s(0)),
        Point2::new(q(2, 3), q(1, 3)),
        Point2::new(q(2, 3), s(1)),
    );
    let ph_overlap_parallel = ph_overlap_source.parallel_left(s(1))?;
    let Classification::Decided(Some(ph_overlap)) =
        crate::support::under_classified_result(&PredicatePolicy::STRICT, || {
            ph_overlap_parallel.exact_pythagorean_hodograph_offset()
        })
        .expect("benchmark fixture remains exact")
    else {
        panic!("PH overlap benchmark source was not recognized");
    };
    let Classification::Decided(ph_overlap_target) =
        crate::support::under_classified_result(&PredicatePolicy::STRICT, || {
            RationalBezier2::from_homogeneous_controls(
                ph_overlap.curve().homogeneous_controls().to_vec(),
            )
        })
        .expect("benchmark fixture remains exact")
    else {
        panic!("the PH overlap controls must retain finite endpoints");
    };
    bench_bezier_parallel_intersections(
        "bezier_parallel_ph_overlap",
        &ph_overlap_parallel,
        &ph_overlap_target,
        10,
    )?;

    let rational_component_parallel = QuadraticBezier2::new(
        p(0, 0),
        Point2::new(q(3, 16), s(0)),
        Point2::new(q(3, 8), q(9, 64)),
    )
    .parallel_left(s(1))?;
    bench_bezier_parallel_intersections(
        "bezier_parallel_nonlinear_rational_component",
        &rational_component_parallel,
        &rationalized_parabola_parallel_target()?,
        5,
    )?;

    let implicit_component_parallel =
        nonlinearly_reparameterized_parabola()?.parallel_left(s(1))?;
    let implicit_component_target = rationalized_parabola_parallel_target()?;
    bench_bezier_parallel_intersections(
        "bezier_parallel_implicit_quadratic_component",
        &implicit_component_parallel,
        &implicit_component_target,
        100,
    )?;

    let (turning_source, turning_target) = two_turning_graph_parabolas()?;
    bench_bezier_parallel_intersections(
        "bezier_parallel_two_turning_implicit_graphs",
        &turning_source.parallel_left(s(0))?,
        &turning_target,
        5,
    )?;

    let (oval_source, oval_target) = closed_implicit_oval_parabolas()?;
    bench_bezier_parallel_intersections(
        "bezier_parallel_closed_implicit_oval",
        &oval_source.parallel_left(s(0))?,
        &oval_target,
        5,
    )?;

    let (cusp_source, cusp_target) = implicit_cusp_parabolas()?;
    bench_bezier_parallel_intersections(
        "bezier_parallel_implicit_cusp",
        &cusp_source.parallel_left(s(0))?,
        &cusp_target,
        5,
    )?;

    bench_bezier_parallel_boundary_parameter_fiber(100)?;

    let cold_iterations = 10_u32;
    let started = Instant::now();
    let mut cold_checksum = 0_usize;
    for _ in 0..cold_iterations {
        let cold_parallel = ph_overlap_source.clone().parallel_left(s(1))?;
        let cold_curve = unit_parallel_curve(&cold_parallel)?;
        let contacts = crate::support::under(&PredicatePolicy::STRICT, || {
            cold_curve.intersect_curve(black_box(
                &Curve2::try_from(ph_overlap_target.clone()).unwrap(),
            ))
        })
        .expect("the cold PH overlap replay must remain exact")
        .value;
        cold_checksum += black_box(
            (contacts.is_complete()
                && contacts.contacts().is_empty()
                && contacts.overlaps().len() == 1) as usize,
        );
    }
    let elapsed = started.elapsed();
    println!(
        "bezier_parallel_ph_overlap_cold: {cold_iterations} iterations in {elapsed:?} ({:?}/iter), checksum={cold_checksum}",
        elapsed / cold_iterations
    );
    Ok(())
}

/// Constructs a certified approximation to a cubic parallel at distance 1/10 using tolerance
/// 1/20 and depth limit 14. Reports output spans and verification leaves.
fn bench_certified_bezier_parallel_construction(iterations: u32) -> CurveResult<()> {
    let source = CubicBezier2::new(p(0, 0), p(1, 2), p(2, -1), p(4, 0));
    let policy = PredicatePolicy::STRICT;
    let options = crate::support::under_value(&policy, || {
        BezierParallelVerificationOptions::try_new(q(1, 20), 14)
    })
    .expect("benchmark fixture remains exact");
    let started = Instant::now();
    let mut spans = 0_usize;
    let mut leaves = 0_usize;
    for _ in 0..iterations {
        let Classification::Decided(path) =
            crate::support::under_classified_result(&policy, || {
                source.approximate_parallel_blend2d_certified(q(1, 10), &options)
            })
            .expect("benchmark fixture remains exact")
        else {
            panic!("certified Bezier parallel construction became uncertain");
        };
        spans += black_box(path.spans().len());
        leaves += black_box(path.verification_leaf_count());
    }
    let elapsed = started.elapsed();
    println!(
        "bezier_parallel_certified_blend2d_levien: {iterations} iterations in {elapsed:?} ({:?}/iter), spans={spans}, verifier leaves={leaves}",
        elapsed / iterations
    );
    Ok(())
}

/// Closes four quadratic spans into an even-odd material loop for direct and composed round
/// offsets.
fn curve_region_bezier_offset_fixture() -> Result<CurveRegion2, Box<dyn std::error::Error>> {
    let source_path = CurvePath2::try_new(vec![
        Curve2::try_from(QuadraticBezier2::new(p(1, 0), p(1, 1), p(0, 1))).unwrap(),
        Curve2::try_from(QuadraticBezier2::new(p(0, 1), p(-1, 1), p(-1, 0))).unwrap(),
        Curve2::try_from(QuadraticBezier2::new(p(-1, 0), p(-1, -1), p(0, -1))).unwrap(),
        Curve2::try_from(QuadraticBezier2::new(p(0, -1), p(1, -1), p(1, 0))).unwrap(),
    ])?;
    Ok(crate::support::under(&PredicatePolicy::STRICT, || {
        CurveRegion2::try_from_boundary_paths_with_loop_semantics(
            &[source_path],
            &[CurveRegionLoopRole::Material],
            &[FillRule::EvenOdd],
        )
    })?
    .into_value())
}

/// Offsets the four-span material loop by 1/10 with round joins under strict predicates and
/// consumes the resulting loop count.
fn bench_curve_region_bezier_exact_offset(
    iterations: u32,
) -> Result<(), Box<dyn std::error::Error>> {
    let source = curve_region_bezier_offset_fixture()?;
    let policy = PredicatePolicy::STRICT;

    let started = Instant::now();
    let mut loops = 0_usize;
    for _ in 0..iterations {
        let result = crate::support::under(&policy, || {
            source.offset(q(1, 10), &OffsetCornerStyle2::Round)
        })?
        .into_value();
        loops += black_box(result.boundary_loops().len());
    }
    let elapsed = started.elapsed();
    println!(
        "curve_region_bezier_parallel_exact: {iterations} iterations in {elapsed:?} ({:?}/iter), loops={loops}",
        elapsed / iterations
    );
    Ok(())
}

/// Checks region equality between successive offsets by 1/10 and 1/5 and a direct offset by
/// 3/10. Times the final composed step and the direct operation separately.
fn bench_curve_region_repeated_bezier_offset_lanes(
    iterations: u32,
) -> Result<(), Box<dyn std::error::Error>> {
    let policy = PredicatePolicy::STRICT;
    let fixture = curve_region_bezier_offset_fixture()?;
    let composed_source = crate::support::under(&policy, || {
        fixture.offset(q(1, 10), &OffsetCornerStyle2::Round)
    })?
    .into_value();
    let direct_source = curve_region_bezier_offset_fixture()?;

    let composed_check = crate::support::under(&policy, || {
        composed_source.offset(q(1, 5), &OffsetCornerStyle2::Round)
    })?
    .into_value();
    let direct_check = crate::support::under(&policy, || {
        direct_source.offset(q(3, 10), &OffsetCornerStyle2::Round)
    })?
    .into_value();
    assert_eq!(composed_check, direct_check);

    let started = Instant::now();
    let mut composed_loops = 0_usize;
    for _ in 0..iterations {
        let result = crate::support::under(&policy, || {
            composed_source.offset(q(1, 5), &OffsetCornerStyle2::Round)
        })?
        .into_value();
        composed_loops += black_box(result.boundary_loops().len());
    }
    let composed_elapsed = started.elapsed();
    println!(
        "curve_region_bezier_parallel_repeated: {iterations} iterations in {composed_elapsed:?} ({:?}/iter), loops={composed_loops}",
        composed_elapsed / iterations
    );

    let started = Instant::now();
    let mut direct_loops = 0_usize;
    for _ in 0..iterations {
        let result = crate::support::under(&policy, || {
            direct_source.offset(q(3, 10), &OffsetCornerStyle2::Round)
        })?
        .into_value();
        direct_loops += black_box(result.boundary_loops().len());
    }
    let direct_elapsed = started.elapsed();
    println!(
        "curve_region_bezier_parallel_direct_equivalent: {iterations} iterations in {direct_elapsed:?} ({:?}/iter), loops={direct_loops}",
        direct_elapsed / iterations
    );
    Ok(())
}

/// Closes a zero-distance quadratic parallel with a straight return span. The partitioned
/// fixture splits at the positive root of 2t² − 1. Rotating the loop places this split at its
/// seam.
fn curve_region_algebraic_partition_fixture(
    partitioned: bool,
    cyclic_seam: bool,
) -> Result<CurveRegion2, Box<dyn std::error::Error>> {
    assert!(!cyclic_seam || partitioned);
    let policy = PredicatePolicy::STRICT;
    let parallel = QuadraticBezier2::new(p(0, 0), p(1, 2), p(2, 0)).parallel_left(Real::zero())?;
    let zero = BezierParameter2::Exact(Real::zero());
    let one = BezierParameter2::Exact(Real::one());
    let mut curves = if partitioned {
        let Classification::Decided(polynomial) =
            crate::support::under_classified_result(&policy, || {
                BezierParameterPolynomial::try_new_power_basis(vec![s(-1), Real::zero(), s(2)])
            })?
        else {
            panic!("the benchmark parameter polynomial must be decided");
        };
        let Classification::Decided(interval) =
            crate::support::under_classified_result(&policy, || {
                BezierParameterInterval::try_new(q(2, 3), q(3, 4))
            })?
        else {
            panic!("the benchmark isolating interval must be decided");
        };
        let Classification::Decided(parameter) =
            crate::support::under_classified_result(&policy, || {
                BezierAlgebraicParameter2::try_isolate(polynomial, interval)
            })?
        else {
            panic!("the benchmark algebraic parameter must be decided");
        };
        let algebraic = BezierParameter2::Algebraic(parameter);
        [(zero.clone(), algebraic.clone()), (algebraic, one.clone())]
            .into_iter()
            .map(|(start, end)| {
                let Classification::Decided(range) =
                    crate::support::under_classified_result(&policy, || {
                        BezierParameterRange2::try_new(start, end)
                    })
                    .expect("benchmark fixture remains exact")
                else {
                    panic!("the benchmark partition range must be decided");
                };
                let fragment = crate::support::under(&policy, || {
                    Curve2::try_analytic_parallel(parallel.clone(), range)
                })
                .expect("the benchmark partition parallel must be admitted")
                .into_value();
                Ok(fragment)
            })
            .collect::<CurveResult<Vec<_>>>()?
    } else {
        let Classification::Decided(range) =
            crate::support::under_classified_result(&policy, || {
                BezierParameterRange2::try_new(zero, one)
            })?
        else {
            panic!("the benchmark full parameter range must be decided");
        };
        let fragment =
            crate::support::under(&policy, || Curve2::try_analytic_parallel(parallel, range))?
                .into_value();
        vec![fragment]
    };
    curves.push(
        QuadraticBezier2::new(p(2, 0), p(1, 0), p(0, 0))
            .try_into()
            .unwrap(),
    );
    if cyclic_seam {
        curves.rotate_left(1);
    }
    Ok(crate::support::under(&policy, || {
        CurveRegion2::try_from_boundary_paths_with_loop_semantics(
            &[CurvePath2::try_new(curves)?],
            &[CurveRegionLoopRole::Material],
            &[FillRule::NonZero],
        )
    })?
    .into_value())
}

/// Checks the round offset of the partitioned boundary against its unsplit control before timing
/// either one. The optional selector filters timed runs only.
fn bench_curve_region_algebraic_partition_offset_lanes(
    iterations: u32,
    partitioned_only: Option<bool>,
    cyclic_seam: bool,
) -> Result<(), Box<dyn std::error::Error>> {
    let policy = PredicatePolicy::STRICT;
    let partitioned = curve_region_algebraic_partition_fixture(true, cyclic_seam)?;
    let unsplit = curve_region_algebraic_partition_fixture(false, false)?;
    let partitioned_check = crate::support::under(&policy, || {
        partitioned.offset(q(1, 10), &OffsetCornerStyle2::Round)
    })?
    .into_value();
    let unsplit_check = crate::support::under(&policy, || {
        unsplit.offset(q(1, 10), &OffsetCornerStyle2::Round)
    })?
    .into_value();
    assert_eq!(partitioned_check, unsplit_check);

    let partitioned_name = if cyclic_seam {
        "curve_region_cyclic_algebraic_partition_offset"
    } else {
        "curve_region_algebraic_partition_offset"
    };
    for (is_partitioned, name, source) in [
        (true, partitioned_name, &partitioned),
        (false, "curve_region_unsplit_equivalent_offset", &unsplit),
    ] {
        if partitioned_only.is_some_and(|selected| selected != is_partitioned) {
            continue;
        }
        let started = Instant::now();
        let mut loops = 0_usize;
        for _ in 0..iterations {
            let result = crate::support::under(&policy, || {
                source.offset(q(1, 10), &OffsetCornerStyle2::Round)
            })?
            .into_value();
            loops += black_box(result.boundary_loops().len());
        }
        let elapsed = started.elapsed();
        println!(
            "{name}: {iterations} iterations in {elapsed:?} ({:?}/iter), loops={loops}",
            elapsed / iterations
        );
    }
    Ok(())
}

/// Dispatches the named offset group selected by `HYPERCURVE_OFFSET_BENCH_GROUP`. With no
/// selection, runs the primitive, stroke, parallel and direct region-offset workloads.
fn main() -> Result<(), Box<dyn std::error::Error>> {
    if let Ok(group) = std::env::var("HYPERCURVE_OFFSET_BENCH_GROUP") {
        match group.as_str() {
            "bezier-construct" => bench_exact_bezier_parallel_construction(100_000)?,
            "bezier-eval" => bench_exact_bezier_parallel_evaluation(10_000)?,
            "bezier-ph" => bench_exact_ph_offset_construction(1_000)?,
            "bezier-transform" => bench_exact_bezier_parallel_similarity(10_000)?,
            "bezier-carrier" => {
                bench_exact_bezier_parallel_construction(100_000)?;
                bench_exact_bezier_parallel_evaluation(10_000)?;
                bench_exact_ph_offset_construction(1_000)?;
            }
            "bezier-intersection" => bench_bezier_parallel_intersection_lanes()?,
            "bezier-pair-general" => bench_bezier_parallel_pair_general_contact()?,
            "bezier-pair-intersection" => bench_bezier_parallel_pair_intersection_lanes()?,
            "path-stroke" => bench_curve_region_path_stroke(100)?,
            "curve-region-exact" => bench_curve_region_bezier_exact_offset(10)?,
            "curve-region-repeated" => bench_curve_region_repeated_bezier_offset_lanes(100)?,
            "curve-region-algebraic-partition" => {
                bench_curve_region_algebraic_partition_offset_lanes(20, None, false)?
            }
            "curve-region-algebraic-partition-only" => {
                bench_curve_region_algebraic_partition_offset_lanes(20, Some(true), false)?
            }
            "curve-region-algebraic-partition-control" => {
                bench_curve_region_algebraic_partition_offset_lanes(20, Some(false), false)?
            }
            "curve-region-cyclic-algebraic-partition" => {
                bench_curve_region_algebraic_partition_offset_lanes(20, None, true)?
            }
            "curve-region-cyclic-algebraic-partition-only" => {
                bench_curve_region_algebraic_partition_offset_lanes(20, Some(true), true)?
            }
            "curve-region-cyclic-algebraic-partition-control" => {
                bench_curve_region_algebraic_partition_offset_lanes(20, Some(false), true)?
            }
            _ => panic!("unknown HYPERCURVE_OFFSET_BENCH_GROUP={group:?}"),
        }
        return Ok(());
    }

    bench_line_offset(100_000)?;

    let clockwise_arc = Segment2::Arc(CircularArc2::from_bulge(p(0, 0), p(2, 0), s(-1))?);
    bench_arc_offset("clockwise_arc_offset_left", &clockwise_arc, 100_000)?;

    let counter_clockwise_right_offset =
        Segment2::Arc(CircularArc2::from_bulge(p(0, 0), p(2, 0), s(1))?);
    let policy = PredicatePolicy::STRICT;
    let started = Instant::now();
    let iterations = 100_000;
    let mut checksum = 0_usize;
    for _ in 0..iterations {
        let Classification::Decided(offset) =
            crate::support::under_classified_result(&policy, || {
                counter_clockwise_right_offset.offset_left(s(-1))
            })?
        else {
            panic!("counter_clockwise_arc_right_offset became uncertain during benchmark");
        };
        checksum += black_box(offset.start().x().to_f64_lossy().is_some() as usize);
    }
    let elapsed = started.elapsed();
    println!(
        "counter_clockwise_arc_right_offset: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / iterations
    );

    bench_curve_region_path_stroke(100)?;
    bench_exact_bezier_parallel_construction(100_000)?;
    bench_exact_bezier_parallel_evaluation(10_000)?;
    bench_bezier_parallel_cusp_isolation(100)?;
    bench_exact_ph_offset_construction(1_000)?;
    bench_certified_bezier_parallel_construction(100)?;
    bench_curve_region_bezier_exact_offset(10)?;

    Ok(())
}
