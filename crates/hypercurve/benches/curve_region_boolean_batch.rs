//! Time four regularized Boolean operations on the same two regions, either
//! independently or through the shared arrangement. Fixture construction,
//! optional per-operation reporting and one warm-up of each path precede timing.
//! The reported checksum consumes boundary fragment counts. Geometric equality
//! and the certainty of each result require separate checks.

/// Run the principal modeling operations under the benchmark's selected policy.
#[path = "../tests/support/mod.rs"]
mod support;
use std::hint::black_box;
use std::time::Instant;

use hypercurve::{
    BezierParameter2, BezierParameterRange2, BooleanOp, BulgeVertex2, CircularArc2, Classification,
    Contour2, CubicBezier2, Curve2, CurvePath2, CurveRegion2, CurveRegionLoopRole, FillRule,
    LineSeg2, Point2, PredicatePolicy, QuadraticBezier2, RationalBezier2, Real,
};

/// Lift integer fixture coordinates to an exact planar point.
fn point(x: i32, y: i32) -> Point2 {
    Point2::from_values(x, y)
}

/// Extract a classified fixture value. An undecided predicate aborts setup.
fn decided<T>(classification: Classification<T>) -> T {
    match classification {
        Classification::Decided(value) => value,
        Classification::Uncertain(reason) => {
            panic!("benchmark construction is uncertain: {reason:?}")
        }
    }
}

/// Build a counterclockwise, straight-sided contour from strictly ordered bounds.
fn rectangle(min_x: i32, min_y: i32, max_x: i32, max_y: i32) -> Contour2 {
    Contour2::from_bulge_vertices(&[
        BulgeVertex2::new(point(min_x, min_y), Real::zero()),
        BulgeVertex2::new(point(max_x, min_y), Real::zero()),
        BulgeVertex2::new(point(max_x, max_y), Real::zero()),
        BulgeVertex2::new(point(min_x, max_y), Real::zero()),
    ])
    .unwrap()
}

/// Join two positive semicircular bulges to form a circle of radius two on the x-axis.
fn circle(center_x: i32) -> Contour2 {
    Contour2::from_bulge_vertices(&[
        BulgeVertex2::new(point(center_x - 2, 0), Real::one()),
        BulgeVertex2::new(point(center_x + 2, 0), Real::one()),
    ])
    .unwrap()
}

/// Join horizontal sides of length six with radius-two semicircles at their ends.
fn capsule(center_x: i32) -> Contour2 {
    Contour2::from_bulge_vertices(&[
        BulgeVertex2::new(point(center_x - 3, -2), Real::zero()),
        BulgeVertex2::new(point(center_x + 3, -2), Real::one()),
        BulgeVertex2::new(point(center_x + 3, 2), Real::zero()),
        BulgeVertex2::new(point(center_x - 3, 2), Real::one()),
    ])
    .unwrap()
}

/// Construct a radius-two disk with four rational circular spans elevated to cubic degree.
/// Admit their closed path with the even-odd fill rule under the supplied policy.
fn elevated_circle(center_x: i32, policy: &PredicatePolicy) -> CurveRegion2 {
    let left = point(center_x - 2, 0);
    let right = point(center_x + 2, 0);
    let arcs = [
        CircularArc2::from_bulge(left.clone(), right.clone(), Real::one()).unwrap(),
        CircularArc2::from_bulge(right, left, Real::one()).unwrap(),
    ];
    let mut curves = Vec::with_capacity(4);
    for arc in &arcs {
        for span in crate::support::under(policy, || arc.rational_bezier_decomposition())
            .unwrap()
            .into_value()
            .spans()
        {
            curves.push(
                Curve2::try_from(
                    RationalBezier2::try_from(span.curve())
                        .unwrap()
                        .elevated_to_degree(3)
                        .unwrap(),
                )
                .unwrap(),
            );
        }
    }
    crate::support::under(policy, || {
        CurveRegion2::try_from_boundary_paths(
            &[
                crate::support::under(policy, || CurvePath2::try_new(curves))
                    .unwrap()
                    .into_value(),
            ],
            hypercurve::FillRule::EvenOdd,
        )
    })
    .unwrap()
    .into_value()
}

/// Close the four directed line segments of an axis-aligned clipping rectangle.
fn rectangle_path(min_x: i32, min_y: i32, max_x: i32, max_y: i32) -> CurvePath2 {
    let points = [
        point(min_x, min_y),
        point(max_x, min_y),
        point(max_x, max_y),
        point(min_x, max_y),
    ];
    CurvePath2::try_new(
        (0..points.len())
            .map(|index| {
                Curve2::try_from(
                    LineSeg2::try_new(
                        points[index].clone(),
                        points[(index + 1) % points.len()].clone(),
                    )
                    .unwrap(),
                )
                .unwrap()
            })
            .collect(),
    )
    .unwrap()
}

/// Construct the signed left parallel of a quadratic and select its unit interval in the
/// requested traversal direction. The middle point is a Bézier control.
fn analytic_parallel_curve(
    start: Point2,
    midpoint: Point2,
    end: Point2,
    distance: i32,
    reversed: bool,
    policy: &PredicatePolicy,
) -> Curve2 {
    let (start_parameter, end_parameter) = if reversed { (1, 0) } else { (0, 1) };
    let range = decided(
        crate::support::under_classified_result(policy, || {
            BezierParameterRange2::try_new(
                BezierParameter2::Exact(Real::from(start_parameter)),
                BezierParameter2::Exact(Real::from(end_parameter)),
            )
        })
        .unwrap(),
    );
    let parallel = QuadraticBezier2::new(start, midpoint, end)
        .parallel_left(Real::from(distance))
        .unwrap();
    crate::support::under(policy, || Curve2::try_analytic_parallel(parallel, range))
        .unwrap()
        .into_value()
}

/// Build one nonzero-fill material loop of height four using zero-distance analytic
/// parallels on all four sides.
fn analytic_square(min_x: i32, max_x: i32, policy: &PredicatePolicy) -> CurveRegion2 {
    let midpoint_x = (min_x + max_x) / 2;
    let edges = [
        (point(min_x, 0), point(midpoint_x, 0), point(max_x, 0)),
        (point(max_x, 0), point(max_x, 2), point(max_x, 4)),
        (point(max_x, 4), point(midpoint_x, 4), point(min_x, 4)),
        (point(min_x, 4), point(min_x, 2), point(min_x, 0)),
    ];
    let fragments = edges
        .into_iter()
        .map(|(start, midpoint, end)| {
            analytic_parallel_curve(start, midpoint, end, 0, false, policy)
        })
        .collect();
    crate::support::under(policy, || {
        CurveRegion2::try_from_boundary_paths_with_loop_semantics(
            &[
                crate::support::under(policy, || CurvePath2::try_new(fragments))
                    .unwrap()
                    .into_value(),
            ],
            &[CurveRegionLoopRole::Material],
            &[FillRule::NonZero],
        )
    })
    .unwrap()
    .into_value()
}

/// Place the middle control halfway between the endpoints for linear traversal.
fn quadratic_line(start: Point2, end: Point2) -> Curve2 {
    let midpoint = start.lerp(&end, (Real::one() / Real::from(2_u8)).unwrap());
    QuadraticBezier2::new(start, midpoint, end)
        .try_into()
        .unwrap()
}

/// Close the reversed unit-distance parallel of a bowed quadratic with three straight
/// quadratics reaching y = −2. Admit the cap as a nonzero-fill material loop.
fn curved_parallel_cap(policy: &PredicatePolicy) -> CurveRegion2 {
    let parallel = QuadraticBezier2::new(point(0, 0), point(2, 2), point(4, 0))
        .parallel_left(Real::one())
        .unwrap();
    let right = decided(
        crate::support::under_classified_result(policy, || parallel.point_at(&Real::one()))
            .unwrap(),
    );
    let left = decided(
        crate::support::under_classified_result(policy, || parallel.point_at(&Real::zero()))
            .unwrap(),
    );
    let lower_left = Point2::new(left.x().clone(), Real::from(-2));
    let lower_right = Point2::new(right.x().clone(), Real::from(-2));
    let boundary = crate::support::under(policy, || {
        CurvePath2::try_new(vec![
            analytic_parallel_curve(point(0, 0), point(2, 2), point(4, 0), 1, true, policy),
            quadratic_line(left, lower_left.clone()),
            quadratic_line(lower_left, lower_right.clone()),
            quadratic_line(lower_right, right),
        ])
    })
    .unwrap();
    crate::support::under(policy, || {
        CurveRegion2::try_from_boundary_paths_with_loop_semantics(
            &[boundary.into_value()],
            &[CurveRegionLoopRole::Material],
            &[FillRule::NonZero],
        )
    })
    .unwrap()
    .into_value()
}

/// Admit both closed paths as even-odd material boundaries and return their regularized
/// intersection under the chosen policy.
fn clipped_region(path: &CurvePath2, clip: CurvePath2, policy: &PredicatePolicy) -> CurveRegion2 {
    let promote = |path: &CurvePath2| {
        crate::support::under(policy, || {
            CurveRegion2::try_from_boundary_paths_with_loop_semantics(
                std::slice::from_ref(path),
                &[CurveRegionLoopRole::Material],
                &[FillRule::EvenOdd],
            )
        })
        .unwrap()
        .into_value()
    };
    crate::support::under(policy, || {
        promote(path).boolean_region(&promote(&clip), BooleanOp::Intersection)
    })
    .unwrap()
    .into_value()
}

/// Clip two copies of the same parabolic cap at different heights. Optionally give the
/// second boundary weights 1, 2, 4 to change its parameterization.
fn conic_overlap_regions(
    reparameterize: bool,
    policy: &PredicatePolicy,
) -> (CurveRegion2, CurveRegion2) {
    let start = point(-2, 4);
    let control = point(0, -4);
    let end = point(2, 4);
    let quadratic = CurvePath2::try_new(vec![
        Curve2::try_from(QuadraticBezier2::new(
            start.clone(),
            control.clone(),
            end.clone(),
        ))
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(end.clone(), start.clone()).unwrap()).unwrap(),
    ])
    .unwrap();
    let reparameterized = CurvePath2::try_new(vec![
        Curve2::try_from(
            RationalBezier2::try_new(
                vec![start.clone(), control, end.clone()],
                vec![Real::one(), Real::from(2_i8), Real::from(4_i8)],
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(end, start).unwrap()).unwrap(),
    ])
    .unwrap();
    let wide = if reparameterize {
        &reparameterized
    } else {
        &quadratic
    };
    (
        clipped_region(&quadratic, rectangle_path(-3, -1, 3, 2), policy),
        clipped_region(wide, rectangle_path(-3, -1, 3, 3), policy),
    )
}

/// Clip two rectangles with collinear rational bottom edges at different x coordinates.
/// The interior controls induce different nonlinear parameterizations of their common
/// line.
fn nonlinear_line_overlap_regions(policy: &PredicatePolicy) -> (CurveRegion2, CurveRegion2) {
    let line_region = |control_x| {
        CurvePath2::try_new(vec![
            Curve2::try_from(
                RationalBezier2::try_new(
                    vec![point(0, 0), point(control_x, 0), point(4, 0)],
                    vec![Real::one(); 3],
                )
                .unwrap(),
            )
            .unwrap(),
            Curve2::try_from(LineSeg2::try_new(point(4, 0), point(4, 4)).unwrap()).unwrap(),
            Curve2::try_from(LineSeg2::try_new(point(4, 4), point(0, 4)).unwrap()).unwrap(),
            Curve2::try_from(LineSeg2::try_new(point(0, 4), point(0, 0)).unwrap()).unwrap(),
        ])
        .unwrap()
    };
    (
        clipped_region(&line_region(1), rectangle_path(-1, -1, 2, 5), policy),
        clipped_region(&line_region(3), rectangle_path(-1, -1, 3, 5), policy),
    )
}

/// Clip a cubic loop and its Möbius reparameterization at different heights to retain
/// partially overlapping pieces of the same cubic.
fn cubic_mobius_overlap_regions(policy: &PredicatePolicy) -> (CurveRegion2, CurveRegion2) {
    let controls = [point(0, 0), point(7, -5), point(8, -4), point(3, 3)];
    let polynomial = CurvePath2::try_new(vec![
        Curve2::try_from(CubicBezier2::new(
            controls[0].clone(),
            controls[1].clone(),
            controls[2].clone(),
            controls[3].clone(),
        ))
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(controls[3].clone(), controls[0].clone()).unwrap())
            .unwrap(),
    ])
    .unwrap();
    let projective = CurvePath2::try_new(vec![
        Curve2::try_from(
            RationalBezier2::try_new(
                controls.to_vec(),
                vec![
                    Real::one(),
                    Real::from(2_i8),
                    Real::from(4_i8),
                    Real::from(8_i8),
                ],
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(controls[3].clone(), controls[0].clone()).unwrap())
            .unwrap(),
    ])
    .unwrap();
    (
        clipped_region(&polynomial, rectangle_path(-20, -10, 20, -1), policy),
        clipped_region(&projective, rectangle_path(-20, -10, 20, 0), policy),
    )
}

/// Count boundary fragments across all loops, yielding zero for an empty boundary.
fn region_weight(region: &CurveRegion2) -> usize {
    region
        .boundary_loops()
        .iter()
        .map(|boundary| boundary.len())
        .sum()
}

/// Return total elapsed nanoseconds and the XOR of all observed fragment counts. Repeated
/// equal counts cancel in pairs.
fn measure(operation: &mut impl FnMut() -> usize, iterations: u32) -> (u128, usize) {
    let started = Instant::now();
    let mut checksum = 0;
    for _ in 0..iterations {
        checksum ^= black_box(operation());
    }
    (started.elapsed().as_nanos(), checksum)
}

/// Select the fixture, policy and timing mode via the HYPERCURVE_CURVE_REGION_BATCH
/// environment variables. Omission selects 1,000 iterations. Reject a supplied
/// count outside the positive u32 range before setup or timing. Unknown modes,
/// fixtures, policies and failed geometry operations abort the run.
fn main() -> Result<(), &'static str> {
    let iterations = match std::env::var_os("HYPERCURVE_CURVE_REGION_BATCH_ITERATIONS") {
        None => 1_000,
        Some(value) => value
            .to_str()
            .and_then(|text| text.parse::<std::num::NonZeroU32>().ok())
            .ok_or("HYPERCURVE_CURVE_REGION_BATCH_ITERATIONS must be a positive u32")?
            .get(),
    };
    let policy = match std::env::var("HYPERCURVE_CURVE_REGION_BATCH_POLICY").as_deref() {
        Ok("approximate-512") => PredicatePolicy::APPROXIMATE_512,
        Ok("strict") | Err(_) => PredicatePolicy::STRICT,
        Ok(policy) => panic!("unknown batch benchmark policy {policy}"),
    };
    let native_regions = |contours: (Contour2, Contour2)| {
        [contours.0, contours.1].map(|contour| {
            crate::support::under(&policy, || {
                CurveRegion2::try_from_native_material_contours(vec![contour])
            })
            .unwrap()
            .into_value()
        })
    };
    let [first, second] = match std::env::var("HYPERCURVE_CURVE_REGION_BATCH_FIXTURE").as_deref() {
        Ok("circles") => native_regions((circle(0), circle(1))),
        Ok("capsules") => native_regions((capsule(0), capsule(2))),
        Ok("elevated-circles") => [
            crate::support::under(&policy, || {
                CurveRegion2::try_from_native_material_contours(vec![circle(0)])
            })
            .unwrap()
            .into_value(),
            elevated_circle(1, &policy),
        ],
        Ok("point-touch-rectangles") => {
            native_regions((rectangle(0, 0, 2, 2), rectangle(2, 2, 4, 4)))
        }
        Ok("shared-edge-rectangles") => {
            native_regions((rectangle(0, 0, 2, 2), rectangle(2, 0, 4, 2)))
        }
        Ok("aligned-conic-overlap") => conic_overlap_regions(false, &policy).into(),
        Ok("mobius-overlap") => conic_overlap_regions(true, &policy).into(),
        Ok("mobius-cubic-overlap") => cubic_mobius_overlap_regions(&policy).into(),
        Ok("nonlinear-line-overlap") => nonlinear_line_overlap_regions(&policy).into(),
        Ok("analytic-squares") => [
            analytic_square(0, 4, &policy),
            analytic_square(2, 6, &policy),
        ],
        Ok("analytic-curved-cap") => [curved_parallel_cap(&policy), analytic_square(1, 5, &policy)],
        Ok(fixture) => panic!("unknown batch benchmark fixture {fixture}"),
        Err(_) => native_regions((rectangle(0, 0, 4, 4), rectangle(2, 0, 6, 4))),
    };
    let mut independent = || {
        [
            BooleanOp::Union,
            BooleanOp::Intersection,
            BooleanOp::Difference,
            BooleanOp::Xor,
        ]
        .into_iter()
        .map(|operation| {
            crate::support::under(&policy, || first.boolean_region(&second, operation))
                .unwrap()
                .into_value()
        })
        .map(|region| region_weight(&region))
        .sum()
    };
    let mut shared = || {
        let regions = crate::support::under(&policy, || first.boolean_regions(&second))
            .unwrap()
            .into_value();
        region_weight(regions.union())
            + region_weight(regions.intersection())
            + region_weight(regions.difference())
            + region_weight(regions.xor())
    };

    if std::env::var_os("HYPERCURVE_CURVE_REGION_BATCH_REPORT").is_some() {
        let independent_regions = [
            BooleanOp::Union,
            BooleanOp::Intersection,
            BooleanOp::Difference,
            BooleanOp::Xor,
        ]
        .map(|operation| {
            crate::support::under(&policy, || first.boolean_region(&second, operation))
                .unwrap()
                .into_value()
        });
        let shared_regions = crate::support::under(&policy, || first.boolean_regions(&second))
            .unwrap()
            .into_value();
        println!(
            "independent_fragment_counts={:?}, shared_fragment_counts={:?}",
            independent_regions.map(|region| region_weight(&region)),
            [
                region_weight(shared_regions.union()),
                region_weight(shared_regions.intersection()),
                region_weight(shared_regions.difference()),
                region_weight(shared_regions.xor()),
            ]
        );
    }

    black_box(independent());
    black_box(shared());
    match std::env::var("HYPERCURVE_CURVE_REGION_BATCH_MODE").as_deref() {
        Ok("independent") => {
            let (ns, checksum) = measure(&mut independent, iterations);
            println!(
                "curve_region_boolean_four_independent: {iterations} iterations, total_ns={ns}, ns_per_iter={}, checksum={checksum}",
                ns / u128::from(iterations)
            );
            return Ok(());
        }
        Ok("shared") => {
            let (ns, checksum) = measure(&mut shared, iterations);
            println!(
                "curve_region_boolean_shared_all_four: {iterations} iterations, total_ns={ns}, ns_per_iter={}, checksum={checksum}",
                ns / u128::from(iterations)
            );
            return Ok(());
        }
        Ok(mode) => panic!("unknown batch benchmark mode {mode}"),
        Err(_) => {}
    }
    let shared_first = std::env::var_os("HYPERCURVE_CURVE_REGION_BATCH_SHARED_FIRST").is_some();
    let ((independent_ns, independent_checksum), (shared_ns, shared_checksum)) = if shared_first {
        let shared = measure(&mut shared, iterations);
        let independent = measure(&mut independent, iterations);
        (independent, shared)
    } else {
        let independent = measure(&mut independent, iterations);
        let shared = measure(&mut shared, iterations);
        (independent, shared)
    };
    println!(
        "curve_region_boolean_four_independent: {iterations} iterations, total_ns={independent_ns}, ns_per_iter={}, checksum={independent_checksum}",
        independent_ns / u128::from(iterations)
    );
    println!(
        "curve_region_boolean_shared_all_four: {iterations} iterations, total_ns={shared_ns}, ns_per_iter={}, checksum={shared_checksum}",
        shared_ns / u128::from(iterations)
    );
    Ok(())
}
