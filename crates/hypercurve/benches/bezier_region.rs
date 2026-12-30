//! Strict region and polynomial measurement benchmarks.
//!
//! By default, time carrier operations, cubic integrals and length bounds,
//! Boolean batches, classification, boundary admission and retained queries.
//! The presence of `HYPERCURVE_BEZIER_REGION_CARRIER_ONLY` stops after
//! cloning and empty construction. `HYPERCURVE_BEZIER_REGION_MEASURE_ONLY`
//! takes precedence and selects only cached square area and cubic integrals.
//!
//! Require certified receipts and the requested materialized results before
//! reporting each timing. Checksums include debug formatting on several
//! retained queries and may cancel under XOR. They are consumption checks,
//! not evidence of geometric equality.

/// Shared exact literals and checks on the active predicate receipt.
#[macro_use]
#[path = "../tests/support/mod.rs"]
mod support;

use std::error::Error;
use std::hint::black_box;
use std::time::Instant;

use hypercurve::{
    BezierAlgebraicParameter2, BezierAreaMoments2, BezierParameter2, BezierParameterInterval,
    BezierParameterPolynomial, BooleanOp, BulgeVertex2, Contour2, CubicBezier2, Curve2, CurvePath2,
    CurvePoint2, CurveRegion2, CurveRegionLoopRole, CurveResult, ExactCurveResult, FillRule,
    LineSeg2, Point2, PredicatePolicy, QuadraticBezier2, RationalQuadraticBezier2, Real,
    RegionPointLocation,
};
use support::{IntoCertified, under};

/// Construct the native counterclockwise rectangle using zero bulges.
/// The four corners must be distinct and ordered along both axes.
fn rectangle(xmin: i32, ymin: i32, xmax: i32, ymax: i32) -> CurveResult<Contour2> {
    Contour2::from_bulge_vertices(&[
        BulgeVertex2::new(pt!(xmin, ymin), Real::zero()),
        BulgeVertex2::new(pt!(xmax, ymin), Real::zero()),
        BulgeVertex2::new(pt!(xmax, ymax), Real::zero()),
        BulgeVertex2::new(pt!(xmin, ymax), Real::zero()),
    ])
}

/// Join four directed segments in counterclockwise order for increasing
/// bounds. Propagate both segment construction errors and path blockers.
fn rectangle_path(
    min_x: i32,
    min_y: i32,
    max_x: i32,
    max_y: i32,
) -> Result<CurvePath2, Box<dyn Error>> {
    let points = [
        pt!(min_x, min_y),
        pt!(max_x, min_y),
        pt!(max_x, max_y),
        pt!(min_x, max_y),
    ];
    Ok(CurvePath2::try_new(
        (0..points.len())
            .map(|index| {
                LineSeg2::try_new(
                    points[index].clone(),
                    points[(index + 1) % points.len()].clone(),
                )
                .map(|span| Curve2::try_from(span).unwrap())
            })
            .collect::<CurveResult<Vec<_>>>()?,
    )?)
}

/// Admit a single rectangular boundary under the default strict policy.
/// Retain the original error if either construction or admission fails.
fn rectangle_region(
    min_x: i32,
    min_y: i32,
    max_x: i32,
    max_y: i32,
) -> Result<CurveRegion2, Box<dyn Error>> {
    let path = rectangle_path(min_x, min_y, max_x, max_y)?;
    Ok(CurveRegion2::try_from_boundary_paths(
        &[path],
        FillRule::EvenOdd,
    )?)
}

/// Give the cutter and the parabolic cap explicit material ownership.
/// Require a certified even–odd loop and propagate admission blockers.
fn material_region(path: &CurvePath2, policy: &PredicatePolicy) -> ExactCurveResult<CurveRegion2> {
    Ok(under(policy, || {
        CurveRegion2::try_from_boundary_paths_with_loop_semantics(
            std::slice::from_ref(path),
            &[CurveRegionLoopRole::Material],
            &[FillRule::EvenOdd],
        )
    })?
    .into_certified())
}

/// Select the positive root of 2t² − 1 between 2/3 and 3/4. Keep the
/// isolator for splitting the upper arc and propagate any isolation failure.
fn lens_cut(policy: &PredicatePolicy) -> ExactCurveResult<BezierParameter2> {
    let polynomial = under(policy, || {
        BezierParameterPolynomial::try_new_power_basis(vec![r!(-1), r!(0), r!(2)])
    })?
    .into_certified();
    let interval = under(policy, || {
        BezierParameterInterval::try_new(r!(2 / 3), r!(3 / 4))
    })?
    .into_certified();
    let parameter = under(policy, || {
        BezierAlgebraicParameter2::try_isolate(polynomial, interval)
    })?
    .into_certified();
    Ok(BezierParameter2::Algebraic(parameter))
}

/// Use the algebraic chord carrier even for the integer square corners.
/// The two endpoints must be certifiably distinct.
fn algebraic_chord(
    start: Point2,
    end: Point2,
    policy: &PredicatePolicy,
) -> ExactCurveResult<Curve2> {
    Ok(under(policy, || {
        Curve2::try_line(CurvePoint2::from(start), CurvePoint2::from(end))
    })?
    .into_certified())
}

/// The cubic has x = 3t + 3t² − 2t³ and y = 9t − 24t² + 15t³.
/// Integrating (x dy − y dx)/2, x² dy/2 and −y² dx/2 gives the
/// expected boundary contributions below, including the signs.
fn moment_curve() -> CubicBezier2 {
    CubicBezier2::new(pt!(0, 0), pt!(1, 3), pt!(3, -2), pt!(4, 0))
}

/// Verify the full cubic's oriented area and both first moments.
fn check_moments(moments: &BezierAreaMoments2) {
    assert_eq!(moments.signed_area(), &r!(-21 / 20));
    assert_eq!(moments.x_moment(), &r!(-1 / 35));
    assert_eq!(moments.y_moment(), &r!(-39 / 56));
}

/// Consume every cubic result and check the last one outside the timer.
/// A failed evaluation or check prevents the timing row from being printed.
/// Zero samples leave the workload untouched.
fn measure_cubic<T, E>(
    name: &str,
    iterations: u32,
    mut evaluate: impl FnMut() -> Result<T, E>,
    check: impl FnOnce(&T),
) -> Result<(), E> {
    if iterations == 0 {
        println!("{name}: skipped (0 iterations)");
        return Ok(());
    }
    let started = Instant::now();
    for _ in 1..iterations {
        black_box(evaluate()?);
    }
    let last = black_box(evaluate()?);
    let elapsed = started.elapsed();
    check(&last);
    println!(
        "{name}: {iterations} iterations in {elapsed:?} ({:?}/iter)",
        elapsed / iterations
    );
    Ok(())
}

/// Time square area after one cache fill and evaluate the two full cubic
/// integrals. A missing or malformed `HYPERCURVE_BEZIER_REGION_MEASURE_ITERATIONS`
/// selects one million samples. Zero skips all three timings.
fn benchmark_measurements(
    region: &CurveRegion2,
    policy: &PredicatePolicy,
) -> Result<(), Box<dyn Error>> {
    let iterations = std::env::var("HYPERCURVE_BEZIER_REGION_MEASURE_ITERATIONS")
        .ok()
        .and_then(|value| value.parse::<u32>().ok())
        .unwrap_or(1_000_000);
    if iterations == 0 {
        println!("curve_region_cached_signed_area: skipped (0 iterations)");
    } else {
        let expected_area = under(policy, || region.signed_area())?
            .into_certified()
            .expect("benchmark square has an exact area");
        assert_eq!(expected_area, r!(16));
        let started = Instant::now();
        let mut checksum = 0_usize;
        for _ in 0..iterations {
            let area = under(black_box(policy), || black_box(region).signed_area())?
                .into_certified()
                .expect("cached square area remains exact");
            checksum += black_box(area == expected_area) as usize;
        }
        let elapsed = started.elapsed();
        assert_eq!(checksum, iterations as usize);
        println!(
            "curve_region_cached_signed_area: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
            elapsed / iterations
        );
    }
    let curve = moment_curve();
    measure_cubic(
        "bezier_subcurve_exact_signed_area",
        iterations,
        || black_box(&curve).signed_area_contribution(),
        |area| assert_eq!(area, &r!(-21 / 20)),
    )?;
    measure_cubic(
        "bezier_subcurve_exact_area_moments",
        iterations,
        || black_box(&curve).area_moments_contribution(),
        check_moments,
    )?;
    Ok(())
}

/// Measure full moments, then integrate to t = 3/4 and bound the prefix
/// length by the chord and the three edges of its control polygon.
fn benchmark_cubic(policy: &PredicatePolicy) -> Result<(), Box<dyn Error>> {
    let curve = moment_curve();
    let iterations = 20_000_u32;
    measure_cubic(
        "cubic_bezier_exact_area_moments",
        iterations,
        || black_box(&curve).area_moments_contribution(),
        check_moments,
    )?;
    let t = r!(3 / 4);
    measure_cubic(
        "cubic_bezier_prefix_area_moments",
        iterations,
        || {
            under(policy, || {
                black_box(&curve).prefix_area_moments_contribution(t.clone())
            })
            .map(IntoCertified::into_certified)
        },
        |moments| {
            assert_eq!(moments.signed_area(), &r!(-20979 / 10240));
            assert_eq!(moments.x_moment(), &r!(-29821203 / 9175040));
            assert_eq!(moments.y_moment(), &r!(-2285415 / 3670016));
        },
    )?;
    measure_cubic(
        "cubic_bezier_prefix_length_bounds",
        iterations,
        || {
            under(policy, || black_box(&curve).prefix_length_bounds(t.clone()))
                .map(IntoCertified::into_certified)
        },
        |bounds| {
            // Prefix controls after the origin are (3/4,9/4),
            // (33/16,0) and (99/32,−27/64).
            assert_eq!(bounds.lower(), &r!(39933 / 4096).sqrt().unwrap());
            let polygon = r!(45 / 8).sqrt().unwrap()
                + r!(1737 / 256).sqrt().unwrap()
                + r!(5085 / 4096).sqrt().unwrap();
            assert_eq!(bounds.upper(), &polygon);
        },
    )?;
    Ok(())
}

/// Check that cloning preserves one loop and constructing an empty carrier
/// adds none. Perform the first empty construction before starting its timer.
fn benchmark_carriers(first_region: &CurveRegion2) {
    let region_clone_iterations = 1_000_000_u32;
    let started = Instant::now();
    let mut region_clone_checksum = 0_usize;
    for _ in 0..region_clone_iterations {
        let cloned = black_box(first_region).clone();
        region_clone_checksum =
            region_clone_checksum.wrapping_add(black_box(cloned.boundary_loops().len()));
    }
    let elapsed = started.elapsed();
    assert_eq!(region_clone_checksum, region_clone_iterations as usize);
    println!(
        "curve_region_clone: {region_clone_iterations} iterations in {elapsed:?} ({:?}/iter), checksum={region_clone_checksum}",
        elapsed / region_clone_iterations
    );

    black_box(CurveRegion2::empty());
    let started = Instant::now();
    let mut empty_region_checksum = 0_usize;
    for _ in 0..region_clone_iterations {
        empty_region_checksum =
            empty_region_checksum.wrapping_add(black_box(CurveRegion2::empty()).len());
    }
    let elapsed = started.elapsed();
    assert_eq!(empty_region_checksum, 0);
    println!(
        "curve_region_empty: {region_clone_iterations} iterations in {elapsed:?} ({:?}/iter), checksum={empty_region_checksum}",
        elapsed / region_clone_iterations
    );
}

/// Both fixture pairs give connected union, intersection and left difference.
/// XOR separates the two exclusive parts. Check each result before folding
/// counts into a checksum that cancels over even iteration counts.
fn check_boolean_loops(results: &hypercurve::CurveRegionBooleanResults2) {
    assert_eq!(
        [
            results.union(),
            results.intersection(),
            results.difference(),
            results.xor()
        ]
        .map(CurveRegion2::len),
        [1, 1, 1, 2]
    );
}

/// Compare a single union with a four-operation batch on overlapping
/// squares. Then cut y = x² at y = 2 and feed the retained algebraic
/// endpoints into a new batch crossing the cap at y = 1.
fn benchmark_booleans(
    first_region: &CurveRegion2,
    second_region: &CurveRegion2,
    policy: &PredicatePolicy,
) -> Result<(), Box<dyn Error>> {
    let region_boolean_iterations = 1_000_u32;
    let started = Instant::now();
    let mut region_boolean_checksum = 0_usize;
    for _ in 0..region_boolean_iterations {
        let region = under(policy, || {
            first_region.boolean_region(second_region, BooleanOp::Union)
        })?
        .into_certified();
        assert_eq!(region.len(), 1);
        region_boolean_checksum ^= black_box(region.boundary_loops().len());
    }
    let elapsed = started.elapsed();
    println!(
        "curve_region_boolean_immediate_union: {region_boolean_iterations} iterations in {elapsed:?} ({:?}/iter), checksum={region_boolean_checksum}",
        elapsed / region_boolean_iterations
    );

    let started = Instant::now();
    let mut batch_region_boolean_checksum = 0_usize;
    let batch_region_boolean_iterations = 1_000_u32;
    for _ in 0..batch_region_boolean_iterations {
        let results =
            under(policy, || first_region.boolean_regions(second_region))?.into_certified();
        check_boolean_loops(&results);
        batch_region_boolean_checksum ^= black_box(
            results.union().boundary_loops().len()
                + results.intersection().boundary_loops().len()
                + results.difference().boundary_loops().len()
                + results.xor().boundary_loops().len(),
        );
    }
    let elapsed = started.elapsed();
    println!(
        "curve_region_boolean_immediate_all_ops: {batch_region_boolean_iterations} iterations in {elapsed:?} ({:?}/iter), checksum={batch_region_boolean_checksum}",
        elapsed / batch_region_boolean_iterations
    );

    let curved = CurvePath2::try_new(vec![
        Curve2::try_from(QuadraticBezier2::new(pt!(-2, 4), pt!(0, -4), pt!(2, 4))).unwrap(),
        Curve2::try_from(LineSeg2::try_new(pt!(2, 4), pt!(-2, 4))?).unwrap(),
    ])?;
    let cutter = rectangle_path(-3, 2, 3, 5)?;
    let curved_region = material_region(&curved, policy)?;
    let cutter_region = material_region(&cutter, policy)?;
    let algebraic = under(policy, || {
        curved_region.boolean_region(&cutter_region, BooleanOp::Difference)
    })?
    .into_certified();
    assert!(algebraic.has_algebraic_fragments());
    let crossing = rectangle_region(-2, -1, 2, 1)?;
    let curved_boolean_iterations = 100_u32;
    let started = Instant::now();
    let mut curved_boolean_checksum = 0_usize;
    for _ in 0..curved_boolean_iterations {
        let results = under(policy, || algebraic.boolean_regions(&crossing))?.into_certified();
        check_boolean_loops(&results);
        curved_boolean_checksum = curved_boolean_checksum.wrapping_add(black_box(
            results.topology_fragment_count()
                + results.topology_point_classification_count()
                + results.union().boundary_loops().len(),
        ));
    }
    let elapsed = started.elapsed();
    println!(
        "curve_region_boolean_retained_algebraic_all_ops: {curved_boolean_iterations} iterations in {elapsed:?} ({:?}/iter), checksum={curved_boolean_checksum}",
        elapsed / curved_boolean_iterations
    );

    Ok(())
}

/// Each chosen query is strictly inside its region. Prime the cached cases
/// once. The algebraic ray workload includes its first classification.
fn benchmark_interior(
    name: &str,
    region: &CurveRegion2,
    point: &CurvePoint2,
    policy: &PredicatePolicy,
    warm: bool,
) -> ExactCurveResult<()> {
    let classify = || {
        under(black_box(policy), || {
            region.classify_point(black_box(point))
        })
        .map(IntoCertified::into_certified)
    };
    if warm {
        assert_eq!(classify()?, RegionPointLocation::Inside);
    }
    let iterations = 2_000_u32;
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..iterations {
        let location = classify()?;
        assert_eq!(location, RegionPointLocation::Inside);
        checksum = checksum.wrapping_add(black_box(location as usize));
    }
    let elapsed = started.elapsed();
    println!(
        "{name}: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / iterations
    );
    Ok(())
}

/// Classify a point between y = x² and y = x. The rightward ray
/// through (1/2,3/8) meets the parabola at the positive root of 3/8.
fn benchmark_ray(policy: &PredicatePolicy) -> ExactCurveResult<()> {
    let algebraic_ray_path = CurvePath2::try_new(vec![
        Curve2::try_from(QuadraticBezier2::new(
            pt!(0, 0),
            Point2::new(r!(1 / 2), r!(0)),
            pt!(1, 1),
        ))
        .unwrap(),
        Curve2::try_from(QuadraticBezier2::new(
            pt!(1, 1),
            Point2::new(r!(1 / 2), r!(1 / 2)),
            pt!(0, 0),
        ))
        .unwrap(),
    ])?;
    let algebraic_ray_region = even_odd_region(&[algebraic_ray_path], policy)?;
    let algebraic_ray_query = CurvePoint2::from(Point2::new(r!(1 / 2), r!(3 / 8)));

    benchmark_interior(
        "bezier_region_algebraic_ray_classification",
        &algebraic_ray_region,
        &algebraic_ray_query,
        policy,
        false,
    )
}

/// Time admission and queries on two symmetric quadratic arcs. Splitting
/// at 1/2 or at a selected irrational parameter preserves the lens.
/// Its height at x is x(4−x) and its area is 32/3.
fn benchmark_lens(policy: &PredicatePolicy) -> Result<(), Box<dyn Error>> {
    let half = BezierParameter2::Exact(r!(1 / 2));
    let upper = QuadraticBezier2::new(pt!(0, 0), pt!(2, 4), pt!(4, 0));
    let lower = QuadraticBezier2::new(pt!(4, 0), pt!(2, -4), pt!(0, 0));
    let lens_path = halved_loop(
        [
            Curve2::try_from(upper.clone()).unwrap(),
            lower.clone().try_into().unwrap(),
        ],
        &half,
        policy,
    )?;

    let iterations = 20_000_u32;
    let expected_area = Some(r!(32 / 3));
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..iterations {
        let region = even_odd_region(std::slice::from_ref(&lens_path), policy)?;
        let area = under(policy, || region.signed_area())?.into_certified();
        assert_eq!(area, expected_area);
        checksum ^= black_box(format!("{area:?}").len());
    }
    let elapsed = started.elapsed();
    println!(
        "bezier_region_materialization: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / iterations
    );

    let classified_region = even_odd_region(std::slice::from_ref(&lens_path), policy)?;
    let classified_point = CurvePoint2::from(pt!(2, 0));

    benchmark_interior(
        "curve_region_cached_classification",
        &classified_region,
        &classified_point,
        policy,
        true,
    )?;

    let contour = rectangle(-4, -4, 4, 4)?;
    let immediate_region = under(policy, || {
        CurveRegion2::try_from_native_material_contours(vec![contour])
    })?
    .into_certified();
    let native_point = CurvePoint2::from(pt!(1, 1));
    benchmark_interior(
        "curve_region_immediate_native_classification",
        &immediate_region,
        &native_point,
        policy,
        true,
    )?;

    let started = Instant::now();
    let mut retained_checksum = 0_usize;
    for _ in 0..iterations {
        let region = even_odd_region(std::slice::from_ref(&lens_path), policy)?;
        let area = under(policy, || region.signed_area())?.into_certified();
        assert_eq!(area, expected_area);
        retained_checksum ^= black_box(format!("{area:?}").len());
        let envelope = under(policy, || region.bounds())?.into_certified();
        assert!(envelope.is_some(), "nonempty lens requires a box");
        retained_checksum ^= black_box(format!("{envelope:?}").len());
        let roles = under(policy, || region.loop_roles())?.into_certified();
        assert_eq!(roles, [CurveRegionLoopRole::Material]);
        retained_checksum ^= black_box(roles.len());
    }
    let elapsed = started.elapsed();
    println!(
        "bezier_retained_region_materialization: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={retained_checksum}",
        elapsed / iterations
    );

    let algebraic_cut = lens_cut(policy)?;
    let (head, tail) = under(policy, || {
        Curve2::try_from(upper.clone())
            .unwrap()
            .split_at(algebraic_cut.into())
    })?
    .into_certified();
    let algebraic_path = CurvePath2::try_new(vec![head, tail, lower.try_into().unwrap()])?;
    let algebraic_region = even_odd_region(&[algebraic_path], policy)?;
    assert!(algebraic_region.has_algebraic_fragments());
    benchmark_interior(
        "curve_region_cached_algebraic_classification",
        &algebraic_region,
        &classified_point,
        policy,
        true,
    )?;
    let started = Instant::now();
    let mut algebraic_envelope_checksum = 0_usize;
    for _ in 0..iterations {
        let envelope = under(policy, || algebraic_region.bounds())?.into_certified();
        assert!(envelope.is_some(), "nonempty lens requires a box");
        algebraic_envelope_checksum ^= black_box(format!("{envelope:?}").len());
    }
    let elapsed = started.elapsed();
    println!(
        "bezier_retained_algebraic_source_envelope: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={algebraic_envelope_checksum}",
        elapsed / iterations
    );

    Ok(())
}

/// Nested chord squares subtract the inner 2 × 2 hole from the outer
/// 6 × 6 material. Adjacent squares cancel their shared edge and form
/// one material loop. Keep formatting and role queries in the timer.
fn benchmark_chords(policy: &PredicatePolicy) -> Result<(), Box<dyn Error>> {
    let iterations = 20_000_u32;
    let frame_area = Some(r!(32));
    let mut algebraic_paths = Vec::with_capacity(2);
    for (min, max) in [(-3, 3), (-1, 1)] {
        algebraic_paths.push(CurvePath2::try_new(vec![
            algebraic_chord(pt!(min, min), pt!(max, min), policy)?,
            algebraic_chord(pt!(max, min), pt!(max, max), policy)?,
            algebraic_chord(pt!(max, max), pt!(min, max), policy)?,
            algebraic_chord(pt!(min, max), pt!(min, min), policy)?,
        ])?);
    }
    let algebraic_line_region = even_odd_region(&algebraic_paths, policy)?;
    let started = Instant::now();
    let mut algebraic_line_role_checksum = 0_usize;
    for _ in 0..iterations {
        let roles = under(policy, || algebraic_line_region.loop_roles())?.into_certified();
        assert_eq!(
            roles,
            [CurveRegionLoopRole::Material, CurveRegionLoopRole::Hole]
        );
        let material_count = roles
            .iter()
            .filter(|role| matches!(role, CurveRegionLoopRole::Material))
            .count();
        let hole_count = roles.len() - material_count;
        algebraic_line_role_checksum ^= black_box(roles.len() + material_count + hole_count);
        let area = under(policy, || algebraic_line_region.filled_area())?;
        algebraic_line_role_checksum ^= black_box(format!("{area:?}").len());
        assert_eq!(area.into_certified(), frame_area);
    }
    let elapsed = started.elapsed();
    println!(
        "bezier_retained_algebraic_line_authoritative_roles: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={algebraic_line_role_checksum}",
        elapsed / iterations
    );

    // Two squares traverse their shared edge in opposite directions.
    let combined_area = Some(r!(8));
    let overlap_paths = [rectangle_path(0, 0, 2, 2)?, rectangle_path(2, 0, 4, 2)?];
    let started = Instant::now();
    let mut overlap_checksum = 0_usize;
    for _ in 0..iterations {
        let retained = even_odd_region(&overlap_paths, policy)?;
        let signed = under(policy, || retained.signed_area())?.into_certified();
        assert_eq!(signed, combined_area);
        overlap_checksum ^= black_box(format!("{signed:?}").len());
        let roles = under(policy, || retained.loop_roles())?.into_certified();
        assert_eq!(roles, [CurveRegionLoopRole::Material]);
        overlap_checksum ^= black_box(roles.len());
        let filled = under(policy, || retained.filled_area())?.into_certified();
        assert_eq!(filled, combined_area);
        overlap_checksum ^= black_box(usize::from(filled.is_some()));
    }
    let elapsed = started.elapsed();
    println!(
        "bezier_resolved_overlap_region_materialization: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={overlap_checksum}",
        elapsed / iterations
    );

    Ok(())
}

/// Admit the four conic halves and request the symbolic signed area on
/// every iteration. An unavailable integral must fail the exact-area row.
/// The final enclosure check uses 32√3 π/27 − 8/3 as its reference.
fn benchmark_conic(policy: &PredicatePolicy) -> Result<(), Box<dyn Error>> {
    let iterations = 20_000_u32;
    let half = BezierParameter2::Exact(r!(1 / 2));
    let conic_upper =
        RationalQuadraticBezier2::try_unit_end_weights(pt!(0, 0), pt!(2, 2), pt!(4, 0), r!(1 / 2))?;
    let conic_lower = RationalQuadraticBezier2::try_unit_end_weights(
        pt!(4, 0),
        pt!(2, -2),
        pt!(0, 0),
        r!(1 / 2),
    )?;
    let conic_path = halved_loop(
        [
            conic_upper.try_into().unwrap(),
            conic_lower.try_into().unwrap(),
        ],
        &half,
        policy,
    )?;
    let mut last_area = None;
    let started = Instant::now();
    let mut conic_checksum = 0_usize;
    for _ in 0..iterations {
        let region = even_odd_region(std::slice::from_ref(&conic_path), policy)?;
        let area = under(policy, || region.signed_area())?.into_certified();
        assert!(area.is_some(), "missing exact conic area");
        conic_checksum ^= black_box(format!("{area:?}").len());
        last_area = area;
    }
    let elapsed = started.elapsed();
    let area = last_area.expect("nonzero conic sample count");
    assert!(area > r!(37823 / 10000) && area < r!(37824 / 10000));
    println!(
        "bezier_conic_region_exact_area: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={conic_checksum}",
        elapsed / iterations
    );

    Ok(())
}

/// Select the requested suite under strict predicates. Propagate native
/// errors and exact blockers to the process. Fixture mismatches and
/// noncertified outcomes fail their assertions even in release builds.
fn main() -> Result<(), Box<dyn Error>> {
    let policy = PredicatePolicy::STRICT;
    let first_region = rectangle_region(0, 0, 4, 4)?;
    let second_region = rectangle_region(2, 0, 6, 4)?;
    if std::env::var_os("HYPERCURVE_BEZIER_REGION_MEASURE_ONLY").is_some() {
        return benchmark_measurements(&first_region, &policy);
    }
    benchmark_carriers(&first_region);
    if std::env::var_os("HYPERCURVE_BEZIER_REGION_CARRIER_ONLY").is_some() {
        return Ok(());
    }
    benchmark_cubic(&policy)?;
    benchmark_booleans(&first_region, &second_region, &policy)?;
    benchmark_ray(&policy)?;
    benchmark_lens(&policy)?;
    benchmark_chords(&policy)?;
    benchmark_conic(&policy)
}

/// Split the two directed arcs of a lens at the same interior parameter.
/// Preserve traversal order and report split or connectivity failures.
fn halved_loop(
    curves: [Curve2; 2],
    parameter: &BezierParameter2,
    policy: &PredicatePolicy,
) -> ExactCurveResult<CurvePath2> {
    let mut halves = Vec::with_capacity(4);
    for curve in curves {
        let (first, second) =
            under(policy, || curve.split_at(parameter.clone().into()))?.into_certified();
        halves.extend([first, second]);
    }
    CurvePath2::try_new(halves)
}

/// Admit closed loops with even–odd fill, allowing regularization to
/// cancel shared edges. A blocked admission cannot supply a timing sample.
fn even_odd_region(
    paths: &[CurvePath2],
    policy: &PredicatePolicy,
) -> ExactCurveResult<CurveRegion2> {
    Ok(under(policy, || {
        CurveRegion2::try_from_boundary_paths(paths, FillRule::EvenOdd)
    })?
    .into_certified())
}
