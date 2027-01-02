//! Stateful qualification of exact region operations.
//!
//! Generated steps select from authored seeds and earlier results. Fixed
//! regressions also pin which edits must produce geometry. Each result in
//! the pool after the seeds must survive exact boundary export, NonZero
//! reconstruction and XOR. Standalone tests state their own checks.
//! Grid checks of Boolean membership, offset containment, corner locality and
//! affine transport are additional probes. They cannot establish set equality.
//! A blocked operation or an uncertified strict receipt fails the case.

#[path = "../../hyperreal/tests/support/real_order.rs"]
mod fixture_order;
mod support;
use fixture_order::real_order;

use hypercurve::{
    BooleanOp, CircularArc2, CubicBezier2, Curve2, CurveCornerMode2, CurveCornerNoSolution2,
    CurveCornerSolutions2, CurveFillet2, CurvePath2, CurvePoint2, CurveRegion2,
    CurveRegionLoopRole, FillRule, LineSeg2, OffsetCornerStyle2, Point2, PredicatePolicy,
    QuadraticBezier2, RationalBezier2, RationalQuadraticBezier2, Real, RegionPointLocation,
};
use proptest::prelude::*;
use proptest::test_runner::{FileFailurePersistence, TestCaseError};
use support::IntoCertified;

/// Require certified decisions even when a generated construction needs refinement.
const STRICT: PredicatePolicy = PredicatePolicy::STRICT;

/// Embed a small signed grid coordinate or matrix entry exactly.
fn integer(value: i16) -> Real {
    Real::from(value)
}

/// Construct a rational test value by exact division. A zero denominator fails the test.
fn fraction(numerator: i16, denominator: i16) -> Real {
    (integer(numerator) / integer(denominator)).expect("generated denominator is positive")
}

/// Place a seed vertex at integer coordinates without a floating-point conversion.
fn point(x: i16, y: i16) -> Point2 {
    Point2::new(integer(x), integer(y))
}

/// Interpolate at `numerator / 6` along the chord, then add the signed vertical shift.
fn affine_control(start: &Point2, end: &Point2, numerator: i16, outward: i16) -> Point2 {
    let parameter = fraction(numerator, 6);
    Point2::new(
        start.x() + &((end.x() - start.x()) * &parameter),
        start.y() + &((end.y() - start.y()) * parameter) + integer(outward),
    )
}

/// Clamp a single cubic span to the unit parameter interval with four knots at each end.
fn clamped_cubic_knots() -> Vec<Real> {
    [0, 0, 0, 0, 1, 1, 1, 1]
        .into_iter()
        .map(Real::from)
        .collect()
}

/// Decode a horizontal span modulo eight. Codes 0 and 1 select a line or arc,
/// 2 and 3 polynomial quadratic or cubic Béziers, 4 and 5 their rational
/// counterparts, and 6 and 7 a clamped cubic B-spline or NURBS. Only rational
/// controls use `weight`. Rejected constructions fail the fixture.
fn family_edge(family: u8, start: Point2, end: Point2, outward: i16, weight: &Real) -> Curve2 {
    let first = affine_control(&start, &end, 2, outward);
    let second = affine_control(&start, &end, 4, outward);
    let middle = affine_control(&start, &end, 3, outward);
    match family % 8 {
        0 => Curve2::try_from(LineSeg2::try_new(start, end).unwrap()).unwrap(),
        1 => {
            let chord = (end.x() - start.x()).abs();
            let bulge = (integer(outward.abs()) / chord).unwrap();
            let bulge = if outward < 0 {
                Real::zero() - bulge
            } else {
                bulge
            };
            // A positive bulge traces a CCW arc to the right of its directed chord.
            let bulge = if real_order(end.x(), start.x()).is_gt() {
                Real::zero() - bulge
            } else {
                bulge
            };
            Curve2::try_from(CircularArc2::from_bulge(start, end, bulge).unwrap()).unwrap()
        }
        2 => Curve2::try_from(QuadraticBezier2::new(start, middle, end)).unwrap(),
        3 => Curve2::try_from(CubicBezier2::new(start, first, second, end)).unwrap(),
        4 => Curve2::try_from(
            RationalQuadraticBezier2::try_new(
                start,
                middle,
                end,
                Real::one(),
                weight.clone(),
                Real::one(),
            )
            .unwrap(),
        )
        .unwrap(),
        5 => Curve2::try_from(
            RationalBezier2::try_new(
                vec![start, first, second, end],
                vec![Real::one(), weight.clone(), weight.clone(), Real::one()],
            )
            .unwrap(),
        )
        .unwrap(),
        6 => Curve2::try_polynomial_bspline(
            3,
            vec![start, first, second, end],
            clamped_cubic_knots(),
        )
        .unwrap(),
        _ => Curve2::try_nurbs(
            3,
            vec![start, first, second, end],
            vec![Real::one(), weight.clone(), weight.clone(), Real::one()],
            clamped_cubic_knots(),
        )
        .unwrap(),
    }
}

/// Integer frame and horizontal span parameters for one counterclockwise loop.
#[derive(Clone, Debug)]
struct Seed {
    /// Signed x coordinate of the left side.
    x: i16,
    /// Signed y coordinate of the lower chord.
    y: i16,
    /// Positive horizontal chord length.
    width: i16,
    /// Positive length of each vertical side.
    height: i16,
    /// Family code for the left-to-right bottom edge.
    lower: u8,
    /// Family code for the right-to-left top edge.
    upper: u8,
    /// Magnitude of the vertical control shift, twice the sagitta for arcs. Lines ignore it.
    curvature: i16,
    /// Numerator over three for interior rational weights. End weights are one.
    weight: i16,
}

/// Require a certified strict result when building a fixture or testing a
/// standalone operation. Errors and approximate receipts fail immediately.
fn certified_region(
    operation: impl FnOnce() -> hypercurve::ExactCurveResult<CurveRegion2>,
) -> CurveRegion2 {
    support::under(&STRICT, operation).unwrap().into_certified()
}

/// Join the lower and reversed upper spans by vertical lines. Require admission
/// as one NonZero material loop. Invalid seed geometry fails the test.
fn seed_region(seed: &Seed) -> CurveRegion2 {
    let (min_x, min_y) = (seed.x, seed.y);
    let (max_x, max_y) = (min_x + seed.width, min_y + seed.height);
    let weight = fraction(seed.weight, 3);
    let path = CurvePath2::try_new(vec![
        family_edge(
            seed.lower,
            point(min_x, min_y),
            point(max_x, min_y),
            -seed.curvature,
            &weight,
        ),
        Curve2::try_from(LineSeg2::try_new(point(max_x, min_y), point(max_x, max_y)).unwrap())
            .unwrap(),
        family_edge(
            seed.upper,
            point(max_x, max_y),
            point(min_x, max_y),
            seed.curvature,
            &weight,
        ),
        Curve2::try_from(LineSeg2::try_new(point(min_x, max_y), point(min_x, min_y)).unwrap())
            .unwrap(),
    ])
    .unwrap();
    certified_region(|| {
        CurveRegion2::try_from_boundary_paths_with_loop_semantics(
            &[path],
            &[CurveRegionLoopRole::Material],
            &[FillRule::NonZero],
        )
    })
}

/// Subtract the square inset by two, then restore the square inset by four.
/// A side longer than eight leaves a positive-area island inside the hole.
fn nested_region(x: i16, y: i16, size: i16) -> CurveRegion2 {
    let square = |x: i16, y: i16, size: i16| {
        seed_region(&Seed {
            x,
            y,
            width: size,
            height: size,
            lower: 0,
            upper: 0,
            curvature: 1,
            weight: 3,
        })
    };
    let frame = certified_region(|| {
        square(x, y, size).boolean_region(&square(x + 2, y + 2, size - 4), BooleanOp::Difference)
    });
    certified_region(|| frame.boolean_region(&square(x + 4, y + 4, size - 8), BooleanOp::Union))
}

/// Pool selectors wrap modulo the number of available regions at this step.
/// Corner selectors similarly wrap on loop zero. Trim-only edits take the
/// first candidate in the solver's deterministic order.
#[derive(Clone, Debug)]
enum Step {
    /// Combine two filled sets using the regularized Boolean operation.
    Boolean(
        /// Left operand slot.
        usize,
        /// Right operand slot.
        usize,
        /// Operation code decoded by `boolean_op`.
        u8,
    ),
    /// Offset the selected region with a prescribed join convention.
    Offset(
        /// Source slot.
        usize,
        /// Signed distance in quarters, positive for dilation.
        i16,
        /// Zero selects round, one bevel, otherwise miter with limit four.
        u8,
    ),
    /// Insert a circular fillet of radius 1/4.
    Fillet(
        /// Source slot.
        usize,
        /// Corner selector before wrapping.
        u8,
    ),
    /// Repeat a radius-1/4 request known to have no candidate within the trims.
    FilletOutsideTrim(
        /// Source slot.
        usize,
        /// Corner selector before wrapping.
        u8,
    ),
    /// Replace a corner by a straight chord with both setbacks equal to 1/4.
    Chamfer(
        /// Source slot.
        usize,
        /// Corner selector before wrapping.
        u8,
    ),
    /// Translate both the region and the independent membership probes.
    Translate(
        /// Source slot.
        usize,
        /// Horizontal displacement in half units.
        i16,
        /// Vertical displacement in half units.
        i16,
    ),
    /// Apply a nonsingular scaled rotation with an optional initial reflection.
    Similarity(
        /// Source slot.
        usize,
        /// Counterclockwise quarter turns modulo four.
        u8,
        /// Zero selects scale one, one selects 3/2, otherwise two.
        u8,
        /// Negate the x coordinate before rotation when true.
        bool,
    ),
}

/// Weight Booleans four times and offsets twice as heavily as each other step.
/// Selectors stay in `0..16` as the pool grows and the shrinker removes steps.
fn step_strategy() -> impl Strategy<Value = Step> {
    prop_oneof![
        4 => (0_usize..16, 0_usize..16, 0_u8..4).prop_map(|(a, b, op)| Step::Boolean(a, b, op)),
        2 => (0_usize..16, -2_i16..=2, 0_u8..3).prop_map(|(a, d, style)| Step::Offset(a, d, style)),
        1 => (0_usize..16, 0_u8..8).prop_map(|(a, vertex)| Step::Fillet(a, vertex)),
        1 => (0_usize..16, 0_u8..8).prop_map(|(a, vertex)| Step::Chamfer(a, vertex)),
        1 => (0_usize..16, -9_i16..=9, -9_i16..=9).prop_map(|(a, x, y)| Step::Translate(a, x, y)),
        1 => (0_usize..16, 0_u8..4, 0_u8..3, any::<bool>())
            .prop_map(|(a, turns, scale, mirror)| Step::Similarity(a, turns, scale, mirror)),
    ]
}

/// Generate independent edge codes on frames of width 8–20 and height 6–16,
/// with origins in `[-12, 12]²` and strictly positive rational weights.
fn seed_strategy() -> impl Strategy<Value = Seed> {
    (
        -12_i16..=12,
        -12_i16..=12,
        8_i16..=20,
        6_i16..=16,
        0_u8..8,
        0_u8..8,
        1_i16..=3,
        1_i16..=6,
    )
        .prop_map(
            |(x, y, width, height, lower, upper, curvature, weight)| Seed {
                x,
                y,
                width,
                height,
                lower,
                upper,
                curvature,
                weight,
            },
        )
}

/// Decode the operation modulo four in union, intersection, difference, XOR order.
fn boolean_op(op: u8) -> BooleanOp {
    [
        BooleanOp::Union,
        BooleanOp::Intersection,
        BooleanOp::Difference,
        BooleanOp::Xor,
    ][usize::from(op % 4)]
}

/// Exact sample points off the integer lattice, so generated boundaries
/// (which pass through integer and simple rational points) are rarely hit.
fn samples() -> Vec<CurvePoint2> {
    let mut points = Vec::new();
    for i in 0..9_i16 {
        for j in 0..9_i16 {
            let x = (integer(-20 + i * 6) + fraction(1, 7)).clone();
            let y = (integer(-20 + j * 6) + fraction(2, 11)).clone();
            points.push(CurvePoint2::from(Point2::new(x, y)));
        }
    }
    points
}

/// Classify even an empty operand under strict policy. Only a proved boundary
/// returns `None`. Undecided membership fails the case.
fn inside(region: &CurveRegion2, point: &CurvePoint2) -> Result<Option<bool>, TestCaseError> {
    let location = support::under(&STRICT, || region.classify_point(point))
        .map_err(|error| TestCaseError::fail(format!("classification failed: {error}")))?
        .into_certified();
    Ok(match location {
        RegionPointLocation::Inside => Some(true),
        RegionPointLocation::Outside => Some(false),
        RegionPointLocation::Boundary => None,
    })
}

/// Require empty paths exactly for empty sets. Rebuild with NonZero winding
/// and check that the symmetric difference contains no material.
fn assert_round_trip(label: &str, region: &CurveRegion2) -> Result<(), TestCaseError> {
    let paths = support::under(&STRICT, || region.boundary_paths())
        .map_err(|error| TestCaseError::fail(format!("{label}: boundary export: {error}")))?
        .into_certified();
    prop_assert_eq!(
        paths.is_empty(),
        region.is_empty(),
        "{}: exported paths",
        label
    );
    let rebuilt = support::under(&STRICT, || {
        CurveRegion2::try_from_boundary_paths(&paths, FillRule::NonZero)
    })
    .map_err(|error| TestCaseError::fail(format!("{label}: reconstruction: {error}")))?
    .into_certified();
    prop_assert_eq!(
        rebuilt.is_empty(),
        region.is_empty(),
        "{}: reconstruction",
        label
    );
    let difference = support::under(&STRICT, || rebuilt.boolean_region(region, BooleanOp::Xor))
        .map_err(|error| TestCaseError::fail(format!("{label}: round-trip xor: {error}")))?
        .into_certified();
    prop_assert!(
        difference.is_empty(),
        "{label}: exported boundary rebuilt a different set"
    );
    Ok(())
}

/// Attach the failing step to any typed error so proptest can shrink its inputs.
fn required<T>(label: &str, result: hypercurve::ExactCurveResult<T>) -> Result<T, TestCaseError> {
    result
        .map_err(|error| TestCaseError::fail(format!("{label}: required exact operation: {error}")))
}

/// Count possible vertex indices on loop zero. Empty regions have no corner to edit.
fn first_loop_vertex_count(region: &CurveRegion2) -> usize {
    region
        .boundary_loops()
        .first()
        .map_or(0, |boundary| boundary.len())
}

/// Replay a fixed regression. Each ordinary step must add a nonempty operand,
/// so a missing corner solution cannot silently redirect a later selector.
fn run_sequence(
    seeds: &[Seed],
    steps: &[Step],
    nested: bool,
) -> Result<Vec<CurveRegion2>, TestCaseError> {
    let pool = exercise(seeds, steps, nested)?;
    let initial = seeds.len() + usize::from(nested);
    let produced = steps
        .iter()
        .filter(|step| !matches!(step, Step::FilletOutsideTrim(..)))
        .count();
    prop_assert_eq!(
        pool.len(),
        initial + produced,
        "missing result in {:?}",
        steps
    );
    prop_assert!(
        pool[initial..].iter().all(|region| !region.is_empty()),
        "unexpected empty result in {:?}",
        steps
    );
    Ok(pool)
}

/// Start from at least one seed, optionally adding the nested square frame.
/// Append results after checking their geometry and replay. Generated cases
/// may select absent corners or have no admissible solution. These and
/// identity offsets leave slot numbering unchanged for persisted sequences.
fn exercise(
    seeds: &[Seed],
    steps: &[Step],
    nested: bool,
) -> Result<Vec<CurveRegion2>, TestCaseError> {
    let mut pool: Vec<CurveRegion2> = seeds.iter().map(seed_region).collect();
    if nested {
        pool.push(nested_region(-6, -6, 14));
    }
    let points = samples();
    if std::env::var_os("HYPERCURVE_COMPOSED_WORKLOAD_TRACE").is_some() {
        eprintln!("CASE seeds={seeds:?} steps={steps:?} nested={nested}");
    }
    for (index, step) in steps.iter().enumerate() {
        let pick = |slot: usize| pool[slot % pool.len()].clone();
        let label = format!("step {index} {step:?}");
        let started = std::time::Instant::now();
        let result = match *step {
            Step::Boolean(a, b, op) => {
                let (first, second) = (pick(a), pick(b));
                let op = boolean_op(op);
                let result = required(
                    &label,
                    support::under(&STRICT, || first.boolean_region(&second, op)),
                )?
                .into_certified();
                for point in &points {
                    let (Some(left), Some(right), actual) = (
                        inside(&first, point)?,
                        inside(&second, point)?,
                        inside(&result, point)?,
                    ) else {
                        continue;
                    };
                    let expected = match op {
                        BooleanOp::Union => left || right,
                        BooleanOp::Intersection => left && right,
                        BooleanOp::Difference => left && !right,
                        BooleanOp::Xor => left != right,
                    };
                    prop_assert_eq!(
                        actual,
                        Some(expected),
                        "{}: membership at {:?}",
                        label,
                        point
                    );
                }
                result
            }
            Step::Offset(a, distance, style) => {
                let source = pick(a);
                let identity = distance == 0 || source.is_empty();
                let distance = fraction(distance, 4);
                let style = match style {
                    0 => OffsetCornerStyle2::Round,
                    1 => OffsetCornerStyle2::Bevel,
                    _ => OffsetCornerStyle2::Miter { limit: integer(4) },
                };
                let outward = real_order(&distance, &Real::zero()).is_gt();
                let result = required(
                    &label,
                    support::under(&STRICT, || source.offset(distance, &style)),
                )?
                .into_certified();
                if identity {
                    let difference = required(
                        &label,
                        support::under(&STRICT, || result.boolean_region(&source, BooleanOp::Xor)),
                    )?
                    .into_certified();
                    prop_assert!(
                        difference.is_empty(),
                        "{}: identity offset changed the set",
                        label
                    );
                    assert_round_trip(&label, &result)?;
                    continue;
                }
                // Dilation contains the source and erosion is contained in it.
                for point in &points {
                    let (Some(before), Some(after)) =
                        (inside(&source, point)?, inside(&result, point)?)
                    else {
                        continue;
                    };
                    if outward {
                        prop_assert!(!before || after, "{}: dilation lost {:?}", label, point);
                    } else {
                        prop_assert!(!after || before, "{}: erosion gained {:?}", label, point);
                    }
                }
                result
            }
            Step::Fillet(a, vertex)
            | Step::FilletOutsideTrim(a, vertex)
            | Step::Chamfer(a, vertex) => {
                let source = pick(a);
                let count = first_loop_vertex_count(&source);
                if count == 0 {
                    prop_assert!(
                        !matches!(step, Step::FilletOutsideTrim(..)),
                        "{}: missing corner",
                        label
                    );
                    continue;
                }
                let vertex = usize::from(vertex) % count;
                let solutions = if matches!(step, Step::Fillet(..) | Step::FilletOutsideTrim(..)) {
                    support::under(&STRICT, || {
                        source.fillet_loop_vertex(
                            0,
                            vertex,
                            &CurveFillet2::new(fraction(1, 4)),
                            CurveCornerMode2::TrimOnly,
                        )
                    })
                } else {
                    support::under(&STRICT, || {
                        source.chamfer_loop_vertex_by_setbacks(
                            0,
                            vertex,
                            fraction(1, 4),
                            fraction(1, 4),
                            CurveCornerMode2::TrimOnly,
                        )
                    })
                };
                let solutions = required(&label, solutions)?.into_certified();
                if matches!(step, Step::FilletOutsideTrim(..)) {
                    prop_assert!(
                        matches!(
                            solutions,
                            CurveCornerSolutions2::NoSolution(
                                CurveCornerNoSolution2::OutsideTrimDomain
                            )
                        ),
                        "{}: expected a fillet outside the trim domain",
                        label
                    );
                    continue;
                }
                if matches!(solutions, CurveCornerSolutions2::NoSolution(_)) {
                    continue;
                }
                let result = solutions
                    .into_solutions()
                    .into_iter()
                    .next()
                    .expect("nonempty corner candidates");
                // This limit monitors these fixtures. A small fillet radius
                // alone gives no uniform locality bound at acute corners.
                let mut changed = 0;
                let mut compared = 0;
                for point in &points {
                    let (Some(before), Some(after)) =
                        (inside(&source, point)?, inside(&result, point)?)
                    else {
                        continue;
                    };
                    compared += 1;
                    changed += usize::from(before != after);
                }
                prop_assert!(
                    changed <= 2,
                    "{}: {} of {} samples changed",
                    label,
                    changed,
                    compared
                );
                result
            }
            Step::Translate(a, x, y) => {
                let source = pick(a);
                let (dx, dy) = (fraction(x, 2), fraction(y, 2));
                let result = required(
                    &label,
                    support::under(&STRICT, || {
                        source.transform_affine(
                            &Real::one(),
                            &Real::zero(),
                            &Real::zero(),
                            &Real::one(),
                            &dx,
                            &dy,
                        )
                    }),
                )?
                .into_certified();
                for point in &points {
                    let (x, y) = point
                        .coordinates()
                        .map(|p| (p.x().clone(), p.y().clone()))
                        .unwrap();
                    let moved = CurvePoint2::from(Point2::new(&x + &dx, &y + &dy));
                    let before = inside(&source, point)?;
                    let after = inside(&result, &moved)?;
                    prop_assert_eq!(before, after, "{}: translation moved membership", label);
                }
                result
            }
            Step::Similarity(a, turns, scale, mirror) => {
                let source = pick(a);
                let scale = match scale {
                    0 => integer(1),
                    1 => fraction(3, 2),
                    _ => integer(2),
                };
                let (cos, sin) = match turns % 4 {
                    0 => (1, 0),
                    1 => (0, 1),
                    2 => (-1, 0),
                    _ => (0, -1),
                };
                // [m00 m01; m10 m11] = scale * R(turns) * diag(mirror ? -1 : 1, 1).
                let flip = if mirror { -1 } else { 1 };
                let m00 = &scale * integer(cos * flip);
                let m01 = &scale * integer(-sin);
                let m10 = &scale * integer(sin * flip);
                let m11 = &scale * integer(cos);
                let result = required(
                    &label,
                    support::under(&STRICT, || {
                        source.transform_affine(
                            &m00,
                            &m01,
                            &m10,
                            &m11,
                            &Real::zero(),
                            &Real::zero(),
                        )
                    }),
                )?
                .into_certified();
                for point in &points {
                    let (x, y) = point
                        .coordinates()
                        .map(|p| (p.x().clone(), p.y().clone()))
                        .unwrap();
                    let mapped = CurvePoint2::from(Point2::new(
                        &m00 * &x + &m01 * &y,
                        &m10 * &x + &m11 * &y,
                    ));
                    let before = inside(&source, point)?;
                    let after = inside(&result, &mapped)?;
                    prop_assert_eq!(before, after, "{}: similarity moved membership", label);
                }
                result
            }
        };
        let operated = started.elapsed();
        assert_round_trip(&label, &result)?;
        if std::env::var_os("HYPERCURVE_COMPOSED_WORKLOAD_TRACE").is_some() {
            eprintln!(
                "TRACE {label}: operation+oracle {operated:?}, total {:?}, loops {}",
                started.elapsed(),
                result.boundary_loops().len()
            );
        }
        pool.push(result);
    }
    Ok(pool)
}

/// Erode a chamfered circular-arc corner with round joins.
///
/// The chamfer's cut vertex lies on a retained rational circular arc with
/// coordinates in a quadratic field. The offset's band connectors pass
/// through that vertex. They are split at the retained vertex itself, so the
/// Boolean sees the same point the region boundary uses rather than a
/// recomputed connector crossing whose equality it could not certify.
#[test]
fn chamfered_conic_inward_round_offset_completes() {
    let seeds = [Seed {
        x: 0,
        y: 0,
        width: 10,
        height: 6,
        lower: 1,
        upper: 0,
        curvature: 3,
        weight: 1,
    }];
    let steps = [Step::Chamfer(0, 5), Step::Offset(1, -1, 0)];
    run_sequence(&seeds, &steps, false).unwrap();
}

/// Replay six deterministic cases plus persisted failures. A case count
/// supplied via `HYPERCURVE_COMPOSED_WORKLOAD_CASES` switches to random
/// exploration without persistence. Invalid counts fail at setup.
fn config() -> ProptestConfig {
    let requested = std::env::var("HYPERCURVE_COMPOSED_WORKLOAD_CASES")
        .ok()
        .map(|value| value.parse::<u32>().expect("case count"));
    ProptestConfig {
        cases: requested.unwrap_or(6),
        rng_seed: if requested.is_some() {
            proptest::test_runner::RngSeed::Random
        } else {
            proptest::test_runner::RngSeed::Fixed(0x68_79_70_65_72)
        },
        max_shrink_iters: 256,
        // Exploration runs report their minimal case; closed gaps become named
        // regression tests rather than replayed seeds in the regular suite.
        failure_persistence: if requested.is_some() {
            None
        } else {
            Some(Box::new(FileFailurePersistence::WithSource(
                "proptest-regressions",
            )))
        },
        ..ProptestConfig::default()
    }
}

proptest! {
    #![proptest_config(config())]

    /// Exercise three to five steps on two or three seeds and an optional
    /// nested region. The default seed and saved cases provide reproducible
    /// coverage. Set `HYPERCURVE_COMPOSED_WORKLOAD_CASES` to explore fresh inputs.
    #[test]
    fn composed_operation_sequences_satisfy_independent_oracles(
        seeds in prop::collection::vec(seed_strategy(), 2..=3),
        steps in prop::collection::vec(step_strategy(), 3..=5),
        nested in any::<bool>(),
    ) {
        exercise(&seeds, &steps, nested)?;
    }
}

/// The lower quadratic reaches (4, −1/2). Its other three edges bound the
/// positive-coordinate frame used to test transforms and identity offsets.
const LOWER_QUADRATIC: Seed = Seed {
    x: 0,
    y: 0,
    width: 8,
    height: 6,
    lower: 2,
    upper: 0,
    curvature: 1,
    weight: 1,
};

/// A grid restricted to the first three x columns misses this entire seed.
/// Translate by (4, 4), then reflect x and rotate a quarter turn at scale 3/2.
/// The map sends (x, y) to (−3(y + 4)/2, −3(x + 4)/2). Check both the
/// interior and the exact image of the lower span's midpoint.
#[test]
fn positive_quadrant_transforms_preserve_material_and_boundary() {
    let steps = [Step::Translate(0, 8, 8), Step::Similarity(1, 1, 1, true)];
    let pool = run_sequence(&[LOWER_QUADRATIC], &steps, false).unwrap();
    let image = &pool[2];
    assert_eq!(
        inside(image, &CurvePoint2::from(point(-12, -12))).unwrap(),
        Some(true)
    );
    let midpoint = CurvePoint2::from(Point2::new(fraction(-21, 4), integer(-12)));
    assert_eq!(inside(image, &midpoint).unwrap(), None);
}

/// Reconstruct an empty self-difference and reuse it as an operand. Zero
/// distance and offsets of empty geometry are checked without appending a
/// slot, as in the generated schedules. Both transforms must preserve empty.
#[test]
fn empty_result_and_identity_offsets_preserve_pool_selection() {
    let seeds = [LOWER_QUADRATIC];
    let steps = [
        Step::Boolean(0, 0, 2),
        Step::Offset(0, 0, 1),
        Step::Offset(1, 1, 0),
        Step::Translate(1, 2, -1),
        Step::Similarity(2, 1, 1, true),
        Step::Boolean(3, 0, 0),
    ];
    let pool = exercise(&seeds, &steps, false).unwrap();
    assert_eq!(pool.len(), 5);
    assert!(pool[1..=3].iter().all(CurveRegion2::is_empty));
    assert!(!pool[4].is_empty());
    assert!(
        support::under(&STRICT, || pool[4].boolean_region(&pool[0], BooleanOp::Xor))
            .unwrap()
            .into_certified()
            .is_empty()
    );
}

/// The two sides of one inward band are parallels of
/// the same source at opposite distances, whose squared incidence system
/// contains the source's own diagonal. The component filter must not spend
/// an exact subresultant chain to learn that.
#[test]
fn inward_bevel_band_of_a_quadratic_nurbs_seed_regularizes() {
    let region = seed_region(&Seed {
        x: -9,
        y: 4,
        width: 16,
        height: 15,
        lower: 2,
        upper: 7,
        curvature: 3,
        weight: 5,
    });
    let eroded = certified_region(|| region.offset(fraction(-1, 4), &OffsetCornerStyle2::Bevel));
    assert!(!eroded.is_empty());
    assert!(
        support::under(&STRICT, || eroded
            .boolean_region(&region, BooleanOp::Difference))
        .unwrap()
        .into_certified()
        .is_empty()
    );
}

/// Rebuilding an offset from its exported boundary and
/// comparing it with the original pairs carriers on the same analytic
/// parallels over nested ranges, which is the identity overlap.
#[test]
fn round_offset_of_a_nurbs_rational_seed_round_trips() {
    let region = seed_region(&Seed {
        x: -1,
        y: 3,
        width: 8,
        height: 12,
        lower: 7,
        upper: 5,
        curvature: 2,
        weight: 2,
    });
    let dilated = certified_region(|| region.offset(fraction(1, 2), &OffsetCornerStyle2::Round));
    assert!(!dilated.is_empty());
    assert_round_trip("round offset", &dilated).unwrap();
}

/// The nested frame and rectangle clip the arc seed in slot two. Union
/// with that subset must restore the seed, including the span above the
/// hole. The upper circle has center (13/2, −43/3) and radius 89/6.
/// Its left crossing of y = 0 is at (39 − 5√21)/6, between 5/2 and 3.
#[test]
fn arc_union_round_trips_after_irrational_cuts() {
    let seeds = [
        Seed {
            x: 4,
            y: 0,
            width: 10,
            height: 11,
            lower: 0,
            upper: 0,
            curvature: 1,
            weight: 1,
        },
        Seed {
            x: 0,
            y: 0,
            width: 8,
            height: 11,
            lower: 0,
            upper: 0,
            curvature: 1,
            weight: 1,
        },
        Seed {
            x: 0,
            y: -7,
            width: 13,
            height: 6,
            lower: 0,
            upper: 1,
            curvature: 3,
            weight: 1,
        },
    ];
    let steps = [
        Step::Boolean(10, 11, 1),
        Step::Boolean(14, 6, 1),
        Step::Boolean(2, 5, 0),
    ];
    let pool = run_sequence(&seeds, &steps, true).unwrap();
    let gap = CurvePoint2::from(point(5, 0));
    assert_eq!(inside(&pool[5], &gap).unwrap(), Some(false));
    assert_eq!(inside(&pool[6], &gap).unwrap(), Some(true));
    assert!(certified_region(|| pool[6].boolean_region(&pool[2], BooleanOp::Xor)).is_empty());
}

/// Intersect the same seed with its clipped subset. Above y = 0 the
/// nested region retains two caps, one on the island up to x = 4 and
/// one on the frame from x = 6 to x = 8. The lower edge of the first
/// cap starts at the irrational circle crossing between 5/2 and 3.
#[test]
fn arc_intersection_round_trips_after_irrational_cuts() {
    let seeds = [
        Seed {
            x: 4,
            y: 0,
            width: 10,
            height: 11,
            lower: 0,
            upper: 0,
            curvature: 1,
            weight: 1,
        },
        Seed {
            x: 0,
            y: 0,
            width: 8,
            height: 11,
            lower: 0,
            upper: 0,
            curvature: 1,
            weight: 1,
        },
        Seed {
            x: 0,
            y: -7,
            width: 13,
            height: 6,
            lower: 0,
            upper: 1,
            curvature: 3,
            weight: 1,
        },
    ];
    let steps = [
        Step::Boolean(10, 11, 1),
        Step::Boolean(14, 6, 1),
        Step::Boolean(2, 5, 1),
    ];
    let pool = run_sequence(&seeds, &steps, true).unwrap();
    let clipped = &pool[6];
    assert_eq!(clipped.boundary_loops().len(), 2);
    for (twice_x, expected) in [(5, Some(false)), (6, None), (10, Some(false)), (14, None)] {
        let probe = CurvePoint2::from(Point2::new(fraction(twice_x, 2), integer(0)));
        assert_eq!(inside(clipped, &probe).unwrap(), expected);
    }
    for twice_x in [7, 13] {
        let probe = CurvePoint2::from(Point2::new(fraction(twice_x, 2), fraction(1, 8)));
        assert_eq!(inside(clipped, &probe).unwrap(), Some(true));
    }
    assert!(certified_region(|| clipped.boolean_region(&pool[5], BooleanOp::Xor)).is_empty());
}

/// Test an arc cut at irrational points beside a conic cut
/// at selected algebraic points. Materializing the arc piece gave it
/// nested-surd controls, so a straight chord on x = 10 could not be located
/// against it. Irrational cuts now keep the source chart.
#[test]
fn conic_cut_at_algebraic_points_round_trips() {
    let seeds = [
        Seed {
            x: 4,
            y: 0,
            width: 10,
            height: 11,
            lower: 4,
            upper: 0,
            curvature: 1,
            weight: 1,
        },
        Seed {
            x: 0,
            y: -1,
            width: 10,
            height: 12,
            lower: 0,
            upper: 0,
            curvature: 1,
            weight: 1,
        },
        Seed {
            x: 0,
            y: -7,
            width: 11,
            height: 7,
            lower: 0,
            upper: 1,
            curvature: 1,
            weight: 1,
        },
    ];
    let steps = [
        Step::Boolean(10, 12, 1),
        Step::Boolean(14, 1, 1),
        Step::Boolean(2, 5, 1),
    ];
    run_sequence(&seeds, &steps, true).unwrap();
}

/// Round-erode the chamfered NURBS and B-spline seed.
/// A monotone chord/parallel contact search bisected toward
/// a retained algebraic endpoint that its side certificate placed strictly
/// off the chord, and never terminated. The search is now bounded and
/// reports uncertainty, and the pair completes through its general route.
#[test]
fn chamfered_spline_inward_round_offset_terminates() {
    let seeds = [
        Seed {
            x: 5,
            y: 1,
            width: 18,
            height: 6,
            lower: 7,
            upper: 6,
            curvature: 2,
            weight: 5,
        },
        Seed {
            x: 1,
            y: 5,
            width: 9,
            height: 7,
            lower: 2,
            upper: 5,
            curvature: 1,
            weight: 6,
        },
    ];
    let steps = [
        Step::Offset(14, 1, 0),
        Step::Chamfer(9, 4),
        Step::Offset(9, -2, 1),
        Step::Offset(8, -2, 0),
    ];
    run_sequence(&seeds, &steps, false).unwrap();
}

/// Pair a rational cubic and a clamped cubic with the original second seed.
/// The second operand keeps the recorded selectors on their original slots.
fn rational_cubic_seeds() -> [Seed; 2] {
    [
        Seed {
            x: -2,
            y: 1,
            width: 12,
            height: 14,
            lower: 5,
            upper: 6,
            curvature: 2,
            weight: 4,
        },
        Seed {
            x: -12,
            y: -9,
            width: 13,
            height: 13,
            lower: 2,
            upper: 4,
            curvature: 1,
            weight: 3,
        },
    ]
}

/// Replay the original chord-pair refinement case. The chamfer enters slot
/// two, but selector 12 wraps to zero. The round erosion uses the original
/// rational cubic and spline, independently of the chamfer.
#[test]
fn rational_cubic_chamfer_and_independent_round_erosion_round_trip() {
    let steps = [Step::Chamfer(8, 2), Step::Offset(12, -1, 0)];
    let pool = run_sequence(&rational_cubic_seeds(), &steps, false).unwrap();
    let witness = CurvePoint2::from(Point2::new(fraction(39, 4), fraction(59, 4)));
    assert_eq!(inside(&pool[3], &witness).unwrap(), None);
}

/// Erode the actual chamfer with bevel joins. The chord starts at (10, 59/4)
/// and runs up and left. The point 1/4 to its left is inside the chamfered
/// seed, but closer than 1/4 to the chord. It must leave the eroded set.
/// Eroding the original vertical edge would put it on the boundary instead.
#[test]
fn chamfered_rational_cubic_bevel_offset_round_trips() {
    let steps = [Step::Chamfer(0, 2), Step::Offset(2, -1, 1)];
    let pool = run_sequence(&rational_cubic_seeds(), &steps, false).unwrap();
    let witness = CurvePoint2::from(Point2::new(fraction(39, 4), fraction(59, 4)));
    assert_eq!(inside(&pool[2], &witness).unwrap(), Some(true));
    assert_eq!(inside(&pool[3], &witness).unwrap(), Some(false));
}

/// Unite the rectangle with the arc seed and its half-unit translation.
/// Rebuilding the union pairs a retained arc piece with a chord
/// from the other operand that ends exactly at the piece's endpoint. The
/// kernel re-derived that vertex as a selected root and could not order it
/// against the chord's own endpoint. A certified equal endpoint is owned.
#[test]
fn translated_arc_union_round_trips() {
    let seeds = [
        Seed {
            x: 0,
            y: 0,
            width: 13,
            height: 14,
            lower: 0,
            upper: 0,
            curvature: 1,
            weight: 1,
        },
        Seed {
            x: 0,
            y: 0,
            width: 16,
            height: 6,
            lower: 0,
            upper: 1,
            curvature: 1,
            weight: 1,
        },
    ];
    let steps = [
        Step::Translate(1, 0, 1),
        Step::Boolean(9, 0, 0),
        Step::Boolean(9, 3, 0),
        Step::Boolean(0, 0, 0),
        Step::Boolean(10, 8, 0),
    ];
    run_sequence(&seeds, &steps, false).unwrap();
}

/// Preserve all three seeds of the generated fillet schedule, including
/// the unused third region that determines the original slot arithmetic.
fn fillet_seeds() -> [Seed; 3] {
    [
        Seed {
            x: 3,
            y: -7,
            width: 10,
            height: 14,
            lower: 2,
            upper: 4,
            curvature: 1,
            weight: 4,
        },
        Seed {
            x: 0,
            y: -7,
            width: 19,
            height: 7,
            lower: 0,
            upper: 6,
            curvature: 1,
            weight: 1,
        },
        Seed {
            x: -6,
            y: -2,
            width: 17,
            height: 14,
            lower: 6,
            upper: 2,
            curvature: 3,
            weight: 6,
        },
    ]
}

/// Replay the self-union and the independent fillet of the second seed.
/// Its attempted refillet has no solution, leaving five slots. Selector
/// 13 then chooses the self-union in slot three. Dilate its single fillet.
#[test]
fn rejected_refillet_preserves_the_self_union_schedule() {
    let seeds = fillet_seeds();
    let steps = [
        Step::Boolean(12, 12, 0),
        Step::Fillet(13, 4),
        Step::FilletOutsideTrim(9, 6),
        Step::Fillet(13, 7),
        Step::Offset(5, 1, 0),
    ];
    run_sequence(&seeds, &steps, false).unwrap();
}

/// Round-trip a dilation of the union after three successive fillets.
/// Reconstruction must decide tangency between round joins and adjacent
/// parallels. Each fillet replaces one sharp vertex by two tangent joins.
#[test]
fn filleted_union_round_dilation_round_trips() {
    let steps = [
        Step::Boolean(0, 1, 0),
        Step::Fillet(3, 4),
        Step::Fillet(4, 6),
        Step::Fillet(5, 0),
        Step::Offset(6, 1, 0),
    ];
    let pool = run_sequence(&fillet_seeds(), &steps, false).unwrap();
    for pair in pool[3..=6].windows(2) {
        assert_eq!(
            first_loop_vertex_count(&pair[1]),
            first_loop_vertex_count(&pair[0]) + 1
        );
    }
    // Each seed contributes material the other lacks. The left side at
    // x = 0 also gains a strip of width 1/4 in the final dilation.
    for p in [point(1, -5), point(8, 5)] {
        assert_eq!(inside(&pool[7], &CurvePoint2::from(p)).unwrap(), Some(true));
    }
    let strip = CurvePoint2::from(Point2::new(fraction(-1, 8), integer(-4)));
    assert_eq!(inside(&pool[6], &strip).unwrap(), Some(false));
    assert_eq!(inside(&pool[7], &strip).unwrap(), Some(true));
}

/// Generated reproducer for a repeated inward round offset of a quadratic
/// seed. The second offset's band arrangement paired a chord with a parallel
/// from the other operand whose endpoint lies exactly on the chord. The
/// monotone kernel accepted only strictly opposite endpoint sides and
/// reported Boundary. That endpoint is now the certified unique contact.
#[test]
fn repeated_inward_round_offset_of_a_quadratic_seed_completes() {
    let seed = Seed {
        x: 0,
        y: 0,
        width: 8,
        height: 6,
        lower: 2,
        upper: 2,
        curvature: 1,
        weight: 1,
    };
    let region = seed_region(&seed);
    let once = certified_region(|| region.offset(fraction(-1, 4), &OffsetCornerStyle2::Round));
    let twice = certified_region(|| once.offset(fraction(-1, 4), &OffsetCornerStyle2::Round));
    assert!(!twice.is_empty());
    assert!(
        support::under(&STRICT, || twice
            .boolean_region(&once, BooleanOp::Difference))
        .unwrap()
        .into_certified()
        .is_empty()
    );
}

/// Two quarter erosions of a quadratic seed equal one
/// half erosion. Clipping their shared-parallel overlap compares a monotone
/// chord/parallel endpoint of the repeated offset with the equal algebraic
/// endpoint of the single offset. The squared incidence, with its conjugate
/// sheet excluded on the bracket, decides that equality exactly.
#[test]
fn repeated_round_erosion_composes_with_a_single_erosion() {
    let region = seed_region(&Seed {
        x: 0,
        y: 0,
        width: 8,
        height: 6,
        lower: 2,
        upper: 2,
        curvature: 1,
        weight: 1,
    });
    let quarter = |region: &CurveRegion2| {
        certified_region(|| region.offset(fraction(-1, 4), &OffsetCornerStyle2::Round))
    };
    let twice = quarter(&quarter(&region));
    assert!(!twice.is_empty());
    let half = certified_region(|| region.offset(fraction(-1, 2), &OffsetCornerStyle2::Round));
    assert!(
        support::under(&STRICT, || twice.boolean_region(&half, BooleanOp::Xor))
            .unwrap()
            .into_certified()
            .is_empty()
    );
}

/// Erode the fillet of the second seed in slot four. The chamfer and two
/// other fillets are independent edits in the nested pool.
/// Band regularization asks whether a round-join arc meets an
/// adjacent chord only at their shared endpoint. Two exact reductions keep it
/// off coordinate materialization. The chord/parallel circle incidence is
/// replayed in its recursive field, and a derived join point
/// `C + a (P - C) + T`, whose source `P` is the circle center `C` displaced by
/// an exact vector, compares on an axis through the center's own order.
#[test]
fn chamfered_filleted_pool_inward_miter_offset_completes() {
    let seeds = [
        Seed {
            x: 2,
            y: -4,
            width: 9,
            height: 14,
            lower: 2,
            upper: 4,
            curvature: 2,
            weight: 2,
        },
        Seed {
            x: -8,
            y: -11,
            width: 9,
            height: 14,
            lower: 3,
            upper: 2,
            curvature: 1,
            weight: 6,
        },
    ];
    let steps = [
        Step::Chamfer(13, 3),
        Step::Fillet(13, 5),
        Step::Fillet(5, 1),
        Step::Fillet(0, 4),
        Step::Offset(4, -2, 2),
    ];
    run_sequence(&seeds, &steps, true).unwrap();
}

/// A union whose contacts are coordinate-represented algebraic points must
/// round-trip after an identity map and after a pure translation. Translating
/// such a contact previously dropped its represented coordinates, leaving
/// later equality against another carrier's contact unsupported.
#[test]
fn translated_union_with_algebraic_contacts_round_trips() {
    let seeds = [
        Seed {
            x: 1,
            y: 0,
            width: 8,
            height: 9,
            lower: 0,
            upper: 1,
            curvature: 2,
            weight: 1,
        },
        Seed {
            x: -10,
            y: -7,
            width: 14,
            height: 6,
            lower: 0,
            upper: 5,
            curvature: 3,
            weight: 1,
        },
    ];
    let union = certified_region(|| {
        seed_region(&seeds[0]).boolean_region(&seed_region(&seeds[1]), BooleanOp::Union)
    });
    assert!(!union.is_empty());
    assert_round_trip("union", &union).unwrap();
    for (label, tx) in [("identity", Real::zero()), ("shifted", fraction(1, 2))] {
        let moved = certified_region(|| {
            union.transform_affine(
                &Real::one(),
                &Real::zero(),
                &Real::zero(),
                &Real::one(),
                &tx,
                &Real::zero(),
            )
        });
        assert!(!moved.is_empty());
        assert_round_trip(label, &moved).unwrap();
    }
}

/// A round dilation of a chamfered quadratic joins the chamfer chord's offset
/// with an arc framed by the chord normal. Reconstructing the result asks
/// that arc to meet a nonadjacent parallel, which needs the chord's exact
/// unit normal. With one exact endpoint and one rational-map endpoint, the
/// direction and speed are represented in the single source field instead of
/// through a resultant of two independent coordinate roots.
#[test]
fn chamfered_quadratic_round_dilation_round_trips() {
    let seeds = [LOWER_QUADRATIC];
    let steps = [Step::Chamfer(0, 1), Step::Offset(1, 1, 0)];
    run_sequence(&seeds, &steps, false).unwrap();
}

/// Exercise the clamped cubic B-spline explicitly. Its bottom span has
/// `y = -3t(1-t)` and `x = 8t`. The horizontal tangent at the midpoint
/// moves down from -3/4 to -1 under the round dilation.
#[test]
fn chamfered_spline_round_dilation_round_trips() {
    let seeds = [Seed {
        x: 0,
        y: 0,
        width: 8,
        height: 6,
        lower: 6,
        upper: 0,
        curvature: 1,
        weight: 1,
    }];
    let steps = [Step::Chamfer(0, 1), Step::Offset(1, 1, 0)];
    let pool = run_sequence(&seeds, &steps, false).unwrap();
    let bottom = CurvePoint2::from(point(4, -1));
    assert_eq!(inside(&pool[1], &bottom).unwrap(), Some(false));
    assert_eq!(inside(&pool[2], &bottom).unwrap(), None);
}

/// Revisit a tangent junction of the weighted cubic NURBS fillet.
/// The second trim-only request must decide that its candidates lie
/// outside the trim domain despite the repeated diagonal incidence.
#[test]
fn refilleted_weighted_spline_corner_completes() {
    let seeds = [Seed {
        x: 6,
        y: -3,
        width: 18,
        height: 9,
        lower: 7,
        upper: 7,
        curvature: 3,
        weight: 2,
    }];
    let steps = [Step::Fillet(0, 5), Step::FilletOutsideTrim(1, 6)];
    run_sequence(&seeds, &steps, false).unwrap();
}

/// Repeat an inward miter offset of a cubic B-spline and weight-4/3 rational
/// quadratic. The second band compares a recursive projective parameter with
/// the same endpoint in another representation. The regression exercises
/// promotion when the bounded field replay declines the equality proof.
#[test]
#[ignore = "open: scalar promotion of a recursive projective parameter in repeated miter offset"]
fn repeated_inward_miter_offset_of_a_weighted_quadratic_completes() {
    let seeds = [Seed {
        x: -12,
        y: 8,
        width: 17,
        height: 6,
        lower: 6,
        upper: 4,
        curvature: 1,
        weight: 4,
    }];
    let steps = [Step::Offset(0, -1, 2), Step::Offset(1, -1, 2)];
    run_sequence(&seeds, &steps, false).unwrap();
}

/// Round-dilate a miter dilation of a chamfered NURBS and quadratic region.
///
/// The second offset selects a square-free rational fiber of degree 320 on
/// an algebraic subrange of one source curve. Sturm isolation of that fiber
/// previously stalled. Bernstein subdivision can clip the unit interval
/// to the subrange before isolating the selected roots.
#[test]
fn chamfered_nurbs_quadratic_miter_then_round_offset_completes() {
    let seeds = [Seed {
        x: 4,
        y: 11,
        width: 9,
        height: 10,
        lower: 7,
        upper: 2,
        curvature: 1,
        weight: 2,
    }];
    let steps = [
        Step::Chamfer(0, 2),
        Step::Offset(1, 1, 2),
        Step::Offset(2, 1, 0),
    ];
    run_sequence(&seeds, &steps, false).unwrap();
}

/// Miter-erode the bevel erosion of a quadratic and NURBS seed.
///
/// Band connectors meet the second offset's trimmed curves exactly at their
/// retained endpoints. The Boolean recomputes each meeting as a connector and
/// parallel-curve intersection, then must prove it equals the degree-14 native
/// endpoint parameter. Bounded remainder replays over the recursive tower now
/// decline instead of running for hours, and the complete promotion decides
/// equality, but six such promotions still take over a minute. Retaining the
/// endpoint identity in the pair kernel would remove the equality proofs.
#[test]
#[ignore = "endpoint identity: six recursive promotions take over a minute"]
fn beveled_rational_seed_double_inward_offset_completes() {
    let seeds = [Seed {
        x: -5,
        y: 7,
        width: 20,
        height: 9,
        lower: 2,
        upper: 7,
        curvature: 1,
        weight: 1,
    }];
    let steps = [Step::Offset(0, -1, 1), Step::Offset(1, -2, 2)];
    run_sequence(&seeds, &steps, false).unwrap();
}

/// Round-trip the union and XOR, then independently chamfer and fillet
/// the second seed. The miter dilation consumes its fillet in slot six.
///
/// Rebuilding the exported paths regularizes them from scratch. An exported
/// round join, a selected circle centered on an earlier parallel, is tangent
/// to the following parallel at their shared endpoint, so the incidence of
/// that adjacent pair has a repeated diagonal root. Its deflated residual,
/// certified nonzero at the diagonal, is isolated instead together with the
/// simple diagonal root. Isolating the full incidence took over twenty
/// minutes.
#[test]
fn filleted_chamfered_boolean_miter_offset_round_trips() {
    let seeds = [
        Seed {
            x: 6,
            y: -5,
            width: 19,
            height: 12,
            lower: 0,
            upper: 4,
            curvature: 1,
            weight: 3,
        },
        Seed {
            x: 0,
            y: -2,
            width: 13,
            height: 6,
            lower: 4,
            upper: 4,
            curvature: 3,
            weight: 2,
        },
        Seed {
            x: -8,
            y: -9,
            width: 9,
            height: 9,
            lower: 6,
            upper: 6,
            curvature: 2,
            weight: 6,
        },
    ];
    let steps = [
        Step::Boolean(7, 14, 0),
        Step::Boolean(5, 3, 3),
        Step::Chamfer(11, 7),
        Step::Fillet(13, 2),
        Step::Offset(13, 1, 2),
    ];
    run_sequence(&seeds, &steps, false).unwrap();
}

/// Apply round then miter erosions to a chamfered quadratic and cubic Bézier loop.
///
/// The miter offset's band Boolean pairs a band connector chord with a
/// parallel of the same source at the opposite distance. The connector's
/// line meets both parallel sheets at the source vertex, so the
/// sheet-symmetric squared incidence has a double root there and local
/// Bernstein isolation over the depth-three tower subdivides without
/// separating it. The connector's endpoint parameter is not an element of
/// the incidence field, so the endpoint-root deflation cannot remove it.
#[test]
#[ignore = "open: opposite-sheet double root in a chord/parallel band incidence"]
fn chamfered_conic_round_then_miter_inward_offset_completes() {
    let seeds = [Seed {
        x: -1,
        y: 10,
        width: 9,
        height: 10,
        lower: 2,
        upper: 3,
        curvature: 2,
        weight: 6,
    }];
    let steps = [
        Step::Chamfer(0, 5),
        Step::Offset(1, -1, 0),
        Step::Offset(2, -2, 2),
    ];
    run_sequence(&seeds, &steps, false).unwrap();
}

/// Feed each quarter-unit offset to the next, eroding, dilating and eroding again.
fn miter_bevel_bevel_offsets(seed: Seed) -> Result<(), TestCaseError> {
    let steps = [
        Step::Offset(0, -1, 2),
        Step::Offset(1, 1, 1),
        Step::Offset(2, -1, 1),
    ];
    run_sequence(&[seed], &steps, false).map(|_| ())
}

/// Apply miter, bevel and bevel offsets to a cubic and quadratic Bézier loop.
/// The final band Boolean classifies a chord sample against a
/// band whose parallel sides are two left-normal offsets of one base chord.
/// Treating one sibling offset as the base certified the two sides collinear,
/// put the sample on the boundary and blocked the offset. The separation is
/// now the difference of their displacements.
#[test]
#[ignore = "slow: about a minute in the final bevel offset"]
fn polynomial_cubic_quadratic_miter_bevel_bevel_offsets_complete() {
    miter_bevel_bevel_offsets(Seed {
        x: 5,
        y: -10,
        width: 8,
        height: 9,
        lower: 3,
        upper: 2,
        curvature: 3,
        weight: 5,
    })
    .unwrap();
}

/// Repeat the three offsets on a wider B-spline and NURBS loop.
/// The final band Boolean's chord-pair side test signs a two-radical dense
/// expression through a Sturm-based tensor image without completing.
#[test]
#[ignore = "open: chord-pair side test of a correlated pair point in a bevel band"]
fn wide_spline_nurbs_miter_bevel_bevel_offsets_complete() {
    miter_bevel_bevel_offsets(Seed {
        x: -2,
        y: 2,
        width: 19,
        height: 8,
        lower: 6,
        upper: 7,
        curvature: 2,
        weight: 5,
    })
    .unwrap();
}

/// Translating a twice round-eroded conic seed. The second erosion's band
/// connectors end at chord-pair points whose defining supports have
/// procedural parallel endpoints. Transforming such a pair point must keep
/// the retained similarity, which those endpoints require, rather than
/// asking for an affine coordinate image that is unsupported.
#[test]
fn twice_round_eroded_conic_translates() {
    let seeds = [Seed {
        x: 0,
        y: 0,
        width: 8,
        height: 6,
        lower: 0,
        upper: 2,
        curvature: 1,
        weight: 1,
    }];
    let steps = [
        Step::Offset(0, -1, 0),
        Step::Offset(1, -1, 0),
        Step::Translate(2, 0, 1),
    ];
    run_sequence(&seeds, &steps, false).unwrap();
}

/// A bevel dilation of a chamfered circular-arc seed round-trips
/// through boundary export. The offset retained chords between rational
/// points, which reimport publishes as native lines, so the rebuilt region
/// differed only in that representation. Without identity, the Xor met a
/// materialized offset curve at a shared vertex held in another form. The
/// identical-operand Boolean now treats both line representations as equal.
#[test]
fn chamfered_conic_bevel_dilation_round_trips() {
    let seeds = [Seed {
        x: 0,
        y: 0,
        width: 10,
        height: 6,
        lower: 0,
        upper: 1,
        curvature: 3,
        weight: 1,
    }];
    let steps = [Step::Chamfer(0, 3), Step::Offset(1, 1, 1)];
    run_sequence(&seeds, &steps, false).unwrap();
}

/// Subtract a fillet from its chamfered NURBS and rational cubic source.
///
/// The fillet arc touches the other operand's untrimmed chamfer chord at a
/// point inside that chord. The arc's authored neighbor shares the chord's
/// retained support and meets the circle only at their shared endpoint, so
/// the pair has exactly that one contact. Recovering it through
/// recursive-field signs and dense tensor-image resultants did not complete.
#[test]
fn chamfered_nurbs_rational_cubic_minus_its_fillet_completes() {
    let seeds = [Seed {
        x: -5,
        y: 1,
        width: 11,
        height: 8,
        lower: 7,
        upper: 5,
        curvature: 1,
        weight: 4,
    }];
    let steps = [
        Step::Chamfer(0, 2),
        Step::Fillet(1, 3),
        Step::Boolean(1, 2, 2),
    ];
    run_sequence(&seeds, &steps, false).unwrap();
}

/// Miter-dilate the XOR of a rational cubic and quadratic seed with the
/// nested island/hole region. Regularizing the offset boundary walk isolates
/// a degree-14 squared chord/parallel enumerator over a recursive tower for
/// a band connector that starts on the opposite parallel sheet. The incidence
/// parts are coprime, so no common sheet root explains the stall, and local
/// Bernstein subdivision does not complete.
#[test]
#[ignore = "open: degree-14 recursive chord/parallel enumerator in a miter offset"]
fn nested_xor_miter_dilation_completes() {
    let seeds = [Seed {
        x: -11,
        y: -5,
        width: 9,
        height: 10,
        lower: 5,
        upper: 2,
        curvature: 2,
        weight: 1,
    }];
    let steps = [Step::Boolean(0, 1, 3), Step::Offset(2, 1, 2)];
    run_sequence(&seeds, &steps, true).unwrap();
}

/// Miter-dilate the union of a rational cubic and conic seed with a
/// fillet of another seed. At the offset of a fillet's tangent junction an
/// offset chord is tangent to the adjacent parallel. Regularization no longer
/// orders that two-edge vertex, so the offset completes, but the boundary
/// round trip still certifies the adjacent tangent chord/parallel pair
/// through recursive point promotion. Monotonicity cannot
/// succeed where the relation vanishes at the shared endpoint, and the
/// junction's construction tangency is not carried into reconstruction.
#[test]
#[ignore = "open: adjacent tangent chord/parallel junction in boundary reconstruction"]
fn filleted_union_miter_dilation_completes() {
    let seeds = [
        Seed {
            x: 0,
            y: -5,
            width: 8,
            height: 6,
            lower: 1,
            upper: 0,
            curvature: 1,
            weight: 1,
        },
        Seed {
            x: -5,
            y: -5,
            width: 11,
            height: 15,
            lower: 5,
            upper: 4,
            curvature: 3,
            weight: 2,
        },
    ];
    let steps = [
        Step::Fillet(6, 1),
        Step::Boolean(10, 5, 0),
        Step::Offset(3, 2, 2),
    ];
    run_sequence(&seeds, &steps, false).unwrap();
}

/// Miter-erode the ring left by XOR of a polynomial and rational cubic seed
/// with its own inward miter offset. The second offset's band arrangement
/// projects a chord/parallel incidence over the first offset's recursive
/// fields through dense tensor resultants without completing. This is the
/// repeated-miter class of `repeated_inward_miter_offset_of_a_weighted_quadratic_completes`.
#[test]
#[ignore = "open: repeated miter chord/parallel projection over recursive fields"]
fn miter_eroded_ring_miter_erosion_completes() {
    let seeds = [Seed {
        x: -6,
        y: -5,
        width: 13,
        height: 10,
        lower: 3,
        upper: 5,
        curvature: 2,
        weight: 4,
    }];
    let steps = [
        Step::Offset(0, -2, 2),
        Step::Boolean(1, 0, 3),
        Step::Offset(2, -1, 2),
    ];
    // The last erosion can remove material as thin as its diameter.
    let pool = exercise(&seeds, &steps, false).unwrap();
    assert_eq!(pool.len(), 4);
    assert!(!pool[1].is_empty() && !pool[2].is_empty());
}

/// Miter-erode the fillet of the second seed. Its XOR with the nested
/// operand enters slot five, leaving the fillet in slot four. The
/// erosion's band arrangement isolates a selected-fiber equation of degree
/// 40 over a degree-14 algebraic parameter. The incidence polynomial is
/// square-free over the rationals and the diagonal is not a root, yet the
/// bounded Bernstein accelerator exhausts its 32 subdivision levels at the
/// selected parameter, and the complete local Sturm sequence of that size
/// did not finish within ten minutes.
#[test]
#[ignore = "open: degree-40 selected fiber over a degree-14 field needs a cheaper complete isolator"]
fn filleted_boolean_miter_erosion_completes() {
    let seeds = [
        Seed {
            x: 7,
            y: -7,
            width: 14,
            height: 16,
            lower: 3,
            upper: 1,
            curvature: 3,
            weight: 4,
        },
        Seed {
            x: 2,
            y: 3,
            width: 19,
            height: 13,
            lower: 7,
            upper: 5,
            curvature: 3,
            weight: 2,
        },
    ];
    run_sequence(
        &seeds,
        &[
            Step::Similarity(1, 3, 1, true),
            Step::Fillet(5, 2),
            Step::Boolean(4, 12, 3),
            Step::Offset(4, -1, 2),
        ],
        true,
    )
    .unwrap();
}

/// Bevel and round dilations by 1/4 followed by a round erosion by 1/2.
/// The net zero offset returns seed pieces as zero-distance parallels,
/// trimmed at irrational source parameters where an adjacent bevel offset
/// line meets them, so each side names the shared corner by its own nested
/// radical expression. Reconstruction maps that corner onto the line, and
/// the exact iterated square-root tower sign decides the resulting zero
/// that bounded refinement cannot.
#[test]
fn bevel_round_dilations_then_round_erosion_reconstructs() {
    let seeds = [
        Seed {
            x: 0,
            y: 0,
            width: 8,
            height: 6,
            lower: 2,
            upper: 0,
            curvature: 1,
            weight: 1,
        },
        Seed {
            x: 0,
            y: 0,
            width: 8,
            height: 6,
            lower: 0,
            upper: 0,
            curvature: 1,
            weight: 1,
        },
    ];
    run_sequence(
        &seeds,
        &[
            Step::Offset(0, 1, 1),
            Step::Offset(11, 1, 0),
            Step::Offset(3, -2, 0),
        ],
        false,
    )
    .unwrap();
}

/// A nested pool, two Booleans and two round erosions by 1/2. The second
/// erosion compares offset-of-offset corners whose coordinates combine more
/// than six distinct square roots. The iterated square-root tower sign
/// decides their equality once it admits that many generators. The sequence
/// takes about seventy-five seconds.
#[test]
#[ignore = "slow: two round erosions after Booleans take about seventy-five seconds"]
fn booleans_then_double_round_erosion_completes() {
    let seeds = [
        Seed {
            x: 0,
            y: 0,
            width: 8,
            height: 6,
            lower: 0,
            upper: 0,
            curvature: 1,
            weight: 1,
        },
        Seed {
            x: -6,
            y: -2,
            width: 16,
            height: 6,
            lower: 0,
            upper: 1,
            curvature: 1,
            weight: 1,
        },
        Seed {
            x: 0,
            y: 0,
            width: 8,
            height: 6,
            lower: 0,
            upper: 0,
            curvature: 1,
            weight: 1,
        },
    ];
    run_sequence(
        &seeds,
        &[
            Step::Boolean(0, 0, 0),
            Step::Boolean(8, 1, 1),
            Step::Offset(5, -2, 0),
            Step::Offset(6, -2, 0),
        ],
        true,
    )
    .unwrap();
}

/// Preserve both seeds and the original selectors. Adding the nested
/// region puts selector 13 on slot one and then 15 on the new slot three.
fn nurbs_erosion_schedule() -> ([Seed; 2], [Step; 2]) {
    let seeds = [
        Seed {
            x: 2,
            y: -7,
            width: 16,
            height: 7,
            lower: 6,
            upper: 5,
            curvature: 2,
            weight: 6,
        },
        Seed {
            x: 3,
            y: -2,
            width: 14,
            height: 10,
            lower: 7,
            upper: 7,
            curvature: 3,
            weight: 4,
        },
    ];
    (seeds, [Step::Offset(13, -2, 1), Step::Offset(15, -2, 0)])
}

/// Check the operand without paying for the two erosions. At t = 1/2
/// the interior controls carry 4/5 of the total weight. Both cubic
/// NURBS rise or fall by 12/5 at x = 10.
#[test]
fn bevel_then_round_erosion_selects_the_weight_four_thirds_nurbs() {
    let (seeds, steps) = nurbs_erosion_schedule();
    let [Step::Offset(first, -2, 1), Step::Offset(second, -2, 0)] = steps else {
        panic!("expected bevel and round half-unit erosions");
    };
    let pool = exercise(&seeds, &[], true).unwrap();
    assert_eq!(first % pool.len(), 1);
    assert_eq!(second % (pool.len() + 1), pool.len());
    let seed = &seeds[1];
    assert_eq!((seed.lower, seed.upper, seed.weight), (7, 7, 4));
    for numerator in [-22, 52] {
        let midpoint = CurvePoint2::from(Point2::new(integer(10), fraction(numerator, 5)));
        assert_eq!(inside(&pool[1], &midpoint).unwrap(), None);
    }
}

/// Apply two half-unit erosions to the second seed, first bevel then round.
/// The second offset refines recursive projective parameters whose defining
/// signs square dense two-root tensor expressions in a recursive quadratic
/// tower. A historical run exceeded forty minutes.
#[test]
#[ignore = "open: recursive quadratic tower signs of a twice-eroded NURBS pair are too slow"]
fn bevel_then_round_erosion_of_a_weight_four_thirds_nurbs_completes() {
    let (seeds, steps) = nurbs_erosion_schedule();
    run_sequence(&seeds, &steps, true).unwrap();
}

/// The unit disk scaled by 2 along x is dilated by 1/2, a nonrational
/// ellipse offset. It is cut by `x <= 1`, the corner where the cut starts is
/// chamfered with setbacks 1/8, and the result is closed by a round dilation
/// and erosion of 1/16. Every stage is convex, so the closing returns the
/// chamfered region exactly.
///
/// The erosion's bands meet at the chamfer's junctions with the ellipse
/// offset. There the cancelled displacement of the dilated chamfer edge and
/// the circular join produce one normal connector from different endpoint
/// representations. Until they shared that identity, one tangent-cross sign
/// ran for more than an hour. The closing now takes about four minutes in
/// release mode.
#[test]
#[ignore = "slow: closing the chamfered ellipse offset takes about four minutes in release mode"]
fn chamfered_ellipse_offset_closing_returns_the_input() {
    use hypercurve::{Axis2, CurveFamily2};

    let circle = CurvePath2::try_new(vec![
        Curve2::try_from(
            CircularArc2::try_from_center(point(1, 0), point(-1, 0), point(0, 0), false).unwrap(),
        )
        .unwrap(),
        Curve2::try_from(
            CircularArc2::try_from_center(point(-1, 0), point(1, 0), point(0, 0), false).unwrap(),
        )
        .unwrap(),
    ])
    .unwrap();
    let disk = certified_region(|| {
        CurveRegion2::try_from_boundary_paths(std::slice::from_ref(&circle), FillRule::NonZero)
    });
    let ellipse = certified_region(|| {
        disk.transform_affine(
            &integer(2),
            &Real::zero(),
            &Real::zero(),
            &Real::one(),
            &Real::zero(),
            &Real::zero(),
        )
    });
    let round = OffsetCornerStyle2::Round;
    let dilated = certified_region(|| ellipse.offset(fraction(1, 2), &round));
    let half_plane = CurvePath2::try_new(
        [(-10, -10), (1, -10), (1, 10), (-10, 10)]
            .iter()
            .zip([(1, -10), (1, 10), (-10, 10), (-10, -10)])
            .map(|(&(x0, y0), (x1, y1))| {
                Curve2::try_from(LineSeg2::try_new(point(x0, y0), point(x1, y1)).unwrap()).unwrap()
            })
            .collect(),
    )
    .unwrap();
    let half_plane = certified_region(|| {
        CurveRegion2::try_from_boundary_paths(std::slice::from_ref(&half_plane), FillRule::NonZero)
    });
    let cut = certified_region(|| dilated.boolean_region(&half_plane, BooleanOp::Intersection));

    // The cut is the only line whose endpoints both lie on x = 1.
    let on_cut = |q: &CurvePoint2| {
        support::under(&STRICT, || {
            q.compare_coordinate(&CurvePoint2::from(point(1, 0)), Axis2::X)
        })
        .unwrap()
        .into_certified()
            == std::cmp::Ordering::Equal
    };
    let curves = cut.boundary_loops()[0].curves().unwrap();
    let cut_lines: Vec<usize> = curves
        .iter()
        .enumerate()
        .filter(|(_, curve)| {
            curve.family() == CurveFamily2::Line && on_cut(&curve.start()) && on_cut(&curve.end())
        })
        .map(|(index, _)| index)
        .collect();
    assert_eq!(cut_lines.len(), 1, "one cut line");
    let chamfered = match support::under(&STRICT, || {
        cut.chamfer_loop_vertex_by_setbacks(
            0,
            cut_lines[0],
            fraction(1, 8),
            fraction(1, 8),
            CurveCornerMode2::TrimOnly,
        )
    })
    .unwrap()
    .into_certified()
    {
        CurveCornerSolutions2::Unique(region) => region,
        other => panic!("chamfer: {} solutions", other.solutions().len()),
    };

    let closed = certified_region(|| {
        chamfered
            .offset(fraction(1, 16), &round)?
            .offset(fraction(-1, 16), &round)
    });
    assert!(
        certified_region(|| closed.boolean_region(&chamfered, BooleanOp::Xor)).is_empty(),
        "the closing of a convex region is the region"
    );
}
