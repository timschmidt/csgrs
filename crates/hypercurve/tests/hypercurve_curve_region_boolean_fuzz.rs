//! Exact region Booleans on generated and retained hard cases.
//!
//! The family matrices check contacts and regularized filled sets. Generated
//! inputs also supply exact vertical sections independent of the arrangement.
//! Batch and immediate results share geometry code, so their agreement alone
//! cannot establish correct set membership.
#[path = "support/boolean_membership.rs"]
mod boolean_membership;
use boolean_membership::expected_locations;
#[path = "support/boolean_results.rs"]
mod boolean_results;
use boolean_results::{BOOLEAN_OPERATIONS, check_locations};

#[path = "../benches/common/pathological.rs"]
mod pathological_fixture;
mod support;

use std::collections::HashSet;

use hypercurve::RegionPointLocation::{Boundary, Inside, Outside};
use support::IntoCertified;

use hypercurve::{
    BooleanOp, CircularArc2, CubicBezier2, Curve2, CurveOverlapOrientation2, CurvePath2,
    CurveRegion2, CurveRegionBooleanResults2, CurveRegionLoopRole, FillRule, LineSeg2, Point2,
    PredicatePolicy, QuadraticBezier2, RationalBezier2, RationalQuadraticBezier2, Real,
    Similarity2,
};
use proptest::prelude::*;
use proptest::test_runner::{FileFailurePersistence, TestCaseError};

/// Identifies a formerly blocked exact computation exercised by the retained corpus.
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
enum RetiredFailure {
    /// Algebraic polyline crossing parameters.
    AlgebraicPolylineContacts,
    /// Sign selection between unlike curved carriers.
    MixedFamilyRealSign,
    /// Contact parameter image with transcendental coefficients.
    RealCoefficientConicParameterImage,
    /// Orientation of a general rational Bézier with equal weights.
    UniformWeightGeneralRationalArea,
    /// Loss of a true intersection during interval candidate pruning.
    CandidateImageIntervalPruning,
    /// Image of a degree-twelve parameter through a rational coordinate.
    RationalImageDegreeBound,
    /// Finite contact on a projective line image.
    FiniteLineImageContactReplay,
    /// Multiple outgoing carriers at an XOR vertex.
    SharedEndpointXorTraversal,
    /// Absence of a chart-extension root during conic replay.
    ConicChartAbsencePropagation,
    /// Unequal projection candidate counts for a rational and polynomial graph.
    PolynomialGraphProjectionReplay,
    /// Drop of eliminated degree at an interpolation sample.
    RationalResultantDegreeDropSampling,
    /// Partial overlap of boundaries with independently parameterized line images.
    DegreeElevatedLineImageOverlap,
    /// Isolation after deflating an endpoint factor.
    ConicEndpointRootIsolation,
    /// A transformed rectangle with degree-elevated boundary edges.
    TransformedDegreeElevatedLineImage,
    /// Circle quarters on the same supporting conic.
    CircularConicSharedComponent,
    /// Reversed traversal of the same circular conic.
    ReversedProjectiveConicOverlap,
    /// Contact of a line endpoint with a circular boundary.
    CircularLineEndpointReplay,
    /// Contacts between translated circular conics.
    DistinctCircularConicContacts,
    /// Circular subtraction from two overlapping material loops.
    SignedCompoundCircularSubtraction,
    /// Circular cut through a union of perpendicular spokes.
    ThermalSpokeCircularSubtraction,
}

impl RetiredFailure {
    /// Categories that must each still have at least one executable region pair.
    const ALL: [Self; 20] = [
        Self::AlgebraicPolylineContacts,
        Self::MixedFamilyRealSign,
        Self::RealCoefficientConicParameterImage,
        Self::UniformWeightGeneralRationalArea,
        Self::CandidateImageIntervalPruning,
        Self::RationalImageDegreeBound,
        Self::FiniteLineImageContactReplay,
        Self::SharedEndpointXorTraversal,
        Self::ConicChartAbsencePropagation,
        Self::PolynomialGraphProjectionReplay,
        Self::RationalResultantDegreeDropSampling,
        Self::DegreeElevatedLineImageOverlap,
        Self::ConicEndpointRootIsolation,
        Self::TransformedDegreeElevatedLineImage,
        Self::CircularConicSharedComponent,
        Self::ReversedProjectiveConicOverlap,
        Self::CircularLineEndpointReplay,
        Self::DistinctCircularConicContacts,
        Self::SignedCompoundCircularSubtraction,
        Self::ThermalSpokeCircularSubtraction,
    ];
}

/// Operands retained together with the decision their geometry once blocked.
#[derive(Debug)]
struct RetiredFailureCase {
    /// Decision covered by these particular operands.
    failure: RetiredFailure,
    /// Left operand of difference and first operand for contact provenance.
    first: CurveRegion2,
    /// Right operand of difference and second operand for contact provenance.
    second: CurveRegion2,
}

/// Small integer recipe for a four-edge boundary with independently selected horizontal carriers.
#[derive(Clone, Debug)]
struct GeneratedRegion {
    /// Left edge of the generating rectangle.
    origin_x: i16,
    /// Height of the lower chord before adding curvature.
    origin_y: i16,
    /// Positive horizontal chord length shared by both curved sides.
    width: i16,
    /// Positive separation between upper and lower chords.
    height: i16,
    /// Family index for the lower edge traversed from left to right.
    lower_family: u8,
    /// Family index for the upper edge traversed from right to left.
    upper_family: u8,
    /// Vertical control displacement or numerator of the circular bulge.
    curvature: i16,
    /// Positive numerator for interior rational control weights.
    weight_numerator: i16,
    /// Positive divisor for interior rational control weights.
    weight_denominator: i16,
}

/// An ordered pair of region recipes that proptest shrinks and replays together.
#[derive(Clone, Debug)]
struct GeneratedBooleanCase {
    /// Left operand of difference and first operand for contact provenance.
    first: GeneratedRegion,
    /// Right operand of difference and second operand for contact provenance.
    second: GeneratedRegion,
}

/// Embed a signed generator coordinate as an exact scalar.
fn integer(value: i16) -> Real {
    Real::from(value)
}

/// Construct an exact rational from the fixture’s integer numerator and nonzero denominator.
fn fraction(numerator: i16, denominator: i16) -> Real {
    (integer(numerator) / integer(denominator)).expect("generated denominator is positive")
}

/// Build a Cartesian point from two exact integer coordinates.
fn point(x: i16, y: i16) -> Point2 {
    Point2::new(integer(x), integer(y))
}

/// Retain the exact binary rational values of the original finite failure coordinates.
fn exact_f64_point(x: f64, y: f64) -> Point2 {
    Point2::new(
        Real::try_from(x).expect("retired binary-rational x is finite"),
        Real::try_from(y).expect("retired binary-rational y is finite"),
    )
}

/// Interpolate the chord at the requested fraction and apply a signed vertical displacement.
fn affine_control(
    start: &Point2,
    end: &Point2,
    numerator: i16,
    denominator: i16,
    outward: i16,
) -> Point2 {
    let parameter = fraction(numerator, denominator);
    Point2::new(
        start.x() + &((end.x() - start.x()) * &parameter),
        start.y() + &((end.y() - start.y()) * parameter) + integer(outward),
    )
}

/// Return a single cubic span with four endpoint knots at zero and one.
fn clamped_cubic_knots() -> Vec<Real> {
    vec![
        Real::zero(),
        Real::zero(),
        Real::zero(),
        Real::zero(),
        Real::one(),
        Real::one(),
        Real::one(),
        Real::one(),
    ]
}

/// Use the family code modulo eight to select a line, CCW arc, polynomial
/// quadratic or cubic, rational quadratic or cubic, cubic B-spline or NURBS.
/// For arcs the sagitta is half the magnitude of `outward`. The other curved
/// spans use `outward` as the signed vertical shift of interior controls.
fn generated_boundary_curve(
    family: u8,
    start: Point2,
    end: Point2,
    outward: i16,
    weight: &Real,
) -> Curve2 {
    let first_control = affine_control(&start, &end, 1, 3, outward);
    let second_control = affine_control(&start, &end, 2, 3, outward);
    let middle = affine_control(&start, &end, 1, 2, outward);
    match family % 8 {
        0 => Curve2::try_from(LineSeg2::try_new(start, end).expect("generated edge is nonzero"))
            .unwrap(),
        1 => {
            let chord = (end.x() - start.x()).abs();
            let bulge = (integer(outward.abs()) / chord)
                .expect("generated horizontal edge has a nonzero chord");
            Curve2::try_from(
                CircularArc2::from_bulge(start, end, bulge)
                    .expect("generated positive bulge forms an exact arc"),
            )
            .unwrap()
        }
        2 => Curve2::try_from(QuadraticBezier2::new(start, middle, end)).unwrap(),
        3 => {
            Curve2::try_from(CubicBezier2::new(start, first_control, second_control, end)).unwrap()
        }
        4 => Curve2::try_from(
            RationalQuadraticBezier2::try_new(
                start,
                middle,
                end,
                Real::one(),
                weight.clone(),
                Real::one(),
            )
            .expect("generated rational quadratic has positive weights"),
        )
        .unwrap(),
        5 => Curve2::try_from(
            RationalBezier2::try_new(
                vec![start, first_control, second_control, end],
                vec![Real::one(), weight.clone(), weight.clone(), Real::one()],
            )
            .expect("generated rational Bezier has positive weights"),
        )
        .unwrap(),
        6 => Curve2::try_polynomial_bspline(
            3,
            vec![start, first_control, second_control, end],
            clamped_cubic_knots(),
        )
        .expect("generated clamped polynomial spline is valid"),
        _ => Curve2::try_nurbs(
            3,
            vec![start, first_control, second_control, end],
            vec![Real::one(), weight.clone(), weight.clone(), Real::one()],
            clamped_cubic_knots(),
        )
        .expect("generated clamped NURBS is valid"),
    }
}

/// Join independently generated top and bottom carriers with vertical line segments.
fn generated_path(specification: &GeneratedRegion) -> CurvePath2 {
    let min_x = specification.origin_x;
    let min_y = specification.origin_y;
    let max_x = min_x + specification.width;
    let max_y = min_y + specification.height;
    let lower_left = point(min_x, min_y);
    let lower_right = point(max_x, min_y);
    let upper_right = point(max_x, max_y);
    let upper_left = point(min_x, max_y);
    let weight = fraction(
        specification.weight_numerator,
        specification.weight_denominator,
    );
    CurvePath2::try_new(vec![
        generated_boundary_curve(
            specification.lower_family,
            lower_left.clone(),
            lower_right.clone(),
            -specification.curvature,
            &weight,
        ),
        Curve2::try_from(
            LineSeg2::try_new(lower_right, upper_right.clone())
                .expect("generated right edge is nonzero"),
        )
        .unwrap(),
        generated_boundary_curve(
            specification.upper_family,
            upper_right,
            upper_left.clone(),
            specification.curvature,
            &weight,
        ),
        Curve2::try_from(
            LineSeg2::try_new(upper_left, lower_left).expect("generated left edge is nonzero"),
        )
        .unwrap(),
    ])
    .expect("generated exact boundary is connected")
}

/// Admit the generated path as a material loop under nonzero winding.
fn generated_region(specification: &GeneratedRegion) -> CurveRegion2 {
    let path = generated_path(specification);
    CurveRegion2::try_from_boundary_paths_with_loop_semantics(
        &[path],
        &[CurveRegionLoopRole::Material],
        &[FillRule::NonZero],
    )
    .expect("outward graph curves form a simple exact region")
}

/// Generate small positive dimensions and weights, eight edge families and bounded control offsets.
fn generated_region_strategy() -> impl Strategy<Value = GeneratedRegion> {
    (
        -24_i16..=24,
        -24_i16..=24,
        8_i16..=28,
        6_i16..=24,
        0_u8..8,
        0_u8..8,
        1_i16..=5,
        1_i16..=5,
        1_i16..=5,
    )
        .prop_map(
            |(
                origin_x,
                origin_y,
                width,
                height,
                lower_family,
                upper_family,
                curvature,
                weight_numerator,
                weight_denominator,
            )| GeneratedRegion {
                origin_x,
                origin_y,
                width,
                height,
                lower_family,
                upper_family,
                curvature,
                weight_numerator,
                weight_denominator,
            },
        )
}

/// Generate and shrink two operand recipes independently.
fn generated_boolean_case_strategy() -> impl Strategy<Value = GeneratedBooleanCase> {
    (generated_region_strategy(), generated_region_strategy())
        .prop_map(|(first, second)| GeneratedBooleanCase { first, second })
}

/// Replay source-adjacent failures and request 32 random cases by default.
/// `HYPERCURVE_EXACT_BOOLEAN_FUZZ_CASES` overrides the count. A malformed
/// count fails setup. A failing case can shrink for up to 1,024 iterations.
fn exact_boolean_fuzz_config() -> ProptestConfig {
    let cases = std::env::var("HYPERCURVE_EXACT_BOOLEAN_FUZZ_CASES")
        .ok()
        .map(|value| {
            value.parse::<u32>().unwrap_or_else(|error| {
                panic!("invalid HYPERCURVE_EXACT_BOOLEAN_FUZZ_CASES={value:?}: {error}")
            })
        })
        .unwrap_or(32);
    ProptestConfig {
        cases,
        max_shrink_iters: 1024,
        failure_persistence: Some(Box::new(FileFailurePersistence::WithSource(
            "proptest-regressions",
        ))),
        ..ProptestConfig::default()
    }
}

/// Require certified contact discovery and all four regularized results.
/// Optionally compare each separate call by structural equality or empty XOR.
/// Return the batch so the caller can apply independent set expectations.
fn exact_boolean_results(
    label: &str,
    first: &CurveRegion2,
    second: &CurveRegion2,
    compare_individual_calls: bool,
) -> Result<CurveRegionBooleanResults2, String> {
    let policy = PredicatePolicy::STRICT;
    let evidence = support::under(&policy, || first.intersect_boundaries(second))
        .map_err(|error| format!("{label}: exact intersection failed: {error}"))?
        .into_certified();
    if !evidence.blockers().is_empty() {
        return Err(format!(
            "{label}: exact intersection retained blockers: {:#?}",
            evidence.blockers()
        ));
    }
    let batch = support::under(&policy, || first.boolean_regions(second)).map_err(|error| {
        let immediate = BOOLEAN_OPERATIONS.map(|operation| {
            (
                operation,
                support::under(&policy, || first.boolean_region(second, operation)).err(),
            )
        });
        let contacts = evidence
            .contacts()
            .iter()
            .map(|contact| {
                (
                    contact.first().carrier_index(),
                    contact.first().curve().family(),
                    contact.second().carrier_index(),
                    contact.second().curve().family(),
                    contact.first_parameter().scalar().cloned(),
                    contact.second_parameter().scalar().cloned(),
                    contact.is_certified_transverse(),
                )
            })
            .collect::<Vec<_>>();
        format!(
            "{label}: exact Boolean batch failed: {error}; immediate failures: {immediate:?}; contacts: {contacts:?}; overlap count: {}",
            evidence.overlaps().len(),
        )
    })?
    .into_certified();
    if compare_individual_calls {
        for operation in BOOLEAN_OPERATIONS {
            let immediate = support::under(&policy, || first.boolean_region(second, operation))
                .map_err(|error| {
                    format!("{label}: immediate {operation:?} failed after batch success: {error}")
                })?
                .into_certified();
            if &immediate != batch.region(operation)
                && !support::under(&policy, || immediate
                    .boolean_region(batch.region(operation), BooleanOp::Xor))
                    .map_err(|error| {
                        format!(
                            "{label}: exact {operation:?} differential failed after structural mismatch: {error}"
                        )
                    })?
                    .into_certified()
                    .is_empty()
            {
                return Err(format!(
                    "{label}: immediate and batch {operation:?} results are not topologically equivalent"
                ));
            }
        }
    }
    Ok(batch)
}

/// Vertical distance from the chord to the symmetric edge at its midpoint.
/// For Béziers, the sum of the interior Bernstein weights at t = 1/2
/// divided by the total weight gives the fraction of the control shift.
/// The arc uses its sagitta. Each spline consists of one clamped span.
fn midpoint_rise(spec: &GeneratedRegion, family: u8) -> Real {
    let h = spec.curvature;
    let n = spec.weight_numerator;
    let d = spec.weight_denominator;
    match family % 8 {
        0 => Real::zero(),
        1 | 2 => fraction(h, 2),
        3 | 6 => fraction(3 * h, 4),
        4 => fraction(n * h, d + n),
        5 | 7 => fraction(3 * n * h, d + 3 * n),
        _ => unreachable!(),
    }
}

/// Check the two exact edge midpoints and an interior point on the vertical
/// centerline of one generated operand. Only the other operand needs a point
/// query to predict the Boolean. Two boundary hits need local side information,
/// so leave those to the deterministic overlap and tangency cases.
fn check_section(
    batch: &CurveRegionBooleanResults2,
    spec: &GeneratedRegion,
    region: &CurveRegion2,
    other: &CurveRegion2,
    first: bool,
) -> Result<(), String> {
    let x = integer(spec.origin_x) + fraction(spec.width, 2);
    let lower = integer(spec.origin_y) - midpoint_rise(spec, spec.lower_family);
    let upper = integer(spec.origin_y + spec.height) + midpoint_rise(spec, spec.upper_family);
    let middle = integer(spec.origin_y) + fraction(spec.height, 2);
    for (y, expected) in [(lower, Boundary), (middle, Inside), (upper, Boundary)] {
        let probe = Point2::new(x.clone(), y);
        let query = probe.clone().into();
        let locate = |operand: &CurveRegion2| {
            support::under(&PredicatePolicy::STRICT, || operand.classify_point(&query))
                .map(|result| result.into_certified())
                .map_err(|error| format!("operand at {probe:?}: {error}"))
        };
        let actual = locate(region)?;
        if actual != expected {
            return Err(format!(
                "generated section at {probe:?}: expected {expected:?}, got {actual:?}"
            ));
        }
        let other = locate(other)?;
        let (left, right) = if first {
            (expected, other)
        } else {
            (other, expected)
        };
        let Some(locations) = expected_locations(left, right) else {
            continue;
        };
        check_locations(batch, &probe, locations)?;
    }
    Ok(())
}

/// Recreate the original mixed-family boundary and clip, preserving their binary-rational control data.
fn retired_algebraic_polyline_case() -> RetiredFailureCase {
    let p0 = exact_f64_point(-18.6, -6.2);
    let p1 = exact_f64_point(-14.20650382593274, -19.07368476688862);
    let p2 = exact_f64_point(-6.4565038147568705, -21.17386977761984);
    let p3 = exact_f64_point(4.03, -4.03);
    let p4 = exact_f64_point(14.600491094738247, -20.78282692939043);
    let p5 = exact_f64_point(20.150000000000002, 6.820000000000001);
    let p6 = exact_f64_point(7.4399999999999995, 10.85);
    let p7 = exact_f64_point(-16.43, 7.13);
    let first_path = CurvePath2::try_new(vec![
        Curve2::try_from(LineSeg2::try_new(p0.clone(), p1.clone()).unwrap()).unwrap(),
        Curve2::try_from(
            CircularArc2::from_bulge(
                p1,
                p2.clone(),
                Real::try_from(0.46).expect("retired bulge is finite"),
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_from(QuadraticBezier2::new(
            p2,
            exact_f64_point(-0.31000000000000005, 7.13),
            p3.clone(),
        ))
        .unwrap(),
        Curve2::try_from(CubicBezier2::new(
            p3,
            exact_f64_point(7.184295191466809, -46.13835323035717),
            exact_f64_point(10.85, 5.89),
            p4.clone(),
        ))
        .unwrap(),
        Curve2::try_from(
            RationalQuadraticBezier2::try_new(
                p4,
                exact_f64_point(18.91, 6.2),
                p5.clone(),
                Real::one(),
                Real::try_from(0.36).expect("retired weight is finite"),
                Real::one(),
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(p5, p6.clone()).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(p6, p7.clone()).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(p7, p0).unwrap()).unwrap(),
    ])
    .unwrap();

    let q0 = exact_f64_point(-24.8, -18.6);
    let q1 = exact_f64_point(24.8, -18.6);
    let q2 = exact_f64_point(24.8, 8.06);
    let q3 = exact_f64_point(-24.8, 8.06);
    let second_path = CurvePath2::try_new(vec![
        Curve2::try_from(CubicBezier2::new(
            q0.clone(),
            exact_f64_point(-12.4, -20.77),
            exact_f64_point(12.4, -20.77),
            q1.clone(),
        ))
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(q1, q2.clone()).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(q2, q3.clone()).unwrap()).unwrap(),
        Curve2::try_from(LineSeg2::try_new(q3, q0).unwrap()).unwrap(),
    ])
    .unwrap();

    RetiredFailureCase {
        failure: RetiredFailure::AlgebraicPolylineContacts,
        first: CurveRegion2::try_from_boundary_paths(&[first_path], hypercurve::FillRule::EvenOdd)
            .unwrap(),
        second: CurveRegion2::try_from_boundary_paths(
            &[second_path],
            hypercurve::FillRule::EvenOdd,
        )
        .unwrap(),
    }
}

/// Select the source and rotated operand from a specific pathological benchmark cell.
fn retired_pathological_case(index: usize, failure: RetiredFailure) -> RetiredFailureCase {
    let cell = pathological_fixture::build_native_cell(index);
    RetiredFailureCase {
        failure,
        first: cell.source,
        second: cell.rotated,
    }
}

/// Pair a rectangle with its equal-weight rational cubic upper-edge variant.
fn retired_uniform_weight_area_case() -> RetiredFailureCase {
    let line_region = GeneratedRegion {
        origin_x: 0,
        origin_y: 0,
        width: 8,
        height: 6,
        lower_family: 0,
        upper_family: 0,
        curvature: 1,
        weight_numerator: 1,
        weight_denominator: 1,
    };
    let rational_region = GeneratedRegion {
        upper_family: 5,
        ..line_region.clone()
    };
    RetiredFailureCase {
        failure: RetiredFailure::UniformWeightGeneralRationalArea,
        first: CurveRegion2::try_from_boundary_paths(
            &[generated_path(&line_region)],
            hypercurve::FillRule::EvenOdd,
        )
        .expect("retired line region is valid"),
        second: CurveRegion2::try_from_boundary_paths(
            &[generated_path(&rational_region)],
            hypercurve::FillRule::EvenOdd,
        )
        .expect("retired uniform-weight rational region is valid"),
    }
}

/// The weighted cubic starts one unit lower than the polynomial cubic
/// but lies above it at x = 4. The lower boundaries cross on both sides.
fn retired_candidate_interval_pruning_case() -> RetiredFailureCase {
    let first = GeneratedRegion {
        origin_x: 0,
        origin_y: 20,
        width: 8,
        height: 6,
        lower_family: 5,
        upper_family: 0,
        curvature: 1,
        weight_numerator: 1,
        weight_denominator: 2,
    };
    let second = GeneratedRegion {
        origin_x: 0,
        origin_y: 21,
        width: 8,
        height: 6,
        lower_family: 3,
        upper_family: 0,
        curvature: 3,
        weight_numerator: 1,
        weight_denominator: 1,
    };
    RetiredFailureCase {
        failure: RetiredFailure::CandidateImageIntervalPruning,
        first: generated_region(&first),
        second: generated_region(&second),
    }
}

/// Check both batch and immediate Booleans for the retained candidate-pruning failure.
#[test]
fn retired_candidate_interval_pruning_completes() {
    let case = retired_candidate_interval_pruning_case();
    let batch = exact_boolean_results(
        "retired candidate interval pruning",
        &case.first,
        &case.second,
        true,
    )
    .unwrap();
    // At x = 4 the lower edges are 20 − 3/5 and 21 − 9/4.
    // The center belongs only to the second region at this height.
    check_locations(&batch, &point(4, 19), [Inside, Outside, Outside, Inside]).unwrap();
    // At each end the first region extends lower. Its difference must
    // retain both disconnected pieces separated by the central crossing.
    assert_eq!(batch.difference().boundary_loops().len(), 2);
    for x in [0, 8] {
        check_locations(
            &batch,
            &point(x, 20),
            [Boundary, Outside, Boundary, Boundary],
        )
        .unwrap();
    }
}

/// Recover the two weighted cubic boundaries whose contact exceeds the former parameter-image limit.
fn retired_rational_image_degree_bound_case() -> RetiredFailureCase {
    let first = GeneratedRegion {
        origin_x: 0,
        origin_y: 19,
        width: 8,
        height: 6,
        lower_family: 5,
        upper_family: 0,
        curvature: 4,
        weight_numerator: 2,
        weight_denominator: 3,
    };
    let second = GeneratedRegion {
        origin_x: -5,
        origin_y: 19,
        width: 8,
        height: 6,
        lower_family: 5,
        upper_family: 0,
        curvature: 1,
        weight_numerator: 2,
        weight_denominator: 1,
    };
    RetiredFailureCase {
        failure: RetiredFailure::RationalImageDegreeBound,
        first: generated_region(&first),
        second: generated_region(&second),
    }
}

/// Cross a straight-sided region with a positive-weight conic at the retained finite contact.
fn retired_finite_line_image_contact_case() -> RetiredFailureCase {
    let first = GeneratedRegion {
        origin_x: 1,
        origin_y: -11,
        width: 19,
        height: 21,
        lower_family: 0,
        upper_family: 0,
        curvature: 1,
        weight_numerator: 1,
        weight_denominator: 1,
    };
    let second = GeneratedRegion {
        origin_x: 11,
        origin_y: 7,
        width: 18,
        height: 6,
        lower_family: 4,
        upper_family: 0,
        curvature: 3,
        weight_numerator: 2,
        weight_denominator: 4,
    };
    RetiredFailureCase {
        failure: RetiredFailure::FiniteLineImageContactReplay,
        first: generated_region(&first),
        second: generated_region(&second),
    }
}

/// Build a rectangle meeting a curved boundary at their shared endpoint.
fn shared_endpoint_xor_case() -> (CurveRegion2, CurveRegion2) {
    let first = GeneratedRegion {
        origin_x: 5,
        origin_y: 17,
        width: 10,
        height: 7,
        lower_family: 0,
        upper_family: 0,
        curvature: 1,
        weight_numerator: 1,
        weight_denominator: 1,
    };
    let second = GeneratedRegion {
        origin_x: -11,
        origin_y: 24,
        width: 26,
        height: 6,
        lower_family: 1,
        upper_family: 2,
        curvature: 1,
        weight_numerator: 1,
        weight_denominator: 1,
    };
    (generated_region(&first), generated_region(&second))
}

/// Compare the four batch and immediate results at the shared-endpoint XOR branch.
#[test]
fn shared_endpoint_xor_completes() {
    let (first, second) = shared_endpoint_xor_case();
    let batch = exact_boolean_results("shared endpoint XOR", &first, &second, true).unwrap();
    assert_eq!(batch.xor().boundary_loops().len(), 2);
    check_locations(
        &batch,
        &point(15, 24),
        [Boundary, Boundary, Boundary, Boundary],
    )
    .unwrap();
}

/// Keep the branch geometry in the corpus as well as its individual regression.
fn retired_shared_endpoint_xor_case() -> RetiredFailureCase {
    let (first, second) = shared_endpoint_xor_case();
    RetiredFailureCase {
        failure: RetiredFailure::SharedEndpointXorTraversal,
        first,
        second,
    }
}

/// Pair a rational quadratic lower edge with a cubic upper edge on the other region.
fn retired_conic_chart_absence_case() -> RetiredFailureCase {
    let first = GeneratedRegion {
        origin_x: 5,
        origin_y: 6,
        width: 18,
        height: 6,
        lower_family: 4,
        upper_family: 0,
        curvature: 1,
        weight_numerator: 4,
        weight_denominator: 2,
    };
    let second = GeneratedRegion {
        origin_x: 5,
        origin_y: -14,
        width: 23,
        height: 18,
        lower_family: 0,
        upper_family: 3,
        curvature: 4,
        weight_numerator: 1,
        weight_denominator: 1,
    };
    RetiredFailureCase {
        failure: RetiredFailure::ConicChartAbsencePropagation,
        first: generated_region(&first),
        second: generated_region(&second),
    }
}

/// Pair a weighted cubic with a polynomial cubic at the unequal-projection contact.
fn retired_polynomial_graph_projection_case() -> RetiredFailureCase {
    let first = GeneratedRegion {
        origin_x: 5,
        origin_y: 6,
        width: 18,
        height: 6,
        lower_family: 5,
        upper_family: 0,
        curvature: 1,
        weight_numerator: 4,
        weight_denominator: 2,
    };
    let second = GeneratedRegion {
        origin_x: 5,
        origin_y: -14,
        width: 23,
        height: 18,
        lower_family: 0,
        upper_family: 3,
        curvature: 4,
        weight_numerator: 1,
        weight_denominator: 1,
    };
    RetiredFailureCase {
        failure: RetiredFailure::PolynomialGraphProjectionReplay,
        first: generated_region(&first),
        second: generated_region(&second),
    }
}

/// Rebuild the weighted cubic pair whose specialized resultant lost its leading term.
fn retired_resultant_degree_drop_case() -> RetiredFailureCase {
    let first = GeneratedRegion {
        origin_x: 5,
        origin_y: 6,
        width: 18,
        height: 6,
        lower_family: 5,
        upper_family: 0,
        curvature: 1,
        weight_numerator: 4,
        weight_denominator: 2,
    };
    let second = GeneratedRegion {
        origin_x: 5,
        origin_y: -14,
        width: 23,
        height: 18,
        lower_family: 0,
        upper_family: 5,
        curvature: 4,
        weight_numerator: 4,
        weight_denominator: 1,
    };
    RetiredFailureCase {
        failure: RetiredFailure::RationalResultantDegreeDropSampling,
        first: generated_region(&first),
        second: generated_region(&second),
    }
}

/// Keep the original generated rectangles with overlapping horizontal line images.
fn retired_degree_elevated_line_overlap_case() -> RetiredFailureCase {
    let first = GeneratedRegion {
        origin_x: 20,
        origin_y: 0,
        width: 8,
        height: 6,
        lower_family: 0,
        upper_family: 0,
        curvature: 1,
        weight_numerator: 1,
        weight_denominator: 1,
    };
    let second = GeneratedRegion {
        origin_x: 19,
        origin_y: 0,
        width: 9,
        height: 6,
        lower_family: 0,
        upper_family: 0,
        curvature: 1,
        weight_numerator: 1,
        weight_denominator: 1,
    };
    RetiredFailureCase {
        failure: RetiredFailure::DegreeElevatedLineImageOverlap,
        first: generated_region(&first),
        second: generated_region(&second),
    }
}

/// Pair a weighted quadratic and a circular arc at the endpoint-deflation case.
fn retired_conic_endpoint_root_isolation_case() -> RetiredFailureCase {
    let first = GeneratedRegion {
        origin_x: 24,
        origin_y: -3,
        width: 13,
        height: 6,
        lower_family: 4,
        upper_family: 0,
        curvature: 1,
        weight_numerator: 3,
        weight_denominator: 1,
    };
    let second = GeneratedRegion {
        origin_x: 19,
        origin_y: -9,
        width: 18,
        height: 6,
        lower_family: 0,
        upper_family: 1,
        curvature: 1,
        weight_numerator: 1,
        weight_denominator: 1,
    };
    RetiredFailureCase {
        failure: RetiredFailure::ConicEndpointRootIsolation,
        first: generated_region(&first),
        second: generated_region(&second),
    }
}

/// Construct a radius-five disk from four quarter arcs with a selected seam and traversal.
fn exact_circle_region(start_quarter: usize, reversed: bool) -> CurveRegion2 {
    let points = [point(5, 0), point(0, 5), point(-5, 0), point(0, -5)];
    let center = point(0, 0);
    let mut curves = (0..4)
        .map(|offset| {
            let index = (start_quarter + offset) % 4;
            Curve2::try_from(
                CircularArc2::try_from_center(
                    points[index].clone(),
                    points[(index + 1) % 4].clone(),
                    center.clone(),
                    false,
                )
                .unwrap(),
            )
            .unwrap()
        })
        .collect::<Vec<_>>();
    if reversed {
        curves = CurvePath2::try_new(curves)
            .unwrap()
            .reversed()
            .unwrap()
            .curves()
            .to_vec();
    }
    let path = CurvePath2::try_new(curves).unwrap();
    CurveRegion2::try_from_boundary_paths_with_loop_semantics(
        &[path],
        &[CurveRegionLoopRole::Material],
        &[FillRule::NonZero],
    )
    .unwrap()
}

/// Subtract a unit disk from material loops formed by a capsule and radius-two via.
fn retired_signed_compound_circular_subtraction_case() -> RetiredFailureCase {
    let top_left = point(-11, 1);
    let top_right = point(0, 1);
    let bottom_right = point(0, -1);
    let bottom_left = point(-11, -1);
    let capsule = CurvePath2::try_new(vec![
        Curve2::try_from(LineSeg2::try_new(top_left.clone(), top_right.clone()).unwrap()).unwrap(),
        Curve2::try_from(
            CircularArc2::try_from_center(top_right, bottom_right.clone(), point(0, 0), true)
                .unwrap(),
        )
        .unwrap(),
        Curve2::try_from(LineSeg2::try_new(bottom_right, bottom_left.clone()).unwrap()).unwrap(),
        Curve2::try_from(
            CircularArc2::try_from_center(bottom_left, top_left, point(-11, 0), true).unwrap(),
        )
        .unwrap(),
    ])
    .unwrap();
    let via_points = [point(2, 0), point(0, -2), point(-2, 0), point(0, 2)];
    let via = CurvePath2::try_new(
        (0..4)
            .map(|index| {
                Curve2::try_from(
                    CircularArc2::try_from_center(
                        via_points[index].clone(),
                        via_points[(index + 1) % 4].clone(),
                        point(0, 0),
                        true,
                    )
                    .unwrap(),
                )
                .unwrap()
            })
            .collect(),
    )
    .unwrap();
    let first = CurveRegion2::try_from_boundary_paths_with_loop_semantics(
        &[capsule, via],
        &[CurveRegionLoopRole::Material, CurveRegionLoopRole::Material],
        &[FillRule::NonZero, FillRule::NonZero],
    )
    .unwrap();
    RetiredFailureCase {
        failure: RetiredFailure::SignedCompoundCircularSubtraction,
        first,
        second: exact_circle_region(0, true)
            .transform_affine(
                &fraction(1, 5),
                &Real::zero(),
                &Real::zero(),
                &fraction(1, 5),
                &Real::zero(),
                &Real::zero(),
            )
            .unwrap(),
    }
}

/// Subtract a concentric unit disk from the union of two perpendicular rectangular spokes.
fn retired_thermal_spoke_circular_subtraction_case() -> RetiredFailureCase {
    let horizontal = generated_region(&GeneratedRegion {
        origin_x: -10,
        origin_y: -1,
        width: 20,
        height: 2,
        lower_family: 0,
        upper_family: 0,
        curvature: 1,
        weight_numerator: 1,
        weight_denominator: 1,
    });
    let vertical = generated_region(&GeneratedRegion {
        origin_x: -1,
        origin_y: -10,
        width: 2,
        height: 20,
        lower_family: 0,
        upper_family: 0,
        curvature: 1,
        weight_numerator: 1,
        weight_denominator: 1,
    });
    let first = support::under(&PredicatePolicy::STRICT, || {
        horizontal.boolean_region(&vertical, BooleanOp::Union)
    })
    .unwrap()
    .into_certified();
    RetiredFailureCase {
        failure: RetiredFailure::ThermalSpokeCircularSubtraction,
        first,
        second: exact_circle_region(0, true)
            .transform_affine(
                &fraction(1, 5),
                &Real::zero(),
                &Real::zero(),
                &fraction(1, 5),
                &Real::zero(),
                &Real::zero(),
            )
            .unwrap(),
    }
}

/// Rotate and translate a quadratic line-image rectangle before combining it with a curved region.
fn retired_transformed_degree_elevated_line_case() -> RetiredFailureCase {
    let corners = [point(0, 0), point(8, 0), point(8, 6), point(0, 6)];
    let curves = (0..4)
        .map(|index| {
            Curve2::try_from(
                QuadraticBezier2::from_line_segment(
                    LineSeg2::try_new(corners[index].clone(), corners[(index + 1) % 4].clone())
                        .unwrap(),
                )
                .unwrap(),
            )
            .unwrap()
        })
        .collect();
    let source = CurveRegion2::try_from_boundary_paths(
        &[CurvePath2::try_new(curves).unwrap()],
        hypercurve::FillRule::EvenOdd,
    )
    .unwrap();
    let policy = PredicatePolicy::STRICT;
    let transformed = support::under(&policy, || {
        source.transform_affine(
            &Real::zero(),
            &-Real::one(),
            &Real::one(),
            &Real::zero(),
            &integer(7),
            &integer(1),
        )
    })
    .unwrap()
    .into_certified();
    RetiredFailureCase {
        failure: RetiredFailure::TransformedDegreeElevatedLineImage,
        first: transformed,
        second: generated_region(&GeneratedRegion {
            origin_x: 0,
            origin_y: 3,
            width: 10,
            height: 6,
            lower_family: 1,
            upper_family: 0,
            curvature: 1,
            weight_numerator: 1,
            weight_denominator: 1,
        }),
    }
}

/// Use the same disk with the second quarter-arc seam shifted by one quadrant.
fn retired_circular_shared_component_case() -> RetiredFailureCase {
    RetiredFailureCase {
        failure: RetiredFailure::CircularConicSharedComponent,
        first: exact_circle_region(0, false),
        second: exact_circle_region(1, false),
    }
}

/// Reverse the quarter arcs of the second copy of a disk.
fn retired_reversed_projective_conic_case() -> RetiredFailureCase {
    RetiredFailureCase {
        failure: RetiredFailure::ReversedProjectiveConicOverlap,
        first: exact_circle_region(0, false),
        second: exact_circle_region(0, true),
    }
}

/// Clip a disk with a rectangle whose edge passes through an arc endpoint.
fn retired_circular_line_endpoint_case() -> RetiredFailureCase {
    RetiredFailureCase {
        failure: RetiredFailure::CircularLineEndpointReplay,
        first: exact_circle_region(0, false),
        second: generated_region(&GeneratedRegion {
            origin_x: -5,
            origin_y: 0,
            width: 5,
            height: 6,
            lower_family: 0,
            upper_family: 0,
            curvature: 1,
            weight_numerator: 1,
            weight_denominator: 1,
        }),
    }
}

/// Translate a second radius-five disk by four units to produce two transverse contacts.
fn retired_distinct_circular_conic_contacts_case() -> RetiredFailureCase {
    let policy = PredicatePolicy::STRICT;
    let translated = support::under(&policy, || {
        exact_circle_region(1, false).transform_affine(
            &Real::one(),
            &Real::zero(),
            &Real::zero(),
            &Real::one(),
            &integer(4),
            &Real::zero(),
        )
    })
    .unwrap()
    .into_certified();
    RetiredFailureCase {
        failure: RetiredFailure::DistinctCircularConicContacts,
        first: exact_circle_region(0, false),
        second: translated,
    }
}

/// Compare batch and immediate Booleans after removing a conic endpoint factor.
#[test]
fn conic_endpoint_root_isolation_completes() {
    let case = retired_conic_endpoint_root_isolation_case();
    exact_boolean_results(
        "conic endpoint root isolation",
        &case.first,
        &case.second,
        true,
    )
    .unwrap();
}

/// Instantiate each retained pair including the original pathological cells and minimized reproductions.
fn retired_failure_corpus() -> Vec<RetiredFailureCase> {
    vec![
        retired_algebraic_polyline_case(),
        retired_pathological_case(0, RetiredFailure::MixedFamilyRealSign),
        retired_pathological_case(2, RetiredFailure::RealCoefficientConicParameterImage),
        retired_uniform_weight_area_case(),
        retired_candidate_interval_pruning_case(),
        retired_rational_image_degree_bound_case(),
        retired_finite_line_image_contact_case(),
        retired_shared_endpoint_xor_case(),
        retired_conic_chart_absence_case(),
        retired_polynomial_graph_projection_case(),
        retired_resultant_degree_drop_case(),
        retired_degree_elevated_line_overlap_case(),
        retired_conic_endpoint_root_isolation_case(),
        retired_transformed_degree_elevated_line_case(),
        retired_circular_shared_component_case(),
        retired_reversed_projective_conic_case(),
        retired_circular_line_endpoint_case(),
        retired_distinct_circular_conic_contacts_case(),
        retired_signed_compound_circular_subtraction_case(),
        retired_thermal_spoke_circular_subtraction_case(),
    ]
}

/// Both compound materials contain the full closed unit disk in their
/// interior. Its deletion must leave one hole. No contact with the outer
/// boundary can explain a missing or reversed inner loop.
#[test]
fn circular_subtraction_preserves_the_hole_and_its_rim() {
    for case in [
        retired_thermal_spoke_circular_subtraction_case(),
        retired_signed_compound_circular_subtraction_case(),
    ] {
        let batch =
            exact_boolean_results("interior disk", &case.first, &case.second, true).unwrap();
        for cut in [batch.difference(), batch.xor()] {
            assert_eq!(cut.boundary_loops().len(), 2);
            let restored = support::under(&PredicatePolicy::STRICT, || {
                cut.boolean_region(&case.second, BooleanOp::Union)?
                    .boolean_region(&case.first, BooleanOp::Xor)
            })
            .unwrap()
            .into_certified();
            assert!(restored.is_empty());
        }
        check_locations(&batch, &point(0, 0), [Inside, Inside, Outside, Outside]).unwrap();
        check_locations(&batch, &point(-3, 0), [Inside, Outside, Inside, Inside]).unwrap();
        for (x, y) in [(1, 0), (0, 1), (-1, 0), (0, -1)] {
            check_locations(&batch, &point(x, y), [Inside, Boundary, Boundary, Boundary]).unwrap();
        }
    }
}

/// Check category coverage and run intersection and batch construction for each retained pair.
#[test]
fn retired_exact_curve_region_boolean_failures_remain_in_the_corpus() {
    let corpus = retired_failure_corpus();
    let covered = corpus
        .iter()
        .map(|case| case.failure)
        .collect::<HashSet<_>>();
    assert_eq!(
        covered,
        RetiredFailure::ALL.into_iter().collect(),
        "every retired exact-Boolean failure must retain at least one corpus reproducer"
    );
    for case in corpus {
        exact_boolean_results(
            &format!("retired failure {:?}", case.failure),
            &case.first,
            &case.second,
            false,
        )
        .unwrap_or_else(|failure| panic!("{failure}"));
    }
}

/// Rebuild the overlapping horizontal edges of the retired rectangle pair in
/// two independently elevated Bernstein bases. Their common image is `[20,28]`,
/// traversed by x=20+8t and x=28−9u in opposite directions.
#[test]
fn independently_elevated_edges_keep_the_exact_overlap_correspondence() {
    let edge = |start, end, degree| {
        let elevated =
            RationalBezier2::try_new(vec![point(start, 0), point(end, 0)], vec![Real::one(); 2])
                .unwrap()
                .elevated_to_degree(degree)
                .unwrap();
        let rebuilt =
            RationalBezier2::from_homogeneous_controls(elevated.homogeneous_controls().to_vec())
                .unwrap();
        assert_eq!(rebuilt.degree(), degree);
        Curve2::try_from(rebuilt).unwrap()
    };
    let first = edge(20, 28, 2);
    let second = edge(28, 19, 3);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let result = support::under(&policy, || first.intersection_topology(&second))
            .unwrap()
            .into_certified();
        let evidence = result.result();
        assert!(evidence.is_complete(), "{:?}", evidence.blockers());
        let [overlap] = evidence.overlaps() else {
            panic!("expected one overlap");
        };
        assert_eq!(overlap.orientation(), CurveOverlapOrientation2::Reversed);
        assert_eq!(overlap.first_range().start().scalar(), Some(&Real::zero()));
        assert_eq!(overlap.first_range().end().scalar(), Some(&Real::one()));
        assert_eq!(
            overlap.second_range().start().scalar(),
            Some(&fraction(8, 9))
        );
        assert_eq!(overlap.second_range().end().scalar(), Some(&Real::zero()));
        assert_eq!(result.first().len(), 1);
        assert_eq!(result.second().len(), 2);
    }
}

/// Both inputs are the closed disk x²+y² ≤ 25. Moving its seam or reversing
/// its arcs preserves the disk, including the boundary point (3,4).
#[test]
fn coincident_circle_booleans_preserve_the_disk_and_canonical_empty() {
    for case in [
        retired_circular_shared_component_case(),
        retired_reversed_projective_conic_case(),
    ] {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let result = support::under(&policy, || case.first.boolean_regions(&case.second))
                .unwrap()
                .into_certified();
            for disk in [result.union(), result.intersection()] {
                assert_eq!(disk.boundary_loops().len(), 1);
                for (x, y, expected) in [(0, 0, Inside), (3, 4, Boundary), (4, 4, Outside)] {
                    let location =
                        support::under(&policy, || disk.classify_point(&point(x, y).into()))
                            .unwrap()
                            .into_certified();
                    assert_eq!(location, expected);
                }
                assert!(
                    support::under(&policy, || disk.boolean_region(&case.first, BooleanOp::Xor))
                        .unwrap()
                        .into_certified()
                        .is_empty()
                );
            }
            for empty in [result.difference(), result.xor()] {
                assert!(empty.is_empty());
                assert!(empty.boundary_loops().is_empty());
                assert!(
                    support::under(&policy, || empty
                        .boolean_region(&case.second, BooleanOp::Intersection))
                    .unwrap()
                    .into_certified()
                    .is_empty()
                );
            }
        }
    }
}

/// Six distinct contacts lie on the lower clip cubic, including three
/// on the same opposing cubic. Two more lie on the top edge. Compare
/// parameters in each clip chart to detect duplicates without rounding.
#[test]
fn algebraic_polyline_contacts_preserve_exact_contact_distinction() {
    let case = retired_algebraic_polyline_case();
    let report = support::under(&PredicatePolicy::STRICT, || {
        case.first.intersect_boundaries(&case.second)
    })
    .unwrap()
    .into_certified();
    assert!(report.is_complete());
    assert!(report.overlaps().is_empty());
    assert_eq!(report.contacts().len(), 8);
    for (clip, expected) in [(0, &[1, 2, 3, 3, 3, 4][..]), (2, &[5, 6][..])] {
        let contacts: Vec<_> = report
            .contacts()
            .iter()
            .filter(|c| c.second().fragment_index() == clip)
            .collect();
        let mut fragments: Vec<_> = contacts
            .iter()
            .map(|c| c.first().fragment_index())
            .collect();
        fragments.sort_unstable();
        assert_eq!(fragments, expected);
        for (index, contact) in contacts.iter().enumerate() {
            assert!(contact.is_certified_transverse());
            for previous in &contacts[..index] {
                let order = support::under(&PredicatePolicy::STRICT, || {
                    contact
                        .second_parameter()
                        .compare(previous.second_parameter())
                })
                .unwrap()
                .into_certified();
                assert!(!order.is_eq(), "duplicate contact on clip fragment {clip}");
            }
        }
    }
    exact_boolean_results(
        "algebraic polyline contact distinction",
        &case.first,
        &case.second,
        false,
    )
    .unwrap();
}

/// Forward and reversed rational boundaries enclose the same set. Require
/// cancellation, shared midpoint locations and agreement of Boolean entry points.
#[test]
fn authored_loop_semantics_support_reversed_nonuniform_rational_regions() {
    let specification = GeneratedRegion {
        origin_x: -4,
        origin_y: -3,
        width: 12,
        height: 8,
        lower_family: 7,
        upper_family: 5,
        curvature: 3,
        weight_numerator: 2,
        weight_denominator: 3,
    };
    let forward_path = generated_path(&specification);
    let forward = CurveRegion2::try_from_boundary_paths_with_loop_semantics(
        std::slice::from_ref(&forward_path),
        &[CurveRegionLoopRole::Material],
        &[FillRule::NonZero],
    )
    .unwrap();
    let reversed_path = forward_path.reversed().unwrap();
    let reversed = CurveRegion2::try_from_boundary_paths_with_loop_semantics(
        &[reversed_path],
        &[CurveRegionLoopRole::Material],
        &[FillRule::NonZero],
    )
    .unwrap();
    let batch = exact_boolean_results(
        "oppositely oriented nonuniform rational regions",
        &forward,
        &reversed,
        true,
    )
    .unwrap();
    assert!(batch.difference().is_empty() && batch.xor().is_empty());
    check_locations(&batch, &point(2, 1), [Inside, Inside, Outside, Outside]).unwrap();
    // At x = 2 each weight-2/3 cubic reaches 2 units beyond its chord.
    for y in [-5, 7] {
        check_locations(&batch, &point(2, y), [Boundary, Boundary, Outside, Outside]).unwrap();
    }
}

/// Build the reference region with a selected lower carrier and straight upper edge.
fn deterministic_family_region(family: u8) -> CurveRegion2 {
    generated_region(&GeneratedRegion {
        origin_x: -4,
        origin_y: -4,
        width: 8,
        height: 8,
        lower_family: family,
        upper_family: 0,
        curvature: 3,
        weight_numerator: 2,
        weight_denominator: 3,
    })
}

/// Return the orientation-preserving map (x,y) ↦ (−y+a,x+b) for the supplied translation.
fn exact_quarter_turn(translation_x: i8, translation_y: i8) -> Similarity2 {
    Similarity2::try_from_real_affine(
        Real::zero(),
        -Real::one(),
        Real::one(),
        Real::zero(),
        Real::from(translation_x),
        Real::from(translation_y),
    )
    .expect("the exact quarter turn is a nonsingular similarity")
}

/// Map an authored generator index to its expected contact carrier family after promotion.
fn promoted_family(family: u8) -> hypercurve::CurveFamily2 {
    match family % 8 {
        0 => hypercurve::CurveFamily2::Line,
        1 | 4 => hypercurve::CurveFamily2::RationalQuadraticBezier,
        2 => hypercurve::CurveFamily2::QuadraticBezier,
        3 | 6 => hypercurve::CurveFamily2::CubicBezier,
        5 | 7 => hypercurve::CurveFamily2::RationalBezier,
        _ => unreachable!(),
    }
}

/// Locate the intended pair even when several edges promote to lines.
/// The endpoint fixture requires the shared corner (4, −4). In the shifted
/// fixture, compare the two derivatives against the diagonals to prove a
/// crossing even if the report has no stored transversality certificate.
fn assert_selected_family_pair_contact(
    label: &str,
    first: &CurveRegion2,
    second: &CurveRegion2,
    first_family: u8,
    second_family: u8,
    endpoint: bool,
) {
    let evidence = support::under(&PredicatePolicy::STRICT, || {
        first.intersect_boundaries(second)
    })
    .expect("deterministic fixture must have contact evidence")
    .into_certified();
    assert!(evidence.is_complete(), "{label}");
    let corner = point(4, -4).into();
    let selected = evidence
        .contacts()
        .iter()
        .filter(|c| {
            if c.first().curve().family() != promoted_family(first_family)
                || c.second().curve().family() != promoted_family(second_family)
            {
                return false;
            }
            if endpoint {
                // A prepared all-line square can have a different seam.
                support::under(&PredicatePolicy::STRICT, || {
                    let first = c.first().curve();
                    let second = c.second().curve();
                    Ok::<_, hypercurve::ExactCurveError>(
                        c.point().expect("finite contact").coincides_with(&corner)?
                            && first.end().coincides_with(&corner)?
                            && second.start().coincides_with(&corner)?
                            && first
                                .point_at(c.first_parameter())?
                                .coincides_with(&corner)?
                            && second
                                .point_at(c.second_parameter())?
                                .coincides_with(&corner)?,
                    )
                })
                .unwrap()
                .into_certified()
            } else {
                c.first().fragment_index() == 0 && c.second().fragment_index() == 0
            }
        })
        .collect::<Vec<_>>();
    let [contact] = selected.as_slice() else {
        panic!("{label}: expected one contact on the selected spans, found {selected:?}");
    };
    if endpoint {
        return;
    }
    // The first direction has dx > |dy| and the second has dy > |dx|.
    // This proves a positive determinant without combining root fields.
    for (carrier, parameter, first) in [
        (contact.first(), contact.first_parameter(), true),
        (contact.second(), contact.second_parameter(), false),
    ] {
        let (sum, difference) = support::under(&PredicatePolicy::STRICT, || {
            let v = carrier.curve().derivative_at(parameter)?;
            Ok::<_, hypercurve::ExactCurveError>((
                v.compare_linear_form(&Real::one(), &Real::one(), &Real::zero())?,
                v.compare_linear_form(&Real::one(), &-Real::one(), &Real::zero())?,
            ))
        })
        .unwrap()
        .into_certified();
        assert!(sum.is_gt(), "{label}");
        assert!(
            if first {
                difference.is_gt()
            } else {
                difference.is_lt()
            },
            "{label}"
        );
    }
}

/// Check a certified crossing and material on both sides of the overlap
/// for all 64 translated quarter-turn pairs.
#[test]
fn deterministic_transverse_curve_family_pair_matrix_completes() {
    let quarter_turn = exact_quarter_turn(-2, -2);

    for first_family in 0_u8..8 {
        let first = deterministic_family_region(first_family);
        for second_family in 0_u8..8 {
            let second = deterministic_family_region(second_family)
                .transform_similarity(&quarter_turn)
                .expect("the exact family fixture remains a valid region after rotation");

            let label =
                format!("deterministic transverse family pair {first_family}/{second_family}");
            assert_selected_family_pair_contact(
                &label,
                &first,
                &second,
                first_family,
                second_family,
                false,
            );
            let batch = exact_boolean_results(
                &label,
                &first,
                &second,
                first_family >= 2 || second_family >= 2,
            )
            .unwrap_or_else(|failure| panic!("{failure}"));
            check_locations(&batch, &point(0, 0), [Inside, Inside, Outside, Outside]).unwrap();
            check_locations(&batch, &point(0, 3), [Inside, Outside, Inside, Inside]).unwrap();
            check_locations(&batch, &point(-5, 0), [Inside, Outside, Outside, Inside]).unwrap();
        }
    }
}

/// The 64 quarter-turned pairs meet at (4, −4) and intersect in a square.
/// Each nonlinear span contributes a separate cap to the symmetric difference.
#[test]
fn deterministic_endpoint_curve_family_pair_matrix_completes() {
    let quarter_turn = exact_quarter_turn(0, 0);

    for first_family in 0_u8..8 {
        let first = deterministic_family_region(first_family);
        for second_family in 0_u8..8 {
            let second = deterministic_family_region(second_family)
                .transform_similarity(&quarter_turn)
                .expect("the exact endpoint fixture remains a valid region after rotation");
            let label =
                format!("deterministic endpoint family pair {first_family}/{second_family}");
            assert_selected_family_pair_contact(
                &label,
                &first,
                &second,
                first_family,
                second_family,
                true,
            );
            let batch = exact_boolean_results(
                &label,
                &first,
                &second,
                first_family >= 2 || second_family >= 2,
            )
            .unwrap_or_else(|failure| panic!("{failure}"));
            // Both contain the full square. One may extend below it, the
            // other to its right. These open caps cannot intersect.
            assert_eq!(batch.difference().is_empty(), first_family == 0, "{label}");
            assert_eq!(
                batch.xor().boundary_loops().len(),
                usize::from(first_family != 0) + usize::from(second_family != 0),
                "{label}"
            );
            let square = deterministic_family_region(0);
            assert!(
                support::under(&PredicatePolicy::STRICT, || batch
                    .intersection()
                    .boolean_region(&square, BooleanOp::Xor))
                .unwrap()
                .into_certified()
                .is_empty(),
                "{label}"
            );
            check_locations(&batch, &point(0, 0), [Inside, Inside, Outside, Outside]).unwrap();
        }
    }
}

/// Construct an edge through the origin with horizontal tangent, using the selected family and side.
fn tangent_family_curve(family: u8, side: i16) -> Curve2 {
    let endpoint_y = if family == 0 { 0 } else { 4 * side };
    let start = point(-4, endpoint_y);
    let end = point(4, endpoint_y);
    match family {
        0 => Curve2::try_from(LineSeg2::try_new(start, end).unwrap()).unwrap(),
        1 => Curve2::try_from(
            CircularArc2::from_bulge(start, end, integer(side))
                .expect("a unit signed bulge forms the tangent semicircle"),
        )
        .unwrap(),
        2 => Curve2::try_from(QuadraticBezier2::new(start, point(0, -endpoint_y), end)).unwrap(),
        3 | 6 => {
            let controls = vec![
                start,
                Point2::new(fraction(-4, 3), fraction(-endpoint_y, 3)),
                Point2::new(fraction(4, 3), fraction(-endpoint_y, 3)),
                end,
            ];
            if family == 3 {
                Curve2::try_from(CubicBezier2::new(
                    controls[0].clone(),
                    controls[1].clone(),
                    controls[2].clone(),
                    controls[3].clone(),
                ))
                .unwrap()
            } else {
                Curve2::try_polynomial_bspline(3, controls, clamped_cubic_knots())
                    .expect("the tangent polynomial spline is valid")
            }
        }
        4 => Curve2::try_from(
            RationalQuadraticBezier2::try_new(
                start,
                Point2::new(Real::zero(), fraction(-endpoint_y, 2)),
                end,
                Real::one(),
                Real::from(2_i8),
                Real::one(),
            )
            .expect("the tangent rational quadratic has positive weights"),
        )
        .unwrap(),
        5 | 7 => {
            let controls = vec![
                start,
                Point2::new(fraction(-4, 3), fraction(-endpoint_y, 6)),
                Point2::new(fraction(4, 3), fraction(-endpoint_y, 6)),
                end,
            ];
            let weights = vec![Real::one(), Real::from(2_i8), Real::from(2_i8), Real::one()];
            if family == 5 {
                Curve2::try_from(
                    RationalBezier2::try_new(controls, weights)
                        .expect("the tangent rational Bezier has positive weights"),
                )
                .unwrap()
            } else {
                Curve2::try_nurbs(3, controls, weights, clamped_cubic_knots())
                    .expect("the tangent NURBS is valid")
            }
        }
        _ => unreachable!("the deterministic matrix has exactly eight curve families"),
    }
}

/// Close the tangent edge against a horizontal outer edge on the selected material side.
fn tangent_family_region(family: u8, material_above: bool, outer_y: i16) -> CurveRegion2 {
    let endpoint_y = if family == 0 {
        0
    } else if material_above {
        4
    } else {
        -4
    };
    let tangent = tangent_family_curve(family, if material_above { 1 } else { -1 });
    let curves = if material_above {
        vec![
            tangent,
            Curve2::try_from(LineSeg2::try_new(point(4, endpoint_y), point(4, outer_y)).unwrap())
                .unwrap(),
            Curve2::try_from(LineSeg2::try_new(point(4, outer_y), point(-4, outer_y)).unwrap())
                .unwrap(),
            Curve2::try_from(LineSeg2::try_new(point(-4, outer_y), point(-4, endpoint_y)).unwrap())
                .unwrap(),
        ]
    } else {
        vec![
            support::under(&PredicatePolicy::STRICT, || tangent.reversed())
                .expect("the tangent carrier reverses exactly")
                .into_certified(),
            Curve2::try_from(LineSeg2::try_new(point(-4, endpoint_y), point(-4, outer_y)).unwrap())
                .unwrap(),
            Curve2::try_from(LineSeg2::try_new(point(-4, outer_y), point(4, outer_y)).unwrap())
                .unwrap(),
            Curve2::try_from(LineSeg2::try_new(point(4, outer_y), point(4, endpoint_y)).unwrap())
                .unwrap(),
        ]
    };
    CurveRegion2::try_from_boundary_paths_with_loop_semantics(
        &[CurvePath2::try_new(curves).expect("the tangent fixture boundary is connected")],
        &[CurveRegionLoopRole::Material],
        &[FillRule::NonZero],
    )
    .expect("the tangent fixture bounds a simple exact region")
}

/// Opposing spans share a line or touch at the origin. The intersection
/// must regularize away. Only opposite straight sides give the origin a
/// full neighborhood of material in the union and XOR.
#[test]
fn deterministic_tangent_curve_family_pair_matrix_completes() {
    for first_family in 0_u8..8 {
        let first = tangent_family_region(first_family, true, 8);
        for second_family in 0_u8..8 {
            let second = tangent_family_region(second_family, false, -8);
            let label = format!("deterministic tangent family pair {first_family}/{second_family}");
            let evidence = support::under(&PredicatePolicy::STRICT, || {
                first.intersect_boundaries(&second)
            })
            .unwrap_or_else(|error| panic!("{label}: exact intersection failed: {error}"))
            .into_certified();
            if first_family == 0 && second_family == 0 {
                assert!(
                    evidence.overlaps().iter().any(|overlap| {
                        overlap.first().carrier_index() == 0
                            && overlap.second().carrier_index() == 4
                            && overlap.overlap().orientation() == CurveOverlapOrientation2::Reversed
                    }),
                    "{label}: the coincident line pair must retain overlap evidence"
                );
            } else {
                let origin = point(0, 0);
                assert!(
                    evidence.contacts().iter().any(|contact| {
                        contact.first().curve().family() == promoted_family(first_family)
                            && contact.second().curve().family() == promoted_family(second_family)
                            && contact.point().and_then(|p| p.coordinates()) == Some(&origin)
                            && !contact.is_certified_transverse()
                    }),
                    "{label}: the selected pair must retain its nontransverse contact"
                );
            }
            let batch = exact_boolean_results(
                &label,
                &first,
                &second,
                first_family >= 2 || second_family >= 2,
            )
            .unwrap_or_else(|failure| panic!("{failure}"));
            assert!(batch.intersection().is_empty(), "{label}");
            let seam = if first_family == 0 && second_family == 0 {
                Inside
            } else {
                Boundary
            };
            check_locations(&batch, &point(0, 0), [seam, Outside, Boundary, seam]).unwrap();
            check_locations(&batch, &point(0, 6), [Inside, Outside, Inside, Inside]).unwrap();
            check_locations(&batch, &point(0, -6), [Inside, Outside, Outside, Inside]).unwrap();
        }
    }
}

/// Check sixteen equal-image span pairs. The taller region contains the
/// shorter, so only the strip between heights eight and ten survives XOR.
#[test]
fn deterministic_coincident_curve_family_images_complete() {
    let pairs = [
        (0_u8, 0_u8),
        (1, 1),
        (2, 2),
        (3, 3),
        (4, 4),
        (5, 5),
        (6, 6),
        (7, 7),
        (2, 3),
        (3, 2),
        (2, 6),
        (6, 2),
        (3, 6),
        (6, 3),
        (5, 7),
        (7, 5),
    ];
    for (first_family, second_family) in pairs {
        let first = tangent_family_region(first_family, true, 8);
        let second = tangent_family_region(second_family, true, 10);
        let label = format!("deterministic coincident family image {first_family}/{second_family}");
        let evidence = support::under(&PredicatePolicy::STRICT, || {
            first.intersect_boundaries(&second)
        })
        .unwrap_or_else(|error| panic!("{label}: exact intersection failed: {error}"))
        .into_certified();
        assert!(
            evidence.overlaps().iter().any(|overlap| {
                overlap.first().fragment_index() == 0
                    && overlap.second().fragment_index() == 0
                    && (first_family != 0
                        || (overlap.first().carrier_index() == 0
                            && overlap.second().carrier_index() == 4))
                    && overlap.first().curve().family() == promoted_family(first_family)
                    && overlap.second().curve().family() == promoted_family(second_family)
                    && overlap.overlap().orientation() == CurveOverlapOrientation2::Same
            }),
            "{label}: the selected coincident image must retain overlap evidence"
        );
        let batch = exact_boolean_results(
            &label,
            &first,
            &second,
            first_family >= 2 || second_family >= 2,
        )
        .unwrap_or_else(|failure| panic!("{failure}"));
        assert!(batch.difference().is_empty(), "{label}");
        check_locations(&batch, &point(0, 0), [Boundary, Boundary, Outside, Outside]).unwrap();
        check_locations(&batch, &point(0, 6), [Inside, Inside, Outside, Outside]).unwrap();
        check_locations(&batch, &point(0, 9), [Inside, Outside, Outside, Inside]).unwrap();
    }
}

/// Check the actual persistence path and parser used by the property.
/// Proptest can otherwise skip a missing file or an unreadable seed and
/// still report success on the fresh cases. Run with the source checkout
/// available, as in the native Cargo test suites.
#[test]
fn boolean_property_loads_all_saved_seeds() {
    let expected: Vec<_> =
        include_str!("hypercurve_curve_region_boolean_fuzz.proptest-regressions")
            .lines()
            .map(|line| line.split('#').next().unwrap().trim())
            .filter(|seed| !seed.is_empty())
            .collect();
    assert!(!expected.is_empty());
    let loaded: Vec<_> = exact_boolean_fuzz_config()
        .failure_persistence
        .expect("saved Boolean failures must be replayed")
        .load_persisted_failures2(Some(file!()))
        .into_iter()
        .map(|seed| seed.to_string())
        .collect();
    assert_eq!(loaded, expected);
}

proptest! {
    #![proptest_config(exact_boolean_fuzz_config())]

    /// Replay and shrink failures of construction, batch agreement or exact
    /// membership on the centerline of either generated operand.
    #[test]
    fn generated_exact_curve_region_booleans_complete_and_match_immediate_results(
        case in generated_boolean_case_strategy(),
    ) {
        let first = generated_region(&case.first);
        let second = generated_region(&case.second);
        let batch = exact_boolean_results("generated exact curve-region pair", &first, &second, true)
            .map_err(TestCaseError::fail)?;
        check_section(&batch, &case.first, &first, &second, true).map_err(TestCaseError::fail)?;
        check_section(&batch, &case.second, &second, &first, false).map_err(TestCaseError::fail)?;
    }
}

/// The saved weight-1/2 arch has y = -1 + u/(1-u), where
/// u = t(1-t) ≤ 1/4. Its peak at x = 9/2 stays two thirds below
/// the rectangle even though the middle control touches its base.
#[test]
fn saved_control_on_rectangle_leaves_a_strict_gap() {
    let rectangle = GeneratedRegion {
        origin_x: 4,
        origin_y: 0,
        width: 9,
        height: 6,
        lower_family: 0,
        upper_family: 0,
        curvature: 1,
        weight_numerator: 1,
        weight_denominator: 1,
    };
    let arch = GeneratedRegion {
        origin_x: 0,
        origin_y: -7,
        upper_family: 4,
        weight_denominator: 2,
        ..rectangle.clone()
    };
    let first = generated_region(&rectangle);
    let second = generated_region(&arch);
    let vertical = |y| Point2::new(fraction(9, 2), y);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let hits = support::under(&policy, || first.intersect_boundaries(&second))
            .unwrap()
            .into_certified();
        assert!(hits.blockers().is_empty());
        assert!(hits.contacts().is_empty());
        assert!(hits.overlaps().is_empty());
        let batch = support::under(&policy, || first.boolean_regions(&second))
            .unwrap()
            .into_certified();
        assert!(batch.intersection().is_empty());
        assert!(batch.intersection().boundary_loops().is_empty());
        assert_eq!(batch.difference().boundary_loops().len(), 1);
        for region in [batch.union(), batch.xor()] {
            assert_eq!(region.boundary_loops().len(), 2);
            let remainder = support::under(&policy, || {
                region
                    .boolean_region(&second, BooleanOp::Difference)?
                    .boolean_region(&first, BooleanOp::Xor)
            })
            .unwrap()
            .into_certified();
            assert!(remainder.is_empty());
        }
        for (y, expected) in [
            (integer(-1), [Inside, Outside, Outside, Inside]),
            (fraction(-2, 3), [Boundary, Outside, Outside, Boundary]),
            (fraction(-1, 3), [Outside; 4]),
            (integer(0), [Boundary, Outside, Boundary, Boundary]),
            (integer(1), [Inside, Outside, Inside, Inside]),
        ] {
            check_locations(&batch, &vertical(y), expected).unwrap();
        }
    }
}

/// The saved unit weights make the cubic top a parabola with
/// y = 6 + 3t(1−t) at x = 8(1−t). Three sides coincide with the
/// rectangle. Only the cap between the top chord and the parabola
/// survives XOR. Build it independently with a quadratic control.
#[test]
fn saved_uniform_cubic_preserves_the_cap_and_cancels_shared_sides() {
    let case = retired_uniform_weight_area_case();
    let cap = CurvePath2::try_new(vec![
        LineSeg2::try_new(point(0, 6), point(8, 6))
            .unwrap()
            .try_into()
            .unwrap(),
        QuadraticBezier2::new(
            point(8, 6),
            Point2::new(integer(4), fraction(15, 2)),
            point(0, 6),
        )
        .try_into()
        .unwrap(),
    ])
    .unwrap();
    let expected_cap = CurveRegion2::try_from_boundary_paths(&[cap], FillRule::EvenOdd).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let hits = support::under(&policy, || case.first.intersect_boundaries(&case.second))
            .unwrap()
            .into_certified();
        assert!(hits.is_complete());
        assert_eq!(hits.overlaps().len(), 3);
        let batch = support::under(&policy, || case.first.boolean_regions(&case.second))
            .unwrap()
            .into_certified();
        assert!(batch.difference().is_empty());
        assert!(batch.difference().boundary_loops().is_empty());
        for (result, expected) in [
            (batch.union(), &case.second),
            (batch.intersection(), &case.first),
            (batch.xor(), &expected_cap),
        ] {
            assert_eq!(result.boundary_loops().len(), 1);
            assert!(
                support::under(&policy, || result.boolean_region(expected, BooleanOp::Xor))
                    .unwrap()
                    .into_certified()
                    .is_empty()
            );
        }
        for (probe, expected) in [
            (point(0, 3), [Boundary, Boundary, Outside, Outside]),
            (point(0, 6), [Boundary, Boundary, Outside, Boundary]),
            (point(4, 6), [Inside, Boundary, Outside, Boundary]),
            (
                Point2::new(integer(4), fraction(13, 2)),
                [Inside, Outside, Outside, Inside],
            ),
            (
                Point2::new(integer(4), fraction(27, 4)),
                [Boundary, Outside, Outside, Boundary],
            ),
            (point(4, 7), [Outside; 4]),
        ] {
            check_locations(&batch, &probe, expected).unwrap();
        }
    }
}
