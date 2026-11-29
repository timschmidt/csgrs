//! Exact Boolean completion on generated boundary pairs and retained failure geometries.
//! The deterministic matrices check selected contacts and overlaps. The differential
//! compares batch and single-operation regions under the strict predicate policy.
#[path = "../benches/common/pathological.rs"]
mod pathological_fixture;
mod support;

use std::collections::HashSet;

use hypercurve::{
    BooleanOp, CircularArc2, CubicBezier2, Curve2, CurvePath2, CurveRegion2, CurveRegionLoopRole,
    FillRule, LineSeg2, Point2, PredicatePolicy, QuadraticBezier2, RationalBezier2,
    RationalQuadraticBezier2, Real, Similarity2,
};
use proptest::prelude::*;
use proptest::test_runner::{FileFailurePersistence, TestCaseError};

/// Four regularized operations compared against the shared batch arrangement.
const BOOLEAN_OPERATIONS: [BooleanOp; 4] = [
    BooleanOp::Union,
    BooleanOp::Intersection,
    BooleanOp::Difference,
    BooleanOp::Xor,
];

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

/// Construct one of eight native horizontal edge families with the requested endpoints and control offset.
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
        0 => Curve2::from(LineSeg2::try_new(start, end).expect("generated edge is nonzero")),
        1 => {
            let chord = (end.x() - start.x()).abs();
            let bulge = (integer(outward.abs()) / chord)
                .expect("generated horizontal edge has a nonzero chord");
            Curve2::from(
                CircularArc2::from_bulge(start, end, bulge)
                    .expect("generated positive bulge forms an exact arc"),
            )
        }
        2 => Curve2::from(QuadraticBezier2::new(start, middle, end)),
        3 => Curve2::from(CubicBezier2::new(start, first_control, second_control, end)),
        4 => Curve2::from(
            RationalQuadraticBezier2::try_new(
                start,
                middle,
                end,
                Real::one(),
                weight.clone(),
                Real::one(),
            )
            .expect("generated rational quadratic has positive weights"),
        ),
        5 => Curve2::from(
            RationalBezier2::try_new(
                vec![start, first_control, second_control, end],
                vec![Real::one(), weight.clone(), weight.clone(), Real::one()],
            )
            .expect("generated rational Bezier has positive weights"),
        ),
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
        Curve2::from(
            LineSeg2::try_new(lower_right, upper_right.clone())
                .expect("generated right edge is nonzero"),
        ),
        generated_boundary_curve(
            specification.upper_family,
            upper_right,
            upper_left.clone(),
            specification.curvature,
            &weight,
        ),
        Curve2::from(
            LineSeg2::try_new(upper_left, lower_left).expect("generated left edge is nonzero"),
        ),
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

/// Replay seeds from the source-adjacent regressions file and request 32 random cases by default.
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

/// Require blocker-free intersection and batch construction. When requested, compare each immediate result by structural equality or an empty exact XOR.
fn exact_boolean_results(
    label: &str,
    first: &CurveRegion2,
    second: &CurveRegion2,
    compare_individual_calls: bool,
) -> Result<(), String> {
    let policy = PredicatePolicy::STRICT;
    let evidence = crate::support::under(&policy, || first.intersect_region(second))
        .map_err(|error| format!("{label}: exact intersection failed: {error}"))?
        .value;
    if !evidence.blockers().is_empty() {
        return Err(format!(
            "{label}: exact intersection retained blockers: {:#?}",
            evidence.blockers()
        ));
    }
    let batch = crate::support::under(&policy, || first.boolean_regions(second)).map_err(|error| {
        let immediate = BOOLEAN_OPERATIONS.map(|operation| {
            (
                operation,
                crate::support::under(&policy, || first.boolean_region(second, operation)).err(),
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
    .value;
    if compare_individual_calls {
        for operation in BOOLEAN_OPERATIONS {
            let immediate =
                crate::support::under(&policy, || first.boolean_region(second, operation))
                    .map_err(|error| {
                        format!(
                            "{label}: immediate {operation:?} failed after batch success: {error}"
                        )
                    })?
                    .value;
            if &immediate != batch.region(operation)
                && !crate::support::under(&policy, || immediate
                    .boolean_region(batch.region(operation), BooleanOp::Xor))
                    .map_err(|error| {
                        format!(
                            "{label}: exact {operation:?} differential failed after structural mismatch: {error}"
                        )
                    })?
                    .value
                    .is_empty()
            {
                return Err(format!(
                    "{label}: immediate and batch {operation:?} results are not topologically equivalent"
                ));
            }
        }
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
        Curve2::from(LineSeg2::try_new(p0.clone(), p1.clone()).unwrap()),
        Curve2::from(
            CircularArc2::from_bulge(
                p1,
                p2.clone(),
                Real::try_from(0.46).expect("retired bulge is finite"),
            )
            .unwrap(),
        ),
        Curve2::from(QuadraticBezier2::new(
            p2,
            exact_f64_point(-0.31000000000000005, 7.13),
            p3.clone(),
        )),
        Curve2::from(CubicBezier2::new(
            p3,
            exact_f64_point(7.184295191466809, -46.13835323035717),
            exact_f64_point(10.85, 5.89),
            p4.clone(),
        )),
        Curve2::from(
            RationalQuadraticBezier2::try_new(
                p4,
                exact_f64_point(18.91, 6.2),
                p5.clone(),
                Real::one(),
                Real::try_from(0.36).expect("retired weight is finite"),
                Real::one(),
            )
            .unwrap(),
        ),
        Curve2::from(LineSeg2::try_new(p5, p6.clone()).unwrap()),
        Curve2::from(LineSeg2::try_new(p6, p7.clone()).unwrap()),
        Curve2::from(LineSeg2::try_new(p7, p0).unwrap()),
    ])
    .unwrap();

    let q0 = exact_f64_point(-24.8, -18.6);
    let q1 = exact_f64_point(24.8, -18.6);
    let q2 = exact_f64_point(24.8, 8.06);
    let q3 = exact_f64_point(-24.8, 8.06);
    let second_path = CurvePath2::try_new(vec![
        Curve2::from(CubicBezier2::new(
            q0.clone(),
            exact_f64_point(-12.4, -20.77),
            exact_f64_point(12.4, -20.77),
            q1.clone(),
        )),
        Curve2::from(LineSeg2::try_new(q1, q2.clone()).unwrap()),
        Curve2::from(LineSeg2::try_new(q2, q3.clone()).unwrap()),
        Curve2::from(LineSeg2::try_new(q3, q0).unwrap()),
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

/// Place a weighted cubic below a polynomial cubic at the previously pruned crossing.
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
    exact_boolean_results(
        "retired candidate interval pruning",
        &case.first,
        &case.second,
        true,
    )
    .unwrap();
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
    exact_boolean_results("shared endpoint XOR", &first, &second, true).unwrap();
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
            Curve2::from(
                CircularArc2::try_from_center(
                    points[index].clone(),
                    points[(index + 1) % 4].clone(),
                    center.clone(),
                    false,
                )
                .unwrap(),
            )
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
        Curve2::from(LineSeg2::try_new(top_left.clone(), top_right.clone()).unwrap()),
        Curve2::from(
            CircularArc2::try_from_center(top_right, bottom_right.clone(), point(0, 0), true)
                .unwrap(),
        ),
        Curve2::from(LineSeg2::try_new(bottom_right, bottom_left.clone()).unwrap()),
        Curve2::from(
            CircularArc2::try_from_center(bottom_left, top_left, point(-11, 0), true).unwrap(),
        ),
    ])
    .unwrap();
    let via_points = [point(2, 0), point(0, -2), point(-2, 0), point(0, 2)];
    let via = CurvePath2::try_new(
        (0..4)
            .map(|index| {
                Curve2::from(
                    CircularArc2::try_from_center(
                        via_points[index].clone(),
                        via_points[(index + 1) % 4].clone(),
                        point(0, 0),
                        true,
                    )
                    .unwrap(),
                )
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
    let first = crate::support::under(&PredicatePolicy::STRICT, || {
        horizontal.boolean_region(&vertical, BooleanOp::Union)
    })
    .unwrap()
    .value;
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
            Curve2::from(QuadraticBezier2::from_line_segment(
                LineSeg2::try_new(corners[index].clone(), corners[(index + 1) % 4].clone())
                    .unwrap(),
            ))
        })
        .collect();
    let source = CurveRegion2::try_from_boundary_paths(
        &[CurvePath2::try_new(curves).unwrap()],
        hypercurve::FillRule::EvenOdd,
    )
    .unwrap();
    let policy = PredicatePolicy::STRICT;
    let transformed = crate::support::under(&policy, || {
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
    .into_value();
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
    let translated = crate::support::under(&policy, || {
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
    .into_value();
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
/// two independently elevated Bernstein bases. Their common image is [20,28],
/// traversed by x=20+8t and x=28−9u in opposite directions.
#[test]
fn independently_elevated_edges_keep_the_exact_overlap_correspondence() {
    use hypercurve::CurveOverlapOrientation2;
    use support::IntoCertified;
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
        Curve2::from(rebuilt)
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
    use hypercurve::RegionPointLocation::{Boundary, Inside, Outside};
    use support::IntoCertified;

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

/// Exercise the mixed polyline fixture through strict intersection and the four-operation batch.
#[test]
fn algebraic_polyline_contacts_preserve_exact_contact_distinction() {
    let case = retired_algebraic_polyline_case();
    exact_boolean_results(
        "algebraic polyline contact distinction",
        &case.first,
        &case.second,
        false,
    )
    .unwrap();
}

/// Admit forward and reversed material boundaries with identical fill semantics and compare Boolean entry points.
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
    exact_boolean_results(
        "oppositely oriented nonuniform rational regions",
        &forward,
        &reversed,
        true,
    )
    .unwrap();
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

/// Require contact evidence involving the expected promoted families in operand order.
fn assert_selected_family_pair_contact(
    label: &str,
    first: &CurveRegion2,
    second: &CurveRegion2,
    first_family: u8,
    second_family: u8,
) {
    let evidence = first
        .intersect_region(second)
        .expect("the deterministic family fixture has exact contact evidence");
    let exercised_carrier_pairs = evidence
        .contacts()
        .iter()
        .map(|contact| {
            (
                contact.first().carrier_index(),
                contact.first().curve().family(),
                contact.second().carrier_index(),
                contact.second().curve().family(),
            )
        })
        .collect::<Vec<_>>();
    assert!(
        exercised_carrier_pairs.iter().any(|(_, first, _, second)| {
            *first == promoted_family(first_family) && *second == promoted_family(second_family)
        }),
        "{label} must exercise its selected carrier pair; observed {exercised_carrier_pairs:?}"
    );
}

/// Translate a quarter-turned region and exercise all 64 ordered family pairs.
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
            );
            exact_boolean_results(
                &label,
                &first,
                &second,
                first_family >= 2 || second_family >= 2,
            )
            .unwrap_or_else(|failure| panic!("{failure}"));
        }
    }
}

/// Exercise the 64 family pairs on a quarter-turn fixture sharing boundary endpoints.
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
            );
            exact_boolean_results(
                &label,
                &first,
                &second,
                first_family >= 2 || second_family >= 2,
            )
            .unwrap_or_else(|failure| panic!("{failure}"));
        }
    }
}

/// Construct an edge through the origin with horizontal tangent, using the selected family and side.
fn tangent_family_curve(family: u8, side: i16) -> Curve2 {
    let endpoint_y = if family == 0 { 0 } else { 4 * side };
    let start = point(-4, endpoint_y);
    let end = point(4, endpoint_y);
    match family {
        0 => Curve2::from(LineSeg2::try_new(start, end).unwrap()),
        1 => Curve2::from(
            CircularArc2::from_bulge(start, end, integer(side))
                .expect("a unit signed bulge forms the tangent semicircle"),
        ),
        2 => Curve2::from(QuadraticBezier2::new(start, point(0, -endpoint_y), end)),
        3 | 6 => {
            let controls = vec![
                start,
                Point2::new(fraction(-4, 3), fraction(-endpoint_y, 3)),
                Point2::new(fraction(4, 3), fraction(-endpoint_y, 3)),
                end,
            ];
            if family == 3 {
                Curve2::from(CubicBezier2::new(
                    controls[0].clone(),
                    controls[1].clone(),
                    controls[2].clone(),
                    controls[3].clone(),
                ))
            } else {
                Curve2::try_polynomial_bspline(3, controls, clamped_cubic_knots())
                    .expect("the tangent polynomial spline is valid")
            }
        }
        4 => Curve2::from(
            RationalQuadraticBezier2::try_new(
                start,
                Point2::new(Real::zero(), fraction(-endpoint_y, 2)),
                end,
                Real::one(),
                Real::from(2_i8),
                Real::one(),
            )
            .expect("the tangent rational quadratic has positive weights"),
        ),
        5 | 7 => {
            let controls = vec![
                start,
                Point2::new(fraction(-4, 3), fraction(-endpoint_y, 6)),
                Point2::new(fraction(4, 3), fraction(-endpoint_y, 6)),
                end,
            ];
            let weights = vec![Real::one(), Real::from(2_i8), Real::from(2_i8), Real::one()];
            if family == 5 {
                Curve2::from(
                    RationalBezier2::try_new(controls, weights)
                        .expect("the tangent rational Bezier has positive weights"),
                )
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
            Curve2::from(LineSeg2::try_new(point(4, endpoint_y), point(4, outer_y)).unwrap()),
            Curve2::from(LineSeg2::try_new(point(4, outer_y), point(-4, outer_y)).unwrap()),
            Curve2::from(LineSeg2::try_new(point(-4, outer_y), point(-4, endpoint_y)).unwrap()),
        ]
    } else {
        vec![
            crate::support::under(&PredicatePolicy::STRICT, || tangent.reversed())
                .expect("the tangent carrier reverses exactly")
                .into_value(),
            Curve2::from(LineSeg2::try_new(point(-4, endpoint_y), point(-4, outer_y)).unwrap()),
            Curve2::from(LineSeg2::try_new(point(-4, outer_y), point(4, outer_y)).unwrap()),
            Curve2::from(LineSeg2::try_new(point(4, outer_y), point(4, endpoint_y)).unwrap()),
        ]
    };
    CurveRegion2::try_from_boundary_paths_with_loop_semantics(
        &[CurvePath2::try_new(curves).expect("the tangent fixture boundary is connected")],
        &[CurveRegionLoopRole::Material],
        &[FillRule::NonZero],
    )
    .expect("the tangent fixture bounds a simple exact region")
}

/// Require a line overlap or a nontransverse origin contact before building each Boolean batch.
#[test]
fn deterministic_tangent_curve_family_pair_matrix_completes() {
    for first_family in 0_u8..8 {
        let first = tangent_family_region(first_family, true, 8);
        for second_family in 0_u8..8 {
            let second = tangent_family_region(second_family, false, -8);
            let label = format!("deterministic tangent family pair {first_family}/{second_family}");
            let evidence =
                crate::support::under(&PredicatePolicy::STRICT, || first.intersect_region(&second))
                    .unwrap_or_else(|error| panic!("{label}: exact intersection failed: {error}"))
                    .into_value();
            if first_family == 0 && second_family == 0 {
                assert!(
                    evidence.overlaps().iter().any(|overlap| {
                        overlap.first().carrier_index() == 0
                            && overlap.second().carrier_index() == 4
                    }),
                    "{label}: the coincident line pair must retain overlap evidence"
                );
            } else {
                let origin = point(0, 0);
                assert!(
                    evidence.contacts().iter().any(|contact| {
                        matches!((contact.point()).and_then(|point| point.coordinates()), Some(point) if point == &origin) && !contact.is_certified_transverse()
                    }),
                    "{label}: the selected pair must retain its nontransverse contact"
                );
            }
            exact_boolean_results(
                &label,
                &first,
                &second,
                first_family >= 2 || second_family >= 2,
            )
            .unwrap_or_else(|failure| panic!("{failure}"));
        }
    }
}

/// Require overlap evidence for sixteen equal-image family combinations, including mixed Bézier and spline carriers.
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
        let evidence =
            crate::support::under(&PredicatePolicy::STRICT, || first.intersect_region(&second))
                .unwrap_or_else(|error| panic!("{label}: exact intersection failed: {error}"))
                .into_value();
        assert!(
            evidence.overlaps().iter().any(|overlap| {
                if first_family == 0 {
                    overlap.first().carrier_index() == 0 && overlap.second().carrier_index() == 4
                } else {
                    overlap.first().curve().family() != hypercurve::CurveFamily2::Line
                        && overlap.second().curve().family() != hypercurve::CurveFamily2::Line
                }
            }),
            "{label}: the selected coincident image must retain overlap evidence"
        );
        exact_boolean_results(
            &label,
            &first,
            &second,
            first_family >= 2 || second_family >= 2,
        )
        .unwrap_or_else(|failure| panic!("{failure}"));
    }
}

proptest! {
    #![proptest_config(exact_boolean_fuzz_config())]

    /// Replay and shrink generated regions whose batch or individual Boolean construction fails or disagrees.
    #[test]
    fn generated_exact_curve_region_booleans_complete_and_match_immediate_results(
        case in generated_boolean_case_strategy(),
    ) {
        let first = generated_region(&case.first);
        let second = generated_region(&case.second);
        exact_boolean_results("generated exact curve-region pair", &first, &second, true)
            .map_err(TestCaseError::fail)?;
    }
}
