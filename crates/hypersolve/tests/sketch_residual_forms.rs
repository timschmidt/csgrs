//! Exact values, guards and source diagnostics for sketch relations with no proposal forms.

use hyperreal::Real;
use hypersolve::SketchResidualFormKind::{self, *};
use hypersolve::{
    ConstraintKind::{self, Equality, GreaterOrEqual, GreaterThan, LessOrEqual, Soft},
    SketchConstraintHandle, SketchConstraintKind, SketchEntityHandle, SketchGeneratedRowStatus,
    SketchParameterHandle, SketchResidualFormRole, SketchResidualFormsStatus, SketchSolveProblem,
    certify_candidate, context_from_problem,
};

include!("support/hidden_positive.rs");

/// Check the raw value before inequality sign normalization, then check the
/// corresponding candidate decision. An earlier unrelated source must not
/// shift the form order or the indices used for replay.
fn check(
    sketch: &SketchSolveProblem,
    source: SketchConstraintHandle,
    expected: &[(SketchResidualFormKind, ConstraintKind, i32)],
) {
    let report = sketch.residual_forms_for_constraint(source);
    assert_eq!(report.constraint, source);
    assert_eq!(report.status, SketchResidualFormsStatus::Generated);
    assert!(report.diagnostics.is_empty());
    assert_eq!(report.forms.len(), expected.len());
    let lowered = sketch.lower_to_problem();
    let context = context_from_problem(&lowered.problem);
    let replay = certify_candidate(&lowered.problem.analyze(), &context);
    let rows: Vec<_> = lowered
        .rows
        .iter()
        .filter(|row| row.constraint == source)
        .collect();
    assert_eq!(rows.len(), expected.len());
    for ((row, form), &(kind, comparison, value)) in rows.iter().zip(&report.forms).zip(expected) {
        let index = row.residual_index.unwrap();
        let constraint = &lowered.problem.constraints[index];
        assert_eq!(form.kind, kind);
        assert_eq!(form.role, SketchResidualFormRole::ExactProof);
        assert_eq!(form.strategy, row.strategy);
        assert_eq!(form.residual, constraint.residual);
        assert_eq!(constraint.kind, comparison);
        assert_eq!(
            form.residual.eval_real(context.bindings()).unwrap(),
            Real::from(value)
        );
        let satisfied = match comparison {
            Equality | Soft => value == 0,
            GreaterOrEqual => value >= 0,
            GreaterThan => value > 0,
            LessOrEqual => value <= 0,
        };
        assert_eq!(replay.rows[index].constraint_index, index);
        assert_eq!(
            replay.rows[index].status.is_certified_satisfied(),
            satisfied
        );
        assert_eq!(
            replay.rows[index].status.is_certified_violation(),
            !satisfied
        );
    }
}

/// Check both dimensions, horizontal and vertical signs, and midpoint and
/// reflection coordinates away from the axes of the world frame.
#[test]
fn coordinate_relations_keep_axis_order() {
    let mut s = SketchSolveProblem::new();
    let a = s.add_point2d("a", 1.into(), 2.into());
    let b = s.add_point2d("b", 4.into(), 6.into());
    let p = s.add_point2d("p", 2.into(), 5.into());
    let line = s.add_line_segment2("line", a, b);
    let h = s.add_points_coincident("xy", a, b);
    check(
        &s,
        h,
        &[
            (CoordinateDifference, Equality, -3),
            (CoordinateDifference, Equality, -4),
        ],
    );
    let h = s.add_horizontal("horizontal", line);
    check(&s, h, &[(CoordinateDifference, Equality, -4)]);
    let h = s.add_vertical("vertical", line);
    check(&s, h, &[(CoordinateDifference, Equality, -3)]);
    let h = s.add_at_midpoint2("midpoint", p, a, b);
    check(
        &s,
        h,
        &[
            (MidpointCoordinateDifference, Equality, -1),
            (MidpointCoordinateDifference, Equality, 2),
        ],
    );
    let h = s.add_symmetric_horizontal2("horizontal mirror", a, b, 4.into());
    check(
        &s,
        h,
        &[
            (CoordinateDifference, Equality, -3),
            (AxisSymmetryMirrorSum, Equality, 0),
        ],
    );
    let h = s.add_symmetric_vertical2("vertical mirror", a, b, 3.into());
    check(
        &s,
        h,
        &[
            (CoordinateDifference, Equality, -4),
            (AxisSymmetryMirrorSum, Equality, -1),
        ],
    );
    let a3 = s.add_point3d("a3", 1.into(), 2.into(), 3.into());
    let b3 = s.add_point3d("b3", 2.into(), 4.into(), 6.into());
    let h = s.add_points_coincident("xyz", a3, b3);
    check(
        &s,
        h,
        &[
            (CoordinateDifference, Equality, -1),
            (CoordinateDifference, Equality, -2),
            (CoordinateDifference, Equality, -3),
        ],
    );
}

/// A repeated endpoint gives zero determinant and dot product. Its zero
/// squared length must still fail the strict denominator and direction tests.
#[test]
fn singular_lines_preserve_strict_guards() {
    let mut s = SketchSolveProblem::new();
    let a = s.add_point2d("a", 1.into(), 2.into());
    let b = s.add_point2d("b", 4.into(), 6.into());
    let line = s.add_line_segment2("line", a, b);
    let zero = s.add_line_segment2("collapsed", b, b);
    let reverse = s.add_line_segment2("reverse", b, a);
    let c = s.add_point2d("c", 4.into(), 2.into());
    let horizontal = s.add_line_segment2("horizontal", a, c);
    let h = s.add_parallel_lines2("cross", line, horizontal);
    check(
        &s,
        h,
        &[
            (DirectionCrossProductPolynomial, Equality, -12),
            (PositiveDirectionLengthSquared, GreaterThan, 25),
            (PositiveDirectionLengthSquared, GreaterThan, 9),
        ],
    );
    let h = s.add_symmetric_line2("offset", b, c, line);
    check(
        &s,
        h,
        &[
            (LineSymmetryMidpointOnAxisPolynomial, Equality, 12),
            (LineSymmetryPerpendicularOffsetPolynomial, Equality, 16),
            (PositiveDirectionLengthSquared, GreaterThan, 25),
        ],
    );
    let h = s.add_parallel_lines2("parallel", line, zero);
    check(
        &s,
        h,
        &[
            (DirectionCrossProductPolynomial, Equality, 0),
            (PositiveDirectionLengthSquared, GreaterThan, 25),
            (PositiveDirectionLengthSquared, GreaterThan, 0),
        ],
    );
    let h = s.add_perpendicular_lines2("perpendicular", zero, line);
    check(
        &s,
        h,
        &[
            (DirectionDotProductPolynomial, Equality, 0),
            (PositiveDirectionLengthSquared, GreaterThan, 0),
            (PositiveDirectionLengthSquared, GreaterThan, 25),
        ],
    );
    let h = s.add_same_direction_lines2("orientation", line, reverse);
    check(
        &s,
        h,
        &[
            (DirectionCrossProductPolynomial, Equality, 0),
            (DirectionSameOrientationPredicate, GreaterThan, -25),
        ],
    );
    let h = s.add_symmetric_line2("axis", a, b, zero);
    check(
        &s,
        h,
        &[
            (LineSymmetryMidpointOnAxisPolynomial, Equality, 0),
            (LineSymmetryPerpendicularOffsetPolynomial, Equality, 0),
            (PositiveDirectionLengthSquared, GreaterThan, 0),
        ],
    );
    let h = s.add_length_ratio_lines2("ratio", zero, zero, 1.into(), 2.into());
    check(
        &s,
        h,
        &[
            (SquaredLineLengthRatioPolynomial, Equality, 0),
            (PositiveDenominatorLengthSquared, GreaterThan, 0),
        ],
    );
}

/// For lengths five and three, a difference of minus two satisfies the
/// squared equation and ordering guard. Only the final sign rejects it.
#[test]
fn metric_forms_preserve_unsquared_witnesses() {
    let mut s = SketchSolveProblem::new();
    let a = s.add_point2d("a", 1.into(), 2.into());
    let b = s.add_point2d("b", 4.into(), 6.into());
    let c = s.add_point2d("c", 4.into(), 2.into());
    let long = s.add_line_segment2("long", a, b);
    let short = s.add_line_segment2("short", a, c);
    let h = s.add_equal_length_lines2("length", long, short);
    check(
        &s,
        h,
        &[(SquaredLineLengthEqualityPolynomial, Equality, 16)],
    );
    let h = s.add_length_ratio_lines2("ratio", long, short, 5.into(), 3.into());
    check(
        &s,
        h,
        &[
            (SquaredLineLengthRatioPolynomial, Equality, 0),
            (PositiveDenominatorLengthSquared, GreaterThan, 9),
        ],
    );
    let d = s.add_distance("d", (-2).into());
    let h = s.add_length_difference_lines2("difference", long, short, d);
    check(
        &s,
        h,
        &[
            (SquaredLineLengthDifferencePolynomial, Equality, 0),
            (LineLengthDifferenceBranchPredicate, GreaterOrEqual, 12),
            (NonnegativeLengthDifference, GreaterOrEqual, -2),
        ],
    );
    let r = s.add_distance("radius", 5.into());
    let circle = s.add_circle2("circle", a, d);
    let arc = s.add_arc_of_circle2("arc", a, b, c, r);
    let h = s.add_equal_radius2("radius equality", circle, arc);
    check(&s, h, &[(RadiusDifference, Equality, -7)]);
}

/// Inclusive parameter bounds keep their directions. A zero objective
/// weight cannot erase the raw difference from exact replay.
#[test]
fn scalar_forms_preserve_comparison_and_soft_replay() {
    let mut s = SketchSolveProblem::new();
    let x = s.add_parameter("x", 3.into());
    let y = s.add_parameter("y", 5.into());
    let h = s.add_parameter_range("both", x, Some(3.into()), Some(5.into()));
    check(
        &s,
        h,
        &[
            (ParameterLowerBound, GreaterOrEqual, 0),
            (ParameterUpperBound, LessOrEqual, -2),
        ],
    );
    let h = s.add_parameter_range("upper", x, None, Some(2.into()));
    check(&s, h, &[(ParameterUpperBound, LessOrEqual, 1)]);
    let h = s.add_parameter_range("lower", x, Some(4.into()), None);
    check(&s, h, &[(ParameterLowerBound, GreaterOrEqual, -1)]);
    let h = s.add_parameter_ordering("order", x, y);
    check(&s, h, &[(ParameterOrdering, GreaterOrEqual, 2)]);
    let h = s.add_parameter_margin("margin", x, y, 3.into());
    check(&s, h, &[(ParameterMargin, GreaterOrEqual, -1)]);
    let h = s.add_stay_near_parameter("stay", x, 7.into(), 0.into());
    check(&s, h, &[(StayNearParameter, Soft, -4)]);
}

/// A reference skips lookup. A driving range without bounds must still
/// resolve its parameter. Inactivity affects replay alone.
#[test]
fn extraction_distinguishes_reference_inactive_and_unbounded() {
    let mut s = SketchSolveProblem::new();
    let x = s.add_parameter("x", 3.into());
    let stale = SketchParameterHandle(u32::MAX);
    let reference = s.add_constraint(
        "ref",
        SketchConstraintKind::ParameterOrdering {
            lower: stale,
            upper: x,
        },
        true,
        true,
    );
    let unrestricted = s.add_parameter_range("free", x, None, None);
    let bad = s.add_parameter_range("bad", stale, None, None);
    let inactive = s.add_constraint(
        "off",
        SketchConstraintKind::ParameterOrdering { lower: x, upper: x },
        false,
        false,
    );
    for h in [reference, unrestricted] {
        let report = s.residual_forms_for_constraint(h);
        assert_eq!(report.status, SketchResidualFormsStatus::ReferenceOnly);
        assert!(report.forms.is_empty() && report.diagnostics.is_empty());
    }
    let report = s.residual_forms_for_constraint(bad);
    assert_eq!(report.status, SketchResidualFormsStatus::InvalidInputs);
    assert_eq!(
        report.diagnostics[0].status,
        SketchGeneratedRowStatus::MissingParameter(stale)
    );
    let report = s.residual_forms_for_constraint(inactive);
    assert_eq!(report.status, SketchResidualFormsStatus::Generated);
    assert_eq!(report.forms.len(), 1);
    let problem = s.lower_to_problem().problem;
    assert!(!problem.constraints[0].active);
    assert!(
        certify_candidate(&problem.analyze(), &context_from_problem(&problem))
            .rows
            .is_empty()
    );
}

/// Check both operand diagnostics and validation order. Structural uncertainty
/// about an exact positive scalar must survive without a sign guess.
#[test]
fn validation_preserves_failure_and_unresolved_signs() {
    let mut s = SketchSolveProblem::new();
    let missing = SketchEntityHandle(u32::MAX);
    let stale = SketchParameterHandle(u32::MAX);
    let point = s.add_point2d("p", 0.into(), 0.into());
    let spatial = s.add_point3d("q", 0.into(), 0.into(), 0.into());
    let wrong = s.add_points_coincident("mixed", point, spatial);
    let pair = s.add_parallel_lines2("bad pair", point, missing);
    let invalid =
        s.add_length_ratio_lines2("zero denominator", missing, missing, 1.into(), 0.into());
    let ratio = s.add_length_ratio_lines2(
        "unknown denominator",
        missing,
        missing,
        1.into(),
        hidden_positive(),
    );
    let margin = s.add_parameter_margin("unknown margin", stale, stale, hidden_positive());
    let lowered = s.lower_to_problem();
    for h in [wrong, pair, invalid, ratio, margin] {
        let report = s.residual_forms_for_constraint(h);
        let expected = if h == ratio || h == margin {
            SketchResidualFormsStatus::UnresolvedExactBound
        } else {
            SketchResidualFormsStatus::InvalidInputs
        };
        assert_eq!(report.status, expected);
        assert!(report.forms.is_empty());
        assert_eq!(report.diagnostics.len(), if h == pair { 2 } else { 1 });
        assert_eq!(
            report.diagnostics,
            lowered
                .rows
                .iter()
                .filter(|r| r.constraint == h)
                .cloned()
                .collect::<Vec<_>>()
        );
    }
}
