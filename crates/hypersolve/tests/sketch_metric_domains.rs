//! Domain boundaries lost when a sketch metric is squared or its denominator cleared.

use hypersolve::{
    ConstraintKind, SketchConstructionCertificateStatus, SketchResidualFormsStatus,
    SketchSolveProblem, certify_sketch_construction,
};

/// Scalar input to one of the two ordered length relations under test.
#[derive(Clone, Copy)]
enum Metric {
    /// Quotient with a nonnegative numerator and a positive scalar denominator.
    Ratio(
        /// Exact numerator of the expected length quotient.
        i32,
        /// Exact denominator, independent of the second measured length.
        i32,
    ),
    /// Nonnegative difference between the first length and the second.
    Difference(
        /// Candidate distance parameter, including invalid negative values.
        i32,
    ),
}

/// Exercise planar segments, projected spatial segments and projected point pairs on the
/// same scalar lengths. Each spatial endpoint has a different height from the origin so
/// zero projected length can occur even on a regular spatial segment.
fn check_metrics(first: i32, second: i32, metric: Metric, valid: bool) {
    let mut planar = SketchSolveProblem::new();
    let p = planar.add_point2d("origin", 0.into(), 0.into());
    let a = planar.add_point2d("first", first.into(), 0.into());
    let b = planar.add_point2d("second", second.into(), 0.into());
    let line1 = planar.add_line_segment2("first planar", p, a);
    let line2 = planar.add_line_segment2("second planar", p, b);
    let mut spatial = SketchSolveProblem::new();
    let q = spatial.add_point3d("plane origin", 0.into(), 0.into(), 0.into());
    let u = spatial.add_point3d("first spatial", first.into(), 0.into(), 2.into());
    let v = spatial.add_point3d("second spatial", second.into(), 0.into(), 7.into());
    let line3 = spatial.add_line_segment3("first spatial line", q, u);
    let line4 = spatial.add_line_segment3("second spatial line", q, v);
    let normal = spatial.add_normal3d("unit", 1.into(), 0.into(), 0.into(), 0.into());
    let plane = spatial.add_workplane("XY", q, normal);
    let mut pairs = spatial.clone();
    let (planar_handle, spatial_handle, pair_handle) = match metric {
        Metric::Ratio(num, den) => (
            planar.add_length_ratio_lines2("ratio", line1, line2, num.into(), den.into()),
            spatial.add_projected_length_ratio_lines3(
                "ratio",
                plane,
                line3,
                line4,
                num.into(),
                den.into(),
            ),
            pairs.add_projected_point_distance_ratio3(
                "ratio",
                plane,
                (q, u),
                (q, v),
                num.into(),
                den.into(),
            ),
        ),
        Metric::Difference(value) => {
            let planar_distance = planar.add_distance("difference", value.into());
            let spatial_distance = spatial.add_distance("difference", value.into());
            let point_distance = pairs.add_distance("difference", value.into());
            (
                planar.add_length_difference_lines2("difference", line1, line2, planar_distance),
                spatial.add_projected_length_difference_lines3(
                    "difference",
                    plane,
                    line3,
                    line4,
                    spatial_distance,
                ),
                pairs.add_projected_point_distance_difference3(
                    "difference",
                    plane,
                    (q, u),
                    (q, v),
                    point_distance,
                ),
            )
        }
    };
    for (sketch, handle, projected) in [
        (spatial, spatial_handle, true),
        (pairs, pair_handle, true),
        (planar, planar_handle, false),
    ] {
        let certificate = certify_sketch_construction(&sketch);
        let expected = if !projected && (first == 0 || second == 0) {
            SketchConstructionCertificateStatus::InvalidPreflight
        } else if valid {
            SketchConstructionCertificateStatus::Certified
        } else {
            SketchConstructionCertificateStatus::ReplayRejected
        };
        assert_eq!(certificate.status(), expected);
        assert_eq!(
            certificate.residual_replay().certified_violation_rows,
            usize::from(!valid)
        );
        let rows = &certificate.lowering().problem.constraints;
        let guard = rows.last().unwrap();
        assert_eq!(
            guard.kind,
            match metric {
                Metric::Ratio(..) => ConstraintKind::GreaterThan,
                Metric::Difference(_) => ConstraintKind::GreaterOrEqual,
            }
        );
        let forms = sketch.residual_forms_for_constraint(handle);
        assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
        assert_eq!(forms.forms.len(), rows.len());
        let replay = certificate.residual_replay();
        assert_eq!(
            replay.certified_satisfied_rows + replay.certified_violation_rows,
            rows.len()
        );
        let index = usize::from(projected);
        // Evaluate the factored polynomial on the known lengths. The solver
        // constructs it from squared lengths without extracting square roots.
        let expected = match metric {
            Metric::Ratio(n, d) => (first * d - second * n) * (first * d + second * n),
            Metric::Difference(d) => {
                ((first - second).pow(2) - d * d) * ((first + second).pow(2) - d * d)
            }
        };
        assert_eq!(rows[index].kind, ConstraintKind::Equality);
        assert_eq!(replay.rows[index].signed_residual, Some(expected.into()));
        if let Metric::Difference(d) = metric {
            let branch = first * first - second * second - d * d;
            assert_eq!(rows[index + 1].kind, ConstraintKind::GreaterOrEqual);
            assert_eq!(
                replay.rows[index + 1].signed_residual,
                Some((-branch).into())
            );
            assert_eq!(
                replay.rows[index + 1].status.is_certified_violation(),
                branch < 0
            );
        }
        for (form, row) in forms.forms.iter().zip(rows) {
            assert_eq!(form.role, hypersolve::SketchResidualFormRole::ExactProof);
            assert_eq!(form.residual, row.residual);
        }
        let proof = forms.forms.last().unwrap();
        assert_eq!(
            proof.kind,
            match metric {
                Metric::Ratio(..) =>
                    hypersolve::SketchResidualFormKind::PositiveDenominatorLengthSquared,
                Metric::Difference(_) =>
                    hypersolve::SketchResidualFormKind::NonnegativeLengthDifference,
            }
        );
    }
}

/// Zero over zero makes the squared equality vanish for every ratio, including zero.
#[test]
fn ratios_require_positive_denominator_length() {
    check_metrics(0, 0, Metric::Ratio(1, 1), false);
    check_metrics(0, 0, Metric::Ratio(0, 1), false);
    check_metrics(0, 3, Metric::Ratio(0, 1), true);
    check_metrics(1, 1, Metric::Ratio(0, 1), false);
    check_metrics(6, 3, Metric::Ratio(2, 1), true);
    check_metrics(6, 4, Metric::Ratio(3, 2), true);
    check_metrics(5, 4, Metric::Ratio(3, 2), false);
}

/// Lengths 7 and 4 have the ordered difference +3. Squaring alone also admits −3.
/// The same polynomial vanishes at the sum 11 and after reversing the operands.
/// Equal lengths and a zero shorter length are valid domain boundaries.
#[test]
fn ordered_differences_require_nonnegative_distance() {
    check_metrics(7, 4, Metric::Difference(-3), false);
    check_metrics(7, 4, Metric::Difference(3), true);
    check_metrics(7, 4, Metric::Difference(11), false);
    check_metrics(4, 7, Metric::Difference(3), false);
    check_metrics(7, 4, Metric::Difference(2), false);
    check_metrics(4, 4, Metric::Difference(0), true);
    check_metrics(4, 0, Metric::Difference(4), true);
}

/// Change the denominator length and the difference scalar after lowering. Each candidate must
/// satisfy the sign guards with its own bindings, including a later retry at the original point.
#[test]
fn metric_guards_follow_candidate_bindings() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point2d("origin", 0.into(), 0.into());
    let a = sketch.add_point2d("first", 6.into(), 0.into());
    let b = sketch.add_point2d("second", 3.into(), 0.into());
    let first = sketch.add_line_segment2("long", origin, a);
    let second = sketch.add_line_segment2("short", origin, b);
    let difference = sketch.add_distance("difference", 3.into());
    sketch.add_length_ratio_lines2("ratio", first, second, 2.into(), 1.into());
    sketch.add_length_difference_lines2("difference", first, second, difference);

    let problem = sketch.lower_to_problem().problem;
    let analysis = problem.analyze();
    let initial = hypersolve::context_from_problem(&problem);
    let mut changed = initial.clone();
    for (name, value) in [("first.x", 0), ("second.x", 0), ("difference.value", 0)] {
        let symbol = problem
            .variables
            .iter()
            .find(|v| v.name == name)
            .unwrap()
            .symbol;
        changed.bind(symbol, value.into());
    }
    let collapsed = hypersolve::certify_candidate(&analysis, &changed);
    assert_eq!(collapsed.certified_violation_rows, 1);
    assert!(matches!(
        collapsed.rows[1].status,
        hypersolve::CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    let mut negative = initial.clone();
    let parameter = problem
        .variables
        .iter()
        .find(|v| v.name == "difference.value")
        .unwrap();
    negative.bind(parameter.symbol, (-3).into());
    let rejected = hypersolve::certify_candidate(&analysis, &negative);
    assert_eq!(rejected.certified_violation_rows, 1);
    assert!(matches!(
        rejected.rows[4].status,
        hypersolve::CertifiedCandidateStatus::CertifiedViolation { .. }
    ));
    assert!(hypersolve::certify_candidate(&analysis, &initial).all_satisfied());
}

/// The principal angle of a radius-three semicircle is π and its length is 3π.
#[test]
fn minor_arc_length_scales_with_radius() {
    let mut sketch = SketchSolveProblem::new();
    let center = sketch.add_point2d("center", 0.into(), 0.into());
    let a = sketch.add_point2d("start", 3.into(), 0.into());
    let b = sketch.add_point2d("end", (-3).into(), 0.into());
    let radius = sketch.add_distance("radius", 3.into());
    let arc = sketch.add_arc_of_circle2("semicircle", center, a, b, radius);
    let end = sketch.add_point2d(
        "line end",
        hyperreal::Real::from(3) * hyperreal::Real::pi(),
        0.into(),
    );
    let line = sketch.add_line_segment2("arc length", center, end);
    sketch.add_equal_line_arc_length2("semicircle length", line, arc);
    assert!(certify_sketch_construction(&sketch).is_certified());
}

/// A segment normal to the frame has zero projected length. It may supply the length being
/// measured, but its projected endpoints cannot define a line for measuring distance.
#[test]
fn projected_length_comparison_requires_a_supporting_direction() {
    let mut source = SketchSolveProblem::new();
    let origin = source.add_point3d("origin", 0.into(), 0.into(), 0.into());
    let x = source.add_point3d("X", 2.into(), 0.into(), 0.into());
    let z = source.add_point3d("Z", 0.into(), 0.into(), 5.into());
    let point = source.add_point3d("query", 1.into(), 1.into(), 0.into());
    let horizontal = source.add_line_segment3("horizontal", origin, x);
    let vertical = source.add_line_segment3("vertical", origin, z);
    let normal = source.add_normal3d("unit", 1.into(), 0.into(), 0.into(), 0.into());
    let plane = source.add_workplane("XY", origin, normal);
    let mut invalid = source.clone();
    let handle = invalid.add_projected_equal_length_point_line_distance3(
        "invalid support",
        plane,
        horizontal,
        point,
        vertical,
    );
    let certificate = certify_sketch_construction(&invalid);
    assert_eq!(
        certificate.status(),
        SketchConstructionCertificateStatus::ReplayRejected
    );
    assert_eq!(certificate.residual_replay().certified_violation_rows, 1);
    let rows = &certificate.lowering().problem.constraints;
    assert_eq!(rows.last().unwrap().kind, ConstraintKind::GreaterThan);
    let forms = invalid.residual_forms_for_constraint(handle);
    assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
    assert_eq!(forms.forms.len(), rows.len());
    let guard = forms.forms.last().unwrap();
    assert_eq!(
        guard.kind,
        hypersolve::SketchResidualFormKind::PositiveDenominatorLengthSquared
    );
    assert_eq!(guard.residual, rows.last().unwrap().residual);

    source.add_projected_equal_length_point_line_distance3(
        "zero length",
        plane,
        vertical,
        x,
        horizontal,
    );
    assert!(certify_sketch_construction(&source).is_certified());
}

#[path = "../fuzz/fuzz_targets/support/sketch_projected_point_distance_difference.rs"]
mod projected_difference;
#[path = "../fuzz/fuzz_targets/support/sketch_projected_length_ratio.rs"]
mod projected_ratio;
#[path = "../fuzz/fuzz_targets/support/sketch_replay.rs"]
mod sketch_replay;

/// Both segments remain spatially regular when rebound to zero projected length.
/// The quotient guard must reject that candidate and the original ratio must still replay.
#[test]
fn replay_projected_ratio_denominator_regression() {
    projected_ratio::check(&[0; 16]);
}

/// At zero requested difference the longer pair is perturbed by one. Only its metric
/// equation fails. The mode byte also exercises the valid input and the wrong entity.
#[test]
fn replay_projected_point_difference_regression() {
    for mode in 0..4 {
        let mut input = [0; 14];
        input[0] = mode;
        projected_difference::check(&input);
    }
}
