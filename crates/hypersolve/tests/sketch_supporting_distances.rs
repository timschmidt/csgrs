//! Candidate-dependent domains for unsigned distances to infinite supporting lines.

use hypersolve::{
    CertifiedCandidateStatus, SketchConstraintHandle, SketchResidualFormKind,
    SketchResidualFormRole, SketchResidualFormsStatus, SketchSolveProblem, certify_candidate,
    context_from_problem,
};

/// Replay one edited coordinate against the original lowering. Report exactly the source
/// constraints whose rows prove a violation, including repeated uses of a shared line.
/// All remaining rows must be certified satisfied. Compare each reported exact
/// form with its executable row in order, including supporting-line domain guards.
fn check_candidate(
    sketch: &SketchSolveProblem,
    parameter: &str,
    value: i32,
    expected: &[SketchConstraintHandle],
) {
    let lowering = sketch.lower_to_problem();
    let problem = &lowering.problem;
    let analysis = problem.analyze();
    let initial = context_from_problem(problem);
    assert!(certify_candidate(&analysis, &initial).all_satisfied());
    let mut changed = initial.clone();
    let variable = problem
        .variables
        .iter()
        .find(|var| var.name == parameter)
        .unwrap();
    changed.bind(variable.symbol, value.into());
    let replay = certify_candidate(&analysis, &changed);
    let failed: Vec<_> = lowering
        .rows
        .iter()
        .filter_map(|row| {
            let index = row.residual_index?;
            matches!(
                replay.rows[index].status,
                CertifiedCandidateStatus::CertifiedViolation { .. }
            )
            .then_some(row.constraint)
        })
        .collect();
    assert_eq!(failed, expected);
    assert_eq!(
        replay.certified_satisfied_rows + failed.len(),
        replay.rows.len()
    );
    assert_eq!(replay.all_satisfied(), expected.is_empty());
    assert!(certify_candidate(&analysis, &initial).all_satisfied());
    for constraint in sketch.constraints() {
        let forms = sketch.residual_forms_for_constraint(constraint.handle);
        if matches!(
            constraint.kind,
            hypersolve::SketchConstraintKind::ProjectedPointLineDistanceRange {
                lower: None,
                upper: None,
                ..
            }
        ) {
            assert_eq!(forms.status, SketchResidualFormsStatus::ReferenceOnly);
            assert!(forms.forms.is_empty());
            continue;
        }
        assert_eq!(forms.status, SketchResidualFormsStatus::Generated);
        let reported: Vec<_> = forms
            .forms
            .iter()
            .filter(|form| form.role == SketchResidualFormRole::ExactProof)
            .collect();
        let lowered: Vec<_> = lowering
            .rows
            .iter()
            .filter(|row| row.constraint == constraint.handle)
            .collect();
        assert_eq!(reported.len(), lowered.len());
        for (form, source) in reported.into_iter().zip(lowered) {
            let row = &problem.constraints[source.residual_index.unwrap()];
            assert_eq!(form.residual, row.residual);
            assert_eq!(form.strategy, source.strategy);
            if row.kind == hypersolve::ConstraintKind::GreaterThan {
                assert_eq!(
                    form.kind,
                    hypersolve::SketchResidualFormKind::PositiveDenominatorLengthSquared
                );
            }
            if row.kind == hypersolve::ConstraintKind::GreaterOrEqual
                && matches!(
                    constraint.kind,
                    hypersolve::SketchConstraintKind::PointLineDistance2 { .. }
                        | hypersolve::SketchConstraintKind::ProjectedPointLineDistance { .. }
                )
            {
                assert_eq!(
                    form.kind,
                    hypersolve::SketchResidualFormKind::NonnegativePointLineDistance
                );
            }
        }
    }
}

/// A point beyond both segment endpoints is two units from their horizontal supports.
/// Each denominator must survive rebinding, and reversing a regular support is valid.
#[test]
fn planar_metrics_recheck_both_supports_and_the_unsigned_target() {
    let mut sketch = SketchSolveProblem::new();
    let o = sketch.add_point2d("origin", 0.into(), 0.into());
    let a = sketch.add_point2d("first", 1.into(), 0.into());
    let b = sketch.add_point2d("second", 2.into(), 0.into());
    let p = sketch.add_point2d("query", 5.into(), 2.into());
    let up = sketch.add_point2d("up", 0.into(), 2.into());
    let first = sketch.add_line_segment2("first support", o, a);
    let second = sketch.add_line_segment2("second support", o, b);
    let length = sketch.add_line_segment2("length", o, up);
    let target = sketch.add_distance("target", 2.into());
    let direct = sketch.add_point_line_distance2("distance", p, first, target);
    let compared =
        sketch.add_equal_length_point_line_distance2("length comparison", length, p, first);
    let both = sketch.add_equal_point_line_distances2("compare supports", p, first, p, second);

    check_candidate(&sketch, "first.x", 0, &[direct, compared, both]);
    check_candidate(&sketch, "second.x", 0, &[both]);
    check_candidate(&sketch, "target.value", -2, &[direct]);
    check_candidate(&sketch, "first.x", -1, &[]);
}

/// The normal displacement (−8, 6) has length ten and is perpendicular to (3, 4).
/// Compare it with a segment of length nine and with distance six to a vertical line.
/// Both cleared equalities are nonzero, so the sign and scale of each expression are observable.
#[test]
fn planar_comparison_forms_keep_each_denominator_and_operand_order() {
    use SketchResidualFormKind::{
        PositiveDenominatorLengthSquared, SquaredEqualPointLineDistancesPolynomial,
        SquaredLineLengthPointLineDistancePolynomial,
    };

    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point2d("origin", 0.into(), 0.into());
    let a = sketch.add_point2d("oblique end", 3.into(), 4.into());
    let b = sketch.add_point2d("vertical end", 0.into(), 2.into());
    let c = sketch.add_point2d("measured end", 9.into(), 0.into());
    let p = sketch.add_point2d("normal displacement", (-8).into(), 6.into());
    let q = sketch.add_point2d("beyond vertical end", 6.into(), 21.into());
    let first = sketch.add_line_segment2("oblique support", origin, a);
    let second = sketch.add_line_segment2("vertical support", origin, b);
    let length = sketch.add_line_segment2("length nine", origin, c);
    let one = sketch.add_equal_length_point_line_distance2("segment to support", length, p, first);
    let two = sketch.add_equal_point_line_distances2("compare supports", p, first, q, second);
    let lowering = sketch.lower_to_problem();
    let context = context_from_problem(&lowering.problem);
    for (handle, expected) in [
        (
            one,
            &[
                (SquaredLineLengthPointLineDistancePolynomial, -475),
                (PositiveDenominatorLengthSquared, 25),
            ][..],
        ),
        (
            two,
            &[
                (SquaredEqualPointLineDistancesPolynomial, 6400),
                (PositiveDenominatorLengthSquared, 25),
                (PositiveDenominatorLengthSquared, 4),
            ][..],
        ),
    ] {
        let report = sketch.residual_forms_for_constraint(handle);
        assert_eq!(report.constraint, handle);
        assert_eq!(report.status, SketchResidualFormsStatus::Generated);
        assert!(report.diagnostics.is_empty());
        assert_eq!(report.forms.len(), expected.len());
        for (form, &(kind, value)) in report.forms.iter().zip(expected) {
            assert_eq!(form.kind, kind);
            assert_eq!(form.role, SketchResidualFormRole::ExactProof);
            assert_eq!(
                form.residual.eval_real(context.bindings()).unwrap(),
                hyperreal::Real::from(value)
            );
        }
    }
}

/// A spatial line remains regular when its XY projection collapses. Exercise each projected
/// distance consumer independently of the line's nonzero height and of unrestricted metadata.
#[test]
fn projected_metrics_recheck_only_the_supports_they_measure() {
    let mut sketch = SketchSolveProblem::new();
    let o = sketch.add_point3d("origin", 0.into(), 0.into(), 0.into());
    let a = sketch.add_point3d("first", 1.into(), 0.into(), 3.into());
    let b = sketch.add_point3d("second", 2.into(), 0.into(), 7.into());
    let p = sketch.add_point3d("query", 5.into(), 2.into(), 11.into());
    let up = sketch.add_point3d("up", 0.into(), 2.into(), 13.into());
    let normal = sketch.add_normal3d("normal", 1.into(), 0.into(), 0.into(), 0.into());
    let plane = sketch.add_workplane("XY", o, normal);
    let first = sketch.add_line_segment3("first support", o, a);
    let second = sketch.add_line_segment3("second support", o, b);
    let length = sketch.add_line_segment3("length", o, up);
    let target = sketch.add_distance("target", 2.into());
    let center = sketch.add_point2d("center", 0.into(), 0.into());
    let radius = sketch.add_distance("radius", 2.into());
    let circle = sketch.add_circle2("circle", center, radius);

    let direct = sketch.add_projected_point_line_distance("distance", plane, p, first, target);
    let radial =
        sketch.add_projected_point_line_radius_equality3("radius", plane, p, first, circle);
    let lower = sketch.add_projected_point_line_distance_range(
        "lower",
        plane,
        p,
        first,
        Some(2.into()),
        None,
    );
    let upper = sketch.add_projected_point_line_distance_range(
        "upper",
        plane,
        p,
        first,
        None,
        Some(2.into()),
    );
    let equal = sketch.add_projected_point_line_distance_range(
        "inclusive",
        plane,
        p,
        first,
        Some(2.into()),
        Some(2.into()),
    );
    sketch.add_projected_point_line_distance_range("unrestricted", plane, p, first, None, None);
    let segment =
        sketch.add_projected_equal_length_point_line_distance3("segment", plane, length, p, first);
    let pair = sketch.add_projected_equal_point_distance_point_line_distance3(
        "point pair",
        plane,
        o,
        up,
        p,
        first,
    );
    let both = sketch.add_projected_equal_point_line_distances3(
        "compare supports",
        plane,
        p,
        first,
        p,
        second,
    );

    check_candidate(
        &sketch,
        "first.x",
        0,
        &[direct, radial, lower, upper, equal, segment, pair, both],
    );
    check_candidate(&sketch, "second.x", 0, &[both]);
    check_candidate(&sketch, "target.value", -2, &[direct]);
    check_candidate(&sketch, "first.x", -1, &[]);
}

/// A zero compared length can equal zero distance to an infinite regular line.
/// Only the measured support needs a positive denominator. This checks executable
/// rows on the rebound candidate, independently of construction preflight.
#[test]
fn zero_compared_length_on_a_regular_support_satisfies_the_metric() {
    let mut planar = SketchSolveProblem::new();
    let o = planar.add_point2d("origin", 0.into(), 0.into());
    let x = planar.add_point2d("end", 1.into(), 0.into());
    let p = planar.add_point2d("query", 3.into(), 0.into());
    let t = planar.add_point2d("length end", 0.into(), 0.into());
    let support = planar.add_line_segment2("support", o, x);
    let length = planar.add_line_segment2("length", o, t);
    let comparison = planar.add_equal_length_point_line_distance2("compare", length, p, support);
    check_candidate(&planar, "length end.x", 1, &[comparison]);
    check_candidate(&planar, "end.x", 0, &[comparison]);

    let mut projected = SketchSolveProblem::new();
    let o = projected.add_point3d("origin", 0.into(), 0.into(), 0.into());
    let x = projected.add_point3d("end", 1.into(), 0.into(), 3.into());
    let p = projected.add_point3d("query", 3.into(), 0.into(), 5.into());
    let t = projected.add_point3d("length end", 0.into(), 0.into(), 7.into());
    let frame = projected.add_normal3d("normal", 1.into(), 0.into(), 0.into(), 0.into());
    let plane = projected.add_workplane("XY", o, frame);
    let support = projected.add_line_segment3("support", o, x);
    let length = projected.add_line_segment3("length", o, t);
    let comparison = projected
        .add_projected_equal_length_point_line_distance3("compare", plane, length, p, support);
    check_candidate(&projected, "length end.x", 1, &[comparison]);
    check_candidate(&projected, "end.x", 0, &[comparison]);
}

/// A point on the extension of a regular support has distance zero. Giving an off-line point
/// the negative of its true distance must reject the construction in either coordinate system.
#[test]
fn construction_rejects_negative_distances_and_accepts_zero_on_the_extension() {
    for (height, value) in [(0, 0), (-3, 3), (-3, -3)] {
        let mut planar = SketchSolveProblem::new();
        let o = planar.add_point2d("origin", 0.into(), 0.into());
        let x = planar.add_point2d("endpoint", 1.into(), 0.into());
        let p = planar.add_point2d("query", 5.into(), height.into());
        let line = planar.add_line_segment2("line", o, x);
        let target = planar.add_distance("unsigned distance", value.into());
        planar.add_point_line_distance2("distance", p, line, target);

        let mut spatial = SketchSolveProblem::new();
        let o = spatial.add_point3d("origin", 0.into(), 0.into(), 0.into());
        let x = spatial.add_point3d("endpoint", 1.into(), 0.into(), 2.into());
        let p = spatial.add_point3d("query", 5.into(), height.into(), 7.into());
        let normal = spatial.add_normal3d("normal", 1.into(), 0.into(), 0.into(), 0.into());
        let plane = spatial.add_workplane("XY", o, normal);
        let line = spatial.add_line_segment3("line", o, x);
        let target = spatial.add_distance("unsigned distance", value.into());
        spatial.add_projected_point_line_distance("distance", plane, p, line, target);
        for sketch in [planar, spatial] {
            let certificate = hypersolve::certify_sketch_construction(&sketch);
            assert_eq!(
                certificate.status(),
                if value < 0 {
                    hypersolve::SketchConstructionCertificateStatus::ReplayRejected
                } else {
                    hypersolve::SketchConstructionCertificateStatus::Certified
                }
            );
            assert_eq!(
                certificate.residual_replay().certified_violation_rows,
                usize::from(value < 0)
            );
        }
    }
}
