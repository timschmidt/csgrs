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

/// The displacement (−2, 14) has determinant −50 with (3, 4). Reversing
/// the direction switches the vanishing proposal. Collapsing it makes both
/// proposals vanish even though replay must reject the supporting line.
#[test]
fn signed_proposals_scale_with_the_measured_direction() {
    use SketchResidualFormKind::{
        PointLineSignedDistanceNegativeProposal, PointLineSignedDistancePositiveProposal,
        ProjectedPointLineSignedDistanceNegativeProposal,
        ProjectedPointLineSignedDistancePositiveProposal,
    };
    for projected in [false, true] {
        let mut sketch = SketchSolveProblem::new();
        let target = sketch.add_distance("distance", 10.into());
        let (handle, coordinates, kinds) = if projected {
            let a = sketch.add_point3d("start", 7.into(), 1.into(), 2.into());
            let b = sketch.add_point3d("end", 11.into(), 4.into(), 6.into());
            let p = sketch.add_point3d("query", 23.into(), (-1).into(), 16.into());
            let line = sketch.add_line_segment3("line", a, b);
            let h = hyperreal::Real::from(hyperreal::Rational::fraction(1, 2).unwrap());
            let frame = sketch.add_normal3d("frame", h.clone(), h.clone(), h.clone(), h);
            let plane = sketch.add_workplane("YZ", a, frame);
            (
                sketch.add_projected_point_line_distance("gap", plane, p, line, target),
                ["end.y", "end.z"],
                [
                    ProjectedPointLineSignedDistancePositiveProposal,
                    ProjectedPointLineSignedDistanceNegativeProposal,
                ],
            )
        } else {
            let a = sketch.add_point2d("start", 1.into(), 2.into());
            let b = sketch.add_point2d("end", 4.into(), 6.into());
            let p = sketch.add_point2d("query", (-1).into(), 16.into());
            let line = sketch.add_line_segment2("line", a, b);
            (
                sketch.add_point_line_distance2("gap", p, line, target),
                ["end.x", "end.y"],
                [
                    PointLineSignedDistancePositiveProposal,
                    PointLineSignedDistanceNegativeProposal,
                ],
            )
        };
        let lowering = sketch.lower_to_problem();
        let analysis = lowering.problem.analyze();
        let mut context = context_from_problem(&lowering.problem);
        let report = sketch.residual_forms_for_constraint(handle);
        let offset = usize::from(projected);
        assert_eq!(report.forms.len(), offset + 5);
        let forms = &report.forms[offset..];
        for (scale, distance) in [(1_i32, 10), (-1, 10), (2, 9), (0, 10), (1, -10), (1, 10)] {
            for (name, value) in [
                (coordinates[0], 1 + 3 * scale),
                (coordinates[1], 2 + 4 * scale),
                ("distance.value", distance),
            ] {
                let var = lowering
                    .problem
                    .variables
                    .iter()
                    .find(|v| v.name == name)
                    .unwrap();
                context.bind(var.symbol, value.into());
            }
            let cross = -50 * scale;
            let scaled = distance * 5 * scale.abs();
            for (i, expected) in [cross - scaled, cross + scaled].into_iter().enumerate() {
                let proposal = &forms[1 + i];
                assert_eq!(proposal.kind, kinds[i]);
                assert_eq!(proposal.role, SketchResidualFormRole::ProposalOnly);
                assert_eq!(proposal.strategy, None);
                assert_eq!(
                    proposal.residual.eval_real(context.bindings()).unwrap(),
                    hyperreal::Real::from(expected)
                );
            }
            let replay = certify_candidate(&analysis, &context);
            assert_eq!(replay.rows.len(), offset + 3);
            assert_eq!(
                replay.certified_satisfied_rows + replay.certified_violation_rows,
                replay.rows.len()
            );
            let proof = &replay.rows[offset..];
            assert_eq!(proof[1].signed_residual, Some((-25 * scale * scale).into()));
            assert_eq!(proof[2].signed_residual, Some((-distance).into()));
            assert_eq!(
                proof[0].signed_residual,
                Some(((cross - scaled) * (cross + scaled)).into())
            );
            assert_eq!(
                proof[0].status.is_certified_satisfied(),
                scale == 0 || distance.abs() == 10
            );
            assert_eq!(proof[1].status.is_certified_violation(), scale == 0);
            assert_eq!(proof[2].status.is_certified_violation(), distance < 0);
            assert_eq!(replay.all_satisfied(), scale != 0 && distance == 10);
        }
    }
}

/// The first projected support has length five and distance ten, the second
/// length two and distance six. The compared length and radius magnitude are
/// nine. Check which quantity is subtracted after clearing each denominator.
#[test]
fn projected_comparisons_keep_their_cleared_sign_and_scale() {
    use SketchResidualFormKind::{
        SquaredProjectedEqualPointLineDistancesPolynomial as Supports,
        SquaredProjectedLineLengthPointLineDistancePolynomial as Segment,
        SquaredProjectedPointDistancePointLineDistancePolynomial as Pair,
        SquaredProjectedPointLineRadiusEqualityPolynomial as Radius,
    };
    let mut s = SketchSolveProblem::new();
    let o = s.add_point3d("origin", 0.into(), 0.into(), 0.into());
    let a = s.add_point3d("a", 3.into(), 4.into(), 8.into());
    let b = s.add_point3d("b", 0.into(), 2.into(), 7.into());
    let c = s.add_point3d("c", 9.into(), 0.into(), 6.into());
    let p = s.add_point3d("p", (-8).into(), 6.into(), 5.into());
    let q = s.add_point3d("q", 6.into(), 21.into(), 4.into());
    let normal = s.add_normal3d("normal", 1.into(), 0.into(), 0.into(), 0.into());
    let plane = s.add_workplane("XY", o, normal);
    let first = s.add_line_segment3("oblique", o, a);
    let second = s.add_line_segment3("vertical", o, b);
    let length = s.add_line_segment3("length", o, c);
    let center = s.add_point2d("center", 1.into(), 1.into());
    let radius = s.add_distance("radius", 9.into());
    let circle = s.add_circle2("circle", center, radius);
    let radial = s.add_projected_point_line_radius_equality3("radius", plane, p, first, circle);
    let segment =
        s.add_projected_equal_length_point_line_distance3("segment", plane, length, p, first);
    let pair =
        s.add_projected_equal_point_distance_point_line_distance3("pair", plane, o, c, p, first);
    let both = s.add_projected_equal_point_line_distances3("both", plane, p, first, q, second);
    let lowering = s.lower_to_problem();
    let context = context_from_problem(&lowering.problem);
    let replay = certify_candidate(&lowering.problem.analyze(), &context);
    assert_eq!(replay.certified_violation_rows, 4);
    assert_eq!(replay.certified_satisfied_rows, 9);
    let mut rows = lowering.rows.iter();
    for (handle, kind, values) in [
        (radial, Radius, &[0, 475, 25][..]),
        (segment, Segment, &[0, -475, 25]),
        (pair, Pair, &[0, -475, 25]),
        (both, Supports, &[0, 6400, 25, 4]),
    ] {
        let report = s.residual_forms_for_constraint(handle);
        assert_eq!(report.forms.len(), values.len());
        assert_eq!(report.forms[1].kind, kind);
        for (i, (form, &value)) in report.forms.iter().zip(values).enumerate() {
            let source = rows.next().unwrap();
            assert_eq!(source.constraint, handle);
            let row = &replay.rows[source.residual_index.unwrap()];
            assert_eq!(
                form.residual.eval_real(context.bindings()).unwrap(),
                hyperreal::Real::from(value)
            );
            assert_eq!(
                row.signed_residual,
                Some(if i < 2 { value } else { -value }.into())
            );
            assert_eq!(row.status.is_certified_violation(), i == 1);
        }
    }
    assert!(rows.next().is_none());
}
