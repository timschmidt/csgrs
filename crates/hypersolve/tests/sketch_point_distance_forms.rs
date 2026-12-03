//! Retained point-pair distance forms and their independently evaluated candidate comparisons.
use hyperreal::Real;
use hypersolve::{
    ConstraintKind, SketchEntityHandle, SketchGeneratedRowStatus, SketchResidualFormKind,
    SketchResidualFormRole, SketchResidualFormsStatus, SketchResidualStrategy, SketchSolveProblem,
    certify_candidate, context_from_problem,
};

/// Check the closed range around a 3-4-5 displacement in both dimensions, including
/// boundary equality, single-sided violation and an unrestricted range.
#[test]
fn point_distance_range_forms_preserve_each_inclusive_comparison() {
    for spatial in [false, true] {
        for (lower, upper, accepted) in [
            (Some(5), Some(5), true),
            (Some(3), Some(7), true),
            (Some(6), None, false),
            (None, Some(4), false),
            (None, None, true),
        ] {
            let mut sketch = SketchSolveProblem::new();
            let (a, b) = if spatial {
                (
                    sketch.add_point3d("a", 1.into(), 2.into(), 3.into()),
                    sketch.add_point3d("b", 4.into(), 2.into(), 7.into()),
                )
            } else {
                (
                    sketch.add_point2d("a", 1.into(), 2.into()),
                    sketch.add_point2d("b", 4.into(), 6.into()),
                )
            };
            let h = sketch.add_point_point_distance_range(
                "gap",
                a,
                b,
                lower.map(Real::from),
                upper.map(Real::from),
            );
            let report = sketch.residual_forms_for_constraint(h);
            let lowering = sketch.lower_to_problem();
            let context = context_from_problem(&lowering.problem);
            assert!(report.diagnostics.is_empty());
            if lower.is_none() && upper.is_none() {
                assert_eq!(report.status, SketchResidualFormsStatus::ReferenceOnly);
                assert!(report.forms.is_empty() && lowering.problem.constraints.is_empty());
                assert_eq!(
                    lowering.rows[0].status,
                    SketchGeneratedRowStatus::ReferenceOnly
                );
                continue;
            }
            assert_eq!(report.status, SketchResidualFormsStatus::Generated);
            let expected: Vec<_> = [
                (
                    lower,
                    ConstraintKind::GreaterOrEqual,
                    SketchResidualFormKind::SquaredDistanceLowerBound,
                ),
                (
                    upper,
                    ConstraintKind::LessOrEqual,
                    SketchResidualFormKind::SquaredDistanceUpperBound,
                ),
            ]
            .into_iter()
            .filter_map(|(bound, relation, kind)| bound.map(|b| (25 - b * b, relation, kind)))
            .collect();
            assert_eq!(report.forms.len(), expected.len());
            assert_eq!(lowering.rows.len(), expected.len());
            for (i, (value, relation, kind)) in expected.into_iter().enumerate() {
                let form = &report.forms[i];
                let row = &lowering.problem.constraints[i];
                assert_eq!(lowering.rows[i].constraint, h);
                assert_eq!(row.kind, relation);
                assert_eq!(form.kind, kind);
                assert_eq!(form.role, SketchResidualFormRole::ExactProof);
                assert_eq!(
                    form.strategy,
                    Some(SketchResidualStrategy::BoundedSquaredDistance)
                );
                assert_eq!(form.residual, row.residual);
                assert_eq!(
                    form.residual.eval_real(context.bindings()).unwrap(),
                    Real::from(value)
                );
            }
            assert_eq!(
                certify_candidate(&lowering.problem.analyze(), &context).all_satisfied(),
                accepted
            );
        }
    }
}

/// Even an unrestricted range resolves both operands and rejects mixed point dimensions.
#[test]
fn unrestricted_point_distance_forms_validate_their_operands() {
    let mut sketch = SketchSolveProblem::new();
    let a = sketch.add_point2d("a", 0.into(), 0.into());
    let b = sketch.add_point3d("b", 0.into(), 0.into(), 0.into());
    let missing = SketchEntityHandle(999);
    for (left, right) in [(a, b), (missing, missing)] {
        let h = sketch.add_point_point_distance_range("unbounded", left, right, None, None);
        let report = sketch.residual_forms_for_constraint(h);
        assert_eq!(report.status, SketchResidualFormsStatus::InvalidInputs);
        assert!(report.forms.is_empty());
        let rows: Vec<_> = sketch
            .lower_to_problem()
            .rows
            .into_iter()
            .filter(|row| row.constraint == h)
            .collect();
        assert_eq!(report.diagnostics, rows);
        if left == missing {
            assert_eq!(rows.len(), 2);
            assert!(
                rows.iter()
                    .all(|row| row.status == SketchGeneratedRowStatus::MissingEntity(missing))
            );
        } else {
            assert_eq!(rows.len(), 1);
            assert_eq!(
                rows[0].status,
                SketchGeneratedRowStatus::WrongEntityKind {
                    handle: b,
                    expected: "matching point dimension"
                }
            );
        }
    }
}

/// At a negative target the squared magnitude equation can certify while the optional
/// square-root proposal has a nonzero residual. Projection measures only the UV displacement.
#[test]
fn distance_proposals_retain_the_signed_target() {
    for projected in [false, true] {
        let mut sketch = SketchSolveProblem::new();
        let target = sketch.add_distance("target", (-5).into());
        let h = if projected {
            let a = sketch.add_point3d("a", 0.into(), 0.into(), 0.into());
            let b = sketch.add_point3d("b", 3.into(), 4.into(), 12.into());
            let q = sketch.add_normal3d("normal", 1.into(), 0.into(), 0.into(), 0.into());
            let plane = sketch.add_workplane("XY", a, q);
            sketch.add_projected_point_point_distance("gap", plane, a, b, target)
        } else {
            let a = sketch.add_point2d("a", 0.into(), 0.into());
            let b = sketch.add_point2d("b", 3.into(), 4.into());
            sketch.add_point_point_distance("gap", a, b, target)
        };
        let lowering = sketch.lower_to_problem();
        let context = context_from_problem(&lowering.problem);
        assert!(certify_candidate(&lowering.problem.analyze(), &context).all_satisfied());
        let report = sketch.residual_forms_for_constraint(h);
        assert_eq!(report.status, SketchResidualFormsStatus::Generated);
        let (proposal, proofs) = report.forms.split_last().unwrap();
        assert_eq!(proofs.len(), if projected { 2 } else { 1 });
        for proof in proofs {
            assert_eq!(proof.role, SketchResidualFormRole::ExactProof);
            assert_eq!(
                proof.residual.eval_real(context.bindings()).unwrap(),
                Real::zero()
            );
        }
        assert_eq!(proposal.role, SketchResidualFormRole::ProposalOnly);
        assert_eq!(proposal.strategy, None);
        assert_eq!(
            proposal.residual.eval_real(context.bindings()).unwrap(),
            Real::from(10)
        );
    }
}

/// Three inactive coincidence rows retain their source handle across a reference-only row
/// and an active squared-distance equation with the same label.
#[test]
fn spatial_coincidence_preserves_signed_axes_and_source_ordinals() {
    use hypersolve::SketchConstraintKind::PointsCoincident;

    let mut sketch = SketchSolveProblem::new();
    let a = sketch.add_point3d("a", 1.into(), 9.into(), 2.into());
    let b = sketch.add_point3d("b", 4.into(), 5.into(), 14.into());
    let coincidence = sketch.add_constraint("gap", PointsCoincident { a, b }, false, false);
    let missing = SketchEntityHandle(u32::MAX);
    let reference = sketch.add_constraint("gap", PointsCoincident { a: missing, b }, true, true);
    let distance = sketch.add_distance("length", 13.into());
    let driving = sketch.add_point_point_distance("gap", a, b, distance);
    let lowering = sketch.lower_to_problem();
    let analysis = lowering.problem.analyze();
    let context = context_from_problem(&lowering.problem);
    assert_eq!(lowering.rows.len(), 5);
    assert_eq!(lowering.problem.constraints.len(), 4);
    for (i, difference) in [-3, 4, -12].into_iter().enumerate() {
        let row = &lowering.rows[i];
        assert_eq!(row.constraint, coincidence);
        assert_eq!(row.residual_index, Some(i));
        assert_eq!(
            row.strategy,
            Some(SketchResidualStrategy::CoordinateEquality)
        );
        assert!(!lowering.problem.constraints[i].active);
        assert_eq!(
            analysis.evaluate_constraint_residual(i, &context).unwrap(),
            Real::from(difference)
        );
    }
    let skipped = &lowering.rows[3];
    assert_eq!(skipped.constraint, reference);
    assert_eq!(skipped.status, SketchGeneratedRowStatus::ReferenceOnly);
    assert_eq!((skipped.residual_index, skipped.strategy), (None, None));
    assert_eq!(lowering.rows[4].constraint, driving);
    assert_eq!(lowering.rows[4].residual_index, Some(3));
    assert!(lowering.problem.constraints[3].active);
    assert_eq!(
        analysis.evaluate_constraint_residual(3, &context).unwrap(),
        Real::zero()
    );
    let replay = certify_candidate(&analysis, &context);
    assert_eq!(replay.certified_satisfied_rows, 1);
    assert!(replay.all_satisfied());
}

/// In a translated YZ frame the same signed radius supplies an unchecked magnitude and
/// a guarded circle incidence. Heights along X disappear in both projected distances.
#[test]
fn translated_projection_preserves_radius_guards_and_source_rows() {
    let mut sketch = SketchSolveProblem::new();
    let origin = sketch.add_point3d("origin", 10.into(), 20.into(), 30.into());
    let half = Real::from(hyperreal::Rational::fraction(1, 2).unwrap());
    let normal = sketch.add_normal3d("frame", half.clone(), half.clone(), half.clone(), half);
    let plane = sketch.add_workplane("YZ", origin, normal);
    let center = sketch.add_point2d("center", 2.into(), (-1).into());
    let radius = sketch.add_distance("radius", (-5).into());
    let circle = sketch.add_circle2("circle", center, radius);
    let c = sketch.add_point3d("c", 90.into(), 22.into(), 29.into());
    let p = sketch.add_point3d("p", (-50).into(), 25.into(), 33.into());
    let q = sketch.add_point3d("q", 15.into(), 20.into(), 35.into());
    let magnitude = sketch.add_projected_point_radius_equality3("magnitude", plane, c, p, circle);
    let equal = sketch.add_projected_equal_point_point_distances3("equal", plane, c, p, origin, q);
    let incidence = sketch.add_projected_point_on_circle3("incidence", plane, p, circle);
    let concentric = sketch.add_projected_point_concentric3("center match", plane, c, circle);
    let lowered = sketch.lower_to_problem();
    let candidate = context_from_problem(&lowered.problem);
    let observed: Vec<_> = lowered
        .rows
        .iter()
        .zip(&lowered.problem.constraints)
        .map(|(row, constraint)| {
            (
                row.constraint,
                constraint.kind,
                constraint.residual.eval_real(candidate.bindings()).unwrap(),
            )
        })
        .collect();
    let eq = ConstraintKind::Equality;
    assert_eq!(
        observed,
        [
            (magnitude, eq, 0),
            (magnitude, eq, 0),
            (equal, eq, 0),
            (equal, eq, 0),
            (incidence, eq, 0),
            (incidence, eq, 0),
            (incidence, ConstraintKind::GreaterOrEqual, -5),
            (concentric, eq, 0),
            (concentric, eq, 0),
            (concentric, eq, 0),
        ]
        .map(|(handle, kind, value)| (handle, kind, Real::from(value)))
    );
    assert_eq!(
        certify_candidate(&lowered.problem.analyze(), &candidate).certified_violation_rows,
        1
    );
}
