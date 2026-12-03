//! Replay a single source contact against edited candidate bindings and its retained proof forms.

use hypersolve::{
    CertifiedCandidateStatus, SketchConstraintHandle, SketchResidualFormKind as Form,
    SketchSolveProblem, certify_candidate, context_from_problem,
};

/// Isolate exactly the failed rows after rebinding and verify that retrying the original
/// bindings restores the proof with the same lowered expressions.
pub(super) fn check_replay(
    sketch: &SketchSolveProblem,
    handle: SketchConstraintHandle,
    bindings: &[(&str, i32)],
    expected: &[usize],
) {
    let lowering = sketch.lower_to_problem();
    let analysis = lowering.problem.analyze();
    let initial = context_from_problem(&lowering.problem);
    let mut candidate = initial.clone();
    for &(name, value) in bindings {
        let variable = lowering
            .problem
            .variables
            .iter()
            .find(|v| v.name == name)
            .unwrap();
        candidate.bind(variable.symbol, value.into());
    }
    let replay = certify_candidate(&analysis, &candidate);
    let failures: Vec<_> = replay
        .rows
        .iter()
        .enumerate()
        .filter_map(|(i, r)| {
            matches!(
                r.status,
                CertifiedCandidateStatus::CertifiedViolation { .. }
            )
            .then_some(i)
        })
        .collect();
    assert_eq!(failures, expected, "{bindings:?}");
    assert_eq!(
        replay.certified_satisfied_rows + failures.len(),
        replay.rows.len()
    );
    assert_eq!(replay.all_satisfied(), expected.is_empty());
    assert!(certify_candidate(&analysis, &initial).all_satisfied());
    let forms = sketch.residual_forms_for_constraint(handle);
    assert_eq!(forms.forms.len(), lowering.rows.len());
    for (form, source) in forms.forms.iter().zip(lowering.rows) {
        assert_eq!(source.constraint, handle);
        let row = &lowering.problem.constraints[source.residual_index.unwrap()];
        assert_eq!(form.residual, row.residual);
        assert_eq!(form.strategy, source.strategy);
        assert_eq!(form.role, hypersolve::SketchResidualFormRole::ExactProof);
        let comparison = match form.kind {
            Form::PositiveArcRadius
            | Form::ArcLineTangentOrientationPredicate
            | Form::ProjectedArcLineTangentOrientationPredicate
            | Form::ArcCubicTangentOrientationPredicate
            | Form::ArcCubicSecondOrderOrientationPredicate
            | Form::ProjectedArcCubicCurveTangentOrientationPredicate
            | Form::ProjectedArcCubicCurveSecondOrderOrientationPredicate
            | Form::ArcArcTangentRadiusBranchPredicate
            | Form::CubicLineTangentDotProductPredicate
            | Form::ProjectedCubicLineTangentDotProductPredicate
            | Form::ProjectedCubicCurveLineTangentDotProductPredicate
            | Form::CubicCubicTangentDotProductPredicate
            | Form::ProjectedCubicCurveCubicCurveTangentDotProductPredicate
            | Form::CubicCubicG2TangentDotProductPredicate
            | Form::ProjectedCubicCurveCubicCurveG2TangentDotProductPredicate => {
                hypersolve::ConstraintKind::GreaterThan
            }
            Form::LineArcSweepLengthBranchPredicate
            | Form::CubicCubicG2CurvatureSignPredicate
            | Form::ProjectedCubicCurveCubicCurveG2CurvatureSignPredicate => {
                hypersolve::ConstraintKind::GreaterOrEqual
            }
            _ => hypersolve::ConstraintKind::Equality,
        };
        assert_eq!(row.kind, comparison, "{:?}", form.kind);
    }
}
