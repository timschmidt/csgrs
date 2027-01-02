//! Independent integer checks for the three projected range workloads.

use hyperreal::Real;
use hypersolve::{
    CertifiedCandidateStatus, ConstraintKind, SketchConstraintHandle,
    SketchResidualFormKind as Form, SketchResidualFormRole, SketchResidualFormsStatus,
    SketchResidualStrategy as Strategy, SketchSolveProblem, certify_candidate,
    context_from_problem,
};

use super::sketch_replay::check_rows;

/// Require the frame equation, both inclusive bounds and, for distance to a line,
/// the strict support guard. Each workload supplies the planar metric before
/// squaring. The integer products fit in i64 for the signed 16-bit inputs.
/// Only the lower residual changes sign during candidate normalization.
pub(super) fn check_window(
    sketch: &SketchSolveProblem,
    handle: SketchConstraintHandle,
    strategy: Strategy,
    kinds: [Form; 2],
    value: i64,
    bounds: [i64; 2],
    support_squared: Option<i64>,
) {
    let lowered = sketch.lower_to_problem();
    assert!(lowered.all_generated());
    let count = if support_squared.is_some() { 4 } else { 3 };
    assert_eq!(lowered.problem.constraints.len(), count);
    assert_eq!(lowered.rows.len(), count);
    assert_eq!(
        lowered.rows[0].strategy,
        Some(Strategy::WorkplaneUnitQuaternion)
    );

    let context = context_from_problem(&lowered.problem);
    let certification = certify_candidate(&lowered.problem.analyze(), &context);
    assert!(matches!(
        certification.rows[0].status,
        CertifiedCandidateStatus::CertifiedZero { .. }
    ));
    check_rows(&certification, count, &[]);

    let report = sketch.residual_forms_for_constraint(handle);
    assert_eq!(report.status, SketchResidualFormsStatus::Generated);
    assert_eq!(report.forms.len(), count);
    assert_eq!(
        report.forms[0].kind,
        Form::WorkplaneUnitQuaternionPolynomial
    );
    for (i, form) in report.forms.iter().enumerate() {
        let row = &lowered.rows[i];
        assert_eq!(row.constraint, handle);
        assert_eq!(row.residual_index, Some(i));
        assert_eq!(form.role, SketchResidualFormRole::ExactProof);
        assert_eq!(form.strategy, row.strategy);
        assert_eq!(form.residual, lowered.problem.constraints[i].residual);
    }
    for (index, side, relation) in [
        (1, 0, ConstraintKind::GreaterOrEqual),
        (2, 1, ConstraintKind::LessOrEqual),
    ] {
        let raw = (value.pow(2) - bounds[side].pow(2)) * support_squared.unwrap_or(1);
        let signed = if index == 1 { -raw } else { raw };
        let form = &report.forms[index];
        assert_eq!(form.kind, kinds[side]);
        assert_eq!(form.strategy, Some(strategy));
        assert_eq!(lowered.problem.constraints[index].kind, relation);
        assert_eq!(
            form.residual.eval_real(context.bindings()).unwrap(),
            Real::from(raw)
        );
        assert_eq!(
            certification.rows[index].signed_residual,
            Some(Real::from(signed))
        );
    }
    if let Some(squared) = support_squared {
        assert_eq!(report.forms[3].kind, Form::PositiveDenominatorLengthSquared);
        assert_eq!(
            lowered.problem.constraints[3].kind,
            ConstraintKind::GreaterThan
        );
        assert_eq!(
            report.forms[3]
                .residual
                .eval_real(context.bindings())
                .unwrap(),
            Real::from(squared)
        );
    }
}
