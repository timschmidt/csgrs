//! Source binding requirements during exact replay through retained coefficient forms.

use hyperreal::Real;
use hypersolve::{
    Constraint, EvalError, EvaluationContext, Expr, ExprEvalError, Problem, SymbolId,
    audit_active_set, certify_candidate, evaluate_residuals,
};

/// A missing symbol in a canceled monomial must prevent a candidate certificate.
/// An extra binding makes the context the same size as the problem’s variable table.
#[test]
fn canceled_quadratic_requires_its_source_symbol() {
    let mut problem = Problem::default();
    let x = SymbolId::from(problem.add_variable("x", Real::one()));
    let y = SymbolId::from(problem.add_variable("y", Real::zero()));
    let square = Expr::symbol(y, "source y").powi(2);
    let row = (square.clone() - square) + Expr::symbol(x, "source x") - Expr::int(1);
    problem.add_constraint(Constraint::equality("cancel", row));
    let analysis = problem.analyze();
    let form = analysis.quadratic_residuals()[0].as_ref().unwrap();
    assert!(form.quadratic_terms().is_empty());
    assert_eq!(form.linear_terms()[0].symbol, x);
    let mut ctx = EvaluationContext::default();
    ctx.bind(x, Real::one());
    ctx.bind(SymbolId(9), Real::zero());
    assert!(evaluate_residuals(&problem, &ctx).is_err());
    assert_eq!(certify_candidate(&analysis, &ctx).replay_failure_rows, 1);
    assert_eq!(
        audit_active_set(&analysis, &ctx, Default::default()).replay_failure_rows,
        1
    );
    assert!(matches!(analysis.evaluate_constraint_residual(0, &ctx),
        Err(EvalError::Expr(ExprEvalError::UnboundSymbol(s))) if s.id == y && s.name.as_deref() == Some("source y")));
    ctx.bind(y, Real::from(19));
    assert!(certify_candidate(&analysis, &ctx).all_satisfied());
    assert_eq!(
        evaluate_residuals(&problem, &ctx).unwrap()[0].value,
        Real::zero()
    );
}

/// Extra model columns impose no binding requirement on a source row.
/// A missing source operand still reports the label on its occurrence.
#[test]
fn affine_candidate_uses_only_referenced_bindings() {
    let mut problem = Problem::default();
    problem.add_variable("unused", Real::zero());
    let x = SymbolId::from(problem.add_variable("table name", Real::one()));
    problem.add_constraint(Constraint::equality("constant", Expr::zero()));
    problem.add_constraint(Constraint::equality(
        "linear",
        Expr::symbol(x, "source x") - Expr::int(1),
    ));
    let analysis = problem.analyze();
    assert!(analysis.affine_residuals().iter().all(Option::is_some));
    let mut ctx = EvaluationContext::default();
    let report = certify_candidate(&analysis, &ctx);
    assert_eq!(report.certified_satisfied_rows, 1);
    assert_eq!(report.replay_failure_rows, 1);
    assert!(matches!(analysis.evaluate_constraint_residual(1, &ctx),
        Err(EvalError::Expr(ExprEvalError::UnboundSymbol(s))) if s.id == x && s.name.as_deref() == Some("source x")));
    ctx.bind(x, Real::one());
    assert_eq!(evaluate_residuals(&problem, &ctx).unwrap().len(), 2);
    assert!(certify_candidate(&analysis, &ctx).all_satisfied());
    assert_eq!(
        audit_active_set(&analysis, &ctx, Default::default()).consistent_rows,
        2
    );
}

/// Source ordinals outside the table must fail without disrupting replay of an inactive row.
#[test]
fn absent_source_constraint_returns_an_evaluation_error() {
    let mut problem = Problem::default();
    let context = EvaluationContext::default();
    assert!(matches!(
        problem.analyze().evaluate_constraint_residual(0, &context),
        Err(EvalError::MissingConstraint {
            constraint_index: 0,
            constraint_count: 0
        })
    ));
    let mut row = Constraint::equality("inactive", Expr::int(17));
    row.active = false;
    problem.add_constraint(row);
    let analysis = problem.analyze();
    for missing in [1, usize::MAX] {
        assert!(
            matches!(analysis.evaluate_constraint_residual(missing, &context), Err(EvalError::MissingConstraint { constraint_index, constraint_count: 1 }) if constraint_index == missing)
        );
        assert_eq!(
            analysis.evaluate_constraint_residual(0, &context).unwrap(),
            Real::from(17)
        );
    }
}

/// Missing input prevents replay. Binding the symbol permits replay to prove a violation or certify the mask.
#[test]
fn missing_binding_is_not_a_certified_mask_or_residual_failure() {
    let mut problem = Problem::default();
    let x = SymbolId::from(problem.add_variable("x", Real::zero()));
    problem.add_constraint(Constraint::equality("origin", Expr::anonymous_symbol(x)));
    let analysis = problem.analyze();
    let mut context = EvaluationContext::default();
    let missing = audit_active_set(&analysis, &context, Default::default());
    assert_eq!(missing.replay_failure_rows, 1);
    assert!(!missing.all_consistent());
    assert!(!missing.has_certified_problem());
    context.bind(x, Real::one());
    let violated = audit_active_set(&analysis, &context, Default::default());
    assert_eq!(violated.violation_rows, 1);
    assert!(violated.has_certified_problem());
    context.bind(x, Real::zero());
    let satisfied = audit_active_set(&analysis, &context, Default::default());
    assert!(satisfied.all_consistent());
    assert!(!satisfied.has_certified_problem());
}

/// Produce the same source with a missing, satisfying or violating binding.
fn origin() -> Problem {
    let mut problem = Problem::default();
    let x = problem.add_variable("x", Real::zero()).into();
    problem.add_constraint(Constraint::equality("origin", Expr::symbol(x, "source x")));
    problem
}

/// A batch counter and candidate label cannot replace current row evidence.
#[test]
fn retained_batch_requires_a_witness() {
    use hypersolve::{certify_candidate_batch, context_from_problem};
    let p = origin();
    let a = p.analyze();
    let missing = EvaluationContext::default();
    let mut batch = certify_candidate_batch(&a, &[context_from_problem(&p)]);
    let pass = batch.candidates[0].clone();
    assert!(batch.has_certified_candidate());
    batch.candidates[0].certification = certify_candidate(&a, &missing);
    assert!(!batch.has_certified_candidate());
    batch.candidates.clear();
    assert!(!batch.has_certified_candidate());
    let mut retry = certify_candidate_batch(&a, &[missing]);
    retry.candidates[0] = pass;
    assert!(retry.has_certified_candidate());
}

/// A replay failure cannot support a positive audit verdict or prove
/// a violation even if a previous attempt supplied either count.
#[test]
fn retained_audit_checks_current_rows() {
    let p = origin();
    let a = p.analyze();
    let audit = |ctx: &EvaluationContext| audit_active_set(&a, ctx, Default::default());
    let mut ctx = EvaluationContext::default();
    let missing = audit(&ctx);
    ctx.bind(SymbolId(0), Real::zero());
    let mut satisfied = audit(&ctx);
    ctx.bind(SymbolId(0), Real::one());
    let mut violated = audit(&ctx);
    satisfied.rows.clone_from(&missing.rows);
    assert!(!satisfied.all_consistent());
    satisfied.rows.clone_from(&violated.rows);
    assert!(satisfied.has_certified_problem());
    violated.rows = missing.rows;
    assert!(!violated.has_certified_problem());
}

/// A published bit vector needs the corresponding audit and action for
/// every source row. A missing binding leaves no supported next flag.
#[test]
fn retained_mask_requires_matching_evidence() {
    use hypersolve::{context_from_problem, propose_active_set_update};
    let p = origin();
    let a = p.analyze();
    let valid = propose_active_set_update(&a, &context_from_problem(&p), Default::default());
    let missing = propose_active_set_update(&a, &EvaluationContext::default(), Default::default());
    assert!(valid.has_complete_mask());
    assert!(!missing.has_complete_mask());
    let mut edited = valid.clone();
    edited.audit = missing.audit;
    assert!(!edited.has_complete_mask());
    edited = valid.clone();
    edited.rows = missing.rows;
    assert!(!edited.has_complete_mask());
    for flags in [vec![], vec![false], vec![true, true]] {
        edited = valid.clone();
        edited.proposed_active_mask = Some(flags);
        assert!(!edited.has_complete_mask());
    }
    let empty = Problem::default();
    assert!(
        propose_active_set_update(
            &empty.analyze(),
            &EvaluationContext::default(),
            Default::default()
        )
        .has_complete_mask()
    );
}

/// The batch summary gives replay errors priority while preserving
/// independently proved violations and the type of each source error.
#[test]
fn mixed_replay_retains_causes() {
    use hypersolve::{BatchCandidateStatus, CertifiedCandidateStatus, certify_candidate_batch};
    use std::error::Error;
    let mut p = origin();
    p.add_constraint(Constraint::equality("violated", Expr::int(3)));
    p.add_constraint(Constraint::equality("negative root", Expr::int(-1).sqrt()));
    let report = certify_candidate_batch(&p.analyze(), &[EvaluationContext::default()]);
    let candidate = &report.candidates[0];
    assert_eq!(candidate.status, BatchCandidateStatus::ReplayFailure);
    assert_eq!(candidate.first_failed_constraint, Some(0));
    assert_eq!(candidate.replay_failure_constraints, [0, 2]);
    assert_eq!(candidate.violated_constraints, [1]);
    assert!(candidate.unknown_constraints.is_empty());
    let replay = &candidate.certification;
    assert!(replay.has_certified_violation());
    assert_eq!(replay.replay_failure_rows, 2);
    assert!(
        matches!(&replay.rows[0].status,CertifiedCandidateStatus::ReplayFailure {error: EvalError::Expr(ExprEvalError::UnboundSymbol(s))} if s.id==SymbolId(0) && s.name.as_deref()==Some("source x"))
    );
    let CertifiedCandidateStatus::ReplayFailure { error } = &replay.rows[2].status else {
        panic!("missing scalar cause")
    };
    assert_eq!(
        error
            .source()
            .unwrap()
            .source()
            .unwrap()
            .downcast_ref::<hyperreal::Problem>(),
        Some(&hyperreal::Problem::SqrtNegative)
    );
}

/// Rechecking retained reports must not evaluate a scalar again. Each
/// input row contributes one structural sign and each cubic one power.
#[cfg(feature = "dispatch-trace")]
#[test]
fn replay_summary_dispatch() {
    use hyperreal::dispatch_trace;
    use hypersolve::{
        CandidateResidualBall, PredicatePolicy, certify_candidate_batch,
        certify_candidate_with_residual_balls, context_from_problem, propose_active_set_update,
    };
    let mut p = Problem::default();
    let id = p.add_variable("x", Real::zero()).into();
    let x = Expr::symbol(id, "named binding");
    for _ in 0..4 {
        p.add_constraint(Constraint::equality("origin", x.clone()));
        p.add_constraint(Constraint::equality("cubic", x.clone().powi(3)));
    }
    let a = p.analyze();
    let yes = context_from_problem(&p);
    let mut no = yes.clone();
    no.bind(id, Real::one());
    let check = |signs, powers, comparisons| {
        let trace = dispatch_trace::take_trace();
        assert_eq!(
            trace.path_count("real", "certified_sign_until", "structural-facts"),
            signs
        );
        assert_eq!(trace.path_count("real", "powi", "rational-exact"), powers);
        assert_eq!(
            trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
            comparisons
        );
    };
    for (context, pass, violated, n) in [
        (&yes, true, false, 8),
        (&no, false, true, 8),
        (&EvaluationContext::default(), false, false, 0),
    ] {
        dispatch_trace::reset();
        dispatch_trace::with_recording(|| {
            let update = propose_active_set_update(&a, context, Default::default());
            assert_eq!(update.has_complete_mask(), pass);
            assert_eq!(update.audit.all_consistent(), pass);
            assert_eq!(update.audit.has_certified_problem(), violated);
        });
        check(n, n / 2, 0);
    }
    let cases = [yes.clone(), no];
    dispatch_trace::reset();
    dispatch_trace::with_recording(|| {
        assert!(certify_candidate_batch(&a, &cases).has_certified_candidate())
    });
    check(16, 8, 0);
    let balls = [CandidateResidualBall {
        active_row: 0,
        radius: Real::zero(),
    }];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        dispatch_trace::reset();
        dispatch_trace::with_recording(|| {
            assert!(
                certify_candidate_with_residual_balls(&a, &yes, &balls, policy)
                    .unwrap()
                    .all_satisfied()
            )
        });
        check(8, 4, 3);
    }
}

/// Missing, empty and non-ASCII labels carry different diagnostics
/// even when all three references use the same lookup key.
#[cfg(feature = "serde")]
#[test]
fn symbolic_label_interchange() {
    use hypersolve::SymbolRef;
    let id = SymbolId(17);
    for name in [None, Some(""), Some("αβ")] {
        let occurrence = SymbolRef::new(id, name.map(Into::into));
        let encoded = serde_json::to_value(&occurrence).unwrap();
        assert_eq!(encoded, serde_json::json!({"id":17,"name":name}));
        let recovered: SymbolRef = serde_json::from_value(encoded).unwrap();
        assert_eq!(recovered, occurrence);
        let source = Expr::Symbol(recovered);
        assert_eq!(
            source.eval_real(&Default::default()),
            Err(ExprEvalError::UnboundSymbol(occurrence))
        );
    }
}
