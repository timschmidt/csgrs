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
    assert_eq!(certify_candidate(&analysis, &ctx).domain_failure_rows, 1);
    assert_eq!(
        audit_active_set(&analysis, &ctx, Default::default()).domain_failure_rows,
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
    assert_eq!(report.domain_failure_rows, 1);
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
