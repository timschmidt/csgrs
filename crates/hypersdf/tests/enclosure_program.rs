//! Verify whole-cell signs, source diagnostics and exact resource cutoffs for SDF lowering.
#![cfg(feature = "enclosure-program")]
use hyperinterval::{DyadicBudget, DyadicInterval, IntervalError};
use hyperlattice::Vector3;
use hyperlimit::Point3;
use hyperreal::Real;
use hypersdf::{
    Sdf, SdfCellLocation as Location, SdfExpr, SdfMetricStatus, SdfProgram, SdfProgramError,
};
use hypersolve::{
    Expr,
    expression_program::{
        ExpressionBudget, ExpressionError, ExpressionProgram, TaylorError, TaylorRequest,
    },
    work_budget::CancellationToken,
};
use std::sync::Arc;
/// Fresh structural allowance for each graph construction or query.
fn graph() -> ExpressionBudget {
    ExpressionBudget::new(1_000_000, 100_000_000)
}
/// Fresh dyadic coefficient and work allowance for the enclosure.
fn arithmetic() -> DyadicBudget {
    DyadicBudget::new(16384, 1_000_000_000_000)
}
/// Closed interval with integer endpoints multiplied by two to exponent e.
fn d(a: i64, b: i64, e: i32) -> DyadicInterval {
    DyadicInterval::new(a.into(), b.into(), e).unwrap()
}
/// Singleton zero for inactive coordinates and exact remainder comparisons.
fn zero() -> DyadicInterval {
    d(0, 0, 0)
}
/// Compile a retained field into the native three-input expression program.
fn program(expr: SdfExpr) -> SdfProgram {
    SdfProgram::compile(Arc::new(Sdf::new(expr)), &mut graph()).unwrap()
}
/// Construct an exact Cartesian test point from integer coordinates.
fn point(x: i64, y: i64, z: i64) -> Point3 {
    Point3::new(x.into(), y.into(), z.into())
}
/// Build the correlated expression x(1 − x) using two occurrences of the same input.
fn logistic() -> SdfExpr {
    SdfExpr::x().mul_expr(SdfExpr::constant(Real::one()).sub_expr(SdfExpr::x()))
}

/// Distinguish strict signs, unresolved ranges, exact zero and empty Cartesian cells.
#[test]
fn complete_cells_have_certified_signs_without_metric_promotion() {
    let source = Arc::new(Sdf::new(SdfExpr::x().sin().add_expr(SdfExpr::y().cos())));
    assert!(
        source
            .interval_cell(&point(0, 0, 0), &point(1, 0, 0))
            .interval
            .is_none()
    );
    let p = SdfProgram::compile(source.clone(), &mut graph()).unwrap();
    assert!(Arc::ptr_eq(p.source(), &source));
    let cell = [d(0, 1, 0), zero(), d(-20, 20, 0)];
    let result = p
        .image(cell.clone(), -48, &mut graph(), &mut arithmetic())
        .unwrap();
    assert_eq!(result.location(), Some(Location::ConservativeOutside));
    assert_eq!(result.metric_status(), SdfMetricStatus::SignEquivalent);
    assert_eq!(result.cell(), &cell);
    assert!(result.model().is_none());
    let negative = program(SdfExpr::x().sin().add_expr(SdfExpr::y().cos()).complement());
    assert_eq!(
        negative
            .image(cell, -48, &mut graph(), &mut arithmetic())
            .unwrap()
            .location(),
        Some(Location::ConservativeInside)
    );
    let crossing = program(SdfExpr::x().sin());
    assert_eq!(
        crossing
            .image(
                [d(-1, 1, 0), zero(), zero()],
                -48,
                &mut graph(),
                &mut arithmetic()
            )
            .unwrap()
            .location(),
        Some(Location::Unknown)
    );
    assert_eq!(
        crossing
            .image(
                [zero(), zero(), zero()],
                -48,
                &mut graph(),
                &mut arithmetic()
            )
            .unwrap()
            .location(),
        Some(Location::Boundary)
    );
    assert_eq!(
        crossing
            .image(
                [DyadicInterval::empty(), zero(), zero()],
                -48,
                &mut graph(),
                &mut arithmetic()
            )
            .unwrap()
            .location(),
        None
    );
}

/// Recover an identically zero image on a nonempty cell and distinguish a genuine sign change.
#[test]
fn taylor_classification_distinguishes_exact_zero_from_a_range_containing_zero() {
    let request = TaylorRequest {
        center: vec![zero(), zero(), zero()],
        domain: vec![d(-1, 1, 0), zero(), zero()],
        order: 1,
        precision: -32,
    };
    for (expr, expected, location) in [
        (
            SdfExpr::x().sub_expr(SdfExpr::x()),
            zero(),
            Location::Boundary,
        ),
        (SdfExpr::x(), d(-1, 1, 0), Location::Unknown),
    ] {
        let proof = program(expr)
            .taylor_cell(request.clone(), &mut graph(), &mut arithmetic())
            .unwrap();
        assert_eq!(proof.image(), &expected);
        assert_eq!(proof.location(), Some(location));
        assert_eq!(proof.model().unwrap().remainder(), &[zero()]);
    }
}

/// Compare nested translations and native operations against independently substituted coordinates.
#[test]
fn exact_translation_linear_and_arithmetic_match_independent_values() {
    let expr = SdfExpr::linear(Vector3([2.into(), (-3).into(), 5.into()]), (-7).into())
        .mul_expr(SdfExpr::x().sub_expr(SdfExpr::y()))
        .offset(4.into())
        .translate(point(1, -2, 3))
        .translate(point(2, 1, -1));
    let p = program(expr);
    for x in -3i64..=3 {
        for y in -3i64..=3 {
            let z = 2;
            let a = x - 3;
            let b = y + 1;
            let c = z - 2;
            let expected = Real::from((2 * a - 3 * b + 5 * c - 7) * (a - b) - 4);
            assert_eq!(
                p.source().evaluate_point(&point(x, y, z)).unwrap(),
                expected
            );
            assert_eq!(
                p.program()
                    .eval_real(&[x.into(), y.into(), z.into()], &mut graph())
                    .unwrap(),
                vec![expected]
            );
        }
    }
    let p = program(
        SdfExpr::x()
            .sqrt()
            .add_expr(SdfExpr::y().tan())
            .add_expr(SdfExpr::z().cos()),
    );
    assert_eq!(
        p.program()
            .eval_real(&[4.into(), 0.into(), 0.into()], &mut graph())
            .unwrap(),
        vec![Real::from(3)]
    );
}

/// Check the logistic polynomial image, subdomain reuse and subsequent composition.
#[test]
fn taylor_dependency_reduction_retains_full_remainder_and_composes() {
    let p = program(logistic().offset((Real::from(3) / Real::from(8)).unwrap()));
    let cell = [d(0, 1, 0), zero(), zero()];
    let natural = p
        .image(cell.clone(), -64, &mut graph(), &mut arithmetic())
        .unwrap();
    assert_eq!(natural.image(), &d(-3, 5, -3));
    assert_eq!(natural.location(), Some(Location::Unknown));
    let request = TaylorRequest {
        center: vec![d(1, 1, -1), zero(), zero()],
        domain: cell.to_vec(),
        order: 2,
        precision: -64,
    };
    let t = p
        .taylor_cell(request, &mut graph(), &mut arithmetic())
        .unwrap();
    assert_eq!(t.image(), &d(-3, -1, -3));
    assert_eq!(t.location(), Some(Location::ConservativeInside));
    let model = t.model().unwrap();
    assert_eq!(model.remainder(), &[zero()]);
    assert_eq!(
        model
            .enclose_on(
                &[d(1, 1, -1), zero(), zero()],
                &mut graph(),
                &mut arithmetic()
            )
            .unwrap(),
        vec![d(-1, -1, -3)]
    );
    assert!(matches!(
        model.enclose_on(
            &[d(2, 2, 0), zero(), zero()],
            &mut graph(),
            &mut arithmetic()
        ),
        Err(TaylorError::OutsideDomain { slot: 0 })
    ));
    assert_eq!(
        model
            .enclose_on(
                &[DyadicInterval::empty(), zero(), zero()],
                &mut graph(),
                &mut arithmetic()
            )
            .unwrap(),
        vec![DyadicInterval::empty()]
    );
    let id = hypersolve::SymbolId(55);
    let outer =
        ExpressionProgram::compile(&[Expr::anonymous_symbol(id).powi(2)], &[id], &mut graph())
            .unwrap();
    let composed = outer
        .compose(t.source().program(), &[0], &mut graph())
        .unwrap();
    assert_eq!(
        composed
            .program()
            .eval_real(
                &[(Real::from(1) / Real::from(2)).unwrap(), 0.into(), 0.into()],
                &mut graph()
            )
            .unwrap(),
        vec![
            (Real::from(-1) / Real::from(8)).unwrap(),
            (Real::from(1) / Real::from(64)).unwrap()
        ]
    );
}

/// Require original unary, pole and regularity diagnostics, including beneath a zero factor.
#[test]
fn original_guards_and_unsupported_forms_are_not_empty_or_success() {
    let p =
        program(SdfExpr::constant(Real::zero()).mul_expr(SdfExpr::constant(Real::from(-1)).sqrt()));
    let Err(ExpressionError::Scalar {
        node,
        source: hyperreal::Problem::SqrtNegative,
    }) = p
        .program()
        .eval_real(&[0.into(), 0.into(), 0.into()], &mut graph())
    else {
        panic!("the scalar evaluator must reject the negative radicand")
    };
    assert!(matches!(
        p.program().definition().nodes[node],
        hypersolve::expression_program::ExpressionNode::Unary {
            operation: hypersolve::expression_program::UnaryOperation::Sqrt,
            ..
        }
    ));
    assert!(matches!(
        p.image([zero(), zero(), zero()], -32, &mut graph(), &mut arithmetic()),
        Err(SdfProgramError::Expression(ExpressionError::Enclosure {
            node: failed, source: IntervalError::EmptyDomain
        })) if failed == node
    ));
    assert_eq!(
        p.image(
            [zero(), DyadicInterval::empty(), zero()],
            -32,
            &mut graph(),
            &mut arithmetic()
        )
        .unwrap()
        .location(),
        None
    );
    let sphere = program(SdfExpr::sphere(point(0, 0, 0), Real::one()));
    assert_eq!(
        sphere
            .program()
            .eval_real(&[2.into(), 0.into(), 0.into()], &mut graph())
            .unwrap(),
        vec![Real::from(3)]
    );
    let tangent = program(SdfExpr::x().tan());
    assert!(matches!(
        tangent.image([d(1, 2, 0), zero(), zero()], -48, &mut graph(), &mut arithmetic()),
        Err(SdfProgramError::Expression(ExpressionError::Enclosure { node, source: IntervalError::ContainsZero }))
            if node == tangent.program().definition().outputs[0]
    ));
    let root = program(SdfExpr::x().sqrt());
    assert!(
        root.image(
            [d(0, 1, 0), zero(), zero()],
            -32,
            &mut graph(),
            &mut arithmetic()
        )
        .is_ok()
    );
    assert!(matches!(
        root.taylor_cell(
            TaylorRequest {
                center: vec![d(1, 1, -1), zero(), zero()],
                domain: vec![d(0, 1, 0), zero(), zero()],
                order: 1,
                precision: -32
            },
            &mut graph(),
            &mut arithmetic()
        ),
        Err(SdfProgramError::Taylor(TaylorError::Expression(ExpressionError::RegularityNotCertified { node })))
            if node == root.program().definition().outputs[0]
    ));
    for (expr, form) in [
        (SdfExpr::x().abs(), "absolute value"),
        (SdfExpr::x().union(SdfExpr::y()), "union"),
        (SdfExpr::x().intersection(SdfExpr::y()), "intersection"),
        (SdfExpr::aabb(point(0, 0, 0), point(1, 1, 1)), "primitive"),
    ] {
        assert!(matches!(
            SdfProgram::compile(Arc::new(Sdf::new(expr)), &mut graph()),
            Err(SdfProgramError::Unsupported(reason)) if reason == form
        ));
    }
}

/// Measure work through publication and retry compilation and evaluation at the exact cutoffs.
#[test]
fn work_size_cancellation_and_late_publication_failure_retry() {
    let source = Arc::new(Sdf::new(logistic()));
    let mut b = graph();
    let start = b.remaining_work();
    let p = SdfProgram::compile(source.clone(), &mut b).unwrap();
    let used = start - b.remaining_work();
    assert!(
        SdfProgram::compile(source.clone(), &mut ExpressionBudget::new(1_000_000, used)).is_ok()
    );
    assert!(matches!(
        SdfProgram::compile(
            source.clone(),
            &mut ExpressionBudget::new(1_000_000, used - 1)
        ),
        Err(SdfProgramError::Expression(ExpressionError::WorkExhausted))
    ));
    assert!(matches!(
        SdfProgram::compile(source.clone(), &mut ExpressionBudget::new(1, 1000000)),
        Err(SdfProgramError::Expression(ExpressionError::SizeExhausted))
    ));
    let token = CancellationToken::new();
    token.cancel();
    let mut b = graph();
    b.cancellation = Some(token);
    assert!(matches!(
        SdfProgram::compile(source.clone(), &mut b),
        Err(SdfProgramError::Expression(ExpressionError::Cancelled))
    ));
    assert!(SdfProgram::compile(source, &mut graph()).is_ok());
    let cell = [d(0, 1, 0), zero(), zero()];
    let mut b = graph();
    let start = b.remaining_work();
    p.image(cell.clone(), -32, &mut b, &mut arithmetic())
        .unwrap();
    let used = start - b.remaining_work();
    assert!(matches!(
        p.image(
            cell.clone(),
            -32,
            &mut ExpressionBudget::new(1_000_000, used - 1),
            &mut arithmetic()
        ),
        Err(SdfProgramError::Expression(ExpressionError::WorkExhausted))
    ));
    assert!(
        p.image(
            cell,
            -32,
            &mut ExpressionBudget::new(1_000_000, used),
            &mut arithmetic()
        )
        .is_ok()
    );
}

/// Rebuild the logistic recipe and its full Taylor proof in a child process.
#[test]
fn fresh_process_rebuilds_original_source_and_proof() {
    crate::replay::check(
        "fresh_process_rebuilds_original_source_and_proof",
        "HYPERSDF_ENCLOSURE_REPLAY_OFFSET_EIGHTHS",
        "3",
        |value| {
            let amount = value.parse::<i64>().unwrap();
            let p = program(logistic().offset((Real::from(amount) / Real::from(8)).unwrap()));
            let r = p
                .taylor_cell(
                    TaylorRequest {
                        center: vec![d(1, 1, -1), zero(), zero()],
                        domain: vec![d(0, 1, 0), zero(), zero()],
                        order: 2,
                        precision: -64,
                    },
                    &mut graph(),
                    &mut arithmetic(),
                )
                .unwrap();
            assert_eq!(r.image(), &d(-3, -1, -3));
            assert_eq!(r.model().unwrap().remainder(), &[zero()]);
            assert_eq!(r.location(), Some(Location::ConservativeInside));
        },
    );
}

#[cfg(feature = "dispatch-trace")]
/// Require source sharing and zero scalar or predicate dispatch during structural compilation.
#[test]
fn compilation_does_not_run_predicates_or_scalar_dispatch() {
    use hyperreal::dispatch_trace;
    let source = Arc::new(Sdf::new(logistic().translate(point(1, 2, 3))));
    dispatch_trace::reset();
    let p = dispatch_trace::with_recording(|| {
        SdfProgram::compile(source.clone(), &mut graph()).unwrap()
    });
    let trace = dispatch_trace::take_trace();
    assert!(trace.dispatch.is_empty());
    assert_eq!(trace.rational, Default::default());
    assert!(Arc::ptr_eq(p.source(), &source));
}

/// Check the node cost of 128 translations, their field value and malformed request handling.
#[test]
fn nested_translation_keeps_source_guards_and_linear_graph_growth() {
    let mut expr = logistic();
    for _ in 0..128 {
        expr = expr.translate(point(1, 0, 0));
    }
    let p = program(expr);
    assert_eq!(p.program().definition().nodes.len(), 3 + 128 * 6 + 3);
    assert_eq!(
        p.program()
            .eval_real(&[128.into(), 0.into(), 0.into()], &mut graph())
            .unwrap(),
        vec![Real::zero()]
    );
    let malformed = TaylorRequest {
        center: vec![zero()],
        domain: vec![zero()],
        order: 2,
        precision: -32,
    };
    assert!(matches!(
        p.taylor_cell(malformed, &mut graph(), &mut arithmetic()),
        Err(SdfProgramError::Taylor(TaylorError::Expression(
            ExpressionError::BindingCount {
                expected: 3,
                actual: 1
            }
        )))
    ));
}

/// Pin the constant graph’s nine-entry admission boundary and retry with the same field.
#[test]
fn constant_compilation_does_not_reserve_unrelated_linear_expansion() {
    let source = Arc::new(Sdf::new(SdfExpr::constant(Real::one())));
    // Three bindings, four nodes, one output, and one retained traversal result.
    assert!(matches!(
        SdfProgram::compile(source.clone(), &mut ExpressionBudget::new(8, 1000)),
        Err(SdfProgramError::Expression(ExpressionError::SizeExhausted))
    ));
    let compiled = SdfProgram::compile(source, &mut ExpressionBudget::new(9, 1000)).unwrap();
    assert_eq!(
        compiled
            .image(
                [zero(), zero(), zero()],
                -32,
                &mut graph(),
                &mut arithmetic()
            )
            .unwrap()
            .image(),
        &d(1, 1, 0)
    );
}

/// Polynomial primitives and exact parameter admission.
#[path = "support/enclosure_primitives.rs"]
mod primitive_acceptance;

/// A scalar fixture for undecided strict parameter admission.
#[path = "support/uncertainty.rs"]
mod uncertainty;

/// Source-coordinate transforms, derivative checks and replay.
#[path = "support/enclosure_affine.rs"]
mod affine_acceptance;

/// Source-bound adaptive covers and leaf diagnostics.
#[path = "support/enclosure_subdivision.rs"]
mod subdivision_acceptance;

/// Child-process execution and positive completion checks for authored recipes.
#[path = "support/replay.rs"]
mod replay;

/// Libtest exits successfully for a filter with zero matches. Require the recipe to actually run.
#[test]
#[should_panic(expected = "missing replay confirmation")]
fn replay_rejects_a_child_with_no_matching_case() {
    replay::check(
        "no_such_enclosure_replay_case",
        "HYPERSDF_UNMATCHED_REPLAY_CONTROL",
        "1",
        |_| panic!("the missing case must never run"),
    );
}
