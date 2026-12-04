//! Exact affine changes of the independent variable in a two-output derivative program.

#![cfg(feature = "expression-program")]
use hyperreal::Real;
use hypersolve::{
    Expr, SymbolId, SymbolRef,
    expression_program::{
        AffineParameterization, BinaryOperation, ExpressionBudget, ExpressionDefinition,
        ExpressionError, ExpressionNode, ExpressionProgram,
    },
    work_budget::CancellationToken,
};
/// Give each ordinary graph operation one million entries and one hundred million work units.
fn graph_budget() -> ExpressionBudget {
    ExpressionBudget::new(1_000_000, 100_000_000)
}
/// Substitute an integer affine expression for binding zero and scale every output.
fn spec(scale: i64, offset: i64) -> AffineParameterization {
    AffineParameterization {
        variable: SymbolId(0),
        scale: scale.into(),
        offset: offset.into(),
    }
}
/// Compile the derivative outputs `[t² + x, t*x]` with binding order `[x, t]`.
fn source() -> ExpressionProgram {
    let t = Expr::anonymous_symbol(SymbolId(0));
    let x = Expr::anonymous_symbol(SymbolId(1));
    ExpressionProgram::compile(
        &[t.clone().powi(2) + x.clone(), t * x],
        &[SymbolId(1), SymbolId(0)],
        &mut graph_budget(),
    )
    .unwrap()
}
/// Check source retention, both transformed outputs and both Jacobian columns
/// against integer chain-rule identities, including zero and negative scales.
#[test]
fn exact_affine_time_outputs_and_partials_match_integer_controls() {
    let original = source();
    for scale in -3..=3 {
        for offset in -3..=3 {
            let change = original
                .reparameterize(spec(scale, offset), &mut graph_budget())
                .unwrap();
            assert_eq!(change.source().definition(), original.definition());
            assert_eq!(
                change.program().definition().variables,
                original.definition().variables
            );
            let jac = change
                .program()
                .jacobian(&[SymbolId(0), SymbolId(1)], &mut graph_budget())
                .unwrap();
            for t in -3_i64..=3 {
                for x in -3_i64..=3 {
                    let old = offset + scale * t;
                    let values = jac
                        .program()
                        .eval_real(&[x.into(), t.into()], &mut graph_budget())
                        .unwrap();
                    assert_eq!(
                        values,
                        [
                            scale * (old * old + x),
                            scale * old * x,
                            2 * scale * scale * old,
                            scale * scale * x,
                            scale,
                            scale * old
                        ]
                        .map(Real::from)
                    );
                }
            }
        }
    }
}
/// Repeated input nodes share one substitution even below 128 shared squarings.
/// Both references to the terminal output must still evaluate.
#[test]
fn repeated_variable_nodes_and_shared_depth_preserve_linear_graphs() {
    let mut nodes = vec![
        ExpressionNode::Variable(SymbolRef::new(SymbolId(0), None)),
        ExpressionNode::Variable(SymbolRef::new(SymbolId(0), None)),
    ];
    nodes.push(ExpressionNode::Binary {
        operation: BinaryOperation::Add,
        left: 0,
        right: 1,
    });
    for _ in 0..128 {
        let input = nodes.len() - 1;
        nodes.push(ExpressionNode::Binary {
            operation: BinaryOperation::Mul,
            left: input,
            right: input,
        });
    }
    let root = nodes.len() - 1;
    let original = ExpressionProgram::from_definition(
        ExpressionDefinition {
            variables: vec![SymbolId(0)],
            nodes,
            outputs: vec![root, root],
        },
        &mut graph_budget(),
    )
    .unwrap();
    let change = original
        .reparameterize(spec(1, 0), &mut graph_budget())
        .unwrap();
    assert_eq!(change.transformed_node(0), change.transformed_node(1));
    assert_eq!(change.transformed_node(root + 1), None);
    assert!(change.program().definition().nodes.len() <= original.definition().nodes.len() + 6);
    assert_eq!(
        change
            .program()
            .eval_real(&[Real::zero()], &mut graph_budget())
            .unwrap(),
        [Real::zero(), Real::zero()]
    );
}
/// Retain the source division guard at zero scale, check the exact graph-work
/// threshold, and replay after a size denial or cancellation with a fresh budget.
#[test]
fn source_guards_survive_zero_scale_and_exhaustion_does_not_poison_retry() {
    let t = Expr::anonymous_symbol(SymbolId(0));
    let original =
        ExpressionProgram::compile(&[Expr::int(1) / t], &[SymbolId(0)], &mut graph_budget())
            .unwrap();
    let change = original
        .reparameterize(spec(0, 0), &mut graph_budget())
        .unwrap();
    let division = change
        .transformed_node(original.definition().outputs[0])
        .unwrap();
    assert!(matches!(
        change.program().eval_real(&[1.into()], &mut graph_budget()),
        Err(ExpressionError::Scalar { node, source: hyperreal::Problem::DivideByZero }) if node == division
    ));
    #[cfg(feature = "interval-program")]
    {
        assert!(matches!(
            change.program().eval_dyadic(
                    &[hyperinterval::DyadicInterval::point(1.into(), 0).unwrap()],
                    -64,
                    &mut graph_budget(),
                    &mut hyperinterval::DyadicBudget::new(16384, 1_000_000_000)
                ),
            Err(ExpressionError::Enclosure { node, source: hyperinterval::IntervalError::ContainsZero }) if node == division
        ));
    }
    let original = source();
    let mut measured = graph_budget();
    let expected = original.reparameterize(spec(2, 3), &mut measured).unwrap();
    let used = graph_budget().remaining_work() - measured.remaining_work();
    let mut exact = ExpressionBudget::new(1_000_000, used);
    assert_eq!(
        original
            .reparameterize(spec(2, 3), &mut exact)
            .unwrap()
            .program()
            .definition(),
        expected.program().definition()
    );
    assert_eq!(exact.remaining_work(), 0);
    assert!(matches!(
        original.reparameterize(spec(2, 3), &mut ExpressionBudget::new(1_000_000, used - 1)),
        Err(ExpressionError::WorkExhausted)
    ));
    assert!(matches!(
        original.reparameterize(spec(2, 3), &mut ExpressionBudget::new(1, 100_000_000)),
        Err(ExpressionError::SizeExhausted)
    ));
    let token = CancellationToken::new();
    token.cancel();
    let mut cancelled = graph_budget();
    cancelled.cancellation = Some(token);
    assert!(matches!(
        original.reparameterize(spec(2, 3), &mut cancelled),
        Err(ExpressionError::Cancelled)
    ));
    assert_eq!(
        original
            .reparameterize(spec(2, 3), &mut graph_budget())
            .unwrap()
            .program()
            .definition(),
        expected.program().definition()
    );
    let mut invalid = spec(1, 0);
    invalid.variable = SymbolId(999);
    assert!(matches!(
        original.reparameterize(invalid, &mut graph_budget()),
        Err(ExpressionError::UnboundVariable(SymbolId(999)))
    ));
}
