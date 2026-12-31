//! Interrupt graph construction before a transformation or proposal can escape.
//! Small integer inputs avoid allocating scalar payloads in the tested operations.

use super::{budget, interrupt_each};
use hyperreal::Real;
use hypersolve::{
    SymbolId, SymbolRef,
    expression_program::{
        AffineParameterization, BinaryOperation, ExpressionBudget, ExpressionDefinition,
        ExpressionError, ExpressionNode, ExpressionProgram, UnaryOperation,
    },
};

/// Retain a named unused variable, a shared sum and an untransformed input.
fn source() -> ExpressionProgram {
    let variables = vec![SymbolId(9), SymbolId(5), SymbolId(7), SymbolId(1)];
    let mut nodes: Vec<_> = variables
        .iter()
        .map(|&id| ExpressionNode::Variable(SymbolRef::new(id, Some(format!("x{}", id.0)))))
        .collect();
    nodes.push(ExpressionNode::Binary {
        operation: BinaryOperation::Add,
        left: 0,
        right: 1,
    });
    nodes.push(ExpressionNode::Unary {
        operation: UnaryOperation::Neg,
        input: 4,
    });
    ExpressionProgram::from_definition(
        ExpressionDefinition {
            variables,
            nodes,
            outputs: vec![4, 5, 3],
        },
        &mut budget(),
    )
    .unwrap()
}

/// Require the diagnostic chain to reach the original expression owner.
fn graph_error(error: impl std::error::Error) -> ExpressionError {
    let mut cause = error.source().expect("adapter must preserve its cause");
    loop {
        if let Some(e) = cause.downcast_ref::<ExpressionError>() {
            return e.clone();
        }
        cause = cause.source().expect("missing graph diagnostic");
    }
}

/// Evaluate the complete output vector after recovery, including any guard prefix.
fn evaluate(program: &ExpressionProgram) -> Vec<Real> {
    program
        .eval_real(&[1, 2, 3, 4].map(Real::from), &mut budget())
        .unwrap()
}

/// Substitution reuses an inner root twice while retaining all three guards.
#[test]
fn composition() {
    let p = source();
    let bindings = [2, 0, 1, 2];
    let result = interrupt_each(|| {
        |b: &mut ExpressionBudget| p.compose(&p, &bindings, b).map_err(graph_error)
    });
    assert_eq!(result.bindings(), bindings);
    assert_eq!(result.outer_node(0), Some(3));
    assert_eq!(result.outer_node(3), Some(3));
    assert_eq!(
        evaluate(result.program()),
        [3, -3, 4, 7, -7, 4].map(Real::from)
    );
    assert_eq!(evaluate(&p), [3, -3, 4].map(Real::from));
}

/// Apply output scaling after replacing the first input by one plus twice itself.
#[test]
fn affine() {
    let p = source();
    let result = interrupt_each(|| {
        let spec = AffineParameterization {
            variable: SymbolId(9),
            offset: 1.into(),
            scale: 2.into(),
        };
        let p = &p;
        move |b: &mut ExpressionBudget| p.reparameterize(spec, b)
    });
    assert_eq!(evaluate(result.program()), [10, -10, 8].map(Real::from));
    assert!(std::ptr::eq(
        result.parameterization(),
        result.clone().parameterization()
    ));
}

/// The primitive schedule and the estimate each need their own complete admission.
#[cfg(feature = "float-proposal-program")]
#[test]
fn proposal() {
    let p = source();
    let proposal =
        interrupt_each(|| |b: &mut ExpressionBudget| p.float_proposal(b).map_err(graph_error));
    let values = interrupt_each(|| {
        |b: &mut ExpressionBudget| proposal.estimate(&[1., 2., 3., 4.], b).map_err(graph_error)
    });
    assert_eq!(values, [3., -3., 4.]);
    assert_eq!(evaluate(proposal.source()), [3, -3, 4].map(Real::from));
}

/// Reorder three coordinates and translate only the original first binding.
#[cfg(feature = "coordinate-program")]
fn chart() -> hypersolve::expression_program::CoordinateChange {
    let identity: Vec<Vec<Real>> = (0..3)
        .map(|r| (0..3).map(|c| Real::from(u8::from(r == c))).collect())
        .collect();
    hypersolve::expression_program::CoordinateChange {
        variables: vec![SymbolId(7), SymbolId(9), SymbolId(5)],
        origin: vec![0.into(), 1.into(), 0.into()],
        to_source: identity.clone(),
        from_source: identity,
    }
}

/// Preserve the strict inverse receipts alongside the translated graph.
#[cfg(feature = "coordinate-program")]
#[test]
fn coordinates() {
    let p = source();
    let result = interrupt_each(|| {
        let input = chart();
        let program = &p;
        move |b: &mut ExpressionBudget| program.change_coordinates(input, b).map_err(graph_error)
    });
    assert_eq!(result.inverse_evidence().len(), 9);
    assert_eq!(evaluate(result.program()), [4, -4, 4].map(Real::from));
}

/// Reusing a chart must yield the identity transition on chart variables alone.
#[cfg(feature = "coordinate-transition")]
#[test]
fn transition() {
    let p = source().change_coordinates(chart(), &mut budget()).unwrap();
    let result =
        interrupt_each(|| |b: &mut ExpressionBudget| p.transition_to(&p, b).map_err(graph_error));
    let values = [3, 1, 2].map(Real::from);
    assert_eq!(
        result.program().eval_real(&values, &mut budget()).unwrap(),
        values
    );
    assert_eq!(result.matrix(), chart().to_source);
    assert_eq!(result.origin(), [Real::zero(), Real::zero(), Real::zero()]);
}

/// Recover the full identity frame including both sets of residual proofs.
#[cfg(feature = "qr-coordinates")]
#[test]
fn qr() {
    use hypersolve::expression_program::QrCoordinateRequest;
    // Initialize scalar reciprocal storage before counting graph requests.
    assert_eq!(Real::one().inverse().unwrap(), Real::one());
    let p = source();
    let result = interrupt_each(|| {
        let input = chart();
        let spec = QrCoordinateRequest {
            variables: input.variables,
            origin: input.origin,
            basis: input.to_source,
        };
        let program = &p;
        move |b: &mut ExpressionBudget| program.qr_coordinates(spec, b).map_err(graph_error)
    });
    assert_eq!(result.norm_evidence().len(), 3);
    assert_eq!(result.coordinates().inverse_evidence().len(), 9);
    assert_eq!(result.reconstruction_evidence().len(), 9);
    assert_eq!(result.upper(), chart().to_source);
    assert_eq!(
        evaluate(result.coordinates().program()),
        [4, -4, 4].map(Real::from)
    );
}
