//! Interrupt individual graph allocations without disturbing the caller's input storage.

use super::{CANCEL_ON_ORDINAL, REFUSAL};

use hypersolve::{
    Expr, SymbolId, SymbolRef,
    expression_program::{
        ExpressionBudget, ExpressionDefinition, ExpressionError, ExpressionNode, ExpressionProgram,
    },
    work_budget::CancellationToken,
};

/// Keep structural limits above the small fixtures so only the injected event can stop them.
fn budget() -> ExpressionBudget {
    ExpressionBudget::new(10_000, 100_000)
}

/// Use sparse descending identifiers, named references and repeated out-of-order outputs.
fn definition() -> ExpressionDefinition {
    let variables: Vec<_> = (0..19).map(|i| SymbolId(u32::MAX - 37 * i)).collect();
    let nodes = variables
        .iter()
        .rev()
        .map(|&id| ExpressionNode::Variable(SymbolRef::new(id, Some(format!("slot-{}", id.0)))))
        .collect();
    ExpressionDefinition {
        variables,
        nodes,
        outputs: vec![18, 0, 18],
    }
}

/// Count requests after setup, then refuse and cancel at each ordinal
/// independently. Build owned inputs outside the armed allocator. Return
/// the last successful retry on a fresh budget and check that its request
/// count still matches the sweep. Initialize any shared scalar caches before
/// entry. Scalar allocations would otherwise shift the graph ordinals.
fn interrupt_each<T, F>(prepare: impl Fn() -> F) -> T
where
    F: FnOnce(&mut ExpressionBudget) -> Result<T, ExpressionError>,
{
    let measure = || {
        let mut graph = budget();
        let run = prepare();
        REFUSAL.set(Some((0, usize::MAX)));
        let result = run(&mut graph);
        let count = usize::MAX - REFUSAL.take().unwrap().1;
        (result.unwrap(), count)
    };
    let (first, count) = measure();
    assert!(count > 0);
    drop(first);
    for at in 0..count {
        for cancel in [false, true] {
            let token = CancellationToken::new();
            let mut graph = budget();
            graph.cancellation = Some(token.clone());
            let run = prepare();
            if cancel {
                CANCEL_ON_ORDINAL.set(Some(token.clone()));
            }
            REFUSAL.set(Some((0, at)));
            let result = run(&mut graph);
            let pending = REFUSAL.take();
            let unused = CANCEL_ON_ORDINAL.take();
            assert!(pending.is_none() && unused.is_none(), "{at}/{count}");
            assert_eq!(token.is_cancelled(), cancel);
            assert!(
                matches!(
                    (cancel, result),
                    (true, Err(ExpressionError::Cancelled))
                        | (false, Err(ExpressionError::StorageUnavailable))
                ),
                "cancel={cancel}, request {at}/{count}"
            );
        }
    }
    let (retry, requests) = measure();
    assert_eq!(requests, count, "graph allocation count changed on retry");
    retry
}

/// Include the final publication allocation, even for a definition with no slots.
#[test]
fn cancellation_at_definition_publication() {
    for input in [
        definition(),
        ExpressionDefinition {
            variables: vec![],
            nodes: vec![],
            outputs: vec![],
        },
    ] {
        let source = interrupt_each(|| {
            let copy = input.clone();
            move |graph: &mut ExpressionBudget| ExpressionProgram::from_definition(copy, graph)
        });
        assert_eq!(source.definition(), &input);
        assert!(std::ptr::eq(
            source.definition(),
            source.clone().definition()
        ));
    }
}

/// Require a complete name and every source occurrence after stack and node growth.
#[test]
fn import_named_tree() {
    let key = SymbolId(17);
    let mut expr = Expr::symbol(key, "θ");
    for _ in 0..48 {
        expr = Expr::Add(Box::new(expr), Box::new(Expr::anonymous_symbol(key)));
    }
    let source = [expr];
    let program = interrupt_each(|| {
        |graph: &mut ExpressionBudget| ExpressionProgram::compile(&source, &[key], graph)
    });
    assert_eq!(program.definition().nodes.len(), 97);
    assert_eq!(
        program.definition().nodes[0],
        ExpressionNode::Variable(SymbolRef::new(key, Some("θ".into())))
    );
    assert_eq!(
        program.eval_real(&[1.into()], &mut budget()).unwrap(),
        [hyperreal::Real::from(49)]
    );
}

/// Reversed bindings exercise both the wide lookup and each derivative column.
/// Preserve original outputs in front of the column-major identity submatrix.
#[test]
fn ordered_columns_and_repeated_outputs() {
    let input = definition();
    let source = ExpressionProgram::from_definition(input.clone(), &mut budget()).unwrap();
    let arguments = (1..=19).map(hyperreal::Real::from).collect::<Vec<_>>();
    let values =
        interrupt_each(|| |graph: &mut ExpressionBudget| source.eval_real(&arguments, graph));
    assert_eq!(values, [1, 19, 1].map(hyperreal::Real::from));
    let columns = [input.variables[18], input.variables[0], input.variables[7]];
    let jacobian =
        interrupt_each(|| |graph: &mut ExpressionBudget| source.jacobian(&columns, graph));
    assert_eq!(jacobian.source().definition(), &input);
    assert_eq!(jacobian.variables(), &columns);
    assert_eq!(
        jacobian
            .program()
            .eval_real(&arguments, &mut budget())
            .unwrap(),
        [1, 19, 1, 0, 1, 0, 1, 0, 1, 0, 0, 0].map(hyperreal::Real::from)
    );
    let empty = interrupt_each(|| |graph: &mut ExpressionBudget| source.jacobian(&[], graph));
    assert!(std::ptr::eq(
        empty.program().definition(),
        source.definition()
    ));
}

/// An empty Cartesian product still needs its argument and output rows.
#[cfg(feature = "interval-program")]
#[test]
fn vacuous_enclosure_still_needs_storage() {
    use hyperinterval::{DyadicBudget, DyadicInterval};
    let source = ExpressionProgram::from_definition(definition(), &mut budget()).unwrap();
    let program = source
        .jacobian(&[SymbolId(u32::MAX)], &mut budget())
        .unwrap();
    let values = vec![DyadicInterval::empty(); 19];
    let report = interrupt_each(|| {
        |graph: &mut ExpressionBudget| {
            program.enclose_regular(&values, -32, graph, &mut DyadicBudget::new(1024, 100_000))
        }
    });
    assert_eq!(report.arguments(), &values);
    assert_eq!(report.values(), vec![DyadicInterval::empty(); 6]);
}

/// A nonempty zero box reaches the activity table, use counts, traversal
/// and shared interval copies without allocating large integer payloads.
#[cfg(feature = "interval-program")]
#[test]
fn repeated_dyadic_outputs() {
    use hyperinterval::{DyadicBudget, DyadicInterval};
    let source = ExpressionProgram::from_definition(definition(), &mut budget()).unwrap();
    let program = source.jacobian(&[], &mut budget()).unwrap();
    let zero = DyadicInterval::point(0.into(), 0).unwrap();
    let values = vec![zero.clone(); 19];
    let report = interrupt_each(|| {
        |graph: &mut ExpressionBudget| {
            program.enclose_regular(&values, -32, graph, &mut DyadicBudget::new(1024, 100_000))
        }
    });
    assert_eq!(report.arguments(), &values);
    assert_eq!(report.values(), vec![zero; 3]);
}

/// Source order determines the first error, including at a hash table growth
/// boundary. An insufficient charge stops before inspecting that record.
#[test]
fn duplicate_and_missing_bindings_follow_source_order() {
    let input = definition();
    let first = input.variables[2];
    let second = input.variables[0];
    let mut invalid = input.clone();
    invalid.variables[3] = first;
    invalid.variables[4] = second;
    let mut short = ExpressionBudget::new(100, 3);
    assert!(matches!(
        ExpressionProgram::from_definition(invalid.clone(), &mut short),
        Err(ExpressionError::WorkExhausted)
    ));
    assert_eq!(short.remaining_work(), 0);
    let mut exact = ExpressionBudget::new(100, 4);
    assert!(
        matches!(ExpressionProgram::from_definition(invalid, &mut exact), Err(ExpressionError::DuplicateVariable(id)) if id == first)
    );
    assert_eq!(exact.remaining_work(), 0);
    let program = ExpressionProgram::from_definition(input, &mut budget()).unwrap();
    assert!(matches!(
        program.jacobian(&[first, SymbolId(0), first], &mut budget()),
        Err(ExpressionError::UnboundVariable(SymbolId(0)))
    ));
    assert!(
        matches!(program.jacobian(&[first,first,SymbolId(0)], &mut budget()),Err(ExpressionError::DuplicateVariable(id)) if id==first)
    );
}

/// Interrupt binding, graph and output storage for an empty list and for
/// nine ragged numerators. Reuse the same denominator on each retry.
#[test]
fn bivariate_tables() {
    use hypersolve::BivariatePolynomial;
    let axes = [SymbolId(7), SymbolId(2)];
    let weight = BivariatePolynomial::new(vec![vec![0.into(), 1.into()]]);
    let rows: Vec<_> = (0..9)
        .map(|n| BivariatePolynomial::new(vec![vec![], vec![], vec![n.into()]]))
        .collect();
    for count in [0, rows.len()] {
        let program = interrupt_each(|| {
            |b: &mut ExpressionBudget| {
                ExpressionProgram::from_bivariate_quotients(&rows[..count], &weight, axes, b)
            }
        });
        assert_eq!(program.definition().variables, axes);
        // At (u,v) = (2,4), each n*u²/v equals n, including n = 0.
        assert_eq!(
            program
                .eval_real(&[2.into(), 4.into()], &mut budget())
                .unwrap(),
            (0..count)
                .map(|n| hyperreal::Real::from(n as i32))
                .collect::<Vec<_>>()
        );
        if count > 0 {
            let guard = program.definition().outputs[0];
            assert!(matches!(
                program.eval_real(&[2.into(),0.into()], &mut budget()),
                Err(ExpressionError::Scalar { node, .. }) if node == guard
            ));
        }
    }
}

/// Verify graph storage through each source-bound transformation and primitive view.
mod adapters;

/// Both product-rule contributions use their original operand slots after retry.
#[test]
fn product_jacobian_storage() {
    let ids = [SymbolId(1), SymbolId(0)];
    let [x, y] = ids.map(Expr::anonymous_symbol);
    let source = ExpressionProgram::compile(&[x * y], &ids, &mut budget()).unwrap();
    let jac = interrupt_each(|| |b: &mut ExpressionBudget| source.jacobian(&ids, b));
    assert_eq!(
        jac.program()
            .eval_real(&[3.into(), 5.into()], &mut budget())
            .unwrap(),
        [15, 5, 3].map(hyperreal::Real::from)
    );
}

/// Differentiate a generated partial a second time and divide by two factorial.
#[cfg(feature = "taylor-model")]
#[test]
fn power_coefficients_storage() {
    use hypersolve::expression_program::{CoefficientRequest, TaylorError};
    let x = SymbolId(10);
    let source =
        ExpressionProgram::compile(&[Expr::anonymous_symbol(x).powi(2)], &[x], &mut budget())
            .unwrap();
    let requests = [CoefficientRequest {
        output: 0,
        powers: vec![(x, 2)],
    }];
    let program = interrupt_each(|| {
        |b: &mut ExpressionBudget| {
            source
                .coefficients(&requests, b)
                .map_err(|error| match error {
                    TaylorError::Expression(e) => e,
                    other => panic!("unexpected coefficient failure {other:?}"),
                })
        }
    });
    let values = program
        .program()
        .eval_real(&[3.into()], &mut budget())
        .unwrap();
    assert_eq!(
        values[program.coefficient_output(0).unwrap()],
        hyperreal::Real::one()
    );
}
