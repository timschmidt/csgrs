//! Exact sparse polynomial maps over a shared Taylor model, including their truncation and replay evidence.

#![cfg(feature = "taylor-polynomial")]
use hyperinterval::{DyadicBudget, DyadicInterval};
use hypersolve::{
    Expr, SymbolId,
    expression_program::{
        ExpressionBudget, ExpressionProgram, TaylorPolynomialModel, TaylorRequest,
    },
};
use std::sync::Arc;

/// Give the fixture a fresh expression graph entry limit and work allowance.
fn graph_budget() -> ExpressionBudget {
    ExpressionBudget::new(100_000, 10_000_000)
}

/// Give dyadic operations a fresh coefficient bit limit and work allowance.
fn arithmetic_budget() -> DyadicBudget {
    DyadicBudget::new(16384, 1_000_000_000)
}

/// Construct the closed dyadic interval whose integer endpoints are scaled by two to the given exponent.
fn dyadic(l: i64, u: i64, e: i32) -> DyadicInterval {
    DyadicInterval::new(l.into(), u.into(), e).unwrap()
}

/// Track the discarded square in (1+x)(x−1), then square the result and check each stage’s product evidence.
#[test]
fn product_accounts_for_discarded_square_and_accepts_generated_input() {
    let x = Expr::anonymous_symbol(SymbolId(7));
    let source = ExpressionProgram::compile(
        &[Expr::int(1) + x.clone(), x - Expr::int(1)],
        &[SymbolId(7)],
        &mut graph_budget(),
    )
    .unwrap();
    let source = Arc::new(
        source
            .taylor_model(
                TaylorRequest {
                    center: vec![dyadic(0, 0, 0)],
                    domain: vec![dyadic(-1, 1, 0)],
                    order: 1,
                    precision: -64,
                },
                &mut graph_budget(),
                &mut arithmetic_budget(),
            )
            .unwrap(),
    );
    let u = Expr::anonymous_symbol(SymbolId(20));
    let v = Expr::anonymous_symbol(SymbolId(21));
    let map =
        ExpressionProgram::compile(&[u * v], &[SymbolId(20), SymbolId(21)], &mut graph_budget())
            .unwrap();
    let result = TaylorPolynomialModel::new(
        source.clone(),
        map,
        &mut graph_budget(),
        &mut arithmetic_budget(),
    )
    .unwrap();
    assert_eq!(result.remainder(0), Some(&dyadic(0, 1, 0)));
    assert_eq!(result.range(), &[dyadic(-1, 0, 0)]);
    assert!(Arc::ptr_eq(result.source(), &source));
    let y = Expr::anonymous_symbol(SymbolId(9));
    let square =
        ExpressionProgram::compile(&[y.clone() * y], &[SymbolId(9)], &mut graph_budget()).unwrap();
    let next = result
        .transform(square, &mut graph_budget(), &mut arithmetic_budget())
        .unwrap();
    assert_eq!(next.range(), &[dyadic(0, 1, 0)]);
    assert_eq!(next.stage_count(), 2);
    // A reused input carries its producer's evidence, but is not a multiplication
    // performed at this stage. Evidence lookup must preserve the map/node identity.
    for (stage, map) in next.maps().enumerate() {
        for (node, definition) in map.definition().nodes.iter().enumerate() {
            let multiplication = matches!(
                definition,
                hypersolve::expression_program::ExpressionNode::Binary {
                    operation: hypersolve::expression_program::BinaryOperation::Mul,
                    ..
                }
            );
            assert_eq!(next.product(stage, node).is_some(), multiplication);
        }
    }
    assert_eq!(
        next.enclose_on(
            &[dyadic(0, 0, 0)],
            &mut graph_budget(),
            &mut arithmetic_budget()
        )
        .unwrap()
        .bounds(),
        &[dyadic(1, 1, 0)]
    );
}

/// A map with no outputs has an empty image on an empty input and a zero-dimensional unit image at a point.
#[test]
fn subdomain_result_distinguishes_empty_from_unit_with_zero_outputs() {
    let source = ExpressionProgram::compile(&[], &[SymbolId(0)], &mut graph_budget()).unwrap();
    let source = Arc::new(
        source
            .taylor_model(
                TaylorRequest {
                    center: vec![dyadic(0, 0, 0)],
                    domain: vec![dyadic(-1, 1, 0)],
                    order: 1,
                    precision: -64,
                },
                &mut graph_budget(),
                &mut arithmetic_budget(),
            )
            .unwrap(),
    );
    let map = ExpressionProgram::compile(&[], &[], &mut graph_budget()).unwrap();
    let model =
        TaylorPolynomialModel::new(source, map, &mut graph_budget(), &mut arithmetic_budget())
            .unwrap();
    assert!(
        model
            .enclose_on(
                &[DyadicInterval::empty()],
                &mut graph_budget(),
                &mut arithmetic_budget()
            )
            .unwrap()
            .is_empty()
    );
    assert!(
        !model
            .enclose_on(
                &[dyadic(0, 0, 0)],
                &mut graph_budget(),
                &mut arithmetic_budget()
            )
            .unwrap()
            .is_empty()
    );
}

/// Build order-zero models of 1/(1−x) and 1/(1+x) on `[−1/4, 1/4]` with a shared source.
fn reciprocal_pair() -> Arc<hypersolve::expression_program::TaylorModel> {
    let x = Expr::anonymous_symbol(SymbolId(7));
    let p = ExpressionProgram::compile(
        &[
            Expr::int(1) / (Expr::int(1) - x.clone()),
            Expr::int(1) / (Expr::int(1) + x),
        ],
        &[SymbolId(7)],
        &mut graph_budget(),
    )
    .unwrap();
    Arc::new(
        p.taylor_model(
            TaylorRequest {
                center: vec![dyadic(0, 0, 0)],
                domain: vec![dyadic(-1, 1, -2)],
                order: 0,
                precision: -64,
            },
            &mut graph_budget(),
            &mut arithmetic_budget(),
        )
        .unwrap(),
    )
}

/// Check each product remainder contribution and enclose exact rational products and differences at 33 points.
#[test]
fn nonlinear_remainders_and_all_cross_terms_cover_independent_rational_values() {
    use hyperreal::{Rational, Real};
    let source = reciprocal_pair();
    assert_ne!(source.remainder()[0], dyadic(0, 0, 0));
    let u = Expr::anonymous_symbol(SymbolId(0));
    let v = Expr::anonymous_symbol(SymbolId(1));
    let map = ExpressionProgram::compile(
        &[u.clone() * v.clone(), u - v],
        &[SymbolId(0), SymbolId(1)],
        &mut graph_budget(),
    )
    .unwrap();
    let product_node = map.definition().outputs[0];
    let model = TaylorPolynomialModel::new(
        source.clone(),
        map,
        &mut graph_budget(),
        &mut arithmetic_budget(),
    )
    .unwrap();
    let proof = model.product(0, product_node).unwrap();
    assert!(proof.discarded_terms().is_empty());
    assert_eq!(proof.truncation(), &dyadic(0, 0, 0));
    assert_eq!(
        proof.left_polynomial_times_right_remainder(),
        &source.remainder()[1]
    );
    assert_eq!(
        proof.right_polynomial_times_left_remainder(),
        &source.remainder()[0]
    );
    assert_eq!(
        proof.remainder_product(),
        &source.remainder()[0]
            .mul(&source.remainder()[1], &mut arithmetic_budget())
            .unwrap()
    );
    assert_eq!(model.terms(0).unwrap().get(&[]), Some(&Real::one()));
    assert_ne!(model.range()[1], dyadic(0, 0, 0)); // equal interval bounds are not equal functions
    for k in -16..=16 {
        let x = Rational::from(k) / Rational::from(64);
        let f = Rational::from(1) / (Rational::from(1) - &x);
        let h = Rational::from(1) / (Rational::from(1) + &x);
        let expected = [&f * &h, &f - &h];
        let sub = model
            .enclose_on(
                &[dyadic(k, k, -6)],
                &mut graph_budget(),
                &mut arithmetic_budget(),
            )
            .unwrap();
        assert!(!sub.is_empty());
        for (index, value) in expected.iter().enumerate() {
            assert!(
                model.range()[index]
                    .to_rational(&mut arithmetic_budget())
                    .unwrap()
                    .contains_point(value)
            );
            assert!(
                sub.bounds()[index]
                    .to_rational(&mut arithmetic_budget())
                    .unwrap()
                    .contains_point(value)
            );
        }
    }
}

/// Expand (x+y)(x−y) at order one and check both discarded squares and the zero mixed coefficient.
#[test]
fn multivariate_convolution_combines_powers_and_retains_every_discarded_term() {
    use hyperreal::Real;
    let x = Expr::anonymous_symbol(SymbolId(5));
    let y = Expr::anonymous_symbol(SymbolId(2));
    let p = ExpressionProgram::compile(
        &[x.clone() + y.clone(), x - y],
        &[SymbolId(5), SymbolId(2)],
        &mut graph_budget(),
    )
    .unwrap();
    let source = Arc::new(
        p.taylor_model(
            TaylorRequest {
                center: vec![dyadic(0, 0, 0), dyadic(0, 0, 0)],
                domain: vec![dyadic(-1, 1, 0), dyadic(-2, 2, 0)],
                order: 1,
                precision: -64,
            },
            &mut graph_budget(),
            &mut arithmetic_budget(),
        )
        .unwrap(),
    );
    let u = Expr::anonymous_symbol(SymbolId(0));
    let v = Expr::anonymous_symbol(SymbolId(1));
    let map =
        ExpressionProgram::compile(&[u * v], &[SymbolId(0), SymbolId(1)], &mut graph_budget())
            .unwrap();
    let node = map.definition().outputs[0];
    let model =
        TaylorPolynomialModel::new(source, map, &mut graph_budget(), &mut arithmetic_budget())
            .unwrap();
    let proof = model.product(0, node).unwrap();
    assert_eq!(
        proof.discarded_terms().get(&[(SymbolId(5), 2)]),
        Some(&Real::one())
    );
    assert_eq!(
        proof.discarded_terms().get(&[(SymbolId(2), 2)]),
        Some(&Real::from(-1))
    );
    assert_eq!(
        proof
            .discarded_terms()
            .get(&[(SymbolId(2), 1), (SymbolId(5), 1)]),
        Some(&Real::zero())
    );
    assert_eq!(proof.truncation(), &dyadic(-4, 1, 0));
    assert_eq!(model.range(), &[dyadic(-4, 1, 0)]);
}

/// Check input arity, reachable unsupported operations, restriction outside the source, and empty and unit domains.
#[test]
fn empty_unit_shapes_unsupported_nodes_and_source_domains_are_explicit() {
    use hypersolve::expression_program::{
        ExpressionDefinition, ExpressionNode, TaylorError, TaylorPolynomialError as E,
        UnaryOperation,
    };
    let source = reciprocal_pair();
    let wrong = ExpressionProgram::compile(&[], &[], &mut graph_budget()).unwrap();
    assert!(matches!(
        TaylorPolynomialModel::new(
            source.clone(),
            wrong,
            &mut graph_budget(),
            &mut arithmetic_budget()
        ),
        Err(E::InputCount {
            expected: 2,
            actual: 0
        })
    ));
    let u = Expr::anonymous_symbol(SymbolId(0));
    let unsupported =
        ExpressionProgram::compile(&[u.sin()], &[SymbolId(0), SymbolId(1)], &mut graph_budget())
            .unwrap();
    assert!(matches!(
        TaylorPolynomialModel::new(
            source.clone(),
            unsupported,
            &mut graph_budget(),
            &mut arithmetic_budget()
        ),
        Err(E::UnsupportedOperation { .. })
    ));
    let unused = ExpressionProgram::from_definition(
        ExpressionDefinition {
            variables: vec![SymbolId(0), SymbolId(1)],
            nodes: vec![
                ExpressionNode::Constant(0.into()),
                ExpressionNode::Unary {
                    operation: UnaryOperation::Ln,
                    input: 0,
                },
            ],
            outputs: vec![0],
        },
        &mut graph_budget(),
    )
    .unwrap();
    let zero = TaylorPolynomialModel::new(
        source,
        unused,
        &mut graph_budget(),
        &mut arithmetic_budget(),
    )
    .unwrap();
    assert_eq!(zero.range(), &[dyadic(0, 0, 0)]);
    assert!(matches!(
        zero.enclose_on(
            &[dyadic(2, 3, 0)],
            &mut graph_budget(),
            &mut arithmetic_budget()
        ),
        Err(E::Taylor(TaylorError::OutsideDomain { slot: 0 }))
    ));
    let p = ExpressionProgram::compile(&[], &[SymbolId(4)], &mut graph_budget()).unwrap();
    let empty = Arc::new(
        p.taylor_model(
            TaylorRequest {
                center: vec![dyadic(0, 0, 0)],
                domain: vec![DyadicInterval::empty()],
                order: 1,
                precision: -64,
            },
            &mut graph_budget(),
            &mut arithmetic_budget(),
        )
        .unwrap(),
    );
    let constant = ExpressionProgram::compile(&[Expr::int(7)], &[], &mut graph_budget()).unwrap();
    let empty = TaylorPolynomialModel::new(
        empty,
        constant,
        &mut graph_budget(),
        &mut arithmetic_budget(),
    )
    .unwrap();
    assert!(empty.is_empty());
    assert_eq!(empty.range(), &[DyadicInterval::empty()]);
    assert!(empty.terms(0).is_none());
    let p = ExpressionProgram::compile(&[], &[], &mut graph_budget()).unwrap();
    let unit = Arc::new(
        p.taylor_model(
            TaylorRequest {
                center: vec![],
                domain: vec![],
                order: 0,
                precision: -64,
            },
            &mut graph_budget(),
            &mut arithmetic_budget(),
        )
        .unwrap(),
    );
    let constant = ExpressionProgram::compile(&[Expr::int(7)], &[], &mut graph_budget()).unwrap();
    let unit = TaylorPolynomialModel::new(
        unit,
        constant,
        &mut graph_budget(),
        &mut arithmetic_budget(),
    )
    .unwrap();
    assert!(!unit.is_empty());
    assert_eq!(unit.range(), &[dyadic(7, 7, 0)]);
    assert!(
        !unit
            .enclose_on(&[], &mut graph_budget(), &mut arithmetic_budget())
            .unwrap()
            .is_empty()
    );
}

/// Exercise graph and arithmetic exhaustion, cancellation, and reuse of the same source through 32 identity maps.
#[test]
fn budgets_cancellation_and_generated_chain_retry_preserve_inputs() {
    use hypersolve::{
        expression_program::{ExpressionError, TaylorError, TaylorPolynomialError as E},
        work_budget::CancellationToken,
    };
    let source = reciprocal_pair();
    let u = Expr::anonymous_symbol(SymbolId(0));
    let v = Expr::anonymous_symbol(SymbolId(1));
    let map =
        ExpressionProgram::compile(&[u * v], &[SymbolId(0), SymbolId(1)], &mut graph_budget())
            .unwrap();
    assert!(matches!(
        TaylorPolynomialModel::new(
            source.clone(),
            map.clone(),
            &mut ExpressionBudget::new(100_000, 0),
            &mut arithmetic_budget()
        ),
        Err(E::Taylor(TaylorError::Expression(
            ExpressionError::WorkExhausted
        )))
    ));
    assert!(matches!(
        TaylorPolynomialModel::new(
            source.clone(),
            map.clone(),
            &mut ExpressionBudget::new(1, 100_000),
            &mut arithmetic_budget()
        ),
        Err(E::Taylor(TaylorError::Expression(
            ExpressionError::SizeExhausted
        )))
    ));
    let token = CancellationToken::new();
    token.cancel();
    let mut budget = graph_budget();
    budget.cancellation = Some(token);
    assert!(matches!(
        TaylorPolynomialModel::new(
            source.clone(),
            map.clone(),
            &mut budget,
            &mut arithmetic_budget()
        ),
        Err(E::Taylor(TaylorError::Expression(
            ExpressionError::Cancelled
        )))
    ));
    assert!(
        TaylorPolynomialModel::new(
            source.clone(),
            map.clone(),
            &mut graph_budget(),
            &mut DyadicBudget::new(1, 0)
        )
        .is_err()
    );
    let model = TaylorPolynomialModel::new(
        source.clone(),
        map,
        &mut graph_budget(),
        &mut arithmetic_budget(),
    )
    .unwrap();
    let before = format!("{model:?}");
    let identity = ExpressionProgram::compile(
        &[Expr::anonymous_symbol(SymbolId(0))],
        &[SymbolId(0)],
        &mut graph_budget(),
    )
    .unwrap();
    assert!(
        model
            .transform(
                identity.clone(),
                &mut ExpressionBudget::new(100_000, 0),
                &mut arithmetic_budget()
            )
            .is_err()
    );
    assert_eq!(format!("{model:?}"), before);
    let mut chain = model.clone();
    for _ in 0..32 {
        chain = chain
            .transform(
                identity.clone(),
                &mut graph_budget(),
                &mut arithmetic_budget(),
            )
            .unwrap();
    }
    assert_eq!(chain.stage_count(), 33);
    assert_eq!(chain.range(), model.range());
    assert!(Arc::ptr_eq(chain.source(), &source));
}

/// Measure graph and arithmetic work for one product. One unit less in either budget fails and the exact limits succeed.
#[test]
fn final_work_cutoffs_do_not_publish_partial_products() {
    let source = reciprocal_pair();
    let u = Expr::anonymous_symbol(SymbolId(0));
    let v = Expr::anonymous_symbol(SymbolId(1));
    let map =
        ExpressionProgram::compile(&[u * v], &[SymbolId(0), SymbolId(1)], &mut graph_budget())
            .unwrap();
    let (mut graph, mut arithmetic) = (graph_budget(), arithmetic_budget());
    let gw = graph.remaining_work();
    let aw = arithmetic.remaining_work();
    let model =
        TaylorPolynomialModel::new(source.clone(), map.clone(), &mut graph, &mut arithmetic)
            .unwrap();
    let needed_graph = gw - graph.remaining_work();
    let needed_arithmetic = aw - arithmetic.remaining_work();
    assert!(needed_graph > 0 && needed_arithmetic > 0);
    assert!(
        TaylorPolynomialModel::new(
            source.clone(),
            map.clone(),
            &mut ExpressionBudget::new(100_000, needed_graph - 1),
            &mut arithmetic_budget()
        )
        .is_err()
    );
    assert!(
        TaylorPolynomialModel::new(
            source.clone(),
            map.clone(),
            &mut graph_budget(),
            &mut DyadicBudget::new(16384, needed_arithmetic - 1)
        )
        .is_err()
    );
    let exact = TaylorPolynomialModel::new(
        source,
        map,
        &mut ExpressionBudget::new(100_000, needed_graph),
        &mut DyadicBudget::new(16384, needed_arithmetic),
    )
    .unwrap();
    assert_eq!(format!("{exact:?}"), format!("{model:?}"));
}

/// Read the completed model and its multiplication evidence with scalar dispatch recording enabled.
#[cfg(feature = "dispatch-trace")]
#[test]
fn retained_evidence_access_preserves_zero_dispatch() {
    use hyperreal::dispatch_trace;
    let source = reciprocal_pair();
    let u = Expr::anonymous_symbol(SymbolId(0));
    let v = Expr::anonymous_symbol(SymbolId(1));
    let map =
        ExpressionProgram::compile(&[u * v], &[SymbolId(0), SymbolId(1)], &mut graph_budget())
            .unwrap();
    let node = map.definition().outputs[0];
    let model =
        TaylorPolynomialModel::new(source, map, &mut graph_budget(), &mut arithmetic_budget())
            .unwrap();
    dispatch_trace::reset();
    dispatch_trace::with_recording(|| {
        assert!(!model.is_empty());
        assert_eq!(model.stage_count(), 1);
        assert_eq!(model.maps().count(), 1);
        assert!(model.terms(0).is_some());
        assert!(model.remainder(0).is_some());
        assert!(model.product(0, node).is_some());
        assert_eq!(model.source().request().order, 0);
        assert_eq!(model.range().len(), 1);
    });
    let trace = dispatch_trace::take_trace();
    assert!(trace.dispatch.is_empty());
    assert_eq!(trace.rational, Default::default());
}

/// Compare the parent and two children on the same reciprocal pair, product and
/// quadratic map. Check the full model and remaining work, then reject corrupted inputs.
#[cfg(feature = "serde")]
#[test]
fn fresh_process_replay_reconstructs_every_source_and_map() {
    /// The exact libtest filter also identifies the only accepted harness prefix.
    const CASE: &str = "fresh_process_replay_reconstructs_every_source_and_map";
    use hypersolve::expression_program::ExpressionDefinition;
    /// Carries the source definition, request and ordered maps to the child replay process.
    const KEY: &str = "HYPERSOLVE_POLYNOMIAL_MODEL_REPLAY";
    /// Rebuild from the wire input with fresh budgets in both the parent and the child.
    fn evidence(encoded: &str) -> String {
        let (definition, request, maps): (
            ExpressionDefinition,
            TaylorRequest,
            Vec<ExpressionDefinition>,
        ) = serde_json::from_str(encoded).unwrap();
        let (mut graph, mut arithmetic) = (graph_budget(), arithmetic_budget());
        let p = ExpressionProgram::from_definition(definition, &mut graph).unwrap();
        let source = Arc::new(
            p.taylor_model(request, &mut graph, &mut arithmetic)
                .unwrap(),
        );
        let mut maps = maps.into_iter();
        let first = ExpressionProgram::from_definition(maps.next().unwrap(), &mut graph).unwrap();
        let mut model =
            TaylorPolynomialModel::new(source, first, &mut graph, &mut arithmetic).unwrap();
        for definition in maps {
            model = model
                .transform(
                    ExpressionProgram::from_definition(definition, &mut graph).unwrap(),
                    &mut graph,
                    &mut arithmetic,
                )
                .unwrap();
        }
        format!(
            "MODEL {model:?} work {} {}",
            graph.remaining_work(),
            arithmetic.remaining_work()
        )
    }
    if let Ok(encoded) = std::env::var(KEY) {
        println!("{}", evidence(&encoded));
        return;
    }
    let source = reciprocal_pair();
    let u = Expr::anonymous_symbol(SymbolId(0));
    let v = Expr::anonymous_symbol(SymbolId(1));
    let first =
        ExpressionProgram::compile(&[u * v], &[SymbolId(0), SymbolId(1)], &mut graph_budget())
            .unwrap();
    let y = Expr::anonymous_symbol(SymbolId(8));
    let second = ExpressionProgram::compile(
        &[Expr::int(1) - y.clone() * y],
        &[SymbolId(8)],
        &mut graph_budget(),
    )
    .unwrap();
    let encoded = serde_json::to_string(&(
        source.source().definition(),
        source.request(),
        [first.definition(), second.definition()],
    ))
    .unwrap();
    replay_comparison::check(CASE, KEY, &encoded, "MODEL ", &evidence(&encoded));
    let mut invalid = first.definition().clone();
    invalid.outputs[0] = usize::MAX;
    assert!(ExpressionProgram::from_definition(invalid, &mut graph_budget()).is_err());
    let mut invalid = source.request().clone();
    invalid.domain = vec![dyadic(-2, 2, 0)];
    assert!(
        source
            .source()
            .taylor_model(invalid, &mut graph_budget(), &mut arithmetic_budget())
            .is_err()
    );
}

/// Cancel the linear terms of (x+√2)(x−√2) exactly and verify the signed truncation remainders.
#[test]
fn algebraic_coefficients_remain_exact_through_multiplication_and_negation() {
    use hyperreal::Real;
    let root = Real::from(2).sqrt().unwrap();
    let x = Expr::anonymous_symbol(SymbolId(3));
    let p = ExpressionProgram::compile(
        &[x + Expr::real(root.clone())],
        &[SymbolId(3)],
        &mut graph_budget(),
    )
    .unwrap();
    let source = Arc::new(
        p.taylor_model(
            TaylorRequest {
                center: vec![dyadic(0, 0, 0)],
                domain: vec![dyadic(-1, 1, 0)],
                order: 1,
                precision: -64,
            },
            &mut graph_budget(),
            &mut arithmetic_budget(),
        )
        .unwrap(),
    );
    let u = Expr::anonymous_symbol(SymbolId(0));
    let product = u.clone() * (u - Expr::real(Real::from(2) * root));
    let map = ExpressionProgram::compile(
        &[product.clone(), -product],
        &[SymbolId(0)],
        &mut graph_budget(),
    )
    .unwrap();
    let model =
        TaylorPolynomialModel::new(source, map, &mut graph_budget(), &mut arithmetic_budget())
            .unwrap();
    assert_eq!(model.terms(0).unwrap().get(&[]), Some(&Real::from(-2)));
    assert_eq!(
        model.terms(0).unwrap().get(&[(SymbolId(3), 1)]),
        Some(&Real::zero())
    );
    assert_eq!(model.remainder(0), Some(&dyadic(0, 1, 0)));
    assert_eq!(model.remainder(1), Some(&dyadic(-1, 0, 0)));
    assert_eq!(model.range(), &[dyadic(-2, -1, 0), dyadic(1, 2, 0)]);
}

#[cfg(feature = "serde")]
/// Locate the executable used to reconstruct the model in a fresh process.
#[path = "support/replay_binary.rs"]
mod replay_binary;

#[cfg(feature = "serde")]
#[path = "support/replay_record.rs"]
mod replay_record;

#[cfg(feature = "serde")]
#[path = "support/replay_comparison.rs"]
mod replay_comparison;

/// A dense bivariate expansion retains every coefficient, including zeros.
/// Check canonical iteration and both sides of the degree-seven cutoff.
#[test]
fn wide_products_publish_ordered_terms_and_all_collisions() {
    use hyperreal::Real;
    let [x, y] = [SymbolId(7), SymbolId(2)];
    let source = ExpressionProgram::compile(
        &[Expr::anonymous_symbol(x) + Expr::anonymous_symbol(y)],
        &[x, y],
        &mut graph_budget(),
    )
    .unwrap();
    let source = Arc::new(
        source
            .taylor_model(
                TaylorRequest {
                    center: vec![dyadic(0, 0, 0); 2],
                    domain: vec![dyadic(-1, 1, 0); 2],
                    order: 7,
                    precision: -32,
                },
                &mut graph_budget(),
                &mut arithmetic_budget(),
            )
            .unwrap(),
    );
    let u = Expr::anonymous_symbol(x);
    let square = ExpressionProgram::compile(&[u.clone() * u], &[x], &mut graph_budget()).unwrap();
    let output = square.definition().outputs[0];
    let result = TaylorPolynomialModel::new(
        source,
        square,
        &mut graph_budget(),
        &mut arithmetic_budget(),
    )
    .unwrap();
    let kept = result.terms(0).unwrap();
    let discarded = result.product(0, output).unwrap().discarded_terms();
    assert_eq!((kept.len(), discarded.len()), (36, 84));
    for terms in [kept, discarded] {
        assert!(terms.iter().map(|(key, _)| key).is_sorted());
        assert!(terms.get(&[(x, 1), (y, 1)]).is_none());
        assert!(terms.get(&[(x, 0)]).is_none());
    }
    for degree in 0..=14 {
        for i in 0..=degree {
            let key = [(y, i), (x, degree - i)]
                .into_iter()
                .filter(|&(_, power)| power != 0)
                .collect::<Vec<_>>();
            let expected = match (degree, i) {
                (2, 1) => 2,
                (2, _) => 1,
                _ => 0,
            };
            let (terms, other) = if degree <= 7 {
                (kept, discarded)
            } else {
                (discarded, kept)
            };
            assert_eq!(terms.get(&key), Some(&Real::from(expected)), "{key:?}");
            assert!(other.get(&key).is_none());
        }
    }
    // Each square contributes [0,1], the mixed term contributes [-2,2].
    // Intersecting their sum with [-2,2] times itself keeps [-2,4].
    assert_eq!(result.range(), [dyadic(-2, 4, 0)]);
    for a in -1..=1 {
        for b in -1..=1 {
            let point = [dyadic(a, a, 0), dyadic(b, b, 0)];
            let expected = (a + b) * (a + b);
            assert_eq!(
                result
                    .enclose_on(&point, &mut graph_budget(), &mut arithmetic_budget())
                    .unwrap()
                    .bounds(),
                [dyadic(expected, expected, 0)]
            );
        }
    }
}
