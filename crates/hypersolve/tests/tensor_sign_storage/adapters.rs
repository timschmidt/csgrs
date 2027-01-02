//! Interrupt graph construction before a transformation or proposal can escape.
//! Use small integers and initialize shared scalar caches before counting graph storage.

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
    use hyperlimit::{Certainty, PredicateOutcome, Sign};
    use hypersolve::expression_program::QrCoordinateRequest;

    // The shared unit records the first square extraction and can store
    // its reduction on the second. Initialize both scalar caches before
    // counting requests. Every QR graph and evidence row stays in scope.
    for _ in 0..2 {
        assert_eq!(Real::one().sqrt().unwrap(), Real::one());
    }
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
    for (proofs, expected) in [
        (result.norm_evidence(), Sign::Positive),
        (result.coordinates().inverse_evidence(), Sign::Zero),
        (result.reconstruction_evidence(), Sign::Zero),
    ] {
        for proof in proofs {
            assert!(matches!(
                proof,
                PredicateOutcome::Decided {
                    value,
                    certainty: Certainty::Exact | Certainty::Filtered,
                    ..
                } if *value == expected
            ));
        }
    }
    assert_eq!(
        result.squared_norms(),
        [Real::one(), Real::one(), Real::one()]
    );
    let expected = chart();
    assert_eq!(result.request().variables, expected.variables);
    assert_eq!(result.request().basis, expected.to_source);
    assert_eq!(result.request().origin, expected.origin);
    let coordinates = result.coordinates();
    assert_eq!(coordinates.source().definition(), p.definition());
    assert_eq!(coordinates.change().variables, expected.variables);
    assert_eq!(coordinates.change().origin, expected.origin);
    assert_eq!(coordinates.change().to_source, expected.to_source);
    assert_eq!(coordinates.change().from_source, expected.from_source);
    assert_eq!(result.upper(), chart().to_source);
    assert_eq!(
        evaluate(result.coordinates().program()),
        [4, -4, 4].map(Real::from)
    );
}

/// Run the identity sweep before any sibling can populate the shared
/// rational unit's cache. Require the exact test to run in this binary.
#[cfg(all(feature = "qr-coordinates", not(target_arch = "wasm32")))]
#[test]
fn qr_in_fresh_process() {
    let case = "expressions::adapters::qr";
    let child = std::process::Command::new(std::env::current_exe().unwrap())
        .args(["--exact", case, "--format=pretty", "--color=never"])
        .output()
        .unwrap();
    let output = String::from_utf8(child.stdout).unwrap();
    let passed = format!("test {case} ... ok");
    assert!(
        child.status.success() && output.lines().any(|line| line == passed),
        "{output}\n{}",
        String::from_utf8_lossy(&child.stderr)
    );
}

/// Recover the original coefficient and residual coordinates after each interrupted map.
#[cfg(feature = "taylor-affine")]
mod taylor {
    use super::{budget, graph_error, interrupt_each, source};
    use hyperinterval::{DyadicBudget, DyadicInterval};
    use hyperreal::Real;
    #[cfg(feature = "taylor-noise")]
    use hypersolve::expression_program::TaylorNoiseModel;
    use hypersolve::expression_program::{
        ExpressionBudget, TaylorAffineMap, TaylorAffineModel, TaylorAffineRow, TaylorModel,
        TaylorRequest,
    };
    use std::sync::Arc;

    /// Keep the dyadic work limit independent of graph refusals and cancellation.
    fn scalar() -> DyadicBudget {
        DyadicBudget::new(1024, 10_000_000)
    }

    /// Small exact integer endpoints avoid allocating scalar payloads.
    fn interval(a: i32, b: i32) -> DyadicInterval {
        DyadicInterval::new(a.into(), b.into(), 0).unwrap()
    }

    /// Expand (x+y, −x−y, z) about zero with an extra unused binding.
    fn model(order: usize, domain: DyadicInterval) -> Arc<TaylorModel> {
        Arc::new(
            source()
                .taylor_model(
                    TaylorRequest {
                        center: vec![interval(0, 0); 4],
                        domain: vec![domain; 4],
                        order,
                        precision: -16,
                    },
                    &mut budget(),
                    &mut scalar(),
                )
                .unwrap(),
        )
    }

    /// Map the original rows to (2x+2y+z+3, x+y).
    fn map() -> TaylorAffineMap {
        TaylorAffineMap {
            input_count: 3,
            rows: vec![
                TaylorAffineRow {
                    coefficients: vec![1.into(), (-1).into(), 1.into()],
                    offset: 3.into(),
                },
                TaylorAffineRow {
                    coefficients: vec![1.into(), 0.into(), 0.into()],
                    offset: 0.into(),
                },
            ],
        }
    }

    /// Remove twice the second output from the first to isolate z+3.
    fn difference() -> TaylorAffineMap {
        TaylorAffineMap {
            input_count: 2,
            rows: vec![TaylorAffineRow {
                coefficients: vec![1.into(), (-2).into()],
                offset: 0.into(),
            }],
        }
    }

    /// Recover sorted monomials, compose weights and enclose again on a singleton.
    #[test]
    fn affine_tables() {
        let original = model(1, interval(-1, 1));
        let affine = interrupt_each(|| {
            let input = map();
            let original = original.clone();
            move |b: &mut ExpressionBudget| {
                TaylorAffineModel::new(original, input, b, &mut scalar()).map_err(graph_error)
            }
        });
        assert!(Arc::ptr_eq(affine.source(), &original));
        assert_eq!(affine.terms().len(), 4);
        for (term, id) in affine.terms()[1..].iter().zip([1, 5, 9]) {
            assert_eq!(term.powers(), [(hypersolve::SymbolId(id), 1)]);
        }
        let projected = interrupt_each(|| {
            let input = difference();
            let affine = &affine;
            move |b: &mut ExpressionBudget| {
                affine
                    .transform(input, b, &mut scalar())
                    .map_err(graph_error)
            }
        });
        assert!(Arc::ptr_eq(projected.source(), &original));
        assert_eq!(
            projected.map().rows[0].coefficients,
            [-1, -1, 1].map(Real::from)
        );
        assert_eq!(projected.range().bounds(), [interval(2, 4)]);
        let point = [1, 0, 1, -1].map(|n| interval(n, n));
        let range = interrupt_each(|| {
            |b: &mut ExpressionBudget| {
                projected
                    .enclose_on(&point, b, &mut scalar())
                    .map_err(graph_error)
            }
        });
        assert_eq!(range.bounds(), [interval(2, 2)]);
    }

    /// Cross the 32-key lookup threshold, then match the other output's
    /// repeated powers using that index. The exact difference is x³³.
    #[test]
    fn indexed_groups() {
        use hypersolve::{Expr, SymbolId, expression_program::ExpressionProgram};
        let id = SymbolId(7);
        let power = Expr::anonymous_symbol(id).powi(33);
        let program = ExpressionProgram::compile(
            &[Expr::int(3) * power.clone(), power],
            &[id],
            &mut budget(),
        )
        .unwrap();
        let original = Arc::new(
            program
                .taylor_model(
                    TaylorRequest {
                        center: vec![interval(0, 0)],
                        domain: vec![interval(-1, 1)],
                        order: 33,
                        precision: -16,
                    },
                    &mut ExpressionBudget::new(1_000_000, 10_000_000),
                    &mut scalar(),
                )
                .unwrap(),
        );
        let affine = interrupt_each(|| {
            let input = difference();
            let original = original.clone();
            move |b: &mut ExpressionBudget| {
                TaylorAffineModel::new(original, input, b, &mut scalar()).map_err(graph_error)
            }
        });
        assert_eq!(affine.terms().len(), 34);
        assert!(affine.terms()[0].powers().is_empty());
        for (degree, term) in affine.terms().iter().enumerate() {
            if degree > 0 {
                assert_eq!(term.powers(), [(id, degree)]);
            }
            assert_eq!(term.coefficients(), [Real::from(u8::from(degree == 33))]);
        }
        assert_eq!(affine.remainder(), [interval(0, 0)]);
        assert_eq!(affine.range().bounds(), [interval(-1, 1)]);
    }

    /// Cancel the two opposite rows and retain z in the original coordinates.
    #[cfg(feature = "taylor-polynomial")]
    fn projection() -> hypersolve::expression_program::TaylorPolynomialModel {
        use hypersolve::{
            Expr, SymbolId,
            expression_program::{ExpressionProgram, TaylorPolynomialModel},
        };
        let variables = [10, 11, 12].map(SymbolId);
        let [x, y, z] = variables.map(Expr::anonymous_symbol);
        let program = ExpressionProgram::compile(&[x + y + z], &variables, &mut budget()).unwrap();
        TaylorPolynomialModel::new(
            model(1, interval(-1, 1)),
            program,
            &mut budget(),
            &mut scalar(),
        )
        .unwrap()
    }

    /// Check a nonempty singleton and a vacuous subbox after interrupting
    /// every table allocation. The retained full image must stay available.
    #[cfg(feature = "taylor-polynomial")]
    fn verify_queries(
        model: &hypersolve::expression_program::TaylorPolynomialModel,
        expected: &[i32],
    ) {
        for domain in [interval(1, 1), DyadicInterval::empty()] {
            let query = [
                interval(0, 0),
                interval(-1, -1),
                interval(0, 0),
                domain.clone(),
            ];
            let result = interrupt_each(|| {
                |b: &mut ExpressionBudget| {
                    model
                        .enclose_on(&query, b, &mut scalar())
                        .map_err(graph_error)
                }
            });
            assert_eq!(result.is_empty(), domain.is_empty());
            assert_eq!(result.bounds().len(), expected.len());
            // Integer dyadic queries need no fresh Hyperreal decisions.
            #[cfg(feature = "dispatch-trace")]
            {
                use hyperreal::dispatch_trace;
                dispatch_trace::reset();
                let repeated = dispatch_trace::with_recording(|| {
                    model
                        .enclose_on(&query, &mut budget(), &mut scalar())
                        .unwrap()
                });
                let trace = dispatch_trace::take_trace();
                assert_eq!(repeated.bounds(), result.bounds());
                assert_eq!(repeated.is_empty(), result.is_empty());
                assert!(trace.dispatch.is_empty(), "{trace:?}");
                assert_eq!(trace.rational, Default::default());
            }
            for (value, &n) in result.bounds().iter().zip(expected) {
                assert_eq!(
                    value,
                    &if domain.is_empty() {
                        DyadicInterval::empty()
                    } else {
                        interval(n, n)
                    }
                );
            }
            assert_eq!(
                model.range(),
                expected
                    .iter()
                    .map(|&n| interval(-n, n))
                    .collect::<Vec<_>>()
            );
        }
    }

    /// A raw map must keep its exact cancellation on the restricted box.
    #[cfg(feature = "taylor-polynomial")]
    #[test]
    fn polynomial_queries() {
        verify_queries(&projection(), &[1]);
    }

    /// Double the argument, reusing the symbol of the last source binding.
    #[cfg(feature = "taylor-composition")]
    fn double() -> Arc<TaylorModel> {
        use hypersolve::{Expr, SymbolId, expression_program::ExpressionProgram};
        let z = SymbolId(1);
        let p = ExpressionProgram::compile(
            &[Expr::int(2) * Expr::anonymous_symbol(z)],
            &[z],
            &mut budget(),
        )
        .unwrap();
        Arc::new(
            p.taylor_model(
                TaylorRequest {
                    center: vec![interval(0, 0)],
                    domain: vec![interval(-1, 1)],
                    order: 1,
                    precision: -16,
                },
                &mut budget(),
                &mut scalar(),
            )
            .unwrap(),
        )
    }

    /// Reuse the certified image as the input to a second model.
    #[cfg(feature = "taylor-composition")]
    #[test]
    fn composed_queries() {
        let stage = projection()
            .compose(double(), &mut budget(), &mut scalar())
            .unwrap();
        verify_queries(&stage, &[2]);
    }

    /// Project the operand parameter by symbol and append its certified
    /// row to the preceding image, including a generated operand's history.
    #[cfg(feature = "taylor-combination")]
    #[test]
    fn joined_queries() {
        let left = projection();
        let joined = left.join(double(), &mut budget(), &mut scalar()).unwrap();
        verify_queries(&joined, &[1, 2]);
        let nested = left.join(joined, &mut budget(), &mut scalar()).unwrap();
        verify_queries(&nested, &[1, 1, 2]);
    }

    /// Interrupt growth of the suspended query stack and check that releasing
    /// a branching history never needs a scratch allocation.
    #[cfg(feature = "taylor-combination")]
    #[test]
    fn nested_query_storage() {
        use super::super::REFUSAL;
        let left = projection();
        let mut nested = left.clone();
        for _ in 0..6 {
            nested = left.join(nested, &mut budget(), &mut scalar()).unwrap();
        }
        verify_queries(&nested, &[1; 7]);
        let pair = nested
            .join(nested.clone(), &mut budget(), &mut scalar())
            .unwrap();
        drop(nested);
        drop(left);
        REFUSAL.set(Some((0, usize::MAX)));
        drop(pair);
        assert_eq!(REFUSAL.take(), Some((0, usize::MAX)));
    }

    /// Interrupt source expansion, multiplication, retained evidence and history
    /// publication. Squaring the last row must discard exactly z² at order one.
    #[cfg(feature = "taylor-polynomial")]
    #[test]
    fn polynomial_storage() {
        use hypersolve::{
            Expr, SymbolId,
            expression_program::{ExpressionProgram, TaylorPolynomialModel},
        };
        let variables = [10, 11, 12].map(SymbolId);
        let [x, y, z] = variables.map(Expr::anonymous_symbol);
        let map = ExpressionProgram::compile(
            &[x + y + z.clone(), z.clone() * z],
            &variables,
            &mut budget(),
        )
        .unwrap();
        let original = model(1, interval(-1, 1));
        let result = interrupt_each(|| {
            |b: &mut ExpressionBudget| {
                TaylorPolynomialModel::new(original.clone(), map.clone(), b, &mut scalar())
                    .map_err(graph_error)
            }
        });
        assert!(Arc::ptr_eq(result.source(), &original));
        assert_eq!(
            result.terms(0).unwrap().get(&[(SymbolId(1), 1)]),
            Some(&Real::one())
        );
        let node = map.definition().outputs[1];
        let product = result.product(0, node).unwrap();
        assert_eq!(
            product.discarded_terms().get(&[(SymbolId(1), 2)]),
            Some(&Real::one())
        );
        assert_eq!(product.truncation(), &interval(0, 1));

        let variables = [10, 11].map(SymbolId);
        let [x, y] = variables.map(Expr::anonymous_symbol);
        let next = ExpressionProgram::compile(&[x - y], &variables, &mut budget()).unwrap();
        let transformed = interrupt_each(|| {
            |b: &mut ExpressionBudget| {
                result
                    .transform(next.clone(), b, &mut scalar())
                    .map_err(graph_error)
            }
        });
        assert_eq!(transformed.stage_count(), 2);
        assert!(std::ptr::eq(product, transformed.product(0, node).unwrap()));
        let query = [
            interval(1, 1),
            interval(0, 0),
            interval(0, 0),
            interval(1, 1),
        ];
        assert!(
            transformed
                .enclose_on(&query, &mut budget(), &mut scalar())
                .unwrap()
                .bounds()[0]
                .subset_of(&interval(0, 0), &mut scalar())
                .unwrap()
        );
    }

    /// Seven degrees in two variables give 36 keys. Degree order differs
    /// from lexicographic order, forcing promotion and sorted publication.
    #[cfg(feature = "taylor-polynomial")]
    #[test]
    fn indexed_polynomial_storage() {
        use hypersolve::{
            Expr, SymbolId,
            expression_program::{ExpressionProgram, TaylorPolynomialModel},
        };
        let ids = [SymbolId(9), SymbolId(3)];
        let [x, y] = ids.map(Expr::anonymous_symbol);
        let p = ExpressionProgram::compile(&[x + y], &ids, &mut budget()).unwrap();
        let original = Arc::new(
            p.taylor_model(
                TaylorRequest {
                    center: vec![interval(0, 0); 2],
                    domain: vec![interval(-1, 1); 2],
                    order: 7,
                    precision: -16,
                },
                &mut ExpressionBudget::new(100_000, 10_000_000),
                &mut scalar(),
            )
            .unwrap(),
        );
        let identity =
            ExpressionProgram::compile(&[Expr::anonymous_symbol(ids[0])], &ids[..1], &mut budget())
                .unwrap();
        let result = interrupt_each(|| {
            |b: &mut ExpressionBudget| {
                TaylorPolynomialModel::new(original.clone(), identity.clone(), b, &mut scalar())
                    .map_err(graph_error)
            }
        });
        let terms = result.terms(0).unwrap();
        assert_eq!(terms.len(), 36);
        assert!(terms.iter().map(|(p, _)| p).is_sorted());
        for id in ids {
            assert_eq!(terms.get(&[(id, 1)]), Some(&Real::one()));
        }
        assert_eq!(result.range(), [interval(-2, 2)]);
    }

    /// A supplied model still identifies its original source after interrupted substitution.
    #[cfg(feature = "taylor-composition")]
    #[test]
    fn composition_storage() {
        let inner = projection();
        let outer = double();
        let result = interrupt_each(|| {
            |b: &mut ExpressionBudget| {
                inner
                    .compose(outer.clone(), b, &mut scalar())
                    .map_err(graph_error)
            }
        });
        assert_eq!(
            result.model_map(1).unwrap().request().domain,
            outer.request().domain
        );
        verify_queries(&result, &[2]);
    }

    /// Build a new outer certificate over the whole image and consume its polynomial.
    #[cfg(feature = "taylor-composition")]
    #[test]
    fn apply_storage() {
        let inner = projection();
        let outer = double();
        let result = interrupt_each(|| {
            |b: &mut ExpressionBudget| {
                inner
                    .apply(outer.source(), 1, b, &mut scalar())
                    .map_err(graph_error)
            }
        });
        assert_eq!(result.model_map(1).unwrap().request().domain, inner.range());
        verify_queries(&result, &[2]);
    }

    /// Refuse each allocation while re-expanding original and generated operands.
    #[cfg(feature = "taylor-combination")]
    #[test]
    fn join_storage() {
        let left = projection();
        let right = double();
        let joined = interrupt_each(|| {
            |b: &mut ExpressionBudget| {
                left.join(right.clone(), b, &mut scalar())
                    .map_err(graph_error)
            }
        });
        let result = interrupt_each(|| {
            |b: &mut ExpressionBudget| {
                left.join(joined.clone(), b, &mut scalar())
                    .map_err(graph_error)
            }
        });
        assert!(result.joined(1).is_some());
        verify_queries(&result, &[1, 1, 2]);
    }

    /// A later wider term evicts the first candidate even at full capacity.
    /// The two equal widths retain canonical order when both fit.
    #[cfg(feature = "taylor-noise")]
    #[test]
    fn noise_tables() {
        let affine = Arc::new(
            TaylorAffineModel::new(
                model(1, interval(-1, 1)),
                map(),
                &mut budget(),
                &mut scalar(),
            )
            .unwrap(),
        );
        for (capacity, expected) in [
            (0, &[][..]),
            (1, &[2][..]),
            (2, &[2, 3][..]),
            (usize::MAX, &[2, 3, 1][..]),
        ] {
            let noise = interrupt_each(|| {
                |b: &mut ExpressionBudget| {
                    TaylorNoiseModel::new(affine.clone(), capacity, b, &mut scalar())
                        .map_err(graph_error)
                }
            });
            assert!(Arc::ptr_eq(noise.source(), &affine));
            assert!(
                noise
                    .columns()
                    .iter()
                    .map(|c| c.term_index())
                    .eq(expected.iter().copied())
            );
            assert!(
                noise
                    .discarded_terms()
                    .iter()
                    .copied()
                    .eq((1..=3).filter(|i| !expected.contains(i)))
            );
            let query = difference();
            let range = interrupt_each(|| {
                |b: &mut ExpressionBudget| {
                    noise.enclose(&query, b, &mut scalar()).map_err(graph_error)
                }
            });
            let radius = 1 + 4 * (2 - capacity.min(2) as i32);
            assert_eq!(range.bounds(), [interval(3 - radius, 3 + radius)]);
        }
    }

    /// Both mapped rows use the first original residual. It must cancel
    /// before projection even when no monomial has been retained.
    #[cfg(feature = "taylor-noise")]
    #[test]
    fn residual_columns() {
        let mut duplicate = map();
        duplicate.rows[0].coefficients = vec![2.into(), 0.into(), 0.into()];
        let affine = Arc::new(
            TaylorAffineModel::new(
                model(0, interval(-1, 1)),
                duplicate,
                &mut budget(),
                &mut scalar(),
            )
            .unwrap(),
        );
        assert_ne!(affine.remainder()[0], interval(0, 0));
        let noise = TaylorNoiseModel::new(affine, 0, &mut budget(), &mut scalar()).unwrap();
        let query = difference();
        let range = interrupt_each(|| {
            |b: &mut ExpressionBudget| noise.enclose(&query, b, &mut scalar()).map_err(graph_error)
        });
        assert_eq!(range.bounds(), [interval(3, 3)]);
    }

    /// Empty products still require a correctly sized output table.
    #[test]
    fn empty_rows() {
        let original = model(1, DyadicInterval::empty());
        let affine = interrupt_each(|| {
            let input = map();
            let original = original.clone();
            move |b: &mut ExpressionBudget| {
                TaylorAffineModel::new(original, input, b, &mut scalar()).map_err(graph_error)
            }
        });
        assert!(affine.range().is_empty());
        assert_eq!(affine.range().bounds(), vec![DyadicInterval::empty(); 2]);
        #[cfg(feature = "taylor-noise")]
        {
            let noise =
                TaylorNoiseModel::new(Arc::new(affine), 1, &mut budget(), &mut scalar()).unwrap();
            let query = difference();
            let range = interrupt_each(|| {
                |b: &mut ExpressionBudget| {
                    noise.enclose(&query, b, &mut scalar()).map_err(graph_error)
                }
            });
            assert!(range.is_empty());
            assert_eq!(range.bounds(), [DyadicInterval::empty()]);
        }
    }
}
