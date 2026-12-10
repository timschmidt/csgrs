//! Dyadic images of owned expression graphs, including their original domains, binding order and resource limits.
#![cfg(feature = "interval-program")]

use hyperinterval::{DyadicBudget, DyadicInterval, IntervalError};
use hyperreal::Real;
use hypersolve::{
    Expr, SymbolId,
    expression_program::{ExpressionBudget, ExpressionError, ExpressionProgram},
    work_budget::CancellationToken,
};

/// Allocate an independent graph entry and traversal budget for one fixture call.
fn graph() -> ExpressionBudget {
    ExpressionBudget::new(100_000, 1_000_000)
}
/// Supply a fresh mantissa-size and work budget to the dyadic interpreter.
fn arithmetic() -> DyadicBudget {
    DyadicBudget::new(16_384, 1_000_000_000_000)
}
/// Construct the closed interval with integer mantissas and a common binary exponent.
fn d(a: i64, b: i64, exponent: i32) -> DyadicInterval {
    DyadicInterval::new(a.into(), b.into(), exponent).unwrap()
}
/// Use the anonymous symbol with binding identity zero.
fn x() -> Expr {
    Expr::anonymous_symbol(SymbolId(0))
}
/// Use a second binding identity to distinguish variable order from expression order.
fn y() -> Expr {
    Expr::anonymous_symbol(SymbolId(1))
}
/// Compile the ordered outputs with the supplied binding order under a fresh graph budget.
fn compile(source: &[Expr], variables: &[SymbolId]) -> ExpressionProgram {
    ExpressionProgram::compile(source, variables, &mut graph()).unwrap()
}

/// Powers below the stored exponent floor still enclose the exact image on the requested grid.
#[test]
fn integer_power_rounds_below_the_stored_exponent_floor() {
    let program = compile(&[x().powi(2), x().powi(3)], &[SymbolId(0)]);
    for precision in [i32::MIN, -4, 0] {
        for (lo, hi, odd_lo, odd_hi) in [(1, 3, 0, 1), (-3, -1, -1, 0), (-3, 1, -1, 1)] {
            let input = d(lo, hi, i32::MIN);
            let expected = [d(0, 1, precision), d(odd_lo, odd_hi, precision)];
            let powers = program.eval_dyadic(&[input], precision, &mut graph(), &mut arithmetic());
            assert_eq!(powers.unwrap(), expected);
        }
    }
}

/// At a scale two bits below the floor the upper square may still normalize exactly.
#[test]
fn even_power_at_the_exponent_floor_keeps_its_small_budget_path() {
    let program = compile(&[x().powi(2)], &[SymbolId(0)]);
    let scale = i32::MIN / 2 - 1;
    for (lo, hi) in [(-1, 2), (-2, 1)] {
        let result = program
            .eval_dyadic(
                &[d(lo, hi, scale)],
                i32::MIN,
                &mut graph(),
                &mut DyadicBudget::new(8, 512),
            )
            .unwrap();
        assert_eq!(result, [d(0, 1, i32::MIN)]);
    }
    // 9/4 and 25/4 in units of the requested grid round outward to 2 and 7.
    let input = d(3, 5, scale);
    let result = program
        .eval_dyadic(&[input], i32::MIN, &mut graph(), &mut arithmetic())
        .unwrap();
    assert_eq!(result, [d(2, 7, i32::MIN)]);
}

/// Check exact values of every expression constructor, extreme integer powers, and coarse-grid base-ten logs.
#[test]
fn every_operation_contains_an_independent_exact_value() {
    let cases = [
        (Expr::int(7), 7),
        (x(), 4),
        (x() + Expr::int(3), 7),
        (x() - Expr::int(3), 1),
        (x() * Expr::int(3), 12),
        (x() / Expr::int(2), 2),
        (-x(), -4),
        (x().powi(3), 64),
        (x().sqrt(), 2),
        (Expr::int(0).sin(), 0),
        (Expr::int(0).cos(), 1),
        (Expr::int(1).ln(), 0),
        (Expr::int(100).log10(), 2),
        (Expr::int(0).asin(), 0),
        (Expr::int(1).acos(), 0),
        (Expr::int(1).acosh(), 0),
        (Expr::int(0).atanh(), 0),
        (Expr::int(-1).powi(i64::MIN), 1),
        (Expr::int(-1).powi(i64::MAX), -1),
    ];
    let source: Vec<_> = cases.iter().map(|(expr, _)| expr.clone()).collect();
    let program = compile(&source, &[SymbolId(0)]);
    for precision in [-64, -8, 0] {
        let values = program
            .eval_dyadic(&[d(4, 4, 0)], precision, &mut graph(), &mut arithmetic())
            .unwrap();
        assert_eq!(values.len(), cases.len());
        for (value, (_, expected)) in values.iter().zip(&cases) {
            assert!(
                value
                    .contains_point(&(*expected).into(), 0, &mut arithmetic())
                    .unwrap(),
                "{value:?} excludes {expected}"
            );
        }
    }
    // Coarse grids must not turn the log(10) denominator into a false pole.
    let logarithm = compile(&[x().log10()], &[SymbolId(0)]);
    for precision in [1, 4, 12] {
        assert!(
            logarithm
                .eval_dyadic(
                    &[d(100, 100, 0)],
                    precision,
                    &mut graph(),
                    &mut arithmetic()
                )
                .unwrap()[0]
                .contains_point(&2.into(), 0, &mut arithmetic())
                .unwrap()
        );
    }
}

/// Use independent signed endpoint extrema for 588 affine boxes and consume each range in a second graph.
#[test]
fn affine_boxes_match_independent_extrema_and_feed_further_operations() {
    let next = compile(&[-x() + Expr::int(5)], &[SymbolId(0)]);
    for a in -3_i64..=3 {
        for b in -3_i64..=3 {
            for c in [-2_i64, 0, 3] {
                let program = compile(
                    &[Expr::int(a) * x() + Expr::int(b) * y() + Expr::int(c)],
                    &[SymbolId(1), SymbolId(0)],
                );
                for (lo, hi) in [(-3_i64, 2_i64), (-1, 1), (0, 0), (1, 3)] {
                    let values = program
                        .eval_dyadic(
                            &[d(-2, 1, 0), d(lo, hi, 0)],
                            -32,
                            &mut graph(),
                            &mut arithmetic(),
                        )
                        .unwrap();
                    let lower = (a * lo).min(a * hi) + (-2 * b).min(b) + c;
                    let upper = (a * lo).max(a * hi) + (-2 * b).max(b) + c;
                    assert_eq!(values, [d(lower, upper, 0)]);
                    let continued = next
                        .eval_dyadic(&values, -32, &mut graph(), &mut arithmetic())
                        .unwrap();
                    assert_eq!(continued, [d(5 - upper, 5 - lower, 0)]);
                }
            }
        }
    }
}

/// Check the original reciprocal and zero-power domains even when their values would cancel.
#[test]
fn source_guards_survive_zero_factors_and_zero_powers() {
    // The native set convention is intentionally different from Expr's grammar.
    assert_eq!(
        d(0, 0, 0).checked_pow(0, &mut arithmetic()).unwrap(),
        d(1, 1, 0)
    );
    let power = compile(&[x().powi(0)], &[SymbolId(0)]);
    assert!(matches!(
        power.eval_dyadic(&[d(0, 0, 0)], -32, &mut graph(), &mut arithmetic()),
        Err(ExpressionError::Enclosure {
            source: IntervalError::EmptyDomain,
            ..
        })
    ));
    assert!(matches!(
        power.eval_dyadic(&[d(0, 1, 0)], -32, &mut graph(), &mut arithmetic()),
        Err(ExpressionError::DomainNotCertified { .. })
    ));
    assert_eq!(
        power
            .eval_dyadic(&[d(1, 2, 0)], -32, &mut graph(), &mut arithmetic())
            .unwrap(),
        [d(1, 1, 0)]
    );
    let singular = Expr::Div(Box::new(Expr::int(1)), Box::new(x()));
    for source in [
        singular.clone(),
        Expr::Mul(Box::new(Expr::int(0)), Box::new(singular.clone())),
        singular.powi(0),
    ] {
        let program = compile(&[source], &[SymbolId(0)]);
        assert!(matches!(
            program.eval_dyadic(&[d(-1, 1, 0)], -32, &mut graph(), &mut arithmetic()),
            Err(ExpressionError::Enclosure {
                source: IntervalError::ContainsZero,
                ..
            })
        ));
    }
}

/// Separate a proved empty domain from an uncertified one, including a lost dependency in interval multiplication.
#[test]
fn partial_domains_and_dependency_overestimation_never_certify_full_coverage() {
    for (source, input) in [
        (x().sqrt(), d(-1, 1, 0)),
        (x().ln(), d(-1, 1, 0)),
        (x().asin(), d(-2, 1, 0)),
        (x().acos(), d(-1, 2, 0)),
        (x().acosh(), d(0, 2, 0)),
        (x().atanh(), d(-1, 0, 0)),
        (x().powi(-1), d(-1, 1, 0)),
    ] {
        let program = compile(&[source], &[SymbolId(0)]);
        assert!(matches!(
            program.eval_dyadic(&[input], -32, &mut graph(), &mut arithmetic()),
            Err(ExpressionError::DomainNotCertified { .. })
        ));
    }
    let invalid = compile(&[x().ln()], &[SymbolId(0)]);
    assert!(matches!(
        invalid.eval_dyadic(&[d(-2, -1, 0)], -32, &mut graph(), &mut arithmetic()),
        Err(ExpressionError::Enclosure {
            source: IntervalError::EmptyDomain,
            ..
        })
    ));
    // x*x+1 is positive, but independent interval multiplication loses that
    // relation. Failure is a missing domain certificate, not a false theorem
    // that the original expression is invalid on every input.
    let product = compile(
        &[(Expr::Mul(Box::new(x()), Box::new(x())) + Expr::int(1)).ln()],
        &[SymbolId(0)],
    );
    assert!(matches!(
        product.eval_dyadic(&[d(-1, 1, 0)], -32, &mut graph(), &mut arithmetic()),
        Err(ExpressionError::DomainNotCertified { .. })
    ));
    let square = compile(&[(x().powi(2) + Expr::int(1)).ln()], &[SymbolId(0)]);
    assert!(
        square
            .eval_dyadic(&[d(-1, 1, 0)], -32, &mut graph(), &mut arithmetic())
            .is_ok()
    );
}

/// An empty axis gives one empty image per output. A product of zero axes still admits a constant.
#[test]
fn empty_products_and_binding_validation_have_distinct_semantics() {
    let program = compile(&[x(), Expr::int(2)], &[SymbolId(0)]);
    let result = program
        .eval_dyadic(
            &[DyadicInterval::empty()],
            -32,
            &mut graph(),
            &mut DyadicBudget::new(0, 0),
        )
        .unwrap();
    assert!(result.iter().all(DyadicInterval::is_empty));
    assert_eq!(result.len(), 2);
    assert!(matches!(
        program.eval_dyadic(&[], -32, &mut graph(), &mut arithmetic()),
        Err(ExpressionError::BindingCount {
            expected: 1,
            actual: 0
        })
    ));
    let constant = compile(&[Expr::int(2)], &[]);
    assert_eq!(
        constant
            .eval_dyadic(&[], -32, &mut graph(), &mut arithmetic())
            .unwrap(),
        [d(2, 2, 0)]
    );
}

/// Distinguish graph, arithmetic-work, size and cancellation failures and recover the same image on retry and replay.
#[test]
fn both_budgets_cancellation_and_retry_are_preserved() {
    let program = compile(&[x().sqrt() + Expr::int(1)], &[SymbolId(0)]);
    let inputs = [d(1, 4, 0)];
    let expected = program
        .eval_dyadic(&inputs, -32, &mut graph(), &mut arithmetic())
        .unwrap();
    assert_eq!(expected, [d(2, 3, 0)]);
    assert!(matches!(
        program.eval_dyadic(
            &inputs,
            -32,
            &mut ExpressionBudget::new(100_000, 0),
            &mut arithmetic()
        ),
        Err(ExpressionError::WorkExhausted)
    ));
    assert!(matches!(
        program.eval_dyadic(
            &inputs,
            -32,
            &mut graph(),
            &mut DyadicBudget::new(16_384, 0)
        ),
        Err(ExpressionError::Enclosure {
            source: IntervalError::WorkExhausted,
            ..
        })
    ));
    assert!(matches!(
        program.eval_dyadic(
            &inputs,
            -32,
            &mut graph(),
            &mut DyadicBudget::new(0, u64::MAX)
        ),
        Err(ExpressionError::Enclosure {
            source: IntervalError::SizeExhausted,
            ..
        })
    ));
    let token = CancellationToken::new();
    let mut cancelled = graph();
    cancelled.cancellation = Some(token.clone());
    token.cancel();
    assert!(matches!(
        program.eval_dyadic(&inputs, -32, &mut cancelled, &mut arithmetic()),
        Err(ExpressionError::Cancelled)
    ));
    assert_eq!(
        program
            .eval_dyadic(&inputs, -32, &mut graph(), &mut arithmetic())
            .unwrap(),
        expected
    );
    let replay =
        ExpressionProgram::from_definition(program.definition().clone(), &mut graph()).unwrap();
    assert_eq!(
        replay
            .eval_dyadic(&inputs, -32, &mut graph(), &mut arithmetic())
            .unwrap(),
        expected
    );
}

/// Bound the cubic with an irrational constant and compare its formal derivative with exact integer extrema.
#[test]
fn symbolic_constants_and_existing_derivatives_keep_the_exact_source() {
    let source = x().powi(3) + Expr::real(Real::from(2).sqrt().unwrap());
    let program = compile(
        &[source.clone(), source.derivative(SymbolId(0))],
        &[SymbolId(0)],
    );
    let image = program
        .eval_dyadic(&[d(1, 2, 0)], -32, &mut graph(), &mut arithmetic())
        .unwrap();
    assert_eq!(image[1], d(3, 12, 0));
    // 1 < sqrt(2) < 2 gives independent coarse checks for the image bounds.
    let lower = d(2, 2, 0);
    let upper = d(10, 10, 0);
    assert!(
        lower
            .strictly_left_of(&image[0], &mut arithmetic())
            .unwrap()
    );
    assert!(
        image[0]
            .strictly_left_of(&upper, &mut arithmetic())
            .unwrap()
    );
    // The endpoints must enclose 1 + sqrt(2) and 8 + sqrt(2).
    // Compare squared positive differences so the oracle needs no root evaluation.
    let (lo, hi, exponent) = image[0].bounds().unwrap();
    let mut budget = arithmetic();
    let lo = DyadicInterval::point(lo.clone(), exponent)
        .unwrap()
        .sub(&d(1, 1, 0), &mut budget)
        .unwrap();
    let hi = DyadicInterval::point(hi.clone(), exponent)
        .unwrap()
        .sub(&d(8, 8, 0), &mut budget)
        .unwrap();
    let two = d(2, 2, 0);
    assert!(d(0, 0, 0).strictly_left_of(&hi, &mut budget).unwrap());
    assert!(
        lo.square(&mut budget)
            .unwrap()
            .compare_singleton(&two, &mut budget)
            .unwrap()
            .is_le()
    );
    assert!(
        hi.square(&mut budget)
            .unwrap()
            .compare_singleton(&two, &mut budget)
            .unwrap()
            .is_ge()
    );
    assert_eq!(program.definition().variables, [SymbolId(0)]);
}

/// Check shared uses, output order, exact work thresholds and the first demanded failure after replay.
#[test]
fn shared_dag_outputs_and_failure_order_follow_the_source() {
    use hypersolve::expression_program::{
        BinaryOperation, ExpressionDefinition, ExpressionNode, UnaryOperation,
    };
    let mut source = ExpressionDefinition {
        variables: vec![SymbolId(0)],
        nodes: vec![
            ExpressionNode::Variable(hypersolve::SymbolRef::new(SymbolId(0), None)),
            ExpressionNode::Constant(Real::one()),
            ExpressionNode::Binary {
                operation: BinaryOperation::Add,
                left: 0,
                right: 1,
            },
            ExpressionNode::Binary {
                operation: BinaryOperation::Mul,
                left: 2,
                right: 2,
            },
            ExpressionNode::Binary {
                operation: BinaryOperation::Div,
                left: 2,
                right: 0,
            },
        ],
        outputs: vec![3, 2, 3, 4],
    };
    let program = ExpressionProgram::from_definition(source.clone(), &mut graph()).unwrap();
    let inputs = [d(1, 2, 0)];
    let expected = [d(4, 9, 0), d(2, 3, 0), d(4, 9, 0), d(1, 3, 0)];
    let mut gb = graph();
    let mut db = arithmetic();
    assert_eq!(
        program.eval_dyadic(&inputs, -32, &mut gb, &mut db).unwrap(),
        expected
    );
    let graph_work = 1_000_000 - gb.remaining_work();
    let scalar_work = 1_000_000_000_000 - db.remaining_work();
    assert_eq!(
        program
            .eval_dyadic(
                &inputs,
                -32,
                &mut ExpressionBudget::new(100_000, graph_work),
                &mut DyadicBudget::new(16_384, scalar_work)
            )
            .unwrap(),
        expected
    );
    assert!(matches!(
        program.eval_dyadic(
            &inputs,
            -32,
            &mut ExpressionBudget::new(100_000, graph_work - 1),
            &mut arithmetic()
        ),
        Err(ExpressionError::WorkExhausted)
    ));
    assert!(matches!(
        program.eval_dyadic(
            &inputs,
            -32,
            &mut graph(),
            &mut DyadicBudget::new(16_384, scalar_work - 1)
        ),
        Err(ExpressionError::Enclosure {
            source: IntervalError::WorkExhausted,
            ..
        })
    ));
    assert_eq!(
        program
            .eval_dyadic(&inputs, -32, &mut graph(), &mut arithmetic())
            .unwrap(),
        expected
    );

    source.variables.clear();
    source.nodes = vec![
        ExpressionNode::Constant(Real::from(-1)),
        ExpressionNode::Unary {
            operation: UnaryOperation::Sqrt,
            input: 0,
        },
        ExpressionNode::Constant(Real::zero()),
        ExpressionNode::Unary {
            operation: UnaryOperation::Ln,
            input: 2,
        },
        ExpressionNode::Binary {
            operation: BinaryOperation::Add,
            left: 3,
            right: 1,
        },
    ];
    for outputs in [vec![3, 1], vec![4]] {
        source.outputs = outputs;
        let program = ExpressionProgram::from_definition(source.clone(), &mut graph()).unwrap();
        assert!(matches!(
            program.eval_dyadic(&[], -32, &mut graph(), &mut arithmetic()),
            Err(ExpressionError::Enclosure {
                node: 3,
                source: IntervalError::EmptyDomain
            })
        ));
    }
    source.outputs = vec![2];
    let program = ExpressionProgram::from_definition(source, &mut graph()).unwrap();
    assert_eq!(
        program
            .eval_dyadic(&[], -32, &mut graph(), &mut arithmetic())
            .unwrap(),
        [d(0, 0, 0)]
    );
}

/// Pass products near both exponent limits to a second graph and compare with exact interval negation.
#[test]
fn normalized_product_extremes_feed_subsequent_expression_programs() {
    let product = compile(&[x() * y()], &[SymbolId(0), SymbolId(1)]);
    let next = compile(&[-x()], &[SymbolId(0)]);
    for (left, right, expected) in [
        (d(1, 2, i32::MAX), d(1, 1, 1), d(2, 4, i32::MAX)),
        (
            d(-1, 2, -1_073_741_824),
            d(-1, 2, -1_073_741_825),
            d(-1, 2, i32::MIN),
        ),
    ] {
        let output = product
            .eval_dyadic(&[left, right], -32, &mut graph(), &mut arithmetic())
            .unwrap();
        assert_eq!(output, vec![expected.clone()]);
        let negated = next
            .eval_dyadic(&output, -32, &mut graph(), &mut arithmetic())
            .unwrap();
        assert_eq!(negated, vec![expected.neg(&mut arithmetic()).unwrap()]);
    }
}
