//! Exact scalar and dyadic checks for first derivatives, retained domains and Jacobian replay.

#![cfg(feature = "expression-program")]
use hyperreal::Real;
use hypersolve::{
    Expr, SymbolId, SymbolRef,
    expression_program::{
        BinaryOperation, ExpressionBudget, ExpressionDefinition, ExpressionError, ExpressionNode,
        ExpressionProgram, UnaryOperation,
    },
    work_budget::CancellationToken,
};
/// Give each independent graph operation one million definition entries and 100 million work units.
fn budget() -> ExpressionBudget {
    ExpressionBudget::new(1_000_000, 100_000_000)
}
/// Construct the first fixture variable independently of its binding or derivative column.
fn x() -> Expr {
    Expr::anonymous_symbol(SymbolId(0))
}
/// Compile the requested roots in the supplied binding order with fresh graph limits.
fn compile(source: &[Expr], variables: &[SymbolId]) -> ExpressionProgram {
    ExpressionProgram::compile(source, variables, &mut budget()).unwrap()
}

/// Check two polynomial outputs and four column-major partials on an integer grid, then differentiate again.
#[test]
fn polynomial_partials_have_independent_integer_expectations_and_compose() {
    let y = || Expr::anonymous_symbol(SymbolId(1));
    let source = compile(
        &[x().powi(3) + Expr::int(2) * x() * y(), y().powi(2) - x()],
        &[SymbolId(1), SymbolId(0)],
    );
    let jacobian = source
        .jacobian(&[SymbolId(0), SymbolId(1)], &mut budget())
        .unwrap();
    assert_eq!(jacobian.source().definition(), source.definition());
    assert_eq!(jacobian.variables(), [SymbolId(0), SymbolId(1)]);
    assert_eq!(jacobian.partial_output(2, 0), None);
    assert_eq!(jacobian.partial_output(0, 2), None);
    for a in -4_i64..=4 {
        for b in -4_i64..=4 {
            let values = jacobian
                .program()
                .eval_real(&[b.into(), a.into()], &mut budget())
                .unwrap();
            let expected = [
                a * a * a + 2 * a * b,
                b * b - a,
                3 * a * a + 2 * b,
                -1,
                2 * a,
                2 * b,
            ];
            assert_eq!(values, expected.map(Real::from));
        }
    }
    let second = jacobian
        .program()
        .jacobian(&[SymbolId(0)], &mut budget())
        .unwrap();
    let values = second
        .program()
        .eval_real(&[3.into(), 2.into()], &mut budget())
        .unwrap();
    assert_eq!(
        values[second
            .partial_output(jacobian.partial_output(0, 0).unwrap(), 0)
            .unwrap()],
        Real::from(12)
    );
    assert_eq!(
        values[second
            .partial_output(jacobian.partial_output(0, 1).unwrap(), 0)
            .unwrap()],
        Real::from(2)
    );
}

/// Evaluate elementary derivative rules at zero, including exponents at both ends of the signed range.
#[test]
fn all_operator_rules_and_extreme_powers_have_exact_partial_values() {
    let cases = vec![
        (Expr::int(7), Real::zero()),
        (x(), Real::one()),
        (x() + Expr::int(2), Real::one()),
        (x() - Expr::int(2), Real::one()),
        (x() * Expr::int(3), Real::from(3)),
        (x() / Expr::int(2), (Real::one() / Real::from(2)).unwrap()),
        (-x(), Real::from(-1)),
        ((x() + Expr::int(1)).powi(3), Real::from(3)),
        (
            (x() + Expr::int(4)).sqrt(),
            (Real::one() / Real::from(4)).unwrap(),
        ),
        (x().sin(), Real::one()),
        (x().cos(), Real::zero()),
        ((x() + Expr::int(1)).ln(), Real::one()),
        (
            (x() + Expr::int(1)).log10(),
            (Real::one() / Real::from(10).ln().unwrap()).unwrap(),
        ),
        (x().asin(), Real::one()),
        (x().acos(), Real::from(-1)),
        (
            (x() + Expr::real((Real::from(5) / Real::from(4)).unwrap())).acosh(),
            (Real::from(4) / Real::from(3)).unwrap(),
        ),
        (x().atanh(), Real::one()),
        ((x() + Expr::int(1)).powi(i64::MIN), Real::from(i64::MIN)),
        ((x() + Expr::int(1)).powi(i64::MAX), Real::from(i64::MAX)),
    ];
    for (source, expected) in cases {
        let program = compile(&[source], &[SymbolId(0)]);
        let jacobian = program.jacobian(&[SymbolId(0)], &mut budget()).unwrap();
        let values = jacobian
            .program()
            .eval_real(&[Real::zero()], &mut budget())
            .unwrap();
        assert_eq!(values[1], expected, "{:?}", program.definition());
    }
}

/// Zero partials retain evaluation of the source, including its scalar domain errors. Constant boundary values survive when defined.
#[test]
fn original_domain_guards_survive_identically_zero_partials() {
    for (source, excluded, cause) in [
        (x().powi(0), 0, hyperreal::Problem::NotANumber),
        (Expr::int(0) * x().ln(), -1, hyperreal::Problem::NotANumber),
        (x().sqrt(), -1, hyperreal::Problem::SqrtNegative),
    ] {
        let program = compile(&[source], &[SymbolId(0), SymbolId(1)]);
        let jacobian = program.jacobian(&[SymbolId(1)], &mut budget()).unwrap();
        assert_eq!(
            jacobian
                .program()
                .eval_real(&[1.into(), 0.into()], &mut budget())
                .unwrap()[1],
            Real::zero()
        );
        let args = [excluded.into(), 0.into()];
        let Err(ExpressionError::Scalar {
            node: original,
            source,
        }) = program.eval_real(&args, &mut budget())
        else {
            panic!("the original expression must fail at its domain guard")
        };
        assert_eq!(source, cause);
        assert!(matches!(jacobian.program().eval_real(&args, &mut budget()),
            Err(ExpressionError::Scalar { node, source }) if node == original && source == cause
        ));
    }
    let program = compile(&[x().powi(0)], &[SymbolId(0)]);
    let jacobian = program.jacobian(&[SymbolId(0)], &mut budget()).unwrap();
    assert!(matches!(
        jacobian.program().eval_real(&[Real::zero()], &mut budget()),
        Err(ExpressionError::Scalar { node, source: hyperreal::Problem::NotANumber }) if node == program.definition().outputs[0]
    ));
    for source in [
        Expr::int(0).sqrt(),
        Expr::int(1).acos(),
        Expr::int(1).acosh(),
    ] {
        let jacobian = compile(&[source], &[SymbolId(0)])
            .jacobian(&[SymbolId(0)], &mut budget())
            .unwrap();
        assert_eq!(
            jacobian
                .program()
                .eval_real(&[Real::zero()], &mut budget())
                .unwrap(),
            [Real::zero(), Real::zero()]
        );
    }
    let jacobian = compile(&[Expr::int(-1).sqrt()], &[SymbolId(0)])
        .jacobian(&[SymbolId(0)], &mut budget())
        .unwrap();
    assert!(matches!(
        jacobian.program().eval_real(&[Real::zero()], &mut budget()),
        Err(ExpressionError::Scalar { node, source: hyperreal::Problem::SqrtNegative }) if node == jacobian.source().definition().outputs[0]
    ));
}

/// An unused square root of the input remains in the validated definition.
/// At x = −4 only the selected output x and its derivative 1 are evaluated.
#[test]
fn jacobian_preserves_unreachable_nodes_without_activating_their_guards() {
    let mut definition = compile(&[x(), x().sqrt()], &[SymbolId(0)])
        .definition()
        .clone();
    definition.outputs.truncate(1);
    let source = ExpressionProgram::from_definition(definition, &mut budget()).unwrap();
    let jacobian = source.jacobian(&[SymbolId(0)], &mut budget()).unwrap();
    assert!(
        jacobian
            .program()
            .definition()
            .nodes
            .starts_with(&source.definition().nodes)
    );
    assert_eq!(jacobian.partial_output(0, 0), Some(1));
    assert_eq!(
        jacobian
            .program()
            .eval_real(&[(-4).into()], &mut budget())
            .unwrap(),
        [Real::from(-4), Real::one()]
    );
}

/// Check graph size and exact values for repeated squaring and 20,000 negations on a 128 KiB worker stack.
#[test]
fn shared_source_graphs_expand_linearly_and_deep_graphs_use_a_small_stack() {
    std::thread::Builder::new()
        .stack_size(128 * 1024)
        .spawn(|| {
            let mut definition = ExpressionDefinition {
                variables: vec![SymbolId(0)],
                nodes: vec![ExpressionNode::Variable(SymbolRef::new(SymbolId(0), None))],
                outputs: vec![],
            };
            for index in 0..128 {
                definition.nodes.push(ExpressionNode::Binary {
                    operation: BinaryOperation::Mul,
                    left: index,
                    right: index,
                });
            }
            definition.outputs = vec![128, 128];
            let source = ExpressionProgram::from_definition(definition, &mut budget()).unwrap();
            let jacobian = source.jacobian(&[SymbolId(0)], &mut budget()).unwrap();
            assert!(
                jacobian.program().definition().nodes.len() <= 5 * source.definition().nodes.len()
            );
            let slope = Real::from(2).powi_i64(128).unwrap();
            assert_eq!(
                jacobian
                    .program()
                    .eval_real(&[Real::one()], &mut budget())
                    .unwrap(),
                [Real::one(), Real::one(), slope.clone(), slope]
            );
            let mut definition = ExpressionDefinition {
                variables: vec![SymbolId(0)],
                nodes: vec![ExpressionNode::Variable(SymbolRef::new(SymbolId(0), None))],
                outputs: vec![20_000],
            };
            for input in 0..20_000 {
                definition.nodes.push(ExpressionNode::Unary {
                    operation: UnaryOperation::Neg,
                    input,
                });
            }
            let source = ExpressionProgram::from_definition(definition, &mut budget()).unwrap();
            let jacobian = source.jacobian(&[SymbolId(0)], &mut budget()).unwrap();
            assert!(
                jacobian.program().definition().nodes.len() <= 3 * source.definition().nodes.len()
            );
            assert_eq!(
                jacobian
                    .program()
                    .eval_real(&[17.into()], &mut budget())
                    .unwrap(),
                [17.into(), Real::one()]
            );
        })
        .unwrap()
        .join()
        .unwrap();
}

/// Exercise column selection, empty roots, graph limits, cancellation and reconstruction from retained source data.
#[test]
fn bindings_empty_columns_limits_cancellation_and_replay_are_checked() {
    let source = compile(&[x().sin() + x().powi(3)], &[SymbolId(0)]);
    let mut work = budget();
    let jacobian = source.jacobian(&[SymbolId(0)], &mut work).unwrap();
    let consumed = 100_000_000 - work.remaining_work();
    let exact = source
        .jacobian(
            &[SymbolId(0)],
            &mut ExpressionBudget::new(1_000_000, consumed),
        )
        .unwrap();
    assert_eq!(
        exact.program().definition(),
        jacobian.program().definition()
    );
    assert!(matches!(
        source.jacobian(
            &[SymbolId(0)],
            &mut ExpressionBudget::new(1_000_000, consumed - 1)
        ),
        Err(ExpressionError::WorkExhausted)
    ));
    let definition = jacobian.program().definition();
    let entries = definition.variables.len() + definition.nodes.len() + definition.outputs.len();
    assert!(matches!(
        source.jacobian(
            &[SymbolId(0)],
            &mut ExpressionBudget::new(entries - 1, 100_000_000)
        ),
        Err(ExpressionError::SizeExhausted)
    ));
    assert!(matches!(
        source.jacobian(&[SymbolId(2)], &mut budget()),
        Err(ExpressionError::UnboundVariable(SymbolId(2)))
    ));
    assert!(matches!(
        source.jacobian(&[SymbolId(0), SymbolId(0)], &mut budget()),
        Err(ExpressionError::DuplicateVariable(SymbolId(0)))
    ));
    let token = CancellationToken::new();
    let mut cancelled = budget();
    cancelled.cancellation = Some(token.clone());
    token.cancel();
    assert!(matches!(
        source.jacobian(&[SymbolId(0)], &mut cancelled),
        Err(ExpressionError::Cancelled)
    ));
    let replay = ExpressionProgram::from_definition(source.definition().clone(), &mut budget())
        .unwrap()
        .jacobian(jacobian.variables(), &mut budget())
        .unwrap();
    assert_eq!(
        replay.program().definition(),
        jacobian.program().definition()
    );
    assert_eq!(
        source
            .jacobian(&[], &mut budget())
            .unwrap()
            .program()
            .definition(),
        source.definition()
    );
    let empty = compile(&[], &[SymbolId(0)])
        .jacobian(&[SymbolId(0)], &mut budget())
        .unwrap();
    assert_eq!(empty.partial_output(0, 0), None);
    assert!(
        empty
            .program()
            .eval_real(&[Real::zero()], &mut budget())
            .unwrap()
            .is_empty()
    );
}

#[cfg(feature = "interval-program")]
/// Check affine and polynomial derivative enclosures against exact extrema and require the zero-power source guard.
#[test]
fn interval_jacobian_has_independent_affine_entries_and_retained_guards() {
    use hyperinterval::{DyadicBudget, DyadicInterval};
    let d = |a: i64, b: i64| DyadicInterval::new(a.into(), b.into(), 0).unwrap();
    let source = compile(
        &[Expr::int(3) * x() + Expr::int(2) * Expr::anonymous_symbol(SymbolId(1))],
        &[SymbolId(0), SymbolId(1)],
    );
    let jacobian = source
        .jacobian(&[SymbolId(1), SymbolId(0)], &mut budget())
        .unwrap();
    assert_eq!(
        jacobian
            .program()
            .eval_dyadic(
                &[d(-2, 3), d(1, 4)],
                -32,
                &mut budget(),
                &mut DyadicBudget::new(16_384, 1_000_000_000)
            )
            .unwrap(),
        [d(-4, 17), d(2, 2), d(3, 3)]
    );
    let source = compile(
        &[x().powi(3) + Expr::int(2) * x() * Expr::anonymous_symbol(SymbolId(1))],
        &[SymbolId(0), SymbolId(1)],
    );
    let jacobian = source
        .jacobian(&[SymbolId(0), SymbolId(1)], &mut budget())
        .unwrap();
    let values = jacobian
        .program()
        .eval_dyadic(
            &[d(-2, 3), d(1, 4)],
            -32,
            &mut budget(),
            &mut DyadicBudget::new(16_384, 1_000_000_000),
        )
        .unwrap();
    // Independent extrema of 3*x^2+2*y and 2*x on the box.
    assert_eq!(values[1..], [d(2, 35), d(-4, 6)]);
    let source = compile(&[x().powi(0)], &[SymbolId(0)]);
    let jacobian = source.jacobian(&[SymbolId(0)], &mut budget()).unwrap();
    assert!(matches!(
        jacobian.program().eval_dyadic(
            &[d(-1, 1)],
            -32,
            &mut budget(),
            &mut DyadicBudget::new(16_384, 1_000_000_000)
        ),
        Err(ExpressionError::DomainNotCertified { node }) if node == source.definition().outputs[0]
    ));
}

#[cfg(feature = "serde")]
/// Regenerate a Jacobian in a fresh process from its source and variables, then check that changing source outputs changes replay.
#[test]
fn fresh_process_replay_regenerates_partials_from_source_and_variables() {
    /// The exact libtest filter also identifies the only accepted harness prefix.
    const CASE: &str = "fresh_process_replay_regenerates_partials_from_source_and_variables";
    /// Carries the source definition and derivative variable order to the replay child.
    const KEY: &str = "HYPERSOLVE_JACOBIAN_REPLAY";
    if let Ok(encoded) = std::env::var(KEY) {
        let (definition, variables): (ExpressionDefinition, Vec<SymbolId>) =
            serde_json::from_str(&encoded).unwrap();
        let source = ExpressionProgram::from_definition(definition, &mut budget()).unwrap();
        let jacobian = source.jacobian(&variables, &mut budget()).unwrap();
        let values = jacobian
            .program()
            .eval_real(&[Real::from(5)], &mut budget())
            .unwrap();
        assert_eq!(values[1], Real::from(10));
        println!(
            "JACOBIAN_REPLAY={}",
            serde_json::to_string(&values).unwrap()
        );
        return;
    }
    let source = compile(
        &[x().powi(2) + Expr::real(Real::from(2).sqrt().unwrap())],
        &[SymbolId(0)],
    );
    let jacobian = source.jacobian(&[SymbolId(0)], &mut budget()).unwrap();
    let encoded =
        serde_json::to_string(&(jacobian.source().definition(), jacobian.variables())).unwrap();
    let child = std::process::Command::new(replay_binary::path().unwrap())
        .args(["--exact", CASE, "--nocapture"])
        .env(KEY, &encoded)
        .output()
        .unwrap();
    assert!(
        child.status.success(),
        "{}",
        String::from_utf8_lossy(&child.stderr)
    );
    let text = String::from_utf8(child.stdout).unwrap();
    let replay = replay_record::unique(&text, CASE, "JACOBIAN_REPLAY=")
        .and_then(|line| line.strip_prefix("JACOBIAN_REPLAY="))
        .expect("expected one replayed Jacobian");
    let values = jacobian
        .program()
        .eval_real(&[Real::from(5)], &mut budget())
        .unwrap();
    assert_eq!(replay, serde_json::to_string(&values).unwrap());
    let (mut changed, variables): (ExpressionDefinition, Vec<SymbolId>) =
        serde_json::from_str(&encoded).unwrap();
    changed.outputs = vec![0];
    let changed = ExpressionProgram::from_definition(changed, &mut budget())
        .unwrap()
        .jacobian(&variables, &mut budget())
        .unwrap();
    assert_eq!(
        changed
            .program()
            .eval_real(&[Real::from(5)], &mut budget())
            .unwrap(),
        [Real::from(5), Real::one()]
    );
    assert_eq!(
        jacobian
            .program()
            .eval_real(&[Real::from(5)], &mut budget())
            .unwrap(),
        values
    );
}

#[cfg(feature = "interval-program")]
/// Dyadic certificates for differentiability with respect to the selected variables on a closed box.
mod regularity {
    use super::*;
    use hyperinterval::{DyadicBudget, DyadicInterval, IntervalError};
    /// Provide fresh dyadic bit and work limits for one enclosure.
    fn arithmetic() -> DyadicBudget {
        DyadicBudget::new(16_384, 1_000_000_000_000)
    }
    /// Construct a closed interval with integer endpoints on the scale-zero dyadic grid.
    fn d(a: i64, b: i64) -> DyadicInterval {
        DyadicInterval::new(a.into(), b.into(), 0).unwrap()
    }

    /// Touch a derivative singularity in an active variable and certify the same closed input with no active columns.
    #[test]
    fn strict_active_primitive_domains_are_distinct_from_time_continuity() {
        for (expression, boundary, interior) in [
            (x().sqrt(), d(0, 1), d(1, 4)),
            (
                x().asin(),
                d(-1, 0),
                DyadicInterval::new((-1).into(), 1.into(), -1).unwrap(),
            ),
            (
                x().acos(),
                d(0, 1),
                DyadicInterval::new((-1).into(), 1.into(), -1).unwrap(),
            ),
            (x().acosh(), d(1, 2), d(2, 3)),
        ] {
            let source = compile(&[expression], &[SymbolId(0)]);
            assert!(
                source
                    .eval_dyadic(
                        std::slice::from_ref(&boundary),
                        -32,
                        &mut budget(),
                        &mut arithmetic()
                    )
                    .is_ok()
            );
            let active = source.jacobian(&[SymbolId(0)], &mut budget()).unwrap();
            assert!(matches!(
                active.enclose_regular(
                    std::slice::from_ref(&boundary),
                    -32,
                    &mut budget(),
                    &mut arithmetic()
                ),
                Err(ExpressionError::RegularityNotCertified { node }) if node == source.definition().outputs[0]
            ));
            assert!(
                active
                    .enclose_regular(&[interior], -32, &mut budget(), &mut arithmetic())
                    .is_ok()
            );
            let inactive = source.jacobian(&[], &mut budget()).unwrap();
            let proof = inactive
                .enclose_regular(
                    std::slice::from_ref(&boundary),
                    -32,
                    &mut budget(),
                    &mut arithmetic(),
                )
                .unwrap();
            assert_eq!(proof.arguments(), [boundary]);
            assert_eq!(proof.program().source().definition(), source.definition());
        }
        let constant = compile(&[Expr::int(0).sqrt()], &[SymbolId(0)])
            .jacobian(&[SymbolId(0)], &mut budget())
            .unwrap();
        assert_eq!(
            constant
                .enclose_regular(&[d(-1, 1)], -32, &mut budget(), &mut arithmetic())
                .unwrap()
                .values(),
            [d(0, 0), d(0, 0)]
        );
        // Invalid source domains retain their original diagnosis.
        let source = compile(&[x().sqrt()], &[SymbolId(0)])
            .jacobian(&[SymbolId(0)], &mut budget())
            .unwrap();
        assert!(matches!(
            source.enclose_regular(&[d(-2, -1)], -32, &mut budget(), &mut arithmetic()),
            Err(ExpressionError::Enclosure {
                source: IntervalError::EmptyDomain, node
            }) if node == source.source().definition().outputs[0]
        ));
    }

    /// Check the regular cubic certificate, exact graph and scalar work limits, retry, input ownership and empty boxes.
    #[test]
    fn regular_jacobian_retains_domains_values_limits_and_retry() {
        let source = compile(&[x().powi(3) + Expr::int(2) * x()], &[SymbolId(0)]);
        let jacobian = source.jacobian(&[SymbolId(0)], &mut budget()).unwrap();
        let inputs = [d(1, 2)];
        let mut graph = budget();
        let mut scalar = arithmetic();
        let proof = jacobian
            .enclose_regular(&inputs, -32, &mut graph, &mut scalar)
            .unwrap();
        assert_eq!(proof.values(), [d(3, 12), d(5, 14)]);
        assert_eq!(proof.precision(), -32);
        assert_eq!(proof.program().variables(), [SymbolId(0)]);
        let gw = budget().remaining_work() - graph.remaining_work();
        let sw = arithmetic().remaining_work() - scalar.remaining_work();
        assert!(
            jacobian
                .enclose_regular(
                    &inputs,
                    -32,
                    &mut ExpressionBudget::new(1_000_000, gw),
                    &mut DyadicBudget::new(16_384, sw)
                )
                .is_ok()
        );
        assert!(matches!(
            jacobian.enclose_regular(
                &inputs,
                -32,
                &mut ExpressionBudget::new(1_000_000, gw - 1),
                &mut arithmetic()
            ),
            Err(ExpressionError::WorkExhausted)
        ));
        assert!(matches!(
            jacobian.enclose_regular(
                &inputs,
                -32,
                &mut budget(),
                &mut DyadicBudget::new(16_384, sw - 1)
            ),
            Err(ExpressionError::Enclosure {
                source: IntervalError::WorkExhausted,
                ..
            })
        ));
        let token = CancellationToken::new();
        token.cancel();
        let mut cancelled = budget();
        cancelled.cancellation = Some(token);
        assert!(matches!(
            jacobian.enclose_regular(&inputs, -32, &mut cancelled, &mut arithmetic()),
            Err(ExpressionError::Cancelled)
        ));
        assert_eq!(
            jacobian
                .enclose_regular(&inputs, -32, &mut budget(), &mut arithmetic())
                .unwrap()
                .values(),
            proof.values()
        );
        // Changing caller input cannot mutate the retained domain or proof.
        let changed = [d(9, 10)];
        assert_ne!(
            jacobian
                .enclose_regular(&changed, -32, &mut budget(), &mut arithmetic())
                .unwrap()
                .values(),
            proof.values()
        );
        assert_eq!(proof.arguments(), inputs);
        assert!(matches!(
            jacobian.enclose_regular(&[], -32, &mut budget(), &mut arithmetic()),
            Err(ExpressionError::BindingCount {
                expected: 1,
                actual: 0
            })
        ));
        let empty = jacobian
            .enclose_regular(
                &[DyadicInterval::empty()],
                -32,
                &mut budget(),
                &mut arithmetic(),
            )
            .unwrap();
        assert!(empty.values().iter().all(DyadicInterval::is_empty));
    }
}

#[cfg(feature = "serde")]
#[path = "support/replay_binary.rs"]
mod replay_binary;

#[cfg(feature = "serde")]
#[path = "support/replay_record.rs"]
mod replay_record;
