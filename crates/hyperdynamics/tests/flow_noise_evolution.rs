//! End-to-end flow enclosures, resource failures and replay from independent source data.
#![cfg(feature = "flow-noise-evolution")]
use hyperdynamics::field::{
    EnclosureBudget, EnclosurePolicy, ExpressionField, FieldDefinition,
    evolution::EvolutionOptions,
    taylor_flow::noise::{
        FlowNoiseState, FlowNoiseStatus,
        evolution::{FlowNoiseEvolutionOptions, FlowNoiseEvolutionStatus},
    },
};
use hyperinterval::DyadicInterval;
use hyperlattice_interval::BoxN;
use hypersolve::{
    Expr, SymbolId,
    expression_program::{ExpressionBudget, ExpressionProgram},
};
use std::sync::Arc;

/// Build a closed interval from two integer multiples of a common power of two.
fn d(lo: i64, hi: i64, exponent: i32) -> DyadicInterval {
    DyadicInterval::new(lo.into(), hi.into(), exponent).unwrap()
}
/// Build the field (sign · y, 0) with a permuted binding order.
fn shear(sign: i64, budget: &mut EnclosureBudget) -> ExpressionField<2> {
    let (time, x, y) = (SymbolId(10), SymbolId(20), SymbolId(30));
    let source = ExpressionProgram::compile(
        &[Expr::int(sign) * Expr::anonymous_symbol(y), Expr::int(0)],
        &[y, time, x],
        &mut ExpressionBudget::new(100_000, 1_000_000),
    )
    .unwrap();
    ExpressionField::from_definition(
        FieldDefinition {
            source: source.definition().clone(),
            time,
            state: vec![x, y],
        },
        budget,
    )
    .unwrap()
}
#[test]
/// Compose opposite shears across two segment boundaries and recover the original box.
fn automatic_horizons_preserve_reversible_shear_correlation_and_exact_time() {
    let mut budget = EnclosureBudget::new(EnclosurePolicy::default());
    let initial = BoxN::new([d(-1, 1, 0), d(-1, 1, 0)]).unwrap();
    let mut state =
        Arc::new(FlowNoiseState::new(d(0, 0, 0), initial.clone(), &mut budget).unwrap());
    for (end, sign) in [(3, 1), (6, -1)] {
        let program = shear(sign, &mut budget)
            .flow_taylor(1, &mut budget)
            .unwrap();
        let report = program.integrate_noise(
            state.clone(),
            d(end, end, -3),
            FlowNoiseEvolutionOptions {
                maximum_noise: 2,
                remainder: Default::default(),
                round_coefficients: false,
                column_cutoff_bits: None,
                native: EvolutionOptions {
                    maximum_step: Some(d(1, 1, -2)),
                    ..Default::default()
                },
            },
            &mut budget,
        );
        assert!(
            matches!(report.status(), FlowNoiseEvolutionStatus::Completed),
            "{:?}",
            report.status()
        );
        assert!(Arc::ptr_eq(report.initial(), &state));
        assert_eq!(report.program().identity(), program.identity());
        assert_eq!(report.program().order(), 1);
        assert_eq!(report.requested_end(), &d(end, end, -3));
        assert_eq!(report.reached_time(), report.requested_end());
        assert_eq!(report.options().maximum_noise, 2);
        assert!(!report.options().round_coefficients);
        assert_eq!(report.options().native.maximum_step, Some(d(1, 1, -2)));
        assert_eq!(report.policy(), budget.policy());
        assert_eq!(report.attempts().len(), 2);
        assert_eq!(report.segments().len(), 2);
        let next = report.end_state().unwrap().clone();
        assert_eq!(next.time(), &d(end, end, -3));
        assert!(next.evidence().is_some());
        let mut prior = &state;
        for (attempt, segment) in report.attempts().iter().zip(report.segments()) {
            let search = attempt.search();
            assert_eq!(search.request().start, *prior.time());
            assert_eq!(search.request().end, *report.requested_end());
            assert_eq!(search.request().initial, *prior.enclosure());
            assert_eq!(search.segments().len(), 1);
            let proposal = search.segment(0).unwrap().proposal();
            let evidence = segment.evidence();
            assert!(Arc::ptr_eq(evidence.initial(), prior));
            assert!(matches!(evidence.status(), FlowNoiseStatus::Certified));
            assert_eq!(evidence.request().end, proposal.end);
            assert_eq!(evidence.request().candidate, proposal.candidate);
            assert_eq!(evidence.request().maximum_noise, 2);
            assert!(!evidence.request().round_coefficients);
            assert_eq!(
                evidence.composition().unwrap().outer().definition(),
                evidence.polynomial().unwrap().definition()
            );
            prior = segment.end_state().unwrap();
            assert!(Arc::ptr_eq(prior.evidence().unwrap(), evidence));
        }
        assert!(Arc::ptr_eq(prior, &next));
        state = next;
    }
    // Exact composition (x + 3*y/8) - 3*y/8 = x for every initial pair.
    assert_eq!(state.enclosure(), &initial);
}

#[test]
/// Exercise invalid times, invalid search options, reusable empty states and zero-duration identity.
fn validation_precedes_empty_and_identity_and_empty_output_is_reusable() {
    use hyperdynamics::field::evolution::EvolutionFailure;
    use hyperdynamics::field::taylor_flow::noise::evolution::FlowNoiseEvolutionFailure;
    let mut budget = EnclosureBudget::new(EnclosurePolicy::default());
    let program = shear(1, &mut budget).flow_taylor(1, &mut budget).unwrap();
    let mut state =
        Arc::new(FlowNoiseState::new(d(0, 0, 0), BoxN::empty().unwrap(), &mut budget).unwrap());
    for end in [d(0, 1, 0), d(-1, -1, 0)] {
        let report = program.integrate_noise(state.clone(), end, Default::default(), &mut budget);
        assert!(matches!(
            report.status(),
            FlowNoiseEvolutionStatus::Stopped(_)
        ));
        assert!(report.end_state().is_none());
        assert_eq!(report.segments().len(), 0);
    }
    let invalid = program.integrate_noise(
        state.clone(),
        d(0, 0, 0),
        FlowNoiseEvolutionOptions {
            maximum_noise: 0,
            remainder: Default::default(),
            round_coefficients: false,
            column_cutoff_bits: None,
            native: EvolutionOptions {
                maximum_step: Some(d(0, 0, 0)),
                ..Default::default()
            },
        },
        &mut budget,
    );
    assert!(matches!(
        invalid.status(),
        FlowNoiseEvolutionStatus::Stopped(FlowNoiseEvolutionFailure::Search(
            EvolutionFailure::InvalidMaximumStep
        ))
    ));
    assert!(invalid.end_state().is_none());
    for end in [0, 1, 2] {
        let report = program.integrate_noise(
            state.clone(),
            d(end, end, 0),
            Default::default(),
            &mut budget,
        );
        assert!(matches!(report.status(), FlowNoiseEvolutionStatus::Empty));
        assert_eq!(report.segments().len(), 0);
        let next = report.end_state().unwrap().clone();
        assert_eq!(next.time(), &d(end, end, 0));
        assert!(next.enclosure().is_empty());
        if end > 0 {
            assert!(Arc::ptr_eq(next.evidence().unwrap().initial(), &state));
        }
        state = next;
    }
    let point = Arc::new(
        FlowNoiseState::new(
            d(0, 0, 0),
            BoxN::new([d(0, 0, 0), d(1, 1, 0)]).unwrap(),
            &mut budget,
        )
        .unwrap(),
    );
    let report = program.integrate_noise(
        point.clone(),
        d(0, 0, 0),
        FlowNoiseEvolutionOptions {
            maximum_noise: 0,
            remainder: Default::default(),
            round_coefficients: false,
            column_cutoff_bits: None,
            native: EvolutionOptions {
                maximum_steps: 0,
                ..Default::default()
            },
        },
        &mut budget,
    );
    assert!(matches!(
        report.status(),
        FlowNoiseEvolutionStatus::Identity
    ));
    assert!(Arc::ptr_eq(report.end_state().unwrap(), &point));
}

#[test]
/// Resume a segment-limited shear at its certified prefix and recover the analytic endpoint.
fn stopped_prefix_is_explicit_and_can_seed_a_later_horizon() {
    use hyperdynamics::field::evolution::EvolutionFailure;
    use hyperdynamics::field::taylor_flow::noise::evolution::FlowNoiseEvolutionFailure;
    let mut budget = EnclosureBudget::new(EnclosurePolicy::default());
    let program = shear(1, &mut budget).flow_taylor(1, &mut budget).unwrap();
    let initial = Arc::new(
        FlowNoiseState::new(
            d(0, 0, 0),
            BoxN::new([d(0, 0, 0), d(1, 1, 0)]).unwrap(),
            &mut budget,
        )
        .unwrap(),
    );
    let options = FlowNoiseEvolutionOptions {
        maximum_noise: 2,
        remainder: Default::default(),
        round_coefficients: false,
        column_cutoff_bits: None,
        native: EvolutionOptions {
            maximum_steps: 1,
            maximum_step: Some(d(1, 1, -2)),
            ..Default::default()
        },
    };
    let report = program.integrate_noise(initial, d(3, 3, -3), options, &mut budget);
    assert!(matches!(
        report.status(),
        FlowNoiseEvolutionStatus::Stopped(FlowNoiseEvolutionFailure::Search(
            EvolutionFailure::StepLimit { limit: 1 }
        ))
    ));
    assert!(report.end_state().is_none());
    assert_eq!(report.segments().len(), 1);
    assert_eq!(report.requested_end(), &d(3, 3, -3));
    assert_eq!(report.reached_time(), &d(1, 1, -2));
    let prefix = report.prefix_end_state().unwrap().clone();
    assert_eq!(prefix.time(), &d(1, 1, -2));
    let resumed = program.integrate_noise(prefix, d(3, 3, -3), Default::default(), &mut budget);
    assert!(
        matches!(resumed.status(), FlowNoiseEvolutionStatus::Completed),
        "{:?}",
        resumed.status()
    );
    assert_eq!(
        resumed.end_state().unwrap().enclosure().lanes(),
        Some(&[d(3, 3, -3), d(1, 1, 0)])
    );
}

#[test]
/// Exhaust the last publication charge, cancel before search, and retry from the same initial state.
fn publication_exhaustion_cancellation_and_retry_never_publish_partial_success() {
    use hyperdynamics::field::taylor_flow::noise::FlowNoiseStatus;
    let mut setup = EnclosureBudget::new(EnclosurePolicy::default());
    let program = shear(1, &mut setup).flow_taylor(1, &mut setup).unwrap();
    let initial = Arc::new(
        FlowNoiseState::new(
            d(0, 0, 0),
            BoxN::new([d(-1, 1, 0), d(-1, 1, 0)]).unwrap(),
            &mut setup,
        )
        .unwrap(),
    );
    let options = FlowNoiseEvolutionOptions {
        maximum_noise: 2,
        remainder: Default::default(),
        round_coefficients: false,
        column_cutoff_bits: None,
        native: EvolutionOptions {
            maximum_step: Some(d(1, 1, -2)),
            ..Default::default()
        },
    };
    let run = |budget: &mut EnclosureBudget| {
        program.integrate_noise(initial.clone(), d(3, 3, -3), options.clone(), budget)
    };
    let policy = EnclosurePolicy::default();
    let mut ordinary = EnclosureBudget::new(policy);
    let complete = run(&mut ordinary);
    assert!(matches!(
        complete.status(),
        FlowNoiseEvolutionStatus::Completed
    ));
    let work = policy.graph_work - ordinary.remaining_graph_work();
    let mut short = EnclosureBudget::new(EnclosurePolicy {
        graph_work: work - 1,
        ..policy
    });
    let failed = run(&mut short);
    assert!(matches!(
        failed.status(),
        FlowNoiseEvolutionStatus::Stopped(_)
    ));
    assert!(failed.end_state().is_none());
    assert_eq!(failed.segments().len(), 1);
    assert!(matches!(
        failed.attempts().last().unwrap().noise().unwrap().status(),
        FlowNoiseStatus::Certified
    ));
    assert_eq!(failed.prefix_end_state().unwrap().time(), &d(1, 1, -2));
    let mut exact = EnclosureBudget::new(EnclosurePolicy {
        graph_work: work,
        ..policy
    });
    assert!(matches!(
        run(&mut exact).status(),
        FlowNoiseEvolutionStatus::Completed
    ));
    let mut zero = EnclosureBudget::new(EnclosurePolicy {
        graph_work: 0,
        ..policy
    });
    assert!(run(&mut zero).end_state().is_none());
    let token = hypersolve::work_budget::CancellationToken::new();
    token.cancel();
    let mut cancelled = EnclosureBudget::new(policy);
    cancelled.set_cancellation(Some(token));
    let failed = run(&mut cancelled);
    assert!(matches!(
        failed.status(),
        FlowNoiseEvolutionStatus::Stopped(_)
    ));
    assert!(failed.end_state().is_none());
    assert!(failed.attempts().is_empty());
    let retry = run(&mut EnclosureBudget::new(policy));
    assert_eq!(
        retry.end_state().unwrap().enclosure(),
        complete.end_state().unwrap().enclosure()
    );
    assert_eq!(initial.time(), &d(0, 0, 0));
    assert!(initial.evidence().is_none());
}

#[test]
/// Evolve the unit product through a positive duration and verify the final time.
fn zero_dimensional_unit_remains_nonempty_through_the_horizon() {
    let mut budget = EnclosureBudget::new(EnclosurePolicy::default());
    let time = SymbolId(10);
    let source =
        ExpressionProgram::compile(&[], &[time], &mut ExpressionBudget::new(1000, 10000)).unwrap();
    let field = ExpressionField::<0>::from_definition(
        FieldDefinition {
            source: source.definition().clone(),
            time,
            state: vec![],
        },
        &mut budget,
    )
    .unwrap();
    let program = field.flow_taylor(1, &mut budget).unwrap();
    let initial =
        Arc::new(FlowNoiseState::new(d(0, 0, 0), BoxN::new([]).unwrap(), &mut budget).unwrap());
    let report = program.integrate_noise(initial, d(1, 1, 0), Default::default(), &mut budget);
    assert!(
        matches!(report.status(), FlowNoiseEvolutionStatus::Completed),
        "{:?}",
        report.status()
    );
    assert!(!report.end_state().unwrap().enclosure().is_empty());
    assert_eq!(report.end_state().unwrap().time(), &d(1, 1, 0));
}

#[test]
/// Check the exact rational Riccati flow against each endpoint and trace fresh residual inputs.
fn nonlinear_horizon_keeps_fresh_residuals_and_contains_the_exact_riccati_flow() {
    use hyperdynamics::field::taylor_flow::noise::FlowNoiseInput;
    use hyperinterval::DyadicBudget;
    use hyperreal::Rational;
    let mut budget = EnclosureBudget::new(EnclosurePolicy::default());
    let (time, x) = (SymbolId(10), SymbolId(20));
    let value = Expr::anonymous_symbol(x);
    let source = ExpressionProgram::compile(
        &[value.clone() * value],
        &[x, time],
        &mut ExpressionBudget::new(100000, 1000000),
    )
    .unwrap();
    let field = ExpressionField::<1>::from_definition(
        FieldDefinition {
            source: source.definition().clone(),
            time,
            state: vec![x],
        },
        &mut budget,
    )
    .unwrap();
    let program = field.flow_taylor(2, &mut budget).unwrap();
    let initial = Arc::new(
        FlowNoiseState::new(d(0, 0, 0), BoxN::new([d(1, 2, -1)]).unwrap(), &mut budget).unwrap(),
    );
    let report = program.integrate_noise(
        initial,
        d(1, 1, -3),
        FlowNoiseEvolutionOptions {
            maximum_noise: 2,
            remainder: Default::default(),
            round_coefficients: false,
            column_cutoff_bits: None,
            native: EvolutionOptions {
                maximum_step: Some(d(1, 1, -4)),
                ..Default::default()
            },
        },
        &mut budget,
    );
    assert!(
        matches!(report.status(), FlowNoiseEvolutionStatus::Completed),
        "{:?}",
        report.status()
    );
    assert_eq!(report.segments().len(), 2);
    let mut arithmetic = DyadicBudget::new(16384, 1_000_000_000);
    for (index, segment) in report.segments().enumerate() {
        let e = segment.evidence();
        let next = segment.end_state().unwrap();
        assert_eq!(
            &e.flow().unwrap().picard().proposal().initial,
            e.initial().enclosure()
        );
        assert_eq!(e.flow().unwrap().evidence().end_terms().len(), 3);
        if index > 0 {
            assert!(e.inputs().contains(&FlowNoiseInput::Residual(0)));
        }
        let t = next
            .time()
            .to_rational(&mut arithmetic)
            .unwrap()
            .lower()
            .unwrap()
            .clone();
        let actual = next.enclosure().lanes().unwrap()[0]
            .to_rational(&mut arithmetic)
            .unwrap();
        // Monotone exact flow x0/(1-t*x0) on this initial interval and horizon.
        for x0 in [
            Rational::from(1) / Rational::from(2),
            Rational::from(3) / Rational::from(4),
            Rational::one(),
        ] {
            let exact = &x0 / (Rational::one() - &t * &x0);
            assert!(actual.contains_point(&exact), "{actual:?} misses {exact:?}");
        }
    }
}

#[test]
/// Recover the integral of t over [1/4, 3/4] with a permuted time binding.
fn time_dependent_constant_state_derivative_is_integrated_exactly() {
    let mut budget = EnclosureBudget::new(EnclosurePolicy::default());
    let (time, x) = (SymbolId(10), SymbolId(20));
    let source = ExpressionProgram::compile(
        &[Expr::anonymous_symbol(time)],
        &[x, time],
        &mut ExpressionBudget::new(10000, 100000),
    )
    .unwrap();
    let field = ExpressionField::<1>::from_definition(
        FieldDefinition {
            source: source.definition().clone(),
            time,
            state: vec![x],
        },
        &mut budget,
    )
    .unwrap();
    let program = field.flow_taylor(2, &mut budget).unwrap();
    let initial = Arc::new(
        FlowNoiseState::new(d(1, 1, -2), BoxN::new([d(0, 0, 0)]).unwrap(), &mut budget).unwrap(),
    );
    let report = program.integrate_noise(
        initial,
        d(3, 3, -2),
        FlowNoiseEvolutionOptions {
            maximum_noise: 0,
            remainder: Default::default(),
            round_coefficients: false,
            column_cutoff_bits: None,
            native: EvolutionOptions {
                maximum_step: Some(d(1, 1, -2)),
                ..Default::default()
            },
        },
        &mut budget,
    );
    assert!(
        matches!(report.status(), FlowNoiseEvolutionStatus::Completed),
        "{:?}",
        report.status()
    );
    // Integral from 1/4 to 3/4 of t dt is 1/4.
    assert_eq!(
        report.end_state().unwrap().enclosure().lanes(),
        Some(&[d(1, 1, -2)])
    );
}

#[cfg(feature = "serde")]
/// Serialized input comprising the initial time and box plus ordered field, time and policy triples.
type Replay = (
    DyadicInterval,
    BoxN<DyadicInterval, 2>,
    Vec<(FieldDefinition, DyadicInterval, FlowNoiseEvolutionOptions)>,
);
#[cfg(feature = "serde")]
/// Rebuild every field from its definition and encode the recovered time and enclosure.
fn replay(data: Replay) -> Vec<u8> {
    let (start, initial, horizons) = data;
    let mut budget = EnclosureBudget::new(EnclosurePolicy::default());
    let mut state = Arc::new(FlowNoiseState::new(start, initial.clone(), &mut budget).unwrap());
    for (definition, end, options) in horizons {
        let field = ExpressionField::<2>::from_definition(definition, &mut budget).unwrap();
        let report = field.flow_taylor(1, &mut budget).unwrap().integrate_noise(
            state,
            end,
            options,
            &mut budget,
        );
        assert!(matches!(
            report.status(),
            FlowNoiseEvolutionStatus::Completed
        ));
        state = report.end_state().unwrap().clone();
    }
    assert_eq!(state.enclosure(), &initial);
    serde_json::to_vec(&(state.time(), state.enclosure())).unwrap()
}
#[test]
#[cfg(feature = "serde")]
/// Require two fresh processes to reconstruct the same exact endpoint bytes from the replay input.
fn fresh_process_reconstructs_sources_and_replays_automatic_horizons() {
    use hyperdynamics::field::EnclosedVectorField;
    /// Environment key carrying the source-only replay input to each child.
    const KEY: &str = "HYPERDYNAMICS_AUTOMATIC_NOISE_REPLAY";
    if let Ok(input) = std::env::var(KEY) {
        let data: Replay = serde_json::from_str(&input).unwrap();
        println!("REPLAY={}", String::from_utf8(replay(data)).unwrap());
        return;
    }
    let mut budget = EnclosureBudget::new(EnclosurePolicy::default());
    let horizons = [(1, 3), (-1, 6)]
        .map(|(sign, end)| {
            let identity = shear(sign, &mut budget).identity();
            (
                FieldDefinition {
                    source: identity.source().clone(),
                    time: identity.time(),
                    state: identity.state().to_vec(),
                },
                d(end, end, -3),
                FlowNoiseEvolutionOptions {
                    maximum_noise: 2,
                    remainder: Default::default(),
                    round_coefficients: false,
                    column_cutoff_bits: None,
                    native: EvolutionOptions {
                        maximum_step: Some(d(1, 1, -2)),
                        ..Default::default()
                    },
                },
            )
        })
        .to_vec();
    let data = (
        d(0, 0, 0),
        BoxN::new([d(-1, 1, 0), d(-1, 1, 0)]).unwrap(),
        horizons,
    );
    let expected = String::from_utf8(replay(data.clone())).unwrap();
    let encoded = serde_json::to_string(&data).unwrap();
    for _ in 0..2 {
        let output = std::process::Command::new(crate::replay::binary().unwrap())
            .args([
                "--exact",
                "fresh_process_reconstructs_sources_and_replays_automatic_horizons",
                "--nocapture",
            ])
            .env(KEY, &encoded)
            .output()
            .unwrap();
        assert!(output.status.success(), "{output:?}");
        let stdout = String::from_utf8(output.stdout).unwrap();
        assert_eq!(
            stdout.lines().find_map(|line| line.strip_prefix("REPLAY=")),
            Some(expected.as_str())
        );
    }
}

#[path = "../examples/flow_noise_evolution.rs"]
/// Compile the shipped example directly so its public entry point is exercised.
mod shipped_example;
#[test]
/// Run the example through its normal fallible entry point.
fn shipped_automatic_noise_example_completes() {
    shipped_example::run().unwrap();
}

#[cfg(feature = "serde")]
#[path = "support/replay.rs"]
/// Locate the executable used to replay in a fresh process.
mod replay;

#[test]
/// Compare every center, column, domain, residual and enclosure with grid rounding enabled and disabled.
fn rounding_keeps_on_grid_shear_states_exactly() {
    let mut runs = Vec::new();
    for round_coefficients in [false, true] {
        let mut budget = EnclosureBudget::new(EnclosurePolicy::default());
        let initial = BoxN::new([d(-1, 1, 0), d(-1, 1, 0)]).unwrap();
        let mut state =
            Arc::new(FlowNoiseState::new(d(0, 0, 0), initial.clone(), &mut budget).unwrap());
        let mut states = Vec::new();
        for (end, sign) in [(3, 1), (6, -1)] {
            let program = shear(sign, &mut budget)
                .flow_taylor(1, &mut budget)
                .unwrap();
            let report = program.integrate_noise(
                state,
                d(end, end, -3),
                FlowNoiseEvolutionOptions {
                    maximum_noise: 2,
                    remainder: Default::default(),
                    round_coefficients,
                    column_cutoff_bits: None,
                    native: EvolutionOptions {
                        maximum_step: Some(d(1, 1, -2)),
                        ..Default::default()
                    },
                },
                &mut budget,
            );
            assert!(matches!(
                report.status(),
                FlowNoiseEvolutionStatus::Completed
            ));
            for segment in report.segments() {
                let next = segment.end_state().unwrap();
                states.push((
                    next.center().unwrap().to_vec(),
                    next.columns().unwrap().to_vec(),
                    next.domains().unwrap().to_vec(),
                    next.residual().unwrap().clone(),
                    next.enclosure().clone(),
                ));
            }
            state = report.end_state().unwrap().clone();
        }
        assert_eq!(state.enclosure(), &initial);
        runs.push(states);
    }
    // Every shear coefficient is a dyadic on the policy grid, so rounding
    // keeps each center, column, domain and residual exactly.
    assert_eq!(runs[0], runs[1]);
}

#[test]
/// Check grid membership and exact rational flow containment at each rounded Riccati endpoint.
fn rounded_coefficients_complete_a_long_riccati_horizon_containing_the_flow() {
    use hyperinterval::DyadicBudget;
    use hyperreal::Rational;
    let mut budget = EnclosureBudget::new(EnclosurePolicy::default());
    let (time, x) = (SymbolId(10), SymbolId(20));
    let value = Expr::anonymous_symbol(x);
    let source = ExpressionProgram::compile(
        &[value.clone() * value],
        &[x, time],
        &mut ExpressionBudget::new(100000, 1000000),
    )
    .unwrap();
    let field = ExpressionField::<1>::from_definition(
        FieldDefinition {
            source: source.definition().clone(),
            time,
            state: vec![x],
        },
        &mut budget,
    )
    .unwrap();
    let program = field.flow_taylor(4, &mut budget).unwrap();
    let initial = Arc::new(
        FlowNoiseState::new(d(0, 0, 0), BoxN::new([d(1, 2, -1)]).unwrap(), &mut budget).unwrap(),
    );
    let report = program.integrate_noise(
        initial,
        d(1, 1, -1),
        FlowNoiseEvolutionOptions {
            maximum_noise: 2,
            remainder: Default::default(),
            round_coefficients: true,
            column_cutoff_bits: None,
            native: EvolutionOptions {
                maximum_step: Some(d(1, 1, -5)),
                ..Default::default()
            },
        },
        &mut budget,
    );
    assert!(
        matches!(report.status(), FlowNoiseEvolutionStatus::Completed),
        "{:?}",
        report.status()
    );
    assert!(report.segments().len() >= 16);
    let mut arithmetic = DyadicBudget::new(16384, 1_000_000_000);
    for segment in report.segments() {
        let next = segment.end_state().unwrap();
        // Rounded coefficients stay on the policy grid.
        let grid = EnclosurePolicy::default().precision;
        for value in next
            .center()
            .unwrap()
            .iter()
            .chain(next.columns().unwrap().iter().flatten())
        {
            let enclosure = DyadicInterval::from_real(value, grid, &mut arithmetic).unwrap();
            assert!(enclosure.is_singleton(), "{value:?} is off the grid");
        }
        let t = next
            .time()
            .to_rational(&mut arithmetic)
            .unwrap()
            .lower()
            .unwrap()
            .clone();
        let actual = next.enclosure().lanes().unwrap()[0]
            .to_rational(&mut arithmetic)
            .unwrap();
        for x0 in [
            Rational::from(1) / Rational::from(2),
            Rational::from(3) / Rational::from(4),
            Rational::one(),
        ] {
            let exact = &x0 / (Rational::one() - &t * &x0);
            assert!(actual.contains_point(&exact), "{actual:?} misses {exact:?}");
        }
    }
}

#[test]
/// Measure retained rotation columns and bound the analytic endpoint with alternating sine and cosine series.
fn relative_column_cutoff_bounds_rotation_columns_and_contains_the_exact_flow() {
    use hyperinterval::DyadicBudget;
    use hyperreal::Rational;
    let (time, x, y) = (SymbolId(10), SymbolId(20), SymbolId(30));
    let run = |cutoff: Option<u32>| {
        let mut budget = EnclosureBudget::new(EnclosurePolicy::default());
        let source = ExpressionProgram::compile(
            &[
                Expr::anonymous_symbol(y),
                Expr::int(-1) * Expr::anonymous_symbol(x),
            ],
            &[x, y, time],
            &mut ExpressionBudget::new(100_000, 1_000_000),
        )
        .unwrap();
        let field = ExpressionField::<2>::from_definition(
            FieldDefinition {
                source: source.definition().clone(),
                time,
                state: vec![x, y],
            },
            &mut budget,
        )
        .unwrap();
        let initial = BoxN::new([d(1023, 1025, -10), d(-1, 1, -10)]).unwrap();
        let state = Arc::new(FlowNoiseState::new(d(0, 0, 0), initial, &mut budget).unwrap());
        field.flow_taylor(6, &mut budget).unwrap().integrate_noise(
            state,
            d(2, 2, 0),
            FlowNoiseEvolutionOptions {
                maximum_noise: 16,
                remainder: Default::default(),
                round_coefficients: true,
                column_cutoff_bits: cutoff,
                native: EvolutionOptions {
                    maximum_step: Some(d(1, 1, -3)),
                    ..Default::default()
                },
            },
            &mut budget,
        )
    };
    let columns =
        |report: &hyperdynamics::field::taylor_flow::noise::evolution::FlowNoiseEvolution<2>| {
            report
                .segments()
                .map(|s| s.end_state().unwrap().columns().unwrap().len())
                .max()
                .unwrap()
        };
    let full = run(None);
    let cut = run(Some(16));
    for report in [&full, &cut] {
        assert!(
            matches!(report.status(), FlowNoiseEvolutionStatus::Completed),
            "{:?}",
            report.status()
        );
    }
    // Fresh residual columns are about 2^-60 of the transported box columns.
    assert_eq!(columns(&full), 16);
    assert!(columns(&cut) <= 4, "{}", columns(&cut));
    // cos 2 and sin 2 from their alternating series, with the first omitted
    // term bounding each truncation error.
    let t = Rational::from(2);
    let (mut cos, mut sin, mut term) = (Rational::zero(), Rational::zero(), Rational::one());
    for k in 0..40_i64 {
        if k % 2 == 0 {
            cos = if k % 4 == 0 {
                &cos + &term
            } else {
                &cos - &term
            };
        } else {
            sin = if k % 4 == 1 {
                &sin + &term
            } else {
                &sin - &term
            };
        }
        term = &(&term * &t) / &Rational::from(k + 1);
    }
    let error = term;
    let mut arithmetic = DyadicBudget::new(16384, 1_000_000_000);
    let end = cut.end_state().unwrap().enclosure().lanes().unwrap();
    for x0 in [1023, 1024, 1025].map(|n| Rational::from(n) / Rational::from(1024)) {
        for y0 in [-1, 0, 1].map(|n| Rational::from(n) / Rational::from(1024)) {
            let slack = &(&x0 + &Rational::one()) * &error;
            let images = [&(&x0 * &cos) + &(&y0 * &sin), &(&y0 * &cos) - &(&x0 * &sin)];
            for (lane, image) in end.iter().zip(images) {
                let lane = lane.to_rational(&mut arithmetic).unwrap();
                for point in [&image - &slack, &image + &slack] {
                    assert!(lane.contains_point(&point), "{lane:?} misses {point:?}");
                }
            }
        }
    }
}

/// x' = x^2 from x(0) in 1/2 +- 2^-10 to t = 1/2: the exact solution
/// x0 / (1 - x0 t) is 2/3 for x0 = 1/2.
#[test]
fn mean_value_endpoint_remainder_certifies_the_same_riccati_solution() {
    use hypersolve::expression_program::TaylorRemainder;
    let ends = [TaylorRemainder::Lagrange, TaylorRemainder::MeanValue].map(|remainder| {
        let mut budget = EnclosureBudget::new(EnclosurePolicy::default());
        let (time, x) = (SymbolId(10), SymbolId(20));
        let v = Expr::anonymous_symbol(x);
        let source = ExpressionProgram::compile(
            &[v.clone() * v],
            &[time, x],
            &mut ExpressionBudget::new(100_000, 1_000_000),
        )
        .unwrap();
        let program = ExpressionField::<1>::from_definition(
            FieldDefinition {
                source: source.definition().clone(),
                time,
                state: vec![x],
            },
            &mut budget,
        )
        .unwrap()
        .flow_taylor(3, &mut budget)
        .unwrap();
        let initial = BoxN::new([d(511, 513, -10)]).unwrap();
        let state = Arc::new(FlowNoiseState::new(d(0, 0, 0), initial, &mut budget).unwrap());
        let report = program.integrate_noise(
            state,
            d(1, 1, -1),
            FlowNoiseEvolutionOptions {
                remainder,
                native: EvolutionOptions {
                    maximum_step: Some(d(1, 1, -4)),
                    ..Default::default()
                },
                ..Default::default()
            },
            &mut budget,
        );
        assert!(
            matches!(report.status(), FlowNoiseEvolutionStatus::Completed),
            "{remainder:?}: {:?}",
            report.status()
        );
        report.end_state().unwrap().enclosure().lanes().unwrap()[0].clone()
    });
    let mut scalar = hyperinterval::DyadicBudget::new(16384, 1_000_000_000);
    let exact = hyperreal::Rational::fraction(2, 3).unwrap();
    for end in &ends {
        assert!(
            end.to_rational(&mut scalar).unwrap().contains_point(&exact),
            "{end:?}"
        );
    }
    // The cheaper form stays close to the integral form on this nonlinear flow.
    let widths = ends.map(|end| end.width(&mut scalar).unwrap());
    let doubled = widths[0].add(&widths[0], &mut scalar).unwrap();
    assert!(
        widths[1]
            .subset_of(
                &DyadicInterval::new(0.into(), 1.into(), 0).unwrap(),
                &mut scalar
            )
            .unwrap()
    );
    assert!(
        widths[1]
            .compare_singleton(&doubled, &mut scalar)
            .unwrap()
            .is_le(),
        "mean-value width {:?} exceeds twice Lagrange {doubled:?}",
        widths[1]
    );
}

/// Forward and reverse shears retain both independent parameters at the smallest positive cutoff.
#[test]
fn maximum_cutoff_bits_preserve_the_reversible_shear() {
    let mut budget = EnclosureBudget::new(EnclosurePolicy::default());
    let initial = BoxN::new([d(-1, 1, 0), d(-1, 1, -1)]).unwrap();
    let mut state =
        Arc::new(FlowNoiseState::new(d(0, 0, 0), initial.clone(), &mut budget).unwrap());
    for (end, sign) in [(1, 1), (2, -1)] {
        let program = shear(sign, &mut budget)
            .flow_taylor(1, &mut budget)
            .unwrap();
        let report = program.integrate_noise(
            state,
            d(end, end, -2),
            FlowNoiseEvolutionOptions {
                column_cutoff_bits: Some(u32::MAX),
                ..Default::default()
            },
            &mut budget,
        );
        assert!(
            matches!(report.status(), FlowNoiseEvolutionStatus::Completed),
            "{:?}",
            report.status()
        );
        state = report.end_state().unwrap().clone();
        assert_eq!(state.columns().unwrap().len(), 2);
    }
    assert_eq!(state.enclosure(), &initial);
}

/// Both single steps and complete horizons must carry the actual
/// enclosure recipe, including an explicit null for no cutoff.
#[cfg(feature = "serde")]
#[test]
fn replay_requires_explicit_endpoint_controls() {
    use hyperdynamics::field::taylor_flow::noise::FlowNoiseRequest;
    use hypersolve::expression_program::TaylorRemainder;
    /// Remove each control independently to detect silent defaults.
    fn check<T: serde::Serialize + serde::de::DeserializeOwned>(input: &T) -> T {
        let encoded = serde_json::to_value(input).unwrap();
        for key in ["remainder", "round_coefficients", "column_cutoff_bits"] {
            let mut incomplete = encoded.clone();
            incomplete.as_object_mut().unwrap().remove(key).unwrap();
            let Err(err) = serde_json::from_value::<T>(incomplete) else {
                panic!("accepted missing {key}")
            };
            assert!(err.to_string().contains(key), "{err}");
        }
        let restored: T = serde_json::from_value(encoded.clone()).unwrap();
        assert_eq!(serde_json::to_value(&restored).unwrap(), encoded);
        restored
    }
    let restored = check(&FlowNoiseEvolutionOptions::default());
    assert_eq!(restored.remainder, TaylorRemainder::Adaptive);
    assert!(restored.round_coefficients);
    assert_eq!(restored.column_cutoff_bits, Some(16));
    let exact = check(&FlowNoiseEvolutionOptions {
        remainder: TaylorRemainder::Lagrange,
        round_coefficients: false,
        column_cutoff_bits: None,
        ..restored
    });
    assert_eq!(exact.remainder, TaylorRemainder::Lagrange);
    assert!(!exact.round_coefficients);
    assert_eq!(exact.column_cutoff_bits, None);
    check(&FlowNoiseRequest {
        end: d(1, 1, -2),
        candidate: BoxN::new([d(-1, 1, 0)]).unwrap(),
        maximum_noise: exact.maximum_noise,
        remainder: exact.remainder,
        round_coefficients: exact.round_coefficients,
        column_cutoff_bits: exact.column_cutoff_bits,
    });
}
