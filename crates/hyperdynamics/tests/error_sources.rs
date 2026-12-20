//! Verify the public diagnostic chain independently of trajectory success.
//!
//! Direct conversions exercise failure routes that a specific integration
//! strategy can bypass. Check the immediate cause at each layer so that a
//! scalar failure cannot masquerade as a graph refusal with the same name.
#![cfg(feature = "field")]

use hyperdynamics::field::{
    FieldError,
    clock::{ClockError, ClockFailure},
    evolution::EvolutionFailure,
    picard::PicardFailure,
};
use hyperinterval::IntervalError;
use hyperlattice_interval::IntervalLatticeError;
use hypersolve::expression_program::ExpressionError;
use std::error::Error;

/// Require a typed immediate cause and its diagnostic in the outer message.
/// Skipping a layer would lose the context needed to interpret the failure.
fn cause<E: Error + 'static>(error: &dyn Error) -> &E {
    let source = error
        .source()
        .and_then(|e| e.downcast_ref::<E>())
        .unwrap_or_else(|| panic!("expected {} under {error}", std::any::type_name::<E>()));
    assert!(
        error.to_string().contains(&format!("{source:?}")),
        "{error}"
    );
    source
}

/// A local decision has its own diagnostic and no lower-level failure.
fn local(error: &dyn Error, detail: &str) {
    assert!(error.source().is_none(), "{error}");
    assert!(error.to_string().contains(detail), "{error}");
}

/// Distinguish a scalar failure from one wrapped during Cartesian assembly.
fn lattice_refusal() -> IntervalLatticeError {
    IntervalError::WorkExhausted.into()
}

/// Follow both field and Cartesian layers down to the original scalar limit.
fn check_lattice(error: &dyn Error) {
    let field = cause::<FieldError>(error);
    let lattice = cause::<IntervalLatticeError>(field);
    // The Cartesian adapter displays the scalar message, while
    // the dynamics adapters display the nested variant.
    let scalar = lattice
        .source()
        .unwrap()
        .downcast_ref::<IntervalError>()
        .unwrap();
    assert_eq!(scalar, &IntervalError::WorkExhausted);
    assert!(lattice.to_string().contains(&scalar.to_string()));
}

/// Check a direct scalar refusal without an intervening Cartesian operation.
fn check_scalar(error: &dyn Error) {
    let field = cause::<FieldError>(error);
    assert_eq!(cause::<IntervalError>(field), &IntervalError::SizeExhausted);
}

/// Check cancellation at the graph layer, where a fresh token can retry.
fn check_cancelled(error: &dyn Error) {
    let field = cause::<FieldError>(error);
    assert!(matches!(
        cause::<ExpressionError>(field),
        ExpressionError::Cancelled
    ));
}

/// Separate admission, candidate rejection and search limits from a
/// physical clock mapping failure after normalized evolution.
#[test]
fn clock_keeps_step_and_mapping_failures_distinct() {
    local(
        &FieldError::StateCount {
            expected: 2,
            actual: 1,
        },
        "StateCount",
    );
    local(&ClockError::ReversedTime, "ReversedTime");
    local(&PicardFailure::SelfMapNotCertified, "SelfMapNotCertified");
    local(&EvolutionFailure::StepLimit { limit: 17 }, "17");

    let stopped = ClockFailure::Evolution(EvolutionFailure::Step(lattice_refusal().into()));
    let search = cause::<EvolutionFailure>(&stopped);
    check_lattice(cause::<PicardFailure>(search));
    let mapping = ClockFailure::Mapping(IntervalError::WorkExhausted.into());
    let field = cause::<FieldError>(cause::<ClockError>(&mapping));
    assert_eq!(cause::<IntervalError>(field), &IntervalError::WorkExhausted);

    check_cancelled(&ClockError::from(ExpressionError::Cancelled));
    check_scalar(&PicardFailure::from(IntervalError::SizeExhausted));
    check_cancelled(&PicardFailure::from(ExpressionError::Cancelled));
    check_cancelled(&EvolutionFailure::from(ExpressionError::Cancelled));
}

/// Preserve the failed evolution attempt and distinguish it from cover
/// preparation and local subdivision limits.
#[cfg(feature = "reachability")]
#[test]
fn cover_reports_attempt_and_cause() {
    use hyperdynamics::field::reachability::ReachabilityFailure as Failure;
    let failure = Failure::Evolution {
        attempt: 17,
        reason: ExpressionError::Cancelled.into(),
    };
    assert!(failure.to_string().contains("17"));
    check_cancelled(cause::<EvolutionFailure>(&failure));
    check_lattice(cause::<EvolutionFailure>(&Failure::from(lattice_refusal())));
    local(&Failure::DepthLimit { cell: 9, limit: 3 }, "DepthLimit");
}

/// A stopped source and a failed sensitivity evaluation retain different
/// immediate causes even when both terminate at graph cancellation.
#[cfg(feature = "flow-sensitivity")]
#[test]
fn sensitivity_retains_the_source_stage() {
    use hyperdynamics::field::sensitivity::SensitivityError;
    let source = SensitivityError::Source(EvolutionFailure::from(ExpressionError::Cancelled));
    check_cancelled(cause::<EvolutionFailure>(&source));
    let evaluation: SensitivityError = SensitivityError::Field(ExpressionError::Cancelled.into());
    check_cancelled(&evaluation);
}

/// Keep coordinate validation separate from field preparation and
/// preserve failures inside transport and QR windows when enabled.
#[cfg(feature = "coordinates")]
#[test]
fn chart_errors_retain_the_failed_authority() {
    use hyperdynamics::field::coordinates::CoordinateFieldError;
    use hypersolve::expression_program::CoordinateError;
    let chart = CoordinateFieldError::from(CoordinateError::Expression(ExpressionError::Cancelled));
    assert!(matches!(
        cause::<ExpressionError>(cause::<CoordinateError>(&chart)),
        ExpressionError::Cancelled
    ));
    check_cancelled(&CoordinateFieldError::from(FieldError::from(
        ExpressionError::Cancelled,
    )));
    check_lattice(&CoordinateFieldError::from(lattice_refusal()));
    local(&CoordinateFieldError::StateOrder, "StateOrder");
    #[cfg(feature = "coordinate-transition")]
    {
        use hyperdynamics::field::coordinates::CoordinateTransportError as Transport;
        use hypersolve::expression_program::CoordinateTransitionError;
        let mismatch = Transport::Transition(CoordinateTransitionError::SourceMismatch);
        assert!(matches!(
            cause::<CoordinateTransitionError>(&mismatch),
            CoordinateTransitionError::SourceMismatch
        ));
        check_lattice(&Transport::from(lattice_refusal()));
        local(&Transport::InterpretationMismatch, "InterpretationMismatch");
    }
    #[cfg(feature = "qr-coordinates")]
    {
        use hyperdynamics::field::coordinates::QrFieldError;
        use hypersolve::expression_program::QrCoordinateError;
        let qr = QrFieldError::Qr(ExpressionError::Cancelled.into());
        let coordinate = cause::<CoordinateError>(cause::<QrCoordinateError>(&qr));
        assert!(matches!(
            cause::<ExpressionError>(coordinate),
            ExpressionError::Cancelled
        ));
        check_cancelled(&QrFieldError::from(ExpressionError::Cancelled));
    }
}

/// Keep proof failures, missing trajectory coefficients and local
/// truncation limits distinct through the Taylor adapters.
#[cfg(feature = "taylor-flow")]
#[test]
fn taylor_adapters_keep_the_original_failure_stage() {
    use hyperdynamics::field::{
        taylor::FieldTaylorError,
        taylor_flow::{FlowTaylorError as Flow, orders::FlowTaylorOrderError as Order},
    };
    use hypersolve::expression_program::TaylorError;
    local(&FieldTaylorError::EmptyDomain, "EmptyDomain");
    local(&Flow::InconsistentEnclosure, "InconsistentEnclosure");
    local(
        &Order::UnpreparedOrder {
            requested: 5,
            prepared: 3,
        },
        "UnpreparedOrder",
    );
    let order = Order::from(ExpressionError::WorkExhausted);
    assert!(matches!(
        cause::<ExpressionError>(&order),
        ExpressionError::WorkExhausted
    ));
    let analytic = Flow::Analytic(FieldTaylorError::from(TaylorError::NonPointCenter {
        slot: 4,
    }));
    assert!(matches!(
        cause::<TaylorError>(cause::<FieldTaylorError>(&analytic)),
        TaylorError::NonPointCenter { slot: 4 }
    ));
    let coefficient = Flow::Coefficient(TaylorError::DegreeOverflow);
    assert!(matches!(
        cause::<TaylorError>(&coefficient),
        TaylorError::DegreeOverflow
    ));
    check_cancelled(&FieldTaylorError::from(FieldError::from(
        ExpressionError::Cancelled,
    )));
    check_lattice(&Flow::from(lattice_refusal()));
    check_scalar(&Flow::from(IntervalError::SizeExhausted));
    check_cancelled(&Flow::from(FieldError::from(ExpressionError::Cancelled)));
    check_cancelled(cause::<PicardFailure>(&Flow::Picard(
        ExpressionError::Cancelled.into(),
    )));
    #[cfg(feature = "taylor-evolution")]
    {
        use hyperdynamics::field::taylor_flow::evolution::FlowTaylorEvolutionFailure as Failure;
        check_cancelled(cause::<EvolutionFailure>(&Failure::from(
            ExpressionError::Cancelled,
        )));
        assert!(matches!(
            cause::<Flow>(&Failure::Taylor(analytic)),
            Flow::Analytic(_)
        ));
    }
    #[cfg(feature = "adaptive-taylor")]
    {
        use hyperdynamics::field::taylor_flow::adaptive::AdaptiveTaylorFailure as Failure;
        check_cancelled(cause::<EvolutionFailure>(&Failure::from(
            ExpressionError::Cancelled,
        )));
        assert!(matches!(
            cause::<Flow>(&Failure::from(coefficient)),
            Flow::Coefficient(_)
        ));
        local(&Failure::InvalidOrderRange, "InvalidOrderRange");
    }
}

/// Correlated noise can fail during model construction, composition,
/// coefficient generation or the preceding native search.
#[cfg(feature = "flow-noise")]
#[test]
fn noise_composition_keeps_model_and_search_causes() {
    use hyperdynamics::field::taylor_flow::{FlowTaylorError, noise::FlowNoiseError as Noise};
    use hypersolve::expression_program::{CompositionError, TaylorAffineError, TaylorError};
    local(&Noise::NonPointTime, "NonPointTime");
    check_cancelled(&Noise::from(ExpressionError::Cancelled));
    check_lattice(&Noise::from(lattice_refusal()));
    check_scalar(&Noise::from(IntervalError::SizeExhausted));
    check_cancelled(&Noise::from(FieldError::from(ExpressionError::Cancelled)));
    check_cancelled(cause::<FlowTaylorError>(&Noise::Flow(
        ExpressionError::Cancelled.into(),
    )));
    let composition = Noise::from(CompositionError::InvalidInput {
        binding: 2,
        output: 7,
    });
    assert!(matches!(
        cause::<CompositionError>(&composition),
        CompositionError::InvalidInput {
            binding: 2,
            output: 7
        }
    ));
    let affine = Noise::from(TaylorAffineError::RowWidth {
        row: 2,
        expected: 4,
        actual: 3,
    });
    assert!(matches!(
        cause::<TaylorAffineError>(&affine),
        TaylorAffineError::RowWidth {
            row: 2,
            expected: 4,
            actual: 3
        }
    ));
    let model = Noise::from(TaylorError::DegreeOverflow);
    assert!(matches!(
        cause::<TaylorError>(&model),
        TaylorError::DegreeOverflow
    ));
    #[cfg(feature = "flow-noise-evolution")]
    {
        use hyperdynamics::field::taylor_flow::noise::evolution::FlowNoiseEvolutionFailure as Failure;
        check_cancelled(cause::<EvolutionFailure>(&Failure::from(
            ExpressionError::Cancelled,
        )));
        check_lattice(cause::<EvolutionFailure>(&Failure::from(lattice_refusal())));
        check_scalar(cause::<EvolutionFailure>(&Failure::from(
            IntervalError::SizeExhausted,
        )));
        let failure = Failure::from(composition);
        assert!(matches!(
            cause::<CompositionError>(cause::<Noise>(&failure)),
            CompositionError::InvalidInput {
                binding: 2,
                output: 7
            }
        ));
    }
}

/// Each QR window distinguishes native search, transport, chart
/// construction, QR preparation and both Taylor stages.
#[cfg(feature = "qr-evolution")]
#[test]
fn qr_windows_keep_the_stage_and_the_underlying_cause() {
    use hyperdynamics::field::{
        coordinates::{
            CoordinateFieldError, CoordinateTransportError, QrFieldError,
            qr_evolution::QrEvolutionFailure as Failure,
        },
        taylor_flow::{FlowTaylorError, evolution::FlowTaylorEvolutionFailure},
    };
    local(&Failure::InvalidWindow, "InvalidWindow");
    check_lattice(cause::<EvolutionFailure>(&Failure::from(lattice_refusal())));
    check_cancelled(cause::<QrFieldError>(&Failure::Qr(
        ExpressionError::Cancelled.into(),
    )));
    check_lattice(cause::<CoordinateTransportError>(&Failure::Transport(
        lattice_refusal().into(),
    )));
    check_cancelled(cause::<CoordinateFieldError>(&Failure::Coordinate(
        ExpressionError::Cancelled.into(),
    )));
    check_cancelled(cause::<FlowTaylorError>(&Failure::Taylor(
        ExpressionError::Cancelled.into(),
    )));
    let stopped = Failure::Flow(ExpressionError::Cancelled.into());
    check_cancelled(cause::<EvolutionFailure>(
        cause::<FlowTaylorEvolutionFailure>(&stopped),
    ));
}

/// A failed candidate coordinate is a direct arithmetic failure. A failed
/// field during proposal preparation retains the native field layer.
#[cfg(feature = "rk-proposal")]
#[test]
fn rk_preparation_distinguishes_coordinate_and_field_failures() {
    use hyperdynamics::field::proposal::Rk4Error;
    check_lattice(&Rk4Error::from(lattice_refusal()));
    check_cancelled(&Rk4Error::from(ExpressionError::Cancelled));
    let candidate = Rk4Error::Candidate {
        coordinate: 3,
        source: IntervalError::Overflow,
    };
    assert_eq!(cause::<IntervalError>(&candidate), &IntervalError::Overflow);
    assert!(candidate.to_string().contains("3"));
    local(&Rk4Error::InvalidPadding, "InvalidPadding");
}
