//! Device lowering, exact endpoint histories, event replay and bounded nonlinear residuals.

use std::cmp::Ordering;
use std::collections::BTreeMap;

use hypercircuit::{
    AdapterKind, BehaviorContext, BehaviorError, BehaviorRuntime, Circuit, CircuitEvent,
    CircuitEventAgenda, CircuitEventCause, CircuitEventHandler, CircuitEventKind,
    CircuitEventPhase, CircuitEventRequest, CircuitEventTarget, CircuitId, CircuitInstance,
    CircuitInstanceId, CircuitParameter, ComponentId, DeviceModel, DeviceModelId, DeviceModelKind,
    DevicePin, DiodeNewtonPolicy, ExactBreakpointSchedule, LogicValue, MnaUnknown, Net, NetId,
    PinBinding, PinElectricalKind, PinRef, Real, SourceStimulus, SourceWaveform,
    SourceWaveformPoint, TransientAdaptation, TransientPolicy, TransientRunError,
    TransientRunPolicy, TransientRunStatus, TransientSession, TransientSessionStatus,
    TransientStepDecisionKind,
};
use hyperlimit::compare_reals;

/// Require a decided strict comparison before checking an error or voltage bound.
fn real_order(left: &Real, right: &Real) -> Ordering {
    compare_reals(left, right, hyperlimit::PredicatePolicy::STRICT)
        .value()
        .expect("test comparison must be decided by the centralized predicate policy")
}

/// Attach an integer model value and its unit to the simulation fixture.
fn parameter(name: &str, value: i64, unit: &str) -> CircuitParameter {
    CircuitParameter {
        name: name.into(),
        value: Real::from(value),
        unit: unit.into(),
        source: "simulation-test".into(),
    }
}

/// Declare the two required passive terminals used by all fixture devices.
fn pins() -> Vec<DevicePin> {
    vec![
        DevicePin {
            pin: PinRef::new("+").unwrap(),
            kind: PinElectricalKind::Passive,
            optional: false,
        },
        DevicePin {
            pin: PinRef::new("-").unwrap(),
            kind: PinElectricalKind::Passive,
            optional: false,
        },
    ]
}

/// Connect the positive terminal to the output and the negative terminal to ground.
fn instance(
    id: &str,
    model: &str,
    output: &NetId,
    ground: &NetId,
    parameters: Vec<CircuitParameter>,
) -> CircuitInstance {
    CircuitInstance {
        id: CircuitInstanceId::new(id).unwrap(),
        component: ComponentId::new(id).unwrap(),
        part: None,
        model: DeviceModelId::new(model).unwrap(),
        pins: vec![
            PinBinding {
                pin: PinRef::new("+").unwrap(),
                net: output.clone(),
            },
            PinBinding {
                pin: PinRef::new("-").unwrap(),
                net: ground.clone(),
            },
        ],
        parameters,
    }
}

/// Drive a unit capacitor with a unit current into OUT or a unit inductor with a unit voltage.
fn reactive_fixture(kind: DeviceModelKind, policy: TransientPolicy) -> Circuit {
    let output = NetId::new("OUT").unwrap();
    let ground = NetId::new("GND").unwrap();
    let source_kind = if matches!(kind, DeviceModelKind::Capacitor) {
        DeviceModelKind::CurrentSource
    } else {
        DeviceModelKind::VoltageSource
    };
    let source_parameter = if matches!(kind, DeviceModelKind::Capacitor) {
        "current"
    } else {
        "voltage"
    };
    let reactive_parameter = if matches!(kind, DeviceModelKind::Capacitor) {
        "capacitance"
    } else {
        "inductance"
    };
    let mut source = instance(
        "S1",
        "source",
        &output,
        &ground,
        vec![parameter(source_parameter, 1, "source-unit")],
    );
    if matches!(kind, DeviceModelKind::Capacitor) {
        source.pins[0].net = ground.clone();
        source.pins[1].net = output.clone();
    }
    Circuit::new(
        CircuitId::new("reactive-step").unwrap(),
        policy,
        AdapterKind::TransientDae,
    )
    .with_net(Net {
        id: ground.clone(),
        is_ground: true,
    })
    .with_net(Net {
        id: output.clone(),
        is_ground: false,
    })
    .with_device_model(DeviceModel {
        id: DeviceModelId::new("source").unwrap(),
        kind: source_kind,
        pins: pins(),
        parameters: Vec::new(),
    })
    .with_device_model(DeviceModel {
        id: DeviceModelId::new("reactive").unwrap(),
        kind,
        pins: pins(),
        parameters: vec![parameter(reactive_parameter, 1, "reactive-unit")],
    })
    .with_instance(source)
    .with_instance(instance("X1", "reactive", &output, &ground, Vec::new()))
}

/// Check that the two-ohm instance supersedes the ten-ohm model, including signed source current.
#[test]
fn retained_device_models_lower_solve_and_replay_without_manual_stamps() {
    let output = NetId::new("OUT").unwrap();
    let ground = NetId::new("GND").unwrap();
    let circuit = Circuit::new(
        CircuitId::new("device-lowering").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
    .with_net(Net {
        id: ground.clone(),
        is_ground: true,
    })
    .with_net(Net {
        id: output.clone(),
        is_ground: false,
    })
    .with_device_model(DeviceModel {
        id: DeviceModelId::new("resistor").unwrap(),
        kind: DeviceModelKind::Resistor,
        pins: pins(),
        parameters: vec![parameter("resistance", 10, "ohm")],
    })
    .with_device_model(DeviceModel {
        id: DeviceModelId::new("voltage-source").unwrap(),
        kind: DeviceModelKind::VoltageSource,
        pins: pins(),
        parameters: vec![parameter("voltage", 5, "V")],
    })
    .with_instance(instance(
        "R1",
        "resistor",
        &output,
        &ground,
        vec![parameter("resistance", 2, "ohm")],
    ))
    .with_instance(instance(
        "V1",
        "voltage-source",
        &output,
        &ground,
        Vec::new(),
    ));

    let lowered = circuit.lower_linear_devices();
    assert!(lowered.is_complete());
    assert_eq!(lowered.stamps.len(), 2);
    let solution = circuit
        .linear_mna_from_devices()
        .unwrap()
        .solve_exact()
        .unwrap();
    assert_eq!(solution.candidate[0], Real::from(5));
    assert_eq!(
        solution.candidate[1],
        (Real::from(-5) / Real::from(2)).unwrap()
    );
    assert!(solution.replay.accepted);
}

/// Each unit backward Euler step adds one volt at constant current.
#[test]
fn backward_euler_capacitor_steps_replay_and_carry_exact_history() {
    let circuit = reactive_fixture(
        DeviceModelKind::Capacitor,
        TransientPolicy::GearBdf { order: 1 },
    );
    let first = circuit
        .transient_step(Real::one(), &Default::default())
        .unwrap();
    assert!(first.solution.replay.accepted);
    let first_state = &first.next_history.reactive[&ComponentId::new("X1").unwrap()];
    assert_eq!(first_state.voltage, Real::one());
    assert_eq!(first_state.current, Real::one());

    let second = circuit
        .transient_step(Real::one(), &first.next_history)
        .unwrap();
    assert!(second.solution.replay.accepted);
    let second_state = &second.next_history.reactive[&ComponentId::new("X1").unwrap()];
    assert_eq!(second_state.voltage, Real::from(2));
    assert_eq!(second_state.current, Real::one());
}

/// Starting from zero history, the first interval contributes half the steady voltage increment.
#[test]
fn trapezoidal_capacitor_uses_voltage_and_current_history() {
    let circuit = reactive_fixture(DeviceModelKind::Capacitor, TransientPolicy::Trapezoidal);
    let first = circuit
        .transient_step(Real::one(), &Default::default())
        .unwrap();
    let half = (Real::one() / Real::from(2)).unwrap();
    assert_eq!(
        first.next_history.reactive[&ComponentId::new("X1").unwrap()].voltage,
        half
    );
    let second = circuit
        .transient_step(Real::one(), &first.next_history)
        .unwrap();
    assert_eq!(
        second.next_history.reactive[&ComponentId::new("X1").unwrap()].voltage,
        (Real::from(3) / Real::from(2)).unwrap()
    );
}

/// Each unit voltage step adds one ampere to the inductor history.
#[test]
fn backward_euler_inductor_integrates_exact_current() {
    let circuit = reactive_fixture(
        DeviceModelKind::Inductor,
        TransientPolicy::GearBdf { order: 1 },
    );
    let first = circuit
        .transient_step(Real::one(), &Default::default())
        .unwrap();
    let state = &first.next_history.reactive[&ComponentId::new("X1").unwrap()];
    assert_eq!(state.voltage, Real::one());
    assert_eq!(state.current, Real::one());
    let second = circuit
        .transient_step(Real::one(), &first.next_history)
        .unwrap();
    assert_eq!(
        second.next_history.reactive[&ComponentId::new("X1").unwrap()].current,
        Real::from(2)
    );
}

/// Compare all three accepted endpoint voltages with the retained reactive history.
#[test]
fn fixed_transient_run_emits_exact_time_ordered_waveforms() {
    let circuit = reactive_fixture(
        DeviceModelKind::Capacitor,
        TransientPolicy::GearBdf { order: 1 },
    );
    let report = circuit
        .transient_run(
            &TransientRunPolicy {
                start_time: Real::zero(),
                stop_time: Real::from(3),
                initial_timestep: Real::one(),
                minimum_timestep: Real::one(),
                maximum_timestep: Real::one(),
                maximum_accepted_steps: 3,
                maximum_rejected_steps: 1,
                adaptation: TransientAdaptation::Fixed,
            },
            Default::default(),
        )
        .unwrap();
    assert_eq!(report.status, TransientRunStatus::Complete);
    assert_eq!(report.samples.len(), 3);
    assert_eq!(
        report
            .samples
            .iter()
            .map(|sample| sample.time.clone())
            .collect::<Vec<_>>(),
        vec![Real::one(), Real::from(2), Real::from(3)]
    );
    assert!(report.decisions.iter().all(|decision| {
        decision.kind == TransientStepDecisionKind::Accepted
            && decision.maximum_error_ratio.is_none()
    }));
    let waveform = report
        .unknown_waveform(&MnaUnknown::NetVoltage(NetId::new("OUT").unwrap()))
        .unwrap();
    assert_eq!(
        waveform
            .iter()
            .map(|(_, value)| value.clone())
            .collect::<Vec<_>>(),
        vec![Real::one(), Real::from(2), Real::from(3)]
    );
    assert_eq!(
        report
            .reactive_voltage_waveform(&ComponentId::new("X1").unwrap())
            .unwrap(),
        waveform
    );
}

/// Require rejection before convergence, bounded accepted ratios and a final sample at one.
#[test]
fn adaptive_transient_run_rejects_then_refines_to_the_exact_stop_time() {
    let circuit = reactive_fixture(DeviceModelKind::Capacitor, TransientPolicy::Trapezoidal);
    let report = circuit
        .transient_run(
            &TransientRunPolicy {
                start_time: Real::zero(),
                stop_time: Real::one(),
                initial_timestep: Real::one(),
                minimum_timestep: (Real::one() / Real::from(16)).unwrap(),
                maximum_timestep: Real::one(),
                maximum_accepted_steps: 32,
                maximum_rejected_steps: 8,
                adaptation: TransientAdaptation::StepDoubling {
                    absolute_tolerance: (Real::one() / Real::from(10)).unwrap(),
                    relative_tolerance: Real::zero(),
                    shrink_factor: (Real::one() / Real::from(2)).unwrap(),
                    growth_factor: Real::from(2),
                },
            },
            Default::default(),
        )
        .unwrap();
    assert_eq!(report.status, TransientRunStatus::Complete);
    assert!(
        report
            .decisions
            .iter()
            .any(|decision| decision.kind == TransientStepDecisionKind::Rejected)
    );
    assert!(
        report
            .decisions
            .iter()
            .filter(|decision| decision.kind == TransientStepDecisionKind::Accepted)
            .all(|decision| {
                decision.maximum_error_ratio.as_ref().is_some_and(|ratio| {
                    matches!(
                        real_order(ratio, &Real::one()),
                        Ordering::Less | Ordering::Equal
                    )
                })
            })
    );
    assert_eq!(report.samples.last().unwrap().time, Real::one());
    assert_eq!(
        report.final_history.reactive,
        report.samples.last().unwrap().reactive
    );
}

/// Distinguish the accepted-step cap with retained samples from a minimum-step refusal.
#[test]
fn transient_run_returns_audited_limits_instead_of_partial_success() {
    let circuit = reactive_fixture(
        DeviceModelKind::Inductor,
        TransientPolicy::GearBdf { order: 1 },
    );
    let limited = circuit
        .transient_run(
            &TransientRunPolicy {
                start_time: Real::zero(),
                stop_time: Real::from(10),
                initial_timestep: Real::one(),
                minimum_timestep: Real::one(),
                maximum_timestep: Real::one(),
                maximum_accepted_steps: 2,
                maximum_rejected_steps: 1,
                adaptation: TransientAdaptation::Fixed,
            },
            Default::default(),
        )
        .unwrap();
    assert_eq!(limited.status, TransientRunStatus::AcceptedStepLimit);
    assert_eq!(limited.samples.len(), 2);
    assert_eq!(limited.samples.last().unwrap().time, Real::from(2));

    let minimum = reactive_fixture(DeviceModelKind::Capacitor, TransientPolicy::Trapezoidal)
        .transient_run(
            &TransientRunPolicy {
                start_time: Real::zero(),
                stop_time: Real::one(),
                initial_timestep: Real::one(),
                minimum_timestep: (Real::one() / Real::from(2)).unwrap(),
                maximum_timestep: Real::one(),
                maximum_accepted_steps: 10,
                maximum_rejected_steps: 10,
                adaptation: TransientAdaptation::StepDoubling {
                    absolute_tolerance: (Real::one() / Real::from(1_000)).unwrap(),
                    relative_tolerance: Real::zero(),
                    shrink_factor: (Real::one() / Real::from(2)).unwrap(),
                    growth_factor: Real::from(2),
                },
            },
            Default::default(),
        )
        .unwrap();
    assert_eq!(minimum.status, TransientRunStatus::MinimumTimestep);
    assert!(minimum.samples.is_empty());
    assert_eq!(minimum.decisions.len(), 2);
}

/// An empty forward interval fails before a reactive history can be advanced.
#[test]
fn transient_run_rejects_invalid_time_policy_before_stepping() {
    let circuit = reactive_fixture(
        DeviceModelKind::Capacitor,
        TransientPolicy::GearBdf { order: 1 },
    );
    let result = circuit.transient_run(
        &TransientRunPolicy {
            stop_time: Real::zero(),
            ..TransientRunPolicy::default()
        },
        Default::default(),
    );
    assert_eq!(result, Err(TransientRunError::InvalidPolicy));
}

/// Check the step at its transition and constant extrapolation on both sides of a ramp.
#[test]
fn source_waveforms_evaluate_steps_and_exact_linear_interpolation() {
    let step = SourceWaveform::Step {
        initial: Real::from(-1),
        final_value: Real::from(3),
        at: Real::from(2),
    };
    assert_eq!(step.value_at(&Real::one()).unwrap(), Real::from(-1));
    assert_eq!(step.value_at(&Real::from(2)).unwrap(), Real::from(3));

    let ramp = SourceWaveform::PiecewiseLinear {
        points: vec![
            SourceWaveformPoint {
                time: Real::zero(),
                value: Real::zero(),
            },
            SourceWaveformPoint {
                time: Real::from(2),
                value: Real::from(4),
            },
            SourceWaveformPoint {
                time: Real::from(3),
                value: Real::one(),
            },
        ],
    };
    assert_eq!(ramp.value_at(&Real::from(-1)).unwrap(), Real::zero());
    assert_eq!(ramp.value_at(&Real::one()).unwrap(), Real::from(2));
    assert_eq!(ramp.value_at(&Real::from(4)).unwrap(), Real::one());
}

/// Check exact edge times, linear ramps and the first repeated rising edge.
#[test]
fn pulse_waveforms_repeat_with_exact_phase_values_and_breakpoints() {
    let pulse = SourceWaveform::Pulse {
        low_value: Real::zero(),
        high_value: Real::from(4),
        delay: Real::one(),
        rise_time: Real::from(2),
        high_time: Real::one(),
        fall_time: Real::from(2),
        period: Real::from(7),
    };
    for (time, expected) in [
        (0, Real::zero()),
        (1, Real::zero()),
        (2, Real::from(2)),
        (3, Real::from(4)),
        (4, Real::from(4)),
        (5, Real::from(2)),
        (6, Real::zero()),
        (8, Real::zero()),
        (9, Real::from(2)),
    ] {
        assert_eq!(pulse.value_at(&Real::from(time)).unwrap(), expected);
    }
    for (time, expected) in [(0, 1), (1, 3), (3, 4), (4, 6), (6, 8), (8, 10)] {
        assert_eq!(
            pulse.next_breakpoint_after(&Real::from(time)).unwrap(),
            Some(Real::from(expected))
        );
    }
}

/// Check quarter-cycle sine values, both exponential contributions and the delay endpoints.
#[test]
fn analytic_waveforms_evaluate_exact_sine_and_exponential_laws() {
    let sine = SourceWaveform::Sine {
        offset: Real::from(2),
        amplitude: Real::from(3),
        frequency: (Real::one() / Real::from(4)).unwrap(),
        delay: Real::one(),
        damping: Real::zero(),
        phase_degrees: Real::zero(),
    };
    assert_eq!(sine.value_at(&Real::zero()).unwrap(), Real::from(2));
    assert_eq!(sine.value_at(&Real::one()).unwrap(), Real::from(2));
    assert_eq!(sine.value_at(&Real::from(2)).unwrap(), Real::from(5));
    assert_eq!(sine.value_at(&Real::from(3)).unwrap(), Real::from(2));
    assert_eq!(sine.value_at(&Real::from(4)).unwrap(), Real::from(-1));
    assert_eq!(
        sine.next_breakpoint_after(&Real::zero()).unwrap(),
        Some(Real::one())
    );
    assert_eq!(sine.next_breakpoint_after(&Real::one()).unwrap(), None);

    let exponential = SourceWaveform::Exponential {
        initial: Real::one(),
        pulsed: Real::from(5),
        rise_delay: Real::one(),
        rise_time_constant: Real::one(),
        fall_delay: Real::from(3),
        fall_time_constant: Real::one(),
    };
    let transition = |elapsed: i64| Real::one() - (-Real::from(elapsed)).exp().unwrap();
    assert_eq!(
        exponential.value_at(&Real::from(2)).unwrap(),
        Real::one() + Real::from(4) * transition(1)
    );
    assert_eq!(
        exponential.value_at(&Real::from(3)).unwrap(),
        Real::one() + Real::from(4) * transition(2)
    );
    assert_eq!(
        exponential.value_at(&Real::from(4)).unwrap(),
        Real::one() + Real::from(4) * transition(3) - Real::from(4) * transition(1)
    );
    assert_eq!(
        exponential.next_breakpoint_after(&Real::zero()).unwrap(),
        Some(Real::one())
    );
    assert_eq!(
        exponential.next_breakpoint_after(&Real::one()).unwrap(),
        Some(Real::from(3))
    );
    assert_eq!(
        exponential.next_breakpoint_after(&Real::from(3)).unwrap(),
        None
    );
}

/// Replace the scalar current with a ramp to two followed by a constant segment.
fn driven_capacitor() -> Circuit {
    let mut circuit = reactive_fixture(
        DeviceModelKind::Capacitor,
        TransientPolicy::GearBdf { order: 1 },
    );
    circuit
        .instances
        .iter_mut()
        .find(|instance| instance.component.as_str() == "S1")
        .unwrap()
        .parameters
        .clear();
    circuit.with_source_stimulus(SourceStimulus {
        component: ComponentId::new("S1").unwrap(),
        waveform: SourceWaveform::PiecewiseLinear {
            points: vec![
                SourceWaveformPoint {
                    time: Real::zero(),
                    value: Real::zero(),
                },
                SourceWaveformPoint {
                    time: Real::from(2),
                    value: Real::from(2),
                },
                SourceWaveformPoint {
                    time: Real::from(3),
                    value: Real::from(2),
                },
            ],
        },
    })
}

/// Require the evaluated source to appear in both the value map and the emitted stamp.
#[test]
fn time_aware_lowering_overrides_scalar_source_parameters_with_audited_values() {
    let source = ComponentId::new("S1").unwrap();
    let mut circuit = driven_capacitor();
    let lowered = circuit.lower_linear_devices_at(&Real::one());
    assert!(lowered.is_complete());
    assert_eq!(lowered.source_values[&source], Real::one());
    assert!(lowered.stamps.iter().any(|stamp| matches!(
        stamp,
        hypercircuit::LinearStamp::CurrentSource {
            component,
            current,
            ..
        } if component == &source && current == &Real::one()
    )));
    // The original fixture omits the scalar entirely. Also provide a
    // contradictory scalar to exercise precedence over a present value.
    circuit
        .instances
        .iter_mut()
        .find(|instance| instance.component == source)
        .unwrap()
        .parameters
        .push(parameter("current", 7, "ampere"));
    let with_scalar = circuit.lower_linear_devices_at(&Real::one());
    assert!(with_scalar.is_complete());
    assert_eq!(with_scalar.source_values, lowered.source_values);
    assert_eq!(with_scalar.stamps, lowered.stamps);
}

/// Verify the sampled currents and the three accumulated backward Euler voltages.
#[test]
fn driven_transient_run_retains_source_and_response_waveforms() {
    let circuit = driven_capacitor();
    let report = circuit
        .transient_run(
            &TransientRunPolicy {
                start_time: Real::zero(),
                stop_time: Real::from(3),
                initial_timestep: Real::one(),
                minimum_timestep: Real::one(),
                maximum_timestep: Real::one(),
                maximum_accepted_steps: 3,
                maximum_rejected_steps: 1,
                adaptation: TransientAdaptation::Fixed,
            },
            Default::default(),
        )
        .unwrap();
    assert_eq!(report.status, TransientRunStatus::Complete);
    let source = report
        .source_waveform(&ComponentId::new("S1").unwrap())
        .unwrap();
    assert_eq!(
        source
            .iter()
            .map(|(_, value)| value.clone())
            .collect::<Vec<_>>(),
        vec![Real::one(), Real::from(2), Real::from(2)]
    );
    assert_eq!(
        report
            .unknown_waveform(&MnaUnknown::NetVoltage(NetId::new("OUT").unwrap()))
            .unwrap()
            .iter()
            .map(|(_, value)| value.clone())
            .collect::<Vec<_>>(),
        vec![Real::one(), Real::from(3), Real::from(5)]
    );
}

/// Check exact source replacement, delivery and audit fingerprint
/// stability after a consumer asks for a cached numeric time projection.
#[test]
fn incremental_session_honors_event_breakpoints_and_applies_source_overrides() {
    let half = (Real::one() / Real::from(2)).unwrap();
    let mut agenda = CircuitEventAgenda::new(Real::zero());
    agenda
        .schedule(CircuitEventRequest {
            time: half.clone(),
            phase: CircuitEventPhase::Stimulus,
            source: Some(CircuitEventTarget::External("testbench".into())),
            target: CircuitEventTarget::Component(ComponentId::new("S1").unwrap()),
            kind: CircuitEventKind::SourceOverride {
                value: Real::from(5),
            },
            cause: CircuitEventCause::Authored {
                provenance: "session-test".into(),
            },
        })
        .unwrap();
    let policy = TransientRunPolicy {
        start_time: Real::zero(),
        stop_time: Real::from(2),
        initial_timestep: Real::one(),
        minimum_timestep: half.clone(),
        maximum_timestep: Real::one(),
        maximum_accepted_steps: 10,
        maximum_rejected_steps: 1,
        adaptation: TransientAdaptation::Fixed,
    };
    let mut session =
        TransientSession::new(&driven_capacitor(), policy, Default::default(), agenda).unwrap();

    let first = session.step().unwrap();
    assert_eq!(first.sample.unwrap().time, half);
    assert_eq!(first.events.len(), 1);
    assert!(matches!(
        first.applications.as_slice(),
        [hypercircuit::CircuitEventApplication::SourceOverride { component, value }]
            if component.as_str() == "S1" && value == &Real::from(5)
    ));

    session.step_until(Real::from(2)).unwrap();
    assert_eq!(session.status(), TransientSessionStatus::Complete);
    assert_eq!(session.report().samples.last().unwrap().time, Real::from(2));
    assert_eq!(session.delivered_events().len(), 1);
    let fingerprint = session.audit_report().fingerprint;
    assert_eq!(
        fingerprint.algorithm,
        "hypercircuit-session-fnv1a64-pair-v2"
    );
    assert_eq!(session.delivered_events()[0].time.to_f64_lossy(), Some(0.5));
    assert_eq!(session.audit_report().fingerprint, fingerprint);
}

/// Reflect a source callback onto OUT at the same exact time.
struct EchoBehavior;

impl CircuitEventHandler for EchoBehavior {
    /// Drive OUT high in the post-solve phase and propagate scheduling errors.
    fn on_event(
        &mut self,
        event: &CircuitEvent,
        context: &mut BehaviorContext<'_>,
    ) -> Result<(), BehaviorError> {
        context.emit_at(
            event.time.clone(),
            CircuitEventPhase::PostSolve,
            CircuitEventTarget::Net(NetId::new("OUT").unwrap()),
            CircuitEventKind::DigitalTransition {
                value: LogicValue::High,
            },
        )?;
        Ok(())
    }
}

/// A callback emits a causally linked post-solve event before an authored observation.
#[test]
fn session_callbacks_emit_auditable_same_time_followups() {
    let target = CircuitEventTarget::Component(ComponentId::new("S1").unwrap());
    let mut agenda = CircuitEventAgenda::new(Real::zero());
    agenda
        .schedule(CircuitEventRequest {
            time: Real::zero(),
            phase: CircuitEventPhase::Stimulus,
            source: None,
            target: target.clone(),
            kind: CircuitEventKind::SourceOverride {
                value: Real::from(4),
            },
            cause: CircuitEventCause::Authored {
                provenance: "callback-test".into(),
            },
        })
        .unwrap();
    agenda
        .schedule(CircuitEventRequest {
            time: Real::zero(),
            phase: CircuitEventPhase::Observation,
            source: None,
            target: CircuitEventTarget::Net(NetId::new("OUT").unwrap()),
            kind: CircuitEventKind::Timer {
                key: "authored-observation".into(),
            },
            cause: CircuitEventCause::Authored {
                provenance: "callback-test".into(),
            },
        })
        .unwrap();
    let mut runtime = BehaviorRuntime::new();
    runtime.register(target, EchoBehavior);
    let mut session = TransientSession::new(
        &driven_capacitor(),
        TransientRunPolicy {
            stop_time: Real::one(),
            initial_timestep: Real::one(),
            minimum_timestep: Real::one(),
            maximum_timestep: Real::one(),
            maximum_accepted_steps: 2,
            maximum_rejected_steps: 1,
            adaptation: TransientAdaptation::Fixed,
            ..TransientRunPolicy::default()
        },
        Default::default(),
        agenda,
    )
    .unwrap();

    let delta = session.step_with_runtime(&mut runtime, 8).unwrap();
    assert_eq!(delta.events.len(), 3);
    assert_eq!(
        delta.events[1].cause,
        CircuitEventCause::Event(delta.events[0].id)
    );
    assert_eq!(delta.events[1].phase, CircuitEventPhase::PostSolve);
    assert_eq!(delta.events[2].phase, CircuitEventPhase::Observation);
    session.step().unwrap();
    let audit = session.audit_report();
    assert_eq!(audit.event_counters.delivered, 3);
    assert_eq!(audit.certification().status, "certified");
    assert_eq!(audit.fingerprint.value.len(), 32);
}

/// An external half-step breakpoint truncates the first proposed unit interval.
#[test]
fn session_honors_named_external_breakpoint_schedules() {
    let half = (Real::one() / Real::from(2)).unwrap();
    let mut session = TransientSession::new(
        &driven_capacitor(),
        TransientRunPolicy {
            stop_time: Real::one(),
            initial_timestep: Real::one(),
            minimum_timestep: half.clone(),
            maximum_timestep: Real::one(),
            maximum_accepted_steps: 4,
            maximum_rejected_steps: 1,
            adaptation: TransientAdaptation::Fixed,
            ..TransientRunPolicy::default()
        },
        Default::default(),
        CircuitEventAgenda::new(Real::zero()),
    )
    .unwrap();
    session.add_breakpoint_schedule(
        ExactBreakpointSchedule::new("protection:fuse", vec![half.clone()]).unwrap(),
    );
    assert_eq!(session.step().unwrap().sample.unwrap().time, half);
    assert_eq!(session.audit_report().breakpoint_schedules.len(), 1);
}

/// A long proposed step must still sample each instantaneous rise and fall.
#[test]
fn transient_run_lands_on_every_periodic_source_event() {
    let mut circuit = driven_capacitor();
    circuit.source_stimuli[0].waveform = SourceWaveform::Pulse {
        low_value: Real::zero(),
        high_value: Real::one(),
        delay: Real::one(),
        rise_time: Real::zero(),
        high_time: Real::one(),
        fall_time: Real::zero(),
        period: Real::from(4),
    };
    let report = circuit
        .transient_run(
            &TransientRunPolicy {
                start_time: Real::zero(),
                stop_time: Real::from(10),
                initial_timestep: Real::from(10),
                minimum_timestep: Real::one(),
                maximum_timestep: Real::from(10),
                maximum_accepted_steps: 10,
                maximum_rejected_steps: 1,
                adaptation: TransientAdaptation::Fixed,
            },
            Default::default(),
        )
        .unwrap();
    assert_eq!(report.status, TransientRunStatus::Complete);
    assert_eq!(
        report
            .source_waveform(&ComponentId::new("S1").unwrap())
            .unwrap(),
        vec![
            (Real::one(), Real::one()),
            (Real::from(2), Real::zero()),
            (Real::from(5), Real::one()),
            (Real::from(6), Real::zero()),
            (Real::from(9), Real::one()),
            (Real::from(10), Real::zero()),
        ]
    );
}

/// Force endpoints at both exponential delays and the exact stop time.
#[test]
fn analytic_source_delays_drive_the_exact_transient_endpoint_grid() {
    let mut circuit = driven_capacitor();
    let waveform = SourceWaveform::Exponential {
        initial: Real::zero(),
        pulsed: Real::one(),
        rise_delay: Real::one(),
        rise_time_constant: Real::one(),
        fall_delay: Real::from(3),
        fall_time_constant: Real::one(),
    };
    circuit.source_stimuli[0].waveform = waveform.clone();
    let report = circuit
        .transient_run(
            &TransientRunPolicy {
                start_time: Real::zero(),
                stop_time: Real::from(5),
                initial_timestep: Real::from(5),
                minimum_timestep: Real::one(),
                maximum_timestep: Real::from(5),
                maximum_accepted_steps: 3,
                maximum_rejected_steps: 1,
                adaptation: TransientAdaptation::Fixed,
            },
            Default::default(),
        )
        .unwrap();
    assert_eq!(report.status, TransientRunStatus::Complete);
    let source = report
        .source_waveform(&ComponentId::new("S1").unwrap())
        .unwrap();
    assert_eq!(
        source
            .iter()
            .map(|(time, _)| time.clone())
            .collect::<Vec<_>>(),
        vec![Real::one(), Real::from(3), Real::from(5)]
    );
    for (time, value) in source {
        assert_eq!(value, waveform.value_at(&time).unwrap());
    }
}

/// Require a rejected step and verify the ramp value at every refined sample.
#[test]
fn adaptive_driven_run_evaluates_each_refined_endpoint() {
    let report = driven_capacitor()
        .transient_run(
            &TransientRunPolicy {
                start_time: Real::zero(),
                stop_time: Real::from(2),
                initial_timestep: Real::one(),
                minimum_timestep: (Real::one() / Real::from(16)).unwrap(),
                maximum_timestep: Real::one(),
                maximum_accepted_steps: 64,
                maximum_rejected_steps: 16,
                adaptation: TransientAdaptation::StepDoubling {
                    absolute_tolerance: (Real::one() / Real::from(10)).unwrap(),
                    relative_tolerance: Real::zero(),
                    shrink_factor: (Real::one() / Real::from(2)).unwrap(),
                    growth_factor: Real::from(2),
                },
            },
            Default::default(),
        )
        .unwrap();
    assert_eq!(report.status, TransientRunStatus::Complete);
    assert!(
        report
            .decisions
            .iter()
            .any(|decision| decision.kind == TransientStepDecisionKind::Rejected)
    );
    for (time, value) in report
        .source_waveform(&ComponentId::new("S1").unwrap())
        .unwrap()
    {
        assert_eq!(time, value);
    }
}

/// Retain the given exact coefficient and units with the nonlinear fixture as its source.
fn exact_parameter(name: &str, value: Real, unit: &str) -> CircuitParameter {
    CircuitParameter {
        name: name.into(),
        value,
        unit: unit.into(),
        source: "mixed-diode-transient".into(),
    }
}

/// Drive a parallel capacitor and diode through a resistor with a unit voltage step.
fn mixed_diode_transient_fixture() -> Circuit {
    let ground = NetId::new("GND").unwrap();
    let supply = NetId::new("SUPPLY").unwrap();
    let output = NetId::new("OUT").unwrap();
    let voltage = DeviceModelId::new("voltage").unwrap();
    let resistor = DeviceModelId::new("resistor").unwrap();
    let capacitor = DeviceModelId::new("capacitor").unwrap();
    let diode = DeviceModelId::new("diode").unwrap();
    let bind = |id: &str, model: DeviceModelId, pos: NetId, neg: NetId| -> CircuitInstance {
        CircuitInstance {
            id: CircuitInstanceId::new(id).unwrap(),
            component: ComponentId::new(id).unwrap(),
            part: None,
            model,
            pins: vec![
                PinBinding {
                    pin: PinRef::new("+").unwrap(),
                    net: pos,
                },
                PinBinding {
                    pin: PinRef::new("-").unwrap(),
                    net: neg,
                },
            ],
            parameters: Vec::new(),
        }
    };
    Circuit::new(
        CircuitId::new("mixed-diode-transient").unwrap(),
        TransientPolicy::Trapezoidal,
        AdapterKind::TransientDae,
    )
    .with_net(Net {
        id: ground.clone(),
        is_ground: true,
    })
    .with_net(Net {
        id: supply.clone(),
        is_ground: false,
    })
    .with_net(Net {
        id: output.clone(),
        is_ground: false,
    })
    .with_device_model(DeviceModel {
        id: voltage.clone(),
        kind: DeviceModelKind::VoltageSource,
        pins: pins(),
        parameters: Vec::new(),
    })
    .with_device_model(DeviceModel {
        id: resistor.clone(),
        kind: DeviceModelKind::Resistor,
        pins: pins(),
        parameters: vec![exact_parameter("resistance", Real::one(), "ohm")],
    })
    .with_device_model(DeviceModel {
        id: capacitor.clone(),
        kind: DeviceModelKind::Capacitor,
        pins: pins(),
        parameters: vec![exact_parameter("capacitance", Real::one(), "farad")],
    })
    .with_device_model(DeviceModel {
        id: diode.clone(),
        kind: DeviceModelKind::Diode,
        pins: pins(),
        parameters: vec![
            exact_parameter(
                "saturation_current",
                (Real::one() / Real::from(10)).unwrap(),
                "ampere",
            ),
            exact_parameter(
                "thermal_voltage",
                (Real::one() / Real::from(2)).unwrap(),
                "volt",
            ),
        ],
    })
    .with_instance(bind("V1", voltage, supply.clone(), ground.clone()))
    .with_instance(bind("R1", resistor, supply, output.clone()))
    .with_instance(bind("C1", capacitor, output.clone(), ground.clone()))
    .with_instance(bind("D1", diode, output, ground))
    .with_source_stimulus(SourceStimulus {
        component: ComponentId::new("V1").unwrap(),
        waveform: SourceWaveform::Step {
            initial: Real::zero(),
            final_value: Real::one(),
            at: Real::one(),
        },
    })
}

/// Check four accepted endpoint replays against both residual bounds and the rising output.
#[test]
fn mixed_linear_reactive_diode_run_replays_every_nonlinear_endpoint() {
    let tolerance = (Real::one() / Real::from(100_000_000)).unwrap();
    let report = mixed_diode_transient_fixture()
        .diode_transient_run(
            &TransientRunPolicy {
                start_time: Real::zero(),
                stop_time: Real::from(2),
                initial_timestep: (Real::one() / Real::from(2)).unwrap(),
                minimum_timestep: (Real::one() / Real::from(2)).unwrap(),
                maximum_timestep: (Real::one() / Real::from(2)).unwrap(),
                maximum_accepted_steps: 4,
                maximum_rejected_steps: 1,
                adaptation: TransientAdaptation::Fixed,
            },
            &DiodeNewtonPolicy {
                maximum_iterations: 32,
                voltage_tolerance: tolerance.clone(),
                current_tolerance: tolerance.clone(),
                damping: Real::one(),
            },
            Default::default(),
            BTreeMap::new(),
        )
        .unwrap();
    assert_eq!(report.status, TransientRunStatus::Complete);
    assert_eq!(report.samples.len(), 4);
    assert_eq!(report.nonlinear_steps.len(), 4);
    assert!(report.nonlinear_steps.iter().all(|step| step.iterations > 0
        && step.replay_accepted
        && step.iterations <= 32
        && !real_order(&step.maximum_kcl_residual, &tolerance).is_gt()
        && !real_order(&step.maximum_branch_residual, &tolerance).is_gt()
        && matches!(
            real_order(&step.maximum_kcl_residual, &Real::zero()),
            Ordering::Equal | Ordering::Greater
        )
        && matches!(
            real_order(&step.maximum_branch_residual, &Real::zero()),
            Ordering::Equal | Ordering::Greater
        )));
    let waveform = report
        .unknown_waveform(&MnaUnknown::NetVoltage(NetId::new("OUT").unwrap()))
        .unwrap();
    assert_eq!(waveform[0].1, Real::zero());
    assert_eq!(real_order(&waveform[1].1, &Real::zero()), Ordering::Greater);
    assert_eq!(
        real_order(&waveform[3].1, &waveform[1].1),
        Ordering::Greater
    );
    assert_eq!(real_order(&waveform[3].1, &Real::one()), Ordering::Less);
}

#[path = "support/symbolic.rs"]
mod symbolic;

/// Exercise one unit of analog time, optionally with deliveries at its right endpoint.
fn unit_session(agenda: CircuitEventAgenda) -> TransientSession {
    TransientSession::new(
        &driven_capacitor(),
        TransientRunPolicy {
            stop_time: Real::one(),
            initial_timestep: Real::one(),
            minimum_timestep: Real::one(),
            maximum_timestep: Real::one(),
            adaptation: TransientAdaptation::Fixed,
            ..TransientRunPolicy::default()
        },
        Default::default(),
        agenda,
    )
    .unwrap()
}

/// Deliver a source override at the stop time to trigger a callback.
fn stop_agenda() -> CircuitEventAgenda {
    let mut agenda = CircuitEventAgenda::new(Real::zero());
    agenda
        .schedule(CircuitEventRequest {
            time: Real::one(),
            phase: CircuitEventPhase::Stimulus,
            source: None,
            target: CircuitEventTarget::Component(ComponentId::new("S1").unwrap()),
            kind: CircuitEventKind::SourceOverride {
                value: Real::from(4),
            },
            cause: CircuitEventCause::Authored {
                provenance: "stop-test".into(),
            },
        })
        .unwrap();
    agenda
}

/// The budget covers delivery and application, including a callback's last-instant output.
#[test]
fn session_delta_limit_preserves_the_next_delivery_for_retry() {
    let mut agenda = stop_agenda();
    let target = agenda.peek().unwrap().target.clone();
    let mut runtime = BehaviorRuntime::new();
    runtime.register(target, EchoBehavior);
    let mut session = unit_session(agenda.clone());
    let before = session.clone();
    assert_eq!(
        session.step_with_runtime(&mut runtime, 0),
        Err(hypercircuit::TransientSessionError::DeltaCycleLimit)
    );
    assert_eq!(session, before);
    assert_eq!(
        session.step_with_runtime(&mut runtime, 1),
        Err(hypercircuit::TransientSessionError::DeltaCycleLimit)
    );
    let audit = session.audit_report();
    assert_eq!(audit.event_counters.delivered, 1);
    assert_eq!(audit.transient.status, TransientRunStatus::InProgress);
    assert_eq!(audit.applications.len(), 1);
    assert!(audit.logic_states.is_empty());
    assert_eq!(audit.certification().status, "blocked");
    assert_eq!(session.status(), TransientSessionStatus::Running);
    let pending = session.agenda_mut().peek().unwrap().clone();
    assert_eq!(
        pending.cause,
        CircuitEventCause::Event(agenda.deliver_next().unwrap().id)
    );
    let retry = session
        .run_until_quiescent_with_runtime(&mut runtime, 1)
        .unwrap();
    assert_eq!(retry.len(), 1);
    assert_eq!(retry[0].sample, None);
    assert_eq!(retry[0].events, [pending]);
    assert_eq!(retry[0].status, TransientSessionStatus::Complete);
    let audit = session.audit_report();
    assert_eq!(audit.transient.samples.len(), 1);
    assert_eq!(audit.event_counters.delivered, 2);
    assert_eq!(
        audit.logic_states[&CircuitEventTarget::Net(NetId::new("OUT").unwrap())],
        LogicValue::High
    );
    assert_eq!(audit.certification().status, "certified");
}

/// Cooperative delivery must leave the second event cancelable at the cap.
#[cfg(feature = "behavior-async")]
#[test]
fn session_async_delta_limit_leaves_unprocessed_events_cancelable() {
    let mut agenda = stop_agenda();
    let first = agenda.peek().unwrap().clone();
    let second = agenda
        .schedule(CircuitEventRequest {
            time: first.time,
            phase: first.phase,
            target: first.target,
            source: None,
            kind: CircuitEventKind::Timer {
                key: "second".into(),
            },
            cause: first.cause,
        })
        .unwrap();
    let mut session = unit_session(agenda);
    let mut runtime = hypercircuit::AsyncBehaviorRuntime::new();
    assert_eq!(
        session.step_with_async_runtime(&mut runtime, 1),
        Err(hypercircuit::TransientSessionError::DeltaCycleLimit)
    );
    assert_eq!(session.agenda_mut().cancel(second).unwrap().id, second);
    assert_eq!(
        session
            .step_with_async_runtime(&mut runtime, 1)
            .unwrap()
            .status,
        TransientSessionStatus::Complete
    );
    assert_eq!(session.audit_report().event_counters.canceled, 1);
    assert_eq!(session.delivered_events().len(), 1);
}

/// A delivered event is retained on callback failure. No later analog success
/// can certify a mixed-signal history with a missing callback effect.
#[test]
fn session_failed_stop_callback_blocks_certification() {
    /// Attempt to schedule in the past after accepting a stop-time event.
    struct Late;
    impl CircuitEventHandler for Late {
        /// Propagate the exact agenda failure through the behavior boundary.
        fn on_event(
            &mut self,
            _: &CircuitEvent,
            context: &mut BehaviorContext<'_>,
        ) -> Result<(), BehaviorError> {
            context.sleep_until(Real::zero(), "missed")?;
            Ok(())
        }
    }
    let agenda = stop_agenda();
    let target = agenda.peek().unwrap().target.clone();
    let mut runtime = BehaviorRuntime::new();
    runtime.register(target, Late);
    let mut session = unit_session(agenda);
    let mut success = session.clone();
    success.step().unwrap();
    let failure = session.step_with_runtime(&mut runtime, 1).unwrap_err();
    let audit = session.audit_report();
    assert_eq!(
        audit.first_behavior_failure.as_deref(),
        Some(&(
            audit.delivered_events[0].id,
            BehaviorError::Agenda(hypercircuit::CircuitEventAgendaError::EventInPast)
        ))
    );
    assert_ne!(audit.fingerprint, success.audit_report().fingerprint);
    assert_eq!(session.audit_report().certification().status, "blocked");
    session.step().unwrap();
    assert_eq!(session.audit_report().certification().status, "blocked");
    assert_eq!(session.delivered_events().len(), 1);
    use std::error::Error;
    assert_eq!(
        failure
            .source()
            .and_then(Error::source)
            .and_then(|e| e.downcast_ref::<hypercircuit::CircuitEventAgendaError>()),
        Some(&hypercircuit::CircuitEventAgendaError::EventInPast)
    );
}

/// An exact subminimum pause must leave the authored fixed proposal available.
#[test]
fn session_short_target_does_not_shrink_the_next_fixed_proposal() {
    let mut session = unit_session(CircuitEventAgenda::new(Real::zero()));
    let quarter = (Real::one() / Real::from(4)).unwrap();
    session.step_for(quarter.clone()).unwrap();
    let result = session.step().unwrap();
    assert_eq!(result.sample.unwrap().timestep, Real::one() - quarter);
    assert_eq!(result.status, TransientSessionStatus::Complete);
}

/// A clock changed outside stepping must not publish a decision without a sample.
#[test]
fn session_rejected_clock_keeps_the_report_intact() {
    let mut session = unit_session(CircuitEventAgenda::new(Real::zero()));
    session.agenda_mut().advance_time(Real::from(2)).unwrap();
    let before = session.clone();
    assert_eq!(
        session.step(),
        Err(hypercircuit::TransientSessionError::AgendaOutOfSync)
    );
    assert_eq!(session.report(), before.report());
    assert_eq!(session, before);
}

/// Strict uncertainty at either boundary differs from a proved out-of-range target.
#[test]
fn session_distinguishes_unresolved_target_from_invalid_target() {
    let mut session = unit_session(CircuitEventAgenda::new(Real::zero()));
    let before = session.clone();
    for target in [
        symbolic::symbolic_zero(),
        Real::one() + symbolic::symbolic_zero(),
    ] {
        assert_eq!(
            session.step_until(target),
            Err(hypercircuit::TransientSessionError::IndeterminateTargetTime)
        );
    }
    for target in [Real::from(-1), Real::from(2)] {
        assert_eq!(
            session.step_until(target),
            Err(hypercircuit::TransientSessionError::InvalidTargetTime)
        );
    }
    assert_eq!(session, before);
}

/// A canceled scope cannot consume even an event-only action. The same
/// pending event can be delivered once in a fresh scope.
#[test]
fn session_event_delivery_polls_cancellation_and_retries() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
    };
    let mut agenda = CircuitEventAgenda::new(Real::zero());
    agenda
        .schedule(CircuitEventRequest {
            time: Real::zero(),
            phase: CircuitEventPhase::Observation,
            source: None,
            target: CircuitEventTarget::External("observer".into()),
            kind: CircuitEventKind::Timer {
                key: "start".into(),
            },
            cause: CircuitEventCause::Authored {
                provenance: "cancel".into(),
            },
        })
        .unwrap();
    let mut session = unit_session(agenda);
    let before = session.clone();
    let token = CancellationToken::new();
    token.cancel();
    let mut failure = None;
    let outcome = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        failure = session.step().err();
    });
    let receipt = outcome.result.unwrap_err();
    assert_eq!(receipt.kind(), WorkKind::Cancellation);
    assert_eq!(session, before);
    let error = failure.unwrap();
    assert_eq!(
        std::error::Error::source(&error).unwrap().downcast_ref(),
        Some(&receipt)
    );
    assert_eq!(session.step().unwrap().events.len(), 1);
    assert!(session.audit_report().event_replay.is_valid());
}

/// After a one-eighth boundary both controllers must be able to propose
/// a unit step again. Compare the exact unit-current capacitor solution.
#[test]
fn session_and_batch_resume_after_subminimum_breakpoint() {
    let circuit = reactive_fixture(
        DeviceModelKind::Capacitor,
        TransientPolicy::GearBdf { order: 1 },
    );
    let eighth = (Real::one() / Real::from(8)).unwrap();
    let schedule = ExactBreakpointSchedule::new("pulse", vec![eighth.clone()]).unwrap();
    for adaptation in [
        TransientAdaptation::Fixed,
        TransientRunPolicy::default().adaptation,
    ] {
        let policy = TransientRunPolicy {
            initial_timestep: Real::one(),
            minimum_timestep: Real::one(),
            maximum_timestep: Real::one(),
            maximum_accepted_steps: 3,
            stop_time: Real::from(2),
            adaptation,
            ..TransientRunPolicy::default()
        };
        let batch = circuit
            .transient_run_with_breakpoints(&policy, Default::default(), &[&schedule])
            .unwrap();
        let mut session = TransientSession::new(
            &circuit,
            policy,
            Default::default(),
            CircuitEventAgenda::new(Real::zero()),
        )
        .unwrap();
        session.add_breakpoint_schedule(schedule.clone());
        session.steps(3).unwrap();
        assert_eq!(batch.status, TransientRunStatus::Complete);
        assert_eq!(session.report(), batch);
        let expected = [eighth.clone(), Real::one() + eighth.clone(), Real::from(2)];
        assert_eq!(batch.samples.len(), expected.len());
        for (sample, t) in batch.samples.iter().zip(expected) {
            assert_eq!(sample.time, t);
            assert_eq!(sample.reactive[&ComponentId::new("X1").unwrap()].voltage, t);
        }
    }
}

/// Mixed and linear failures must expose the original solver diagnostic.
#[test]
fn transient_errors_retain_solver_causes() {
    use hypercircuit::{
        CircuitError, DiodeTransientRunError, DiodeTransientStepError, TransientStepError,
    };
    use std::error::Error;
    let step = TransientStepError::Solve(CircuitError::SingularLinearSystem);
    let linear = TransientRunError::Step(step.clone());
    let nonlinear = DiodeTransientRunError::Step(Box::new(DiodeTransientStepError::Reactive(step)));
    for source in [linear.source(), nonlinear.source().and_then(Error::source)] {
        assert_eq!(
            source
                .and_then(Error::source)
                .and_then(|e| e.downcast_ref::<CircuitError>()),
            Some(&CircuitError::SingularLinearSystem)
        );
    }
}

/// If the final callback cancels, confirmation in a fresh scope must not
/// reapply its already committed effects or add an analog sample.
#[test]
fn session_interrupted_stop_requires_fresh_confirmation() {
    use hypersolve::work_budget::{CancellationToken, WorkBudget, with_cancellable_budget};
    /// Cancel from inside the last dispatch, after its built-in effect.
    struct Interrupt(
        /// Token shared with the calling solver scope.
        CancellationToken,
    );
    impl CircuitEventHandler for Interrupt {
        /// Request cancellation during the handler's last action.
        fn on_event(
            &mut self,
            _: &CircuitEvent,
            _: &mut BehaviorContext<'_>,
        ) -> Result<(), BehaviorError> {
            self.0.cancel();
            Ok(())
        }
    }
    let agenda = stop_agenda();
    let mut runtime = BehaviorRuntime::new();
    let token = CancellationToken::new();
    runtime.register(
        agenda.peek().unwrap().target.clone(),
        Interrupt(token.clone()),
    );
    let mut session = unit_session(agenda);
    let result = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        assert!(session.step_with_runtime(&mut runtime, 1).is_err());
    });
    assert!(result.result.is_err());
    assert_eq!(session.audit_report().certification().status, "blocked");
    assert_eq!(session.report().status, TransientRunStatus::InProgress);
    session.step_until(Real::one()).unwrap();
    assert_eq!(session.audit_report().certification().status, "certified");
    assert_eq!(session.delivered_events().len(), 1);
    assert_eq!(session.report().samples.len(), 1);
}

/// A new event at the stop time reopens only delivery, even if later events remain.
#[test]
fn session_admits_new_stop_time_events_and_detects_external_delivery() {
    let mut session = unit_session(CircuitEventAgenda::new(Real::zero()));
    assert_eq!(session.report().status, TransientRunStatus::InProgress);
    session.step().unwrap();
    assert_eq!(session.status(), TransientSessionStatus::Complete);
    for time in [2, 1] {
        session
            .agenda_mut()
            .schedule(CircuitEventRequest {
                time: Real::from(time),
                phase: CircuitEventPhase::Observation,
                source: None,
                target: CircuitEventTarget::External("observer".into()),
                kind: CircuitEventKind::Timer {
                    key: "again".into(),
                },
                cause: CircuitEventCause::Authored {
                    provenance: "reopen".into(),
                },
            })
            .unwrap();
    }
    assert_eq!(session.status(), TransientSessionStatus::Running);
    let mut other = session.clone();
    other.agenda_mut().deliver_next().unwrap();
    assert_eq!(
        other.step(),
        Err(hypercircuit::TransientSessionError::AgendaOutOfSync)
    );
    assert_eq!(other.audit_report().certification().status, "blocked");
    let retry = session.step_until(Real::one()).unwrap();
    assert_eq!(retry.len(), 1);
    assert_eq!(retry[0].events.len(), 1);
    assert_eq!(retry[0].status, TransientSessionStatus::Complete);
    assert_eq!(session.agenda_mut().peek().unwrap().time, Real::from(2));
    assert_eq!(session.report().samples.len(), 1);
}

/// Exercise a strict timing refusal at a PWL knot, a pulse boundary,
/// an oscillation frequency and an exponential onset. No ordering of
/// these symbolic identities is certified by the current strict policy.
fn unresolved_waveforms() -> [SourceWaveform; 4] {
    let zero = symbolic::symbolic_zero();
    [
        SourceWaveform::PiecewiseLinear {
            points: vec![
                SourceWaveformPoint {
                    time: Real::zero(),
                    value: Real::zero(),
                },
                SourceWaveformPoint {
                    time: zero.clone(),
                    value: Real::one(),
                },
            ],
        },
        SourceWaveform::Pulse {
            low_value: Real::zero(),
            high_value: Real::one(),
            delay: Real::zero(),
            rise_time: Real::zero(),
            high_time: Real::one(),
            fall_time: Real::zero(),
            period: Real::one() + zero.clone(),
        },
        SourceWaveform::Sine {
            offset: Real::zero(),
            amplitude: Real::one(),
            frequency: zero.clone(),
            delay: Real::zero(),
            damping: Real::zero(),
            phase_degrees: Real::zero(),
        },
        SourceWaveform::Exponential {
            initial: Real::zero(),
            pulsed: Real::one(),
            rise_delay: Real::zero(),
            rise_time_constant: Real::one(),
            fall_delay: zero,
            fall_time_constant: Real::one(),
        },
    ]
}

/// An undecided bound is not proof of an invalid waveform, even for a
/// query outside the active segment. Recheck the same warmed input.
#[test]
fn waveform_guard_preserves_undecided_timing_across_operations() {
    use hypercircuit::SourceWaveformEvaluationError::IndeterminateTime;
    for waveform in unresolved_waveforms() {
        for _ in 0..2 {
            assert_eq!(waveform.value_at(&Real::from(-1)), Err(IndeterminateTime));
            assert_eq!(
                waveform.next_breakpoint_after(&Real::zero()),
                Err(IndeterminateTime)
            );
        }
    }
}

/// Keep the original timing diagnosis during structural checks and lowerings.
#[test]
fn waveform_guard_structural_validation_preserves_an_unordered_knot() {
    let mut circuit = driven_capacitor();
    use hypercircuit::{
        CircuitValidationIssue, DeviceLoweringIssue, DiodeTransientStepError,
        SourceWaveformEvaluationError, TransientStepError,
    };
    let error = SourceWaveformEvaluationError::IndeterminateTime;
    let component = ComponentId::new("S1").unwrap();
    for waveform in unresolved_waveforms() {
        circuit.source_stimuli[0].waveform = waveform;
        let report = circuit.validate();
        assert_eq!(
            report.issues,
            [CircuitValidationIssue::UnresolvedSourceTiming {
                component: component.clone(),
                error
            }]
        );
        let issues = vec![DeviceLoweringIssue::UnresolvedCircuit(report)];
        assert_eq!(circuit.lower_linear_devices().issues, issues);
        assert_eq!(
            circuit.transient_step(Real::one(), &Default::default()),
            Err(TransientStepError::Incomplete(issues.clone()))
        );
        assert_eq!(
            circuit.diode_transient_step_at(
                Real::one(),
                Real::one(),
                &Default::default(),
                &Default::default(),
                &Default::default()
            ),
            Err(DiodeTransientStepError::Incomplete(issues))
        );
        assert_eq!(
            circuit.transient_run(&Default::default(), Default::default()),
            Err(TransientRunError::SourceBreakpoint {
                component: component.clone(),
                error
            })
        );
    }
    circuit.source_stimuli[0].waveform = SourceWaveform::Constant(Real::one());
    assert!(circuit.validate().is_valid());
    assert!(
        circuit
            .transient_step(Real::one(), &Default::default())
            .is_ok()
    );
}

/// A valid step source fails at a query time with an unresolved
/// comparison. A competing scalar must not replace that source.
#[test]
fn waveform_guard_keeps_the_evaluation_cause_on_lowering() {
    let mut circuit = driven_capacitor();
    circuit.instances[0]
        .parameters
        .push(parameter("current", 7, "ampere"));
    circuit.source_stimuli[0].waveform = SourceWaveform::Step {
        initial: Real::zero(),
        final_value: Real::one(),
        at: Real::zero(),
    };
    let time = symbolic::symbolic_zero();
    let report = circuit.lower_linear_devices_at(&time);
    assert!(!report.is_complete());
    assert!(report.source_values.is_empty());
    let issues = vec![hypercircuit::DeviceLoweringIssue::Waveform {
        component: ComponentId::new("S1").unwrap(),
        error: hypercircuit::SourceWaveformEvaluationError::IndeterminateTime,
    }];
    assert_eq!(report.issues, issues);
    assert!(
        report
            .stamps
            .iter()
            .all(|stamp| !matches!(stamp, hypercircuit::LinearStamp::CurrentSource { .. }))
    );
    assert_eq!(
        circuit.transient_step_at(time, Real::one(), &Default::default()),
        Err(hypercircuit::TransientStepError::Incomplete(issues))
    );
    assert_eq!(
        circuit.lower_linear_devices_at(&Real::one()).source_values
            [&ComponentId::new("S1").unwrap()],
        Real::one()
    );
}

/// No strict proof of the time interval exists at this boundary.
#[test]
fn waveform_guard_unordered_policy_is_distinct_from_a_proved_bad_interval() {
    use hypercircuit::{DiodeTransientRunError, TransientSessionError};
    let circuit = driven_capacitor();
    let mut controls = TransientRunPolicy::default();
    if let TransientAdaptation::StepDoubling {
        relative_tolerance, ..
    } = &mut controls.adaptation
    {
        *relative_tolerance = symbolic::symbolic_zero();
    }
    for policy in [
        TransientRunPolicy {
            stop_time: symbolic::symbolic_zero(),
            ..Default::default()
        },
        TransientRunPolicy {
            initial_timestep: Real::one(),
            maximum_timestep: Real::one() + symbolic::symbolic_zero(),
            ..Default::default()
        },
        controls,
    ] {
        assert_eq!(
            policy.validate(),
            Err(TransientRunError::IndeterminatePolicy)
        );
        assert_eq!(
            circuit.transient_run(&policy, Default::default()),
            Err(TransientRunError::IndeterminatePolicy)
        );
        assert_eq!(
            circuit.diode_transient_run(
                &policy,
                &Default::default(),
                Default::default(),
                Default::default()
            ),
            Err(DiodeTransientRunError::IndeterminatePolicy)
        );
        assert_eq!(
            TransientSession::new(
                &circuit,
                policy,
                Default::default(),
                CircuitEventAgenda::new(Real::zero())
            ),
            Err(TransientSessionError::Run(
                TransientRunError::IndeterminatePolicy
            ))
        );
    }
    let invalid = TransientRunPolicy {
        stop_time: Real::zero(),
        initial_timestep: symbolic::symbolic_zero(),
        ..Default::default()
    };
    assert_eq!(invalid.validate(), Err(TransientRunError::InvalidPolicy));
}

/// An uncertified integer cycle must preserve the scalar refusal.
#[test]
fn waveform_guard_unresolved_cycle_keeps_floor_failure() {
    use std::error::Error;
    let pulse = SourceWaveform::Pulse {
        low_value: Real::zero(),
        high_value: Real::one(),
        delay: Real::zero(),
        rise_time: Real::zero(),
        high_time: Real::one(),
        fall_time: Real::zero(),
        period: Real::one(),
    };
    let time = Real::one() + symbolic::symbolic_zero();
    let error = pulse.value_at(&time).unwrap_err();
    assert_eq!(
        error,
        hypercircuit::SourceWaveformEvaluationError::Scalar(hyperreal::Problem::Exhausted)
    );
    assert_eq!(pulse.next_breakpoint_after(&time), Err(error));
    let mut circuit = driven_capacitor();
    circuit.source_stimuli[0].waveform = pulse;
    let policy = TransientRunPolicy {
        start_time: time,
        stop_time: Real::from(2),
        adaptation: TransientAdaptation::Fixed,
        ..Default::default()
    };
    let failure = circuit
        .transient_run(&policy, Default::default())
        .unwrap_err();
    assert_eq!(
        failure,
        TransientRunError::SourceBreakpoint {
            component: ComponentId::new("S1").unwrap(),
            error
        }
    );
    assert_eq!(
        failure
            .source()
            .and_then(Error::source)
            .and_then(|e| e.downcast_ref::<hyperreal::Problem>()),
        Some(&hyperreal::Problem::Exhausted)
    );
    assert_eq!(
        error
            .source()
            .and_then(|e| e.downcast_ref::<hyperreal::Problem>()),
        Some(&hyperreal::Problem::Exhausted)
    );
}

/// A direct width has three outcomes. Only a proved positive width may solve.
#[test]
fn waveform_guard_separates_zero_and_unresolved_timestep() {
    use hypercircuit::{DiodeTransientStepError, TransientStepError};
    let circuit = driven_capacitor();
    for (width, linear, mixed) in [
        (
            Real::zero(),
            TransientStepError::InvalidTimestep,
            DiodeTransientStepError::InvalidTimestep,
        ),
        (
            symbolic::symbolic_zero(),
            TransientStepError::IndeterminateTimestep,
            DiodeTransientStepError::IndeterminateTimestep,
        ),
    ] {
        assert_eq!(
            circuit.transient_step(width.clone(), &Default::default()),
            Err(linear)
        );
        assert_eq!(
            circuit.diode_transient_step_at(
                Real::one(),
                width,
                &Default::default(),
                &Default::default(),
                &Default::default()
            ),
            Err(mixed)
        );
    }
}

/// Controls with proved bad timing keep their original family diagnostics.
#[test]
fn waveform_guard_proved_violations_still_identify_the_waveform() {
    use hypercircuit::SourceWaveformEvaluationError as Error;
    let mut waveforms = unresolved_waveforms();
    let [
        SourceWaveform::PiecewiseLinear { points },
        SourceWaveform::Pulse { period, .. },
        SourceWaveform::Sine { frequency, .. },
        SourceWaveform::Exponential { fall_delay, .. },
    ] = &mut waveforms
    else {
        panic!("unexpected timing fixture")
    };
    points[1].time = Real::zero();
    *period = Real::zero();
    *frequency = Real::from(-1);
    *fall_delay = Real::from(-1);
    for (waveform, expected) in waveforms.into_iter().zip([
        Error::NonIncreasingTimes,
        Error::InvalidPulseTiming,
        Error::InvalidSineTiming,
        Error::InvalidExponentialTiming,
    ]) {
        assert_eq!(waveform.value_at(&Real::one()), Err(expected));
        assert_eq!(waveform.next_breakpoint_after(&Real::one()), Err(expected));
    }
}

/// A missing sign certificate is not a proof of nonpositive capacitance,
/// inductance or resistance. Keep the affected component in each case.
#[test]
fn device_sign_refusals_are_distinct_from_zero_coefficients() {
    use hypercircuit::{DeviceLoweringIssue, TransientStepError};
    for kind in [DeviceModelKind::Capacitor, DeviceModelKind::Inductor] {
        let mut circuit = reactive_fixture(kind, TransientPolicy::Trapezoidal);
        circuit.device_models[1].parameters[0].value = symbolic::symbolic_zero();
        let err = circuit
            .transient_step(Real::one(), &Default::default())
            .unwrap_err();
        let parameter = circuit.device_models[1].parameters[0].name.clone();
        let component = ComponentId::new("X1").unwrap();
        assert_eq!(
            err,
            TransientStepError::Incomplete(vec![DeviceLoweringIssue::IndeterminateParameter {
                component: component.clone(),
                parameter: parameter.clone()
            }])
        );
        circuit.device_models[1].parameters[0].value = Real::zero();
        assert_eq!(
            circuit.transient_step(Real::one(), &Default::default()),
            Err(TransientStepError::InvalidReactiveParameter {
                component,
                parameter
            })
        );
    }
    let mut circuit = driven_capacitor();
    circuit.device_models[1].kind = DeviceModelKind::Resistor;
    circuit.device_models[1].parameters = vec![exact_parameter(
        "resistance",
        symbolic::symbolic_zero(),
        "ohm",
    )];
    let report = circuit.lower_linear_devices();
    assert!(!report.is_complete());
    let component = ComponentId::new("X1").unwrap();
    assert_eq!(
        report.issues,
        [DeviceLoweringIssue::IndeterminateParameter {
            component: component.clone(),
            parameter: "resistance".into()
        }]
    );
    circuit.device_models[1].parameters[0].value = Real::zero();
    assert_eq!(
        circuit.lower_linear_devices().issues,
        [DeviceLoweringIssue::InvalidResistance(component)]
    );
}

/// Sample the second rising edge. Subtracting π and dividing by 4π
/// reduces the cycle index to exactly one. The original clocks still
/// own independent stop signals even if the quotient has no graph.
#[test]
fn pulse_timing_checks_each_signal_across_exact_cycle_reduction() {
    use hypercircuit::SourceWaveformEvaluationError::Scalar;
    use hyperreal::Problem;
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering::Relaxed},
    };

    let flags = std::array::from_fn::<_, 6, _>(|_| Arc::new(AtomicBool::new(false)));
    let clock = |multiple: i32, index: usize| {
        let mut value = Real::from(multiple) * Real::pi();
        value.abort(flags[index].clone());
        value
    };
    let time = clock(5, 0);
    let pulse = SourceWaveform::Pulse {
        low_value: Real::zero(),
        high_value: Real::one(),
        delay: clock(1, 1),
        rise_time: clock(1, 2),
        high_time: clock(1, 3),
        fall_time: clock(1, 4),
        period: clock(4, 5),
    };
    for (index, flag) in flags.iter().enumerate() {
        flag.store(true, Relaxed);
        assert_eq!(
            pulse.value_at(&time),
            Err(Scalar(Problem::Cancelled)),
            "clock {index}"
        );
        assert_eq!(
            pulse.next_breakpoint_after(&time),
            Err(Scalar(Problem::Cancelled)),
            "clock {index}"
        );
        flag.store(false, Relaxed);
        assert_eq!(pulse.value_at(&time), Ok(Real::zero()));
        assert_eq!(
            pulse.next_breakpoint_after(&time),
            Ok(Some(Real::from(6) * Real::pi()))
        );
    }
}

/// The start of a pulse has zero elapsed time, regardless of the
/// symbolic period. Neither lowering nor time stepping may discard
/// a stop on that period when the zero quotient simplifies.
#[test]
fn pulse_timing_stop_preserves_source_and_session_for_retry() {
    use hypercircuit::{
        DeviceLoweringIssue, DiodeTransientRunError, SourceWaveformEvaluationError,
        TransientSessionError,
    };
    use hyperreal::Problem;
    use std::error::Error;
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering::Relaxed},
    };

    let flag = Arc::new(AtomicBool::new(true));
    let mut period = Real::pi();
    period.abort(flag.clone());
    let mut circuit = driven_capacitor();
    let source = ComponentId::new("S1").unwrap();
    circuit.source_stimuli[0].waveform = SourceWaveform::Pulse {
        low_value: Real::zero(),
        high_value: Real::one(),
        delay: Real::zero(),
        rise_time: Real::zero(),
        high_time: Real::one(),
        fall_time: Real::zero(),
        period,
    };
    let policy = TransientRunPolicy {
        initial_timestep: Real::one(),
        maximum_timestep: Real::one(),
        adaptation: TransientAdaptation::Fixed,
        ..Default::default()
    };
    let mut session = TransientSession::new(
        &circuit,
        policy.clone(),
        Default::default(),
        CircuitEventAgenda::new(Real::zero()),
    )
    .unwrap();
    let error = SourceWaveformEvaluationError::Scalar(Problem::Cancelled);
    let failure = TransientRunError::SourceBreakpoint {
        component: source.clone(),
        error,
    };
    let before = session.clone();
    assert_eq!(
        session.step(),
        Err(TransientSessionError::Run(failure.clone()))
    );
    assert_eq!(session, before);
    let batch_error = circuit
        .transient_run(&policy, Default::default())
        .unwrap_err();
    assert_eq!(batch_error, failure);
    assert_eq!(
        batch_error
            .source()
            .and_then(Error::source)
            .and_then(|e| e.downcast_ref::<Problem>()),
        Some(&Problem::Cancelled)
    );
    assert_eq!(
        circuit.diode_transient_run(
            &policy,
            &Default::default(),
            Default::default(),
            Default::default()
        ),
        Err(DiodeTransientRunError::SourceBreakpoint {
            component: source.clone(),
            error
        })
    );
    let report = circuit.lower_linear_devices_at(&Real::zero());
    assert_eq!(
        report.issues,
        [DeviceLoweringIssue::Waveform {
            component: source.clone(),
            error
        }]
    );
    assert!(report.source_values.is_empty());
    assert!(
        !report
            .stamps
            .iter()
            .any(|stamp| matches!(stamp, hypercircuit::LinearStamp::CurrentSource { .. }))
    );

    flag.store(false, Relaxed);
    assert_eq!(
        circuit.lower_linear_devices_at(&Real::zero()).source_values[&source],
        Real::one()
    );
    let sample = session.step().unwrap().sample.unwrap();
    assert_eq!(sample.time, Real::one());
    assert_eq!(sample.source_values[&source], Real::zero());
    assert_eq!(session.status(), TransientSessionStatus::Complete);
    assert_eq!(
        session.report(),
        circuit.transient_run(&policy, Default::default()).unwrap()
    );
}

/// For 0 < x <= 1/2 the alternating series for 1 - exp(-x) puts
/// the result strictly between x - 3x²/4 and x - x²/4. Require a
/// sign before asking for enough bits to see the quadratic correction.
#[test]
fn exponential_source_keeps_the_sign_and_curvature_of_a_tiny_transition() {
    use hyperreal::RealSign;

    let mut circuit = driven_capacitor();
    let source = ComponentId::new("S1").unwrap();
    circuit.source_stimuli[0].waveform = SourceWaveform::Exponential {
        initial: Real::zero(),
        pulsed: Real::one(),
        rise_delay: Real::zero(),
        rise_time_constant: Real::one(),
        fall_delay: Real::one(),
        fall_time_constant: Real::one(),
    };
    for n in [1, 64, 1024, 2048, 4096] {
        let time = Real::from(2).powi_i64(-i64::from(n)).unwrap();
        let report = circuit.lower_linear_devices_at(&time);
        assert!(report.is_complete());
        let sample = &report.source_values[&source];
        assert_eq!(
            sample.certified_sign_until(-16).sign(),
            Some(RealSign::Positive),
            "2^-{n}"
        );
        let [lower, upper] = sample.certified_rational_interval(-2 * n - 8).unwrap();
        let x = time.exact_rational_ref().unwrap();
        let quarter_square = Real::from(2).powi_i64(-i64::from(2 * n + 2)).unwrap();
        let correction = quarter_square.exact_rational_ref().unwrap();
        assert!(x - correction * hyperreal::Rational::new(3) < lower);
        assert!(lower <= upper && upper < x - correction);
    }

    // A logarithmic time still reduces exp(-ln(4)/2) to 1/2 exactly.
    let half = (Real::one() / Real::from(2)).unwrap();
    let time = Real::from(4).ln().unwrap() * &half;
    assert_eq!(circuit.source_stimuli[0].waveform.value_at(&time), Ok(half));
}
