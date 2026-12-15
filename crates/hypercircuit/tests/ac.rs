//! Check exact phasor equations and transfer of accepted DC evidence into small-signal AC.

use std::collections::BTreeMap;

use hypercircuit::{
    AcAnalysisError, AcDeviceLoweringIssue, AcExcitation, AcNonlinearLinearization,
    AcOperatingPoint, AcOperatingPointDeviceKind, AcOperatingPointError,
    AcOperatingPointProvenance, AdapterKind, Circuit, CircuitId, CircuitInstance,
    CircuitInstanceId, CircuitParameter, ComponentId, DeviceModel, DeviceModelId, DeviceModelKind,
    DevicePin, DiodeNewtonPolicy, MnaUnknown, MosfetNewtonPolicy, MosfetNewtonStatus,
    MosfetPolarity, MosfetRegion, Net, NetId, Phasor, PinBinding, PinElectricalKind, PinRef, Real,
    TransientPolicy,
};

/// Attach units and fixture provenance to a model or instance coefficient.
fn parameter(name: &str, value: Real, unit: &str) -> CircuitParameter {
    CircuitParameter {
        name: name.into(),
        value,
        unit: unit.into(),
        source: "ac-test".into(),
    }
}

/// Preserve positional terminal order and require every listed connection.
fn pins(names: &[&str]) -> Vec<DevicePin> {
    names
        .iter()
        .map(|name| DevicePin {
            pin: PinRef::new(*name).unwrap(),
            kind: PinElectricalKind::Passive,
            optional: false,
        })
        .collect()
}

/// Bind named pins to fixture nets without instance parameter overrides.
fn instance(id: &str, model: &str, bindings: &[(&str, &NetId)]) -> CircuitInstance {
    CircuitInstance {
        id: CircuitInstanceId::new(id).unwrap(),
        component: ComponentId::new(id).unwrap(),
        part: None,
        model: DeviceModelId::new(model).unwrap(),
        pins: bindings
            .iter()
            .map(|(pin, net)| PinBinding {
                pin: PinRef::new(*pin).unwrap(),
                net: (*net).clone(),
            })
            .collect(),
        parameters: Vec::new(),
    }
}

/// Associate a primitive law with its ordered roles and default parameters.
fn model(
    id: &str,
    kind: DeviceModelKind,
    pin_names: &[&str],
    parameters: Vec<CircuitParameter>,
) -> DeviceModel {
    DeviceModel {
        id: DeviceModelId::new(id).unwrap(),
        kind,
        pins: pins(pin_names),
        parameters,
    }
}

/// Index a solved voltage by net identity in the system’s unknown order.
fn voltage<'a>(unknowns: &[MnaUnknown], candidate: &'a [Phasor], net: &NetId) -> &'a Phasor {
    let index = unknowns
        .iter()
        .position(|unknown| matches!(unknown, MnaUnknown::NetVoltage(id) if id == net))
        .unwrap();
    &candidate[index]
}

/// Drive a one-ohm series resistor and one-farad shunt capacitor.
fn rc_low_pass() -> (Circuit, NetId) {
    let ground = NetId::new("GND").unwrap();
    let input = NetId::new("IN").unwrap();
    let output = NetId::new("OUT").unwrap();
    let circuit = Circuit::new(
        CircuitId::new("rc-low-pass").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
    .with_net(Net {
        id: ground.clone(),
        is_ground: true,
    })
    .with_net(Net {
        id: input.clone(),
        is_ground: false,
    })
    .with_net(Net {
        id: output.clone(),
        is_ground: false,
    })
    .with_device_model(model(
        "voltage-source",
        DeviceModelKind::VoltageSource,
        &["pos", "neg"],
        Vec::new(),
    ))
    .with_device_model(model(
        "resistor",
        DeviceModelKind::Resistor,
        &["1", "2"],
        vec![parameter("resistance", Real::one(), "ohm")],
    ))
    .with_device_model(model(
        "capacitor",
        DeviceModelKind::Capacitor,
        &["1", "2"],
        vec![parameter("capacitance", Real::one(), "F")],
    ))
    .with_instance(instance(
        "V1",
        "voltage-source",
        &[("pos", &input), ("neg", &ground)],
    ))
    .with_instance(instance("R1", "resistor", &[("1", &input), ("2", &output)]))
    .with_instance(instance(
        "C1",
        "capacitor",
        &[("1", &output), ("2", &ground)],
    ));
    (circuit, output)
}

/// Check both components of 1/(1 + jω) in input order and replay each solution.
#[test]
fn exact_rc_ac_sweep_solves_and_replays_in_authored_order() {
    let (circuit, output) = rc_low_pass();
    let excitation = AcExcitation::new(ComponentId::new("V1").unwrap(), Phasor::real(Real::one()));

    let sweep = circuit
        .ac_sweep([Real::one(), Real::from(2)], &[excitation])
        .unwrap();

    assert_eq!(sweep.points.len(), 2);
    let first = voltage(
        &sweep.points[0].unknowns,
        &sweep.points[0].solution.candidate,
        &output,
    );
    assert_eq!(
        first,
        &Phasor::new(
            (Real::one() / Real::from(2)).unwrap(),
            (-Real::one() / Real::from(2)).unwrap(),
        )
    );
    let second = voltage(
        &sweep.points[1].unknowns,
        &sweep.points[1].solution.candidate,
        &output,
    );
    assert_eq!(
        second,
        &Phasor::new(
            (Real::one() / Real::from(5)).unwrap(),
            (-Real::from(2) / Real::from(5)).unwrap(),
        )
    );
    assert!(
        sweep
            .points
            .iter()
            .all(|point| point.solution.replay.accepted)
    );
}

/// Balance a two-amp controlled current against an inductive admittance of −j/2.
#[test]
fn inductor_and_vccs_share_the_exact_complex_mna_path() {
    let ground = NetId::new("GND").unwrap();
    let control = NetId::new("CTRL").unwrap();
    let output = NetId::new("OUT").unwrap();
    let circuit = Circuit::new(
        CircuitId::new("inductor-vccs").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
    .with_net(Net {
        id: ground.clone(),
        is_ground: true,
    })
    .with_net(Net {
        id: control.clone(),
        is_ground: false,
    })
    .with_net(Net {
        id: output.clone(),
        is_ground: false,
    })
    .with_device_model(model(
        "voltage-source",
        DeviceModelKind::VoltageSource,
        &["pos", "neg"],
        Vec::new(),
    ))
    .with_device_model(model(
        "inductor",
        DeviceModelKind::Inductor,
        &["1", "2"],
        vec![parameter("inductance", Real::one(), "H")],
    ))
    .with_device_model(model(
        "vccs",
        DeviceModelKind::ControlledSource,
        &["pos", "neg", "ctrl_pos", "ctrl_neg"],
        vec![parameter("transconductance", Real::from(2), "S")],
    ))
    .with_instance(instance(
        "V1",
        "voltage-source",
        &[("pos", &control), ("neg", &ground)],
    ))
    .with_instance(instance(
        "L1",
        "inductor",
        &[("1", &output), ("2", &ground)],
    ))
    .with_instance(instance(
        "G1",
        "vccs",
        &[
            ("pos", &output),
            ("neg", &ground),
            ("ctrl_pos", &control),
            ("ctrl_neg", &ground),
        ],
    ));
    let system = circuit
        .ac_mna_at(
            Real::from(2),
            &[AcExcitation::new(
                ComponentId::new("V1").unwrap(),
                Phasor::real(Real::one()),
            )],
        )
        .unwrap();
    let solution = system.solve_exact().unwrap();

    assert_eq!(
        voltage(&system.unknowns, &solution.candidate, &output),
        &Phasor::new(Real::zero(), -Real::from(4))
    );
    assert!(solution.replay.accepted);
}

/// Reject a proved zero frequency and a repeated independent drive.
#[test]
fn invalid_frequency_and_excitation_contracts_are_typed() {
    let (circuit, _) = rc_low_pass();
    let excitation = AcExcitation::new(ComponentId::new("V1").unwrap(), Phasor::real(Real::one()));
    assert_eq!(
        circuit.ac_mna_at(Real::zero(), std::slice::from_ref(&excitation)),
        Err(AcAnalysisError::InvalidAngularFrequency)
    );
    assert_eq!(
        circuit.ac_mna_at(Real::one(), &[excitation.clone(), excitation]),
        Err(AcAnalysisError::DuplicateExcitation(
            ComponentId::new("V1").unwrap()
        ))
    );
}

/// Bias an NMOS through a unit load from five volts with a two-volt gate.
fn common_source() -> (Circuit, NetId) {
    let ground = NetId::new("GND").unwrap();
    let supply = NetId::new("VDD").unwrap();
    let gate = NetId::new("GATE").unwrap();
    let drain = NetId::new("DRAIN").unwrap();
    let circuit = Circuit::new(
        CircuitId::new("ac-common-source").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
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
        id: gate.clone(),
        is_ground: false,
    })
    .with_net(Net {
        id: drain.clone(),
        is_ground: false,
    })
    .with_device_model(model(
        "dc-voltage",
        DeviceModelKind::VoltageSource,
        &["+", "-"],
        Vec::new(),
    ))
    .with_device_model(model(
        "load",
        DeviceModelKind::Resistor,
        &["1", "2"],
        vec![parameter("resistance", Real::one(), "ohm")],
    ))
    .with_device_model(model(
        "nmos",
        DeviceModelKind::Mosfet {
            polarity: MosfetPolarity::NChannel,
            drain: PinRef::new("D").unwrap(),
            gate: PinRef::new("G").unwrap(),
            source: PinRef::new("S").unwrap(),
        },
        &["D", "G", "S"],
        vec![
            parameter("threshold_voltage", Real::one(), "volt"),
            parameter("transconductance_parameter", Real::one(), "ampere/volt^2"),
            parameter("channel_length_modulation", Real::zero(), "1/volt"),
        ],
    ))
    .with_instance({
        let mut source = instance("VDD1", "dc-voltage", &[("+", &supply), ("-", &ground)]);
        source
            .parameters
            .push(parameter("voltage", Real::from(5), "volt"));
        source
    })
    .with_instance({
        let mut source = instance("VG1", "dc-voltage", &[("+", &gate), ("-", &ground)]);
        source
            .parameters
            .push(parameter("voltage", Real::from(2), "volt"));
        source
    })
    .with_instance(instance("R1", "load", &[("1", &supply), ("2", &drain)]))
    .with_instance(instance(
        "M1",
        "nmos",
        &[("D", &drain), ("G", &gate), ("S", &ground)],
    ));
    (circuit, drain)
}

/// Transfer the exact saturated bias and its unit slope, rejecting unqualified reports and devices.
#[test]
fn certified_mosfet_operating_point_drives_exact_small_signal_ac() {
    let (circuit, drain) = common_source();
    let dc = circuit
        .solve_mosfet_dc(&MosfetNewtonPolicy::default(), &BTreeMap::new())
        .unwrap();
    let operating_point = AcOperatingPoint::from_mosfet_newton(&dc).unwrap();
    let excitation = AcExcitation::new(ComponentId::new("VG1").unwrap(), Phasor::real(Real::one()));

    let legacy = circuit
        .lower_ac_devices(Real::one(), std::slice::from_ref(&excitation))
        .unwrap();
    assert_eq!(
        legacy.issues,
        vec![AcDeviceLoweringIssue::UnsupportedModel(
            ComponentId::new("M1").unwrap()
        )]
    );

    let sweep = circuit
        .small_signal_ac_sweep(
            [Real::one(), Real::from(10)],
            &[excitation],
            &operating_point,
        )
        .unwrap();
    assert_eq!(
        sweep.operating_point.provenance(),
        &AcOperatingPointProvenance::MosfetNewton {
            iterations: dc.iterations.len(),
            exact_zero_replay: true,
        }
    );
    assert_eq!(
        sweep
            .operating_point
            .certified_devices()
            .get(&ComponentId::new("M1").unwrap()),
        Some(&AcOperatingPointDeviceKind::SquareLawMosfet)
    );
    assert_eq!(sweep.nonlinear_linearizations.len(), 1);
    let AcNonlinearLinearization::Mosfet {
        operating_point: evidence,
    } = &sweep.nonlinear_linearizations[0]
    else {
        panic!("expected MOSFET evidence");
    };
    assert_eq!(evidence.region, MosfetRegion::Saturation);
    assert_eq!(evidence.transconductance, Real::one());
    assert_eq!(evidence.output_conductance, Real::zero());
    for point in &sweep.points {
        assert_eq!(
            voltage(&point.unknowns, &point.solution.candidate, &drain),
            &Phasor::real(-Real::one())
        );
        assert!(point.solution.replay.accepted);
    }

    let mut rejected = dc;
    rejected.status = MosfetNewtonStatus::IterationLimit;
    assert_eq!(
        AcOperatingPoint::from_mosfet_newton(&rejected),
        Err(AcOperatingPointError::NotConverged("MOSFET"))
    );

    let mut mismatched = circuit;
    mismatched
        .instances
        .iter_mut()
        .find(|instance| instance.component.as_str() == "M1")
        .unwrap()
        .component = ComponentId::new("M2").unwrap();
    assert_eq!(
        mismatched.small_signal_ac_mna_at(Real::one(), &[], &operating_point),
        Err(AcAnalysisError::Incomplete(vec![
            AcDeviceLoweringIssue::UncertifiedOperatingPoint {
                component: ComponentId::new("M2").unwrap(),
                required: AcOperatingPointDeviceKind::SquareLawMosfet,
            }
        ]))
    );
}

/// Bias a Shockley junction through a unit resistor at one volt.
fn shockley_low_pass() -> (Circuit, NetId) {
    let ground = NetId::new("GND").unwrap();
    let supply = NetId::new("SUPPLY").unwrap();
    let output = NetId::new("OUT").unwrap();
    let circuit = Circuit::new(
        CircuitId::new("ac-shockley").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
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
    .with_device_model(model(
        "dc-voltage",
        DeviceModelKind::VoltageSource,
        &["+", "-"],
        vec![parameter("voltage", Real::one(), "volt")],
    ))
    .with_device_model(model(
        "resistor",
        DeviceModelKind::Resistor,
        &["1", "2"],
        vec![parameter("resistance", Real::one(), "ohm")],
    ))
    .with_device_model(model(
        "diode",
        DeviceModelKind::Diode,
        &["A", "K"],
        vec![
            parameter(
                "saturation_current",
                (Real::one() / Real::from(10)).unwrap(),
                "ampere",
            ),
            parameter(
                "thermal_voltage",
                (Real::one() / Real::from(2)).unwrap(),
                "volt",
            ),
        ],
    ))
    .with_instance(instance(
        "V1",
        "dc-voltage",
        &[("+", &supply), ("-", &ground)],
    ))
    .with_instance(instance(
        "R1",
        "resistor",
        &[("1", &supply), ("2", &output)],
    ))
    .with_instance(instance("D1", "diode", &[("A", &output), ("K", &ground)]));
    (circuit, output)
}

/// Require the proposal qualification and exact AC replay relative to its imported slope.
#[test]
fn shockley_small_signal_retains_the_lossy_derivative_boundary() {
    let (circuit, output) = shockley_low_pass();
    let tolerance = (Real::one() / Real::from(100_000_000)).unwrap();
    let dc = circuit
        .solve_diode_dc(
            &DiodeNewtonPolicy {
                maximum_iterations: 32,
                voltage_tolerance: tolerance.clone(),
                current_tolerance: tolerance,
                damping: Real::one(),
            },
            &BTreeMap::new(),
        )
        .unwrap();
    let operating_point = AcOperatingPoint::from_diode_newton(&dc).unwrap();
    let sweep = circuit
        .small_signal_ac_sweep(
            [Real::one()],
            &[AcExcitation::new(
                ComponentId::new("V1").unwrap(),
                Phasor::real(Real::one()),
            )],
            &operating_point,
        )
        .unwrap();
    let AcNonlinearLinearization::Diode {
        conductance,
        used_lossy_linearization,
        ..
    } = &sweep.nonlinear_linearizations[0]
    else {
        panic!("expected diode evidence");
    };
    assert!(*used_lossy_linearization);
    assert_eq!(
        voltage(
            &sweep.points[0].unknowns,
            &sweep.points[0].solution.candidate,
            &output,
        ),
        &Phasor::real((Real::one() / (Real::one() + conductance.clone())).unwrap())
    );
    assert!(sweep.points[0].solution.replay.accepted);
}

#[cfg(feature = "layout")]
/// Check that typed wiring produces the expected unit-frequency RC response.
#[test]
fn fluent_declarative_rc_design_executes_the_same_ac_sweep() {
    use hypercircuit::{BoardOutline, Design, PcbStackup, parts};

    let mut design = Design::new(
        "fluent-ac",
        BoardOutline::rectangle(Real::from(20), Real::from(10))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let input = design.signal("IN").unwrap();
    let output = design.signal("OUT").unwrap();
    let ground = design.ground("GND").unwrap();
    let source = design
        .add(parts::voltage_source("V1", Real::zero()))
        .unwrap();
    let resistor = design.add(parts::resistor("R1", Real::one())).unwrap();
    let capacitor = design.add(parts::capacitor("C1", Real::one())).unwrap();
    design
        .connect(
            &input,
            [source.pin("pos").unwrap(), resistor.pin("1").unwrap()],
        )
        .unwrap();
    design
        .connect(
            &output,
            [resistor.pin("2").unwrap(), capacitor.pin("1").unwrap()],
        )
        .unwrap();
    design
        .connect(
            &ground,
            [source.pin("neg").unwrap(), capacitor.pin("2").unwrap()],
        )
        .unwrap();
    let checked = design.finish().unwrap();

    let sweep = checked
        .circuit
        .ac_sweep(
            [Real::one()],
            &[AcExcitation::new(
                ComponentId::new(source.id().as_str()).unwrap(),
                Phasor::real(Real::one()),
            )],
        )
        .unwrap();
    let output_id = NetId::new("OUT").unwrap();
    assert_eq!(
        voltage(
            &sweep.points[0].unknowns,
            &sweep.points[0].solution.candidate,
            &output_id,
        ),
        &Phasor::new(
            (Real::one() / Real::from(2)).unwrap(),
            (-Real::one() / Real::from(2)).unwrap(),
        )
    );
}

#[path = "support/symbolic.rs"]
mod symbolic;

/// An undecided rail limit survives every solver admission, including alongside a structural fault.
#[test]
fn admission_graph_diagnostics_reach_ac_and_both_dc_families() {
    use hypercircuit::{RailIntent, RailKind};
    let (mut circuit, _) = common_source();
    circuit.rails.push(RailIntent {
        net: NetId::new("VDD").unwrap(),
        kind: RailKind::Power,
        nominal_voltage: None,
        max_current: Some(symbolic::symbolic_zero()),
    });
    use hypercircuit::{DeviceLoweringIssue, DiodeNewtonSolveError, MosfetNewtonSolveError};
    for duplicate_ground in [false, true] {
        let report = circuit.validate();
        use hypercircuit::CircuitValidationIssue as Issue;
        let mut expected = vec![];
        if duplicate_ground {
            expected.extend([
                Issue::DuplicateNet(NetId::new("GND").unwrap()),
                Issue::MultipleGroundNets,
            ]);
        }
        expected.push(Issue::IndeterminateRailCurrent(NetId::new("VDD").unwrap()));
        assert_eq!(report.issues, expected);
        assert_eq!(
            circuit.lower_ac_devices(Real::one(), &[]),
            Err(AcAnalysisError::UnresolvedCircuit(report.clone()))
        );
        let issues = vec![DeviceLoweringIssue::UnresolvedCircuit(report)];
        assert_eq!(
            circuit.solve_mosfet_dc(&Default::default(), &BTreeMap::new()),
            Err(MosfetNewtonSolveError::LinearLowering(issues.clone()))
        );
        assert_eq!(
            circuit.solve_diode_dc(&Default::default(), &BTreeMap::new()),
            Err(DiodeNewtonSolveError::LinearLowering(issues))
        );
        if !duplicate_ground {
            circuit.nets.push(circuit.nets[0].clone());
        }
    }
    circuit.rails.clear();
    assert_eq!(
        circuit.lower_ac_devices(Real::one(), &[]),
        Err(AcAnalysisError::InvalidCircuit)
    );
    assert_eq!(
        circuit.shockley_diodes(),
        Err(DiodeNewtonSolveError::InvalidCircuit)
    );
    assert_eq!(
        circuit.square_law_mosfets(),
        Err(MosfetNewtonSolveError::InvalidCircuit)
    );
}

/// A refused frequency sign must not diagnose a proved zero.
#[test]
fn admission_ac_frequency_refusal() {
    let (circuit, _) = rc_low_pass();
    assert_eq!(
        circuit.ac_sweep([Real::one(), symbolic::symbolic_zero()], &[]),
        Err(AcAnalysisError::IndeterminateAngularFrequency)
    );
}

/// Keep the failed sign and parameter name through lowering and system construction.
#[test]
fn admission_ac_passive_sign_refusal() {
    for (kind, name) in [
        (DeviceModelKind::Resistor, "conductance"),
        (DeviceModelKind::Resistor, "resistance"),
        (DeviceModelKind::Capacitor, "capacitance"),
        (DeviceModelKind::Inductor, "inductance"),
    ] {
        let (mut circuit, _) = rc_low_pass();
        circuit.device_models[1].kind = kind;
        let parameter = &mut circuit.device_models[1].parameters[0];
        parameter.name = name.into();
        parameter.value = symbolic::symbolic_zero();
        let component = ComponentId::new("R1").unwrap();
        let issues = vec![AcDeviceLoweringIssue::IndeterminateParameter {
            component: component.clone(),
            parameter: name.into(),
        }];
        let report = circuit.lower_ac_devices(Real::one(), &[]).unwrap();
        assert_eq!(report.issues, issues);
        assert_eq!(report.stamps.len(), 2);
        assert_eq!(
            circuit.ac_mna_at(Real::one(), &[]),
            Err(AcAnalysisError::Incomplete(issues))
        );
        circuit.device_models[1].parameters[0].value = Real::zero();
        assert_eq!(
            circuit.lower_ac_devices(Real::one(), &[]).unwrap().issues,
            [AcDeviceLoweringIssue::InvalidParameter {
                component,
                parameter: name.into()
            }]
        );
    }
}

/// A spare terminal cannot become the resistor's positive node after an optional pin is omitted.
#[test]
fn admission_optional_terminal_does_not_shift_primitive_roles() {
    use hypercircuit::{DeviceLoweringIssue, TransientStepError};
    for index in [1, 2] {
        let (mut circuit, _) = rc_low_pass();
        circuit.transient_policy = TransientPolicy::Trapezoidal;
        circuit.device_models[0]
            .parameters
            .push(parameter("voltage", Real::one(), "V"));
        circuit.device_models[index].pins[0].optional = true;
        circuit.device_models[index].pins.extend(pins(&["aux"]));
        circuit.instances[index].pins[0].pin = PinRef::new("aux").unwrap();
        let component = circuit.instances[index].component.clone();
        assert!(circuit.validate().is_valid());
        assert_eq!(
            circuit.lower_ac_devices(Real::one(), &[]).unwrap().issues,
            [AcDeviceLoweringIssue::MissingPins {
                component: component.clone(),
                required: 2
            }]
        );
        let missing = vec![DeviceLoweringIssue::MissingPins {
            component,
            required: 2,
        }];
        assert_eq!(circuit.lower_linear_devices().issues, missing);
        assert_eq!(
            circuit.transient_step(Real::one(), &Default::default()),
            Err(TransientStepError::Incomplete(missing))
        );
    }
}

/// Clearing the final proposal must invalidate diode promotion without unwinding.
#[test]
fn admission_missing_diode_history() {
    let (circuit, _) = shockley_low_pass();
    let mut dc = circuit
        .solve_diode_dc(&DiodeNewtonPolicy::default(), &BTreeMap::new())
        .unwrap();
    dc.iterations.clear();
    assert_eq!(
        AcOperatingPoint::from_diode_newton(&dc),
        Err(AcOperatingPointError::InconsistentEvidence)
    );
}

/// An empty attempt list cannot establish a converged MOSFET bias.
#[test]
fn admission_missing_mosfet_history() {
    let (circuit, _) = common_source();
    let mut dc = circuit
        .solve_mosfet_dc(&MosfetNewtonPolicy::default(), &BTreeMap::new())
        .unwrap();
    dc.iterations.clear();
    assert_eq!(
        AcOperatingPoint::from_mosfet_newton(&dc),
        Err(AcOperatingPointError::InconsistentEvidence)
    );
}

/// Replacing even both public copies of a candidate must invalidate the solver receipt.
#[test]
fn admission_edited_bias_candidate() {
    let (circuit, _) = common_source();
    let mut dc = circuit
        .solve_mosfet_dc(&MosfetNewtonPolicy::default(), &BTreeMap::new())
        .unwrap();
    dc.candidate[0] = Real::zero();
    dc.iterations
        .last_mut()
        .unwrap()
        .candidate
        .clone_from(&dc.candidate);
    assert_eq!(
        AcOperatingPoint::from_mosfet_newton(&dc),
        Err(AcOperatingPointError::InconsistentEvidence)
    );
}

/// A changed load with identical device and net names invalidates the original DC point.
#[test]
fn admission_changed_bias_law() {
    let (mut circuit, _) = common_source();
    let dc = circuit
        .solve_mosfet_dc(&MosfetNewtonPolicy::default(), &BTreeMap::new())
        .unwrap();
    let point = AcOperatingPoint::from_mosfet_newton(&dc).unwrap();
    let policy = MosfetNewtonPolicy::default();
    assert_eq!(point.voltage_tolerance(), &policy.voltage_tolerance);
    assert_eq!(point.current_tolerance(), &policy.current_tolerance);
    let mut reordered = circuit.clone();
    reordered.instances.reverse();
    assert!(
        reordered
            .small_signal_ac_mna_at(Real::one(), &[], &point)
            .unwrap()
            .solve_exact()
            .unwrap()
            .replay
            .accepted
    );
    circuit.device_models[1].parameters[0].value = Real::from(2);
    assert_eq!(
        circuit.small_signal_ac_mna_at(Real::one(), &[], &point),
        Err(AcAnalysisError::BiasMismatch)
    );
    let fresh = circuit.solve_mosfet_dc(&policy, &BTreeMap::new()).unwrap();
    let fresh = AcOperatingPoint::from_mosfet_newton(&fresh).unwrap();
    assert_eq!(
        fresh.voltage(&NetId::new("DRAIN").unwrap()),
        Some(&Real::from(4))
    );
    let sweep = circuit
        .small_signal_ac_sweep(
            [Real::one()],
            &[AcExcitation::new(
                ComponentId::new("VG1").unwrap(),
                Phasor::real(Real::one()),
            )],
            &fresh,
        )
        .unwrap();
    assert_eq!(
        sweep.points[0].net_voltage(&NetId::new("DRAIN").unwrap()),
        Some(&Phasor::real(Real::from(-2)))
    );
    circuit.device_models[1].parameters[0].value = Real::one();
    circuit.instances[0].parameters[0].value = Real::from(6);
    assert_eq!(
        circuit.small_signal_ac_mna_at(Real::one(), &[], &point),
        Err(AcAnalysisError::BiasMismatch)
    );
    circuit.instances[0].parameters[0].value = Real::from(5);
    circuit.device_models[2].parameters[0].value = Real::from(3);
    let unqualified = AcDeviceLoweringIssue::UncertifiedOperatingPoint {
        component: ComponentId::new("M1").unwrap(),
        required: AcOperatingPointDeviceKind::SquareLawMosfet,
    };
    assert_eq!(
        circuit
            .lower_small_signal_ac_devices(Real::one(), &[], &point)
            .unwrap()
            .issues,
        std::slice::from_ref(&unqualified)
    );
    circuit.device_models[2].parameters[0].value = Real::one();
    circuit.instances[3].pins[1].net = NetId::new("VDD").unwrap();
    assert_eq!(
        circuit.small_signal_ac_mna_at(Real::one(), &[], &point),
        Err(AcAnalysisError::Incomplete(vec![unqualified]))
    );
}

/// A denied solver scope must stop complex replay as well as elimination.
#[test]
fn admission_denied_complex_solve() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};
    let (circuit, _) = rc_low_pass();
    let system = circuit.ac_mna_at(Real::one(), &[]).unwrap();
    let solved = system.solve_exact().unwrap();
    let denied = with_budget(WorkBudget::ZERO, || {
        let receipt = consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
        let err = hypercircuit::CircuitError::WorkDenied(receipt);
        assert_eq!(system.replay_candidate(&solved.candidate), Err(err.clone()));
        assert_eq!(system.solve_exact(), Err(err.clone()));
        let failure = circuit.ac_mna_at(Real::one(), &[]).unwrap_err();
        assert_eq!(failure, AcAnalysisError::Circuit(err));
        use std::error::Error;
        assert_eq!(
            failure
                .source()
                .and_then(Error::source)
                .and_then(|e| e.downcast_ref::<hypersolve::work_budget::BudgetExceeded>()),
            Some(&receipt)
        );
    });
    assert_eq!(
        denied.result.unwrap_err().kind(),
        WorkKind::AlgebraicPromotion
    );
    assert_eq!(system.solve_exact().unwrap(), solved);
}

/// A tolerance-qualified junction cannot be promoted as exact or applied to another law.
#[test]
fn admission_diode_qualification_and_identity_survive_promotion() {
    let (mut circuit, _) = shockley_low_pass();
    let dc = circuit
        .solve_diode_dc(&Default::default(), &BTreeMap::new())
        .unwrap();
    assert!(!dc.replay.exact_zero);
    let point = AcOperatingPoint::from_diode_newton(&dc).unwrap();
    let mut edited = dc.clone();
    edited.used_lossy_linearization = false;
    assert_eq!(
        AcOperatingPoint::from_diode_newton(&edited),
        Err(AcOperatingPointError::InconsistentEvidence)
    );
    let mut edited = dc;
    edited.replay.exact_zero = true;
    edited.iterations.last_mut().unwrap().replay.exact_zero = true;
    let failure = AcAnalysisError::from(AcOperatingPoint::from_diode_newton(&edited).unwrap_err());
    assert_eq!(
        std::error::Error::source(&failure)
            .unwrap()
            .downcast_ref::<AcOperatingPointError>(),
        Some(&AcOperatingPointError::InconsistentEvidence)
    );
    circuit.device_models[2].parameters[0].value = Real::one();
    assert_eq!(
        circuit
            .lower_small_signal_ac_devices(Real::one(), &[], &point)
            .unwrap()
            .issues,
        [AcDeviceLoweringIssue::UncertifiedOperatingPoint {
            component: ComponentId::new("D1").unwrap(),
            required: AcOperatingPointDeviceKind::ShockleyDiode
        }]
    );
}

/// Accepting the residual on the last iteration does not establish the update test.
#[test]
fn admission_iteration_limit_cannot_be_relabelled_as_converged() {
    let (circuit, _) = common_source();
    let mut dc = circuit
        .solve_mosfet_dc(
            &MosfetNewtonPolicy {
                maximum_iterations: 2,
                ..Default::default()
            },
            &BTreeMap::new(),
        )
        .unwrap();
    assert_eq!(dc.status, MosfetNewtonStatus::IterationLimit);
    assert!(dc.replay.accepted);
    dc.status = MosfetNewtonStatus::Converged;
    assert_eq!(
        AcOperatingPoint::from_mosfet_newton(&dc),
        Err(AcOperatingPointError::InconsistentEvidence)
    );
}

/// Rechecking a bias preserves a source failure even when the AC drive itself is valid.
#[test]
fn admission_dc_waveform_failure_survives_small_signal_lowering() {
    use hypercircuit::{
        DeviceLoweringIssue, SourceStimulus, SourceWaveform, SourceWaveformEvaluationError,
    };
    let (mut circuit, _) = common_source();
    let dc = circuit
        .solve_mosfet_dc(&Default::default(), &BTreeMap::new())
        .unwrap();
    let point = AcOperatingPoint::from_mosfet_newton(&dc).unwrap();
    let component = ComponentId::new("VG1").unwrap();
    circuit.source_stimuli.push(SourceStimulus {
        component: component.clone(),
        waveform: SourceWaveform::Step {
            initial: Real::zero(),
            final_value: Real::from(2),
            at: symbolic::symbolic_zero(),
        },
    });
    assert_eq!(
        circuit.small_signal_ac_mna_at(Real::one(), &[], &point),
        Err(AcAnalysisError::BiasLowering(vec![
            DeviceLoweringIssue::Waveform {
                component,
                error: SourceWaveformEvaluationError::IndeterminateTime
            }
        ]))
    );
}
