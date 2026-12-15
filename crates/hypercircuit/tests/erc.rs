//! Flat circuit admission, endpoint evidence and release severity policy.

use hypercircuit::{
    AdapterKind, Circuit, CircuitId, CircuitInstance, CircuitInstanceId, ComponentId, DeviceModel,
    DeviceModelId, DeviceModelKind, DevicePin, ErcIssue, ErcRuleDeck, ErcRuleId, ErcSeverity, Net,
    NetId, PinBinding, PinElectricalKind, PinRef, TransientPolicy,
};

/// Start with a static circuit without topology or external drivers.
fn circuit() -> Circuit {
    Circuit::new(
        CircuitId::new("erc").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
}

/// Declare one required pin with the electrical class under test.
fn model(id: &str, kind: PinElectricalKind) -> DeviceModel {
    DeviceModel {
        id: DeviceModelId::new(id).unwrap(),
        kind: DeviceModelKind::Custom(id.into()),
        pins: vec![DevicePin {
            pin: PinRef::new("1").unwrap(),
            kind,
            optional: false,
        }],
        parameters: Vec::new(),
    }
}

/// Bind the single model terminal to the chosen net under a stable instance ID.
fn instance(id: &str, model: &str, net: &NetId) -> CircuitInstance {
    CircuitInstance {
        id: CircuitInstanceId::new(id).unwrap(),
        component: ComponentId::new(id).unwrap(),
        part: None,
        model: DeviceModelId::new(model).unwrap(),
        pins: vec![PinBinding {
            pin: PinRef::new("1").unwrap(),
            net: net.clone(),
        }],
        parameters: Vec::new(),
    }
}

/// Check that only the two active drivers appear in the contention report.
#[test]
fn erc_reports_push_pull_driver_conflicts() {
    let signal = NetId::new("signal").unwrap();
    let circuit = circuit()
        .with_net(Net {
            id: signal.clone(),
            is_ground: false,
        })
        .with_device_model(model("output", PinElectricalKind::Output))
        .with_device_model(model("input", PinElectricalKind::Input))
        .with_instance(instance("U1", "output", &signal))
        .with_instance(instance("U2", "output", &signal))
        .with_instance(instance("U3", "input", &signal));

    assert!(circuit.validate().is_valid());
    let report = circuit.electrical_rule_check();
    assert!(report.issues.iter().any(|issue| matches!(
        issue,
        ErcIssue::MultiplePushPullDrivers { net, drivers }
            if net == &signal && drivers.len() == 2
    )));
}

/// Keep an unpowered load visible until a power-output pin supplies its net.
#[test]
fn erc_distinguishes_unpowered_inputs_from_valid_power_sources() {
    let vcc = NetId::new("VCC").unwrap();
    let unpowered = circuit()
        .with_net(Net {
            id: vcc.clone(),
            is_ground: false,
        })
        .with_device_model(model("load", PinElectricalKind::PowerInput))
        .with_instance(instance("U1", "load", &vcc));
    assert!(
        unpowered
            .electrical_rule_check()
            .issues
            .iter()
            .any(|issue| matches!(issue, ErcIssue::UnpoweredInputs { .. }))
    );

    let powered = unpowered
        .with_device_model(model("supply", PinElectricalKind::PowerOutput))
        .with_instance(instance("VR1", "supply", &vcc));
    assert!(powered.electrical_rule_check().is_valid());
}

/// Compare blocking, warning and omitted findings on exactly the same conflict.
#[test]
fn erc_rule_deck_controls_release_severity_and_suppression() {
    let signal = NetId::new("signal").unwrap();
    let circuit = circuit()
        .with_net(Net {
            id: signal.clone(),
            is_ground: false,
        })
        .with_device_model(model("output", PinElectricalKind::Output))
        .with_instance(instance("U1", "output", &signal))
        .with_instance(instance("U2", "output", &signal));

    let strict = circuit.electrical_rule_check_with(&ErcRuleDeck::default());
    assert!(!strict.is_release_clean());
    assert_eq!(strict.findings[0].severity, ErcSeverity::Error);
    assert_eq!(strict.findings[0].rule, ErcRuleId::MultiplePushPullDrivers);

    let review_deck = ErcRuleDeck::default()
        .with_severity(ErcRuleId::MultiplePushPullDrivers, ErcSeverity::Warning);
    let review = circuit.electrical_rule_check_with(&review_deck);
    assert!(review.is_release_clean());
    assert_eq!(review.findings[0].severity, ErcSeverity::Warning);

    let ignored_deck = ErcRuleDeck::default()
        .with_severity(ErcRuleId::MultiplePushPullDrivers, ErcSeverity::Ignore);
    assert!(
        circuit
            .electrical_rule_check_with(&ignored_deck)
            .findings
            .is_empty()
    );
}

/// Suppression removes policy findings only. A missing model must remain a release blocker.
#[test]
fn guard_unresolved_graph_cannot_pass_an_ignoring_deck() {
    let net = NetId::new("A").unwrap();
    let circuit = circuit()
        .with_net(Net {
            id: net.clone(),
            is_ground: false,
        })
        .with_instance(instance("U", "absent", &net));
    let deck = ErcRuleDeck {
        default_severity: ErcSeverity::Ignore,
        ..Default::default()
    };
    let raw = circuit.electrical_rule_check();
    let review = circuit.electrical_rule_check_with(&deck);
    assert!(!raw.is_valid());
    assert!(!review.is_release_clean());
    assert_eq!(
        raw.issues,
        [ErcIssue::CircuitValidation(circuit.validate())]
    );
    assert_eq!(review.findings.len(), 1);
    assert_eq!(review.findings[0].issue, raw.issues[0]);
    assert_eq!(review.findings[0].severity, ErcSeverity::Error);
    assert_eq!(
        deck.with_severity(ErcRuleId::CircuitValidation, ErcSeverity::Ignore)
            .severity(ErcRuleId::CircuitValidation),
        ErcSeverity::Error
    );
}

/// Local inspection cannot certify unexpanded child wiring without the definitions.
#[test]
fn guard_local_check_requires_flat_connectivity() {
    let circuit = circuit().with_subcircuit(hypercircuit::SubcircuitInstance {
        id: hypercircuit::SubcircuitInstanceId::new("child").unwrap(),
        circuit: CircuitId::new("module").unwrap(),
        ports: vec![],
        parameter_overrides: vec![],
    });
    assert!(circuit.validate().is_valid());
    assert_eq!(
        circuit.electrical_rule_check().issues,
        [ErcIssue::UnexpandedSubcircuit(
            circuit.subcircuits[0].id.clone()
        )]
    );
    assert!(
        !circuit
            .electrical_rule_check_with(&ErcRuleDeck::default())
            .is_release_clean()
    );
}

/// The single-reference marker and an exposed ground terminal must agree before powering a load.
#[test]
fn guard_invalid_ground_port_does_not_excuse_an_unpowered_input() {
    let net = NetId::new("ref").unwrap();
    let mut circuit = circuit()
        .with_net(Net {
            id: net.clone(),
            is_ground: false,
        })
        .with_device_model(model("load", PinElectricalKind::PowerInput))
        .with_instance(instance("U", "load", &net))
        .with_port(hypercircuit::CircuitPort {
            id: hypercircuit::PortId::new("ref").unwrap(),
            net: net.clone(),
            direction: hypercircuit::PortDirection::Ground,
            optional: false,
        });
    let report = circuit.electrical_rule_check();
    assert!(matches!(
        report.issues.as_slice(),
        [
            ErcIssue::UnpoweredInputs { .. },
            ErcIssue::GroundPortOnSignal { .. }
        ]
    ));
    circuit.nets[0].is_ground = true;
    assert!(circuit.electrical_rule_check().is_valid());
}

/// Source and input evidence must remain in declaration order even with identical model keys.
#[test]
fn endpoint_evidence_keeps_the_exact_pin_and_instance_sequence() {
    let net = NetId::new("n").unwrap();
    let mut graph = circuit()
        .with_net(Net {
            id: net.clone(),
            is_ground: false,
        })
        .with_device_model(model("sink", PinElectricalKind::Input))
        .with_device_model(model("unused", PinElectricalKind::NotConnected))
        .with_instance(instance("Z", "sink", &net))
        .with_instance(instance("A", "sink", &net))
        .with_instance(instance("NC", "unused", &net));
    let endpoint = |id: &str, kind| hypercircuit::ErcEndpoint {
        instance: CircuitInstanceId::new(id).unwrap(),
        pin: PinRef::new("1").unwrap(),
        kind,
    };
    let isolated = ErcIssue::BoundNotConnectedPin(endpoint("NC", PinElectricalKind::NotConnected));
    assert_eq!(
        graph.electrical_rule_check().issues,
        [
            isolated.clone(),
            ErcIssue::UndrivenInputs {
                net: net.clone(),
                inputs: vec![
                    endpoint("Z", PinElectricalKind::Input),
                    endpoint("A", PinElectricalKind::Input)
                ],
            }
        ]
    );
    graph.ports.push(hypercircuit::CircuitPort {
        id: hypercircuit::PortId::new("external").unwrap(),
        net,
        direction: hypercircuit::PortDirection::Input,
        optional: false,
    });
    assert_eq!(graph.electrical_rule_check().issues, [isolated]);
}

#[cfg(feature = "layout")]
/// Preserve admission diagnostics through assembly and the optional compatibility path.
#[test]
fn assembly_distinguishes_invalid_graph_and_layout_before_population() {
    use hypercircuit::{
        AssemblyInputIssue, AssemblyOutputs, BoardId, BoardOutline, PcbLayout, PcbStackup, Real,
    };
    let mut board = PcbLayout::new(
        BoardId::new("board").unwrap(),
        BoardOutline::rectangle(Real::from(3), Real::from(2)).unwrap(),
        PcbStackup::single_layer(Real::one(), None),
    );
    let good = circuit();
    let outputs = AssemblyOutputs::try_from((&good, &board)).unwrap();
    assert_eq!(Some(outputs), AssemblyOutputs::from_design(&good, &board));
    board.stackup.layers.clear();
    let invalid =
        good.clone()
            .with_instance(instance("U", "absent", &NetId::new("absent").unwrap()));
    assert_eq!(
        AssemblyOutputs::try_from((&invalid, &board)),
        Err(AssemblyInputIssue::Circuit(invalid.validate()))
    );
    assert_eq!(
        AssemblyOutputs::try_from((&good, &board)),
        Err(AssemblyInputIssue::Layout(board.validate(&good)))
    );
    assert!(AssemblyOutputs::from_design(&invalid, &board).is_none());
    assert!(AssemblyOutputs::from_design(&good, &board).is_none());
}
