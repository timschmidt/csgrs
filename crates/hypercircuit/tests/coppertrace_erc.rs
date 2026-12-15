//! CopperTrace supply source counts and functional role diagnostics.

use hypercircuit::{
    AdapterKind, Circuit, CircuitId, CircuitInstance, CircuitInstanceId, CircuitLibrary,
    ComponentId, CopperTraceErcIssue, DesignIntent, DeviceModel, DeviceModelId, DeviceModelKind,
    DevicePin, FunctionalBinding, FunctionalBindingTarget, FunctionalRole,
    FunctionalRoleAssignment, FunctionalRoleTarget, Net, NetId, NetIntent, NetKind, NetScope,
    PinBinding, PinElectricalKind, PinRef, SubcircuitInstance, SubcircuitInstanceId, SupplySource,
    TransientPolicy,
};

/// Create a static definition with no predeclared nets or instances.
fn empty(id: &str) -> Circuit {
    Circuit::new(
        CircuitId::new(id).unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
}

/// Connect the requested number of independent regulator occurrences to the global supply.
fn global_source_library(source_instances: usize) -> (CircuitLibrary, DesignIntent) {
    let source_net = NetId::new("OUT").unwrap();
    let source_model = DeviceModelId::new("regulator").unwrap();
    let source = empty("source")
        .with_net(Net {
            id: source_net.clone(),
            is_ground: false,
        })
        .with_device_model(DeviceModel {
            id: source_model.clone(),
            kind: DeviceModelKind::Custom("regulator".into()),
            pins: vec![DevicePin {
                pin: PinRef::new("OUT").unwrap(),
                kind: PinElectricalKind::PowerOutput,
                optional: false,
            }],
            parameters: Vec::new(),
        })
        .with_instance(CircuitInstance {
            id: CircuitInstanceId::new("U").unwrap(),
            component: ComponentId::new("U").unwrap(),
            part: None,
            model: source_model,
            pins: vec![PinBinding {
                pin: PinRef::new("OUT").unwrap(),
                net: source_net.clone(),
            }],
            parameters: Vec::new(),
        });
    let root_net = NetId::new("VCC").unwrap();
    let mut root = empty("root").with_net(Net {
        id: root_net.clone(),
        is_ground: false,
    });
    for index in 0..source_instances {
        root = root.with_subcircuit(SubcircuitInstance {
            id: SubcircuitInstanceId::new(format!("source-{index}")).unwrap(),
            circuit: source.id.clone(),
            ports: Vec::new(),
            parameter_overrides: Vec::new(),
        });
    }
    let library = CircuitLibrary {
        root: root.id.clone(),
        circuits: vec![root, source],
    };
    let intent = DesignIntent {
        nets: vec![
            NetIntent {
                circuit: CircuitId::new("root").unwrap(),
                net: root_net,
                kind: NetKind::PowerSupply,
                scope: NetScope::Global("VCC".into()),
                net_class: None,
                nominal_value: None,
            },
            NetIntent {
                circuit: CircuitId::new("source").unwrap(),
                net: source_net,
                kind: NetKind::PowerSupply,
                scope: NetScope::Global("VCC".into()),
                net_class: None,
                nominal_value: None,
            },
        ],
        ..DesignIntent::default()
    };
    (library, intent)
}

/// Accept a single power-output pin and distinguish missing and competing sources.
#[test]
fn global_power_supply_requires_exactly_one_elaborated_source() {
    let (one, one_intent) = global_source_library(1);
    assert!(one.coppertrace_erc(&one_intent).is_valid());

    let (zero, zero_intent) = global_source_library(0);
    assert!(
        zero.coppertrace_erc(&zero_intent)
            .issues
            .iter()
            .any(|issue| matches!(
                issue,
                CopperTraceErcIssue::PowerSupplySourceCount { sources, .. }
                    if sources.is_empty()
            ))
    );

    let (two, two_intent) = global_source_library(2);
    assert!(
        two.coppertrace_erc(&two_intent)
            .issues
            .iter()
            .any(|issue| matches!(
                issue,
                CopperTraceErcIssue::PowerSupplySourceCount { sources, .. }
                    if sources.len() == 2
            ))
    );
}

/// Reject a low-pass contract that omits the reference terminal.
#[test]
fn seed_function_contracts_require_their_declared_interface() {
    let input = NetId::new("IN").unwrap();
    let output = NetId::new("OUT").unwrap();
    let circuit = empty("filter")
        .with_net(Net {
            id: input.clone(),
            is_ground: false,
        })
        .with_net(Net {
            id: output.clone(),
            is_ground: false,
        });
    let library = CircuitLibrary {
        root: circuit.id.clone(),
        circuits: vec![circuit],
    };
    let intent = DesignIntent {
        nets: vec![
            NetIntent {
                circuit: CircuitId::new("filter").unwrap(),
                net: input.clone(),
                kind: NetKind::AnalogSignal,
                scope: NetScope::Local,
                net_class: None,
                nominal_value: None,
            },
            NetIntent {
                circuit: CircuitId::new("filter").unwrap(),
                net: output.clone(),
                kind: NetKind::AnalogSignal,
                scope: NetScope::Local,
                net_class: None,
                nominal_value: None,
            },
        ],
        roles: vec![FunctionalRoleAssignment {
            target: FunctionalRoleTarget::Circuit(CircuitId::new("filter").unwrap()),
            role: FunctionalRole::LowpassFilter,
            bindings: vec![
                FunctionalBinding {
                    name: "sig_in".into(),
                    target: FunctionalBindingTarget::Net {
                        circuit: CircuitId::new("filter").unwrap(),
                        net: input,
                    },
                },
                FunctionalBinding {
                    name: "sig_out".into(),
                    target: FunctionalBindingTarget::Net {
                        circuit: CircuitId::new("filter").unwrap(),
                        net: output,
                    },
                },
            ],
            parameters: Default::default(),
        }],
        ..DesignIntent::default()
    };

    assert!(
        library
            .coppertrace_erc(&intent)
            .issues
            .iter()
            .any(|issue| matches!(
                issue,
                CopperTraceErcIssue::MissingRoleBinding { binding, .. }
                    if binding == "reference"
            ))
    );
}

/// Count an elaborated supply once when two root declarations name it.
#[test]
fn root_aliases_share_the_same_source_count() {
    let (mut library, mut intent) = global_source_library(1);
    let mut alias = intent.nets[0].clone();
    alias.net = NetId::new("supply-alias").unwrap();
    library.circuits[0].nets.push(Net {
        id: alias.net.clone(),
        is_ground: false,
    });
    intent.nets.push(alias);
    assert!(library.coppertrace_erc(&intent).is_valid());
}

/// Reference a definition-local net through a named role terminal.
fn terminal(circuit: &CircuitId, name: &str, net: &str) -> FunctionalBinding {
    FunctionalBinding {
        name: name.into(),
        target: FunctionalBindingTarget::Net {
            circuit: circuit.clone(),
            net: NetId::new(net).unwrap(),
        },
    }
}

/// Use a shared output and one input rail. The only physical source is the input boundary.
fn regulator_library(count: usize) -> (CircuitLibrary, DesignIntent) {
    let (mut library, mut intent) = global_source_library(count);
    library.circuits[1].device_models[0].pins[0].kind = PinElectricalKind::Passive;
    let root = library.root.clone();
    for (name, kind) in [("VIN", NetKind::PowerSupply), ("GND", NetKind::Ground)] {
        let net = NetId::new(name).unwrap();
        library.circuits[0].nets.push(Net {
            id: net.clone(),
            is_ground: kind == NetKind::Ground,
        });
        intent.nets.push(NetIntent {
            circuit: root.clone(),
            net,
            kind,
            scope: NetScope::Local,
            net_class: None,
            nominal_value: None,
        });
    }
    library.circuits[0].ports.push(hypercircuit::CircuitPort {
        id: hypercircuit::PortId::new("in").unwrap(),
        net: NetId::new("VIN").unwrap(),
        direction: hypercircuit::PortDirection::PowerInput,
        optional: false,
    });
    let source = library.circuits[1].id.clone();
    intent.roles.push(FunctionalRoleAssignment {
        target: FunctionalRoleTarget::Circuit(source.clone()),
        role: FunctionalRole::BuckRegulator,
        bindings: vec![
            terminal(&root, "vin", "VIN"),
            terminal(&source, "vout", "OUT"),
            terminal(&root, "ref", "GND"),
        ],
        parameters: Default::default(),
    });
    assert!(intent.validate(&library).is_valid());
    (library, intent)
}

/// Select the output through the model pin, independent of the physical source classification.
fn pin_output(intent: &mut DesignIntent, library: &CircuitLibrary) {
    intent.roles[0].bindings[1].target = FunctionalBindingTarget::Pin {
        circuit: library.circuits[1].id.clone(),
        instance: CircuitInstanceId::new("U").unwrap(),
        pin: PinRef::new("OUT").unwrap(),
    };
}

/// Repeated definitions contribute one independent regulator per instantiated path.
#[test]
fn guard_regulator_occurrences_are_distinct() {
    let (one, intent) = regulator_library(1);
    assert!(one.coppertrace_erc(&intent).is_valid());
    let (two, intent) = regulator_library(2);
    let report = two.coppertrace_erc(&intent);
    let expected = two.circuits[0]
        .subcircuits
        .iter()
        .map(|child| SupplySource::FunctionalRole {
            target: intent.roles[0].target.clone(),
            path: vec![child.id.clone()],
            role: FunctionalRole::BuckRegulator,
        })
        .collect();
    assert_eq!(
        report.issues,
        [CopperTraceErcIssue::PowerSupplySourceCount {
            net: NetId::new("VCC").unwrap(),
            sources: expected
        }]
    );
}

/// Two different role subjects on the same parent remain distinct even with identical roles.
#[test]
fn guard_regulator_targets_are_distinct() {
    let (library, mut intent) = regulator_library(2);
    let template = intent.roles.pop().unwrap();
    for child in &library.circuits[0].subcircuits {
        let mut assignment = template.clone();
        assignment.target = FunctionalRoleTarget::Subcircuit {
            circuit: library.root.clone(),
            instance: child.id.clone(),
        };
        assignment.bindings[1] = terminal(&library.root, "vout", "VCC");
        intent.roles.push(assignment);
    }
    let report = library.coppertrace_erc(&intent);
    let expected = intent
        .roles
        .iter()
        .map(|role| SupplySource::FunctionalRole {
            target: role.target.clone(),
            path: vec![],
            role: FunctionalRole::BuckRegulator,
        })
        .collect();
    assert_eq!(
        report.issues,
        [CopperTraceErcIssue::PowerSupplySourceCount {
            net: NetId::new("VCC").unwrap(),
            sources: expected
        }]
    );
}

/// Referencing the root's output cannot instantiate an unused regulator definition.
#[test]
fn guard_unused_role_never_drives_root() {
    let (library, mut intent) = regulator_library(0);
    intent.roles[0].bindings[1] = terminal(&library.root, "out", "VCC");
    let report = library.coppertrace_erc(&intent);
    assert_eq!(
        report.issues,
        [CopperTraceErcIssue::PowerSupplySourceCount {
            net: NetId::new("VCC").unwrap(),
            sources: vec![],
        }]
    );
}

/// A regulator contract can identify its output via an ordinary passive pin.
#[test]
fn guard_pin_bound_regulator_counts_as_fallback() {
    let (library, mut intent) = regulator_library(1);
    pin_output(&mut intent, &library);
    assert!(library.coppertrace_erc(&intent).is_valid());
}

/// A pin endpoint cannot hide that a reference terminal is wired to a supply.
#[test]
fn guard_pin_bound_reference_is_checked_against_its_net_kind() {
    let (library, mut intent) = regulator_library(1);
    pin_output(&mut intent, &library);
    let pin = intent.roles[0].bindings[1].target.clone();
    intent.roles[0].bindings[2].target = pin;
    intent.roles[0].bindings[1] = terminal(&library.root, "output", "VCC");
    let report = library.coppertrace_erc(&intent);
    assert_eq!(
        report.issues,
        [CopperTraceErcIssue::RoleBindingKindMismatch {
            target: intent.roles[0].target.clone(),
            role: FunctionalRole::BuckRegulator,
            binding: "reference".into(),
            expected: hypercircuit::RoleNetKind::Ground,
            actual: NetKind::PowerSupply,
        }]
    );
}

/// Aliases for one required terminal cannot be selected by vector order.
#[test]
fn guard_two_names_for_one_terminal_are_ambiguous() {
    let (library, mut intent) = regulator_library(1);
    intent.roles[0]
        .bindings
        .push(terminal(&library.root, "input", "GND"));
    assert_eq!(
        library.coppertrace_erc(&intent).issues,
        [CopperTraceErcIssue::AmbiguousRoleBinding {
            target: intent.roles[0].target.clone(),
            binding: "input".into()
        }]
    );
}

/// Accept the same ground spelling that the physical handoff maps to a reference.
#[test]
fn guard_native_and_physical_ground_aliases_agree() {
    let (library, mut intent) = regulator_library(1);
    intent.roles[0].bindings[2].name = "ground".into();
    assert!(library.coppertrace_erc(&intent).is_valid());
}

/// A declared optional pin can carry provenance while lacking a connection for ERC.
#[test]
fn guard_unbound_role_pin_is_incomplete_evidence() {
    let (mut library, mut intent) = regulator_library(1);
    pin_output(&mut intent, &library);
    let pin = intent.roles[0].bindings[1].target.clone();
    intent.roles[0].bindings[2].target = pin;
    intent.roles[0].bindings[1] = terminal(&library.root, "output", "VCC");
    library.circuits[1].device_models[0].pins[0].optional = true;
    library.circuits[1].instances[0].pins.clear();
    assert!(intent.validate(&library).is_valid());
    assert_eq!(
        library.coppertrace_erc(&intent).issues,
        [CopperTraceErcIssue::UnconnectedRolePin {
            target: intent.roles[0].target.clone(),
            binding: "reference".into()
        }]
    );
}

/// Missing supply classification is not positive evidence for the input contract.
#[test]
fn guard_undeclared_input_kind_cannot_pass_a_supply_contract() {
    let (library, mut intent) = regulator_library(1);
    intent.nets.retain(|n| n.net.as_str() != "VIN");
    assert_eq!(
        library.coppertrace_erc(&intent).issues,
        [CopperTraceErcIssue::MissingRoleNetKind {
            target: intent.roles[0].target.clone(),
            binding: "input".into(),
            expected: hypercircuit::RoleNetKind::Supply
        }]
    );
}

/// A shunt power rating must carry power dimensions even when the attribute name is correct.
#[test]
fn guard_current_sense_attributes_retain_their_dimensions() {
    use hypercircuit::{
        DimensionedValue, PartClass, PartRef, PartSelectionIntent, QuantityDimension,
        ResolvedPartEvidence,
    };
    let (mut library, mut intent) = regulator_library(1);
    let part = PartRef::new("test-shunt").unwrap();
    library.circuits[1].instances[0].part = Some(part.clone());
    let circuit = library.circuits[1].id.clone();
    let instance = library.circuits[1].instances[0].id.clone();
    intent.roles.push(FunctionalRoleAssignment {
        target: FunctionalRoleTarget::Instance {
            circuit: circuit.clone(),
            instance: instance.clone(),
        },
        role: FunctionalRole::CurrentSenseResistor,
        bindings: vec![
            terminal(&library.root, "input", "VIN"),
            terminal(&circuit, "output", "OUT"),
        ],
        parameters: Default::default(),
    });
    intent.resolved_parts.push(ResolvedPartEvidence {
        circuit,
        instance,
        class: PartClass::Resistor,
        selection: PartSelectionIntent::Alias("shunt".into()),
        resolved: part,
        artifact_digest: None,
        policy: Default::default(),
        attributes: std::collections::BTreeMap::from([
            (
                "resistance".into(),
                DimensionedValue::new(1.into(), QuantityDimension::Resistance, "ohm"),
            ),
            (
                "tolerance".into(),
                DimensionedValue::new(1.into(), QuantityDimension::Dimensionless, "%"),
            ),
            (
                "power-rating".into(),
                DimensionedValue::new(1.into(), QuantityDimension::Power, "W"),
            ),
        ]),
    });
    assert!(library.coppertrace_erc(&intent).is_valid());
    intent.resolved_parts[0].attributes.insert(
        "power-rating".into(),
        DimensionedValue::new(1.into(), QuantityDimension::Length, "mm"),
    );
    assert_eq!(
        library.coppertrace_erc(&intent).issues,
        [CopperTraceErcIssue::CurrentSenseDimensionMismatch {
            target: intent.roles[1].target.clone(),
            attribute: "power-rating".into(),
            actual: QuantityDimension::Length
        }]
    );
}

/// One root role with no child selector cannot choose between independent outputs of a definition.
#[test]
fn guard_cross_definition_output_cannot_fan_out_without_a_selector() {
    let (library, mut intent) = regulator_library(2);
    intent.nets.remove(0);
    intent.nets[0].scope = NetScope::Local;
    intent.roles[0].target = FunctionalRoleTarget::Circuit(library.root.clone());
    let report = library.coppertrace_erc(&intent);
    assert_eq!(
        report.issues,
        [
            CopperTraceErcIssue::UnresolvedRoleOutput {
                target: intent.roles[0].target.clone(),
                path: vec![],
                circuit: CircuitId::new("source").unwrap(),
                net: NetId::new("OUT").unwrap(),
            },
            CopperTraceErcIssue::PowerSupplySourceCount {
                net: NetId::new("source-0/OUT").unwrap(),
                sources: vec![],
            },
            CopperTraceErcIssue::PowerSupplySourceCount {
                net: NetId::new("source-1/OUT").unwrap(),
                sources: vec![],
            },
        ]
    );

    // Select each occurrence by its direct instance, with the same child-local binding.
    let template = intent.roles.pop().unwrap();
    for child in &library.circuits[0].subcircuits {
        let mut assignment = template.clone();
        assignment.target = FunctionalRoleTarget::Subcircuit {
            circuit: library.root.clone(),
            instance: child.id.clone(),
        };
        intent.roles.push(assignment);
    }
    assert!(library.coppertrace_erc(&intent).is_valid());
}

/// Removing a child port from the flat view must preserve its declared ground obligation.
#[test]
fn guard_eliminated_ground_port_retains_its_scope() {
    let (mut library, intent) = global_source_library(1);
    library.circuits[1].ports.push(hypercircuit::CircuitPort {
        id: hypercircuit::PortId::new("ref").unwrap(),
        net: NetId::new("OUT").unwrap(),
        direction: hypercircuit::PortDirection::Ground,
        optional: true,
    });
    assert!(library.validate().is_valid());
    assert_eq!(
        library.coppertrace_erc(&intent).issues,
        [CopperTraceErcIssue::ChildGroundPortOnSignal {
            path: vec![library.circuits[0].subcircuits[0].id.clone()],
            port: hypercircuit::PortId::new("ref").unwrap(),
            net: NetId::new("VCC").unwrap()
        }]
    );
}

/// A child ground marker can turn a locally unmarked power rail into a reference after joining.
#[test]
fn guard_supplied_root_cannot_be_grounded_by_a_child() {
    let (mut library, mut intent) = global_source_library(1);
    intent.nets.pop();
    intent.nets[0].scope = NetScope::Local;
    let port = hypercircuit::PortId::new("ref").unwrap();
    library.circuits[1].nets[0].is_ground = true;
    library.circuits[1].ports.push(hypercircuit::CircuitPort {
        id: port.clone(),
        net: NetId::new("OUT").unwrap(),
        direction: hypercircuit::PortDirection::Ground,
        optional: false,
    });
    library.circuits[0].subcircuits[0]
        .ports
        .push(hypercircuit::SubcircuitPortBinding {
            port,
            net: NetId::new("VCC").unwrap(),
        });
    assert!(library.flatten_with_intent(&intent).unwrap().circuit.nets[0].is_ground);
    assert_eq!(
        library.coppertrace_erc(&intent).issues,
        [CopperTraceErcIssue::SupplyOnGround(
            NetId::new("VCC").unwrap()
        )]
    );
}

/// Physical power pins supersede matching role evidence without counting a source twice.
#[test]
fn physical_source_precedes_its_contract() {
    let (mut library, intent) = regulator_library(1);
    library.circuits[1].device_models[0].pins[0].kind = PinElectricalKind::PowerOutput;
    assert!(library.coppertrace_erc(&intent).is_valid());
}

/// Report the same conflicting occurrence paths from decoded hierarchy and intent.
#[cfg(feature = "interchange")]
#[test]
fn repeated_role_evidence_survives_native_replay() {
    let (library, intent) = regulator_library(2);
    let report = library.coppertrace_erc(&intent);
    assert!(!report.is_valid());
    let doc = hypercircuit::SemanticDocument::new(empty("start"), None)
        .unwrap()
        .with_circuit_library(library)
        .unwrap()
        .with_design_intent(intent)
        .unwrap();
    let replay = hypercircuit::SemanticDocument::from_json(&doc.to_json_pretty().unwrap()).unwrap();
    assert_eq!(
        replay
            .circuit_library()
            .coppertrace_erc(&replay.design_intent),
        report
    );
}
