//! Hierarchy validation, exact parameter application and flattened electrical identity.

use hypercircuit::{
    AdapterKind, Bus, BusId, BusSlice, BusSliceId, BusSliceOrder, Circuit, CircuitId,
    CircuitInstance, CircuitInstanceId, CircuitLibrary, CircuitLibraryValidationIssue,
    CircuitModuleParameter, CircuitModuleParameterOverride, CircuitModuleParameterTarget,
    CircuitParameter, CircuitPort, CircuitPortType, CircuitValidationIssue, ComponentId,
    DesignIntent, DeviceModel, DeviceModelId, DeviceModelKind, DevicePin, IntentHierarchyError,
    LinearStamp, Net, NetId, NetIntent, NetKind, NetScope, PinBinding, PinElectricalKind, PinRef,
    PortDirection, PortId, PortSignalType, RailIntent, RailKind, Real, SourceStimulus,
    SourceWaveform, SubcircuitInstance, SubcircuitInstanceId, SubcircuitPortBinding,
    TransientPolicy,
};

/// Start with a static DC definition containing no topology.
fn empty(id: &str) -> Circuit {
    Circuit::new(
        CircuitId::new(id).unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
}

/// Reject a bus and a scalar logic signal attached to one parent net.
#[test]
fn typed_hierarchy_rejects_incompatible_signal_shapes_on_one_parent_net() {
    let shared = NetId::new("shared").unwrap();
    let root_port = PortId::new("shared").unwrap();
    let child_port = PortId::new("data").unwrap();
    let child_net = NetId::new("data").unwrap();
    let child = empty("typed-child")
        .with_net(Net {
            id: child_net.clone(),
            is_ground: false,
        })
        .with_port(CircuitPort {
            id: child_port.clone(),
            net: child_net,
            direction: PortDirection::Input,
            optional: false,
        })
        .with_port_type(CircuitPortType {
            port: child_port.clone(),
            signal_type: PortSignalType::Bus { width: Some(8) },
        });
    let root = empty("typed-root")
        .with_net(Net {
            id: shared.clone(),
            is_ground: false,
        })
        .with_port(CircuitPort {
            id: root_port.clone(),
            net: shared.clone(),
            direction: PortDirection::Input,
            optional: false,
        })
        .with_port_type(CircuitPortType {
            port: root_port,
            signal_type: PortSignalType::Logic,
        })
        .with_subcircuit(SubcircuitInstance {
            id: SubcircuitInstanceId::new("u1").unwrap(),
            circuit: child.id.clone(),
            ports: vec![SubcircuitPortBinding {
                port: child_port,
                net: shared,
            }],
            parameter_overrides: Vec::new(),
        });
    let report = CircuitLibrary {
        root: root.id.clone(),
        circuits: vec![root, child],
    }
    .validate();

    assert!(report.issues.iter().any(|issue| matches!(
        issue,
        CircuitLibraryValidationIssue::PortSignalTypeMismatch {
            expected: PortSignalType::Logic,
            actual: PortSignalType::Bus { width: Some(8) },
            ..
        }
    )));
}

/// Reject competing logical shapes before the definition crosses a hierarchy edge.
#[test]
fn one_net_cannot_expose_incompatible_boundary_signal_types() {
    let shared = NetId::new("shared").unwrap();
    let logic = PortId::new("logic").unwrap();
    let circuit = empty("mixed-boundary")
        .with_net(Net {
            id: shared.clone(),
            is_ground: false,
        })
        .with_port(CircuitPort {
            id: logic.clone(),
            net: shared.clone(),
            direction: PortDirection::Input,
            optional: false,
        })
        .with_port_type(CircuitPortType {
            port: logic,
            signal_type: PortSignalType::Logic,
        })
        .with_port(CircuitPort {
            id: PortId::new("analog").unwrap(),
            net: shared,
            direction: PortDirection::Output,
            optional: false,
        });

    assert!(circuit.validate().issues.iter().any(|issue| matches!(
        issue,
        CircuitValidationIssue::IncompatiblePortSignalTypes {
            first: PortSignalType::Logic,
            second: PortSignalType::Real,
            ..
        }
    )));

    let invalid_width = empty("zero-width")
        .with_net(Net {
            id: NetId::new("data").unwrap(),
            is_ground: false,
        })
        .with_port(CircuitPort {
            id: PortId::new("data").unwrap(),
            net: NetId::new("data").unwrap(),
            direction: PortDirection::Input,
            optional: false,
        })
        .with_port_type(CircuitPortType {
            port: PortId::new("data").unwrap(),
            signal_type: PortSignalType::Bus { width: Some(0) },
        });
    assert!(invalid_width.validate().issues.iter().any(|issue| matches!(
        issue,
        CircuitValidationIssue::InvalidPortSignalType(port) if port.as_str() == "data"
    )));
}

/// Build a reusable load with one rail, a sliced bus and an explicit conductance.
fn resistor_module() -> Circuit {
    let signal = NetId::new("signal").unwrap();
    let model = DeviceModelId::new("resistor").unwrap();
    empty("resistor-module")
        .with_net(Net {
            id: signal.clone(),
            is_ground: false,
        })
        .with_port(CircuitPort {
            id: PortId::new("signal").unwrap(),
            net: signal.clone(),
            direction: PortDirection::Passive,
            optional: false,
        })
        .with_bus(Bus {
            id: BusId::new("signal-bus").unwrap(),
            nets: vec![signal.clone()],
        })
        .with_bus_slice(BusSlice {
            id: BusSliceId::new("signal-slice").unwrap(),
            bus: BusId::new("signal-bus").unwrap(),
            offset: 0,
            width: 1,
            order: BusSliceOrder::Forward,
        })
        .with_rail(RailIntent {
            net: signal.clone(),
            nominal_voltage: Some(Real::from(3)),
            max_current: Some(Real::one()),
            kind: RailKind::Reference,
        })
        .with_device_model(DeviceModel {
            id: model.clone(),
            kind: DeviceModelKind::Resistor,
            pins: vec![DevicePin {
                pin: PinRef::new("1").unwrap(),
                kind: PinElectricalKind::Passive,
                optional: false,
            }],
            parameters: Vec::new(),
        })
        .with_instance(CircuitInstance {
            id: CircuitInstanceId::new("R").unwrap(),
            component: ComponentId::new("R").unwrap(),
            part: None,
            model,
            pins: vec![PinBinding {
                pin: PinRef::new("1").unwrap(),
                net: signal.clone(),
            }],
            parameters: Vec::new(),
        })
        .with_stamp(LinearStamp::Conductance {
            component: ComponentId::new("R").unwrap(),
            part: None,
            pos: Some(signal),
            neg: None,
            conductance: Real::from(2),
        })
}

/// Attach the reusable load to a chosen parent net through its required port.
fn child_instance(id: &str, net: &NetId) -> SubcircuitInstance {
    SubcircuitInstance {
        id: SubcircuitInstanceId::new(id).unwrap(),
        circuit: CircuitId::new("resistor-module").unwrap(),
        ports: vec![SubcircuitPortBinding {
            port: PortId::new("signal").unwrap(),
            net: net.clone(),
        }],
        parameter_overrides: Vec::new(),
    }
}

/// Verify scoped identities, shared rails and exact addition of two conductances in MNA.
#[test]
fn reusable_modules_flatten_with_namespaced_ids_and_remapped_mna_stamps() {
    let output = NetId::new("OUT").unwrap();
    let root = empty("root")
        .with_net(Net {
            id: output.clone(),
            is_ground: false,
        })
        .with_subcircuit(child_instance("load-a", &output))
        .with_subcircuit(child_instance("load-b", &output));
    let library = CircuitLibrary {
        root: root.id.clone(),
        circuits: vec![root, resistor_module()],
    };

    assert!(library.validate().is_valid());
    let flattened = library.flatten().unwrap();
    assert!(flattened.subcircuits.is_empty());
    assert_eq!(flattened.instances.len(), 2);
    assert_eq!(flattened.instances[0].id.as_str(), "load-a/R");
    assert_eq!(flattened.instances[1].id.as_str(), "load-b/R");
    assert_eq!(flattened.stamps.len(), 2);
    assert_eq!(flattened.buses.len(), 2);
    assert_eq!(flattened.buses[0].id.as_str(), "load-a/signal-bus");
    assert_eq!(flattened.bus_slices.len(), 2);
    assert_eq!(flattened.bus_slices[1].id.as_str(), "load-b/signal-slice");
    assert_eq!(flattened.rails.len(), 1);
    assert_eq!(flattened.rails[0].net, output);

    let mna = flattened.linear_mna_system().unwrap();
    assert_eq!(mna.matrix, vec![vec![Real::from(4)]]);
}

/// Collect missing connections and a closed cycle without attempting expansion.
#[test]
fn hierarchy_validation_rejects_missing_ports_and_recursive_definitions() {
    let output = NetId::new("OUT").unwrap();
    let root = empty("root")
        .with_net(Net {
            id: output,
            is_ground: false,
        })
        .with_subcircuit(SubcircuitInstance {
            id: SubcircuitInstanceId::new("missing-binding").unwrap(),
            circuit: CircuitId::new("resistor-module").unwrap(),
            ports: Vec::new(),
            parameter_overrides: Vec::new(),
        });
    let missing = CircuitLibrary {
        root: root.id.clone(),
        circuits: vec![root, resistor_module()],
    }
    .validate();
    assert!(missing.issues.iter().any(|issue| matches!(
        issue,
        CircuitLibraryValidationIssue::MissingChildPort { .. }
    )));

    let a = empty("a").with_subcircuit(SubcircuitInstance {
        id: SubcircuitInstanceId::new("b1").unwrap(),
        circuit: CircuitId::new("b").unwrap(),
        ports: Vec::new(),
        parameter_overrides: Vec::new(),
    });
    let b = empty("b").with_subcircuit(SubcircuitInstance {
        id: SubcircuitInstanceId::new("a1").unwrap(),
        circuit: CircuitId::new("a").unwrap(),
        ports: Vec::new(),
        parameter_overrides: Vec::new(),
    });
    let recursive = CircuitLibrary {
        root: a.id.clone(),
        circuits: vec![a, b],
    }
    .validate();
    assert!(
        recursive
            .issues
            .iter()
            .any(|issue| matches!(issue, CircuitLibraryValidationIssue::RecursiveCycle(_)))
    );
}

/// Join two child occurrences through their shared global without synthetic ports.
#[test]
fn authored_globals_join_same_named_nets_without_boundary_ports() {
    let child_global = NetId::new("local-ground-name").unwrap();
    let child = empty("global-child").with_net(Net {
        id: child_global.clone(),
        is_ground: false,
    });
    let root_global = NetId::new("GND").unwrap();
    let root = empty("global-root")
        .with_net(Net {
            id: root_global.clone(),
            is_ground: true,
        })
        .with_subcircuit(SubcircuitInstance {
            id: SubcircuitInstanceId::new("a").unwrap(),
            circuit: child.id.clone(),
            ports: Vec::new(),
            parameter_overrides: Vec::new(),
        })
        .with_subcircuit(SubcircuitInstance {
            id: SubcircuitInstanceId::new("b").unwrap(),
            circuit: child.id.clone(),
            ports: Vec::new(),
            parameter_overrides: Vec::new(),
        });
    let library = CircuitLibrary {
        root: root.id.clone(),
        circuits: vec![root, child],
    };
    let intent = DesignIntent {
        nets: vec![
            NetIntent {
                circuit: CircuitId::new("global-root").unwrap(),
                net: root_global.clone(),
                kind: NetKind::Ground,
                scope: NetScope::Global("GND".into()),
                net_class: None,
                nominal_value: None,
            },
            NetIntent {
                circuit: CircuitId::new("global-child").unwrap(),
                net: child_global.clone(),
                kind: NetKind::Ground,
                scope: NetScope::Global("GND".into()),
                net_class: None,
                nominal_value: None,
            },
        ],
        ..DesignIntent::default()
    };

    let report = library.flatten_with_intent(&intent).unwrap();
    assert_eq!(report.circuit.nets.len(), 1);
    assert_eq!(report.scopes.len(), 2);
    assert_eq!(report.scopes[0].nets[&child_global], root_global);
    assert_eq!(report.scopes[1].nets[&child_global], root_global);
}

/// Reject a port binding that would remove the global identity of a child net.
#[test]
fn global_child_port_cannot_bind_to_a_local_parent_net() {
    let child_net = NetId::new("supply").unwrap();
    let child_port = PortId::new("supply").unwrap();
    let child = empty("global-port-child")
        .with_net(Net {
            id: child_net.clone(),
            is_ground: false,
        })
        .with_port(CircuitPort {
            id: child_port.clone(),
            net: child_net.clone(),
            direction: PortDirection::PowerInput,
            optional: false,
        });
    let local = NetId::new("local").unwrap();
    let root = empty("global-port-root")
        .with_net(Net {
            id: local.clone(),
            is_ground: false,
        })
        .with_subcircuit(SubcircuitInstance {
            id: SubcircuitInstanceId::new("load").unwrap(),
            circuit: child.id.clone(),
            ports: vec![SubcircuitPortBinding {
                port: child_port,
                net: local,
            }],
            parameter_overrides: Vec::new(),
        });
    let library = CircuitLibrary {
        root: root.id.clone(),
        circuits: vec![root, child],
    };
    let intent = DesignIntent {
        nets: vec![NetIntent {
            circuit: CircuitId::new("global-port-child").unwrap(),
            net: child_net,
            kind: NetKind::PowerSupply,
            scope: NetScope::Global("VCC".into()),
            net_class: None,
            nominal_value: None,
        }],
        ..DesignIntent::default()
    };

    assert!(matches!(
        library.flatten_with_intent(&intent),
        Err(IntentHierarchyError::ConflictingGlobalPortBinding { global, .. })
            if global == "VCC"
    ));
}

/// Trace local nets and instances into the corresponding scoped source waveforms.
#[test]
fn flattening_exposes_scope_maps_and_namespaces_source_stimuli() {
    let output = NetId::new("OUT").unwrap();
    let reference = NetId::new("REF").unwrap();
    let model = DeviceModelId::new("current-source").unwrap();
    let source = empty("source-module")
        .with_net(Net {
            id: output.clone(),
            is_ground: false,
        })
        .with_net(Net {
            id: reference.clone(),
            is_ground: true,
        })
        .with_port(CircuitPort {
            id: PortId::new("out").unwrap(),
            net: output.clone(),
            direction: PortDirection::Output,
            optional: false,
        })
        .with_port(CircuitPort {
            id: PortId::new("ref").unwrap(),
            net: reference.clone(),
            direction: PortDirection::Ground,
            optional: false,
        })
        .with_device_model(DeviceModel {
            id: model.clone(),
            kind: DeviceModelKind::CurrentSource,
            pins: vec![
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
            ],
            parameters: Vec::new(),
        })
        .with_instance(CircuitInstance {
            id: CircuitInstanceId::new("I1").unwrap(),
            component: ComponentId::new("I1").unwrap(),
            part: None,
            model,
            pins: vec![
                PinBinding {
                    pin: PinRef::new("+").unwrap(),
                    net: output,
                },
                PinBinding {
                    pin: PinRef::new("-").unwrap(),
                    net: reference,
                },
            ],
            parameters: Vec::new(),
        })
        .with_source_stimulus(SourceStimulus {
            component: ComponentId::new("I1").unwrap(),
            waveform: SourceWaveform::Constant(Real::one()),
        });
    let root_output = NetId::new("ROOT_OUT").unwrap();
    let ground = NetId::new("GND").unwrap();
    let root = empty("source-root")
        .with_net(Net {
            id: root_output.clone(),
            is_ground: false,
        })
        .with_net(Net {
            id: ground.clone(),
            is_ground: true,
        })
        .with_subcircuit(SubcircuitInstance {
            id: SubcircuitInstanceId::new("source-a").unwrap(),
            circuit: source.id.clone(),
            ports: vec![
                SubcircuitPortBinding {
                    port: PortId::new("out").unwrap(),
                    net: root_output.clone(),
                },
                SubcircuitPortBinding {
                    port: PortId::new("ref").unwrap(),
                    net: ground,
                },
            ],
            parameter_overrides: Vec::new(),
        });
    let report = CircuitLibrary {
        root: root.id.clone(),
        circuits: vec![root, source],
    }
    .flatten_with_scopes()
    .unwrap();
    assert_eq!(report.scopes.len(), 1);
    assert_eq!(report.scopes[0].path[0].as_str(), "source-a");
    assert_eq!(
        report.scopes[0].instances[&CircuitInstanceId::new("I1").unwrap()].as_str(),
        "source-a/I1"
    );
    assert_eq!(
        report.scopes[0].nets[&NetId::new("OUT").unwrap()],
        root_output
    );
    assert_eq!(report.circuit.source_stimuli.len(), 1);
    assert_eq!(
        report.circuit.source_stimuli[0].component.as_str(),
        "source-a/I1"
    );
}

/// Give an integer parameter a canonical unit and identifiable source.
fn parameter(name: &str, value: i64, unit: &str, source: &str) -> CircuitParameter {
    CircuitParameter {
        name: name.into(),
        value: Real::from(value),
        unit: unit.into(),
        source: source.into(),
    }
}

/// Declare both required passive terminals for the parameterized load.
fn resistor_pins() -> Vec<DevicePin> {
    ["+", "-"]
        .into_iter()
        .map(|name| DevicePin {
            pin: PinRef::new(name).unwrap(),
            kind: PinElectricalKind::Passive,
            optional: false,
        })
        .collect()
}

/// Route two public resistance settings to distinct instance and model targets.
fn parameterized_resistor_module() -> Circuit {
    let output = NetId::new("OUT").unwrap();
    let reference = NetId::new("REF").unwrap();
    let instance_model = DeviceModelId::new("instance-resistor").unwrap();
    let shared_model = DeviceModelId::new("model-resistor").unwrap();
    let pins = |output: &NetId, reference: &NetId| {
        vec![
            PinBinding {
                pin: PinRef::new("+").unwrap(),
                net: output.clone(),
            },
            PinBinding {
                pin: PinRef::new("-").unwrap(),
                net: reference.clone(),
            },
        ]
    };
    empty("parameterized-resistors")
        .with_net(Net {
            id: output.clone(),
            is_ground: false,
        })
        .with_net(Net {
            id: reference.clone(),
            is_ground: true,
        })
        .with_port(CircuitPort {
            id: PortId::new("out").unwrap(),
            net: output.clone(),
            direction: PortDirection::Passive,
            optional: false,
        })
        .with_port(CircuitPort {
            id: PortId::new("ref").unwrap(),
            net: reference.clone(),
            direction: PortDirection::Ground,
            optional: false,
        })
        .with_device_model(DeviceModel {
            id: instance_model.clone(),
            kind: DeviceModelKind::Resistor,
            pins: resistor_pins(),
            parameters: vec![parameter("resistance", 100, "ohm", "model-fallback")],
        })
        .with_device_model(DeviceModel {
            id: shared_model.clone(),
            kind: DeviceModelKind::Resistor,
            pins: resistor_pins(),
            parameters: vec![parameter("resistance", 20, "ohm", "module-default")],
        })
        .with_instance(CircuitInstance {
            id: CircuitInstanceId::new("R_INSTANCE").unwrap(),
            component: ComponentId::new("R_INSTANCE").unwrap(),
            part: None,
            model: instance_model,
            pins: pins(&output, &reference),
            parameters: vec![parameter("resistance", 10, "ohm", "module-default")],
        })
        .with_instance(CircuitInstance {
            id: CircuitInstanceId::new("R_MODEL").unwrap(),
            component: ComponentId::new("R_MODEL").unwrap(),
            part: None,
            model: shared_model.clone(),
            pins: pins(&output, &reference),
            parameters: Vec::new(),
        })
        .with_module_parameter(CircuitModuleParameter {
            name: "series_resistance".into(),
            default: Real::from(10),
            unit: "ohm".into(),
            source: "module-default".into(),
            targets: vec![CircuitModuleParameterTarget::InstanceParameter {
                instance: CircuitInstanceId::new("R_INSTANCE").unwrap(),
                parameter: "resistance".into(),
            }],
        })
        .with_module_parameter(CircuitModuleParameter {
            name: "shunt_resistance".into(),
            default: Real::from(20),
            unit: "ohm".into(),
            source: "module-default".into(),
            targets: vec![CircuitModuleParameterTarget::ModelParameter {
                model: shared_model,
                parameter: "resistance".into(),
            }],
        })
}

/// Bind both terminals and supply the chosen overrides for one occurrence.
fn parameterized_instance(
    id: &str,
    circuit: &str,
    output: &NetId,
    ground: &NetId,
    overrides: Vec<CircuitModuleParameterOverride>,
) -> SubcircuitInstance {
    SubcircuitInstance {
        id: SubcircuitInstanceId::new(id).unwrap(),
        circuit: CircuitId::new(circuit).unwrap(),
        ports: vec![
            SubcircuitPortBinding {
                port: PortId::new("out").unwrap(),
                net: output.clone(),
            },
            SubcircuitPortBinding {
                port: PortId::new("ref").unwrap(),
                net: ground.clone(),
            },
        ],
        parameter_overrides: overrides,
    }
}

/// Compare custom values and default provenance, then assemble and replay the exact solve.
#[test]
fn exact_module_overrides_apply_to_instance_and_model_parameters_before_mna() {
    let output = NetId::new("OUT").unwrap();
    let ground = NetId::new("GND").unwrap();
    let root = empty("parameter-root")
        .with_net(Net {
            id: output.clone(),
            is_ground: false,
        })
        .with_net(Net {
            id: ground.clone(),
            is_ground: true,
        })
        .with_subcircuit(parameterized_instance(
            "custom",
            "parameterized-resistors",
            &output,
            &ground,
            vec![
                CircuitModuleParameterOverride {
                    parameter: "series_resistance".into(),
                    value: Real::from(2),
                    source: "root.custom.series".into(),
                },
                CircuitModuleParameterOverride {
                    parameter: "shunt_resistance".into(),
                    value: Real::from(4),
                    source: "root.custom.shunt".into(),
                },
            ],
        ))
        .with_subcircuit(parameterized_instance(
            "defaulted",
            "parameterized-resistors",
            &output,
            &ground,
            Vec::new(),
        ));
    let flattened = CircuitLibrary {
        root: root.id.clone(),
        circuits: vec![root, parameterized_resistor_module()],
    }
    .flatten()
    .unwrap();
    let custom = flattened
        .instances
        .iter()
        .find(|instance| instance.id.as_str() == "custom/R_INSTANCE")
        .unwrap();
    assert_eq!(custom.parameters[0].value, Real::from(2));
    assert_eq!(custom.parameters[0].source, "root.custom.series");
    let defaulted = flattened
        .instances
        .iter()
        .find(|instance| instance.id.as_str() == "defaulted/R_INSTANCE")
        .unwrap();
    assert_eq!(defaulted.parameters[0].value, Real::from(10));
    assert_eq!(defaulted.parameters[0].source, "module-default");
    let custom_model = flattened
        .device_models
        .iter()
        .find(|model| model.id.as_str() == "custom/model-resistor")
        .unwrap();
    assert_eq!(custom_model.parameters[0].value, Real::from(4));
    assert_eq!(custom_model.parameters[0].source, "root.custom.shunt");

    let system = flattened.linear_mna_from_devices().unwrap();
    assert_eq!(
        system.matrix[0][0],
        (Real::from(9) / Real::from(10)).unwrap()
    );
    let solution = system.solve_exact().unwrap();
    assert_eq!(solution.candidate, vec![Real::zero()]);
    assert!(solution.replay.accepted);
}

/// Follow one override through a wrapper to the selected grandchild.
#[test]
fn module_parameters_forward_through_nested_subcircuits() {
    let leaf = parameterized_resistor_module();
    let wrapper_output = NetId::new("OUT").unwrap();
    let wrapper_ground = NetId::new("REF").unwrap();
    let wrapper = empty("wrapper")
        .with_net(Net {
            id: wrapper_output.clone(),
            is_ground: false,
        })
        .with_net(Net {
            id: wrapper_ground.clone(),
            is_ground: true,
        })
        .with_port(CircuitPort {
            id: PortId::new("out").unwrap(),
            net: wrapper_output.clone(),
            direction: PortDirection::Passive,
            optional: false,
        })
        .with_port(CircuitPort {
            id: PortId::new("ref").unwrap(),
            net: wrapper_ground.clone(),
            direction: PortDirection::Ground,
            optional: false,
        })
        .with_subcircuit(parameterized_instance(
            "leaf",
            "parameterized-resistors",
            &wrapper_output,
            &wrapper_ground,
            Vec::new(),
        ))
        .with_module_parameter(CircuitModuleParameter {
            name: "forwarded_resistance".into(),
            default: Real::from(7),
            unit: "ohm".into(),
            source: "wrapper-default".into(),
            targets: vec![CircuitModuleParameterTarget::SubcircuitParameter {
                instance: SubcircuitInstanceId::new("leaf").unwrap(),
                parameter: "series_resistance".into(),
            }],
        });
    let output = NetId::new("OUT").unwrap();
    let ground = NetId::new("GND").unwrap();
    let root = empty("nested-root")
        .with_net(Net {
            id: output.clone(),
            is_ground: false,
        })
        .with_net(Net {
            id: ground.clone(),
            is_ground: true,
        })
        .with_subcircuit(parameterized_instance(
            "wrapper-a",
            "wrapper",
            &output,
            &ground,
            vec![CircuitModuleParameterOverride {
                parameter: "forwarded_resistance".into(),
                value: Real::from(3),
                source: "nested-root.override".into(),
            }],
        ));
    let flattened = CircuitLibrary {
        root: root.id.clone(),
        circuits: vec![root, wrapper, leaf],
    }
    .flatten()
    .unwrap();
    let resistor = flattened
        .instances
        .iter()
        .find(|instance| instance.id.as_str() == "wrapper-a/leaf/R_INSTANCE")
        .unwrap();
    assert_eq!(resistor.parameters[0].value, Real::from(3));
    assert_eq!(resistor.parameters[0].source, "nested-root.override");
}

/// Reject stale targets, incompatible units and manual stamps that bypass parameter application.
#[test]
fn parameter_validation_rejects_unknown_units_targets_and_stale_stamps() {
    let mut invalid = parameterized_resistor_module();
    invalid.module_parameters[0].unit = "farad".into();
    invalid.stamps.push(LinearStamp::Conductance {
        component: ComponentId::new("manual").unwrap(),
        part: None,
        pos: Some(NetId::new("OUT").unwrap()),
        neg: Some(NetId::new("REF").unwrap()),
        conductance: Real::one(),
    });
    let report = invalid.validate();
    assert!(report.issues.iter().any(|issue| matches!(
        issue,
        CircuitValidationIssue::ModuleParameterUnitMismatch { .. }
    )));
    assert!(report.issues.iter().any(|issue| matches!(
        issue,
        CircuitValidationIssue::ModuleParametersWithManualStamps
    )));

    let output = NetId::new("OUT").unwrap();
    let ground = NetId::new("GND").unwrap();
    let root = empty("unknown-override")
        .with_net(Net {
            id: output.clone(),
            is_ground: false,
        })
        .with_net(Net {
            id: ground.clone(),
            is_ground: true,
        })
        .with_subcircuit(parameterized_instance(
            "child",
            "parameterized-resistors",
            &output,
            &ground,
            vec![CircuitModuleParameterOverride {
                parameter: "absent".into(),
                value: Real::one(),
                source: "test".into(),
            }],
        ));
    let report = CircuitLibrary {
        root: root.id.clone(),
        circuits: vec![root, parameterized_resistor_module()],
    }
    .validate();
    assert!(report.issues.iter().any(|issue| matches!(
        issue,
        CircuitLibraryValidationIssue::UnknownChildParameter { .. }
    )));
}

/// Preserve parameter declarations and exact override data across native replay.
#[cfg(feature = "interchange")]
#[test]
fn module_parameter_declarations_and_overrides_round_trip_exactly() {
    let output = NetId::new("OUT").unwrap();
    let ground = NetId::new("GND").unwrap();
    let root = empty("serialized-parameters")
        .with_net(Net {
            id: output.clone(),
            is_ground: false,
        })
        .with_net(Net {
            id: ground.clone(),
            is_ground: true,
        })
        .with_subcircuit(parameterized_instance(
            "child",
            "parameterized-resistors",
            &output,
            &ground,
            vec![CircuitModuleParameterOverride {
                parameter: "series_resistance".into(),
                value: (Real::from(5) / Real::from(3)).unwrap(),
                source: "serialized-test".into(),
            }],
        ));
    let json = serde_json::to_string(&root).unwrap();
    assert_eq!(serde_json::from_str::<Circuit>(&json).unwrap(), root);
    let module = parameterized_resistor_module();
    let json = serde_json::to_string(&module).unwrap();
    assert_eq!(serde_json::from_str::<Circuit>(&json).unwrap(), module);
}

/// Shared exact identity that the strict predicate cannot currently resolve.
#[path = "support/symbolic.rs"]
mod symbolic;

/// Place the root first and retain any additional definitions, including unused ones.
fn hierarchy(root: Circuit, children: impl IntoIterator<Item = Circuit>) -> CircuitLibrary {
    CircuitLibrary {
        root: root.id.clone(),
        circuits: std::iter::once(root).chain(children).collect(),
    }
}

/// Instantiate a definition without explicit boundary wiring or parameter overrides.
fn nested(id: &str, child: &Circuit) -> SubcircuitInstance {
    SubcircuitInstance {
        id: SubcircuitInstanceId::new(id).unwrap(),
        circuit: child.id.clone(),
        ports: vec![],
        parameter_overrides: vec![],
    }
}

/// Assign one local net a reusable ground key without changing its physical marker.
fn global(circuit: &Circuit, net: &str, key: &str) -> NetIntent {
    NetIntent {
        circuit: circuit.id.clone(),
        net: NetId::new(net).unwrap(),
        kind: NetKind::Ground,
        scope: NetScope::Global(key.into()),
        net_class: None,
        nominal_value: None,
    }
}

/// Keep the missing-target issue when no child instance exists to receive a parameter.
#[test]
fn guard_forwarding_to_absent_instance_keeps_local_diagnostic() {
    let root = empty("root").with_module_parameter(CircuitModuleParameter {
        name: "resistance".into(),
        default: Real::one(),
        unit: "ohm".into(),
        source: "default".into(),
        targets: vec![CircuitModuleParameterTarget::SubcircuitParameter {
            instance: SubcircuitInstanceId::new("missing").unwrap(),
            parameter: "r".into(),
        }],
    });
    let library = hierarchy(root, []);
    assert!(matches!(library.validate().issues.as_slice(),
        [CircuitLibraryValidationIssue::InvalidCircuit { issues, .. }]
        if matches!(issues.as_slice(), [CircuitValidationIssue::UnknownModuleParameterTarget { .. }])));
    assert!(library.flatten().is_err());
}

/// Exclude unused globals and ignore their ground markers during assembly.
#[test]
fn guard_unused_definition_cannot_add_or_ground_flat_nets() {
    let root = empty("root").with_net(Net {
        id: NetId::new("live").unwrap(),
        is_ground: false,
    });
    let unused = empty("unused")
        .with_net(Net {
            id: NetId::new("off").unwrap(),
            is_ground: true,
        })
        .with_net(Net {
            id: NetId::new("ghost").unwrap(),
            is_ground: false,
        });
    let intent = DesignIntent {
        nets: vec![
            global(&root, "live", "shared"),
            global(&unused, "off", "shared"),
            global(&unused, "ghost", "ghost"),
        ],
        ..Default::default()
    };
    let library = hierarchy(root, [unused]);
    let flat = library.flatten_with_intent(&intent).unwrap();
    assert_eq!(flat.circuit.nets, library.circuits[0].nets);
}

/// Remap buses, ports, device pins, rails and manual stamp terminals together.
#[test]
fn guard_root_aliases_rewrite_all_terminal_references() {
    let mut root = resistor_module();
    let canonical = NetId::new("common").unwrap();
    root.nets.insert(
        0,
        Net {
            id: canonical.clone(),
            is_ground: false,
        },
    );
    root.nets[1].is_ground = true;
    root.rails[0].kind = RailKind::Ground;
    let intent = DesignIntent {
        nets: vec![
            global(&root, "signal", "GND"),
            global(&root, "common", "GND"),
        ],
        ..Default::default()
    };
    let report = hierarchy(root, []).flatten_with_intent(&intent).unwrap();
    assert_eq!(report.root_nets[&NetId::new("signal").unwrap()], canonical);
    let flat = report.circuit;
    assert_eq!(
        flat.nets,
        vec![Net {
            id: canonical.clone(),
            is_ground: true
        }]
    );
    assert_eq!(flat.ports[0].net, canonical);
    assert_eq!(
        flat.buses[0].nets.as_slice(),
        std::slice::from_ref(&canonical)
    );
    assert_eq!(flat.instances[0].pins[0].net, canonical);
    assert_eq!(flat.rails[0].net, canonical);
    assert!(
        matches!(&flat.stamps[0],LinearStamp::Conductance {pos:Some(n),component,..} if *n==canonical && component.as_str()=="R")
    );
}

/// Separate authored slash and percent text from scope boundaries and reserved fallback names.
#[test]
fn guard_generated_nets_never_short_authored_names_or_paths() {
    let local = NetId::new("x/y").unwrap();
    let leaf = empty("leaf").with_net(Net {
        id: local.clone(),
        is_ground: false,
    });
    let wrapper = empty("wrapper").with_subcircuit(nested("b", &leaf));
    let mut root = empty("root")
        .with_subcircuit(nested("a/b", &leaf))
        .with_subcircuit(nested("a", &wrapper))
        .with_subcircuit(nested("a%2Fb", &leaf));
    for name in ["a/b/x/y", "a/b/x%2Fy", "@local/a/b/x%2Fy"] {
        root.nets.push(Net {
            id: NetId::new(name).unwrap(),
            is_ground: false,
        });
    }
    let report = hierarchy(root, [wrapper, leaf])
        .flatten_with_scopes()
        .unwrap();
    assert_eq!(report.circuit.nets.len(), 6);
    let ids = report
        .scopes
        .iter()
        .filter_map(|s| s.nets.get(&local))
        .collect::<std::collections::BTreeSet<_>>();
    assert_eq!(ids.len(), 3);
    assert!(
        report.circuit.nets[..3]
            .iter()
            .all(|n| !ids.contains(&n.id))
    );
    assert_eq!(report.scopes[0].path[0].as_str(), "a/b");
}

/// Keep an explicit child reference marker when a port maps onto an unmarked parent.
#[test]
fn guard_bound_ground_survives_port_elimination() {
    let mut child = resistor_module();
    child.nets[0].is_ground = true;
    child.rails.clear();
    let net = NetId::new("parent").unwrap();
    let root = empty("root")
        .with_net(Net {
            id: net.clone(),
            is_ground: false,
        })
        .with_subcircuit(child_instance("child", &net));
    assert!(hierarchy(root, [child]).flatten().unwrap().nets[0].is_ground);
}

/// Preserve an undecided strict voltage comparison as a rail agreement failure.
#[test]
fn guard_rail_uncertainty_is_not_a_duplicate() {
    let net = NetId::new("parent").unwrap();
    let root = empty("root")
        .with_net(Net {
            id: net.clone(),
            is_ground: false,
        })
        .with_subcircuit(child_instance("child", &net))
        .with_rail(RailIntent {
            net: net.clone(),
            nominal_voltage: Some(Real::from(3) + symbolic::symbolic_zero()),
            max_current: Some(Real::one()),
            kind: RailKind::Reference,
        });
    let error = hierarchy(root, [resistor_module()]).flatten().unwrap_err();
    assert_eq!(
        error,
        hypercircuit::HierarchyError::IndeterminateRailAgreement(net)
    );
}

/// Return the ambient work receipt and allow a fresh attempt on the same library.
#[test]
fn guard_cancelled_hierarchy_can_be_retried() {
    use hypersolve::work_budget::{CancellationToken, WorkBudget, with_cancellable_budget};
    let library = hierarchy(empty("root"), []);
    let token = CancellationToken::new();
    token.cancel();
    let mut error = None;
    let outcome = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        error = library.flatten().err();
    });
    assert!(error.is_some());
    assert_eq!(
        error,
        Some(hypercircuit::HierarchyError::WorkDenied(
            hypercircuit::CircuitError::WorkDenied(outcome.result.unwrap_err())
        ))
    );
    assert_eq!(library.flatten().unwrap(), library.circuits[0]);
}

/// Keep an unresolved current bound distinct from structural rejection.
#[test]
fn guard_unresolved_rail_limit_preserves_the_validation_report() {
    let mut root = resistor_module();
    root.rails[0].max_current = Some(symbolic::symbolic_zero());
    let report = hierarchy(root, []).validate();
    assert!(!report.is_valid());
    assert!(
        matches!(report.issues.as_slice(),[CircuitLibraryValidationIssue::UnresolvedCircuit{issues,..}] if matches!(issues.as_slice(),[CircuitValidationIssue::IndeterminateRailCurrent(_)]))
    );
}

/// Exercise traversal depth independently of the host thread stack, then close a cycle.
#[test]
fn deep_paths_use_heap_frames_and_report_the_closed_cycle() {
    std::thread::Builder::new().stack_size(256*1024).spawn(|| {
        let mut circuits=(0..=300).map(|n| empty(&format!("level-{n:03}"))).collect::<Vec<_>>();
        for i in 0..300 {
            let edge=nested("step",&circuits[i+1]);
            circuits[i].subcircuits.push(edge);
        }
        let mut library=CircuitLibrary{root:circuits[0].id.clone(),circuits};
        let report=library.flatten_with_scopes().unwrap();
        assert_eq!(report.scopes.len(),300);
        assert_eq!(report.scopes[299].path.len(),300);
        let cycle=nested("loop",&library.circuits[0]);
        library.circuits[300].subcircuits.push(cycle);
        assert!(matches!(library.validate().issues.as_slice(),
            [CircuitLibraryValidationIssue::RecursiveCycle(ids)] if ids.len()==302 && ids.first()==Some(&library.root) && ids.last()==ids.first()));
    }).unwrap().join().unwrap();
}

/// A root stamp with a child-like spelling cannot take ownership of a generated component.
#[test]
fn guard_root_stamp_owner_collision() {
    let net = NetId::new("n").unwrap();
    let root = empty("root")
        .with_net(Net {
            id: net.clone(),
            is_ground: false,
        })
        .with_subcircuit(child_instance("u", &net))
        .with_stamp(LinearStamp::Conductance {
            component: ComponentId::new("u/R").unwrap(),
            part: None,
            pos: Some(net),
            neg: None,
            conductance: Real::one(),
        });
    assert_eq!(
        hierarchy(root, [resistor_module()]).flatten().unwrap_err(),
        hypercircuit::HierarchyError::InvalidFlattenedCircuit(vec![
            CircuitValidationIssue::DuplicateComponent(ComponentId::new("u/R").unwrap())
        ])
    );
}

/// A global join must retain the type check even for unbound optional child ports.
#[test]
fn guard_global_type_conflict_across_optional_ports() {
    let typed = |name: &str, signal_type| {
        let port = PortId::new("data").unwrap();
        let net = NetId::new("n").unwrap();
        empty(name)
            .with_net(Net {
                id: net.clone(),
                is_ground: false,
            })
            .with_port(CircuitPort {
                id: port.clone(),
                net,
                direction: PortDirection::Input,
                optional: true,
            })
            .with_port_type(CircuitPortType { port, signal_type })
    };
    let child = typed("child", PortSignalType::Logic);
    let root = typed("root", PortSignalType::Real).with_subcircuit(nested("u", &child));
    let intent = DesignIntent {
        nets: vec![global(&root, "n", "x"), global(&child, "n", "x")],
        ..Default::default()
    };
    assert!(
        matches!(hierarchy(root,[child]).flatten_with_intent(&intent),Err(IntentHierarchyError::Hierarchy(hypercircuit::HierarchyError::InvalidFlattenedCircuit(issues))) if matches!(issues.as_slice(),[CircuitValidationIssue::IncompatiblePortSignalTypes {first:PortSignalType::Real,second:PortSignalType::Logic,..}]))
    );
}

/// The global fallback can itself be an authored name. Reuse the chosen ID in both children.
#[test]
fn global_reservation_survives_prefixed_root_names() {
    let local = NetId::new("local").unwrap();
    let child = empty("child").with_net(Net {
        id: local.clone(),
        is_ground: true,
    });
    let root = empty("root")
        .with_net(Net {
            id: NetId::new("G").unwrap(),
            is_ground: false,
        })
        .with_net(Net {
            id: NetId::new("@global/G").unwrap(),
            is_ground: false,
        })
        .with_subcircuit(nested("a", &child))
        .with_subcircuit(nested("b", &child));
    let intent = DesignIntent {
        nets: vec![global(&child, "local", "G")],
        ..Default::default()
    };
    let report = hierarchy(root, [child])
        .flatten_with_intent(&intent)
        .unwrap();
    assert_eq!(report.circuit.nets.len(), 3);
    assert!(report.circuit.nets[2].is_ground);
    assert_eq!(report.circuit.nets[2].id.as_str(), "@global/G/1");
    assert!(
        report
            .scopes
            .iter()
            .all(|scope| scope.nets[&local] == report.circuit.nets[2].id)
    );
}
