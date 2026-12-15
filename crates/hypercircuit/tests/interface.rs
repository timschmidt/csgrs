//! Nominal bundle validation, atomic connection and event addressing.

use hypercircuit::{
    AdapterKind, BundleEndpointId, BundleMemberId, BundlePortBinding, Circuit, CircuitEventCause,
    CircuitEventKind, CircuitEventPhase, CircuitEventRequest, CircuitEventTarget, CircuitId,
    CircuitLibrary, CircuitPort, LogicValue, Modport, ModportId, ModportMember, Net, NetId,
    PortDirection, PortId, PortSignalType, Real, SignalBundle, SignalBundleBindingError,
    SignalBundleEndpoint, SignalBundleId, SignalBundleLibrary, SignalBundleMember,
    SignalBundleValidationIssue, SubcircuitInstance, SubcircuitInstanceId, TransientPolicy,
};

/// Expose a reference port and a supply whose direction varies by endpoint.
fn circuit(id: &str, vcc_direction: PortDirection) -> Circuit {
    let vcc = NetId::new("vcc").unwrap();
    let gnd = NetId::new("gnd").unwrap();
    Circuit::new(
        CircuitId::new(id).unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
    .with_net(Net {
        id: vcc.clone(),
        is_ground: false,
    })
    .with_net(Net {
        id: gnd.clone(),
        is_ground: true,
    })
    .with_port(CircuitPort {
        id: PortId::new("vcc").unwrap(),
        net: vcc,
        direction: vcc_direction,
        optional: false,
    })
    .with_port(CircuitPort {
        id: PortId::new("gnd").unwrap(),
        net: gnd,
        direction: PortDirection::Ground,
        optional: false,
    })
}

/// Reject a binding when the member shape differs from the port type.
#[test]
fn typed_bundle_members_must_match_their_bound_circuit_ports() {
    let board = circuit("typed-board", PortDirection::Input);
    let circuits = CircuitLibrary {
        root: board.id.clone(),
        circuits: vec![board],
    };
    let typed = SignalBundle::new_typed(
        SignalBundleId::new("Power").unwrap(),
        vec![
            SignalBundleMember::new(BundleMemberId::new("vcc").unwrap(), PortSignalType::Logic),
            SignalBundleMember::new(BundleMemberId::new("gnd").unwrap(), PortSignalType::Real),
        ],
    )
    .with_modport(Modport::new(
        ModportId::new("sink").unwrap(),
        vec![
            ModportMember {
                member: BundleMemberId::new("vcc").unwrap(),
                direction: PortDirection::Input,
            },
            ModportMember {
                member: BundleMemberId::new("gnd").unwrap(),
                direction: PortDirection::Ground,
            },
        ],
    ));
    let report = SignalBundleLibrary::new()
        .with_bundle(typed)
        .with_endpoint(endpoint("typed-board", "power", "sink"))
        .validate(&circuits);

    assert!(report.issues.iter().any(|issue| matches!(
        issue,
        SignalBundleValidationIssue::EndpointPortSignalTypeMismatch {
            member,
            expected: PortSignalType::Logic,
            actual: PortSignalType::Real,
            ..
        } if member.as_str() == "vcc"
    )));

    let invalid_width = SignalBundleLibrary::new().with_bundle(SignalBundle::new_typed(
        SignalBundleId::new("Data").unwrap(),
        vec![SignalBundleMember::new(
            BundleMemberId::new("payload").unwrap(),
            PortSignalType::Bus { width: Some(0) },
        )],
    ));
    let report = invalid_width.validate(&circuits);
    assert!(report.issues.iter().any(|issue| matches!(
        issue,
        SignalBundleValidationIssue::InvalidBundleMemberSignalType { member, .. }
            if member.as_str() == "payload"
    )));
}

/// Define matching supply and ground members with source and sink views.
fn power_bundle() -> SignalBundle {
    let source = Modport::new(
        ModportId::new("source").unwrap(),
        vec![
            ModportMember {
                member: BundleMemberId::new("vcc").unwrap(),
                direction: PortDirection::Output,
            },
            ModportMember {
                member: BundleMemberId::new("gnd").unwrap(),
                direction: PortDirection::Ground,
            },
        ],
    );
    let sink = source.dual(ModportId::new("sink").unwrap());
    SignalBundle::new(
        SignalBundleId::new("Power").unwrap(),
        vec![
            BundleMemberId::new("vcc").unwrap(),
            BundleMemberId::new("gnd").unwrap(),
        ],
    )
    .with_modport(source)
    .with_modport(sink)
}

/// Bind both named power members to their like-named boundary ports.
fn endpoint(circuit: &str, endpoint: &str, modport: &str) -> SignalBundleEndpoint {
    SignalBundleEndpoint::new(
        BundleEndpointId::new(endpoint).unwrap(),
        CircuitId::new(circuit).unwrap(),
        SignalBundleId::new("Power").unwrap(),
        ModportId::new(modport).unwrap(),
        vec![
            BundlePortBinding {
                member: BundleMemberId::new("vcc").unwrap(),
                port: PortId::new("vcc").unwrap(),
            },
            BundlePortBinding {
                member: BundleMemberId::new("gnd").unwrap(),
                port: PortId::new("gnd").unwrap(),
            },
        ],
    )
}

/// Check both one-way reversals and the invariance of symmetric roles.
#[test]
fn modport_dual_flips_directional_members_and_retains_symmetric_roles() {
    let bundle = power_bundle();
    let source = bundle.modport(&ModportId::new("source").unwrap()).unwrap();
    let sink = bundle.modport(&ModportId::new("sink").unwrap()).unwrap();

    assert_eq!(
        source.direction(&BundleMemberId::new("vcc").unwrap()),
        Some(PortDirection::Output)
    );
    assert_eq!(
        sink.direction(&BundleMemberId::new("vcc").unwrap()),
        Some(PortDirection::Input)
    );
    assert_eq!(
        sink.direction(&BundleMemberId::new("gnd").unwrap()),
        Some(PortDirection::Ground)
    );
    assert!(PortDirection::Output.is_dual_to(PortDirection::Input));
    assert!(PortDirection::Passive.is_dual_to(PortDirection::Passive));
}

/// Leave the regulator child unwired so connection tests can inspect mutation.
fn power_library() -> (CircuitLibrary, SignalBundleLibrary) {
    let child = circuit("regulator", PortDirection::Output);
    let child_id = child.id.clone();
    let root = circuit("board", PortDirection::Input).with_subcircuit(SubcircuitInstance {
        id: SubcircuitInstanceId::new("u1").unwrap(),
        circuit: child_id,
        ports: Vec::new(),
        parameter_overrides: Vec::new(),
    });
    let circuits = CircuitLibrary {
        root: root.id.clone(),
        circuits: vec![root, child],
    };
    let bundles = SignalBundleLibrary::new()
        .with_bundle(power_bundle())
        .with_endpoint(endpoint("board", "power-in", "sink"))
        .with_endpoint(endpoint("regulator", "power-out", "source"));

    (circuits, bundles)
}

/// Check binding order, idempotence and downstream flattening of the generated ports.
#[test]
fn dual_bundle_endpoints_lower_to_existing_hierarchy_port_bindings() {
    let (mut circuits, bundles) = power_library();
    assert!(bundles.validate(&circuits).is_valid());
    let lowered = bundles
        .bind_subcircuit(
            &mut circuits,
            &CircuitId::new("board").unwrap(),
            &SubcircuitInstanceId::new("u1").unwrap(),
            &BundleEndpointId::new("power-in").unwrap(),
            &BundleEndpointId::new("power-out").unwrap(),
        )
        .unwrap();

    assert_eq!(lowered.len(), 2);
    assert_eq!(lowered[0].port.as_str(), "vcc");
    assert_eq!(lowered[0].net.as_str(), "vcc");
    assert_eq!(lowered[1].port.as_str(), "gnd");
    assert_eq!(lowered[1].net.as_str(), "gnd");
    assert!(circuits.validate().is_valid());
    assert!(circuits.flatten().is_ok());

    // Lowering is idempotent and does not duplicate ordinary port bindings.
    bundles
        .bind_subcircuit(
            &mut circuits,
            &CircuitId::new("board").unwrap(),
            &SubcircuitInstanceId::new("u1").unwrap(),
            &BundleEndpointId::new("power-in").unwrap(),
            &BundleEndpointId::new("power-out").unwrap(),
        )
        .unwrap();
    assert_eq!(circuits.circuits[0].subcircuits[0].ports.len(), 2);
}

/// Diagnose missing members and disagreement between a view and a circuit port.
#[test]
fn validation_reports_incomplete_views_and_endpoint_direction_mismatches() {
    let malformed = SignalBundle::new(
        SignalBundleId::new("Power").unwrap(),
        vec![
            BundleMemberId::new("vcc").unwrap(),
            BundleMemberId::new("gnd").unwrap(),
        ],
    )
    .with_modport(Modport::new(
        ModportId::new("source").unwrap(),
        vec![ModportMember {
            member: BundleMemberId::new("vcc").unwrap(),
            direction: PortDirection::Output,
        }],
    ));
    let board = circuit("board", PortDirection::Input);
    let circuits = CircuitLibrary {
        root: board.id.clone(),
        circuits: vec![board],
    };
    let bundles = SignalBundleLibrary::new()
        .with_bundle(malformed)
        .with_endpoint(endpoint("board", "power", "source"));
    let report = bundles.validate(&circuits);

    assert!(report.issues.iter().any(|issue| matches!(
        issue,
        SignalBundleValidationIssue::MissingModportMember { member, .. }
            if member.as_str() == "gnd"
    )));
    assert!(report.issues.iter().any(|issue| matches!(
        issue,
        SignalBundleValidationIssue::EndpointPortDirectionMismatch { member, .. }
            if member.as_str() == "vcc"
    )));
}

/// Reject a source-to-source or sink-to-sink connection before wiring.
#[test]
fn binding_rejects_two_endpoints_presenting_the_same_direction() {
    let child = circuit("consumer", PortDirection::Input);
    let root = circuit("board", PortDirection::Input).with_subcircuit(SubcircuitInstance {
        id: SubcircuitInstanceId::new("u1").unwrap(),
        circuit: child.id.clone(),
        ports: Vec::new(),
        parameter_overrides: Vec::new(),
    });
    let mut circuits = CircuitLibrary {
        root: root.id.clone(),
        circuits: vec![root, child],
    };
    let bundles = SignalBundleLibrary::new()
        .with_bundle(power_bundle())
        .with_endpoint(endpoint("board", "board-power", "sink"))
        .with_endpoint(endpoint("consumer", "consumer-power", "sink"));

    let error = bundles
        .bind_subcircuit(
            &mut circuits,
            &CircuitId::new("board").unwrap(),
            &SubcircuitInstanceId::new("u1").unwrap(),
            &BundleEndpointId::new("board-power").unwrap(),
            &BundleEndpointId::new("consumer-power").unwrap(),
        )
        .unwrap_err();
    assert!(matches!(
        error,
        SignalBundleBindingError::NonDualMember { member, .. }
            if member.as_str() == "vcc"
    ));
}

/// Check event membership and the scope path that resolves a bundle address.
#[test]
fn event_addresses_validate_against_bundle_members_and_hierarchy_paths() {
    let child = circuit("regulator", PortDirection::Output);
    let root = circuit("board", PortDirection::Input).with_subcircuit(SubcircuitInstance {
        id: SubcircuitInstanceId::new("u1").unwrap(),
        circuit: child.id.clone(),
        ports: Vec::new(),
        parameter_overrides: Vec::new(),
    });
    let library = CircuitLibrary {
        root: root.id.clone(),
        circuits: vec![root.clone(), child],
    };
    let bundles = SignalBundleLibrary::new()
        .with_bundle(power_bundle())
        .with_endpoint(endpoint("board", "power-in", "sink"));
    let request = CircuitEventRequest {
        time: Real::zero(),
        phase: CircuitEventPhase::Detection,
        source: Some(CircuitEventTarget::Hierarchy(vec![
            SubcircuitInstanceId::new("u1").unwrap(),
        ])),
        target: CircuitEventTarget::BundleMember {
            circuit: root.id.clone(),
            endpoint: BundleEndpointId::new("power-in").unwrap(),
            member: BundleMemberId::new("vcc").unwrap(),
        },
        kind: CircuitEventKind::DigitalTransition {
            value: LogicValue::High,
        },
        cause: CircuitEventCause::Authored {
            provenance: "bundle-address-test".into(),
        },
    };

    assert!(request.validate_against(&root, Some(&bundles)).is_empty());
    assert!(request.validate_hierarchy(&library).is_empty());
}

/// Apply one malformed edit, attempt a connection and require an unchanged library on failure.
fn reject_wiring(change: impl FnOnce(&mut CircuitLibrary)) -> SignalBundleBindingError {
    let (mut circuits, bundles) = power_library();
    change(&mut circuits);
    let before = circuits.clone();
    let result = bundles.bind_subcircuit(
        &mut circuits,
        &before.root,
        &SubcircuitInstanceId::new("u1").unwrap(),
        &BundleEndpointId::new("power-in").unwrap(),
        &BundleEndpointId::new("power-out").unwrap(),
    );
    assert_eq!(circuits, before);
    result.unwrap_err()
}

/// Prevent duplicate definitions from selecting different ports for checking and mutation.
#[test]
fn guard_duplicate_parent_cannot_select_an_unvalidated_port() {
    let error = reject_wiring(|library| {
        let mut duplicate = library.circuits[0].clone();
        duplicate.ports.clear();
        library.circuits.insert(0, duplicate);
    });
    assert!(
        matches!(error,SignalBundleBindingError::InvalidBundleLibrary(report) if report.issues.iter().any(|issue| matches!(issue,SignalBundleValidationIssue::AmbiguousEndpointCircuit(_))))
    );
}

/// Reject an implicit short when distinct child ports expose the same electrical net.
#[test]
fn guard_aliased_child_ports_cannot_short_two_parent_nets() {
    let error =
        reject_wiring(|library| library.circuits[1].ports[1].net = NetId::new("vcc").unwrap());
    assert!(
        matches!(error,SignalBundleBindingError::InvalidBindings(issues) if matches!(issues.as_slice(),[hypercircuit::CircuitLibraryValidationIssue::ConflictingChildNetBindings{..}]))
    );
}

/// Reject an endpoint whose ports name absent parent nets.
#[test]
fn guard_missing_parent_net_prevents_wiring() {
    let error = reject_wiring(|library| library.circuits[0].nets.clear());
    assert!(
        matches!(error,SignalBundleBindingError::InvalidBundleLibrary(report) if matches!(report.issues.as_slice(),[SignalBundleValidationIssue::InvalidEndpointSurface{..}]))
    );
}

/// Catch competing destinations and duplicate old bindings before adding any members.
#[test]
fn invalid_existing_instance_wiring_is_atomic() {
    let error = reject_wiring(|library| {
        let duplicate = library.circuits[0].subcircuits[0].clone();
        library.circuits[0].subcircuits.push(duplicate);
    });
    assert!(matches!(
        error,
        SignalBundleBindingError::InvalidInstance(issue) if matches!(*issue,hypercircuit::CircuitValidationIssue::DuplicateSubcircuitInstance(_))
    ));
    let error = reject_wiring(|library| {
        let binding = hypercircuit::SubcircuitPortBinding {
            port: PortId::new("vcc").unwrap(),
            net: NetId::new("vcc").unwrap(),
        };
        library.circuits[0].subcircuits[0].ports = vec![binding.clone(), binding];
    });
    assert!(matches!(
        error,
        SignalBundleBindingError::InvalidInstance(issue) if matches!(*issue,hypercircuit::CircuitValidationIssue::DuplicateSubcircuitPortBinding { .. })
    ));
}

/// Wiring one bundle may leave unrelated required child ports for later completion.
#[test]
fn partial_bundle_wiring_precedes_whole_library_validation() {
    let (mut library, bundles) = power_library();
    let mut extra = library.circuits[1].ports[0].clone();
    extra.id = PortId::new("later").unwrap();
    library.circuits[1].ports.push(extra);
    let parent = library.root.clone();
    let bindings = bundles
        .bind_subcircuit(
            &mut library,
            &parent,
            &SubcircuitInstanceId::new("u1").unwrap(),
            &BundleEndpointId::new("power-in").unwrap(),
            &BundleEndpointId::new("power-out").unwrap(),
        )
        .unwrap();
    assert_eq!(bindings, library.circuits[0].subcircuits[0].ports);
    assert!(
        matches!(library.validate().issues.as_slice(),[hypercircuit::CircuitLibraryValidationIssue::MissingChildPort{port,..}] if port.as_str()=="later")
    );
}
