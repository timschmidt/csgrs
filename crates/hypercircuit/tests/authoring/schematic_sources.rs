//! Keep the drawing declaration and the failing endpoint distinct after edits.

use super::{admission_design, pair_instance, reusable_pair};
use hypercircuit::{
    AuthoringAction, AuthoringTarget, Design, DesignBuildError, DesignValidationIssue,
    PortDirection, SchematicPoint, SchematicValidationIssue as Issue, Symbol, parts,
};

/// Find the source lines of each selected drawing issue in validation
/// order. Check the path as well, since line numbers recur across files.
fn drawing_sites(
    report: &hypercircuit::DesignCheckReport,
    select: impl Fn(&Issue) -> bool,
) -> Vec<Vec<u32>> {
    report
        .diagnostics
        .iter()
        .filter_map(|d| match &d.issue {
            DesignValidationIssue::Schematic(issue) if select(issue) => Some(
                d.sources
                    .iter()
                    .map(|site| {
                        assert_eq!(site.file, file!());
                        site.line
                    })
                    .collect(),
            ),
            _ => None,
        })
        .collect()
}

/// Capture a separate symbol site for each inline definition and its placement.
#[track_caller]
fn drawn_resistor(name: &str, x: i32) -> hypercircuit::Part {
    parts::resistor(name, 100.into()).symbol(Symbol::two_pin_horizontal(
        SchematicPoint::new(x.into(), 0.into()),
        2.into(),
        3.into(),
        2.into(),
    ))
}

/// An independently retained definition must still point back to its
/// constructor when no remaining placement references it.
#[test]
fn inline_definition_survives_unplacement() {
    let mut design = admission_design();
    let site = line!() + 1;
    let part = drawn_resistor("R1", 2);
    design.add(part).unwrap();
    let def = design.schematic().symbol_definitions[0].id.clone();
    let symbol = design.schematic().symbols[0].id.clone();
    let edit = line!() + 1;
    let drawing = design.schematic_mut();
    drawing.symbols.clear();
    drawing.symbol_definitions[0].name.clear();
    let report = design.check();
    let sites = drawing_sites(&report, |issue| {
        issue == &Issue::InvalidSymbolDefinitionName(def.clone())
    });
    assert_eq!(sites, [vec![site, edit]]);
    for (target, action) in [
        (
            AuthoringTarget::SymbolDefinition(def),
            AuthoringAction::Declare,
        ),
        (AuthoringTarget::Symbol(symbol), AuthoringAction::Place),
    ] {
        let traces = design.source_map().traces_for(&target);
        assert_eq!(traces.len(), 1);
        assert_eq!(traces[0].source.line, site);
        assert_eq!(traces[0].action, action);
    }
    #[cfg(feature = "interchange")]
    {
        let bytes = serde_json::to_vec(design.source_map()).unwrap();
        let restored: hypercircuit::DesignSourceMap = serde_json::from_slice(&bytes).unwrap();
        assert_eq!(&restored, design.source_map());
        assert_eq!(serde_json::to_vec(&restored).unwrap(), bytes);
    }
}

/// Deleting a generated wire cannot transfer its source key to another
/// pair of pins, even when the net and the current wire count coincide.
#[test]
fn generated_wire_ids_survive_rewiring() {
    let mut design = admission_design();
    let signal = design.signal("N").unwrap();
    let a = design.add(drawn_resistor("A", 2)).unwrap();
    let b = design.add(drawn_resistor("B", 8)).unwrap();
    let pins = |name: &str| [a.pin(name).unwrap(), b.pin(name).unwrap()];
    design.connect(&signal, pins("1")).unwrap();
    let old = design.schematic().wires[0].id.clone();
    let history = design.source_map().traces.clone();
    design.schematic_mut().wires.clear();
    for instance in &mut design.circuit_mut().instances {
        instance.pins.clear();
    }
    let replacement = line!() + 1;
    design.connect(&signal, pins("2")).unwrap();
    let new = design.schematic().wires[0].id.clone();
    assert_ne!(new, old);
    assert_eq!(new.as_str(), "N.wire.1");
    assert!(design.source_map().traces.starts_with(&history));
    assert_eq!(
        design
            .source_map()
            .traces_for(&AuthoringTarget::Wire(old))
            .len(),
        1
    );
    let traces = design.source_map().traces_for(&AuthoringTarget::Wire(new));
    assert_eq!(traces.len(), 1);
    assert_eq!(traces[0].source.line, replacement);
    let ground = design.ground("GND").unwrap();
    design.connect(&ground, pins("1")).unwrap();
    assert!(design.finish().is_ok());
}

/// Independent declaration sites for a wire built by two calls.
struct DrawingSites {
    /// Logical net claimed by the wire.
    net: u32,
    /// Placement of the existing terminal.
    first: u32,
    /// Placement of the newly connected terminal.
    second: u32,
    /// Earlier call binding the first terminal without making a wire.
    bind: u32,
    /// Call binding the other pin and emitting the wire.
    wire: u32,
    /// Separate connection using both second pins.
    ground_wire: u32,
}

/// Bind the first pin before its partner. Only the second call emits a wire.
fn incremental_drawing() -> (Design, DrawingSites) {
    let mut design = admission_design();
    let net = line!() + 1;
    let signal = design.signal("N").unwrap();
    let first = line!() + 1;
    let a = design.add(drawn_resistor("A", 2)).unwrap();
    let second = line!() + 1;
    let b = design.add(drawn_resistor("B", 8)).unwrap();
    let bind = line!() + 1;
    design.connect(&signal, [a.pin("1").unwrap()]).unwrap();
    let wire = line!() + 1;
    design.connect(&signal, [b.pin("1").unwrap()]).unwrap();
    let ground = design.ground("GND").unwrap();
    let ends = [a.pin("2").unwrap(), b.pin("2").unwrap()];
    let ground_wire = line!() + 1;
    design.connect(&ground, ends).unwrap();
    assert!(design.check().is_valid());
    (
        design,
        DrawingSites {
            net,
            first,
            second,
            bind,
            wire,
            ground_wire,
        },
    )
}

/// Two identical public issues can refer to different pins. Keep both
/// diagnoses in endpoint order and isolate the binding and net sites.
#[test]
fn distinguishes_equal_endpoint_mismatches() {
    let (mut design, sites) = incremental_drawing();
    let left = line!() + 1;
    let other_a = design.signal("L").unwrap();
    let right = line!() + 1;
    let other_b = design.signal("R").unwrap();
    let edit = line!() + 1;
    let circuit = design.circuit_mut();
    circuit.instances[0].pins[0].net = other_a.id().clone();
    circuit.instances[1].pins[0].net = other_b.id().clone();
    let report = design.check();
    assert_eq!(
        report.schematic,
        design.schematic().validate(design.circuit())
    );
    let mismatches = drawing_sites(&report, |i| {
        matches!(i, Issue::WireEndpointNetMismatch { .. })
    });
    assert_eq!(report.schematic.issues.len(), 2);
    assert_eq!(report.schematic.issues[0], report.schematic.issues[1]);
    assert_eq!(
        mismatches,
        [
            vec![sites.wire, sites.net, sites.first, sites.bind, left, edit],
            vec![sites.wire, sites.net, sites.second, right, edit],
        ]
    );
    assert_eq!(design.check(), report);
}

/// Removing a binding must retain the call that made it, even when
/// another call created the dependent wire.
#[test]
fn unbound_pin_retains_the_earlier_connection() {
    let (mut design, sites) = incremental_drawing();
    let edit = line!() + 1;
    design.circuit_mut().instances[0].pins.remove(0);
    let report = design.check();
    let lines = drawing_sites(&report, |i| matches!(i, Issue::UnboundWirePin { .. }));
    assert_eq!(lines, [vec![sites.wire, sites.first, sites.bind, edit]]);
}

/// A missing placement has its own trace even after removal. Do not
/// implicate the other end or an unrelated circuit edit.
#[test]
fn missing_endpoint_recalls_removed_symbol() {
    let (mut design, sites) = incremental_drawing();
    let _ = design.circuit_mut();
    let edit = line!() + 1;
    design.schematic_mut().symbols.remove(0);
    let report = design.check();
    let lines = drawing_sites(&report, |i| {
        matches!(i, Issue::UnknownWirePinEndpoint { .. })
    });
    assert_eq!(
        lines,
        [
            vec![sites.wire, sites.first, edit],
            vec![sites.ground_wire, sites.first, edit]
        ]
    );
}

/// Record the caller of the typed port declaration, independently of the drawing.
#[track_caller]
fn input_port(design: &mut Design, supply: &hypercircuit::NetHandle) -> hypercircuit::PortHandle {
    design
        .port("p", supply, PortDirection::Input, false)
        .unwrap()
}

/// Preserve explicit sheet references to removed generated wires, symbols
/// and port placements even when no live endpoint can resolve them.
#[test]
fn page_references_outlive_drawing_items() {
    use hypercircuit::{SchematicSheet, SchematicSheetId};
    let (mut design, sites) = incremental_drawing();
    let supply = design.signal("P").unwrap();
    let port_site = line!() + 1;
    let port = input_port(&mut design, &supply);
    let edit = line!() + 1;
    let drawing = design.schematic_mut();
    drawing.sheets.push(SchematicSheet {
        id: SchematicSheetId::new("root").unwrap(),
        title: "top".into(),
        parent: None,
        symbols: drawing.symbols.iter().map(|s| s.id.clone()).collect(),
        ports: vec![port.id().clone()],
        wires: drawing.wires.iter().map(|w| w.id.clone()).collect(),
        labels: Vec::new(),
    });
    drawing.symbols.remove(0);
    drawing.wires.remove(0);
    let report = design.check();
    let lines = drawing_sites(&report, |i| {
        matches!(
            i,
            Issue::UnknownSheetWire { .. }
                | Issue::UnknownSheetSymbol { .. }
                | Issue::UnknownSheetPortPlacement { .. }
        )
    });
    assert_eq!(
        lines,
        [
            vec![sites.first, edit],
            vec![port_site, edit],
            vec![sites.wire, edit]
        ]
    );
}

/// The same physical port and net key can cause distinct drawing and
/// circuit failures. Retain both sides of the comparison before removal.
#[test]
fn port_and_net_diagnostics() {
    use hypercircuit::{
        SchematicEndpoint, SchematicLabel, SchematicLabelId, SchematicPortPlacement,
    };
    let (mut design, sites) = incremental_drawing();
    let net_site = line!() + 1;
    let supply = design.signal("P").unwrap();
    let port_site = line!() + 1;
    let port = input_port(&mut design, &supply);
    let edit = line!() + 1;
    let drawing = design.schematic_mut();
    let position = SchematicPoint::new(0.into(), 0.into());
    drawing.ports.push(SchematicPortPlacement {
        port: port.id().clone(),
        position: position.clone(),
    });
    drawing.wires[0].from = SchematicEndpoint::Port(port.id().clone());
    drawing.labels.push(SchematicLabel {
        id: SchematicLabelId::new("label").unwrap(),
        net: supply.id().clone(),
        position,
        text: "supply".into(),
    });
    let report = design.check();
    let mismatch = drawing_sites(&report, |i| {
        matches!(i, Issue::WireEndpointNetMismatch { .. })
    });
    assert_eq!(
        mismatch,
        [vec![sites.wire, sites.net, port_site, net_site, edit]]
    );
    let logical = line!() + 1;
    let circuit = design.circuit_mut();
    circuit.ports.clear();
    circuit.nets.retain(|n| &n.id != supply.id());
    let report = design.check();
    let sites = drawing_sites(&report, |i| {
        matches!(
            i,
            Issue::UnknownLabelNet { .. } | Issue::UnknownPortPlacement(_)
        )
    });
    assert_eq!(
        sites,
        [
            vec![port_site, edit, logical],
            vec![net_site, edit, logical]
        ]
    );
}

/// Removing a reusable definition must retain both its declaration
/// and the independent unit placement requesting it.
#[test]
fn dangling_reusable_unit() {
    let mut design = admission_design();
    let definition = reusable_pair(&mut design);
    design.instantiate(&definition, pair_instance("R")).unwrap();
    let symbol = &design.schematic().symbols[0];
    let site = |target| design.source_map().traces_for(&target)[0].source.clone();
    let placed = site(AuthoringTarget::Symbol(symbol.id.clone()));
    let declared = site(AuthoringTarget::SymbolDefinition(symbol.definition.clone()));
    assert_ne!(placed, declared);
    let edit = line!() + 1;
    design.schematic_mut().symbol_definitions.clear();
    let report = design.check();
    let issue = report
        .diagnostics
        .iter()
        .find(|d| {
            matches!(
                d.issue,
                DesignValidationIssue::Schematic(Issue::UnknownSymbolDefinition { .. })
            )
        })
        .unwrap();
    assert_eq!(&issue.sources[..2], &[placed, declared]);
    assert_eq!(issue.sources[2].line, edit);
}

/// Collisions with direct edits and a refused request cannot alias a
/// live key, consume a suffix early or duplicate an ID within a batch.
#[test]
fn batch_skips_occupied_keys() {
    let mut design = admission_design();
    let signal = design.signal("N").unwrap();
    let a = design.add(drawn_resistor("A", 2)).unwrap();
    let b = design.add(drawn_resistor("B", 8)).unwrap();
    let c = design.add(drawn_resistor("C", 14)).unwrap();
    design
        .connect(&signal, [a.pin("1").unwrap(), b.pin("1").unwrap()])
        .unwrap();
    design.schematic_mut().wires[0].id = hypercircuit::SchematicWireId::new("N.wire.1").unwrap();
    let before = design.source_map().clone();
    assert!(matches!(
        design.connect(&signal, [a.pin("2").unwrap(), b.pin("1").unwrap()]),
        Err(DesignBuildError::DuplicateConnection { .. })
    ));
    assert_eq!(design.source_map(), &before);
    design
        .connect(
            &signal,
            [
                a.pin("2").unwrap(),
                b.pin("2").unwrap(),
                c.pin("1").unwrap(),
            ],
        )
        .unwrap();
    assert_eq!(
        design
            .schematic()
            .wires
            .iter()
            .map(|w| w.id.as_str())
            .collect::<Vec<_>>(),
        ["N.wire.1", "N.wire.2", "N.wire.3", "N.wire.4"]
    );
    assert!(design.schematic().validate(design.circuit()).is_valid());
}

/// A late footprint failure must leave neither a definition nor an orphan
/// trace. A retry under the same key gets only the accepted constructor site.
#[test]
fn inline_definition_is_published_atomically() {
    let mut design = admission_design();
    let sources = design.source_map().clone();
    let part = drawn_resistor("R", 2).footprint(hypercircuit::Footprint::two_pad_smd(
        1.into(),
        1.into(),
        2.into(),
        vec![hyperpath::TraceLayer(0)],
    ));
    assert!(matches!(
        design.add(part),
        Err(DesignBuildError::MissingPlacement(_))
    ));
    assert!(design.schematic().symbol_definitions.is_empty());
    assert!(design.schematic().symbols.is_empty());
    assert_eq!(design.source_map(), &sources);
    let accepted = line!() + 1;
    design.add(drawn_resistor("R", 2)).unwrap();
    let id = design.schematic().symbol_definitions[0].id.clone();
    let traces = design
        .source_map()
        .traces_for(&AuthoringTarget::SymbolDefinition(id));
    assert_eq!(traces.len(), 1);
    assert_eq!(traces[0].source.line, accepted);
}

/// A missing instance breaks a retained unit even if the library is intact.
/// Its logical declaration and the placement come from different calls.
#[test]
fn placement_survives_loss_of_logical_instance() {
    let mut design = admission_design();
    let declaration = line!() + 1;
    let part = parts::resistor("R", 100.into());
    let point = SchematicPoint::new(2.into(), 0.into());
    let symbol = line!() + 1;
    let unit = Symbol::two_pin_horizontal(point, 2.into(), 3.into(), 2.into());
    let add = line!() + 1;
    design.add(part.symbol(unit)).unwrap();
    let edit = line!() + 1;
    design.circuit_mut().instances.clear();
    let report = design.check();
    let lines = drawing_sites(&report, |i| matches!(i, Issue::UnknownSymbolInstance(_)));
    assert_eq!(lines, [vec![declaration, add, symbol, edit]]);
}
