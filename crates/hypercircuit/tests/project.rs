//! Recursive circuit and PCB compilation, exact layout transforms and per-instance authoring provenance.
#![cfg(feature = "layout")]

use hypercircuit::{
    BoardOutline, BoardSide, Design, DesignModule, Footprint, LayoutTransform, ModuleBuildError,
    PcbStackup, PlacementRule, PortDirection, Real, parts,
};
use hyperlattice::Point2;
use hyperpath::TraceLayer;

/// Construct exact integer coordinates for a layout placement or transform.
fn point(x: i64, y: i64) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// Check two reflections, the composed position and the sign of a reflected child rotation.
#[test]
fn nested_layout_transforms_compose_mirroring_and_orientation_exactly() {
    let parent = LayoutTransform {
        position: point(10, 4),
        rotation_degrees: Real::zero(),
        side: BoardSide::Back,
    };
    let child = LayoutTransform {
        position: point(2, 3),
        rotation_degrees: Real::zero(),
        side: BoardSide::Back,
    };

    let composed = parent.compose(&child);
    assert_eq!(composed.position, point(8, 7));
    assert_eq!(composed.rotation_degrees, Real::zero());
    assert_eq!(composed.side, BoardSide::Front);
    assert_eq!(
        composed.transform_point(&point(5, 7)),
        parent.transform_point(&child.transform_point(&point(5, 7)))
    );

    let rotated = LayoutTransform {
        rotation_degrees: Real::from(30),
        ..parent
    }
    .compose(&LayoutTransform {
        rotation_degrees: Real::from(10),
        ..child
    });
    assert_eq!(rotated.rotation_degrees, Real::from(20));
    assert_eq!(rotated.side, BoardSide::Front);
}

/// Compile a three-level hierarchy with a resistor and verify the qualified placement and source inventory.
#[test]
fn recursive_checked_modules_compile_through_circuit_and_layout_hierarchy() {
    let mut leaf = Design::new(
        "leaf-circuit",
        BoardOutline::rectangle(Real::from(30), Real::from(20))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let leaf_input = leaf.signal("IN").unwrap();
    let leaf_ground = leaf.ground("GND").unwrap();
    let leaf_input_port = leaf
        .port("input", &leaf_input, PortDirection::Input, false)
        .unwrap();
    let leaf_ground_port = leaf
        .port("ground", &leaf_ground, PortDirection::Ground, false)
        .unwrap();
    let resistor = leaf
        .add(
            parts::resistor("R1", Real::from(1_000))
                .footprint(Footprint::two_pad_smd(
                    Real::one(),
                    Real::one(),
                    Real::from(2),
                    vec![TraceLayer(0)],
                ))
                .at(point(1, 1)),
        )
        .unwrap();
    leaf.connect(&leaf_input, [resistor.pin("1").unwrap()])
        .unwrap();
    leaf.connect(&leaf_ground, [resistor.pin("2").unwrap()])
        .unwrap();
    leaf.constrain(PlacementRule::fixed("leaf-origin", &resistor, point(3, 2)))
        .unwrap();
    let leaf = DesignModule::new("leaf-layout", leaf.finish().unwrap()).unwrap();

    let mut middle_design = Design::new(
        "middle-circuit",
        BoardOutline::rectangle(Real::from(30), Real::from(20))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let middle_input = middle_design.signal("IN").unwrap();
    let middle_ground = middle_design.ground("GND").unwrap();
    let middle_input_port = middle_design
        .port("input", &middle_input, PortDirection::Input, false)
        .unwrap();
    let middle_ground_port = middle_design
        .port("ground", &middle_ground, PortDirection::Ground, false)
        .unwrap();
    let mut middle = DesignModule::new("middle-layout", middle_design.finish().unwrap()).unwrap();
    middle
        .instantiate(
            "leaf",
            leaf,
            [
                (&leaf_input_port, &middle_input),
                (&leaf_ground_port, &middle_ground),
            ],
            LayoutTransform {
                position: point(2, 0),
                ..LayoutTransform::default()
            },
        )
        .unwrap();

    let mut root_design = Design::new(
        "root-circuit",
        BoardOutline::rectangle(Real::from(30), Real::from(20))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let root_input = root_design.signal("IN").unwrap();
    let root_ground = root_design.ground("GND").unwrap();
    let mut root = DesignModule::new("root-layout", root_design.finish().unwrap()).unwrap();
    root.instantiate(
        "middle",
        middle,
        [
            (&middle_input_port, &root_input),
            (&middle_ground_port, &root_ground),
        ],
        LayoutTransform {
            position: point(10, 0),
            ..LayoutTransform::default()
        },
    )
    .unwrap();

    let project = root.compile().unwrap();
    assert!(project.circuits.validate().is_valid());
    assert_eq!(project.layouts.modules.len(), 2);
    assert_eq!(project.layouts.instances.len(), 2);
    assert_eq!(project.composed.modules.len(), 2);
    assert_eq!(project.composed.modules[1].placement_constraints, 1);
    assert_eq!(project.composed.layout.placements.len(), 1);
    let placement = &project.composed.layout.placements[0];
    assert_eq!(placement.instance.as_str(), "middle/leaf/R1");
    assert_eq!(placement.position, point(15, 2));
    assert_eq!(project.layouts.modules[0].placement_constraints.len(), 1);
    assert!(
        project
            .composed
            .circuit
            .instances
            .iter()
            .any(|instance| instance.id.as_str() == "middle/leaf/R1")
    );
    assert_eq!(project.schematics.len(), 3);
    assert_eq!(project.sources.len(), 3);
}

/// Check that missing, duplicate and foreign bindings leave the parent instance list empty.
#[test]
fn module_bindings_reject_missing_duplicate_and_foreign_interfaces_atomically() {
    let mut child_design = Design::new(
        "child",
        BoardOutline::rectangle(Real::from(10), Real::from(10))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let child_net = child_design.signal("IN").unwrap();
    let child_port = child_design
        .port("input", &child_net, PortDirection::Input, false)
        .unwrap();
    let child = DesignModule::new("child-layout", child_design.finish().unwrap()).unwrap();

    let mut parent_design = Design::new(
        "parent",
        BoardOutline::rectangle(Real::from(10), Real::from(10))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let parent_net = parent_design.signal("IN").unwrap();
    let mut parent = DesignModule::new("parent-layout", parent_design.finish().unwrap()).unwrap();

    assert!(matches!(
        parent.instantiate(
            "missing",
            child.clone(),
            std::iter::empty(),
            LayoutTransform::default()
        ),
        Err(ModuleBuildError::MissingRequiredPort(port)) if port == "input"
    ));
    assert!(parent.instances.is_empty());
    assert!(matches!(
        parent.instantiate(
            "duplicate",
            child.clone(),
            [(&child_port, &parent_net), (&child_port, &parent_net)],
            LayoutTransform::default()
        ),
        Err(ModuleBuildError::DuplicatePortBinding(port)) if port == "input"
    ));
    assert!(parent.instances.is_empty());

    let mut foreign_design = Design::new(
        "parent",
        BoardOutline::rectangle(Real::from(10), Real::from(10))
            .expect("integer rectangle coordinates are strictly orderable"),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap();
    let foreign_net = foreign_design.signal("IN").unwrap();
    assert_eq!(
        parent.instantiate(
            "foreign",
            child,
            [(&child_port, &foreign_net)],
            LayoutTransform::default()
        ),
        Err(ModuleBuildError::ForeignParentNet)
    );
    assert!(parent.instances.is_empty());
}

/// Two independently authored instances can reuse equal circuit and layout data
/// while recording different call sites for their signal declarations.
#[test]
fn reused_definition_retains_each_instance_source_map() {
    let design = |id| {
        Design::new(
            id,
            BoardOutline::rectangle(Real::from(10), Real::from(10)).unwrap(),
            PcbStackup::single_layer(Real::one(), None),
        )
        .unwrap()
    };
    let mut first = design("leaf");
    first.signal("DATA").unwrap();
    let first = DesignModule::new("cell", first.finish().unwrap()).unwrap();
    let mut second = design("leaf");
    second.signal("DATA").unwrap();
    let second = DesignModule::new("cell", second.finish().unwrap()).unwrap();
    let first_sources = first.design.source_map.clone();
    let second_sources = second.design.source_map.clone();
    assert_ne!(first_sources, second_sources);
    let mut root = DesignModule::new("root-layout", design("root").finish().unwrap()).unwrap();
    let a = root
        .instantiate("a", first.clone(), [], LayoutTransform::default())
        .unwrap();
    let b = root
        .instantiate("b", second, [], LayoutTransform::default())
        .unwrap();
    let c = root
        .instantiate("c", first, [], LayoutTransform::default())
        .unwrap();
    let project = root.compile().unwrap();
    assert_eq!(project.source_overrides.len(), 1);
    assert_eq!(project.source_map_at(&[]), Some(&root.design.source_map));
    assert_eq!(project.source_map_at(&[a]), Some(&first_sources));
    assert_eq!(
        project.source_map_at(std::slice::from_ref(&b)),
        Some(&second_sources)
    );
    assert_eq!(
        project.source_map_at(std::slice::from_ref(&c)),
        Some(&first_sources)
    );
    assert_eq!(project.source_map_at(&[c.clone(), c]), None);
    let mut top = DesignModule::new("top-layout", design("top").finish().unwrap()).unwrap();
    let assembly = top
        .instantiate("assembly", root, [], LayoutTransform::default())
        .unwrap();
    let nested = top.compile().unwrap();
    assert_eq!(
        nested.source_map_at(&[assembly, b.clone()]),
        Some(&second_sources)
    );
    assert_eq!(nested.source_map_at(&[b]), None);
}

/// Flattening failures retain the library validation report through module composition.
#[test]
fn failed_module_compilation_exposes_hierarchy_source() {
    use std::error::Error;
    let design = Design::new(
        "root",
        BoardOutline::rectangle(10.into(), 10.into()).unwrap(),
        PcbStackup::single_layer(Real::one(), None),
    )
    .unwrap()
    .finish()
    .unwrap();
    let mut module = DesignModule::new("layout", design).unwrap();
    module
        .design
        .circuit
        .subcircuits
        .push(hypercircuit::SubcircuitInstance {
            id: hypercircuit::SubcircuitInstanceId::new("absent-child").unwrap(),
            circuit: hypercircuit::CircuitId::new("missing").unwrap(),
            ports: Vec::new(),
            parameter_overrides: Vec::new(),
        });
    let failure = module.compile().unwrap_err();
    let hierarchy = failure
        .source()
        .and_then(|source| source.source())
        .and_then(|source| source.downcast_ref::<hypercircuit::HierarchyError>());
    assert!(
        matches!(hierarchy, Some(hypercircuit::HierarchyError::InvalidLibrary(report)) if !report.issues.is_empty())
    );
}

/// Checked modules expose their retained records. Ambiguous keys and dangling
/// child nets must fail before the instance or its bindings become visible.
#[test]
fn edited_module_boundaries_retain_local_failures_and_allow_retry() {
    use hypercircuit::{CircuitLibraryValidationIssue, CircuitValidationIssue, HierarchyError};
    let empty = |name| {
        Design::new(
            name,
            BoardOutline::rectangle(10.into(), 10.into()).unwrap(),
            PcbStackup::single_layer(Real::one(), None),
        )
        .unwrap()
    };
    let mut a = empty("a");
    let signal = a.signal("bus").unwrap();
    let mut parent = DesignModule::new("a", a.finish().unwrap()).unwrap();
    let mut b = empty("b");
    let net = b.signal("wire").unwrap();
    let other = b.signal("other").unwrap();
    let port = b.port("p", &net, PortDirection::Input, false).unwrap();
    let mut child = DesignModule::new("b", b.finish().unwrap()).unwrap();
    let apply = |a: &mut DesignModule, b: &DesignModule| {
        a.instantiate(
            "part",
            b.clone(),
            [(&port, &signal)],
            LayoutTransform::default(),
        )
    };
    let reject = |a: &mut DesignModule, b: &DesignModule, issue| {
        let before = a.clone();
        let err = apply(a, b).unwrap_err();
        assert_eq!(*a, before);
        let ModuleBuildError::Hierarchy(HierarchyError::InvalidLibrary(report)) = err else {
            panic!("missing boundary evidence {err:?}")
        };
        assert_eq!(report.issues, [issue]);
    };
    let invalid = |d: &DesignModule, issue| CircuitLibraryValidationIssue::InvalidCircuit {
        circuit: d.design.circuit.id.clone(),
        issues: vec![issue],
    };
    let ports = &mut child.design.circuit.ports;
    ports.push(ports[0].clone());
    ports[0].net = other.id().clone();
    reject(
        &mut parent,
        &child,
        invalid(
            &child,
            CircuitValidationIssue::DuplicatePort(port.id().clone()),
        ),
    );
    child.design.circuit.ports.pop();
    let gone = child.design.circuit.nets.pop().unwrap();
    reject(
        &mut parent,
        &child,
        invalid(
            &child,
            CircuitValidationIssue::UnknownPortNet {
                port: port.id().clone(),
                net: other.id().clone(),
            },
        ),
    );
    child.design.circuit.nets.push(gone);
    let nets = &mut parent.design.circuit.nets;
    nets.push(nets[0].clone());
    let duplicate = invalid(
        &parent,
        CircuitValidationIssue::DuplicateNet(signal.id().clone()),
    );
    reject(&mut parent, &child, duplicate);
    parent.design.circuit.nets.pop();
    assert_eq!(port.net(), net);
    apply(&mut parent, &child).unwrap();
    let project = parent.compile().unwrap();
    let flat = project.circuits.flatten_with_scopes().unwrap();
    assert_eq!(flat.scopes[0].nets[other.id()], flat.root_nets[signal.id()]);
    assert_ne!(flat.scopes[0].nets[net.id()], flat.root_nets[signal.id()]);
}

/// Directly retained subcircuits share the namespace used at compilation.
#[test]
fn edited_module_cannot_shadow_a_retained_subcircuit() {
    let module = |name: &str| {
        DesignModule::new(
            name,
            Design::new(
                name,
                BoardOutline::rectangle(10.into(), 10.into()).unwrap(),
                PcbStackup::single_layer(Real::one(), None),
            )
            .unwrap()
            .finish()
            .unwrap(),
        )
        .unwrap()
    };
    let mut parent = module("parent");
    let child = module("child");
    parent
        .design
        .circuit
        .subcircuits
        .push(hypercircuit::SubcircuitInstance {
            id: hypercircuit::SubcircuitInstanceId::new("part").unwrap(),
            circuit: child.design.circuit.id.clone(),
            ports: Vec::new(),
            parameter_overrides: Vec::new(),
        });
    let before = parent.clone();
    assert_eq!(
        parent.instantiate("part", child.clone(), [], LayoutTransform::default()),
        Err(ModuleBuildError::DuplicateInstance("part".into()))
    );
    assert_eq!(parent, before);
    parent.design.circuit.subcircuits.clear();
    parent
        .instantiate("part", child, [], LayoutTransform::default())
        .unwrap();
    assert_eq!(parent.compile().unwrap().layouts.instances.len(), 1);
}
