//! Exact panel validation, replay and drawing regressions.

use super::*;

/// A square child translated by the given X and five units in Y.
fn child(id: &str, x: i64) -> PanelBoardInstance {
    PanelBoardInstance {
        id: id.into(),
        board: BoardId::new(id).unwrap(),
        outline: BoardOutline::rectangle(Real::from(10), Real::from(10))
            .expect("integer rectangle coordinates are strictly orderable"),
        transform: RigidTransform2::new([Real::from(x), Real::from(5)], 0, false).unwrap(),
    }
}

/// Two 10-by-10 rectangles on a 40-by-20 panel, initially separated by one unit.
fn two_board_panel() -> PanelDefinition {
    PanelDefinition {
        id: "p1".into(),
        frame: CoordinateFrame2::panel_default(),
        outline: BoardOutline::rectangle(Real::from(40), Real::from(20))
            .expect("integer rectangle coordinates are strictly orderable"),
        thickness: Real::from(2),
        minimum_web: Real::from(2),
        minimum_rail: Real::from(3),
        children: vec![child("a", 5), child("b", 16)],
        rails: Vec::new(),
        keepouts: Vec::new(),
        tooling_holes: Vec::new(),
        fiducials: Vec::new(),
        separation: Vec::new(),
        coupons: Vec::new(),
        markings: Vec::new(),
        edge_requirements: Vec::new(),
    }
}

/// Make an exact closed polygon with the listed integer vertices in traversal order.
fn polygon(points: &[(i64, i64)]) -> BoardOutline {
    BoardOutline {
        exterior: crate::BoardContour::polygon(
            points
                .iter()
                .map(|&(x, y)| Point2::new(Real::from(x), Real::from(y)))
                .collect(),
        )
        .unwrap(),
        cutouts: Vec::new(),
    }
}

/// A child may sit in a concave notch or cover a hole while all its corners fit the exterior bounds.
#[test]
fn panel_membership_uses_the_filled_substrate() {
    let mut panel = two_board_panel();
    panel.children.truncate(1);
    panel.outline = polygon(&[(0, 0), (40, 0), (40, 20), (20, 20), (20, 4), (0, 4)]);
    let outside = PanelIssue::ChildOutsidePanel("a".into());
    assert!(panel.validate().contains(&outside));
    panel.outline = BoardOutline::rectangle(Real::from(40), Real::from(20)).unwrap();
    panel
        .outline
        .cutouts
        .push(polygon(&[(7, 7), (9, 7), (9, 9), (7, 9)]).exterior);
    assert!(panel.validate().contains(&outside));
    panel.children[0]
        .outline
        .cutouts
        .push(polygon(&[(1, 1), (5, 1), (5, 5), (1, 5)]).exterior);
    assert!(panel.validate().is_empty());
}

/// A curved cutout blocks linear panel validation and drawing, even without a child.
#[test]
fn curved_cutout_requires_certified_panel_geometry() {
    use hyperpath::{ArcDirection, ExplicitCircularArc, LinePathSegment};
    let mut panel = two_board_panel();
    panel.children.clear();
    let point = |x: i64, y: i64| Point2::new(x.into(), y.into());
    let arc = ExplicitCircularArc::new(
        point(10, 10),
        2.into(),
        point(12, 10),
        point(8, 10),
        ArcDirection::Ccw,
        crate::PREDICATE_POLICY,
    )
    .unwrap();
    let diameter =
        LinePathSegment::new(point(8, 10), point(12, 10), crate::PREDICATE_POLICY).unwrap();
    panel
        .outline
        .cutouts
        .push(crate::BoardContour::from_segments(vec![
            arc.into(),
            diameter.into(),
        ]));
    let refusal = PanelIssue::CurvedOutlineRequiresCertifiedGeometry(panel.id.clone());
    assert_eq!(panel.validate().as_slice(), std::slice::from_ref(&refusal));
    assert_eq!(panel.to_svg(), Err(refusal));
}

/// The complementary triangles have intersecting envelopes but a true gap of sqrt(2).
#[test]
fn web_uses_the_diagonal_segment_distance() {
    let mut panel = two_board_panel();
    panel.children[0].outline = polygon(&[(0, 0), (10, 0), (0, 10)]);
    panel.children[1].outline = polygon(&[(10, 10), (10, 2), (2, 10)]);
    panel.children[1].transform = panel.children[0].transform.clone();
    panel.minimum_web = Real::one();
    assert_eq!(panel.validate(), []);
    panel.minimum_web = Real::from(2);
    assert_eq!(
        panel.validate(),
        [PanelIssue::ChildWebTooSmall {
            left: "a".into(),
            right: "b".into()
        }]
    );
}

/// Drawing coordinates are SVG numbers and a literal child ID stays one attribute.
#[test]
fn svg_preserves_labels_and_projects_rational_coordinates() {
    let mut panel = two_board_panel();
    panel.children.truncate(1);
    panel.children[0].id = "A & B".into();
    panel
        .outline
        .cutouts
        .push(polygon(&[(30, 1), (32, 1), (32, 2), (30, 2)]).exterior);
    panel.children[0].transform.translation[0] = (Real::one() / Real::from(2)).unwrap();
    let svg = panel.to_svg().unwrap();
    assert!(svg.contains(r#"data-child="A &amp; B""#), "{svg}");
    assert_eq!(svg.matches("<polygon ").count(), 3);
    let points = svg
        .rsplit_once("points=\"")
        .unwrap()
        .1
        .split('"')
        .next()
        .unwrap();
    let (x, y) = points
        .split_whitespace()
        .next()
        .unwrap()
        .split_once(',')
        .unwrap();
    assert_eq!(
        [x.parse::<f64>().unwrap(), y.parse::<f64>().unwrap()],
        [0.5, 5.0]
    );
    panel.children[0].id = "line\nbreak".into();
    assert!(panel.to_svg().unwrap().contains("line&#10;break"));
    panel.children[0].id = "bad\u{1}".into();
    assert_eq!(
        panel.to_svg(),
        Err(PanelIssue::InvalidDrawingId("bad\u{1}".into()))
    );
}

/// An invalid negative web must not generate a pair violation from its positive square.
#[test]
fn invalid_web_does_not_report_a_spurious_gap() {
    let mut panel = two_board_panel();
    panel.minimum_web = Real::from(-6);
    assert_eq!(
        panel.validate(),
        [PanelIssue::NonPositiveDimension("minimum_web".into())]
    );
}

/// A reflected and rotated ring leaves room for another board in its cutout.
#[test]
fn nested_child_web_follows_the_transformed_hole() {
    let mut panel = two_board_panel();
    panel.outline = BoardOutline::rectangle(Real::from(60), Real::from(60)).unwrap();
    panel.children[0].outline = BoardOutline::rectangle(Real::from(30), Real::from(30)).unwrap();
    panel.children[0]
        .outline
        .cutouts
        .push(polygon(&[(5, 5), (25, 5), (25, 25), (5, 25)]).exterior);
    panel.children[0].transform =
        RigidTransform2::new([Real::from(40), Real::from(40)], 1, true).unwrap();
    panel.children[1].transform.translation = [Real::from(20), Real::from(20)];
    panel.minimum_web = Real::from(5);
    assert!(
        hypercurve::provisional(|| panel.validate())
            .certified()
            .unwrap()
            .is_empty()
    );
    panel.minimum_web = Real::from(6);
    assert_eq!(
        panel.validate(),
        [PanelIssue::ChildWebTooSmall {
            left: "a".into(),
            right: "b".into()
        }]
    );
}

/// Pre-cancellation is observable in the panel report and a fresh validation can complete.
#[test]
fn cancelled_panel_validation_can_be_retried() {
    use hypersolve::work_budget::{CancellationToken, WorkBudget, with_cancellable_budget};
    let mut panel = two_board_panel();
    panel.minimum_web = Real::one();
    let token = CancellationToken::default();
    token.cancel();
    let mut issues = Vec::new();
    let denied =
        with_cancellable_budget(WorkBudget::UNLIMITED, &token, || issues = panel.validate());
    assert_eq!(issues, [PanelIssue::WorkDenied(denied.result.unwrap_err())]);
    assert!(panel.validate().is_empty());
}

/// Edge processes must refer to an authored child, just like local fiducials and tabs.
#[test]
fn unknown_edge_process_children_are_reported() {
    let mut panel = two_board_panel();
    panel.minimum_web = Real::one();
    panel.edge_requirements = vec![
        PanelEdgeRequirement::EdgePlating {
            child: "missing-a".into(),
            edge: "north".into(),
        },
        PanelEdgeRequirement::Bevel {
            child: "missing-b".into(),
            edge: "south".into(),
            angle_degrees: Real::from(45),
            depth: Real::one(),
        },
    ];
    assert_eq!(
        panel.validate(),
        [
            PanelIssue::UnknownChild("missing-a".into()),
            PanelIssue::UnknownChild("missing-b".into())
        ]
    );
}

/// Duplicate child names are ambiguous even when they refer to different source boards.
#[test]
fn duplicate_children_cannot_identify_a_panel_output() {
    let mut panel = two_board_panel();
    let board = panel.children[0].board.clone();
    panel.children[1].id = panel.children[0].id.clone();
    let duplicate = PanelIssue::DuplicateId("a".into());
    assert_eq!(
        panel.child_point_to_panel("a", [Real::zero(), Real::zero()]),
        Err(duplicate.clone())
    );
    assert_eq!(
        panel.panelize_test_access(&board, &DesignForTestIntent::default()),
        Err(duplicate.clone())
    );
    let assembly = crate::AssemblyOutputs {
        variant: None,
        bom: vec![],
        pick_and_place: vec![],
        unplaced_instances: vec![],
        dnp_instances: vec![],
    };
    assert_eq!(
        assembly
            .canonical_v2_for_panel("revision", &panel, &board)
            .unwrap_err(),
        duplicate
    );
}

/// Delimiters inside names cannot identify a different child or a different output record.
#[test]
fn qualified_panel_ids_preserve_component_boundaries() {
    let mut panel = two_board_panel();
    let board = panel.children[0].board.clone();
    panel.children[1].board = board.clone();
    panel.id = "%2F/".into();
    assert_eq!(
        panel.child_output_prefix("a%2F/b"),
        "panel:%252F%2F/child:a%252F%2Fb"
    );
    panel.children[1].id = "a/component:b".into();
    let assembly = crate::AssemblyOutputs {
        variant: None,
        bom: vec![],
        pick_and_place: vec![],
        unplaced_instances: vec![],
        dnp_instances: ["c", "b/component:c"]
            .map(|name| crate::CircuitInstanceId::new(name).unwrap())
            .into(),
    };
    let outputs = assembly
        .canonical_v2_for_panel("release", &panel, &board)
        .unwrap();
    let ids: BTreeSet<_> = outputs
        .components
        .iter()
        .map(|row| &row.stable_component_id)
        .collect();
    assert_eq!(ids.len(), 4);
    panel.children[1].id = "a/access:b".into();
    let access = |name: &str| TestAccess {
        id: name.into(),
        target: crate::TestTarget::Net {
            circuit: crate::CircuitId::new("board").unwrap(),
            net: crate::NetId::new("gnd").unwrap(),
        },
        method: crate::TestCoverageMethod::PhysicalAccess,
        position: Some(Point2::new(1.into(), 2.into())),
        frame: CoordinateFrame2::board_default(),
        side: crate::BoardSide::Front,
        reference: None,
        pad_or_pin: None,
        probe_diameter: None,
    };
    let intent = DesignForTestIntent {
        access: vec![access("c"), access("b/access:c")],
        ..Default::default()
    };
    let outputs = panel.panelize_test_access(&board, &intent).unwrap();
    let ids: BTreeSet<_> = outputs.iter().map(|row| &row.access.id).collect();
    assert_eq!(ids.len(), 4);
}

/// Corner-to-corner separation at (3,4) is accepted at 5 and refused above it.
#[test]
fn corner_web_includes_equality() {
    let mut panel = two_board_panel();
    panel.outline = BoardOutline::rectangle(Real::from(50), Real::from(50)).unwrap();
    panel.children[1].transform.translation = [Real::from(18), Real::from(19)];
    panel.minimum_web = Real::from(5);
    assert!(panel.validate().is_empty());
    panel.minimum_web = Real::from(6);
    assert!(panel.validate().contains(&PanelIssue::ChildWebTooSmall {
        left: "a".into(),
        right: "b".into()
    }));
}

/// Move a child from a deficient horizontal gap into overlap and check both issue kinds.
#[test]
fn validates_containment_overlap_and_minimum_web_exactly() {
    let mut panel = two_board_panel();
    assert!(panel.validate().iter().any(|issue| matches!(
        issue,
        PanelIssue::ChildWebTooSmall { left, right } if left == "a" && right == "b"
    )));
    panel.children[1].transform.translation[0] = Real::from(14);
    assert!(
        panel
            .validate()
            .iter()
            .any(|issue| matches!(issue, PanelIssue::ChildOverlap { .. }))
    );
    assert!(panel.to_svg().unwrap().contains("data-child=\"a\""));
}

/// Check the qualified access identity and independently computed panel point after reflection and rotation.
#[test]
fn panelizes_access_with_child_identity_and_exact_mirrored_rotation() {
    let board = BoardId::new("board").unwrap();
    let panel = PanelDefinition {
        id: "p1".into(),
        frame: CoordinateFrame2::panel_default(),
        outline: BoardOutline::rectangle(Real::from(40), Real::from(40))
            .expect("integer rectangle coordinates are strictly orderable"),
        thickness: Real::from(2),
        minimum_web: Real::one(),
        minimum_rail: Real::from(3),
        children: vec![PanelBoardInstance {
            id: "unit-a".into(),
            board: board.clone(),
            outline: BoardOutline::rectangle(Real::from(10), Real::from(10))
                .expect("integer rectangle coordinates are strictly orderable"),
            transform: RigidTransform2::new([Real::from(20), Real::from(20)], 1, true).unwrap(),
        }],
        rails: Vec::new(),
        keepouts: Vec::new(),
        tooling_holes: Vec::new(),
        fiducials: Vec::new(),
        separation: Vec::new(),
        coupons: Vec::new(),
        markings: Vec::new(),
        edge_requirements: Vec::new(),
    };
    let intent = DesignForTestIntent {
        access: vec![TestAccess {
            id: "TP1".into(),
            target: crate::TestTarget::Net {
                circuit: crate::CircuitId::new("main").unwrap(),
                net: crate::NetId::new("VCC").unwrap(),
            },
            method: crate::TestCoverageMethod::PhysicalAccess,
            position: Some(Point2::new(Real::from(2), Real::from(3))),
            frame: CoordinateFrame2::board_default(),
            side: crate::BoardSide::Front,
            reference: None,
            pad_or_pin: None,
            probe_diameter: Some(Real::one()),
        }],
        ..DesignForTestIntent::default()
    };
    let transformed = panel.panelize_test_access(&board, &intent).unwrap();
    assert_eq!(transformed[0].child, "unit-a");
    assert_eq!(transformed[0].access.id, "panel:p1/child:unit-a/access:TP1");
    let expected = [Real::from(17), Real::from(18)];
    let position = transformed[0].access.position.as_ref().unwrap();
    assert_eq!([position.x.clone(), position.y.clone()], expected);
    assert_eq!(transformed[0].access.frame, panel.frame);
    assert_eq!(transformed[0].access.side, crate::BoardSide::Back);

    // In reversed X inches, (-0.1, 0.2) gives (2.54, 5.08) millimetres
    // before reflection and the quarter turn around the child's origin.
    let mut inches = intent;
    let access = &mut inches.access[0];
    access.frame.unit = crate::LengthUnit::Inch;
    access.frame.x_direction = crate::AxisDirection::Negative;
    access.frame.handedness = crate::Handedness::LeftHanded;
    access.position = Some(Point2::new(
        (-Real::one() / Real::from(10)).unwrap(),
        (Real::one() / Real::from(5)).unwrap(),
    ));
    let mapped = panel.panelize_test_access(&board, &inches).unwrap();
    assert_eq!(
        mapped[0].access.position,
        Some(Point2::new(
            (Real::from(373) / Real::from(25)).unwrap(),
            (Real::from(873) / Real::from(50)).unwrap(),
        ))
    );
    assert_eq!(
        mapped[0].access.probe_diameter,
        Some((Real::from(127) / Real::from(5)).unwrap())
    );
    inches.access[0].frame.id.clear();
    assert!(matches!(
        panel.panelize_test_access(&board, &inches),
        Err(PanelIssue::InvalidFrame(
            crate::CoordinateTransformError::EmptyFrameId
        ))
    ));
}
