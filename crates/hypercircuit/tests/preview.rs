//! PCB review projections, source identity and conductor-layer selection.

#![cfg(feature = "layout")]

#[path = "support/symbolic.rs"]
mod symbolic;

#[path = "support/arc.rs"]
mod arc;

use hypercircuit::{
    AdapterKind, BoardId, BoardOutline, BoardSide, Circuit, CircuitId, CircuitInstance,
    CircuitInstanceId, ComponentId, CopperZone, DeviceModel, DeviceModelId, DeviceModelKind,
    DevicePin, LandPattern, LandPatternId, LandPatternPad, Net, NetId, PadId, PadPinMap, PadShape,
    PcbDesignRules, PcbLayout, PcbPlacement, PcbRoute, PcbStackup, PcbSvgError, PcbSvgOptions,
    PcbVia, PinBinding, PinElectricalKind, PinRef, Plating, Real, RouteId, StackupLayer,
    StackupLayerKind, TransientPolicy, ViaId, ZoneId,
};
use hyperlattice::Point2;
use hyperpath::{LinePathSegment, TraceLayer};

/// Construct a board-space point from exact integer coordinates.
fn p(x: i64, y: i64) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// Build a two-layer board with a cutout, a rotated front pad, a front trace, a through-via and a back zone on SIGNAL.
fn fixture() -> (Circuit, PcbLayout) {
    let net = NetId::new("SIGNAL").unwrap();
    let model = DeviceModelId::new("preview-part").unwrap();
    let instance = CircuitInstanceId::new("U1").unwrap();
    let circuit = Circuit::new(
        CircuitId::new("preview").unwrap(),
        TransientPolicy::Static,
        AdapterKind::Dc,
    )
    .with_net(Net {
        id: net.clone(),
        is_ground: false,
    })
    .with_device_model(DeviceModel {
        id: model.clone(),
        kind: DeviceModelKind::Custom("preview".into()),
        pins: vec![DevicePin {
            pin: PinRef::new("1").unwrap(),
            kind: PinElectricalKind::Passive,
            optional: false,
        }],
        parameters: Vec::new(),
    })
    .with_instance(CircuitInstance {
        id: instance.clone(),
        component: ComponentId::new("U1").unwrap(),
        part: None,
        model,
        pins: vec![PinBinding {
            pin: PinRef::new("1").unwrap(),
            net: net.clone(),
        }],
        parameters: Vec::new(),
    });
    let pattern = LandPatternId::new("QFN-preview").unwrap();
    let layout = PcbLayout {
        id: BoardId::new("preview-board").unwrap(),
        outline: BoardOutline {
            exterior: vec![p(0, 0), p(40, 0), p(40, 30), p(0, 30)]
                .try_into()
                .expect("integer polygon coordinates are strictly orderable"),
            cutouts: vec![
                vec![p(2, 2), p(4, 2), p(4, 4), p(2, 4)]
                    .try_into()
                    .expect("integer polygon coordinates are strictly orderable"),
            ],
        },
        stackup: PcbStackup {
            layers: vec![
                StackupLayer {
                    name: "F.Cu".into(),
                    kind: StackupLayerKind::Conductor(TraceLayer(0)),
                    thickness: Real::one(),
                    material: None,
                },
                StackupLayer {
                    name: "B.Cu".into(),
                    kind: StackupLayerKind::Conductor(TraceLayer(1)),
                    thickness: Real::one(),
                    material: None,
                },
            ],
        },
        land_patterns: vec![LandPattern {
            id: pattern.clone(),
            pads: vec![LandPatternPad {
                id: PadId::new("1").unwrap(),
                center: p(2, 0),
                rotation_degrees: Real::from(30),
                copper_layers: vec![TraceLayer(0)],
                shape: PadShape::RoundedRectangle {
                    width: Real::from(4),
                    height: Real::from(2),
                    corner_radius: (Real::one() / Real::from(2)).unwrap(),
                },
                drill: None,
                plating: Plating::Unspecified,
                solder_mask_margin: None,
                paste_margin: None,
            }],
            pin_map: vec![PadPinMap {
                pin: PinRef::new("1").unwrap(),
                pad: PadId::new("1").unwrap(),
            }],
            graphics: Vec::new(),
            body: None,
            models: Vec::new(),
        }],
        placements: vec![PcbPlacement {
            instance,
            land_pattern: pattern,
            position: p(8, 8),
            rotation_degrees: Real::from(90),
            side: BoardSide::Front,
        }],
        placement_constraints: Vec::new(),
        routes: vec![PcbRoute {
            id: RouteId::new("front-route").unwrap(),
            net: net.clone(),
            layer: TraceLayer(0),
            width: Real::from(2),
            segments: vec![
                LinePathSegment::new(p(5, 5), p(20, 5), hyperlimit::PredicatePolicy::STRICT)
                    .expect("integer line endpoints are strictly orderable")
                    .into(),
            ],
        }],
        vias: vec![PcbVia {
            id: ViaId::new("through-via").unwrap(),
            net: net.clone(),
            start_layer: TraceLayer(0),
            end_layer: TraceLayer(1),
            center: p(20, 5),
            land_diameter: Real::from(4),
            drill_diameter: Real::from(2),
            plating: Plating::Plated,
            mask: hypercircuit::ViaMaskIntent::default(),
        }],
        zones: vec![CopperZone {
            id: ZoneId::new("back-zone").unwrap(),
            net,
            layer: TraceLayer(1),
            boundary: vec![p(10, 10), p(30, 10), p(30, 20), p(10, 20)],
            clearance: Real::zero(),
            fill: hypercircuit::CopperZoneFill::Solid,
            connection: hypercircuit::CopperZoneConnection::Solid,
            islands: hypercircuit::CopperZoneIslandPolicy::retain_all(),
            stitching: None,
            priority: 0,
        }],
        keepouts: Vec::new(),
        rules: PcbDesignRules::default(),
    };
    (circuit, layout)
}

/// Check source and net attributes, the composed 120-degree pad rotation and finite projection evidence.
#[test]
fn native_pcb_svg_retains_source_and_net_identity_with_projection_audit() {
    let (circuit, layout) = fixture();
    let report = layout.to_svg(&circuit, PcbSvgOptions::default()).unwrap();
    assert!(report.svg.starts_with("<svg"));
    assert!(report.svg.contains("data-source=\"front-route\""));
    assert!(report.svg.contains("data-source=\"through-via\""));
    assert!(report.svg.contains("data-source=\"back-zone\""));
    assert!(report.svg.contains("data-net=\"SIGNAL\""));
    assert!(report.svg.contains("data-instance=\"U1\""));
    assert!(report.svg.contains("data-pad=\"1\""));
    assert!(report.svg.contains("rotate(120 "));
    assert!(!report.projections.is_empty());
}

/// Select the back conductor and require its zone and spanning via while excluding front-only copper.
#[test]
fn native_pcb_svg_filters_copper_by_layer_but_keeps_spanning_vias() {
    let (circuit, layout) = fixture();
    let report = layout
        .to_svg(
            &circuit,
            PcbSvgOptions {
                layer: Some(TraceLayer(1)),
                ..PcbSvgOptions::default()
            },
        )
        .unwrap();
    assert!(!report.svg.contains("front-route"));
    assert!(report.svg.contains("back-zone"));
    assert!(report.svg.contains("through-via"));
    assert!(!report.svg.contains("data-pad=\"1\""));
}

/// Keep the largest supported precision and reject out-of-range counts
/// before formatting any coordinate or publishing a partial board.
#[test]
fn pcb_svg_precision_failure_is_typed() {
    let (circuit, layout) = fixture();
    let render = |decimal_places| {
        layout.to_svg(
            &circuit,
            PcbSvgOptions {
                decimal_places,
                ..Default::default()
            },
        )
    };
    let limit = usize::from(u16::MAX);
    for digits in [0, limit + 1, usize::MAX] {
        assert_eq!(render(digits), Err(PcbSvgError::InvalidPrecision(digits)));
    }
    let report = render(limit).unwrap();
    assert!(!report.projections.is_empty());
    for projection in report.projections {
        assert_eq!(
            projection.audit_decimal.split_once('.').unwrap().1.len(),
            limit
        );
    }
}

/// With unchanged SVG coordinates the turn from east to north increases
/// the parameter from zero to π/2. The reverse direction takes the long way.
#[test]
fn preview_preserves_the_selected_circle_on_routes_and_contours() {
    use hyperpath::{ArcDirection, ExplicitCircularArc};
    let policy = hyperlimit::PredicatePolicy::STRICT;
    for (direction, flags) in [(ArcDirection::Ccw, "0 1"), (ArcDirection::Cw, "1 0")] {
        let (circuit, mut layout) = fixture();
        let arc = ExplicitCircularArc::new(
            p(15, 15),
            Real::from(5),
            p(20, 15),
            p(15, 20),
            direction,
            policy,
        )
        .unwrap();
        layout.routes[0].segments = vec![arc.clone().into()];
        layout.outline.cutouts = vec![hypercircuit::BoardContour::from_segments(vec![
            arc.into(),
            LinePathSegment::new(p(15, 20), p(20, 15), policy)
                .unwrap()
                .into(),
        ])];
        let report = layout.to_svg(&circuit, Default::default()).unwrap();
        assert_eq!(
            report
                .svg
                .matches(&format!("M 20 15 A 5 5 0 {flags} 15 20"))
                .count(),
            2
        );
    }
}

/// Decreasing x² on the positive unit quadrant increases the radial angle.
/// The reverse sweep exceeds π despite the missing structural sign.
#[test]
fn preview_resolves_uncached_arc_orientation() {
    use hyperpath::{ArcDirection, ExplicitArcSweepClass};
    let (circuit, mut layout) = fixture();
    let arc = arc::algebraic_bend(ArcDirection::Ccw);
    assert_eq!(arc.facts().sweep_class, ExplicitArcSweepClass::Unknown);
    layout.routes[0].width = Real::one();
    layout.routes[0].segments = vec![arc.into()];
    let report = layout.to_svg(&circuit, Default::default()).unwrap();
    assert!(report.svg.contains(" A 1 1 0 1 1 "));
}

/// Both horizontal extrema fit, but subtracting them overflows binary64.
#[test]
fn preview_rejects_view_box_overflow() {
    let (circuit, mut layout) = fixture();
    let point = |x: &str, y| Point2::new(x.parse().unwrap(), Real::from(y));
    layout.outline.exterior = vec![
        point("-1e308", 0),
        point("1e308", 0),
        point("1e308", 30),
        point("-1e308", 30),
    ]
    .try_into()
    .unwrap();
    assert_eq!(
        layout.to_svg(&circuit, Default::default()).err(),
        Some(PcbSvgError::NonFinite("viewBox".into()))
    );
}

/// Finite hatch inputs cannot justify an infinite SVG pattern width.
#[test]
fn preview_rejects_hatch_pitch_overflow() {
    let (circuit, mut layout) = fixture();
    layout.zones[0].fill = hypercircuit::CopperZoneFill::Hatched {
        line_width: "1e308".parse().unwrap(),
        gap: "1e308".parse().unwrap(),
        angle_degrees: Real::zero(),
    };
    assert_eq!(
        layout.to_svg(&circuit, Default::default()).err(),
        Some(PcbSvgError::NonFinite("zone.back-zone.hatch.pitch".into()))
    );
}

/// The pad translation can overflow after both coordinates passed conversion.
#[test]
fn preview_rejects_nonfinite_placed_pad() {
    let (circuit, mut layout) = fixture();
    layout.placements[0].rotation_degrees = Real::zero();
    layout.placements[0].position.x = "1e308".parse().unwrap();
    layout.land_patterns[0].pads[0].center.x = "1e308".parse().unwrap();
    assert_eq!(
        layout.to_svg(&circuit, Default::default()).err(),
        Some(PcbSvgError::NonFinite("placement.U1.pad.1.center".into()))
    );
}

/// A warm approximation must not certify the sign of a symbolic zero.
#[test]
fn preview_refuses_an_undecided_origin() {
    let (circuit, mut layout) = fixture();
    let value = symbolic::symbolic_zero();
    let _ = value.to_f64_lossy();
    layout.placements[0].position.x = value;
    let error = layout.to_svg(&circuit, Default::default()).unwrap_err();
    assert_eq!(
        error,
        PcbSvgError::Projection {
            field: "placement.U1.position.x".into(),
            source: hyperreal::Problem::UnknownZero,
        }
    );
    assert_eq!(
        std::error::Error::source(&error)
            .unwrap()
            .downcast_ref::<hyperreal::Problem>(),
        Some(&hyperreal::Problem::UnknownZero)
    );
}

/// A positive diameter can survive conversion while its radius rounds to zero.
#[test]
fn preview_checks_derived_radii() {
    let (circuit, mut layout) = fixture();
    layout.vias[0].drill_diameter = "5e-324".parse().unwrap();
    assert_eq!(
        layout.to_svg(&circuit, Default::default()).unwrap_err(),
        PcbSvgError::CollapsedDimension("via.through-via.drill_diameter".into())
    );
}

/// Withhold the entire board after cancellation, then recover the original
/// binary64 projection even when its audit text has only two decimal places.
#[test]
fn preview_retries_after_cancellation_and_keeps_the_drawn_bits() {
    use std::sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    };
    let (circuit, mut layout) = fixture();
    let stop = Arc::new(AtomicBool::new(false));
    let mut x = Real::pi();
    x.abort(stop.clone());
    let _ = x.to_f64_lossy();
    layout.vias[0].center.x = x;
    let render = || {
        layout.to_svg(
            &circuit,
            PcbSvgOptions {
                decimal_places: 2,
                ..Default::default()
            },
        )
    };
    let field = "via.through-via.center.x";
    stop.store(true, Ordering::Relaxed);
    assert_eq!(
        render().unwrap_err(),
        PcbSvgError::Projection {
            field: field.into(),
            source: hyperreal::Problem::Cancelled
        }
    );
    stop.store(false, Ordering::Relaxed);
    let report = render().unwrap();
    let entry = report
        .projections
        .iter()
        .find(|row| row.field == field)
        .unwrap();
    assert_eq!(entry.binary64_bits, std::f64::consts::PI.to_bits());
    assert_eq!(entry.audit_decimal, "3.14");
    assert_eq!(entry.source_display, layout.vias[0].center.x.to_string());
    assert!(report.svg.contains(r#"cx="3.141592653589793" cy="5""#));
    assert_eq!(render().unwrap(), report);
}

/// An overflowing source differs from a finite input to an overflowing sum.
#[test]
fn preview_preserves_the_overflowing_coordinate() {
    let (circuit, mut layout) = fixture();
    layout.vias[0].center.y = "1e400".parse().unwrap();
    assert_eq!(
        layout.to_svg(&circuit, Default::default()).unwrap_err(),
        PcbSvgError::Projection {
            field: "via.through-via.center.y".into(),
            source: hyperreal::Problem::OutOfRange,
        }
    );
}

/// Two endpoints one unit from a large center can merge in binary64.
/// A complete circle still has its own SVG primitive at the same scale.
#[test]
fn preview_distinguishes_rounding_collapse_from_full_turns() {
    use hyperpath::{ArcDirection, ExplicitCircularArc};
    let (circuit, mut layout) = fixture();
    let origin = 1_i64 << 54;
    let trace = |end| {
        ExplicitCircularArc::new(
            p(origin, origin),
            Real::one(),
            p(origin + 1, origin),
            end,
            ArcDirection::Ccw,
            hyperlimit::PredicatePolicy::STRICT,
        )
        .unwrap()
    };
    layout.routes[0].width = Real::one();
    layout.routes[0].segments = vec![trace(p(origin, origin + 1)).into()];
    assert_eq!(
        layout.to_svg(&circuit, Default::default()).unwrap_err(),
        PcbSvgError::CollapsedArc("route.front-route.segment[0]".into())
    );
    layout.routes[0].segments = vec![trace(p(origin + 1, origin)).into()];
    let report = layout.to_svg(&circuit, Default::default()).unwrap();
    assert!(report.svg.contains(r#"<circle data-source="front-route""#));
}
