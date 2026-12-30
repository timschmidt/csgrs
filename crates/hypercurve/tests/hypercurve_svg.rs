//! Exercise SVG fill and stroke semantics, finite display commands and exact path replay.
#![cfg(feature = "svg")]

mod support;
use hypercurve::{
    CircularArc2, Classification, CubicBezier2, Curve2, CurveFamily2, CurvePath2, LineSeg2,
    NurbsCurve2, Point2, PolynomialSplineCurve2, PredicatePolicy, QuadraticBezier2,
    RationalBezier2, RationalQuadraticBezier2, Real, Segment2, Similarity2, SvgError, SvgGeometry2,
    SvgOptions, export_svg_document, import_svg_document, import_svg_document_with_options,
    parse_svg_path_data,
};

/// Construct an exact ratio for fixtures with nonzero denominators.
fn rational(numerator: i64, denominator: i64) -> Real {
    (Real::from(numerator) / Real::from(denominator)).unwrap()
}

/// Lift integer SVG coordinates into the exact plane.
fn point(x: i64, y: i64) -> Point2 {
    Point2::new(Real::from(x), Real::from(y))
}

/// Isolate one path from all fill and wire contributions to the exported document.
fn single_curve_geometry(curve: Curve2) -> SvgGeometry2 {
    SvgGeometry2::new(
        hypercurve::CurveRegion2::empty(),
        Vec::new(),
        vec![CurvePath2::try_new(vec![curve]).unwrap()],
    )
}

/// Extract one curve from either native wire or path storage and reject unexpected splits.
fn single_imported_curve(geometry: &SvgGeometry2) -> Curve2 {
    match (geometry.wires(), geometry.paths()) {
        ([wire], []) => match wire.segments() {
            [Segment2::Line(line)] => Curve2::try_from(line.clone()).unwrap(),
            [Segment2::Arc(arc)] => Curve2::try_from(arc.clone()).unwrap(),
            segments => panic!("expected one native segment, got {}", segments.len()),
        },
        ([], [path]) => {
            assert_eq!(path.curves().len(), 1);
            path.curves()[0].clone()
        }
        (wires, paths) => panic!(
            "expected one imported curve, got {} wires and {} paths",
            wires.len(),
            paths.len()
        ),
    }
}

/// Keep zero-weight controls at infinity through replay and check three affine image points.
#[test]
fn exact_extension_round_trips_infinite_homogeneous_controls() {
    let controls = vec![
        hypercurve::HomogeneousControl2::new(Real::one(), Real::zero(), Real::one()),
        hypercurve::HomogeneousControl2::new(Real::zero(), Real::one(), Real::zero()),
        hypercurve::HomogeneousControl2::new(-Real::one(), Real::zero(), Real::one()),
    ];
    let Classification::Decided(curve) =
        crate::support::under_classified_result(&PredicatePolicy::STRICT, || {
            RationalBezier2::from_homogeneous_controls(controls.clone())
        })
        .unwrap()
    else {
        panic!("the homogeneous semicircle must have finite endpoints");
    };
    assert!(curve.affine_control_points().unwrap().is_none());
    let nurbs = NurbsCurve2::from_homogeneous_controls(
        2,
        controls,
        vec![
            Real::zero(),
            Real::zero(),
            Real::zero(),
            Real::one(),
            Real::one(),
            Real::one(),
        ],
        hypercurve::SplinePeriodicity2::NonPeriodic,
    )
    .unwrap();
    for source in [
        Curve2::try_from(curve).unwrap(),
        Curve2::try_from(nurbs).unwrap(),
    ] {
        let document = export_svg_document(&single_curve_geometry(source.clone())).unwrap();
        let imported = single_imported_curve(&import_svg_document(&document).unwrap());
        assert_eq!(imported, source);
        let transformed_document =
            document.replace("<path ", "<path transform=\"matrix(2 1 0 3 4 5)\" ");
        let transformed =
            single_imported_curve(&import_svg_document(&transformed_document).unwrap());
        for parameter in [Real::zero(), rational(1, 2), Real::one()] {
            let original = source.point_at(&parameter.clone().into()).unwrap();
            let point = transformed.point_at(&parameter.clone().into()).unwrap();
            let original = original.coordinates().unwrap();
            let point = point.coordinates().unwrap();
            assert_eq!(point.x(), &(Real::from(2) * original.x() + Real::from(4)));
            assert_eq!(
                point.y(),
                &(original.x() + Real::from(3) * original.y() + Real::from(5))
            );
        }
    }
}

/// Remove the first exact payload so replay must read the ordinary display commands.
fn remove_exact_path_attribute(mut document: String) -> String {
    let marker = " data-hypercurve-path=\"";
    let start = document.find(marker).expect("exact path attribute");
    let value_start = start + marker.len();
    let value_end = value_start
        + document[value_start..]
            .find('"')
            .expect("exact path attribute terminator");
    document.replace_range(start..=value_end, "");
    document
}

/// Exercise repeated coordinates, smooth commands, radius correction and degenerate arcs.
#[test]
fn path_parser_covers_every_svg_path_command_family() {
    let paths = parse_svg_path_data(
        "M0 0 l2 0 v2 h-2 z \
         M3 0 C4 0 4 1 5 1 S6 2 7 1 Q8 0 9 1 T11 1",
    )
    .unwrap();

    assert_eq!(paths.len(), 2);
    assert!(paths[0].is_closed());
    assert!(!paths[1].is_closed());
    assert_eq!(paths[0].path().curves().len(), 4);
    assert_eq!(
        paths[1]
            .path()
            .curves()
            .iter()
            .map(|curve| curve.family())
            .collect::<Vec<_>>(),
        [
            CurveFamily2::CubicBezier,
            CurveFamily2::CubicBezier,
            CurveFamily2::QuadraticBezier,
            CurveFamily2::QuadraticBezier,
        ]
    );

    let arcs = parse_svg_path_data("M1 0 A1 1 45 0 1 -1 0 a1 1 0 0 1 2 0 z").unwrap();
    assert_eq!(arcs.len(), 1);
    assert!(arcs[0].is_closed());
    assert_eq!(
        arcs[0]
            .path()
            .curves()
            .iter()
            .map(|curve| curve.family())
            .collect::<Vec<_>>(),
        [CurveFamily2::CircularArc, CurveFamily2::CircularArc]
    );

    let corrected = parse_svg_path_data("M0 0 A1 1 0 0 1 4 0").unwrap();
    assert_eq!(
        corrected[0].path().curves()[0].family(),
        CurveFamily2::CircularArc
    );
    let zero_radius = parse_svg_path_data("M0 0 A0 1 0 0 1 4 0").unwrap();
    assert_eq!(
        zero_radius[0].path().curves()[0].family(),
        CurveFamily2::Line
    );
}

/// Check that a closed cubic fill and a separate cubic stroke keep their roles.
#[test]
fn document_import_preserves_cubic_fills_and_strokes() {
    let geometry = import_svg_document(
        r#"<svg xmlns="http://www.w3.org/2000/svg">
            <path d="M0 0 C0 2 2 2 2 0 Z" stroke="black"/>
        </svg>"#,
    )
    .unwrap();

    assert_eq!(
        crate::support::under(&PredicatePolicy::STRICT, || geometry
            .region()
            .loop_role_counts())
        .unwrap()
        .into_value(),
        (1, 0)
    );
    assert!(
        geometry
            .region()
            .boundary_loops()
            .iter()
            .flat_map(|boundary| boundary.curves().unwrap())
            .any(|curve| {
                curve.geometry().is_some() && curve.family() == CurveFamily2::CubicBezier
            })
    );
    assert!(geometry.wires().is_empty());
    assert_eq!(geometry.paths().len(), 1);
    assert!(
        geometry.paths()[0]
            .curves()
            .iter()
            .any(|curve| curve.family() == CurveFamily2::CubicBezier)
    );
}

/// Count the five filled primitives and the line stroke after shape conversion.
#[test]
fn document_import_supports_all_csgrs_shape_elements() {
    for document in [
        r#"<svg xmlns="http://www.w3.org/2000/svg"><circle cx="3" cy="4" r="2"/></svg>"#,
        r#"<svg xmlns="http://www.w3.org/2000/svg"><ellipse cx="3" cy="4" rx="2" ry="1"/></svg>"#,
        r#"<svg xmlns="http://www.w3.org/2000/svg"><rect x="1" y="2" width="4" height="3" rx="1"/></svg>"#,
        r#"<svg xmlns="http://www.w3.org/2000/svg"><polygon points="0,0 2,0 1,1"/></svg>"#,
        r#"<svg xmlns="http://www.w3.org/2000/svg"><polyline points="0,0 2,0 1,1" stroke="black"/></svg>"#,
    ] {
        let geometry = import_svg_document(document).unwrap();
        assert!(!geometry.region().is_empty(), "{document}");
    }

    let line = import_svg_document(
        r#"<svg xmlns="http://www.w3.org/2000/svg"><line x1="0" y1="1" x2="2" y2="3" fill="none" stroke="black"/></svg>"#,
    )
    .unwrap();
    assert!(line.region().is_empty());
    assert_eq!(line.wires().len(), 1);
}

/// Check which shapes survive nested styles and transform parsing, without testing coordinates.
#[test]
fn document_import_applies_inherited_styles_and_all_affine_transform_forms() {
    let geometry = import_svg_document(
        r#"<svg xmlns="http://www.w3.org/2000/svg">
            <g fill="none" transform="translate(3-4) scale(2) rotate(0) skewX(0) skewY(0)">
                <polygon style="fill:black;fill-rule:evenodd" points="0-0 2-0 2-2 0-2"/>
                <line x2="2" y2="2" stroke="black" transform="matrix(1 0 0 1 1 1)"/>
                <circle r="10" opacity="0%"/>
            </g>
        </svg>"#,
    )
    .unwrap();

    assert!(!geometry.region().is_empty());
    assert_eq!(geometry.wires().len(), 1);
    assert_eq!(
        crate::support::under(&PredicatePolicy::STRICT, || geometry
            .region()
            .loop_role_counts())
        .unwrap()
        .into_value(),
        (1, 0)
    );
}

/// Keep disjoint opaque rectangles and exclude a fully transparent circle.
#[test]
fn document_import_unions_filled_shapes_and_skips_transparent_geometry() {
    let geometry = import_svg_document(
        r#"<svg xmlns="http://www.w3.org/2000/svg">
            <rect width="1" height="1"/>
            <rect x="3" width="1" height="1"/>
            <circle r="100" opacity="0"/>
        </svg>"#,
    )
    .unwrap();

    assert_eq!(
        crate::support::under(&PredicatePolicy::STRICT, || geometry
            .region()
            .loop_role_counts())
        .unwrap()
        .into_value(),
        (2, 0)
    );
}

/// Close a polyline for fill while leaving its stroked traversal open.
#[test]
fn polyline_fill_closes_while_stroke_remains_open() {
    let geometry = import_svg_document(
        r#"<svg xmlns="http://www.w3.org/2000/svg"><polyline points="0,0 2,0 1,1" stroke="black"/></svg>"#,
    )
    .unwrap();

    assert!(!geometry.region().is_empty());
    assert_eq!(geometry.wires().len(), 1);
    assert_ne!(geometry.wires()[0].start(), geometry.wires()[0].end());
}

/// Recover a filled rectangle and one open stroke from the same exported document.
#[test]
fn export_round_trips_filled_and_open_topology() {
    let source = import_svg_document(
        r#"<svg xmlns="http://www.w3.org/2000/svg">
            <rect width="3" height="2"/>
            <path d="M4 0 Q5 2 6 0" fill="none" stroke="black"/>
        </svg>"#,
    )
    .unwrap();
    let document = export_svg_document(&source).unwrap();
    let reparsed = import_svg_document(&document).unwrap();

    assert!(!reparsed.region().is_empty());
    assert_eq!(reparsed.wires().len() + reparsed.paths().len(), 1);
    assert!(document.contains("viewBox="));
    assert!(document.contains("fill-rule=\"evenodd\""));
}

/// Require version-three payloads to restore the original eight authored curve fixtures.
#[test]
fn exact_extension_round_trips_every_curve_family() {
    let one_third = rational(1, 3);
    let square_root_two = Real::from(2).sqrt().unwrap();
    let curves = vec![
        Curve2::try_from(
            LineSeg2::try_new(
                Point2::new(square_root_two.clone(), Real::zero()),
                Point2::new(square_root_two, Real::from(2)),
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_from(
            CircularArc2::from_bulge(point(0, 0), point(2, 0), rational(1, 2)).unwrap(),
        )
        .unwrap(),
        Curve2::try_from(QuadraticBezier2::new(
            point(0, 0),
            Point2::new(one_third.clone(), Real::from(2)),
            point(2, 0),
        ))
        .unwrap(),
        Curve2::try_from(CubicBezier2::new(
            point(0, 0),
            point(0, 2),
            Point2::new(Real::from(2), one_third.clone()),
            point(3, 0),
        ))
        .unwrap(),
        Curve2::try_from(
            RationalQuadraticBezier2::try_new(
                point(0, 0),
                point(1, 2),
                point(2, 0),
                Real::one(),
                one_third.clone(),
                Real::one(),
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_from(
            RationalBezier2::try_new(
                vec![point(0, 0), point(1, 3), point(2, -1), point(4, 0)],
                vec![Real::one(), one_third.clone(), Real::from(2), Real::one()],
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_from(
            crate::support::under(&PredicatePolicy::STRICT, || {
                PolynomialSplineCurve2::try_new(
                    2,
                    vec![point(0, 0), point(1, 2), point(3, 0)],
                    vec![0, 0, 0, 1, 1, 1].into_iter().map(Real::from).collect(),
                )
            })
            .unwrap()
            .into_value(),
        )
        .unwrap(),
        Curve2::try_from(
            crate::support::under(&PredicatePolicy::STRICT, || {
                NurbsCurve2::try_new(
                    2,
                    vec![point(0, 0), point(1, 2), point(3, 0)],
                    vec![Real::one(), one_third, Real::one()],
                    vec![0, 0, 0, 1, 1, 1].into_iter().map(Real::from).collect(),
                )
            })
            .unwrap()
            .into_value(),
        )
        .unwrap(),
    ];

    for source in curves {
        let document = export_svg_document(&single_curve_geometry(source.clone())).unwrap();
        assert!(document.contains("data-hypercurve-path=\"3:"));
        let imported = import_svg_document(&document).unwrap();
        assert_eq!(
            single_imported_curve(&imported),
            source,
            "{:?}",
            source.family()
        );
    }
}

/// Preserve periodic spline representation and period across native extension replay.
#[test]
fn exact_extension_retains_periodic_spline_semantics() {
    let control_points = vec![point(0, 0), point(2, 0), point(2, 2), point(0, 2)];
    let period_knots = vec![0, 1, 2, 3, 4]
        .into_iter()
        .map(Real::from)
        .collect::<Vec<_>>();
    let curves = [
        Curve2::try_periodic_polynomial_bspline(2, control_points.clone(), period_knots.clone())
            .unwrap(),
        Curve2::try_periodic_nurbs(
            2,
            control_points,
            vec![Real::one(), rational(2, 3), Real::from(2), Real::one()],
            period_knots,
        )
        .unwrap(),
    ];

    for source in curves {
        assert!(source.is_periodic());
        let document = export_svg_document(&single_curve_geometry(source.clone())).unwrap();
        let imported = single_imported_curve(&import_svg_document(&document).unwrap());
        assert_eq!(imported, source);
        assert!(imported.is_periodic());
        assert_eq!(imported.period(), source.period());
    }
}

/// Recover four connected segments in order with their individual families intact.
#[test]
fn exact_extension_round_trips_a_connected_mixed_family_path() {
    let curves = vec![
        Curve2::try_from(LineSeg2::try_new(point(0, 0), point(1, 0)).unwrap()).unwrap(),
        Curve2::try_from(QuadraticBezier2::new(point(1, 0), point(2, 2), point(3, 0))).unwrap(),
        Curve2::try_from(
            RationalQuadraticBezier2::try_new(
                point(3, 0),
                point(4, -2),
                point(5, 0),
                Real::one(),
                rational(2, 3),
                Real::one(),
            )
            .unwrap(),
        )
        .unwrap(),
        Curve2::try_from(
            RationalBezier2::try_new(
                vec![point(5, 0), point(6, 2), point(7, -2), point(8, 0)],
                vec![Real::one(), Real::from(2), rational(1, 2), Real::one()],
            )
            .unwrap(),
        )
        .unwrap(),
    ];
    let source = CurvePath2::try_new(curves).unwrap();
    let geometry = SvgGeometry2::new(
        hypercurve::CurveRegion2::empty(),
        Vec::new(),
        vec![source.clone()],
    );
    let imported = import_svg_document(&export_svg_document(&geometry).unwrap()).unwrap();
    assert_eq!(imported.paths(), &[source]);
}

/// Apply a translation to the exact rational curve while retaining its family.
#[test]
fn exact_extension_obeys_svg_transforms_without_family_demotion() {
    let source = Curve2::try_from(
        RationalBezier2::try_new(
            vec![point(0, 0), point(1, 2), point(2, -1), point(3, 0)],
            vec![Real::one(), rational(1, 3), Real::from(2), Real::one()],
        )
        .unwrap(),
    )
    .unwrap();
    let document = export_svg_document(&single_curve_geometry(source.clone()))
        .unwrap()
        .replacen("<path ", "<path transform=\"translate(3 4)\" ", 1);
    let transform = Similarity2::try_from_real_affine(
        Real::one(),
        Real::zero(),
        Real::zero(),
        Real::one(),
        Real::from(3),
        Real::from(4),
    )
    .unwrap();
    let expected = source.transform_similarity(&transform).unwrap();

    let imported = import_svg_document(&document).unwrap();
    let imported_curve = single_imported_curve(&imported);
    assert_eq!(imported_curve, expected);
    assert_eq!(imported_curve.family(), CurveFamily2::RationalBezier);
}

/// Replay line, arc and polynomial Bézier commands after removing exact metadata.
#[test]
fn native_svg_commands_round_trip_natively_representable_families() {
    let curves = [
        (
            Curve2::try_from(LineSeg2::try_new(point(0, 0), point(2, 1)).unwrap()).unwrap(),
            " L ",
        ),
        (
            Curve2::try_from(
                CircularArc2::try_from_center(point(1, 0), point(-1, 0), point(0, 0), true)
                    .unwrap(),
            )
            .unwrap(),
            " A ",
        ),
        (
            Curve2::try_from(QuadraticBezier2::new(point(0, 0), point(1, 2), point(2, 0))).unwrap(),
            " Q ",
        ),
        (
            Curve2::try_from(CubicBezier2::new(
                point(0, 0),
                point(1, 2),
                point(2, 2),
                point(3, 0),
            ))
            .unwrap(),
            " C ",
        ),
    ];

    for (source, command) in curves {
        let document = export_svg_document(&single_curve_geometry(source.clone())).unwrap();
        assert!(document.contains(command), "{:?}", source.family());
        let plain_svg = remove_exact_path_attribute(document);
        let imported = import_svg_document(&plain_svg).unwrap();
        assert_eq!(
            single_imported_curve(&imported),
            source,
            "{:?}",
            source.family()
        );
    }
}

/// Split a full turn for display while replaying its exact single-curve definition.
#[test]
fn full_circle_uses_two_native_arcs_and_exactly_round_trips_as_one_curve() {
    let source = Curve2::try_from(
        CircularArc2::try_from_center(point(2, 0), point(2, 0), point(0, 0), false).unwrap(),
    )
    .unwrap();
    let document = export_svg_document(&single_curve_geometry(source.clone())).unwrap();
    assert_eq!(document.matches(" A ").count(), 2);
    assert_eq!(
        single_imported_curve(&import_svg_document(&document).unwrap()),
        source
    );
}

/// Enforce the byte cap in both directions and reject malformed payloads across versions.
#[test]
fn exact_extension_is_bounded_and_strictly_validated() {
    let geometry = single_curve_geometry(
        Curve2::try_from(CubicBezier2::new(
            point(0, 0),
            point(1, 2),
            point(2, 2),
            point(3, 0),
        ))
        .unwrap(),
    );
    let small = SvgOptions {
        max_extension_bytes: 64,
        ..SvgOptions::default()
    };
    assert!(matches!(
        geometry.to_svg_with_options(small),
        Err(SvgError::SizeOverflow { .. })
    ));

    for extension in ["3:00", "2:00", "1:0", "1:not-hexadecimal", "1:00000000"] {
        let document = format!(
            r#"<svg xmlns="http://www.w3.org/2000/svg"><path fill="none" stroke="black" data-hypercurve-path="{extension}" d="M0 0 L1 1"/></svg>"#
        );
        assert!(import_svg_document(&document).is_err());
    }

    let oversized = format!(
        r#"<svg xmlns="http://www.w3.org/2000/svg"><path fill="none" stroke="black" data-hypercurve-path="3:{}" d="M0 0 L1 1"/></svg>"#,
        "00".repeat(65)
    );
    assert!(matches!(
        import_svg_document_with_options(&oversized, small),
        Err(SvgError::SizeOverflow { .. })
    ));
}

/// Reject malformed shapes and unsupported elements, and require a typed refusal for an ellipse arc.
#[test]
fn strict_import_rejects_unrepresentable_features_and_invalid_dimensions() {
    for document in [
        r#"<svg xmlns="http://www.w3.org/2000/svg"><text>geometry</text></svg>"#,
        r#"<svg xmlns="http://www.w3.org/2000/svg"><line x2="1" stroke="black" stroke-dasharray="1 1"/></svg>"#,
        r#"<svg xmlns="http://www.w3.org/2000/svg"><svg x="1"><rect width="1" height="1"/></svg></svg>"#,
        r#"<svg xmlns="http://www.w3.org/2000/svg"><ellipse rx="2" ry="-1"/></svg>"#,
        r#"<svg xmlns="http://www.w3.org/2000/svg"><rect width="2" height="2" rx="-1"/></svg>"#,
        r#"<svg xmlns="http://www.w3.org/2000/svg"><polygon points="0,0 1,1"/></svg>"#,
    ] {
        assert!(import_svg_document(document).is_err(), "{document}");
    }

    assert!(matches!(
        parse_svg_path_data("M0 0 A2 1 0 0 1 2 0"),
        Err(SvgError::Unsupported(_))
    ));
}

/// Read all emitted viewBox coordinates so an extra or missing value fails comparison.
fn viewport(document: &str) -> Vec<f64> {
    let viewport = document
        .split("viewBox=\"")
        .nth(1)
        .unwrap()
        .split('"')
        .next()
        .unwrap();
    viewport
        .split_whitespace()
        .map(|value| value.parse::<f64>().unwrap())
        .collect::<Vec<_>>()
}

/// The quadratic extrema set the viewport. The exact payload must restore the filled set.
#[test]
fn quadratic_fill_exports_extrema_and_replays_exactly() {
    let source = import_svg_document(
        r#"<svg xmlns="http://www.w3.org/2000/svg"><path d="M0 0 Q2 4 4 0 Q2 -4 0 0 Z"/></svg>"#,
    )
    .unwrap();
    let document = export_svg_document(&source).unwrap();
    // The ordinates ±8t(1−t) reach ±2 at t = 1/2, halfway to the controls.
    assert_eq!(viewport(&document), [0.0, -2.0, 4.0, 4.0]);
    assert!(document.contains("data-hypercurve-path=\""));
    let replay = import_svg_document(&document).unwrap();
    for geometry in [&source, &replay] {
        let bounds = geometry.region().bounds().unwrap().unwrap();
        assert_eq!(bounds.min(), &point(0, -2));
        assert_eq!(bounds.max(), &point(4, 2));
    }
    let difference = source
        .region()
        .boolean_region(replay.region(), hypercurve::BooleanOp::Xor)
        .unwrap();
    assert!(difference.is_empty());
}

/// Exercise the sampling limit and check the deterministic empty document and unit viewport.
#[test]
fn options_bound_import_sampling_and_export_projection() {
    let tight = SvgOptions {
        curve_tolerance: 0.000_001,
        max_curve_segments: 8,
        max_extension_bytes: 4096,
        ..SvgOptions::default()
    };
    assert!(matches!(
        import_svg_document_with_options(
            r#"<svg xmlns="http://www.w3.org/2000/svg"><circle r="10"/></svg>"#,
            tight,
        ),
        Err(SvgError::SizeOverflow { .. })
    ));

    // Empty native documents are valid successful geometry. The unit viewBox
    // supplies display dimensions without adding a geometric boundary.
    let empty = SvgGeometry2::empty().to_svg().unwrap();
    let coordinates = viewport(&empty);
    assert_eq!(coordinates, [0.0, 0.0, 1.0, 1.0]);
    assert!(empty.contains("data-hypercurve-path=\"5:"));
    let replayed = import_svg_document(&empty).unwrap();
    assert!(replayed.region().is_empty());
    assert!(replayed.wires().is_empty() && replayed.paths().is_empty());
    assert_eq!(replayed.to_svg().unwrap(), empty);
}

/// Resolve two same-direction laps by winding or parity before removing duplicate traversal.
#[test]
fn document_import_applies_fill_rule_before_normalizing_repeated_traversal() {
    for (fill_rule, expected) in [
        ("nonzero", hypercurve::RegionPointLocation::Inside),
        ("evenodd", hypercurve::RegionPointLocation::Outside),
    ] {
        let document = format!(
            r#"<svg xmlns="http://www.w3.org/2000/svg"><path fill-rule="{fill_rule}" d="M0 0 L4 0 L4 4 L0 4 L0 0 L4 0 L4 4 L0 4 Z"/></svg>"#
        );
        let geometry = import_svg_document(&document).unwrap();
        assert_eq!(geometry.region().is_empty(), fill_rule == "evenodd");
        let result = crate::support::under(&PredicatePolicy::STRICT, || {
            geometry.region().classify_point(&point(2, 2).into())
        })
        .unwrap();
        assert_eq!(result.certainty, hypercurve::CurveCertainty::Certified);
        assert_eq!(result.value, expected);
    }
}

/// Vary order, orientation and fill rule for nested and overlapping contours.
#[test]
fn compound_fill_uses_global_winding_before_nesting_and_overlap_selection() {
    use hypercurve::{
        CurveCertainty,
        RegionPointLocation::{Boundary, Inside, Outside},
    };
    for (layout, first, same, opposite) in [
        (
            "nested",
            "M0 0 H10 V10 H0 Z",
            "M2 2 H8 V8 H2 Z",
            "M2 2 V8 H8 V2 Z",
        ),
        (
            "overlap",
            "M0 0 H4 V4 H0 Z",
            "M2 0 H6 V4 H2 Z",
            "M2 0 V4 H6 V0 Z",
        ),
    ] {
        for (same_direction, second) in [(true, same), (false, opposite)] {
            for fill in ["nonzero", "evenodd"] {
                for reverse_order in [false, true] {
                    let data = if reverse_order {
                        format!("{second} {first}")
                    } else {
                        format!("{first} {second}")
                    };
                    let document = format!(
                        r#"<svg xmlns="http://www.w3.org/2000/svg"><path fill-rule="{fill}" d="{data}"/></svg>"#
                    );
                    let geometry=import_svg_document(&document).unwrap_or_else(|_| panic!("compound import failed: {layout}, {fill}, same={same_direction}, order={reverse_order}"));
                    let filled = fill == "nonzero" && same_direction;
                    let queries = if layout == "nested" {
                        vec![
                            (1, 1, Inside),
                            (5, 5, if filled { Inside } else { Outside }),
                            (2, 5, if filled { Inside } else { Boundary }),
                            (0, 5, Boundary),
                            (11, 5, Outside),
                        ]
                    } else {
                        vec![
                            (1, 2, Inside),
                            (3, 2, if filled { Inside } else { Outside }),
                            (5, 2, Inside),
                            (2, 2, if filled { Inside } else { Boundary }),
                            (4, 2, if filled { Inside } else { Boundary }),
                            (0, 2, Boundary),
                            (7, 2, Outside),
                        ]
                    };
                    assert_eq!(geometry.region().len(), if filled { 1 } else { 2 });
                    for (x, y, expected) in queries {
                        let result = crate::support::under(&PredicatePolicy::STRICT, || {
                            geometry.region().classify_point(&point(x, y).into())
                        })
                        .unwrap();
                        assert_eq!(result.certainty, CurveCertainty::Certified);
                        assert_eq!(
                            result.value, expected,
                            "{layout}, {fill}, same={same_direction}, order={reverse_order}, point=({x},{y})"
                        );
                    }
                }
            }
        }
    }
}

/// Check material inside a hole and cancellation of opposite traversals.
#[test]
fn compound_fill_preserves_recursive_islands_and_cancels_opposed_traversals() {
    use hypercurve::RegionPointLocation::{Boundary, Inside, Outside};
    for fill in ["nonzero", "evenodd"] {
        let document = format!(
            r#"<svg xmlns="http://www.w3.org/2000/svg"><path fill-rule="{fill}" d="M0 0 H10 V10 H0 Z M2 2 H8 V8 H2 Z M4 4 H6 V6 H4 Z"/></svg>"#
        );
        let geometry = import_svg_document(&document).unwrap();
        for (x, y, expected) in [
            (1, 1, Inside),
            (3, 3, if fill == "nonzero" { Inside } else { Outside }),
            (5, 5, Inside),
            (4, 5, if fill == "nonzero" { Inside } else { Boundary }),
            (11, 5, Outside),
        ] {
            assert_eq!(
                crate::support::under(&PredicatePolicy::STRICT, || geometry
                    .region()
                    .classify_point(&point(x, y).into()))
                .unwrap()
                .into_value(),
                expected
            );
        }
        let canceled = format!(
            r#"<svg xmlns="http://www.w3.org/2000/svg"><path fill-rule="{fill}" d="M0 0 H4 V4 H0 Z M0 0 V4 H4 V0 Z"/></svg>"#
        );
        let geometry = import_svg_document(&canceled).unwrap();
        assert!(geometry.region().is_empty());
        assert_eq!(
            crate::support::under(&PredicatePolicy::STRICT, || geometry
                .region()
                .classify_point(&point(0, 2).into()))
            .unwrap()
            .into_value(),
            Outside
        );
    }
}
