//! Exact sign, range and inheritance of SVG paint factors under both predicate policies.
#![cfg(feature = "svg")]

#[macro_use]
mod support;

#[path = "support/svg_ingress.rs"]
mod svg_ingress;
use svg_ingress::expected_rectangle;

use hypercurve::{
    BooleanOp, CurveCertainty, CurveRegion2, Point2, PredicatePolicy, Segment2, Similarity2,
    SvgError, export_svg_document, import_svg_document,
};

/// Use the native unit square for filled paint and empty-set composition checks.
fn unit_square() -> CurveRegion2 {
    expected_rectangle([0.into(), 0.into(), 1.into(), 1.into()])
}

/// Check exact filled material and directed stroke endpoints for tiny positive opacity and width.
#[test]
fn svg_positive_paint_factors_do_not_underflow() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for attributes in [
            "opacity=\"1e-400\"",
            "opacity=\"1e-400%\"",
            "fill-opacity=\"1e-400\"",
            "fill-opacity=\"1e-400%\"",
            "style=\"opacity:1e-400;fill-opacity:1e-400%\"",
            // Real retains scientific scales beyond Rational's materialized
            // exponent bound. A tiny positive factor still selects paint.
            "opacity=\"1e-10000000\"",
            "fill-opacity=\"1e-10000000%\"",
            "opacity=\"0\" style=\"opacity:1e-400\"",
        ] {
            let document = format!("<svg><path {attributes} d=\"M0 0h1v1h-1z\"/></svg>");
            let outcome = support::under(&policy, || {
                let imported = import_svg_document(&document)?;
                assert!(!imported.is_empty(), "{attributes}");
                assert!(imported.wires().is_empty());
                assert!(imported.paths().is_empty());
                assert!(
                    imported
                        .region()
                        .boolean_region(&unit_square(), BooleanOp::Xor)
                        .unwrap()
                        .is_empty(),
                    "{attributes}"
                );
                Ok::<_, SvgError>(())
            })
            .unwrap();
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
        }
        for attributes in [
            "stroke-opacity=\"1e-400\"",
            "stroke-opacity=\"1e-400%\"",
            "stroke-width=\"1e-400\"",
            "stroke-width=\"1e-10000000\"",
            "style=\"stroke-opacity:1e-400%;stroke-width:1e-400\"",
        ] {
            let document = format!(
                "<svg><path fill=\"none\" stroke=\"black\" {attributes} d=\"M0 0L1 1\"/></svg>"
            );
            let outcome = support::under(&policy, || {
                let imported = import_svg_document(&document)?;
                assert!(!imported.is_empty(), "{attributes}");
                assert!(imported.region().is_empty());
                assert!(imported.paths().is_empty());
                assert_eq!(imported.wires().len(), 1, "{attributes}");
                let segments = imported.wires()[0].segments();
                assert_eq!(segments.len(), 1);
                let Segment2::Line(line) = &segments[0] else {
                    panic!("a positive paint factor must retain the authored line");
                };
                assert_eq!(line.start(), &pt!(0, 0));
                assert_eq!(line.end(), &pt!(1, 1));
                Ok::<_, SvgError>(())
            })
            .unwrap();
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
        }
    }
}

/// Reject negative or oversized opacity, invalid width units and nonfinite or non-decimal tokens.
#[test]
fn svg_invalid_paint_ranges_remain_typed_errors() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for name in ["opacity", "fill-opacity", "stroke-opacity"] {
            for value in [
                "-1e-400",
                "-1e-400%",
                "-1e-10000000",
                "1.00000000000000000001",
                "100.000000000000000001%",
                "NaN",
                "inf",
                "1e400",
                "1e400%",
                "1/2",
            ] {
                for attribute in [
                    format!("{name}=\"{value}\""),
                    format!("style=\"{name}:{value}\""),
                ] {
                    let document = format!("<svg><path {attribute} d=\"M0 0h1v1h-1z\"/></svg>");
                    let error =
                        support::under(&policy, || import_svg_document(&document)).unwrap_err();
                    assert!(
                        matches!(error, SvgError::MalformedInput(_)),
                        "{attribute}: {error:?}"
                    );
                }
            }
        }
        for value in [
            "-1e-400",
            "-1e-10000000",
            "NaN",
            "inf",
            "1e400",
            "1%",
            "1/2",
        ] {
            let document = format!(
                "<svg><path stroke=\"black\" stroke-width=\"{value}\" d=\"M0 0L1 1\"/></svg>"
            );
            let error = support::under(&policy, || import_svg_document(&document)).unwrap_err();
            assert!(
                matches!(error, SvgError::MalformedInput(_)),
                "{value}: {error:?}"
            );
        }
    }
}

/// Distinguish inherited paint from group opacity and verify style overrides, signed zero and visibility.
#[test]
fn svg_paint_inheritance_zero_and_style_precedence_are_exact() {
    let cases = [
        (
            "<svg opacity=\"1e-200\"><g opacity=\"1e-200\"><path d=\"M0 0h1v1h-1z\"/></g></svg>",
            false,
        ),
        (
            "<svg opacity=\"1e-400%\"><g opacity=\"1e-400\"><path d=\"M0 0h1v1h-1z\"/></g></svg>",
            false,
        ),
        (
            "<svg opacity=\"0\"><g opacity=\"1\"><path d=\"M0 0h1v1h-1z\"/></g></svg>",
            true,
        ),
        (
            "<svg opacity=\"1e-400\"><g opacity=\"0\"><path d=\"M0 0h1v1h-1z\"/></g></svg>",
            true,
        ),
        (
            "<svg fill-opacity=\"0\"><path fill-opacity=\"1e-400\" d=\"M0 0h1v1h-1z\"/></svg>",
            false,
        ),
        (
            "<svg fill-opacity=\"1e-400\"><path fill-opacity=\"0\" d=\"M0 0h1v1h-1z\"/></svg>",
            true,
        ),
        (
            "<svg><path opacity=\"1e-400\" style=\"opacity:0\" d=\"M0 0h1v1h-1z\"/></svg>",
            true,
        ),
        ("<svg><path opacity=\"-0\" d=\"M0 0h1v1h-1z\"/></svg>", true),
        (
            "<svg><path opacity=\"-0%\" d=\"M0 0h1v1h-1z\"/></svg>",
            true,
        ),
        (
            "<svg><path fill=\"none\" stroke=\"black\" stroke-width=\"-0\" d=\"M0 0L1 1\"/></svg>",
            true,
        ),
        (
            "<svg stroke-opacity=\"0\" stroke-width=\"0\"><path fill=\"none\" stroke=\"black\" stroke-opacity=\"1e-400\" stroke-width=\"1e-400\" d=\"M0 0L1 1\"/></svg>",
            false,
        ),
        (
            "<svg stroke-opacity=\"1e-400\"><path fill=\"none\" stroke=\"black\" stroke-opacity=\"0\" d=\"M0 0L1 1\"/></svg>",
            true,
        ),
        (
            "<svg display=\"none\"><path opacity=\"1e-400\" d=\"M0 0h1v1h-1z\"/></svg>",
            true,
        ),
        (
            "<svg visibility=\"hidden\"><path visibility=\"visible\" opacity=\"1e-400\" d=\"M0 0h1v1h-1z\"/></svg>",
            false,
        ),
        (
            "<svg><path opacity=\"100%\" fill-opacity=\".5\" d=\"M0 0h1v1h-1z\"/></svg>",
            false,
        ),
    ];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (document, empty) in cases {
            let outcome = support::under(&policy, || import_svg_document(document)).unwrap();
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
            assert_eq!(outcome.value.is_empty(), empty, "{document}");
        }
    }
}

/// Replay a square painted with tiny factors and check its independent reflected bounds and subsequent Booleans.
#[test]
fn svg_positive_paint_survives_native_replay_and_further_boolean() {
    /// Input document passed to the named fresh receiver.
    const REPLAY: &str = "HYPERCURVE_POSITIVE_PAINT_REPLAY";
    let replay = std::env::var(REPLAY).ok();
    let source = "<svg opacity=\"1e-200\"><g opacity=\"1e-200\"><path fill-opacity=\"1e-400%\" d=\"M0 0h1v1h-1z\"/></g></svg>";
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let outcome = support::under(&policy, || {
            let imported = import_svg_document(replay.as_deref().unwrap_or(source))?;
            assert!(imported.wires().is_empty() && imported.paths().is_empty());
            assert!(!imported.is_empty());
            let expected = unit_square();
            assert!(
                imported
                    .region()
                    .boolean_region(&expected, BooleanOp::Xor)
                    .unwrap()
                    .is_empty()
            );
            let text = export_svg_document(&imported)?;
            #[cfg(not(target_arch = "wasm32"))]
            if replay.is_none() {
                svg_ingress::replay(
                    "svg_positive_paint_survives_native_replay_and_further_boolean",
                    REPLAY,
                    &text,
                    None,
                );
            }
            let reloaded = import_svg_document(&text)?;
            assert!(reloaded.wires().is_empty() && reloaded.paths().is_empty());
            assert!(
                reloaded
                    .region()
                    .boolean_region(&expected, BooleanOp::Xor)
                    .unwrap()
                    .is_empty()
            );
            assert_eq!(export_svg_document(&reloaded)?, text);
            let reflection =
                Similarity2::try_from_real_affine(r!(-1), r!(0), r!(0), r!(1), r!(3), r!(0))
                    .unwrap();
            let moved = reloaded.region().transform_similarity(&reflection).unwrap();
            let moved_expected = expected_rectangle([2.into(), 0.into(), 3.into(), 1.into()]);
            assert!(
                moved
                    .boolean_region(&moved_expected, BooleanOp::Xor)
                    .unwrap()
                    .is_empty()
            );
            let empty = moved
                .boolean_region(&moved_expected, BooleanOp::Difference)
                .unwrap();
            assert!(empty.is_empty());
            let restored = empty.boolean_region(&expected, BooleanOp::Union).unwrap();
            assert!(
                restored
                    .boolean_region(&expected, BooleanOp::Xor)
                    .unwrap()
                    .is_empty()
            );
            Ok::<_, SvgError>(())
        })
        .unwrap();
        assert_eq!(outcome.certainty, CurveCertainty::Certified);
    }
    if replay.is_some() {
        println!("\n{}", svg_ingress::receipt(REPLAY, None));
    }
}

/// Distinguish positive, zero and invalid negative paint factors with a 400-digit exponent.
#[test]
fn svg_extreme_scientific_paint_preserves_exact_sign() {
    let exponent = "9".repeat(400);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for name in ["opacity", "fill-opacity", "stroke-opacity", "stroke-width"] {
            for suffix in if name == "stroke-width" {
                &[""][..]
            } else {
                &["", "%"][..]
            } {
                let shape = if matches!(name, "stroke-opacity" | "stroke-width") {
                    "fill=\"none\" stroke=\"black\" d=\"M0 0L1 1\""
                } else {
                    "d=\"M0 0h1v1h-1z\""
                };
                for (significand, expected_empty) in [("1", false), ("0", true)] {
                    let document = format!(
                        "<svg><path {name}=\"{significand}e-{exponent}{suffix}\" {shape}/></svg>"
                    );
                    let outcome = support::under(&policy, || {
                        let imported = import_svg_document(&document)?;
                        assert_eq!(imported.is_empty(), expected_empty, "{name}{suffix}");
                        if !expected_empty {
                            if matches!(name, "stroke-opacity" | "stroke-width") {
                                assert!(imported.region().is_empty());
                                assert!(imported.paths().is_empty());
                                assert_eq!(imported.wires().len(), 1);
                                let [Segment2::Line(line)] = imported.wires()[0].segments() else {
                                    panic!("the exact positive factor must retain one line");
                                };
                                assert_eq!(line.start(), &pt!(0, 0));
                                assert_eq!(line.end(), &pt!(1, 1));
                            } else {
                                assert!(imported.wires().is_empty());
                                assert!(imported.paths().is_empty());
                                assert!(
                                    imported
                                        .region()
                                        .boolean_region(&unit_square(), BooleanOp::Xor)
                                        .unwrap()
                                        .is_empty()
                                );
                            }
                        }
                        Ok::<_, SvgError>(())
                    })
                    .unwrap();
                    assert_eq!(outcome.certainty, CurveCertainty::Certified);
                }
                let document =
                    format!("<svg><path {name}=\"-1e-{exponent}{suffix}\" {shape}/></svg>");
                let error = support::under(&policy, || import_svg_document(&document)).unwrap_err();
                assert!(
                    matches!(error, SvgError::MalformedInput(_)),
                    "{name}{suffix}: {error:?}"
                );
            }
        }
    }
}

/// Validate hidden line and point-list sources before consuming their empty geometry.
#[test]
fn svg_hidden_native_primitives_validate_before_empty_selection() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for hidden in ["opacity=\"0\"", "display=\"none\"", "visibility=\"hidden\""] {
            for primitive in [
                "<line x2=\"NaN\"/>",
                "<line x2=\"1e400\"/>",
                "<line x1=\".1\" x2=\".1\"/>",
                "<polygon/>",
                "<polyline/>",
                "<polygon points=\".1 .2 .4\"/>",
                "<polygon points=\"0,0 1,1\"/>",
                "<polyline points=\"0,0 1e400,0\"/>",
                "<polyline points=\"0,0 1\"/>",
                "<polyline points=\"0,0 0,0\"/>",
                "<polyline points=\"0,0 1,1 0,0\"/>",
            ] {
                for document in [
                    format!("<svg {hidden}>{primitive}</svg>"),
                    format!("<svg><g {hidden}>{primitive}</g></svg>"),
                ] {
                    assert!(
                        matches!(
                            support::under(&policy, || import_svg_document(&document)),
                            Err(SvgError::MalformedInput(detail)) if !detail.is_empty()
                        ),
                        "{document}"
                    );
                }
            }
            for primitive in [
                "<line x1=\".1\" y1=\".2\" x2=\".3\" y2=\".4\"/>",
                "<polygon points=\".1,.2 .4,.2 .4,.6 .1,.6\"/>",
                "<polyline points=\".1,.2 .3,.4\"/>",
            ] {
                let document = format!("<svg {hidden}>{primitive}</svg>");
                let outcome = support::under(&policy, || {
                    let imported = import_svg_document(&document)?;
                    assert!(imported.is_empty());
                    assert!(imported.wires().is_empty() && imported.paths().is_empty());
                    assert!(
                        imported
                            .region()
                            .boolean_region(&unit_square(), BooleanOp::Union)
                            .unwrap()
                            .boolean_region(&unit_square(), BooleanOp::Xor)
                            .unwrap()
                            .is_empty()
                    );
                    Ok::<_, SvgError>(())
                })
                .unwrap();
                assert_eq!(outcome.certainty, CurveCertainty::Certified);
            }
        }
    }
}

/// A document needs one complete SVG root. Never return geometry from a
/// well-formed prefix when another element or unmatched end tag follows it.
#[test]
fn svg_document_requires_one_complete_root() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for document in [
            "",
            "<!-- no drawing -->",
            "<g/>",
            r#"<path d="M0 0h1v1h-1z"/>"#,
            "<svg>",
            "<svg/><svg/>",
            "text<svg/>",
            "<svg/>text",
            r#"<svg><rect width="1" height="1"/></svg><g/>"#,
            r#"<svg><rect width="1" height="1"/>"#,
            r#"<svg><rect width="1" height="1"/></svg"#,
        ] {
            assert!(
                matches!(support::under(&policy, || import_svg_document(document)),
                    Err(SvgError::MalformedInput(detail)) if !detail.is_empty()),
                "{document:?}"
            );
        }
    }
}

/// Closing tags must match the innermost opening even for unpainted
/// elements, annotations and hidden elements outside the supported subset.
#[test]
fn svg_document_pairs_every_element_before_publishing() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for document in [
            "<svg><g></svg></g>",
            "<svg></g></svg>",
            "<svg></svg></svg>",
            "<svg><g/></g></svg>",
            "<svg><title></desc></svg>",
            r#"<svg><g opacity="0"><path d="M0 0"></g></path></svg>"#,
            r#"<svg><g display="none"><other></g></svg>"#,
            r#"<svg><rect width="1" height="1"></path></svg>"#,
            r#"<svg><g visibility="hidden"></svg><rect width="1" height="1"/></g>"#,
        ] {
            assert!(
                matches!(support::under(&policy, || import_svg_document(document)),
                    Err(SvgError::MalformedInput(detail)) if !detail.is_empty()),
                "{document}"
            );
        }
    }
}

/// Empty tags and explicit start/end pairs must impose identical paint,
/// transform and viewport checks even if the parent suppresses all drawing.
#[test]
fn svg_document_checks_self_closing_containers() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (name, attribute, unsupported) in [
            ("g", r#"opacity="-1e-400""#, false),
            ("g", r#"style="stroke-width:-1e-400""#, false),
            ("g", r#"style="fill-opacity""#, false),
            ("svg", r#"fill-rule="unknown""#, false),
            ("svg", r#"fill-opacity="101%""#, false),
            ("svg", r#"transform="translate(1 2 3)""#, false),
            ("g", r#"mask="url(#mask)""#, true),
            ("svg", r#"viewBox="0 0 1 1""#, true),
            ("svg", r#"preserveAspectRatio="none""#, true),
        ] {
            for tag in [
                format!("<{name} {attribute}/>"),
                format!("<{name} {attribute}></{name}>"),
            ] {
                let document = format!(r#"<svg opacity="0">{tag}</svg>"#);
                let error = support::under(&policy, || import_svg_document(&document)).unwrap_err();
                assert!(
                    matches!(
                        (&error, unsupported),
                        (SvgError::MalformedInput(_), false) | (SvgError::Unsupported(_), true)
                    ),
                    "{document}: {error}"
                );
            }
        }
    }
}

/// Self-closing siblings cannot change the active paint or transform.
/// Keep the enclosing transform for the square and restore it after a group.
#[test]
fn svg_document_restores_parent_style_after_empty_elements() {
    let document = concat!(
        "\u{feff}<?xml version=\"1.0\"?>\n<!-- before -->",
        r#"<svg transform="translate(2 0)"><title>Square</title>"#,
        r#"<g transform="translate(7)" opacity="0"/><svg display="none"/>"#,
        r#"<g visibility="hidden"><path d="M0 0"></path></g>"#,
        r#"<rect width="1" height="1"></rect></svg><!-- after -->"#,
    );
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let outcome = support::under(&policy, || {
            let square = import_svg_document(document)?;
            let text = export_svg_document(&square)?;
            let restored = import_svg_document(&text)?;
            assert_eq!(export_svg_document(&restored)?, text);
            // A self-closing group must not hide a later open fill.
            assert!(matches!(
                import_svg_document(r#"<svg><g display="none"/><path d="M0 0H1V1"/></svg>"#),
                Err(SvgError::Geometry(detail)) if detail.contains("open subpath")
            ));
            let expected = expected_rectangle([2.into(), 0.into(), 3.into(), 1.into()]);
            for geometry in [square, restored] {
                assert!(geometry.wires().is_empty() && geometry.paths().is_empty());
                assert!(
                    geometry
                        .region()
                        .boolean_region(&expected, BooleanOp::Xor)
                        .unwrap()
                        .is_empty()
                );
            }
            for empty in [
                "<svg/>",
                "<svg></svg>",
                "<svg><g/><svg/></svg>",
                r#"<svg><g style="color:black;display:none"><rect width="1" height="1"/></g></svg>"#,
            ] {
                let geometry = import_svg_document(empty)?;
                assert!(geometry.is_empty());
                assert!(
                    geometry
                        .region()
                        .boolean_region(&expected, BooleanOp::Union)
                        .unwrap()
                        .boolean_region(&expected, BooleanOp::Xor)
                        .unwrap()
                        .is_empty()
                );
            }
            Ok::<_, SvgError>(())
        })
        .unwrap();
        assert_eq!(outcome.certainty, CurveCertainty::Certified);
    }
}
