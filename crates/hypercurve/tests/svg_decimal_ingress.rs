//! Exact path numbers, circular sweep, transforms and point-list geometry through SVG interchange.
#![cfg(feature = "svg")]

mod support;

#[path = "support/svg_ingress.rs"]
mod svg_ingress;
use svg_ingress::expected_rectangle;

use hypercurve::{
    BooleanOp, CubicBezier2, Curve2, CurveCertainty, CurvePath2, CurveRegion2, Point2,
    PredicatePolicy, QuadraticBezier2, Real, Similarity2, SvgError, SvgGeometry2,
    export_svg_document, import_svg_document, parse_svg_path_data,
};

/// Form an exact rational endpoint, coefficient or parameter from integer literals.
fn ratio(n: i64, d: i64) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}

/// Check each line endpoint of a mixed absolute and relative decimal path.
#[test]
fn svg_path_decimal_coordinates_remain_exact() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let result =
            support::under(&policy, || parse_svg_path_data("M.1 -.2 l.2 .3 H.4 v.1")).unwrap();
        assert_eq!(result.certainty, CurveCertainty::Certified);
        let curves = result.value[0].path().curves();
        let expected = [
            Point2::new(ratio(1, 10), ratio(-1, 5)),
            Point2::new(ratio(3, 10), ratio(1, 10)),
            Point2::new(ratio(2, 5), ratio(1, 10)),
            Point2::new(ratio(2, 5), ratio(1, 5)),
        ];
        assert_eq!(curves.len(), 3);
        for (curve, ends) in curves.iter().zip(expected.windows(2)) {
            for (parameter, expected) in [(Real::zero(), &ends[0]), (Real::one(), &ends[1])] {
                let actual = curve.point_at(&parameter.into()).unwrap();
                assert_eq!(actual.coordinates().unwrap(), expected);
            }
        }
    }
}

/// Preserve adjacent signed tokens, unit differences above 2⁵³ and distances below binary64 range.
#[test]
fn svg_path_scientific_tokens_and_distinct_coordinates_are_not_rounded() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (data, start, end) in [
            (
                "M+1.e-1-.2e+0.3e0-.4e0",
                Point2::new(ratio(1, 10), ratio(-1, 5)),
                Point2::new(ratio(3, 10), ratio(-2, 5)),
            ),
            (
                "M9007199254740992 0L9007199254740993 0",
                Point2::new(Real::from(9_007_199_254_740_992_i64), Real::zero()),
                Point2::new(Real::from(9_007_199_254_740_993_i64), Real::zero()),
            ),
            (
                "M0 0L1e-400 0",
                Point2::new(Real::zero(), Real::zero()),
                Point2::new(
                    (Real::one() / Real::from(10).powi(400.into()).unwrap()).unwrap(),
                    Real::zero(),
                ),
            ),
        ] {
            let result = support::under(&policy, || parse_svg_path_data(data)).unwrap();
            assert_eq!(result.certainty, CurveCertainty::Certified);
            let curves = result.value[0].path().curves();
            assert_eq!(curves.len(), 1);
            for (parameter, expected) in [(Real::zero(), start), (Real::one(), end)] {
                let actual = curves[0].point_at(&parameter.into()).unwrap();
                assert_eq!(actual.coordinates().unwrap(), &expected);
            }
        }
    }
}

/// Compare absolute and relative cubic and quadratic commands, including reflected smooth controls.
#[test]
fn svg_bezier_controls_and_reflections_retain_decimal_values() {
    let p = |x, y| Point2::new(ratio(x, 10), ratio(y, 10));
    let expected = [
        Curve2::try_from(CubicBezier2::new(p(1, 2), p(3, 4), p(5, 6), p(7, 8))).unwrap(),
        Curve2::try_from(CubicBezier2::new(p(7, 8), p(9, 10), p(9, 10), p(11, 12))).unwrap(),
        Curve2::try_from(QuadraticBezier2::new(p(11, 12), p(13, 14), p(15, 16))).unwrap(),
        Curve2::try_from(QuadraticBezier2::new(p(15, 16), p(17, 18), p(17, 18))).unwrap(),
    ];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for data in [
            "M.1 .2C.3 .4 .5 .6 .7 .8S.9 1 1.1 1.2Q1.3 1.4 1.5 1.6T1.7 1.8",
            "m.1 .2c.2 .2 .4 .4 .6 .6s.2 .2 .4 .4q.2 .2 .4 .4t.2 .2",
        ] {
            let result = support::under(&policy, || parse_svg_path_data(data)).unwrap();
            assert_eq!(result.certainty, CurveCertainty::Certified);
            assert_eq!(result.value[0].path().curves(), expected);
        }
    }
}

/// Check signed semicircle midpoints, unequal-radius refusal and malformed tokens.
#[test]
fn svg_compact_arc_flags_preserve_exact_radii_and_ellipse_rejection() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (data, sign) in [
            ("M.1 0A.1 .1 0 01-.1 0", 1),
            ("M.1 0A-.1 -1e-1 0 10-.1 0", -1),
            ("M-.1 0a.1 .1 0 00.2 0", 1),
            ("M-.1 0a-.1 -.1 0 11.2 0", -1),
        ] {
            let result = support::under(&policy, || parse_svg_path_data(data)).unwrap();
            assert_eq!(result.certainty, CurveCertainty::Certified);
            let curve = &result.value[0].path().curves()[0];
            let midpoint = curve.point_at(&ratio(1, 2).into()).unwrap();
            assert_eq!(midpoint.coordinates().unwrap().x(), &Real::zero());
            assert_eq!(midpoint.coordinates().unwrap().y(), &ratio(sign, 10));
        }
        assert!(matches!(
            support::under(&policy, || {
                parse_svg_path_data("M.1 0A.1 .10000000000000001 0 01-.1 0")
            }),
            Err(SvgError::Unsupported(_))
        ));
        for malformed in [
            "M0 0A1 1 0 2 0 1 0",
            "M0 0L1e 2",
            "M0 0LNaN 1",
            "M0 0L1 2em",
            "M0 0L1 2ex",
            "M0 0L1 2Em",
            "M0 0L1 2Ex",
        ] {
            assert!(matches!(
                parse_svg_path_data(malformed),
                Err(SvgError::MalformedInput(_))
            ));
        }
    }
}

/// A draw command after closepath starts a new subpath at the preceding move point.
#[test]
fn svg_closepath_retains_the_origin_for_following_draw_commands() {
    let paths = parse_svg_path_data("M2 3h2v1zz l-1 0v-1z m4 0h1").unwrap();
    let [first, second, third] = paths.as_slice() else {
        panic!("three drawable subpaths")
    };
    assert!(first.is_closed() && second.is_closed() && !third.is_closed());
    let expected = [(2, 3), (1, 3), (1, 2), (2, 3)];
    assert_eq!(second.path().curves().len(), 3);
    for (curve, pair) in second.path().curves().iter().zip(expected.windows(2)) {
        assert_eq!(
            curve.start().coordinates(),
            Some(&Point2::from_values(pair[0].0, pair[0].1))
        );
        assert_eq!(
            curve.end().coordinates(),
            Some(&Point2::from_values(pair[1].0, pair[1].1))
        );
    }
    let [last] = third.path().curves() else {
        panic!("one final line")
    };
    assert_eq!(last.start().coordinates(), Some(&Point2::from_values(6, 3)));
    assert_eq!(last.end().coordinates(), Some(&Point2::from_values(7, 3)));
}

/// Check the ordinary display line and viewport as binary64 values independently of the native path.
#[test]
fn svg_display_preserves_tiny_finite_coordinates() {
    let original =
        r#"<svg><line stroke="black" x1="-1e-30" y1="1e-24" x2="1e-30" y2="2e-24"/></svg>"#;
    let geometry = import_svg_document(original).unwrap();
    let text = export_svg_document(&geometry).unwrap();
    let data = text
        .split_once(" d=\"")
        .unwrap()
        .1
        .split('"')
        .next()
        .unwrap();
    let segments: Vec<_> = svgtypes::PathParser::from(data)
        .map(Result::unwrap)
        .collect();
    assert_eq!(
        segments,
        [
            svgtypes::PathSegment::MoveTo {
                abs: true,
                x: -1e-30,
                y: 1e-24
            },
            svgtypes::PathSegment::LineTo {
                abs: true,
                x: 1e-30,
                y: 2e-24
            },
        ]
    );
    let view = text
        .split_once("viewBox=\"")
        .unwrap()
        .1
        .split('"')
        .next()
        .unwrap();
    let bounds: Vec<_> = view
        .split_whitespace()
        .map(|v| v.parse::<f64>().unwrap())
        .collect();
    assert_eq!(bounds, [-1e-30, 1e-24, 2e-30, 1e-24]);
}

/// Two finite world bounds can have an unrepresentable display width.
#[test]
fn svg_export_rejects_overflow_of_the_viewport_extent() {
    let geometry =
        import_svg_document(r#"<svg><line stroke="black" x1="-1e308" x2="1e308" y2="1"/></svg>"#)
            .unwrap();
    assert!(
        matches!(export_svg_document(&geometry), Err(SvgError::Geometry(detail)) if detail.contains("viewport"))
    );
}

/// Check the four SVG center and direction choices for the same endpoints and radius.
#[test]
fn svg_arc_flags_select_the_original_center_and_traversal() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (flags, center, clockwise) in [
            ("00", Point2::from_values(1, 1), true),
            ("01", Point2::from_values(0, 0), false),
            ("10", Point2::from_values(0, 0), true),
            ("11", Point2::from_values(1, 1), false),
        ] {
            let data = format!("M1 0 A1 1 0 {flags} 0 1");
            let result = support::under(&policy, || parse_svg_path_data(&data)).unwrap();
            assert_eq!(result.certainty, CurveCertainty::Certified);
            let [path] = result.value.as_slice() else {
                panic!("one subpath for {data}")
            };
            let [curve] = path.path().curves() else {
                panic!("one arc for {data}")
            };
            let Some(hypercurve::CurveGeometry2::CircularArc(arc)) = curve.geometry() else {
                panic!("expected native circle for {data}")
            };
            assert_eq!(arc.center(), &center, "{data}");
            assert_eq!(arc.is_clockwise(), clockwise, "{data}");
            assert_eq!(arc.start(), &Point2::from_values(1, 0));
            assert_eq!(arc.end(), &Point2::from_values(0, 1));
        }
    }
}

/// Read the ordinary SVG display commands independently of the native extension and importer.
#[test]
fn svg_export_writes_standard_sweeps_for_minor_major_and_full_arcs() {
    use svgtypes::{PathParser, PathSegment};
    for clockwise in [false, true] {
        for full in [false, true] {
            let start = Point2::from_values(1, 0);
            let end = if full {
                start.clone()
            } else {
                Point2::from_values(0, 1)
            };
            let arc = hypercurve::CircularArc2::try_from_center(
                start,
                end,
                Point2::from_values(0, 0),
                clockwise,
            )
            .unwrap();
            let path = CurvePath2::try_new(vec![arc.try_into().unwrap()]).unwrap();
            let text = export_svg_document(&SvgGeometry2::new(
                CurveRegion2::empty(),
                vec![],
                vec![path],
            ))
            .unwrap();
            let data = text
                .split_once(" d=\"")
                .unwrap()
                .1
                .split('"')
                .next()
                .unwrap();
            let mut segments = PathParser::from(data).map(Result::unwrap);
            assert_eq!(
                segments.next(),
                Some(PathSegment::MoveTo {
                    abs: true,
                    x: 1.0,
                    y: 0.0
                })
            );
            let ends: &[(f64, f64)] = if full {
                &[(-1.0, 0.0), (1.0, 0.0)]
            } else {
                &[(0.0, 1.0)]
            };
            for &(x, y) in ends {
                assert_eq!(
                    segments.next(),
                    Some(PathSegment::EllipticalArc {
                        abs: true,
                        rx: 1.0,
                        ry: 1.0,
                        x_axis_rotation: 0.0,
                        large_arc: !full && clockwise,
                        sweep: !clockwise,
                        x,
                        y,
                    })
                );
            }
            assert!(segments.next().is_none());
        }
    }
}

/// Recover the same rational rectangle from path coordinates or nested transforms, then reflect and erase it.
#[test]
fn svg_decimal_filled_region_survives_boolean_and_native_replay() {
    /// Input document passed to the named fresh receiver.
    const REPLAY: &str = "HYPERCURVE_DECIMAL_SVG_REPLAY";
    let replay_input = std::env::var(REPLAY).ok();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for document in [
            "<svg xmlns=\"http://www.w3.org/2000/svg\"><path d=\"M.1 .2h.3v.4h-.3z\"/></svg>",
            "<svg xmlns=\"http://www.w3.org/2000/svg\"><g transform=\"translate(.1 .2)\"><path transform=\"scale(.3 .4)\" d=\"M0 0h1v1h-1z\"/></g></svg>",
        ] {
            let result = support::under(&policy, || {
                let expected =
                    expected_rectangle([ratio(1, 10), ratio(1, 5), ratio(2, 5), ratio(3, 5)]);
                let imported = import_svg_document(replay_input.as_deref().unwrap_or(document))?;
                assert!(imported.wires().is_empty() && imported.paths().is_empty());
                assert!(
                    imported
                        .region()
                        .boolean_region(&expected, BooleanOp::Xor)
                        .unwrap()
                        .is_empty()
                );
                let text = export_svg_document(&imported)?;
                #[cfg(not(target_arch = "wasm32"))]
                if replay_input.is_none() {
                    svg_ingress::replay(
                        "svg_decimal_filled_region_survives_boolean_and_native_replay",
                        REPLAY,
                        &text,
                        None,
                    );
                }
                let replayed = import_svg_document(&text)?;
                assert!(replayed.wires().is_empty() && replayed.paths().is_empty());
                let transform = Similarity2::try_from_real_affine(
                    2.into(),
                    0.into(),
                    0.into(),
                    (-2).into(),
                    ratio(1, 7),
                    ratio(-2, 7),
                )
                .unwrap();
                let moved = replayed.region().transform_similarity(&transform).unwrap();
                let moved_expected = expected_rectangle([
                    ratio(12, 35),
                    ratio(-52, 35),
                    ratio(33, 35),
                    ratio(-24, 35),
                ]);
                assert!(
                    moved
                        .boolean_region(&moved_expected, BooleanOp::Xor)
                        .unwrap()
                        .is_empty()
                );
                assert!(
                    replayed
                        .region()
                        .boolean_region(&expected, BooleanOp::Xor)
                        .unwrap()
                        .is_empty()
                );
                let remainder = replayed
                    .region()
                    .boolean_region(&expected, BooleanOp::Difference)
                    .unwrap();
                assert!(remainder.is_empty());
                assert!(
                    remainder
                        .boolean_region(&expected, BooleanOp::Union)
                        .unwrap()
                        .boolean_region(&expected, BooleanOp::Xor)
                        .unwrap()
                        .is_empty()
                );
                Ok::<_, SvgError>(SvgGeometry2::new(remainder, vec![], vec![]))
            })
            .unwrap();
            assert_eq!(result.certainty, CurveCertainty::Certified);
        }
    }
    if replay_input.is_some() {
        println!("\n{}", svg_ingress::receipt(REPLAY, None));
    }
}

/// Compare matrix, translation and scale results with independent exact endpoint coordinates.
#[test]
fn svg_matrix_and_translation_tokens_remain_exact() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let tiny = (Real::one() / Real::from(10).powi(400.into()).unwrap()).unwrap();
        let fine_scale =
            Real::one() + (Real::one() / Real::from(10).powi(20.into()).unwrap()).unwrap();
        for (transform, start, end) in [
            (
                "matrix(.1 .2 .3 .4 .5 .6)",
                Point2::new(ratio(6, 5), ratio(8, 5)),
                Point2::new(ratio(2, 1), ratio(14, 5)),
            ),
            (
                "translate(1e-400)",
                Point2::new(Real::one() + tiny.clone(), Real::from(2)),
                Point2::new(Real::from(3) + tiny.clone(), Real::from(4)),
            ),
            (
                "scale(1.00000000000000000001 1)",
                Point2::new(fine_scale.clone(), Real::from(2)),
                Point2::new(Real::from(3) * fine_scale, Real::from(4)),
            ),
        ] {
            let document = format!(
                r#"<svg><path fill="none" stroke="black" transform="{transform}" d="M1 2L3 4"/></svg>"#
            );
            let outcome = support::under(&policy, || import_svg_document(&document)).unwrap();
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
            assert_native_attribute_line(&outcome.value, &start, &end);
        }
    }
}

/// Retain a unit translation between large canceling outer and inner translations.
#[test]
fn svg_nested_transforms_do_not_round_intermediate_composition() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let outcome = support::under(&policy, || import_svg_document(r#"<svg><g transform="translate(10000000000000000)"><g transform="translate(1)"><path fill="none" stroke="black" transform="translate(-10000000000000000)" d="M0 0L1 0"/></g></g></svg>"#)).unwrap();
        assert_eq!(outcome.certainty, CurveCertainty::Certified);
        let [wire] = outcome.value.wires() else {
            panic!("one native wire required");
        };
        let [hypercurve::Segment2::Line(line)] = wire.segments() else {
            panic!("one native line required");
        };
        assert_eq!(line.start(), &Point2::new(Real::one(), Real::zero()));
        assert_eq!(line.end(), &Point2::new(Real::from(2), Real::zero()));
    }
}

/// Exported document for a single transform, paired with its endpoint selector.
const ROTATION_DOCUMENT: &str = "HYPERCURVE_SVG_ROTATION_REPLAY";
/// Select one independent endpoint pair only while checking a replayed document.
const ROTATION_CASE: &str = "HYPERCURVE_SVG_ROTATION_CASE";

/// An inherited selector alone must never skip authored cases. A document
/// without its selector must fail before verification against any endpoints.
#[cfg(not(target_arch = "wasm32"))]
#[test]
fn rotation_replay_requires_both_document_and_selector() {
    for (key, value) in [(ROTATION_CASE, "1"), (ROTATION_DOCUMENT, "<svg/>")] {
        let output =
            svg_ingress::child::command("svg_rotation_centers_and_skews_use_exact_trigonometry")
                .env_remove(ROTATION_CASE)
                .env_remove(ROTATION_DOCUMENT)
                .env(key, value)
                .output()
                .unwrap();
        let stderr = String::from_utf8(output.stderr).unwrap();
        assert!(
            !output.status.success() && stderr.contains("incomplete transform replay"),
            "{stderr}"
        );
        assert!(
            !String::from_utf8(output.stdout)
                .unwrap()
                .contains("verified SVG input")
        );
    }
}

/// Check both ends of each rotated or skewed line before and after case-selected native replay.
#[test]
fn svg_rotation_centers_and_skews_use_exact_trigonometry() {
    let replay_input =
        std::env::var_os(ROTATION_DOCUMENT).map(|value| value.into_string().unwrap());
    let replay_case = std::env::var_os(ROTATION_CASE)
        .map(|value| value.into_string().unwrap().parse::<usize>().unwrap());
    assert_eq!(
        replay_input.is_some(),
        replay_case.is_some(),
        "incomplete transform replay"
    );
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let half_root_two = ratio(1, 2) * Real::from(2).sqrt().unwrap();
        let mut executed = 0;
        for (index, (transform, data, start, end)) in [
            (
                "rotate(90 .1 .2)",
                "M.1 .2L.2 .2",
                Point2::new(ratio(1, 10), ratio(1, 5)),
                Point2::new(ratio(1, 10), ratio(3, 10)),
            ),
            (
                "rotate(30)",
                "M0 0L2 0",
                Point2::new(Real::zero(), Real::zero()),
                Point2::new(Real::from(3).sqrt().unwrap(), Real::one()),
            ),
            (
                "rotate(45 .1 .2)",
                "M.1 .2L1.1 .2",
                Point2::new(ratio(1, 10), ratio(1, 5)),
                Point2::new(
                    ratio(1, 10) + half_root_two.clone(),
                    ratio(1, 5) + half_root_two,
                ),
            ),
            (
                "skewX(45)",
                "M0 1L1 1",
                Point2::new(Real::one(), Real::one()),
                Point2::new(Real::from(2), Real::one()),
            ),
            (
                "skewY(-45)",
                "M1 0L1 1",
                Point2::new(Real::one(), -Real::one()),
                Point2::new(Real::one(), Real::zero()),
            ),
        ]
        .into_iter()
        .enumerate()
        {
            if replay_case.is_some_and(|selected| selected != index) {
                continue;
            }
            executed += 1;
            let authored = format!(
                r#"<svg><path fill="none" stroke="black" transform="{transform}" d="{data}"/></svg>"#
            );
            let document = replay_input.as_deref().unwrap_or(&authored);
            let outcome = support::under(&policy, || import_svg_document(document)).unwrap();
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
            assert_native_attribute_line(&outcome.value, &start, &end);
            let encoded = export_svg_document(&outcome.value).unwrap();
            let replayed = import_svg_document(&encoded).unwrap();
            assert_native_attribute_line(&replayed, &start, &end);
            assert_eq!(export_svg_document(&replayed).unwrap(), encoded);
            #[cfg(not(target_arch = "wasm32"))]
            if replay_input.is_none() {
                svg_ingress::replay(
                    "svg_rotation_centers_and_skews_use_exact_trigonometry",
                    ROTATION_DOCUMENT,
                    &encoded,
                    Some((ROTATION_CASE, index)),
                );
            }
        }
        assert_eq!(executed, if replay_case.is_some() { 1 } else { 5 });
    }
    if replay_input.is_some() {
        println!("\n{}", svg_ingress::receipt(ROTATION_DOCUMENT, replay_case));
    }
}

/// Separate malformed transform parameters from singular trigonometric skew values.
#[test]
fn svg_transform_invalid_grammar_and_undefined_skews_remain_typed() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for transform in [
            "translate(NaN)",
            "matrix(1 0 0)",
            "rotate(1 2)",
            "scale(1 2 3)",
            "skewX(0 1)",
            "rotate(1e)",
            "matrix(1e400 0 0 1 0 0)",
        ] {
            let document = format!(
                r#"<svg><path fill="none" stroke="black" transform="{transform}" d="M0 0L1 1"/></svg>"#
            );
            assert!(
                matches!(
                    support::under(&policy, || import_svg_document(&document)),
                    Err(SvgError::MalformedInput(_))
                ),
                "{transform}"
            );
        }
        for transform in ["skewX(90)", "skewY(-90)"] {
            let document = format!(
                r#"<svg><path fill="none" stroke="black" transform="{transform}" d="M0 0L1 1"/></svg>"#
            );
            assert!(
                matches!(
                    support::under(&policy, || import_svg_document(&document)),
                    Err(SvgError::Scalar(_))
                ),
                "{transform}"
            );
        }
    }
}

/// Require the whole document to consist of one directed native line with the supplied endpoints.
fn assert_native_attribute_line(geometry: &SvgGeometry2, start: &Point2, end: &Point2) {
    assert!(geometry.region().is_empty());
    assert!(geometry.paths().is_empty());
    let [wire] = geometry.wires() else {
        panic!("one native wire required");
    };
    let [hypercurve::Segment2::Line(line)] = wire.segments() else {
        panic!("one native line required");
    };
    assert_eq!(line.start(), start);
    assert_eq!(line.end(), end);
}

/// Retain decimal, large-integer and tiny line endpoints through exact native export and replay.
#[test]
fn svg_native_line_attributes_retain_exact_coordinates() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (attributes, start, end) in [
            (
                "x1=\".1\" y1=\".2\" x2=\".3\" y2=\".4\"",
                Point2::new(ratio(1, 10), ratio(1, 5)),
                Point2::new(ratio(3, 10), ratio(2, 5)),
            ),
            (
                "x1=\"9007199254740992\" x2=\"9007199254740993\"",
                Point2::new(Real::from(9_007_199_254_740_992_i64), Real::zero()),
                Point2::new(Real::from(9_007_199_254_740_993_i64), Real::zero()),
            ),
            (
                "x2=\"1e-400\"",
                Point2::new(Real::zero(), Real::zero()),
                Point2::new(
                    (Real::one() / Real::from(10).powi(400.into()).unwrap()).unwrap(),
                    Real::zero(),
                ),
            ),
        ] {
            let document = format!("<svg><line stroke=\"black\" {attributes}/></svg>");
            let outcome = support::under(&policy, || {
                let imported = import_svg_document(&document)?;
                assert_native_attribute_line(&imported, &start, &end);
                let text = export_svg_document(&imported)?;
                assert!(text.contains("data-hypercurve-path=\""));
                let replayed = import_svg_document(&text)?;
                assert_native_attribute_line(&replayed, &start, &end);
                assert_eq!(export_svg_document(&replayed)?, text);
                Ok::<_, SvgError>(())
            })
            .unwrap();
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
        }
    }
}

/// Read a two-point polyline as one directed native line and check both exact endpoints after replay.
#[test]
fn svg_point_list_coordinates_retain_exact_values_and_native_replay() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (points, start, end) in [
            (
                ".1,.2 .3,.4",
                Point2::new(ratio(1, 10), ratio(1, 5)),
                Point2::new(ratio(3, 10), ratio(2, 5)),
            ),
            (
                "+1.e-1-.2e+0.3e0-.4e0",
                Point2::new(ratio(1, 10), ratio(-1, 5)),
                Point2::new(ratio(3, 10), ratio(-2, 5)),
            ),
            (
                "9007199254740992,0 9007199254740993,0",
                Point2::new(Real::from(9_007_199_254_740_992_i64), Real::zero()),
                Point2::new(Real::from(9_007_199_254_740_993_i64), Real::zero()),
            ),
            (
                "0,0 1e-400,0",
                Point2::new(Real::zero(), Real::zero()),
                Point2::new(
                    (Real::one() / Real::from(10).powi(400.into()).unwrap()).unwrap(),
                    Real::zero(),
                ),
            ),
        ] {
            let document = format!(
                "<svg><polyline fill=\"none\" stroke=\"black\" points=\"{points}\"/></svg>"
            );
            let outcome = support::under(&policy, || {
                let imported = import_svg_document(&document)?;
                assert_native_attribute_line(&imported, &start, &end);
                let text = export_svg_document(&imported)?;
                let replayed = import_svg_document(&text)?;
                assert_native_attribute_line(&replayed, &start, &end);
                assert_eq!(export_svg_document(&replayed)?, text);
                Ok::<_, SvgError>(())
            })
            .unwrap();
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
        }
    }
}

/// Require polygon and implicitly closed filled polyline to survive replay, reflection and Boolean composition.
#[test]
fn svg_point_list_filled_region_survives_replay_and_further_operations() {
    /// Input document passed to the named fresh receiver.
    const REPLAY: &str = "HYPERCURVE_NATIVE_POINT_LIST_REPLAY";
    let replay = std::env::var(REPLAY).ok();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for tag in ["polygon", "polyline"] {
            let document = format!("<svg><{tag} points=\".1 .2 .4 .2 .4 .6 .1 .6\"/></svg>");
            let outcome = support::under(&policy, || {
                let expected =
                    expected_rectangle([ratio(1, 10), ratio(1, 5), ratio(2, 5), ratio(3, 5)]);
                let imported = import_svg_document(replay.as_deref().unwrap_or(&document))?;
                assert!(imported.wires().is_empty() && imported.paths().is_empty());
                assert!(
                    imported
                        .region()
                        .boolean_region(&expected, BooleanOp::Xor)
                        .unwrap()
                        .is_empty(),
                    "{tag}"
                );
                let text = export_svg_document(&imported)?;
                #[cfg(not(target_arch = "wasm32"))]
                if replay.is_none() {
                    svg_ingress::replay(
                        "svg_point_list_filled_region_survives_replay_and_further_operations",
                        REPLAY,
                        &text,
                        None,
                    );
                }
                let replayed = import_svg_document(&text)?;
                assert!(replayed.wires().is_empty() && replayed.paths().is_empty());
                assert!(
                    replayed
                        .region()
                        .boolean_region(&expected, BooleanOp::Xor)
                        .unwrap()
                        .is_empty()
                );
                assert_eq!(export_svg_document(&replayed)?, text);
                let reflection = Similarity2::try_from_real_affine(
                    2.into(),
                    0.into(),
                    0.into(),
                    (-2).into(),
                    ratio(1, 7),
                    ratio(-2, 7),
                )
                .unwrap();
                let moved = replayed.region().transform_similarity(&reflection).unwrap();
                let moved_expected = expected_rectangle([
                    ratio(12, 35),
                    ratio(-52, 35),
                    ratio(33, 35),
                    ratio(-24, 35),
                ]);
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
                assert!(
                    empty
                        .boolean_region(&expected, BooleanOp::Union)
                        .unwrap()
                        .boolean_region(&expected, BooleanOp::Xor)
                        .unwrap()
                        .is_empty()
                );
                Ok::<_, SvgError>(())
            })
            .unwrap();
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
        }
    }
    if replay.is_some() {
        println!("\n{}", svg_ingress::receipt(REPLAY, None));
    }
}

/// Reject malformed coordinates and degenerate native primitives even when paint would hide them.
#[test]
fn svg_native_attribute_grammar_and_degeneracy_remain_typed() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for element in [
            "<line stroke=\"black\" x2=\"NaN\"/>",
            "<line stroke=\"black\" x2=\"inf\"/>",
            "<line stroke=\"black\" x2=\"1e400\"/>",
            "<line stroke=\"black\" x2=\"1em\"/>",
            "<line stroke=\"black\" x2=\"1/2\"/>",
            "<line stroke=\"black\" x1=\".1\" x2=\".1\" y1=\".2\" y2=\".2\"/>",
            "<line fill=\"none\" stroke=\"none\" x2=\"NaN\"/>",
            "<polyline fill=\"none\" stroke=\"black\" points=\"0,0 1e400,0\"/>",
            "<polyline fill=\"none\" stroke=\"black\" points=\"0,0 1em,0\"/>",
            "<polyline fill=\"none\" stroke=\"black\" points=\"0,0 1/2,0\"/>",
            "<polyline fill=\"none\" stroke=\"black\" points=\"0,0 0,0\"/>",
            "<polyline fill=\"none\" stroke=\"none\" points=\"0,0 1\"/>",
            "<polygon points=\"0,0 1,1\"/>",
        ] {
            let document = format!("<svg>{element}</svg>");
            assert!(
                matches!(
                    support::under(&policy, || import_svg_document(&document)),
                    Err(SvgError::MalformedInput(_))
                ),
                "{element}"
            );
        }
        let outcome = support::under(&policy, || {
            import_svg_document("<svg><line fill=\"none\" stroke=\"none\" x2=\"1\"/></svg>")
        })
        .unwrap();
        assert_eq!(outcome.certainty, CurveCertainty::Certified);
        assert!(outcome.value.is_empty());
    }
}
