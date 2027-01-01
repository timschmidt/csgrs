//! Native filled-region replay, display independence and inherited topology certainty through subsequent operations.

#![cfg(feature = "svg")]

/// Runs this suite’s native document checks in a separate process.
#[path = "support/replay.rs"]
mod replay;

use hypercurve::{
    BooleanOp, CircularArc2, Curve2, CurveCertainty, CurvePath2, CurveRegion2, FillRule,
    OffsetCornerStyle2, Point2, PredicatePolicy, QuadraticBezier2, Real, RegionPointLocation,
    SvgError, SvgGeometry2, SvgOptions, export_svg_document, export_svg_document_with_options,
    import_svg_document, import_svg_document_with_options,
};
use std::fmt::Write;

/// Constructs an exact rational coordinate or offset distance for the fixtures.
fn q(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}
/// Embeds integer display or model coordinates as an exact point.
fn point(x: i32, y: i32) -> Point2 {
    Point2::new(x.into(), y.into())
}
/// Builds a counterclockwise four-line boundary with positive fixture dimensions.
fn rectangle(x: i32, y: i32, width: i32, height: i32) -> CurvePath2 {
    let p = [
        point(x, y),
        point(x + width, y),
        point(x + width, y + height),
        point(x, y + height),
    ];
    CurvePath2::try_new(
        (0..4)
            .map(|i| Curve2::try_line(p[i].clone().into(), p[(i + 1) % 4].clone().into()).unwrap())
            .collect(),
    )
    .unwrap()
}
/// Regularizes the supplied boundaries under nonzero winding and stores the filled region in an SVG model.
fn geometry(paths: &[CurvePath2]) -> SvgGeometry2 {
    SvgGeometry2::new(
        CurveRegion2::try_from_boundary_paths(paths, FillRule::NonZero).unwrap(),
        vec![],
        vec![],
    )
}
/// Borrows the first native path attribute emitted by the fixture exporter.
fn extension(text: &str) -> &str {
    text.split("data-hypercurve-path=\"")
        .nth(1)
        .unwrap()
        .split('"')
        .next()
        .unwrap()
}
/// Formats compound graph bytes as a version-five hexadecimal attribute.
fn encoded(bytes: &[u8]) -> String {
    let mut result = String::from("5:");
    for byte in bytes {
        write!(&mut result, "{byte:02x}").unwrap();
    }
    result
}
/// Recovers the bytes from a version-five fixture attribute for wire-level assertions.
fn decoded(text: &str) -> Vec<u8> {
    let hex = extension(text).strip_prefix("5:").unwrap();
    (0..hex.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap())
        .collect()
}
/// Wraps supplied graph bytes in a filled SVG element with an independent display triangle.
fn document(bytes: &[u8]) -> String {
    format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\"><path fill=\"black\" stroke=\"none\" data-hypercurve-path=\"{}\" d=\"M0 0 L20 0 L20 20 Z\"/></svg>",
        encoded(bytes)
    )
}
/// Checks exact regularized set equality by requiring empty symmetric difference.
fn assert_same_set(first: &CurveRegion2, second: &CurveRegion2) {
    assert!(
        first
            .boolean_region(second, BooleanOp::Xor)
            .unwrap()
            .is_empty()
    );
}

/// Checks shell and hole counts, six exact locations, native bytes and paired miter offsets.
#[test]
fn compound_region_replay_retains_holes_islands_and_disconnected_material() {
    let source = geometry(&[
        rectangle(0, 0, 10, 10),
        rectangle(2, 2, 6, 6).reversed().unwrap(),
        rectangle(4, 4, 2, 2),
        rectangle(20, 0, 2, 2),
    ]);
    let text = export_svg_document(&source).unwrap();
    assert_eq!(text.matches("data-hypercurve-path=\"5:").count(), 1);
    let restored = import_svg_document(&text).unwrap();
    assert!(restored.wires().is_empty() && restored.paths().is_empty());
    assert_eq!(restored.region().loop_role_counts().unwrap(), (3, 1));
    for (p, expected) in [
        (point(1, 1), RegionPointLocation::Inside),
        (point(3, 3), RegionPointLocation::Outside),
        (point(5, 5), RegionPointLocation::Inside),
        (point(21, 1), RegionPointLocation::Inside),
        (point(15, 1), RegionPointLocation::Outside),
        (point(2, 3), RegionPointLocation::Boundary),
    ] {
        assert_eq!(
            restored.region().classify_point(&p.into()).unwrap(),
            expected
        );
    }
    assert_same_set(restored.region(), source.region());
    assert_eq!(export_svg_document(&restored).unwrap(), text);
    let grown = restored
        .region()
        .offset(
            q(1, 4),
            &OffsetCornerStyle2::Miter {
                limit: Real::from(2),
            },
        )
        .unwrap();
    let again = grown
        .offset(
            q(-1, 4),
            &OffsetCornerStyle2::Miter {
                limit: Real::from(2),
            },
        )
        .unwrap();
    assert_same_set(&again, source.region());
}

/// Checks a radical-centered unit circle against a replacement display triangle at three export settings.
#[test]
fn filled_circle_metadata_preserves_exact_boundary_across_display_tolerances() {
    let x = Real::from(2).sqrt().unwrap();
    let center = Point2::new(x.clone(), Real::from(3));
    let endpoint = Point2::new(&x + Real::one(), Real::from(3));
    let circle = CurvePath2::try_new(vec![
        CircularArc2::try_from_center(endpoint.clone(), endpoint, center.clone(), false)
            .unwrap()
            .try_into()
            .unwrap(),
    ])
    .unwrap();
    let source = geometry(&[circle]);
    let boundary = Point2::new(&x + q(3, 5), Real::from(3) + q(4, 5));
    let mut extensions = Vec::new();
    for tolerance in [0.8, 0.01, 0.8] {
        let text = export_svg_document_with_options(
            &source,
            SvgOptions {
                curve_tolerance: tolerance,
                ..SvgOptions::default()
            },
        )
        .unwrap();
        extensions.push(extension(&text).to_owned());
        let (prefix, path_and_tail) = text.split_once(" d=\"").unwrap();
        let (_, tail) = path_and_tail.split_once('"').unwrap();
        let altered = format!("{prefix} d=\"M100 100 L101 100 L101 101 Z\"{tail}");
        let display = altered.replacen("data-hypercurve-path=", "data-test-path=", 1);
        let display = import_svg_document(&display).unwrap();
        let triangle_interior = Point2::new(q(302, 3), q(301, 3)).into();
        assert_eq!(
            display.region().classify_point(&triangle_interior).unwrap(),
            RegionPointLocation::Inside
        );
        let restored = import_svg_document(&altered).unwrap();
        assert_eq!(
            restored
                .region()
                .classify_point(&triangle_interior)
                .unwrap(),
            RegionPointLocation::Outside
        );
        assert_eq!(
            restored
                .region()
                .classify_point(&boundary.clone().into())
                .unwrap(),
            RegionPointLocation::Boundary
        );
        assert_eq!(
            restored
                .region()
                .classify_point(&center.clone().into())
                .unwrap(),
            RegionPointLocation::Inside
        );
        assert_eq!(
            restored
                .region()
                .classify_point(&point(100, 100).into())
                .unwrap(),
            RegionPointLocation::Outside
        );
        assert_same_set(restored.region(), source.region());
    }
    assert!(extensions.windows(2).all(|pair| pair[0] == pair[1]));
}

/// Mutates the compound graph and requires the expected failure class under both policy requests.
#[test]
fn compound_region_replay_rejects_invalid_roots_counts_headers_and_open_paths() {
    let text = export_svg_document(&geometry(&[rectangle(0, 0, 2, 2)])).unwrap();
    let bytes = decoded(&text);
    let mut invalid = Vec::new();
    let mut changed = bytes.clone();
    let n = changed.len();
    changed[n - 4..].copy_from_slice(&u32::MAX.to_be_bytes());
    invalid.push(changed);
    let mut changed = bytes.clone();
    let n = changed.len();
    changed[n - 24..n - 20].copy_from_slice(&u32::MAX.to_be_bytes());
    invalid.push(changed);
    let mut changed = bytes.clone();
    let n = changed.len();
    changed[n - 20..n - 16].copy_from_slice(&u32::MAX.to_be_bytes());
    invalid.push(changed);
    let mut changed = bytes.clone();
    changed.push(0);
    invalid.push(changed);
    let mut changed = bytes.clone();
    changed[3] = b'4';
    invalid.push(changed);
    let mut changed = bytes.clone();
    let n = changed.len();
    changed[n - 20..n - 16].copy_from_slice(&3_u32.to_be_bytes());
    changed.truncate(n - 4);
    invalid.push(changed);
    // An unreferenced invalid definition must fail even with no path roots.
    let mut changed = b"HCP5".to_vec();
    changed.extend_from_slice(&1_u32.to_be_bytes());
    changed.push(255);
    changed.extend_from_slice(&0_u32.to_be_bytes());
    invalid.push(changed);
    for (index, bytes) in invalid.into_iter().enumerate() {
        let text = document(&bytes);
        for policy in [
            PredicatePolicy::STRICT,
            PredicatePolicy::APPROXIMATE_512,
            PredicatePolicy::STRICT,
        ] {
            let result = hypercurve::evaluate_under(policy, || import_svg_document(&text));
            let error = result.as_unverified().as_ref().unwrap_err();
            assert!(
                match index {
                    0 | 3 | 4 => matches!(error, SvgError::MalformedInput(_)),
                    1 | 2 => matches!(error, SvgError::SizeOverflow { .. }),
                    5 => matches!(
                        error,
                        SvgError::Exact(hypercurve::ExactCurveError::Invalid { .. })
                    ),
                    6 => matches!(error, SvgError::Unsupported(_)),
                    _ => unreachable!(),
                },
                "wrong typed failure for case {index}: {error:?}"
            );
        }
    }
}

/// Distinguishes a truncated compound path table or scalar from a declared size over budget.
#[test]
fn truncated_graph_lengths_report_the_limit_only_when_the_declared_bytes_exceed_it() {
    let options = |limit| SvgOptions {
        max_extension_bytes: limit,
        ..SvgOptions::default()
    };
    // Fourteen paths need at least 56 bytes of counts after the 12-byte header.
    // One scalar with 55 content bytes reaches the same byte position including its length and tag.
    let mut paths = b"HCP5".to_vec();
    paths.extend_from_slice(&0_u32.to_be_bytes());
    paths.extend_from_slice(&14_u32.to_be_bytes());
    let mut scalar = b"HCP5".to_vec();
    scalar.extend_from_slice(&1_u32.to_be_bytes());
    scalar.push(1);
    scalar.extend_from_slice(&55_u32.to_be_bytes());
    for bytes in [paths, scalar] {
        let svg = document(&bytes);
        for limit in [68, 67, 69, 68] {
            let result = import_svg_document_with_options(&svg, options(limit));
            if limit < 68 {
                assert!(matches!(
                    result,
                    Err(SvgError::SizeOverflow {
                        limit: "configured exact-extension byte count"
                    })
                ));
            } else {
                assert!(
                    matches!(result, Err(SvgError::MalformedInput(_))),
                    "{result:?}"
                );
            }
        }
    }
}

/// Loads a graph with zero definitions and roots and consumes the empty region in a union and offset.
#[test]
fn empty_compound_metadata_is_a_valid_further_operand() {
    let mut bytes = b"HCP5".to_vec();
    bytes.extend_from_slice(&0_u32.to_be_bytes());
    bytes.extend_from_slice(&0_u32.to_be_bytes());
    let empty = import_svg_document(&document(&bytes)).unwrap();
    assert!(empty.region().is_empty() && empty.paths().is_empty() && empty.wires().is_empty());
    let source = geometry(&[rectangle(0, 0, 2, 2)]);
    let union = empty
        .region()
        .boolean_region(source.region(), BooleanOp::Union)
        .unwrap();
    assert_same_set(&union, source.region());
    assert!(
        empty
            .region()
            .offset(Real::one(), &OffsetCornerStyle2::Round)
            .unwrap()
            .is_empty()
    );
    let exported = export_svg_document(&empty).unwrap();
    let replay = import_svg_document(&exported).unwrap();
    assert!(replay.is_empty());
    assert_eq!(export_svg_document(&replay).unwrap(), exported);
}

/// Checks the byte limit for a two-root document on both export and import at the exact threshold.
#[test]
fn compound_extension_byte_limits_cover_all_paths_and_allow_retry() {
    let source = geometry(&[rectangle(0, 0, 2, 2), rectangle(4, 0, 2, 2)]);
    let text = export_svg_document(&source).unwrap();
    let length = decoded(&text).len();
    assert!(length > 64);
    let small = SvgOptions {
        max_extension_bytes: length - 1,
        ..SvgOptions::default()
    };
    assert!(matches!(
        export_svg_document_with_options(&source, small),
        Err(SvgError::SizeOverflow { .. })
    ));
    assert!(matches!(
        import_svg_document_with_options(&text, small),
        Err(SvgError::SizeOverflow { .. })
    ));
    let exact = SvgOptions {
        max_extension_bytes: length,
        ..SvgOptions::default()
    };
    assert_eq!(
        export_svg_document_with_options(&source, exact).unwrap(),
        text
    );
    assert_same_set(
        import_svg_document_with_options(&text, exact)
            .unwrap()
            .region(),
        source.region(),
    );
}

/// Checks the reflected and scaled hole against independently transformed rectangle coordinates.
#[test]
fn compound_fill_replay_applies_svg_transforms_to_exact_boundaries() {
    let source = geometry(&[
        rectangle(0, 0, 4, 4),
        rectangle(1, 1, 2, 2).reversed().unwrap(),
    ]);
    let text = export_svg_document(&source).unwrap().replacen(
        "<path ",
        "<path transform=\"matrix(-2 0 0 2 10 5)\" ",
        1,
    );
    let replay = import_svg_document(&text).unwrap();
    assert_eq!(replay.region().loop_role_counts().unwrap(), (1, 1));
    for (p, location) in [
        (point(9, 6), RegionPointLocation::Inside),
        (point(6, 9), RegionPointLocation::Outside),
        (point(8, 9), RegionPointLocation::Boundary),
        (point(11, 6), RegionPointLocation::Outside),
    ] {
        assert_eq!(replay.region().classify_point(&p.into()).unwrap(), location);
    }
    let expected = geometry(&[
        rectangle(2, 5, 8, 8),
        rectangle(4, 7, 4, 4).reversed().unwrap(),
    ]);
    assert_same_set(replay.region(), expected.region());
}

/// Replay a version-five rectangular fill and version-three quadratic
/// stroke together. Check both carriers, certified results and stable
/// export bytes across strict, approximate and strict requests.
#[test]
fn compound_fill_and_quadratic_stroke_replay_without_consuming_approximation() {
    let filled = geometry(&[rectangle(0, 0, 2, 2)]);
    let path = CurvePath2::try_new(vec![
        QuadraticBezier2::new(point(3, 0), point(4, 2), point(5, 0))
            .try_into()
            .unwrap(),
    ])
    .unwrap();
    let source = SvgGeometry2::new(filled.region().clone(), vec![], vec![path.clone()]);
    let text = export_svg_document(&source).unwrap();
    assert!(
        text.contains("data-hypercurve-path=\"3:") && text.contains("data-hypercurve-path=\"5:")
    );
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let outcome = hypercurve::evaluate_under(policy, || {
            let replay = import_svg_document(&text).unwrap();
            assert_eq!(replay.paths(), std::slice::from_ref(&path));
            assert_same_set(replay.region(), source.region());
            assert_eq!(export_svg_document(&replay).unwrap(), text);
        });
        assert_eq!(outcome.certainty(), CurveCertainty::Certified);
    }
}

/// Checks symbolic join qualification during regularization and strict native export.
#[test]
fn filled_region_export_revalidates_qualified_connectivity() {
    // This pre-existing policy control is outside the algebraic envelope.
    // Its qualification must still survive any interchange boundary.
    let zero = (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin();
    let source = hypercurve::provisional(|| {
        let p = [
            point(0, 0),
            point(4, 0),
            Point2::new(Real::from(4) + zero.clone(), Real::zero()),
            Point2::new(Real::from(4) + zero, Real::from(2)),
            point(0, 2),
        ];
        let path = CurvePath2::try_new(vec![
            Curve2::try_line(p[0].clone().into(), p[1].clone().into()).unwrap(),
            Curve2::try_line(p[2].clone().into(), p[3].clone().into()).unwrap(),
            Curve2::try_line(p[3].clone().into(), p[4].clone().into()).unwrap(),
            Curve2::try_line(p[4].clone().into(), p[0].clone().into()).unwrap(),
        ])
        .unwrap();
        geometry(&[path])
    });
    assert_eq!(source.certainty(), CurveCertainty::Approximate512Consumed);
    let source = source.into_unverified();
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let normalized =
            hypercurve::evaluate_under(policy, || source.region().regularized_region());
        let paths = hypercurve::evaluate_under(policy, || source.region().boundary_paths());
        if policy == PredicatePolicy::STRICT {
            for blocked in [
                normalized.as_unverified().as_ref().unwrap_err(),
                paths.as_unverified().as_ref().unwrap_err(),
            ] {
                assert!(
                    matches!(blocked, hypercurve::ExactCurveError::Blocked(reason) if reason.reason() == hypercurve::UncertaintyReason::Predicate)
                );
            }
        } else {
            assert!(normalized.as_unverified().is_ok() && paths.as_unverified().is_ok());
            assert_eq!(
                normalized.certainty(),
                CurveCertainty::Approximate512Consumed
            );
            assert_eq!(paths.certainty(), CurveCertainty::Approximate512Consumed);
        }
    }

    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let exported = hypercurve::evaluate_under(policy, || export_svg_document(&source));
        assert!(
            exported.as_unverified().is_err(),
            "an unresolved retained join cannot become certified native region metadata"
        );
    }
}

/// Builds a symbolic closed-boundary fixture whose empty result depends on a consumed approximate predicate.
fn qualified_empty_region() -> CurveRegion2 {
    let zero = (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin();
    let qualified = hypercurve::provisional(|| {
        let start = Point2::new(Real::e().sin(), Real::zero());
        let end = Point2::new(Real::e().sin() + zero, Real::zero());
        let path = CurvePath2::try_new(vec![
            QuadraticBezier2::new(start, point(0, 1), end)
                .try_into()
                .unwrap(),
        ])
        .unwrap();
        CurveRegion2::try_from_boundary_paths(&[path], FillRule::EvenOdd).unwrap()
    });
    assert_eq!(
        qualified.certainty(),
        CurveCertainty::Approximate512Consumed
    );
    qualified.into_unverified()
}

/// Checks the transmitted native graph, display viewport, set identities and exact replay.
fn verify_received_empty_document(text: &str) {
    assert_eq!(
        text.matches("data-hypercurve-path=\"5:").count(),
        1,
        "expected one native empty graph"
    );
    let mut expected = b"HCP5".to_vec();
    expected.extend_from_slice(&0_u32.to_be_bytes());
    expected.extend_from_slice(&0_u32.to_be_bytes());
    assert_eq!(decoded(text), expected);
    assert!(text.contains("viewBox=\"0.00000000000000000 0.00000000000000000 1.00000000000000000 1.00000000000000000\""));
    let restored = import_svg_document(text).unwrap();
    assert!(restored.is_empty());
    assert_eq!(export_svg_document(&restored).unwrap(), text);
    let square = geometry(&[rectangle(-1, -1, 2, 2)]);
    for operation in [BooleanOp::Union, BooleanOp::Xor] {
        assert_same_set(
            &restored
                .region()
                .boolean_region(square.region(), operation)
                .unwrap(),
            square.region(),
        );
    }
    for operation in [BooleanOp::Intersection, BooleanOp::Difference] {
        assert!(
            restored
                .region()
                .boolean_region(square.region(), operation)
                .unwrap()
                .is_empty()
        );
    }
    assert!(
        restored
            .region()
            .offset(Real::one(), &OffsetCornerStyle2::Round)
            .unwrap()
            .is_empty()
    );
    let changed_display = text.replace("d=\"\"", "d=\"M0 0 L4 0 L4 4 Z\"");
    assert_ne!(changed_display, text);
    assert!(import_svg_document(&changed_display).unwrap().is_empty());
}

/// Consumes canonical empty native bytes in a fresh process before set and offset operations.
#[test]
fn canonical_empty_document_replays_before_further_operations() {
    replay::in_fresh_process(
        "canonical_empty_document_replays_before_further_operations",
        || {
            let text = export_svg_document(&SvgGeometry2::empty()).unwrap();
            verify_received_empty_document(&text);
            text
        },
        |text| {
            for policy in [
                PredicatePolicy::STRICT,
                PredicatePolicy::APPROXIMATE_512,
                PredicatePolicy::STRICT,
            ] {
                hypercurve::evaluate_under(policy, || verify_received_empty_document(text))
                    .certified()
                    .unwrap();
            }
        },
    );
}

/// An ordinary empty SVG cannot stand in for the emitted native zero-root graph.
#[test]
#[should_panic(expected = "expected one native empty graph")]
fn cold_empty_replay_requires_the_transmitted_native_graph() {
    verify_received_empty_document("<svg/>");
}

/// Reuses the native empty graph through signed offsets, shear, both finite projections and
/// all four Booleans under a zero refinement and promotion allowance in each policy.
#[test]
fn exact_empty_native_chain_with_zero_instrumented_work_budget() {
    let square = geometry(&[rectangle(0, 0, 2, 2)]);
    let erased = square
        .region()
        .boolean_region(square.region(), BooleanOp::Difference)
        .unwrap();
    for empty in [CurveRegion2::empty(), erased] {
        assert!(empty.is_empty());
        for policy in [
            PredicatePolicy::STRICT,
            PredicatePolicy::APPROXIMATE_512,
            PredicatePolicy::STRICT,
        ] {
            let attempt =
                hypercurve::evaluate_with_budget(policy, hypercurve::WorkBudget::ZERO, || {
                    let mut region = empty.clone();
                    for distance in [0, 1, -1] {
                        region = region
                            .offset(Real::from(distance), &OffsetCornerStyle2::Round)
                            .unwrap();
                    }
                    region = region
                        .transform_affine(
                            &Real::one(),
                            &Real::one(),
                            &Real::zero(),
                            &Real::one(),
                            &Real::from(3),
                            &Real::from(-2),
                        )
                        .unwrap();
                    let options = hypercurve::FiniteProjectionOptions::try_new(0.1).unwrap();
                    assert!(
                        region
                            .project_to_finite_profiles(&options)
                            .unwrap()
                            .is_empty()
                    );
                    assert!(
                        region
                            .project_to_finite_profiles_exact(&options)
                            .unwrap()
                            .is_empty()
                    );
                    let text =
                        export_svg_document(&SvgGeometry2::new(region.clone(), vec![], vec![]))
                            .unwrap();
                    let restored = import_svg_document(&text).unwrap();
                    assert!(restored.is_empty());
                    for operation in [
                        BooleanOp::Union,
                        BooleanOp::Intersection,
                        BooleanOp::Difference,
                        BooleanOp::Xor,
                    ] {
                        region = region.boolean_region(restored.region(), operation).unwrap();
                        assert!(region.is_empty());
                    }
                    assert_eq!(
                        export_svg_document(&SvgGeometry2::new(region, vec![], vec![])).unwrap(),
                        text
                    );
                });
            assert_eq!(attempt.usage.refinements, 0);
            assert_eq!(attempt.usage.promotions, 0);
            assert_eq!(
                attempt.result.unwrap().certainty(),
                CurveCertainty::Certified
            );
        }
    }
}

/// Checks exact replay of self-difference and validates export options even on the empty result.
#[test]
fn generated_empty_document_replays_with_valid_options_and_policy() {
    let square = geometry(&[rectangle(0, 0, 2, 2)]);
    let empty = square
        .region()
        .boolean_region(square.region(), BooleanOp::Difference)
        .unwrap();
    assert!(empty.is_empty());
    let source = SvgGeometry2::new(empty, vec![], vec![]);
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let outcome = hypercurve::evaluate_under(policy, || {
            let options = SvgOptions {
                max_extension_bytes: 64,
                max_point_definition_depth: 0,
                ..SvgOptions::default()
            };
            let text = export_svg_document_with_options(&source, options).unwrap();
            let restored = import_svg_document_with_options(&text, options).unwrap();
            assert!(restored.is_empty());
            assert_eq!(
                export_svg_document_with_options(&restored, options).unwrap(),
                text
            );
        });
        assert_eq!(outcome.certainty(), CurveCertainty::Certified);
    }
    for options in [
        SvgOptions {
            curve_tolerance: f64::NAN,
            ..SvgOptions::default()
        },
        SvgOptions {
            max_extension_bytes: 63,
            ..SvgOptions::default()
        },
        SvgOptions {
            max_curve_segments: 7,
            ..SvgOptions::default()
        },
    ] {
        assert!(matches!(
            export_svg_document_with_options(&source, options),
            Err(SvgError::MalformedInput(_))
        ));
    }
}

/// Requires strict native export to reject qualified emptiness with or without an additional stroke.
#[test]
fn empty_region_export_keeps_inherited_topology_qualification_with_a_stroke() {
    // This symbolic control preserves behavior outside the algebraic envelope.
    let region = qualified_empty_region();
    assert!(region.is_empty());
    let stroke = CurvePath2::try_new(vec![
        QuadraticBezier2::new(point(0, 0), point(1, 1), point(2, 0))
            .try_into()
            .unwrap(),
    ])
    .unwrap();
    for paths in [vec![stroke], vec![]] {
        let source = SvgGeometry2::new(region.clone(), vec![], paths);
        for policy in [
            PredicatePolicy::STRICT,
            PredicatePolicy::APPROXIMATE_512,
            PredicatePolicy::STRICT,
        ] {
            let result = hypercurve::evaluate_under(policy, || export_svg_document(&source));
            assert!(
                matches!(result.as_unverified(), Err(SvgError::Exact(hypercurve::ExactCurveError::Blocked(reason))) if reason.reason() == hypercurve::UncertaintyReason::Predicate),
                "strict native export must preserve an inherited empty-set qualification: {:?}",
                result.as_unverified()
            );
        }
    }
}

/// Checks finite-profile projection of a qualified empty region under strict and provisional requests.
#[test]
fn empty_region_projection_keeps_inherited_topology_qualification() {
    let region = qualified_empty_region();
    let options = hypercurve::FiniteProjectionOptions::try_new(0.1).unwrap();
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let result =
            hypercurve::evaluate_under(policy, || region.project_to_finite_profiles(&options));
        if policy == PredicatePolicy::STRICT {
            assert!(
                matches!(result.as_unverified(), Err(hypercurve::ExactCurveError::Blocked(reason)) if reason.reason() == hypercurve::UncertaintyReason::Predicate),
                "strict projection must keep the inherited empty-set qualification: {:?}",
                result.as_unverified()
            );
        } else {
            assert!(result.as_unverified().as_ref().unwrap().is_empty());
            assert_eq!(result.certainty(), CurveCertainty::Approximate512Consumed);
        }
    }
}

/// Checks region normalization and boundary reconstruction retain the original empty-set qualification.
#[test]
fn empty_region_topology_replay_observes_inherited_approximation() {
    let region = qualified_empty_region();
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let normalized = hypercurve::evaluate_under(policy, || region.regularized_region());
        let paths = hypercurve::evaluate_under(policy, || region.boundary_paths());
        if policy == PredicatePolicy::STRICT {
            assert!(
                matches!(normalized.as_unverified(), Err(hypercurve::ExactCurveError::Blocked(reason)) if reason.reason() == hypercurve::UncertaintyReason::Predicate)
            );
            assert!(
                matches!(paths.as_unverified(), Err(hypercurve::ExactCurveError::Blocked(reason)) if reason.reason() == hypercurve::UncertaintyReason::Predicate)
            );
        } else {
            assert!(normalized.as_unverified().as_ref().unwrap().is_empty());
            assert!(paths.as_unverified().as_ref().unwrap().is_empty());
            assert_eq!(
                normalized.certainty(),
                CurveCertainty::Approximate512Consumed
            );
            assert_eq!(paths.certainty(), CurveCertainty::Approximate512Consumed);
        }
    }
}

/// Checks the exact-profile projection entry point retains the qualification of an empty boundary.
#[test]
fn empty_region_exact_projection_keeps_inherited_topology_qualification() {
    let region = qualified_empty_region();
    let options = hypercurve::FiniteProjectionOptions::try_new(0.1).unwrap();
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let result = hypercurve::evaluate_under(policy, || {
            region.project_to_finite_profiles_exact(&options)
        });
        if policy == PredicatePolicy::STRICT {
            assert!(
                matches!(result.as_unverified(), Err(hypercurve::ExactCurveError::Blocked(reason)) if reason.reason() == hypercurve::UncertaintyReason::Predicate),
                "strict projection must keep the inherited empty-set qualification: {:?}",
                result.as_unverified()
            );
        } else {
            assert!(result.as_unverified().as_ref().unwrap().is_empty());
            assert_eq!(result.certainty(), CurveCertainty::Approximate512Consumed);
        }
    }
}

/// Checks strict refusal or the inherited qualification and expected emptiness of a provisional successor.
fn assert_qualified_empty_successor(
    outcome: hypercurve::Provisional<hypercurve::ExactCurveResult<CurveRegion2>>,
    policy: PredicatePolicy,
    expected_empty: bool,
    context: &str,
) {
    if policy == PredicatePolicy::STRICT {
        assert!(
            matches!(outcome.as_unverified(), Err(hypercurve::ExactCurveError::Blocked(reason)) if reason.reason() == hypercurve::UncertaintyReason::Predicate),
            "{context}: strict consumption lost inherited topology: {:?}",
            outcome.as_unverified()
        );
    } else {
        assert_eq!(
            outcome.certainty(),
            CurveCertainty::Approximate512Consumed,
            "{context}"
        );
        let result = outcome.into_unverified().unwrap();
        assert_eq!(result.is_empty(), expected_empty, "{context}");
        assert!(
            matches!(result.regularized_region(), Err(hypercurve::ExactCurveError::Blocked(reason)) if reason.reason() == hypercurve::UncertaintyReason::Predicate),
            "{context}: returned region lost its dependency"
        );
        let replay = hypercurve::evaluate_under(policy, || result.regularized_region());
        assert_eq!(
            replay.certainty(),
            CurveCertainty::Approximate512Consumed,
            "{context}"
        );
        assert_eq!(
            replay.into_unverified().unwrap().is_empty(),
            expected_empty,
            "{context}"
        );
    }
}

/// Checks emptiness and inherited qualification for individual Boolean operations in both operand orders.
#[test]
fn qualified_empty_boolean_inputs_and_results_keep_topology_receipt() {
    let qualified = qualified_empty_region();
    let empty = CurveRegion2::empty();
    let square = geometry(&[rectangle(-1, -1, 2, 2)]);
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        for (first, second) in [
            (&qualified, &empty),
            (&empty, &qualified),
            (&qualified, square.region()),
            (square.region(), &qualified),
            (&qualified, &qualified),
        ] {
            for operation in [
                BooleanOp::Union,
                BooleanOp::Intersection,
                BooleanOp::Difference,
                BooleanOp::Xor,
            ] {
                let result =
                    hypercurve::evaluate_under(policy, || first.boolean_region(second, operation));
                let expected_empty = match operation {
                    BooleanOp::Union | BooleanOp::Xor => first.is_empty() && second.is_empty(),
                    BooleanOp::Intersection => true,
                    BooleanOp::Difference => first.is_empty(),
                };
                assert_qualified_empty_successor(
                    result,
                    policy,
                    expected_empty,
                    &format!("Boolean {operation:?}"),
                );
            }
        }
        // Sharing the unchanged boundary must not mutate the exact operand's receipt.
        assert_eq!(
            hypercurve::evaluate_under(PredicatePolicy::STRICT, || square
                .region()
                .regularized_region())
            .certified()
            .unwrap()
            .unwrap(),
            *square.region()
        );
    }
}

/// Consumes the qualified empty region under identity, translation, reflection and shear.
#[test]
fn qualified_empty_affine_images_keep_topology_receipt() {
    let qualified = qualified_empty_region();
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        for matrix in [
            [1, 0, 0, 1, 0, 0],
            [1, 0, 0, 1, 3, -2],
            [-1, 0, 0, 1, 0, 0],
            [1, 2, 0, 1, 0, 0],
        ] {
            let [m00, m01, m10, m11, tx, ty] = matrix.map(Real::from);
            let result = hypercurve::evaluate_under(policy, || {
                qualified.transform_affine(&m00, &m01, &m10, &m11, &tx, &ty)
            });
            assert_qualified_empty_successor(result, policy, true, &format!("Affine {matrix:?}"));
        }
    }
}

/// Checks zero and signed round offsets preserve the empty set and its qualification.
#[test]
fn qualified_empty_offsets_keep_topology_receipt() {
    let qualified = qualified_empty_region();
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        for distance in [0, 1, -1] {
            let result = hypercurve::evaluate_under(policy, || {
                qualified.offset(Real::from(distance), &OffsetCornerStyle2::Round)
            });
            if let Ok(first) = result.as_unverified() {
                let second = hypercurve::evaluate_under(policy, || {
                    first.offset(Real::from(-distance), &OffsetCornerStyle2::Round)
                });
                assert_qualified_empty_successor(second, policy, true, "opposite second offset");
            }
            assert_qualified_empty_successor(result, policy, true, &format!("Offset {distance}"));
        }
    }
}

/// Checks emptiness and qualification on all four batched results, including a second regularization.
#[test]
fn qualified_empty_boolean_batches_keep_each_result_receipt() {
    let qualified = qualified_empty_region();
    let square = geometry(&[rectangle(-1, -1, 2, 2)]);
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        for (first, second) in [
            (&qualified, square.region()),
            (square.region(), &qualified),
            (&qualified, &qualified),
        ] {
            let outcome = hypercurve::evaluate_under(policy, || first.boolean_regions(second));
            if policy == PredicatePolicy::STRICT {
                assert!(
                    matches!(outcome.as_unverified(), Err(hypercurve::ExactCurveError::Blocked(reason)) if reason.reason() == hypercurve::UncertaintyReason::Predicate)
                );
                continue;
            }
            assert_eq!(outcome.certainty(), CurveCertainty::Approximate512Consumed);
            let batch = outcome.into_unverified().unwrap();
            let outputs = [
                batch.union(),
                batch.intersection(),
                batch.difference(),
                batch.xor(),
            ];
            let expected = [
                first.is_empty() && second.is_empty(),
                true,
                first.is_empty(),
                first.is_empty() && second.is_empty(),
            ];
            for (region, empty) in outputs.into_iter().zip(expected) {
                assert_eq!(region.is_empty(), empty);
                assert!(
                    matches!(region.regularized_region(), Err(hypercurve::ExactCurveError::Blocked(reason)) if reason.reason() == hypercurve::UncertaintyReason::Predicate)
                );
                let replay = hypercurve::evaluate_under(policy, || region.regularized_region());
                assert_eq!(replay.certainty(), CurveCertainty::Approximate512Consumed);
                assert!(replay.into_unverified().is_ok());
            }
        }
    }
}

/// Dilating a frame around a dumbbell hole by 3/2 closes the channel and
/// leaves two lobe holes bounded by lines and circular joins about the
/// channel corners. Replay keeps each join's circle (center and radius),
/// rechecked against its native rational quadratic. A further dilation by
/// 1/2 then decides the exact collapse of both lobes, as one dilation by 2
/// does. Without the circle the replayed joins fell back to general conic
/// offsets whose coincident contacts were undecided.
#[test]
fn replayed_circular_joins_support_further_offsets_through_collapse() {
    let corners = [
        (-6, 2),
        (-2, 2),
        (-2, 1),
        (2, 1),
        (2, 2),
        (6, 2),
        (6, -2),
        (2, -2),
        (2, -1),
        (-2, -1),
        (-2, -2),
        (-6, -2),
    ];
    let dumbbell = CurvePath2::try_new(
        (0..corners.len())
            .map(|i| {
                let ((x0, y0), (x1, y1)) = (corners[i], corners[(i + 1) % corners.len()]);
                Curve2::try_line(point(x0, y0).into(), point(x1, y1).into()).unwrap()
            })
            .collect(),
    )
    .unwrap();
    let framed = geometry(&[rectangle(-10, -10, 20, 20), dumbbell])
        .region()
        .clone();
    let dilated = framed.offset(q(3, 2), &OffsetCornerStyle2::Round).unwrap();
    assert_eq!(dilated.boundary_loops().len(), 3);
    let text = export_svg_document(&SvgGeometry2::new(dilated.clone(), vec![], vec![])).unwrap();
    let restored = import_svg_document(&text).unwrap().region().clone();
    assert_same_set(&restored, &dilated);
    let further = restored
        .offset(q(1, 2), &OffsetCornerStyle2::Round)
        .unwrap();
    assert_eq!(further.boundary_loops().len(), 1);
    assert_same_set(
        &further,
        &framed
            .offset(Real::from(2), &OffsetCornerStyle2::Round)
            .unwrap(),
    );
}

/// The ellipse x^2/4 + y^2 <= 1 cut by x <= 1 and chamfered at one cut corner
/// with chord setbacks 1/8. The chamfer meets the ellipse at an algebraic
/// parameter, so the remaining ellipse arc is a retained range of its source
/// conic rather than a native subcurve. Replay keeps that range in the source
/// chart. The replayed region equals the original, a further difference agrees
/// with the same difference of the original, and a further dilation contains
/// the replayed region.
#[test]
fn replayed_chamfered_ellipse_keeps_its_retained_arc_range() {
    let circle = CurvePath2::try_new(vec![
        Curve2::try_from(
            CircularArc2::try_from_center(point(1, 0), point(-1, 0), point(0, 0), false).unwrap(),
        )
        .unwrap(),
        Curve2::try_from(
            CircularArc2::try_from_center(point(-1, 0), point(1, 0), point(0, 0), false).unwrap(),
        )
        .unwrap(),
    ])
    .unwrap();
    let ellipse = geometry(&[circle])
        .region()
        .transform_affine(
            &Real::from(2),
            &Real::zero(),
            &Real::zero(),
            &Real::one(),
            &Real::zero(),
            &Real::zero(),
        )
        .unwrap();
    let cut = ellipse
        .boolean_region(
            geometry(&[rectangle(-10, -10, 11, 20)]).region(),
            BooleanOp::Intersection,
        )
        .unwrap();
    let on_cut = |curve: &Curve2| {
        let one = hypercurve::CurvePoint2::from(point(1, 0));
        [curve.start(), curve.end()].iter().all(|end| {
            end.compare_coordinate(&one, hypercurve::Axis2::X).unwrap() == std::cmp::Ordering::Equal
        })
    };
    let vertex = cut.boundary_loops()[0]
        .curves()
        .unwrap()
        .iter()
        .position(on_cut)
        .unwrap();
    let hypercurve::CurveCornerSolutions2::Unique(chamfered) = cut
        .chamfer_loop_vertex_by_setbacks(
            0,
            vertex,
            q(1, 8),
            q(1, 8),
            hypercurve::CurveCornerMode2::TrimOnly,
        )
        .unwrap()
    else {
        panic!("one chamfer");
    };
    let text = export_svg_document(&SvgGeometry2::new(chamfered.clone(), vec![], vec![])).unwrap();
    let restored = import_svg_document(&text).unwrap().region().clone();
    assert_same_set(&restored, &chamfered);
    let half = geometry(&[rectangle(-10, -10, 10, 20)]).region().clone();
    assert_same_set(
        &restored
            .boolean_region(&half, BooleanOp::Difference)
            .unwrap(),
        &chamfered
            .boolean_region(&half, BooleanOp::Difference)
            .unwrap(),
    );
    let further = restored
        .offset(q(1, 16), &OffsetCornerStyle2::Round)
        .unwrap();
    assert_same_set(
        &further.boolean_region(&restored, BooleanOp::Union).unwrap(),
        &further,
    );
}
