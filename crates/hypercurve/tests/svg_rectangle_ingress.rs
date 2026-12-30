//! Exact dimensions, paint selection, replay and finite sampler limits of SVG rectangles.
#![cfg(feature = "svg")]

#[macro_use]
mod support;

#[path = "support/svg_ingress.rs"]
mod svg_ingress;
use svg_ingress::expected_rectangle;

use hypercurve::{
    BooleanOp, CurveCertainty, PredicatePolicy, Real, Similarity2, SvgError, export_svg_document,
    import_svg_document,
};

/// Check four straight edges and exact fill through replay. Retain decimals
/// that binary64 rounds to its smallest positive subnormal or to zero,
/// as well as adjacent integers above the exact consecutive range.
#[test]
fn svg_unrounded_rectangles_retain_exact_values_and_distinct_extents() {
    let small = (Real::one() / (Real::from(2) * Real::from(10).powi(323.into()).unwrap())).unwrap();
    let tiny = (Real::one() / Real::from(10).powi(400.into()).unwrap()).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for (attributes, [x0, y0, x1, y1]) in [
            (
                r#"x=".1" y=".2" width=".3" height=".4""#,
                [r!(1 / 10), r!(1 / 5), r!(2 / 5), r!(3 / 5)],
            ),
            (
                r#"x="+1.e-1" y="-.2e0" width="3e-1" height="4e-1""#,
                [r!(1 / 10), r!(-1 / 5), r!(2 / 5), r!(1 / 5)],
            ),
            (
                r#"x="9007199254740992" y="9007199254740992" width="1" height="1""#,
                [
                    r!(9_007_199_254_740_992_i64),
                    r!(9_007_199_254_740_992_i64),
                    r!(9_007_199_254_740_993_i64),
                    r!(9_007_199_254_740_993_i64),
                ],
            ),
            (
                r#"width="5e-324" height="5e-324""#,
                [r!(0), r!(0), small.clone(), small.clone()],
            ),
            (
                r#"width="1e-400" height="1e-400""#,
                [r!(0), r!(0), tiny.clone(), tiny.clone()],
            ),
        ] {
            let outcome = support::under(&policy, || {
                let expected = expected_rectangle([x0, y0, x1, y1]);
                let imported = import_svg_document(&format!("<svg><rect {attributes}/></svg>"))?;
                assert!(!imported.region().is_empty(), "{attributes}");
                assert!(imported.wires().is_empty() && imported.paths().is_empty());
                assert_eq!(imported.region().loop_role_counts().unwrap(), (1, 0));
                let boundaries = imported.region().boundary_paths().unwrap();
                assert_eq!(boundaries.len(), 1);
                assert_eq!(boundaries[0].curves().len(), 4);
                assert!(
                    boundaries[0]
                        .curves()
                        .iter()
                        .all(|curve| curve.family() == hypercurve::CurveFamily2::Line)
                );
                assert!(
                    imported
                        .region()
                        .boolean_region(&expected, BooleanOp::Xor)
                        .unwrap()
                        .is_empty(),
                    "{attributes}"
                );
                let text = export_svg_document(&imported)?;
                let replayed = import_svg_document(&text)?;
                assert!(replayed.wires().is_empty() && replayed.paths().is_empty());
                assert_eq!(export_svg_document(&replayed)?, text);
                assert!(
                    replayed
                        .region()
                        .boolean_region(&expected, BooleanOp::Xor)
                        .unwrap()
                        .is_empty(),
                    "native replay: {attributes}"
                );
                Ok::<_, SvgError>(())
            })
            .unwrap();
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
        }
    }
}

/// Verify square corners when either radius is zero, including inherited tiny opacity and nested affine maps.
#[test]
fn svg_zero_corner_rectangles_combine_exact_paint_and_transform() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for corners in [
            "",
            r#"rx="0""#,
            r#"ry="-0""#,
            r#"rx="0" ry=".1""#,
            r#"rx=".1" ry="0""#,
            r#"rx="1e-400" ry="0""#,
        ] {
            let outcome = support::under(&policy, || {
                let expected = expected_rectangle([
                    r!(3 / 10), r!(4 / 5), r!(9 / 10), r!(2),
                ]);
                let document = format!(
                    r#"<svg opacity="1e-200"><g opacity="1e-200" transform="translate(.1 .2)"><rect {corners} x=".1" y=".2" width=".3" height=".4" transform="scale(2 3)" fill-opacity="1e-400%"/></g></svg>"#
                );
                let imported = import_svg_document(&document)?;
                assert!(!imported.is_empty(), "{corners}");
                assert!(
                    imported
                        .region()
                        .boolean_region(&expected, BooleanOp::Xor)
                        .unwrap()
                        .is_empty(),
                    "{corners}"
                );
                Ok::<_, SvgError>(())
            })
            .unwrap();
            assert_eq!(outcome.certainty, CurveCertainty::Certified);
        }
    }
}

/// Require invalid dimensions, corner radii and numeric tokens to fail even under hidden paint.
#[test]
fn svg_rectangle_dimensions_and_corner_guards_remain_typed() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for selection in [
            "",
            r#"fill="none" stroke="none""#,
            r#"opacity="0""#,
            r#"display="none""#,
            r#"visibility="hidden""#,
        ] {
            for attributes in [
                r#"width="0" height="1""#,
                r#"width="-0" height="1""#,
                r#"width="-1e-400" height="1""#,
                r#"width="1" height="-1e-400""#,
                r#"x="NaN" width="1" height="1""#,
                r#"y="inf" width="1" height="1""#,
                r#"width="1e400" height="1""#,
                r#"width="1em" height="1""#,
                r#"width="1/2" height="1""#,
                r#"width="1""#,
                r#"width="1" height="1" rx="-1e-400""#,
                r#"width="1" height="1" ry="-1e-400""#,
                r#"width="1" height="1" rx="NaN""#,
                r#"width="1" height="1" ry="1e400""#,
            ] {
                let document = format!("<svg><rect {selection} {attributes}/></svg>");
                assert!(
                    matches!(
                        support::under(&policy, || import_svg_document(&document)),
                        Err(SvgError::MalformedInput(detail)) if !detail.is_empty()
                    ),
                    "{document}"
                );
            }
        }
    }
}

/// Recover the filled rectangle from native SVG, reflect it and compose its empty difference under both policies.
#[test]
fn svg_rectangle_native_replay_continues_through_transform_and_boolean() {
    /// Input document passed to the named fresh receiver.
    const REPLAY: &str = "HYPERCURVE_RECTANGLE_SVG_REPLAY";
    let replay_input = std::env::var(REPLAY).ok();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let outcome = support::under(&policy, || {
            let expected = expected_rectangle([r!(1 / 10), r!(1 / 5), r!(2 / 5), r!(3 / 5)]);
            let authored = r#"<svg><rect x=".1" y=".2" width=".3" height=".4"/></svg>"#;
            let imported = import_svg_document(replay_input.as_deref().unwrap_or(authored))?;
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
                    "svg_rectangle_native_replay_continues_through_transform_and_boolean",
                    REPLAY,
                    &text,
                    None,
                );
            }
            let replayed = import_svg_document(&text)?;
            assert!(replayed.wires().is_empty() && replayed.paths().is_empty());
            assert_eq!(export_svg_document(&replayed)?, text);
            let reflection = Similarity2::try_from_real_affine(
                r!(2),
                r!(0),
                r!(0),
                r!(-2),
                r!(1 / 7),
                r!(-2 / 7),
            )
            .unwrap();
            assert!(
                replayed
                    .region()
                    .transform_similarity(&reflection)
                    .unwrap()
                    .boolean_region(
                        &expected_rectangle([r!(12 / 35), r!(-52 / 35), r!(33 / 35), r!(-24 / 35)]),
                        BooleanOp::Xor,
                    )
                    .unwrap()
                    .is_empty()
            );
            let empty = replayed
                .region()
                .boolean_region(&expected, BooleanOp::Difference)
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
    if replay_input.is_some() {
        println!("\n{}", svg_ingress::receipt(REPLAY, None));
    }
}

/// Replay hidden valid rectangles as empty geometry and use each as a union operand.
#[test]
fn svg_valid_hidden_rectangles_remain_empty_and_composable() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for selection in [
            r#"fill="none" stroke="none""#,
            r#"opacity="0""#,
            r#"display="none""#,
            r#"visibility="hidden""#,
        ] {
            let outcome = support::under(&policy, || {
                let document = format!(
                    r#"<svg><rect {selection} x=".1" y=".2" width=".3" height=".4"/></svg>"#
                );
                let imported = import_svg_document(&document)?;
                assert!(imported.is_empty());
                let text = export_svg_document(&imported)?;
                let replayed = import_svg_document(&text)?;
                assert!(replayed.is_empty());
                assert_eq!(export_svg_document(&replayed)?, text);
                let expected = expected_rectangle([r!(0), r!(0), r!(1), r!(1)]);
                assert!(
                    replayed
                        .region()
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
}

/// Construct and consume a rectangle whose exact far edge exceeds the binary64 range.
#[test]
fn svg_rectangle_construction_does_not_require_finite_float_sums() {
    // Both decimal attributes round to finite binary64 values. Their exact
    // sum exceeds that range. Check native construction and Booleans independently
    // of SVG export's separately declared finite-display projection contract.
    let huge = Real::from(10).powi(308.into()).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let outcome = support::under(&policy, || {
            let expected = expected_rectangle([huge.clone(), r!(0), r!(2) * &huge, r!(1)]);
            let imported =
                import_svg_document(r#"<svg><rect x="1e308" width="1e308" height="1"/></svg>"#)?;
            assert!(!imported.is_empty());
            assert!(
                imported
                    .region()
                    .boolean_region(&expected, BooleanOp::Xor)
                    .unwrap()
                    .is_empty()
            );
            let erased = imported
                .region()
                .boolean_region(&expected, BooleanOp::Difference)
                .unwrap();
            assert!(erased.is_empty());
            assert!(
                erased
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

/// Suppress valid rounded shapes at extreme scales and preserve their empty set through replay and union.
#[test]
fn svg_hidden_rounded_rectangles_do_not_require_sampled_materialization() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for selection in [
            r#"opacity="0""#,
            r#"display="none""#,
            r#"visibility="hidden""#,
            r#"fill="none" stroke="none""#,
        ] {
            for attributes in [
                r#"width="1e-400" height="1e-400" rx="1e-400" ry="1e-400""#,
                r#"x="1e308" width="1e308" height="1" rx="1" ry="1""#,
                r#"width="1" height="1" rx=".25" ry="1e-400""#,
            ] {
                let outcome = support::under(&policy, || {
                    let imported = import_svg_document(&format!(
                        "<svg><rect {selection} {attributes}/></svg>"
                    ))?;
                    assert!(imported.is_empty(), "{selection} {attributes}");
                    let text = export_svg_document(&imported)?;
                    let replayed = import_svg_document(&text)?;
                    assert!(replayed.is_empty());
                    assert_eq!(export_svg_document(&replayed)?, text);
                    let unit = expected_rectangle([r!(0), r!(0), r!(1), r!(1)]);
                    let recovered = replayed
                        .region()
                        .boolean_region(&unit, BooleanOp::Union)
                        .unwrap();
                    assert!(
                        recovered
                            .boolean_region(&unit, BooleanOp::Xor)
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

/// The positive dimensions and radii round to zero in binary64. A visible
/// rounded rectangle requires sampling, so import must report Unsupported.
#[test]
fn svg_visible_rounded_sampling_limits_remain_unsupported() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let document =
            r#"<svg><rect width="1e-400" height="1e-400" rx="1e-400" ry="1e-400"/></svg>"#;
        let error = match support::under(&policy, || import_svg_document(document)) {
            Err(error) => error,
            Ok(_) => panic!("sampler limit must be explicit for {document}"),
        };
        assert!(
            matches!(&error, SvgError::Unsupported(detail) if !detail.is_empty()),
            "valid source must retain an unsupported-representation outcome: {error:?}"
        );
    }
}

/// A positive corner radius lost by the binary64 sampler must not turn into a sharp rectangle.
#[test]
fn svg_positive_rounded_corner_underflow_preserves_the_representation_failure() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        for corners in [r#"rx="1e-400""#, r#"rx=".25" ry="1e-400""#] {
            let document = format!(r#"<svg><rect width="1" height="1" {corners}/></svg>"#);
            assert!(
                matches!(
                    support::under(&policy, || import_svg_document(&document)),
                    Err(SvgError::Unsupported(_))
                ),
                "{document}"
            );
        }
    }
}

/// Require typed refusal when a visible rounded rectangle exceeds the finite sampler’s coordinate range.
#[test]
fn svg_visible_rounded_coordinate_overflow_is_unsupported() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let document = r#"<svg><rect x="1e308" width="1e308" height="1" rx="1" ry="1"/></svg>"#;
        let error = match support::under(&policy, || import_svg_document(document)) {
            Err(error) => error,
            Ok(_) => panic!("sampler limit must be explicit for {document}"),
        };
        assert!(
            matches!(&error, SvgError::Unsupported(detail) if !detail.is_empty()),
            "valid source must retain an unsupported-representation outcome: {error:?}"
        );
    }
}
