//! Filled SVG replay with independent exact expectations and subsequent modeling operations.
#![cfg(feature = "svg-io")]

#[macro_use]
#[path = "../crates/hypercurve/src/test_macros.rs"]
/// Shared exact-literal test macros from the owning curve layer.
mod test_macros;

use csgrs::io::svg::{export_svg, import_svg};
use hypercurve::{
    BooleanOp, CircularArc2, CurvePath2, CurveRegion2, FillRule, OffsetCornerStyle2, Point2,
    Real, RegionPointLocation,
};

#[test]
/// Replays an annulus centered at `(sqrt(2), 3)` with its hole and exact membership.
/// Separately checks XOR equality, deterministic bytes and reversible offsets for
/// this fixture; the offset identity is not claimed for arbitrary regularized regions.
fn svg_adapter_retains_exact_filled_annulus_before_further_offsets() {
    let q = |n, d| (Real::from(n) / Real::from(d)).unwrap();
    let x = Real::from(2).sqrt().unwrap();
    let center = Point2::new(x.clone(), Real::from(3));
    let circle = |radius, clockwise| {
        let p = Point2::new(&x + Real::from(radius), Real::from(3));
        CurvePath2::try_new(vec![
            CircularArc2::try_from_center(p.clone(), p, center.clone(), clockwise)
                .unwrap()
                .try_into()
                .unwrap(),
        ])
        .unwrap()
    };
    let source = CurveRegion2::try_from_boundary_paths(
        &[circle(2, false), circle(1, true)],
        FillRule::NonZero,
    )
    .unwrap();
    let text = export_svg(&source, &[], &[]).unwrap();
    assert!(text.contains("data-hypercurve-path=\"5:"));
    let (region, wires, paths) = import_svg(&text).unwrap();
    assert!(wires.is_empty() && paths.is_empty());
    assert_eq!(region.loop_role_counts().unwrap(), (1, 1));
    for (p, expected) in [
        (center, RegionPointLocation::Outside),
        (
            Point2::new(&x + q(3, 2), Real::from(3)),
            RegionPointLocation::Inside,
        ),
        (
            Point2::new(&x + q(3, 5), Real::from(3) + q(4, 5)),
            RegionPointLocation::Boundary,
        ),
    ] {
        assert_eq!(region.classify_point(&p.into()).unwrap(), expected);
    }
    assert!(
        region
            .boolean_region(&source, BooleanOp::Xor)
            .unwrap()
            .is_empty()
    );
    assert_eq!(export_svg(&region, &wires, &paths).unwrap(), text);
    let grown = region.offset(q(1, 4), &OffsetCornerStyle2::Round).unwrap();
    let restored = grown.offset(q(-1, 4), &OffsetCornerStyle2::Round).unwrap();
    assert!(
        restored
            .boolean_region(&source, BooleanOp::Xor)
            .unwrap()
            .is_empty()
    );
    let invalid = "<svg xmlns=\"http://www.w3.org/2000/svg\"><path data-hypercurve-path=\"5:4843503500000001ff00000000\" d=\"M0 0 L1 0 L1 1 Z\"/></svg>";
    assert!(matches!(
        import_svg(invalid),
        Err(csgrs::io::IoError::Unsupported { format: "SVG", .. })
    ));
}

#[test]
/// Consumes the archived selected-center half-circle in a constrained radius-1/4 fillet.
/// Checks independent contacts/material probes, loop structure, XOR replay and
/// fixture-specific growth/shrink recovery without materializing the center coordinates.
fn svg_adapter_consumes_generated_selected_circle_fillet_and_offsets() {
    use hypercurve::{
        BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
        BezierParameterPolynomial, Curve2, CurveCornerMode2, CurveFillet2,
        CurveFilletContact2, CurvePointDefinition2, RationalMap2,
    };
    use hypersolve::{BivariatePolynomial, IsolatedRootInterval};
    let q = |n: i32, d: i32| (Real::from(n) / Real::from(d)).unwrap();
    let center = CurvePointDefinition2::PolynomialFiber {
        equation: BivariatePolynomial::new(vec![
            vec![
                Real::from(-2),
                Real::zero(),
                Real::zero(),
                Real::zero(),
                Real::zero(),
                Real::one(),
            ],
            vec![Real::one()],
        ]),
        parameter: BezierParameter2::Algebraic(
            BezierAlgebraicParameter2::try_isolate(
                BezierParameterPolynomial::try_new_power_basis(vec![
                    Real::from(-1),
                    Real::zero(),
                    Real::zero(),
                    Real::zero(),
                    Real::zero(),
                    Real::zero(),
                    Real::zero(),
                    Real::from(2),
                ])
                .unwrap(),
                BezierParameterInterval::try_new(q(3, 4), Real::one()).unwrap(),
            )
            .unwrap(),
        )
        .into(),
        root: IsolatedRootInterval {
            lower: Real::one(),
            upper: Real::from(2),
            exact_root: None,
            distinct_root_count: 1,
        },
    }
    .into_point()
    .unwrap();
    let at = |x: Real, y: Real| {
        center
            .rational_image(&RationalMap2::new(
                [
                    BivariatePolynomial::new(vec![vec![x], vec![Real::one()]]),
                    BivariatePolynomial::new(vec![vec![y, Real::one()]]),
                ],
                BivariatePolynomial::new(vec![vec![Real::one()]]),
            ))
            .unwrap()
    };
    // Original half disk: N=(-4/5,3/5), T=(3/5,4/5). Radius 1/4
    // fillet at C-N has M=C-sN+T/4, s=sqrt(1/2), and these contacts.
    let s = q(1, 2).sqrt().unwrap();
    let previous = at(&s * q(16, 15) + q(1, 5), &s * q(-4, 5) + q(4, 15));
    let next = at(&s * q(4, 5), &s * q(-3, 5));
    let fixture = include_str!("fixtures/selected_circle_source.svg");
    let (empty, wires, paths) = import_svg(fixture).unwrap();
    assert!(empty.is_empty() && wires.is_empty());
    assert_eq!(paths.len(), 1);
    assert_eq!(paths[0].curves().len(), 1);
    let arc = paths[0].curves()[0].clone();
    let diameter = Curve2::try_line(arc.end(), arc.start()).unwrap();
    let source = CurvePath2::try_new(vec![arc, diameter]).unwrap();
    let request = CurveFillet2 {
        radius: q(1, 4),
        center: Some(at(&s * q(4, 5) + q(3, 20), &s * q(-3, 5) + q(1, 5))),
        contacts: [
            Some(CurveFilletContact2::Point(previous.clone())),
            Some(CurveFilletContact2::Point(next.clone())),
        ],
    };
    let solutions = source
        .fillet_vertex(1, &request, CurveCornerMode2::TrimOnly)
        .unwrap();
    assert_eq!(solutions.candidate_count(), 1);
    let region =
        CurveRegion2::try_from_boundary_paths(&solutions.into_solutions(), FillRule::NonZero)
            .unwrap();
    assert_eq!(region.loop_role_counts().unwrap(), (1, 0));
    assert_eq!(region.boundary_paths().unwrap()[0].curves().len(), 3);
    for (point, expected) in [
        (previous, RegionPointLocation::Boundary),
        (next, RegionPointLocation::Boundary),
        (at(q(4, 5), q(-3, 5)), RegionPointLocation::Outside),
        (at(q(3, 20), q(1, 5)), RegionPointLocation::Inside),
    ] {
        assert_eq!(region.classify_point(&point).unwrap(), expected);
    }
    let text = export_svg(&region, &[], &[]).unwrap();
    let (replay, wires, paths) = import_svg(&text).unwrap();
    assert!(wires.is_empty() && paths.is_empty());
    assert_eq!(export_svg(&replay, &wires, &paths).unwrap(), text);
    assert!(
        replay
            .boolean_region(&region, BooleanOp::Xor)
            .unwrap()
            .is_empty()
    );
    let grown = replay.offset(q(1, 16), &OffsetCornerStyle2::Round).unwrap();
    let restored = grown.offset(q(-1, 16), &OffsetCornerStyle2::Round).unwrap();
    assert!(
        restored
            .boolean_region(&region, BooleanOp::Xor)
            .unwrap()
            .is_empty()
    );
}

#[test]
/// Replays canonical and Boolean-empty regions through union/offset continuation.
/// Also requires strict export to reject an empty region with unresolved inherited qualification.
fn svg_adapter_replays_empty_results_and_preserves_qualification() {
    let center = Point2::new(Real::zero(), Real::zero());
    let start = Point2::new(Real::one(), Real::zero());
    let boundary = CurvePath2::try_new(vec![
        CircularArc2::try_from_center(start.clone(), start, center, false)
            .unwrap()
            .try_into()
            .unwrap(),
    ])
    .unwrap();
    let source =
        CurveRegion2::try_from_boundary_paths(&[boundary], FillRule::NonZero).unwrap();
    let erased = source.boolean_region(&source, BooleanOp::Difference).unwrap();
    for empty in [CurveRegion2::empty(), erased] {
        assert!(empty.is_empty());
        let text = export_svg(&empty, &[], &[]).unwrap();
        assert!(text.contains("data-hypercurve-path=\"5:484350350000000000000000\""));
        let (replay, wires, paths) = import_svg(&text).unwrap();
        assert!(replay.is_empty() && wires.is_empty() && paths.is_empty());
        assert_eq!(export_svg(&replay, &wires, &paths).unwrap(), text);
        let restored = replay.boolean_region(&source, BooleanOp::Union).unwrap();
        assert!(
            restored
                .boolean_region(&source, BooleanOp::Xor)
                .unwrap()
                .is_empty()
        );
        assert!(
            replay
                .offset(Real::one(), &OffsetCornerStyle2::Round)
                .unwrap()
                .is_empty()
        );
    }
    let qualified = hypercurve::provisional(|| {
        let zero = (Real::e() + Real::one()).sin()
            - Real::e().sin() * Real::one().cos()
            - Real::e().cos() * Real::one().sin();
        let start = Point2::new(Real::e().sin(), Real::zero());
        let end = Point2::new(Real::e().sin() + zero, Real::zero());
        let path = CurvePath2::try_new(vec![
            hypercurve::QuadraticBezier2::new(
                start,
                Point2::new(Real::zero(), Real::one()),
                end,
            )
            .try_into()
            .unwrap(),
        ])
        .unwrap();
        CurveRegion2::try_from_boundary_paths(&[path], FillRule::EvenOdd).unwrap()
    });
    assert_eq!(
        qualified.certainty(),
        hypercurve::CurveCertainty::Approximate512Consumed
    );
    let qualified = qualified.into_unverified();
    assert!(qualified.is_empty());
    assert!(matches!(
        export_svg(&qualified, &[], &[]),
        Err(csgrs::io::IoError::Construction {
            format: "SVG",
            line: None,
            source: csgrs::errors::ValidationError::ExactCurve(hypercurve::ExactCurveError::Blocked(reason)),
        }) if reason.reason() == hypercurve::UncertaintyReason::Predicate
    ));
}

#[test]
/// Checks exact nested affine cancellation against an independently constructed rational rectangle.
/// Exercises both policy envelopes, deterministic replay and difference/union continuation.
fn svg_adapter_retains_exact_authored_affine_composition_through_replay() {
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        let outcome = hypercurve::evaluate_under(policy, || {
            let document = r#"<svg><g transform="translate(10000000000000000)"><g transform="translate(1)"><path transform="translate(-10000000000000000) scale(.1 .2)" d="M0 0h1v1h-1z"/></g></g></svg>"#;
            let (region, wires, paths) = import_svg(document)?;
            assert!(wires.is_empty() && paths.is_empty());
            // Independent exact rational boundary; no second import supplies the oracle.
            let q = |n, d| (Real::from(n) / Real::from(d)).unwrap();
            let points = [
                Point2::new(Real::one(), Real::zero()),
                Point2::new(q(11, 10), Real::zero()),
                Point2::new(q(11, 10), q(1, 5)),
                Point2::new(Real::one(), q(1, 5)),
            ];
            let expected = CurveRegion2::try_from_boundary_paths(
                &[CurvePath2::try_new(
                    (0..4)
                        .map(|i| {
                            hypercurve::Curve2::try_line(
                                points[i].clone().into(),
                                points[(i + 1) % 4].clone().into(),
                            )
                            .unwrap()
                        })
                        .collect(),
                )
                .unwrap()],
                FillRule::NonZero,
            )
            .unwrap();
            assert!(
                region
                    .boolean_region(&expected, BooleanOp::Xor)
                    .unwrap()
                    .is_empty()
            );
            let text = export_svg(&region, &wires, &paths)?;
            let (replayed, wires, paths) = import_svg(&text)?;
            assert!(
                replayed
                    .boolean_region(&expected, BooleanOp::Xor)
                    .unwrap()
                    .is_empty()
            );
            assert_eq!(export_svg(&replayed, &wires, &paths)?, text);
            assert!(
                replayed
                    .boolean_region(&expected, BooleanOp::Difference)
                    .unwrap()
                    .boolean_region(&expected, BooleanOp::Union)
                    .unwrap()
                    .boolean_region(&expected, BooleanOp::Xor)
                    .unwrap()
                    .is_empty()
            );
            Ok::<_, csgrs::io::IoError>(())
        });
        assert_eq!(outcome.certainty(), hypercurve::CurveCertainty::Certified);
        outcome.into_unverified().unwrap();
    }
}

#[test]
/// Keeps tiny positive paint active, signed zero empty and out-of-range paint malformed.
/// Checks independent rational fill/stroke geometry, replay and empty-result reuse in both policies.
fn svg_adapter_retains_exact_paint_selection_and_typed_range_errors() {
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        let outcome = hypercurve::evaluate_under(policy, || {
            let q = |n, d| (Real::from(n) / Real::from(d)).unwrap();
            let points = [
                Point2::new(q(1, 10), q(1, 5)),
                Point2::new(q(2, 5), q(1, 5)),
                Point2::new(q(2, 5), q(3, 5)),
                Point2::new(q(1, 10), q(3, 5)),
            ];
            let expected = CurveRegion2::try_from_boundary_paths(
                &[CurvePath2::try_new(
                    (0..4)
                        .map(|i| {
                            hypercurve::Curve2::try_line(
                                points[i].clone().into(),
                                points[(i + 1) % 4].clone().into(),
                            )
                            .unwrap()
                        })
                        .collect(),
                )
                .unwrap()],
                FillRule::NonZero,
            )
            .unwrap();
            let document = r#"<svg opacity="1e-200"><g opacity="1e-200" transform="translate(.1 .2) scale(.3 .4)"><path fill-opacity="1e-400%" d="M0 0h1v1h-1z"/></g></svg>"#;
            let (region, wires, paths) = import_svg(document)?;
            assert!(!region.is_empty());
            assert!(wires.is_empty() && paths.is_empty());
            assert!(
                region
                    .boolean_region(&expected, BooleanOp::Xor)
                    .unwrap()
                    .is_empty()
            );
            let text = export_svg(&region, &wires, &paths)?;
            let (replayed, wires, paths) = import_svg(&text)?;
            assert!(wires.is_empty() && paths.is_empty());
            assert!(
                replayed
                    .boolean_region(&expected, BooleanOp::Xor)
                    .unwrap()
                    .is_empty()
            );
            assert_eq!(export_svg(&replayed, &wires, &paths)?, text);
            let removed = replayed
                .boolean_region(&expected, BooleanOp::Difference)
                .unwrap();
            assert!(removed.is_empty());
            assert!(
                removed
                    .boolean_region(&expected, BooleanOp::Union)
                    .unwrap()
                    .boolean_region(&expected, BooleanOp::Xor)
                    .unwrap()
                    .is_empty()
            );

            let (empty, wires, paths) =
                import_svg("<svg><path opacity=\"-0\" d=\"M0 0h1v1h-1z\"/></svg>")?;
            assert!(empty.is_empty() && wires.is_empty() && paths.is_empty());
            assert!(
                empty
                    .boolean_region(&expected, BooleanOp::Union)
                    .unwrap()
                    .boolean_region(&expected, BooleanOp::Xor)
                    .unwrap()
                    .is_empty()
            );

            let stroke = "<svg><path fill=\"none\" stroke=\"black\" stroke-opacity=\"1e-400\" stroke-width=\"1e-400\" d=\"M.1 .2L.3 .4\"/></svg>";
            let (region, wires, paths) = import_svg(stroke)?;
            assert!(region.is_empty() && paths.is_empty());
            let text = export_svg(&region, &wires, &paths)?;
            let (replayed_region, replayed_wires, replayed_paths) = import_svg(&text)?;
            assert!(replayed_region.is_empty() && replayed_paths.is_empty());
            for wires in [&wires, &replayed_wires] {
                assert_eq!(wires.len(), 1);
                let [hypercurve::Segment2::Line(line)] = wires[0].segments() else {
                    panic!("positive paint must retain the authored line");
                };
                assert_eq!(line.start(), &Point2::new(q(1, 10), q(1, 5)));
                assert_eq!(line.end(), &Point2::new(q(3, 10), q(2, 5)));
            }
            for attribute in [
                "opacity=\"-1e-400\"",
                "fill-opacity=\"1.00000000000000000001\"",
                "stroke-opacity=\"100.000000000000000001%\"",
                "stroke-width=\"-1e-400\"",
            ] {
                let document = format!("<svg><path {attribute} d=\"M0 0h1v1h-1z\"/></svg>");
                assert!(
                    matches!(import_svg(&document), Err(csgrs::io::IoError::MalformedInput(detail)) if !detail.is_empty()),
                    "{attribute}"
                );
            }
            Ok::<_, csgrs::io::IoError>(())
        });
        assert_eq!(outcome.certainty(), hypercurve::CurveCertainty::Certified);
        outcome.into_unverified().unwrap();
    }
}

#[test]
/// Combines exact polygon/polyline/line coordinates, affine transforms and tiny paint values.
/// Checks independent bounds/endpoints, set equality, replay, continuation and invalid hidden input.
fn svg_adapter_combines_exact_primitive_coordinates_paint_and_transforms() {
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        let outcome = hypercurve::evaluate_under(policy, || {
            let q = |n, d| (Real::from(n) / Real::from(d)).unwrap();
            // Authored points are scaled by (2, 3), then translated by (.1, .2).
            // This independent rational rectangle is not supplied by another import.
            let points = [
                Point2::new(q(3, 10), q(4, 5)),
                Point2::new(q(9, 10), q(4, 5)),
                Point2::new(q(9, 10), Real::from(2)),
                Point2::new(q(3, 10), Real::from(2)),
            ];
            let expected = CurveRegion2::try_from_boundary_paths(
                &[CurvePath2::try_new(
                    (0..4)
                        .map(|i| {
                            hypercurve::Curve2::try_line(
                                points[i].clone().into(),
                                points[(i + 1) % 4].clone().into(),
                            )
                            .unwrap()
                        })
                        .collect(),
                )
                .unwrap()],
                FillRule::NonZero,
            )
            .unwrap();
            for element in ["polygon", "polyline"] {
                let document = format!(
                    r#"<svg opacity="1e-200"><g opacity="1e-200" transform="translate(.1 .2)"><{element} transform="scale(2 3)" style="fill-opacity:1e-400%" points=".1,.2 .4,.2 .4,.6 .1,.6"/></g></svg>"#
                );
                let (region, wires, paths) = import_svg(&document)?;
                assert!(!region.is_empty(), "{element}");
                assert!(wires.is_empty() && paths.is_empty());
                assert!(
                    region
                        .boolean_region(&expected, BooleanOp::Xor)
                        .unwrap()
                        .is_empty(),
                    "{element}"
                );
                let text = export_svg(&region, &wires, &paths)?;
                let (replayed, wires, paths) = import_svg(&text)?;
                assert!(wires.is_empty() && paths.is_empty());
                assert_eq!(export_svg(&replayed, &wires, &paths)?, text);
                assert!(
                    replayed
                        .boolean_region(&expected, BooleanOp::Xor)
                        .unwrap()
                        .is_empty()
                );
                let erased = replayed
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
            }

            for primitive in [
                r#"<line x1=".1" y1=".2" x2=".3" y2=".4"/>"#,
                r#"<polyline points=".1,.2 .3,.4"/>"#,
            ] {
                let document = format!(
                    r#"<svg fill="none" stroke="black" opacity="1e-200"><g opacity="1e-200" stroke-width="1e-400" style="stroke-opacity:1e-400%" transform="translate(.1 .2) scale(2 3)">{primitive}</g></svg>"#
                );
                let (region, wires, paths) = import_svg(&document)?;
                assert!(region.is_empty() && paths.is_empty());
                let text = export_svg(&region, &wires, &paths)?;
                let (replayed, replayed_wires, replayed_paths) = import_svg(&text)?;
                assert!(replayed.is_empty() && replayed_paths.is_empty());
                assert_eq!(export_svg(&replayed, &replayed_wires, &replayed_paths)?, text);
                for wires in [&wires, &replayed_wires] {
                    assert_eq!(wires.len(), 1);
                    let [hypercurve::Segment2::Line(line)] = wires[0].segments() else {
                        panic!("exact positive paint must retain a native line");
                    };
                    assert_eq!(line.start(), &Point2::new(q(3, 10), q(4, 5)));
                    assert_eq!(line.end(), &Point2::new(q(7, 10), q(7, 5)));
                }
            }

            for document in [
                r#"<svg opacity="0"><polygon points=".1 .2 .4"/></svg>"#,
                r#"<svg opacity="0"><line x2="NaN"/></svg>"#,
                r#"<svg><polygon opacity="-1e-400" points=".1,.2 .4,.2 .4,.6 .1,.6"/></svg>"#,
                r#"<svg><line stroke-width="-1e-400" x1=".1" x2=".2"/></svg>"#,
            ] {
                assert!(
                    matches!(import_svg(document), Err(csgrs::io::IoError::MalformedInput(detail)) if !detail.is_empty()),
                    "{document}"
                );
            }
            let (empty, wires, paths) = import_svg(
                r#"<svg opacity="-0"><polygon points=".1,.2 .4,.2 .4,.6 .1,.6"/></svg>"#,
            )?;
            assert!(empty.is_empty() && wires.is_empty() && paths.is_empty());
            assert!(
                empty
                    .boolean_region(&expected, BooleanOp::Union)
                    .unwrap()
                    .boolean_region(&expected, BooleanOp::Xor)
                    .unwrap()
                    .is_empty()
            );
            Ok::<_, csgrs::io::IoError>(())
        });
        assert_eq!(outcome.certainty(), hypercurve::CurveCertainty::Certified);
        outcome.into_unverified().unwrap();
    }
}

#[test]
/// Checks exact unrounded rectangles, including one zero corner radius, against rational bounds.
/// Separates validated hidden emptiness from malformed dimensions/radii and exercises replay/reuse.
fn svg_adapter_preserves_exact_rectangles_and_validated_empty_selection() {
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        let outcome = hypercurve::evaluate_under(policy, || {
            // Independent bounds after scale(2, 3), then translate(.1, .2).
            let points = [
                Point2::new(r!(3 / 10), r!(4 / 5)),
                Point2::new(r!(9 / 10), r!(4 / 5)),
                Point2::new(r!(9 / 10), r!(2)),
                Point2::new(r!(3 / 10), r!(2)),
            ];
            let expected = CurveRegion2::try_from_boundary_paths(
                &[CurvePath2::try_new(
                    (0..4)
                        .map(|i| {
                            hypercurve::Curve2::try_line(
                                points[i].clone().into(),
                                points[(i + 1) % 4].clone().into(),
                            )
                            .unwrap()
                        })
                        .collect(),
                )
                .unwrap()],
                FillRule::NonZero,
            )
            .unwrap();
            for corners in ["", r#"rx="-0" ry=".1""#, r#"rx="1e-400" ry="0""#] {
                let document = format!(
                    r#"<svg opacity="1e-200"><g opacity="1e-200" transform="translate(.1 .2)"><rect {corners} x=".1" y=".2" width=".3" height=".4" transform="scale(2 3)" fill-opacity="1e-400%"/></g></svg>"#
                );
                let (region, wires, paths) = import_svg(&document)?;
                assert!(!region.is_empty(), "{corners}");
                assert!(wires.is_empty() && paths.is_empty());
                assert_eq!(region.loop_role_counts().unwrap(), (1, 0));
                assert!(
                    region
                        .boolean_region(&expected, BooleanOp::Xor)
                        .unwrap()
                        .is_empty()
                );
                let text = export_svg(&region, &wires, &paths)?;
                let (replayed, wires, paths) = import_svg(&text)?;
                assert!(wires.is_empty() && paths.is_empty());
                assert_eq!(export_svg(&replayed, &wires, &paths)?, text);
                assert!(
                    replayed
                        .boolean_region(&expected, BooleanOp::Xor)
                        .unwrap()
                        .is_empty()
                );
                let removed = replayed
                    .boolean_region(&expected, BooleanOp::Difference)
                    .unwrap();
                assert!(removed.is_empty());
                assert!(
                    removed
                        .boolean_region(&expected, BooleanOp::Union)
                        .unwrap()
                        .boolean_region(&expected, BooleanOp::Xor)
                        .unwrap()
                        .is_empty()
                );
            }
            for document in [
                r#"<svg opacity="0"><rect width="1e-400" height="1e-400" rx="1e-400" ry="1e-400"/></svg>"#,
                r#"<svg><rect fill="none" stroke="none" x="1e308" width="1e308" height="1" rx="1" ry="1"/></svg>"#,
            ] {
                let (empty, wires, paths) = import_svg(document)?;
                assert!(empty.is_empty() && wires.is_empty() && paths.is_empty());
                let text = export_svg(&empty, &wires, &paths)?;
                let (replayed, wires, paths) = import_svg(&text)?;
                assert!(replayed.is_empty() && wires.is_empty() && paths.is_empty());
                assert_eq!(export_svg(&replayed, &wires, &paths)?, text);
                assert!(
                    replayed
                        .boolean_region(&expected, BooleanOp::Union)
                        .unwrap()
                        .boolean_region(&expected, BooleanOp::Xor)
                        .unwrap()
                        .is_empty()
                );
            }
            for document in [
                r#"<svg opacity="0"><rect width="1" height="1" rx="-1e-400"/></svg>"#,
                r#"<svg><rect display="none" x="NaN" width="1" height="1"/></svg>"#,
                r#"<svg><rect fill="none" stroke="none" width="-1e-400" height="1"/></svg>"#,
            ] {
                assert!(
                    matches!(import_svg(document),
                    Err(csgrs::io::IoError::MalformedInput(detail)) if !detail.is_empty()),
                    "{document}"
                );
            }
            Ok::<_, csgrs::io::IoError>(())
        });
        assert_eq!(outcome.certainty(), hypercurve::CurveCertainty::Certified);
        outcome.into_unverified().unwrap();
    }
}

#[test]
/// Keeps visible rounded-rectangle underflow/overflow cases explicitly unsupported in both policies.
fn svg_adapter_keeps_rounded_sampling_limits_unsupported() {
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        let outcome = hypercurve::evaluate_under(policy, || {
            for attributes in [
                r#"width="1e-400" height="1e-400" rx="1e-400" ry="1e-400""#,
                r#"width="1" height="1" rx="1e-400""#,
                r#"width="1" height="1" rx=".25" ry="1e-400""#,
                r#"x="1e308" width="1e308" height="1" rx="1" ry="1""#,
            ] {
                let document = format!("<svg><rect {attributes}/></svg>");
                let error = match import_svg(&document) {
                    Err(error) => error,
                    Ok(_) => panic!("sampler limit must be explicit for {document}"),
                };
                assert!(
                    matches!(error, csgrs::io::IoError::Unsupported { format: "SVG", .. }),
                    "valid source must preserve its unavailable representation"
                );
            }
            Ok::<_, csgrs::io::IoError>(())
        });
        assert_eq!(outcome.certainty(), hypercurve::CurveCertainty::Certified);
        outcome.into_unverified().unwrap();
    }
}
