//! Repeated defining factors retain source evidence through geometric consumers.

#[cfg(feature = "svg")]
#[path = "support/svg_replay.rs"]
mod svg_replay;

use hypercurve::{
    BooleanOp, Curve2, CurveParameter2, CurveParameterRange2, CurvePath2, CurveRegion2, FillRule,
    LineSeg2, Point2, PolynomialCurveSet2, Real, RegionPointLocation,
};
use hypersolve::BivariatePolynomial;
use hypersolve::bivariate_arithmetic::bivariate_multiply;
use hypersolve::bivariate_topology::{BivariateCurveDomain, decompose_bivariate_curve};

/// Construct the exact fixture ratio n/d, requiring a nonzero denominator.
fn q(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}
/// Build the bivariate polynomial whose row i lists ascending powers of y multiplying xⁱ.
fn polynomial(rows: &[&[i32]]) -> BivariatePolynomial {
    BivariatePolynomial::new(
        rows.iter()
            .map(|r| r.iter().copied().map(Real::from).collect())
            .collect(),
    )
}
/// Multiply the defining polynomial by itself the requested number of times, with exponent zero giving one.
fn power(p: &BivariatePolynomial, n: usize) -> BivariatePolynomial {
    (0..n).fold(polynomial(&[&[1]]), |a, _| bivariate_multiply(&a, p))
}
/// Decompose the equation on [−1, 1] × [−2, 2] and require the admitted topology to retain the input equation.
fn curves(equation: &BivariatePolynomial) -> PolynomialCurveSet2 {
    let topology = decompose_bivariate_curve(
        equation,
        &BivariateCurveDomain {
            first: [(-1).into(), 1.into()],
            second: [(-2).into(), 2.into()],
        },
        Default::default(),
    )
    .unwrap();
    assert_eq!(topology.equation(), equation);
    PolynomialCurveSet2::from_topology(topology, Default::default()).unwrap()
}
/// Construct a directed Cartesian segment between distinct exact endpoints.
fn line(x0: Real, y0: Real, x1: Real, y1: Real) -> Curve2 {
    LineSeg2::try_new(Point2::new(x0, y0), Point2::new(x1, y1))
        .unwrap()
        .try_into()
        .unwrap()
}
/// Require the retained branch, full defining equation and unique factor record to agree on the expected multiplicity.
fn has_source(curve: &Curve2, original: &BivariatePolynomial, exponent: usize) {
    let branch = curve.polynomial_branch().unwrap();
    assert_eq!(branch.defining_exponent(), exponent);
    let topology = branch.topology();
    assert_eq!(topology.equation(), original);
    let factors = topology.repeated_factorization().unwrap().factors();
    assert_eq!(factors.len(), 1);
    assert_eq!(factors[0].exponent(), exponent);
}

/// An impossible jet length must preserve the distinction between storage and solver work.
#[test]
fn implicit_graph_jet_storage_refusal_allows_a_smaller_retry() {
    let set = curves(&polynomial(&[&[0, 1], &[], &[-1]]));
    let curve = &set.curves()[0];
    let parameter = CurveParameter2::from(q(1, 2));
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
    ] {
        let attempt =
            hypercurve::evaluate_under(policy, || curve.derivatives_at(&parameter, usize::MAX));
        let error = attempt.certified().unwrap().unwrap_err();
        assert!(
            matches!(error, hypercurve::ExactCurveError::Blocked(ref blocker)
            if blocker.operation() == hypercurve::CurveOperation2::Evaluation
                && blocker.family() == Some(curve.family())
                && blocker.reason() == hypercurve::UncertaintyReason::StorageUnavailable),
            "{error:?}"
        );
        let retry = hypercurve::evaluate_under(policy, || curve.derivative_at(&parameter))
            .certified()
            .unwrap()
            .unwrap();
        assert!(
            retry
                .coordinate_image()
                .unwrap()
                .coincides_with(&Point2::from_values(1, 1).into())
                .unwrap()
        );
    }
}

/// Check two source-chart derivatives of y = x² and the two transverse cuts at y = 1/4 under either traversal.
#[test]
fn repeated_graph_keeps_geometric_jets_and_transverse_contacts() {
    let support = polynomial(&[&[0, 1], &[], &[-1]]); // y=x²
    for exponent in [2, 3] {
        let original = power(&support, exponent);
        let set = curves(&original);
        assert_eq!(set.curves().len(), 1);
        let curve = &set.curves()[0];
        let parameter: CurveParameter2 = q(1, 2).into();
        for piece in [curve.clone(), curve.reversed().unwrap()] {
            let jets = piece.derivatives_at(&parameter, 2).unwrap();
            assert_eq!(jets.len(), 2);
            for (jet, expected) in jets
                .iter()
                .zip([Point2::from_values(1, 1), Point2::from_values(0, 2)])
            {
                assert!(
                    jet.coordinate_image()
                        .unwrap()
                        .coincides_with(&expected.into())
                        .unwrap()
                );
            }
            let cut = line((-1).into(), q(1, 4), 1.into(), q(1, 4));
            let result = piece.intersect_curve(&cut).unwrap();
            assert!(result.is_complete() && result.overlaps().is_empty());
            assert_eq!(result.contacts().len(), 2);
            for x in [q(-1, 2), q(1, 2)] {
                let expected = Point2::new(x, q(1, 4)).into();
                assert!(
                    result
                        .contacts()
                        .iter()
                        .any(|c| c.point().coincides_with(&expected).unwrap())
                );
            }
            for contact in result.contacts() {
                assert!(contact.is_certified_transverse());
                assert!(
                    contact
                        .point()
                        .rational_form(support.clone(), polynomial(&[&[1]]))
                        .unwrap()
                        .compare_to_real(&Real::zero())
                        .unwrap()
                        .is_eq()
                );
            }
            let split = piece.intersection_topology(&cut).unwrap();
            assert_eq!(split.first().len(), 3);
            for part in split.first() {
                has_source(part, &original, exponent);
                assert!(part.intersect_curve(&cut).unwrap().is_complete());
            }
        }
    }
}

/// Distinguish the two vertical tangent directions at the left circle event and retain exponent three on both split pieces.
#[test]
fn repeated_circle_keeps_vertical_event_tangents() {
    let original = power(&polynomial(&[&[-1, 0, 1], &[], &[1]]), 3);
    let set = curves(&original);
    assert_eq!(set.curves().len(), 2);
    for (index, curve) in set.curves().iter().enumerate() {
        let branch = curve.polynomial_branch().unwrap();
        let tangent = branch.tangent_direction_at(&Real::from(-1).into()).unwrap();
        let point = tangent.coordinate_image().unwrap();
        assert!(
            point
                .affine_form(1.into(), 0.into(), 0.into())
                .compare_to_real(&Real::zero())
                .unwrap()
                .is_eq()
        );
        let side = point
            .affine_form(0.into(), 1.into(), 0.into())
            .compare_to_real(&Real::zero())
            .unwrap();
        assert_eq!(
            side,
            if index == 0 {
                std::cmp::Ordering::Less
            } else {
                std::cmp::Ordering::Greater
            }
        );
        let (left, right) = curve.split_at(Real::zero().into()).unwrap();
        assert!(left.end().coincides_with(&right.start()).unwrap());
        has_source(&left, &original, 3);
        has_source(&right, &original, 3);
    }
}

/// Intersect the doubled parabola and tripled diagonal with the diagonal, distinguishing coincident pieces from isolated contacts.
#[test]
fn mixed_factor_powers_preserve_component_overlaps_and_other_contacts() {
    let parabola = polynomial(&[&[0, 1], &[], &[-1]]);
    let diagonal = polynomial(&[&[0, 1], &[-1]]);
    let original = bivariate_multiply(&power(&parabola, 2), &power(&diagonal, 3));
    let set = curves(&original);
    let cut = line((-1).into(), (-1).into(), 1.into(), 1.into());
    let mut overlaps = 0;
    let mut finite_contacts = 0;
    for curve in set.curves() {
        let result = curve.intersect_curve(&cut).unwrap();
        assert!(result.is_complete());
        overlaps += result.overlaps().len();
        if result.overlaps().is_empty() {
            finite_contacts += result.contacts().len();
            for contact in result.contacts() {
                let point = contact.point();
                // The only finite contacts solve x²=x, so x is exactly 0 or 1.
                assert!(
                    point
                        .coincides_with(&Point2::from_values(0, 0).into())
                        .unwrap()
                        || point
                            .coincides_with(&Point2::from_values(1, 1).into())
                            .unwrap()
                );
            }
        }
        assert_eq!(
            curve.polynomial_branch().unwrap().topology().equation(),
            &original
        );
    }
    assert_eq!(overlaps, 2);
    assert_eq!(finite_contacts, 3);
}

/// Close the two branches of (y² − x) raised to the given power with the vertical segment at x = 1/4.
fn parabola_region(exponent: usize) -> (CurveRegion2, BivariatePolynomial) {
    let original = power(&polynomial(&[&[0, 0, 1], &[-1]]), exponent);
    let set = curves(&original);
    assert_eq!(set.curves().len(), 2);
    let range = CurveParameterRange2::try_new(Real::zero().into(), q(1, 4).into()).unwrap();
    let path = CurvePath2::try_new(vec![
        set.curves()[0].restrict_source(range.clone()).unwrap(),
        line(q(1, 4), q(-1, 2), q(1, 4), q(1, 2)),
        set.curves()[1]
            .restrict_source(range)
            .unwrap()
            .reversed()
            .unwrap(),
    ])
    .unwrap();
    (
        CurveRegion2::try_from_boundary_paths(&[path], FillRule::NonZero).unwrap(),
        original,
    )
}

/// Check the repeated boundary against the reduced parabola cap and consume its reconstructed and empty Boolean results.
fn check_region(region: &CurveRegion2, original: &BivariatePolynomial) {
    let paths = region.boundary_paths().unwrap();
    let [boundary] = paths.as_slice() else {
        panic!("expected one parabola cap")
    };
    assert_eq!(boundary.curves().len(), 3);
    assert_eq!(
        boundary
            .curves()
            .iter()
            .filter(|c| c.polynomial_branch().is_some())
            .count(),
        2
    );
    for curve in boundary.curves() {
        if curve.polynomial_branch().is_some() {
            has_source(curve, original, 2);
            let point = curve.point_at(&q(1, 8).into()).unwrap();
            // The retained point satisfies the independent reduced relation y²=x.
            assert!(
                point
                    .rational_form(polynomial(&[&[0, 0, 1], &[-1]]), polynomial(&[&[1]]))
                    .unwrap()
                    .compare_to_real(&Real::zero())
                    .unwrap()
                    .is_eq()
            );
        }
    }
    for (x, y, location) in [
        (q(1, 8), q(0, 1), RegionPointLocation::Inside),
        (q(1, 8), q(1, 2), RegionPointLocation::Outside),
        (q(1, 4), q(0, 1), RegionPointLocation::Boundary),
    ] {
        assert_eq!(
            region.classify_point(&Point2::new(x, y).into()).unwrap(),
            location
        );
    }
    let (simple, _) = parabola_region(1);
    assert!(
        region
            .boolean_region(&simple, BooleanOp::Xor)
            .unwrap()
            .is_empty()
    );
    let rebuilt =
        CurveRegion2::try_from_boundary_paths(&region.boundary_paths().unwrap(), FillRule::EvenOdd)
            .unwrap();
    let empty = rebuilt
        .boolean_region(region, BooleanOp::Difference)
        .unwrap();
    assert!(empty.is_empty());
    let restored = empty.boolean_region(&rebuilt, BooleanOp::Union).unwrap();
    assert_eq!(restored.boundary_paths().unwrap()[0].curves().len(), 3);
}

/// Compare the squared and reduced equations as filled regions while checking the squared boundary’s retained multiplicity.
#[test]
fn repeated_boundary_uses_the_same_filled_set_and_arrangement() {
    let (region, original) = parabola_region(2);
    check_region(&region, &original);
}

/// Reimport the squared parabola cap in a fresh receiver and reuse it in exact region operations.
#[cfg(feature = "svg")]
#[test]
fn repeated_source_replays_in_a_fresh_process_and_composes() {
    use hypercurve::{SvgGeometry2, export_svg_document, import_svg_document};
    /// Read a saved native cap directly when exercising the receiver independently.
    const INPUT: &str = "HYPERCURVE_MULTIPLICITY_REPLAY_INPUT";
    /// Require the complete region-only document and test its repeated support after import.
    fn verify(text: &str) {
        let restored = import_svg_document(text).unwrap();
        assert!(
            restored.paths().is_empty() && restored.wires().is_empty(),
            "unexpected stroke in the cap document"
        );
        let original = power(&polynomial(&[&[0, 0, 1], &[-1]]), 2);
        check_region(restored.region(), &original);
        assert_eq!(export_svg_document(&restored).unwrap(), text);
    }
    if let Some(path) = std::env::var_os(INPUT) {
        verify(&std::fs::read_to_string(path).unwrap());
        return;
    }
    svg_replay::in_fresh_process(
        "repeated_source_replays_in_a_fresh_process_and_composes",
        || {
            let (region, original) = parabola_region(2);
            check_region(&region, &original);
            export_svg_document(&SvgGeometry2::new(region, vec![], vec![])).unwrap()
        },
        verify,
    );
}

/// Match both ends of the rational quarter-circle overlap in either operand order, then intersect the retained pieces again.
#[test]
fn repeated_circle_consumes_an_authored_rational_overlap() {
    let original = power(&polynomial(&[&[-1, 0, 1], &[], &[1]]), 2);
    let set = curves(&original);
    let rational: Curve2 = hypercurve::RationalQuadraticBezier2::try_new(
        Point2::from_values(1, 0),
        Point2::from_values(1, -1),
        Point2::from_values(0, -1),
        1.into(),
        1.into(),
        2.into(),
    )
    .unwrap()
    .try_into()
    .unwrap();
    let lower = &set.curves()[0];
    for (first, second) in [(lower, &rational), (&rational, lower)] {
        let result = first.intersect_curve(second).unwrap();
        assert!(result.is_complete());
        assert_eq!(result.overlaps().len(), 1);
        for overlap in result.overlaps() {
            for (a, b) in [
                (
                    overlap.first_range().start(),
                    overlap.second_range().start(),
                ),
                (overlap.first_range().end(), overlap.second_range().end()),
            ] {
                assert!(
                    first
                        .point_at(a)
                        .unwrap()
                        .coincides_with(&second.point_at(b).unwrap())
                        .unwrap()
                );
            }
        }
        let split = first.intersection_topology(second).unwrap();
        for part in split.first() {
            assert!(part.intersect_curve(second).unwrap().is_complete());
        }
    }
}

/// Check both transverse intersections against y² = x and (y − x)³ = 1/128 in both traversals.
#[test]
fn repeated_parabola_consumes_a_generated_selected_chord() {
    let original = power(&polynomial(&[&[0, 0, 1], &[-1]]), 2);
    let set = curves(&original);
    let positive = &set.curves()[1];
    let constant = curves(&polynomial(&[&[-1, 0, 0, 128]]));
    let source = &constant.curves()[0];
    let map = hypercurve::RationalMap2::new(
        [polynomial(&[&[], &[1]]), polynomial(&[&[0, 1], &[1]])],
        polynomial(&[&[1]]),
    );
    let generated = Curve2::try_line(
        source.start().rational_image(&map).unwrap(),
        source.end().rational_image(&map).unwrap(),
    )
    .unwrap();
    for piece in [positive.clone(), positive.reversed().unwrap()] {
        let result = piece.intersect_curve(&generated).unwrap();
        assert!(result.is_complete() && result.overlaps().is_empty());
        assert_eq!(result.contacts().len(), 2);
        assert!(
            !result.contacts()[0]
                .point()
                .coincides_with(result.contacts()[1].point())
                .unwrap()
        );
        for contact in result.contacts() {
            assert!(contact.is_certified_transverse());
            let point = contact.point();
            assert!(
                point
                    .rational_form(polynomial(&[&[0, 0, 1], &[-1]]), polynomial(&[&[1]]))
                    .unwrap()
                    .compare_to_real(&Real::zero())
                    .unwrap()
                    .is_eq()
            );
            // Original chord definition: (y-x)^3=1/128, without rounding alpha.
            let delta = point
                .rational_form(polynomial(&[&[0, 1], &[-1]]), polynomial(&[&[1]]))
                .unwrap();
            assert!(
                delta
                    .multiply(&delta)
                    .unwrap()
                    .multiply(&delta)
                    .unwrap()
                    .compare_to_real(&q(1, 128))
                    .unwrap()
                    .is_eq()
            );
        }
        has_source(&piece, &original, 2);
    }
}

/// Check both squared Euclidean setbacks of a trim-only chamfer and the retained branch’s defining exponent.
#[test]
fn repeated_branch_chamfer_retains_circle_setback_and_source() {
    use hypercurve::{CurveCornerMode2, CurveCornerSolutions2};
    let original = power(&polynomial(&[&[-1, 0, 1], &[], &[], &[-1]]), 2);
    let set = curves(&original);
    let branch = set.curves()[1]
        .restrict_source(
            CurveParameterRange2::try_new(Real::from(-1).into(), Real::zero().into()).unwrap(),
        )
        .unwrap();
    let corner = branch.end();
    let path = CurvePath2::try_new(vec![
        branch,
        Curve2::try_line(corner.clone(), Point2::from_values(1, 1).into()).unwrap(),
    ])
    .unwrap();
    let setback = q(1, 8);
    let CurveCornerSolutions2::Unique(result) = path
        .chamfer_vertex_by_setbacks(
            1,
            setback.clone(),
            setback.clone(),
            CurveCornerMode2::TrimOnly,
        )
        .unwrap()
    else {
        panic!("unique trim-only chord setbacks");
    };
    assert_eq!(result.curves().len(), 3);
    has_source(&result.curves()[0], &original, 2);
    for cut in [result.curves()[0].end(), result.curves()[2].start()] {
        let dx = cut
            .rational_form(polynomial(&[&[], &[1]]), polynomial(&[&[1]]))
            .unwrap()
            .subtract(
                &corner
                    .rational_form(polynomial(&[&[], &[1]]), polynomial(&[&[1]]))
                    .unwrap(),
            )
            .unwrap();
        let dy = cut
            .rational_form(polynomial(&[&[0, 1]]), polynomial(&[&[1]]))
            .unwrap()
            .subtract(
                &corner
                    .rational_form(polynomial(&[&[0, 1]]), polynomial(&[&[1]]))
                    .unwrap(),
            )
            .unwrap();
        let distance = dx
            .multiply(&dx)
            .unwrap()
            .add(&dy.multiply(&dy).unwrap())
            .unwrap();
        assert!(
            distance
                .compare_to_real(&(&setback * &setback))
                .unwrap()
                .is_eq()
        );
    }
    let contact = result.curves()[0]
        .intersect_curve(&result.curves()[1])
        .unwrap();
    assert!(contact.is_complete());
    assert_eq!(contact.contacts().len(), 1);
    assert!(result.start().coincides_with(&path.start()).unwrap());
    assert!(result.end().coincides_with(&path.end()).unwrap());
}

/// On the repeated diagonal (y−x)² = 0, the rational image
/// (t⁵,t⁶)/(t−2) has four vanishing derivatives at the origin.
/// Its first nonzero derivative points left. Rebuild that evidence
/// from the guarded map and the original defining multiplicity.
#[cfg(feature = "svg")]
#[test]
fn stationary_rational_image_replays_with_oriented_crossing() {
    use hypercurve::{Axis2, RationalMap2, SvgGeometry2, export_svg_document, import_svg_document};
    use hyperreal::RealSign;

    let support = power(&polynomial(&[&[0, 1], &[-1]]), 2);
    let weight = polynomial(&[&[-2], &[1]]);
    svg_replay::in_fresh_process(
        "stationary_rational_image_replays_with_oriented_crossing",
        || {
            let graph = curves(&support);
            let image = graph.curves()[0]
                .rational_image(&RationalMap2::new(
                    [
                        polynomial(&[&[], &[], &[], &[], &[], &[1]]),
                        polynomial(&[&[], &[], &[], &[], &[], &[], &[1]]),
                    ],
                    weight.clone(),
                ))
                .unwrap();
            let path = CurvePath2::try_new(vec![image]).unwrap();
            export_svg_document(&SvgGeometry2::new(
                CurveRegion2::empty(),
                vec![],
                vec![path],
            ))
            .unwrap()
        },
        |text| {
            let document = import_svg_document(text).unwrap();
            let image = &document.paths()[0].curves()[0];
            has_source(image, &support, 2);
            let branch = image.polynomial_branch().unwrap();
            assert_eq!(branch.rational_maps()[0].denominator(), &weight);
            let zero = Real::zero().into();
            let jet = image.derivatives_at(&zero, 5).unwrap();
            assert_eq!(jet.len(), 5);
            for (index, v) in jet.iter().enumerate() {
                let x = if index == 4 { -60 } else { 0 };
                assert!(
                    v.coordinate_image()
                        .unwrap()
                        .coincides_with(&Point2::new(x.into(), 0.into()).into())
                        .unwrap()
                );
            }
            let v = branch.tangent_direction_at(&zero).unwrap();
            assert_eq!(v.coordinate_sign(Axis2::X).unwrap(), RealSign::Negative);
            assert_eq!(v.coordinate_sign(Axis2::Y).unwrap(), RealSign::Zero);
            let vertical = line(0.into(), (-1).into(), 0.into(), 1.into());
            let relation = image.intersect_curve(&vertical).unwrap();
            assert!(relation.is_complete() && relation.overlaps().is_empty());
            let [hit] = relation.contacts() else {
                panic!("one isolated crossing");
            };
            assert!(hit.is_certified_transverse());
            assert_eq!(hit.tangent_cross_sign(), Some(RealSign::Negative));
            assert_eq!(
                hit.first().parameter().unwrap().compare(&zero).unwrap(),
                std::cmp::Ordering::Equal
            );
            assert!(
                hit.point()
                    .coincides_with(&Point2::new(0.into(), 0.into()).into())
                    .unwrap()
            );
            assert_eq!(export_svg_document(&document).unwrap(), text);
        },
    );
}
