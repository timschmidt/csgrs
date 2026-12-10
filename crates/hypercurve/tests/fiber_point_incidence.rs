//! Exact queries and subsequent operations on shared algebraic fibers and selected circles.

#![cfg(feature = "svg")]

/// Runs native replay assertions in a fresh receiver and checks its completion receipt.
#[path = "support/svg_replay.rs"]
mod svg_replay;

use std::cmp::Ordering;

use hypercurve::{
    BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
    BezierParameterPolynomial, CurvePoint2, CurvePointDefinition2, CurvePointLocations2,
    CurveRegion2, RationalMap2, Real, SvgGeometry2, export_svg_document, import_svg_document,
};
use hypersolve::{BivariatePolynomial, IsolatedRootInterval};

/// Returns an exact fixture ratio with a nonzero denominator.
fn q(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}
/// Builds a bivariate polynomial from rows indexed by powers of the first coordinate.
fn polynomial(rows: &[&[i32]]) -> BivariatePolynomial {
    BivariatePolynomial::new(
        rows.iter()
            .map(|row| row.iter().copied().map(Real::from).collect())
            .collect(),
    )
}
/// Selects (β, γ) with 2β⁷ = 1 and γ⁵ = 2 − β from the positive isolating intervals.
fn center() -> CurvePoint2 {
    CurvePointDefinition2::PolynomialFiber {
        equation: polynomial(&[&[-2, 0, 0, 0, 0, 1], &[1]]),
        parameter: BezierParameter2::Algebraic(
            BezierAlgebraicParameter2::try_isolate(
                BezierParameterPolynomial::try_new_power_basis(vec![
                    (-1).into(),
                    0.into(),
                    0.into(),
                    0.into(),
                    0.into(),
                    0.into(),
                    0.into(),
                    2.into(),
                ])
                .unwrap(),
                BezierParameterInterval::try_new(q(3, 4), 1.into()).unwrap(),
            )
            .unwrap(),
        )
        .into(),
        root: IsolatedRootInterval {
            lower: 1.into(),
            upper: 2.into(),
            exact_root: None,
            distinct_root_count: 1,
        },
    }
    .into_point()
    .unwrap()
}
/// Adds a Cartesian displacement by a rational image of the original selected point.
fn translate(point: &CurvePoint2, x: Real, y: Real) -> CurvePoint2 {
    point
        .rational_image(&RationalMap2::new(
            [
                BivariatePolynomial::new(vec![vec![x], vec![1.into()]]),
                BivariatePolynomial::new(vec![vec![y, 1.into()]]),
            ],
            polynomial(&[&[1]]),
        ))
        .unwrap()
}
/// Appends one length-prefixed native scalar to a graph fixture.
fn real(bytes: &mut Vec<u8>, value: Real) {
    let encoded = value.to_bytes();
    bytes.extend_from_slice(&u32::try_from(encoded.len()).unwrap().to_be_bytes());
    bytes.extend(encoded);
}
/// Begins a tagged record with big-endian dependency indices.
fn record(tag: u8, references: &[u32]) -> Vec<u8> {
    let mut bytes = vec![tag];
    for reference in references {
        bytes.extend_from_slice(&reference.to_be_bytes());
    }
    bytes
}
/// Encodes integer Cartesian coordinates as native exact scalars.
fn point(x: i32, y: i32) -> Vec<u8> {
    let mut bytes = vec![7];
    real(&mut bytes, x.into());
    real(&mut bytes, y.into());
    bytes
}
/// Loads the clockwise unit semicircle in the oblique frame about the selected center.
fn circle_path() -> hypercurve::CurvePath2 {
    circle_path_in_frame(1, true)
}
/// Uses the (3, 4) chord direction with the supplied signed radius and traversal.
fn circle_path_in_frame(radius: i32, clockwise: bool) -> hypercurve::CurvePath2 {
    circle_path_with_anchor(radius, clockwise, 3, 4)
}
/// Builds and reads a version-four graph retaining the degree-seven/five center,
/// directed chord and full chart interval.
fn circle_path_with_anchor(
    radius: i32,
    clockwise: bool,
    dx: i32,
    dy: i32,
) -> hypercurve::CurvePath2 {
    use std::fmt::Write;
    let equation = polynomial(&[&[-2, 0, 0, 0, 0, 1], &[1]]);
    let mut root = vec![2];
    root.extend_from_slice(&8_u32.to_be_bytes());
    for i in 0..8 {
        real(
            &mut root,
            if i == 0 {
                (-1).into()
            } else if i == 7 {
                2.into()
            } else {
                0.into()
            },
        );
    }
    real(&mut root, q(3, 4));
    real(&mut root, 1.into());
    let mut fiber = record(14, &[0]);
    fiber.extend_from_slice(
        &u32::try_from(equation.coefficients.len())
            .unwrap()
            .to_be_bytes(),
    );
    for row in &equation.coefficients {
        fiber.extend_from_slice(&u32::try_from(row.len()).unwrap().to_be_bytes());
        for value in row {
            real(&mut fiber, value.clone());
        }
    }
    real(&mut fiber, 1.into());
    real(&mut fiber, 2.into());
    fiber.push(0);
    let mut circle = record(20, &[1, 5]);
    real(&mut circle, radius.into());
    circle.push(u8::from(clockwise));
    let mut start = record(21, &[6]);
    real(&mut start, 0.into());
    let mut end = record(21, &[6]);
    real(&mut end, 1.into());
    let mut range = record(23, &[6, 7, 8]);
    range.push(0);
    let anchor_chord = |tag, references: &[u32]| {
        let mut bytes = record(tag, references);
        bytes.extend([
            u8::from(dx == 0),
            u8::from(if dx == 0 { dy > 0 } else { dx > 0 }),
        ]);
        bytes
    };
    let nodes = vec![
        root,
        fiber,
        point(0, 0),
        point(dx, dy),
        anchor_chord(11, &[2, 3]),
        anchor_chord(12, &[4, 2, 3]),
        circle,
        start,
        end,
        range,
    ];
    let mut bytes = b"HCP4".to_vec();
    bytes.extend_from_slice(&u32::try_from(nodes.len()).unwrap().to_be_bytes());
    bytes.extend(nodes.into_iter().flatten());
    bytes.extend_from_slice(&1_u32.to_be_bytes());
    bytes.extend_from_slice(&9_u32.to_be_bytes());
    let mut metadata = String::from("4:");
    for byte in bytes {
        write!(&mut metadata, "{byte:02x}").unwrap();
    }
    let svg = format!(
        r#"<svg xmlns="http://www.w3.org/2000/svg"><path fill="none" stroke="black" data-hypercurve-path="{metadata}" d="M0 0 L1 1"/></svg>"#
    );
    import_svg_document(&svg).unwrap().paths()[0].clone()
}

/// Proves unit squared displacement from correlated coordinates without materializing the center.
#[test]
fn common_field_rational_queries_certify_the_independent_radius() {
    let center = center();
    assert!(center.coordinates().is_none());
    let p = translate(&center, q(3, 5), q(4, 5));
    let coordinate = |p: &CurvePoint2, axis| {
        p.rational_form(
            if axis == 0 {
                polynomial(&[&[0], &[1]])
            } else {
                polynomial(&[&[0, 1]])
            },
            polynomial(&[&[1]]),
        )
        .unwrap()
    };
    let dx = coordinate(&p, 0).subtract(&coordinate(&center, 0)).unwrap();
    let dy = coordinate(&p, 1).subtract(&coordinate(&center, 1)).unwrap();
    let radius = dx
        .multiply(&dx)
        .unwrap()
        .add(&dy.multiply(&dy).unwrap())
        .unwrap();
    assert_eq!(
        radius.compare_to_real(&Real::one()).unwrap(),
        Ordering::Equal
    );
}

/// Checks cancellation and signed separation of oblique projections in both operand orders.
#[test]
fn oblique_linear_queries_retain_correlated_fiber_cancellation() {
    let center = center();
    let p = translate(&center, q(3, 5), q(4, 5));
    for (a, b, expected) in [
        (-4, 3, Ordering::Equal),
        (3, 4, Ordering::Greater),
        (-3, -4, Ordering::Less),
    ] {
        let first = p.affine_form(a.into(), b.into(), 0.into());
        let second = center.affine_form(a.into(), b.into(), 0.into());
        assert_eq!(first.compare(&second).unwrap(), expected);
        assert_eq!(second.compare(&first).unwrap(), expected.reverse());
    }
}

/// Checks exact midpoint inversion, split and reversed replay of the oblique semicircle.
#[test]
fn correlated_fiber_circle_midpoint_reenters_native_replay() {
    let center = center();
    let path = circle_path();
    let curve = &path.curves()[0];
    assert!(
        curve
            .start()
            .coincides_with(&translate(&center, q(-4, 5), q(3, 5)))
            .unwrap()
    );
    assert!(
        curve
            .end()
            .coincides_with(&translate(&center, q(4, 5), q(-3, 5)))
            .unwrap()
    );
    let midpoint = translate(&center, q(3, 5), q(4, 5));
    let CurvePointLocations2::Locations(locations) = curve.point_locations(&midpoint).unwrap()
    else {
        panic!("one midpoint")
    };
    assert_eq!(locations.len(), 1);
    assert!(
        curve
            .point_at(&locations[0].parameter().unwrap())
            .unwrap()
            .coincides_with(&midpoint)
            .unwrap()
    );
    let encode = |path| {
        export_svg_document(&SvgGeometry2::new(
            CurveRegion2::empty(),
            vec![],
            vec![path],
        ))
        .unwrap()
    };
    let (first, second) = curve.split_at(locations[0].parameter().unwrap()).unwrap();
    assert!(first.end().coincides_with(&midpoint).unwrap());
    assert!(second.start().coincides_with(&midpoint).unwrap());
    let reversed = hypercurve::CurvePath2::try_new(vec![
        second.reversed().unwrap(),
        first.reversed().unwrap(),
    ])
    .unwrap();
    let reversed_text = encode(reversed);
    let twice = import_svg_document(&reversed_text).unwrap();
    assert!(
        twice.paths()[0]
            .start()
            .coincides_with(&curve.end())
            .unwrap()
    );
    assert!(
        twice.paths()[0]
            .end()
            .coincides_with(&curve.start())
            .unwrap()
    );
    assert_eq!(encode(twice.paths()[0].clone()), reversed_text);
    let text = encode(path);
    assert_eq!(
        encode(import_svg_document(&text).unwrap().paths()[0].clone()),
        text
    );
}

/// Exercises both signs and traversals with chart cuts, the excluded half and a 2⁻⁸⁰ displacement.
#[test]
fn correlated_circle_queries_preserve_radius_sign_half_and_exact_separation() {
    let center = center();
    for radius in [-1, 1] {
        for clockwise in [false, true] {
            let path = circle_path_in_frame(radius, clockwise);
            let curve = &path.curves()[0];
            let direction = if clockwise { radius } else { -radius };
            let midpoint = translate(&center, q(3 * direction, 5), q(4 * direction, 5));
            let opposite = translate(&center, q(-3 * direction, 5), q(-4 * direction, 5));
            let quarter = translate(
                &center,
                q(-16 * radius + 9 * direction, 25),
                q(12 * radius + 12 * direction, 25),
            );
            for point in [curve.start(), quarter, midpoint.clone(), curve.end()] {
                let CurvePointLocations2::Locations(locations) =
                    curve.point_locations(&point).unwrap()
                else {
                    panic!("one finite arc point")
                };
                assert_eq!(locations.len(), 1);
                assert!(
                    curve
                        .point_at(&locations[0].parameter().unwrap())
                        .unwrap()
                        .coincides_with(&point)
                        .unwrap()
                );
            }
            let delta = (Real::one() / Real::from(1_u128 << 80)).unwrap();
            let near = translate(&midpoint, delta, Real::zero());
            for point in [center.clone(), opposite, near] {
                let CurvePointLocations2::Locations(locations) =
                    curve.point_locations(&point).unwrap()
                else {
                    panic!("finite nonincident point")
                };
                assert!(locations.is_empty());
            }
        }
    }
}

/// Transports an independent point through algebraic similarities and checks its replayed cut.
#[test]
fn correlated_circle_queries_survive_algebraic_similarity_and_replay() {
    let path = circle_path();
    let independent = translate(&center(), q(-7, 25), q(24, 25));
    let root = Real::from(2).sqrt().unwrap();
    for transform in [
        hypercurve::Similarity2::try_from_real_affine(
            root.clone(),
            -root.clone(),
            root.clone(),
            root.clone(),
            3.into(),
            (-2).into(),
        )
        .unwrap(),
        hypercurve::Similarity2::try_from_real_affine(
            -root.clone(),
            0.into(),
            0.into(),
            root,
            1.into(),
            4.into(),
        )
        .unwrap(),
    ] {
        let transformed = path.transform_similarity(&transform).unwrap();
        let point = CurvePointDefinition2::Similarity {
            source: independent.clone(),
            transform,
        }
        .into_point()
        .unwrap();
        let text = export_svg_document(&SvgGeometry2::new(
            CurveRegion2::empty(),
            vec![],
            vec![transformed.clone()],
        ))
        .unwrap();
        let replay = import_svg_document(&text).unwrap();
        let curve = &replay.paths()[0].curves()[0];
        assert!(curve.start().coincides_with(&transformed.start()).unwrap());
        assert!(curve.end().coincides_with(&transformed.end()).unwrap());
        let CurvePointLocations2::Locations(locations) = curve.point_locations(&point).unwrap()
        else {
            panic!("one transformed circle point")
        };
        assert_eq!(locations.len(), 1);
        assert!(
            curve
                .point_at(&locations[0].parameter().unwrap())
                .unwrap()
                .coincides_with(&point)
                .unwrap()
        );
        assert_eq!(export_svg_document(&replay).unwrap(), text);
    }
}

/// Accepts negative map denominators and rejects cancellation across a zero original denominator.
#[test]
fn common_field_circle_queries_keep_negative_denominators_and_original_poles() {
    let center = center();
    let midpoint = center
        .rational_image(&RationalMap2::new(
            [
                BivariatePolynomial::new(vec![vec![q(-6, 5)], vec![(-2).into()]]),
                BivariatePolynomial::new(vec![vec![q(-8, 5), (-2).into()]]),
            ],
            polynomial(&[&[-2]]),
        ))
        .unwrap();
    assert!(
        midpoint
            .coincides_with(&translate(&center, q(3, 5), q(4, 5)))
            .unwrap()
    );
    assert_eq!(
        midpoint
            .affine_form((-4).into(), 3.into(), 0.into())
            .compare(&center.affine_form((-4).into(), 3.into(), 0.into()))
            .unwrap(),
        Ordering::Equal
    );
    let path = circle_path();
    let CurvePointLocations2::Locations(locations) =
        path.curves()[0].point_locations(&midpoint).unwrap()
    else {
        panic!("one exact midpoint")
    };
    assert_eq!(locations.len(), 1);
    let guard = polynomial(&[&[-2, 0, 0, 0, 0, 1], &[1]]);
    assert!(matches!(
        center.rational_image(&RationalMap2::new([guard.clone(), guard.clone()], guard)),
        Err(hypercurve::ExactCurveError::Invalid {
            cause: hypercurve::CurveError::ZeroRationalPointDenominator,
            ..
        })
    ));
}

/// Checks actual zero-budget exhaustion, bounded retry and certified strict/approximate/strict queries.
#[test]
fn correlated_circle_queries_retry_after_counted_exhaustion_without_policy_upgrade() {
    let path = circle_path();
    let midpoint = translate(&center(), q(3, 5), q(4, 5));
    let query = || path.curves()[0].point_locations(&midpoint);
    for _ in 0..2 {
        let denied =
            hypersolve::work_budget::with_budget(hypersolve::work_budget::WorkBudget::ZERO, query);
        let reached = denied.result.unwrap_err();
        assert_eq!((reached.limit(), reached.used()), (0, 0));
        assert!(reached.requested() > 0);
        let retry = hypersolve::work_budget::with_budget(
            hypersolve::work_budget::WorkBudget {
                refinements: 512,
                promotions: 0,
            },
            query,
        );
        let CurvePointLocations2::Locations(locations) = retry.result.unwrap().unwrap() else {
            panic!("one midpoint after retry")
        };
        assert_eq!(locations.len(), 1);
        assert!(retry.usage.refinements <= 512);
        assert_eq!(retry.usage.promotions, 0);
    }
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
        hypercurve::PredicatePolicy::STRICT,
    ] {
        let outcome = hypercurve::evaluate_under(policy, || {
            let CurvePointLocations2::Locations(locations) = query().unwrap() else {
                panic!("one exact midpoint")
            };
            assert_eq!(locations.len(), 1);
        });
        assert_eq!(outcome.certainty(), hypercurve::CurveCertainty::Certified);
    }
}

/// Proves the squared radius of the image at u = β, recovers its cut and archives the reversed split.
#[test]
fn nonconstant_angular_point_reenters_selected_circle() {
    let center = center();
    // u=beta in the rational half-circle chart, D=1-2u+2u^2.
    // N=(-4/5,3/5), T=(3/5,4/5), n=(1-2u)/D,
    // b=2u(1-u)/D, so P=C+nN+bT is independently on the unit circle.
    let point = center
        .rational_image(&RationalMap2::new(
            [
                BivariatePolynomial::new(vec![
                    vec![q(-4, 5)],
                    vec![q(19, 5)],
                    vec![q(-16, 5)],
                    vec![2.into()],
                ]),
                BivariatePolynomial::new(vec![
                    vec![q(3, 5), 1.into()],
                    vec![q(2, 5), (-2).into()],
                    vec![q(-8, 5), 2.into()],
                ]),
            ],
            polynomial(&[&[1], &[-2], &[2]]),
        ))
        .unwrap();
    assert!(point.coordinates().is_none());
    let coordinate = |p: &CurvePoint2, axis| {
        p.rational_form(
            if axis == 0 {
                polynomial(&[&[0], &[1]])
            } else {
                polynomial(&[&[0, 1]])
            },
            polynomial(&[&[1]]),
        )
        .unwrap()
    };
    let dx = coordinate(&point, 0)
        .subtract(&coordinate(&center, 0))
        .unwrap();
    let dy = coordinate(&point, 1)
        .subtract(&coordinate(&center, 1))
        .unwrap();
    assert_eq!(
        dx.multiply(&dx)
            .unwrap()
            .add(&dy.multiply(&dy).unwrap())
            .unwrap()
            .compare_to_real(&Real::one())
            .unwrap(),
        Ordering::Equal
    );
    let path = circle_path();
    let curve = &path.curves()[0];
    let CurvePointLocations2::Locations(locations) = curve.point_locations(&point).unwrap() else {
        panic!("one selected algebraic angular point")
    };
    assert_eq!(locations.len(), 1);
    let parameter = locations[0].parameter().unwrap();
    assert!(
        curve
            .point_at(&parameter)
            .unwrap()
            .coincides_with(&point)
            .unwrap()
    );
    let (first, second) = curve.split_at(parameter).unwrap();
    let reversed = hypercurve::CurvePath2::try_new(vec![
        second.reversed().unwrap(),
        first.reversed().unwrap(),
    ])
    .unwrap();
    let svg = export_svg_document(&SvgGeometry2::new(
        CurveRegion2::empty(),
        vec![],
        vec![reversed],
    ))
    .unwrap();
    assert_eq!(
        export_svg_document(&import_svg_document(&svg).unwrap()).unwrap(),
        svg
    );
}

/// Maps the selected center to the oblique circle chart at u = scale·β + shift,
/// preserving the shared denominator and both coordinates in the same field.
fn algebraic_angular_point(radius: i32, clockwise: bool, scale: Real, shift: Real) -> CurvePoint2 {
    use hypersolve::bivariate_arithmetic::{
        bivariate_add, bivariate_multiply, bivariate_scale, bivariate_subtract,
    };
    let u = BivariatePolynomial::new(vec![vec![shift], vec![scale]]);
    let twice = bivariate_scale(u.clone(), &Real::from(2));
    let square = bivariate_scale(bivariate_multiply(&u, &u), &Real::from(2));
    let normal = bivariate_subtract(&polynomial(&[&[1]]), &twice);
    let tangent = bivariate_subtract(&twice, &square);
    let denominator = bivariate_add(&normal, &square);
    let direction = if clockwise { radius } else { -radius };
    let x = bivariate_add(
        &bivariate_multiply(&polynomial(&[&[0], &[1]]), &denominator),
        &bivariate_add(
            &bivariate_scale(normal.clone(), &q(-4 * radius, 5)),
            &bivariate_scale(tangent.clone(), &q(3 * direction, 5)),
        ),
    );
    let y = bivariate_add(
        &bivariate_multiply(&polynomial(&[&[0, 1]]), &denominator),
        &bivariate_add(
            &bivariate_scale(normal, &q(3 * radius, 5)),
            &bivariate_scale(tangent, &q(4 * direction, 5)),
        ),
    );
    center()
        .rational_image(&RationalMap2::new([x, y], denominator))
        .unwrap()
}

/// Requires exactly one finite location and returns its parameter for evaluation or subdivision.
fn unique_parameter_at(
    curve: &hypercurve::Curve2,
    point: &CurvePoint2,
) -> hypercurve::CurveParameter2 {
    let CurvePointLocations2::Locations(locations) = curve.point_locations(point).unwrap() else {
        panic!("one selected angular location")
    };
    assert_eq!(locations.len(), 1);
    locations[0].parameter().unwrap()
}

/// Encodes one retained path as native SVG alongside an empty filled region.
fn encode_path(path: hypercurve::CurvePath2) -> String {
    export_svg_document(&SvgGeometry2::new(
        CurveRegion2::empty(),
        vec![],
        vec![path],
    ))
    .unwrap()
}

/// Orders cuts at β and β ± 2⁻⁸⁰, restricts to the outer cuts and replays the reversed split.
#[test]
fn selected_circle_points_order_independent_definitions_and_nearby_cuts() {
    let path = circle_path();
    let curve = &path.curves()[0];
    let delta = (Real::one() / Real::from(1_u128 << 80)).unwrap();
    let points = [-delta.clone(), Real::zero(), delta]
        .map(|shift| algebraic_angular_point(1, true, Real::one(), shift));
    let parameters = points
        .each_ref()
        .map(|point| unique_parameter_at(curve, point));
    for index in 0..2 {
        assert_eq!(
            parameters[index].compare(&parameters[index + 1]).unwrap(),
            Ordering::Less
        );
        assert_eq!(
            parameters[index + 1].compare(&parameters[index]).unwrap(),
            Ordering::Greater
        );
        assert!(!points[index].coincides_with(&points[index + 1]).unwrap());
    }
    let independent = algebraic_angular_point(1, true, Real::one(), Real::zero());
    assert!(independent.coordinates().is_none());
    assert_eq!(
        parameters[1]
            .compare(&unique_parameter_at(curve, &independent))
            .unwrap(),
        Ordering::Equal
    );
    let range =
        hypercurve::CurveParameterRange2::try_new(parameters[0].clone(), parameters[2].clone())
            .unwrap();
    let restricted = curve.restrict_source(range).unwrap();
    assert!(restricted.start().coincides_with(&points[0]).unwrap());
    assert!(restricted.end().coincides_with(&points[2]).unwrap());
    let middle = unique_parameter_at(&restricted, &points[1]);
    let (left, right) = restricted.split_at(middle).unwrap();
    let reversed =
        hypercurve::CurvePath2::try_new(vec![right.reversed().unwrap(), left.reversed().unwrap()])
            .unwrap();
    let svg = encode_path(reversed);
    let replay = import_svg_document(&svg).unwrap();
    assert!(
        replay.paths()[0]
            .start()
            .coincides_with(&points[2])
            .unwrap()
    );
    assert!(replay.paths()[0].end().coincides_with(&points[0]).unwrap());
    assert_eq!(encode_path(replay.paths()[0].clone()), svg);
}

/// Checks both signed radii and turns through algebraic scaling and reflection, including excluded points.
#[test]
fn selected_circle_points_keep_signed_halves_and_similarity_transport() {
    for radius in [-1, 1] {
        for clockwise in [false, true] {
            let path = circle_path_in_frame(radius, clockwise);
            let point = algebraic_angular_point(radius, clockwise, q(1, 2), q(1, 4));
            let opposite = algebraic_angular_point(-radius, clockwise, q(1, 2), q(1, 4));
            let curve = &path.curves()[0];
            let parameter = unique_parameter_at(curve, &point);
            assert!(
                curve
                    .point_at(&parameter)
                    .unwrap()
                    .coincides_with(&point)
                    .unwrap()
            );
            let near = translate(
                &point,
                (Real::one() / Real::from(1_u128 << 80)).unwrap(),
                Real::zero(),
            );
            for excluded in [opposite, near] {
                let CurvePointLocations2::Locations(locations) =
                    curve.point_locations(&excluded).unwrap()
                else {
                    panic!("finite excluded point")
                };
                assert!(locations.is_empty());
            }
            let (first, second) = curve.split_at(parameter).unwrap();
            let split = hypercurve::CurvePath2::try_new(vec![first, second]).unwrap();
            let root = Real::from(2).sqrt().unwrap();
            for transform in [
                hypercurve::Similarity2::try_from_real_affine(
                    root.clone(),
                    -root.clone(),
                    root.clone(),
                    root.clone(),
                    3.into(),
                    (-2).into(),
                )
                .unwrap(),
                hypercurve::Similarity2::try_from_real_affine(
                    -root.clone(),
                    0.into(),
                    0.into(),
                    root,
                    1.into(),
                    4.into(),
                )
                .unwrap(),
            ] {
                let transformed = split.transform_similarity(&transform).unwrap();
                let expected = CurvePointDefinition2::Similarity {
                    source: point.clone(),
                    transform,
                }
                .into_point()
                .unwrap();
                let svg = encode_path(transformed);
                let replay = import_svg_document(&svg).unwrap();
                for piece in replay.paths()[0].curves() {
                    let parameter = unique_parameter_at(piece, &expected);
                    assert!(
                        piece
                            .point_at(&parameter)
                            .unwrap()
                            .coincides_with(&expected)
                            .unwrap()
                    );
                }
                assert_eq!(encode_path(replay.paths()[0].clone()), svg);
            }
        }
    }
}

/// Replays the two reversed pieces, locates the cut at β/2 and archives its two neighbors in a fresh receiver.
#[test]
fn selected_circle_points_replay_in_a_fresh_process_before_another_split() {
    let verify = |text: &str| {
        let replay = import_svg_document(text).unwrap();
        let point = algebraic_angular_point(1, true, Real::one(), Real::zero());
        assert!(
            replay.paths()[0].curves()[0]
                .end()
                .coincides_with(&point)
                .unwrap()
        );
        assert!(
            replay.paths()[0].curves()[1]
                .start()
                .coincides_with(&point)
                .unwrap()
        );
        let next = algebraic_angular_point(1, true, q(1, 2), Real::zero());
        let curve = &replay.paths()[0].curves()[1];
        let parameter = unique_parameter_at(curve, &next);
        let (first, second) = curve.split_at(parameter).unwrap();
        assert!(first.end().coincides_with(&next).unwrap());
        assert!(second.start().coincides_with(&next).unwrap());
        let next_svg = encode_path(hypercurve::CurvePath2::try_new(vec![first, second]).unwrap());
        assert_eq!(
            export_svg_document(&import_svg_document(&next_svg).unwrap()).unwrap(),
            next_svg
        );
        assert_eq!(export_svg_document(&replay).unwrap(), text);
    };
    svg_replay::in_fresh_process(
        "selected_circle_points_replay_in_a_fresh_process_before_another_split",
        || {
            let path = circle_path();
            let curve = &path.curves()[0];
            let point = algebraic_angular_point(1, true, Real::one(), Real::zero());
            let (first, second) = curve.split_at(unique_parameter_at(curve, &point)).unwrap();
            let text = encode_path(
                hypercurve::CurvePath2::try_new(vec![
                    second.reversed().unwrap(),
                    first.reversed().unwrap(),
                ])
                .unwrap(),
            );
            verify(&text);
            text
        },
        verify,
    );
}

/// Retries a zero-budget angular inversion with 4,096 refinements and checks certification across policies.
#[test]
fn selected_circle_point_queries_retry_without_promoting_requested_policy() {
    let path = circle_path();
    let point = algebraic_angular_point(1, true, Real::one(), Real::zero());
    let query = || path.curves()[0].point_locations(&point);
    for _ in 0..2 {
        let denied =
            hypersolve::work_budget::with_budget(hypersolve::work_budget::WorkBudget::ZERO, query);
        let reached = denied.result.unwrap_err();
        assert_eq!((reached.limit(), reached.used()), (0, 0));
        assert!(reached.requested() > 0);
        let retry = hypersolve::work_budget::with_budget(
            hypersolve::work_budget::WorkBudget {
                refinements: 4096,
                promotions: 0,
            },
            query,
        );
        let CurvePointLocations2::Locations(locations) = retry.result.unwrap().unwrap() else {
            panic!("one point after retry")
        };
        assert_eq!(locations.len(), 1);
        assert_eq!(retry.usage.promotions, 0);
    }
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
        hypercurve::PredicatePolicy::STRICT,
    ] {
        let outcome = hypercurve::evaluate_under(policy, || {
            let parameter = unique_parameter_at(&path.curves()[0], &point);
            let (first, second) = path.curves()[0].split_at(parameter).unwrap();
            let text = encode_path(hypercurve::CurvePath2::try_new(vec![first, second]).unwrap());
            assert_eq!(
                export_svg_document(&import_svg_document(&text).unwrap()).unwrap(),
                text
            );
        });
        assert_eq!(outcome.certainty(), hypercurve::CurveCertainty::Certified);
    }
}

/// Compares the first derivative at β with independently differentiated joint Cartesian coordinates.
#[test]
fn selected_circle_point_derivative_keeps_joint_field_and_exact_magnitude() {
    use hypersolve::bivariate_arithmetic::bivariate_multiply;
    let path = circle_path();
    let curve = &path.curves()[0];
    let point = algebraic_angular_point(1, true, Real::one(), Real::zero());
    let parameter = unique_parameter_at(curve, &point);
    let denominator = polynomial(&[&[1], &[-2], &[2]]);
    // Differentiate the rational circle chart while holding its center fixed.
    // n'=-4u(1-u)/D^2, b'=2(1-2u)/D^2, N=(-4/5,3/5), T=(3/5,4/5).
    let expected = center()
        .rational_image(&RationalMap2::new(
            [
                BivariatePolynomial::new(vec![vec![q(6, 5)], vec![q(4, 5)], vec![q(-16, 5)]]),
                BivariatePolynomial::new(vec![vec![q(8, 5)], vec![q(-28, 5)], vec![q(12, 5)]]),
            ],
            bivariate_multiply(&denominator, &denominator),
        ))
        .unwrap();
    let derivative = curve.derivative_at(&parameter).unwrap();
    assert!(
        derivative
            .coordinate_image()
            .unwrap()
            .coincides_with(&expected)
            .unwrap()
    );
}

/// Evaluates the kth derivative of the unit chart from its complex quotient,
/// keeping the center fixed and applying the signed oblique frame. For k ≥ 1,
/// `z^(k) = 2i k! (1+i)^(k−1) / (1−(1+i)u)^(k+1)`.
/// Rationalization gives a point map independent of the production recurrence.
fn circle_derivative_expectation(
    order: usize,
    radius: i32,
    clockwise: bool,
    scale: Real,
    shift: Real,
) -> RationalMap2 {
    use hypersolve::bivariate_arithmetic::{
        bivariate_add as add, bivariate_multiply as mul, bivariate_scale as times,
        bivariate_subtract as sub,
    };
    let u = BivariatePolynomial::new(vec![vec![shift], vec![scale]]);
    let a = sub(&polynomial(&[&[1]]), &u);
    let d = add(&mul(&a, &a), &mul(&u, &u));
    let complex_product = |left: &[BivariatePolynomial; 2], right: &[BivariatePolynomial; 2]| {
        [
            sub(&mul(&left[0], &right[0]), &mul(&left[1], &right[1])),
            add(&mul(&left[0], &right[1]), &mul(&left[1], &right[0])),
        ]
    };
    let mut constant = [polynomial(&[&[0]]), polynomial(&[&[2]])];
    for k in 1..=order {
        if k > 1 {
            constant = complex_product(&constant, &[polynomial(&[&[1]]), polynomial(&[&[1]])]);
        }
        constant = constant.map(|value| times(value, &Real::from(u128::try_from(k).unwrap())));
    }
    let mut numerator = constant;
    let mut denominator = polynomial(&[&[1]]);
    for _ in 0..=order {
        numerator = complex_product(&numerator, &[a.clone(), u.clone()]);
        denominator = mul(&denominator, &d);
    }
    let direction = if clockwise { radius } else { -radius };
    RationalMap2::new(
        [
            add(
                &times(numerator[0].clone(), &q(-4 * radius, 5)),
                &times(numerator[1].clone(), &q(3 * direction, 5)),
            ),
            add(
                &times(numerator[0].clone(), &q(3 * radius, 5)),
                &times(numerator[1].clone(), &q(4 * direction, 5)),
            ),
        ],
        denominator,
    )
}

/// Checks three orders at selected cuts against a complex quotient and replays each vector definition.
#[test]
fn selected_circle_derivatives_match_independent_complex_formula() {
    for (radius, clockwise) in [(1, true), (-2, false)] {
        let path = circle_path_in_frame(radius, clockwise);
        let point = algebraic_angular_point(radius, clockwise, q(1, 2), q(1, 4));
        let parameter = unique_parameter_at(&path.curves()[0], &point);
        let derivatives = path.curves()[0].derivatives_at(&parameter, 3).unwrap();
        assert_eq!(derivatives.len(), 3);
        for (index, derivative) in derivatives.iter().enumerate() {
            let expected = center()
                .rational_image(&circle_derivative_expectation(
                    index + 1,
                    radius,
                    clockwise,
                    q(1, 2),
                    q(1, 4),
                ))
                .unwrap();
            let image = derivative.coordinate_image().unwrap();
            assert!(image.coordinates().is_none());
            assert!(
                image.coincides_with(&expected).unwrap(),
                "order {}",
                index + 1
            );
            let replay = image.definition().unwrap().into_point().unwrap();
            assert!(replay.coincides_with(&expected).unwrap());
        }
    }
}

/// Checks eight derivative orders at both endpoints and the midpoint, plus zero order and invalid parameters.
#[test]
fn selected_circle_scalar_derivatives_keep_chart_endpoints_and_orders() {
    for radius in [-2, 1] {
        for clockwise in [false, true] {
            let path = circle_path_in_frame(radius, clockwise);
            let curve = &path.curves()[0];
            for value in [Real::zero(), q(1, 2), Real::one()] {
                let parameter = hypercurve::CurveParameter2::from(value.clone());
                let derivatives = curve.derivatives_at(&parameter, 8).unwrap();
                assert_eq!(derivatives.len(), 8);
                for (index, derivative) in derivatives.iter().enumerate() {
                    let source: CurvePoint2 =
                        hypercurve::Point2::new(value.clone(), Real::zero()).into();
                    let expected = source
                        .rational_image(&circle_derivative_expectation(
                            index + 1,
                            radius,
                            clockwise,
                            Real::one(),
                            Real::zero(),
                        ))
                        .unwrap();
                    assert!(
                        derivative
                            .coordinate_image()
                            .unwrap()
                            .coincides_with(&expected)
                            .unwrap()
                    );
                }
                assert!(curve.derivatives_at(&parameter, 0).unwrap().is_empty());
            }
            for outside in [-1, 2] {
                assert!(
                    curve
                        .derivatives_at(&Real::from(outside).into(), 0)
                        .is_err()
                );
                assert!(
                    curve
                        .derivatives_at(&Real::from(outside).into(), 3)
                        .is_err()
                );
            }
        }
    }
}

/// Checks that a cut retains its source-chart derivative through reversal and the linear part of a similarity.
#[test]
fn selected_circle_derivatives_survive_restriction_reversal_and_similarity() {
    let path = circle_path();
    let point = algebraic_angular_point(1, true, q(1, 2), q(1, 4));
    let parameter = unique_parameter_at(&path.curves()[0], &point);
    let expected = center()
        .rational_image(&circle_derivative_expectation(1, 1, true, q(1, 2), q(1, 4)))
        .unwrap();
    let (left, right) = path.curves()[0].split_at(parameter).unwrap();
    let split =
        hypercurve::CurvePath2::try_new(vec![right.reversed().unwrap(), left.reversed().unwrap()])
            .unwrap();
    // Retained ranges use the original source chart, including reversed traversal.
    for piece in split.curves() {
        let at = unique_parameter_at(piece, &point);
        assert!(
            piece
                .derivative_at(&at)
                .unwrap()
                .coordinate_image()
                .unwrap()
                .coincides_with(&expected)
                .unwrap()
        );
    }
    let root = Real::from(2).sqrt().unwrap();
    for (a, b, c, d) in [
        (root.clone(), -root.clone(), root.clone(), root.clone()),
        (-root.clone(), Real::zero(), Real::zero(), root),
    ] {
        let transform = hypercurve::Similarity2::try_from_real_affine(
            a.clone(),
            b.clone(),
            c.clone(),
            d.clone(),
            3.into(),
            (-2).into(),
        )
        .unwrap();
        let linear =
            hypercurve::Similarity2::try_from_real_affine(a, b, c, d, 0.into(), 0.into()).unwrap();
        let target = CurvePointDefinition2::Similarity {
            source: point.clone(),
            transform: transform.clone(),
        }
        .into_point()
        .unwrap();
        let expected = CurvePointDefinition2::Similarity {
            source: expected.clone(),
            transform: linear,
        }
        .into_point()
        .unwrap();
        let text = encode_path(split.transform_similarity(&transform).unwrap());
        let replay = import_svg_document(&text).unwrap();
        for piece in replay.paths()[0].curves() {
            let at = unique_parameter_at(piece, &target);
            assert!(
                piece
                    .derivative_at(&at)
                    .unwrap()
                    .coordinate_image()
                    .unwrap()
                    .coincides_with(&expected)
                    .unwrap()
            );
        }
        assert_eq!(encode_path(replay.paths()[0].clone()), text);
    }
}

/// Separates zero-charge derivative and vector queries from incidence that exhausts the zero budget.
#[test]
fn selected_circle_derivatives_retry_and_keep_requested_policy_certainty() {
    let path = circle_path();
    let point = algebraic_angular_point(1, true, Real::one(), Real::zero());
    let parameter = unique_parameter_at(&path.curves()[0], &point);
    let query = || path.curves()[0].derivative_at(&parameter);
    // This retained exact derivative needs no charged refinement or promotion.
    // Zero budget must permit it; exhaustion may only report work actually denied.
    let exact =
        hypersolve::work_budget::with_budget(hypersolve::work_budget::WorkBudget::ZERO, query);
    assert!(exact.result.unwrap().unwrap().coordinate_image().is_ok());
    assert_eq!((exact.usage.refinements, exact.usage.promotions), (0, 0));
    let compare = || query()?.compare_linear_form(&Real::one(), &Real::zero(), &Real::from(-1));
    let exact_compare =
        hypersolve::work_budget::with_budget(hypersolve::work_budget::WorkBudget::ZERO, compare);
    assert_eq!(exact_compare.result.unwrap().unwrap(), Ordering::Less);
    assert_eq!(
        (
            exact_compare.usage.refinements,
            exact_compare.usage.promotions
        ),
        (0, 0)
    );
    // The whole incidence -> derivative -> vector-query chain requires charged
    // work in incidence. Retained rational arithmetic itself has no total-work
    // bound from these counters; its successful ZERO queries above remain valid.
    let chain = || {
        let CurvePointLocations2::Locations(locations) =
            path.curves()[0].point_locations(&point)?
        else {
            panic!("one exact angular location");
        };
        assert_eq!(locations.len(), 1);
        path.curves()[0]
            .derivative_at(&locations[0].parameter().unwrap())?
            .compare_linear_form(&Real::one(), &Real::zero(), &Real::from(-1))
    };
    for _ in 0..2 {
        let denied =
            hypersolve::work_budget::with_budget(hypersolve::work_budget::WorkBudget::ZERO, chain);
        let reached = denied.result.unwrap_err();
        assert_eq!((reached.limit(), reached.used()), (0, 0));
        assert!(reached.requested() > 0);
        let retry = hypersolve::work_budget::with_budget(
            hypersolve::work_budget::WorkBudget {
                refinements: 4096,
                promotions: 0,
            },
            chain,
        );
        assert_eq!(retry.result.unwrap().unwrap(), Ordering::Less);
        assert_eq!(retry.usage.promotions, 0);
    }
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
        hypercurve::PredicatePolicy::STRICT,
    ] {
        let outcome = hypercurve::evaluate_under(policy, || {
            let vector = query().unwrap();
            assert!(
                vector
                    .coordinate_image()
                    .unwrap()
                    .definition()
                    .unwrap()
                    .into_point()
                    .is_ok()
            );
        });
        assert_eq!(outcome.certainty(), hypercurve::CurveCertainty::Certified);
    }
}

/// Requires unrepresentable output length to report an evaluation blocker attributed to the circular arc.
#[test]
fn selected_circle_derivative_size_guard() {
    let path = circle_path();
    let curve = &path.curves()[0];
    assert_eq!(curve.family(), hypercurve::CurveFamily2::CircularArc);
    let error = curve
        .derivatives_at(&Real::zero().into(), usize::MAX)
        .unwrap_err();
    assert_eq!(error.operation(), hypercurve::CurveOperation2::Evaluation);
    assert_eq!(error.family(), Some(curve.family()));
    assert!(matches!(
        error,
        hypercurve::ExactCurveError::Blocked(blocker)
            if blocker.reason() == hypercurve::UncertaintyReason::StorageUnavailable
    ));
}

/// Uses a derivative as a line endpoint, checks it in a fresh receiver and splits the reloaded line.
#[test]
fn selected_circle_derivative_points_replay_before_another_exact_split() {
    let verify = |text: &str| {
        let replay = import_svg_document(text).unwrap();
        let expected = center()
            .rational_image(&circle_derivative_expectation(
                1,
                1,
                true,
                Real::one(),
                Real::zero(),
            ))
            .unwrap();
        let line = &replay.paths()[0].curves()[0];
        assert!(line.start().coincides_with(&expected).unwrap());
        assert!(
            line.end()
                .coincides_with(&translate(&expected, Real::one(), Real::zero()))
                .unwrap()
        );
        let midpoint = translate(&expected, q(1, 2), Real::zero());
        let at = unique_parameter_at(line, &midpoint);
        let (first, second) = line.split_at(at).unwrap();
        assert!(first.end().coincides_with(&midpoint).unwrap());
        assert!(second.start().coincides_with(&midpoint).unwrap());
        let next = encode_path(hypercurve::CurvePath2::try_new(vec![first, second]).unwrap());
        assert_eq!(
            export_svg_document(&import_svg_document(&next).unwrap()).unwrap(),
            next
        );
        assert_eq!(export_svg_document(&replay).unwrap(), text);
    };
    svg_replay::in_fresh_process(
        "selected_circle_derivative_points_replay_before_another_exact_split",
        || {
            let path = circle_path();
            let point = algebraic_angular_point(1, true, Real::one(), Real::zero());
            let parameter = unique_parameter_at(&path.curves()[0], &point);
            let vector = path.curves()[0]
                .derivative_at(&parameter)
                .unwrap()
                .coordinate_image()
                .unwrap();
            let line = hypercurve::Curve2::try_line(
                vector.clone(),
                translate(&vector, Real::one(), Real::zero()),
            )
            .unwrap();
            let text = encode_path(hypercurve::CurvePath2::try_new(vec![line]).unwrap());
            verify(&text);
            text
        },
        verify,
    );
}

/// Builds a line whose selected endpoint lies beyond a pole inside the initial base isolator.
fn rational_point_line_across_coarse_pole() -> hypercurve::CurvePath2 {
    // The selected beta lies above 4/5, but its authored isolator [3/4,1]
    // contains that pole. Refining the retained selection is sufficient;
    // the exact point itself has a nonzero original denominator.
    let start = center()
        .rational_image(&RationalMap2::new(
            [polynomial(&[&[1]]), polynomial(&[&[0, 1]])],
            BivariatePolynomial::new(vec![vec![q(-4, 5)], vec![1.into()]]),
        ))
        .unwrap();
    let end = translate(&start, Real::one(), Real::zero());
    hypercurve::CurvePath2::try_new(vec![hypercurve::Curve2::try_line(start, end).unwrap()])
        .unwrap()
}

/// Confirms the refined enclosure contains both actual endpoints on both axes and survives path replay.
#[test]
fn retained_rational_point_bounds_refine_original_pole_guards() {
    let path = rational_point_line_across_coarse_pole();
    let bounds = path.bounds().unwrap();
    let line = &path.curves()[0];
    for point in [line.start(), line.end()] {
        for (a, b, lo, hi) in [
            (Real::one(), Real::zero(), bounds.min_x(), bounds.max_x()),
            (Real::zero(), Real::one(), bounds.min_y(), bounds.max_y()),
        ] {
            let value = point.affine_form(a, b, Real::zero());
            assert_ne!(value.compare_to_real(lo).unwrap(), Ordering::Less);
            assert_ne!(value.compare_to_real(hi).unwrap(), Ordering::Greater);
        }
    }
    let text = encode_path(path);
    assert_eq!(
        export_svg_document(&import_svg_document(&text).unwrap()).unwrap(),
        text
    );
}

/// Requires a cold zero-budget failure, a successful bounded retry and a subsequent zero-charge cached box.
#[test]
fn retained_point_bounds_retry_after_actual_exhaustion_without_cached_failure() {
    for _ in 0..2 {
        let path = rational_point_line_across_coarse_pole();
        let query = || path.bounds().cloned();
        let denied =
            hypersolve::work_budget::with_budget(hypersolve::work_budget::WorkBudget::ZERO, || {
                let result = query();
                assert!(matches!(
                    &result,
                    Err(hypercurve::ExactCurveError::Blocked(blocker))
                        if blocker.reason() == hypercurve::UncertaintyReason::BudgetExhausted
                ));
                result
            });
        let reached = denied.result.unwrap_err();
        assert_eq!((reached.limit(), reached.used()), (0, 0));
        assert!(reached.requested() > 0);
        let retry = hypersolve::work_budget::with_budget(
            hypersolve::work_budget::WorkBudget {
                refinements: 4096,
                promotions: 0,
            },
            query,
        );
        let bounds = retry.result.unwrap().unwrap();
        assert_eq!(retry.usage.promotions, 0);
        let warm =
            hypersolve::work_budget::with_budget(hypersolve::work_budget::WorkBudget::ZERO, query);
        assert_eq!(warm.result.unwrap().unwrap(), bounds);
        assert_eq!((warm.usage.refinements, warm.usage.promotions), (0, 0));
    }
}

/// Builds the same oblique image twice by composing two inverse translations on one copy.
fn independently_rebuilt_equal_point_pair() -> (CurvePoint2, CurvePoint2) {
    let first = center()
        .rational_image(&RationalMap2::new(
            [polynomial(&[&[0, 1], &[1]]), polynomial(&[&[0, -1], &[1]])],
            polynomial(&[&[1]]),
        ))
        .unwrap();
    let second = translate(
        &translate(&first, Real::one(), -Real::one()),
        -Real::one(),
        Real::one(),
    );
    (first, second)
}

/// Checks both coordinate projections of equal joint images with zero charged refinements or promotions.
#[test]
fn shared_field_linear_identity_zero_work_control() {
    let (first, second) = independently_rebuilt_equal_point_pair();
    for (a, b) in [(Real::one(), Real::zero()), (Real::zero(), Real::one())] {
        let result =
            hypersolve::work_budget::with_budget(hypersolve::work_budget::WorkBudget::ZERO, || {
                first
                    .affine_form(a.clone(), b.clone(), Real::zero())
                    .compare(&second.affine_form(a, b, Real::zero()))
            });
        assert_eq!(result.result.unwrap().unwrap(), Ordering::Equal);
        assert_eq!((result.usage.refinements, result.usage.promotions), (0, 0));
    }
}

/// Checks exact coordinate order for equal images and opposite 2⁻⁸⁰ shifts under zero charged work.
#[test]
fn shared_field_coordinate_order_avoids_independent_projection() {
    let (first, second) = independently_rebuilt_equal_point_pair();
    for axis in [hypercurve::Axis2::X, hypercurve::Axis2::Y] {
        let result =
            hypersolve::work_budget::with_budget(hypersolve::work_budget::WorkBudget::ZERO, || {
                first.compare_coordinate(&second, axis)
            });
        assert_eq!(result.result.unwrap().unwrap(), Ordering::Equal);
        assert_eq!((result.usage.refinements, result.usage.promotions), (0, 0));
    }
    let mut epsilon = Real::one();
    for _ in 0..80 {
        epsilon = (epsilon / Real::from(2)).unwrap();
    }
    let near = translate(&second, epsilon.clone(), -epsilon);
    for (axis, expected) in [
        (hypercurve::Axis2::X, Ordering::Less),
        (hypercurve::Axis2::Y, Ordering::Greater),
    ] {
        let result =
            hypersolve::work_budget::with_budget(hypersolve::work_budget::WorkBudget::ZERO, || {
                first.compare_coordinate(&near, axis)
            });
        assert_eq!(result.result.unwrap().unwrap(), expected);
        assert_eq!((result.usage.refinements, result.usage.promotions), (0, 0));
    }
}

/// Shares β across distinct fifth roots and checks their unequal ordinates before and after translation.
#[test]
fn coordinate_order_keeps_distinct_selected_fiber_fallback() {
    let first = center();
    let CurvePointDefinition2::PolynomialFiber {
        parameter, root, ..
    } = first.definition().unwrap()
    else {
        panic!("original selected fiber");
    };
    let second = CurvePointDefinition2::PolynomialFiber {
        equation: polynomial(&[&[-3, 0, 0, 0, 0, 1], &[1]]),
        parameter,
        root,
    }
    .into_point()
    .unwrap();
    // The same beta is shared; gamma_2^5-gamma_1^5=1 and both are positive.
    // These are distinct fibers, so a common-point source cannot be assumed.
    for (a, b) in [
        (first.clone(), second.clone()),
        (
            translate(&first, Real::one(), -Real::one()),
            translate(&second, Real::one(), -Real::one()),
        ),
    ] {
        assert_eq!(
            a.compare_coordinate(&b, hypercurve::Axis2::X).unwrap(),
            Ordering::Equal
        );
        assert_eq!(
            a.compare_coordinate(&b, hypercurve::Axis2::Y).unwrap(),
            Ordering::Less
        );
        assert_eq!(
            b.compare_coordinate(&a, hypercurve::Axis2::Y).unwrap(),
            Ordering::Greater
        );
        assert!(!a.coincides_with(&b).unwrap());
    }
}

/// Closes a split half with its complement and checks exact set recovery after round expansion and contraction.
#[test]
fn selected_circle_cuts_enter_region_and_repeated_round_offsets() {
    use hypercurve::{BooleanOp, CurvePath2, FillRule, OffsetCornerStyle2, RegionPointLocation};
    let path = circle_path();
    let point = algebraic_angular_point(1, true, Real::one(), Real::zero());
    let curve = &path.curves()[0];
    let (first, second) = curve.split_at(unique_parameter_at(curve, &point)).unwrap();
    let complement = circle_path_in_frame(1, false);
    let full = CurvePath2::try_new(vec![
        first,
        second,
        complement.curves()[0].reversed().unwrap(),
    ])
    .unwrap();
    let text = encode_path(full);
    let replay = import_svg_document(&text).unwrap();
    let region = CurveRegion2::try_from_boundary_paths(replay.paths(), FillRule::NonZero).unwrap();
    assert_eq!(region.loop_role_counts().unwrap(), (1, 0));
    assert_eq!(
        region.classify_point(&center()).unwrap(),
        RegionPointLocation::Inside
    );
    assert_eq!(
        region.classify_point(&point).unwrap(),
        RegionPointLocation::Boundary
    );
    let union = region
        .boolean_region(&CurveRegion2::empty(), BooleanOp::Union)
        .unwrap();
    let grown = union.offset(q(1, 4), &OffsetCornerStyle2::Round).unwrap();
    assert_eq!(
        grown
            .classify_point(&translate(&center(), q(3, 4), 1.into()))
            .unwrap(),
        RegionPointLocation::Boundary
    );
    let restored = grown.offset(q(-1, 4), &OffsetCornerStyle2::Round).unwrap();
    assert!(
        restored
            .boolean_region(&region, BooleanOp::Xor)
            .unwrap()
            .is_empty()
    );
    assert_eq!(
        restored.classify_point(&point).unwrap(),
        RegionPointLocation::Boundary
    );
}

/// Joins two complementary chart halves at their diameter endpoints with consistent traversal.
fn selected_full_circle(radius: i32, clockwise: bool) -> hypercurve::CurvePath2 {
    let first = circle_path_in_frame(radius, clockwise);
    let second = circle_path_in_frame(radius, !clockwise);
    hypercurve::CurvePath2::try_new(vec![
        first.curves()[0].clone(),
        second.curves()[0].reversed().unwrap(),
    ])
    .unwrap()
}

/// Checks reversal and the fill-rule consequences of doubled and oppositely oriented circle boundaries.
#[test]
fn selected_circle_regions_preserve_winding_multiplicity_and_reversal() {
    use hypercurve::{BooleanOp, FillRule, RegionPointLocation};
    let path = selected_full_circle(1, true);
    let reverse = path.reversed().unwrap();
    let region =
        CurveRegion2::try_from_boundary_paths(std::slice::from_ref(&path), FillRule::NonZero)
            .unwrap();
    let reversed =
        CurveRegion2::try_from_boundary_paths(std::slice::from_ref(&reverse), FillRule::NonZero)
            .unwrap();
    assert_eq!(region.loop_role_counts().unwrap(), (1, 0));
    assert!(
        region
            .boolean_region(&reversed, BooleanOp::Xor)
            .unwrap()
            .is_empty()
    );
    for rule in [FillRule::NonZero, FillRule::EvenOdd] {
        let doubled =
            CurveRegion2::try_from_boundary_paths(&[path.clone(), path.clone()], rule).unwrap();
        assert_eq!(doubled.is_empty(), rule == FillRule::EvenOdd);
        let canceled =
            CurveRegion2::try_from_boundary_paths(&[path.clone(), reverse.clone()], rule).unwrap();
        assert!(canceled.is_empty());
    }
    for (x, y, location) in [
        (q(0, 1), q(0, 1), RegionPointLocation::Inside),
        (q(3, 5), q(4, 5), RegionPointLocation::Boundary),
        (q(6, 5), q(8, 5), RegionPointLocation::Outside),
    ] {
        assert_eq!(
            region.classify_point(&translate(&center(), x, y)).unwrap(),
            location
        );
    }
}

/// Checks the two concentric boundaries and the material between radii one and two.
#[test]
fn selected_circle_regions_preserve_nested_hole_ownership() {
    use hypercurve::{FillRule, RegionPointLocation};
    let outer = selected_full_circle(2, true);
    let inner = selected_full_circle(1, false);
    let annulus =
        CurveRegion2::try_from_boundary_paths(&[outer, inner], FillRule::NonZero).unwrap();
    assert_eq!(annulus.loop_role_counts().unwrap(), (1, 1));
    for (x, location) in [
        (q(0, 1), RegionPointLocation::Outside),
        (q(1, 1), RegionPointLocation::Boundary),
        (q(3, 2), RegionPointLocation::Inside),
        (q(2, 1), RegionPointLocation::Boundary),
        (q(3, 1), RegionPointLocation::Outside),
    ] {
        assert_eq!(
            annulus
                .classify_point(&translate(&center(), x, Real::zero()))
                .unwrap(),
            location
        );
    }
}

/// Checks the two unit disks and the gap between their centers separated by five.
#[test]
fn selected_circle_regions_preserve_disconnected_components() {
    use hypercurve::{FillRule, RegionPointLocation, Similarity2};
    let first = selected_full_circle(1, true);
    let transform = Similarity2::try_from_real_affine(
        1.into(),
        0.into(),
        0.into(),
        1.into(),
        5.into(),
        0.into(),
    )
    .unwrap();
    let second = first.transform_similarity(&transform).unwrap();
    let region =
        CurveRegion2::try_from_boundary_paths(&[first, second], FillRule::NonZero).unwrap();
    assert_eq!(region.loop_role_counts().unwrap(), (2, 0));
    for (x, location) in [
        (q(0, 1), RegionPointLocation::Inside),
        (q(1, 1), RegionPointLocation::Boundary),
        (q(5, 2), RegionPointLocation::Outside),
        (q(4, 1), RegionPointLocation::Boundary),
        (q(5, 1), RegionPointLocation::Inside),
    ] {
        assert_eq!(
            region
                .classify_point(&translate(&center(), x, Real::zero()))
                .unwrap(),
            location
        );
    }
}

/// Closes an oblique semicircle with its diameter and checks both material sides and boundary features.
#[test]
fn selected_circle_regions_consume_mixed_line_and_circle_boundaries() {
    use hypercurve::{Curve2, CurvePath2, FillRule, RegionPointLocation};
    let half = circle_path();
    let curve = half.curves()[0].clone();
    let diameter = Curve2::try_line(curve.end(), curve.start()).unwrap();
    let path = CurvePath2::try_new(vec![curve, diameter]).unwrap();
    let region = CurveRegion2::try_from_boundary_paths(&[path], FillRule::NonZero).unwrap();
    assert_eq!(region.loop_role_counts().unwrap(), (1, 0));
    // This chart traverses clockwise from N=(-4/5,3/5) through T=(3/5,4/5).
    for (x, y, location) in [
        (q(3, 10), q(2, 5), RegionPointLocation::Inside),
        (q(-3, 10), q(-2, 5), RegionPointLocation::Outside),
        (q(0, 1), q(0, 1), RegionPointLocation::Boundary),
        (q(3, 5), q(4, 5), RegionPointLocation::Boundary),
    ] {
        assert_eq!(
            region.classify_point(&translate(&center(), x, y)).unwrap(),
            location
        );
    }
}

/// Requires the finite diameter to meet the selected half in two isolated contacts.
#[test]
fn selected_circle_diameter_retains_both_endpoint_contacts() {
    let curve = circle_path().curves()[0].clone();
    let diameter = hypercurve::Curve2::try_line(curve.end(), curve.start()).unwrap();
    let result = curve.intersect_curve(&diameter).unwrap();
    assert!(result.blockers().is_empty(), "{:?}", result.blockers());
    assert_eq!(result.contacts().len(), 2);
    assert!(result.overlaps().is_empty());
    for endpoint in [curve.start(), curve.end()] {
        let contact = contact_at(&result, &endpoint);
        assert_replayable_contact_on_both_curves(&curve, &diameter, contact);
    }
}

/// Checks exact secant contacts, clipping and oriented tangent signs under independent operand reversals.
#[test]
fn selected_circle_endpoint_secants_preserve_half_domains_and_cross_signs() {
    use hypercurve::{Curve2, RealSign};
    let curve = circle_path().curves()[0].clone();
    let other = circle_path_in_frame(1, false).curves()[0].clone();
    let a = translate(&center(), q(-7, 25), q(24, 25));
    let b = translate(&center(), Real::one(), Real::zero());
    let c = translate(&center(), -Real::one(), Real::zero());
    let d = translate(&center(), q(7, 25), q(-24, 25));
    for (circle, u, point) in [
        (&curve, q(1, 4), &a),
        (&curve, q(3, 4), &b),
        (&other, q(1, 4), &c),
        (&other, q(3, 4), &d),
    ] {
        assert!(
            circle
                .point_at(&u.into())
                .unwrap()
                .coincides_with(point)
                .unwrap()
        );
    }
    let endpoints = [(&a, true), (&b, false)];
    for (start, end, expected) in [
        (&a, &b, &endpoints[..]),
        (&c, &d, &endpoints[..0]),
        (&a, &c, &endpoints[..1]),
    ] {
        let line = Curve2::try_line(start.clone(), end.clone()).unwrap();
        for reverse_circle in [false, true] {
            let circle = if reverse_circle {
                curve.reversed().unwrap()
            } else {
                curve.clone()
            };
            for reverse_line in [false, true] {
                let chord = if reverse_line {
                    line.reversed().unwrap()
                } else {
                    line.clone()
                };
                let result = circle.intersect_curve(&chord).unwrap();
                assert!(result.blockers().is_empty(), "{:?}", result.blockers());
                assert!(result.overlaps().is_empty());
                assert_eq!(result.contacts().len(), expected.len());
                for &(point, at_a) in expected {
                    let contact = contact_at(&result, point);
                    assert!(contact.is_certified_transverse());
                    let positive = (!at_a) ^ reverse_circle ^ reverse_line;
                    assert_eq!(
                        contact.tangent_cross_sign(),
                        Some(if positive {
                            RealSign::Positive
                        } else {
                            RealSign::Negative
                        })
                    );
                    assert!(
                        circle
                            .point_at(&contact.first().parameter().unwrap())
                            .unwrap()
                            .coincides_with(contact.point())
                            .unwrap()
                    );
                    assert!(
                        chord
                            .point_at(&contact.second().parameter().unwrap())
                            .unwrap()
                            .coincides_with(contact.point())
                            .unwrap()
                    );
                }
            }
        }
    }
}

/// Checks certified interior and boundary queries across strict and approximate requests.
#[test]
fn selected_circle_region_queries_preserve_policy_certainty() {
    use hypercurve::{CurveCertainty, FillRule, PredicatePolicy, RegionPointLocation};
    let path = selected_full_circle(1, true);
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let outcome = hypercurve::evaluate_under(policy, || {
            let region = CurveRegion2::try_from_boundary_paths(
                std::slice::from_ref(&path),
                FillRule::NonZero,
            )
            .unwrap();
            assert_eq!(
                region.classify_point(&center()).unwrap(),
                RegionPointLocation::Inside
            );
            assert_eq!(
                region
                    .classify_point(&translate(&center(), Real::one(), Real::zero()))
                    .unwrap(),
                RegionPointLocation::Boundary
            );
        });
        assert_eq!(outcome.certainty(), CurveCertainty::Certified);
    }
}

/// Checks the reloaded annulus in a fresh receiver through two offsets and regularized difference.
#[test]
fn selected_circle_region_replays_in_a_fresh_process_then_offsets() {
    use hypercurve::{BooleanOp, FillRule, OffsetCornerStyle2, RegionPointLocation};
    svg_replay::in_fresh_process(
        "selected_circle_region_replays_in_a_fresh_process_then_offsets",
        || {
            let region = CurveRegion2::try_from_boundary_paths(
                &[
                    selected_full_circle(2, true),
                    selected_full_circle(1, false),
                ],
                FillRule::NonZero,
            )
            .unwrap();
            let rebuilt = CurveRegion2::try_from_boundary_paths(
                &region.boundary_paths().unwrap(),
                FillRule::NonZero,
            )
            .unwrap();
            assert!(
                rebuilt
                    .boolean_region(&region, BooleanOp::Xor)
                    .unwrap()
                    .is_empty()
            );
            export_svg_document(&SvgGeometry2::new(rebuilt, Vec::new(), Vec::new())).unwrap()
        },
        |text| {
            let doc = import_svg_document(text).unwrap();
            let region = doc.region();
            assert_eq!(region.loop_role_counts().unwrap(), (1, 1));
            assert_eq!(
                region.classify_point(&center()).unwrap(),
                RegionPointLocation::Outside
            );
            assert_eq!(
                region
                    .classify_point(&translate(&center(), q(3, 2), Real::zero()))
                    .unwrap(),
                RegionPointLocation::Inside
            );
            assert_eq!(export_svg_document(&doc).unwrap(), text);
            let grown = region.offset(q(1, 4), &OffsetCornerStyle2::Round).unwrap();
            for x in [q(3, 4), q(9, 4)] {
                assert_eq!(
                    grown
                        .classify_point(&translate(&center(), x, Real::zero()))
                        .unwrap(),
                    RegionPointLocation::Boundary
                );
            }
            let restored = grown.offset(q(-1, 4), &OffsetCornerStyle2::Round).unwrap();
            assert!(
                restored
                    .boolean_region(region, BooleanOp::Xor)
                    .unwrap()
                    .is_empty()
            );
            let empty = restored
                .boolean_region(region, BooleanOp::Difference)
                .unwrap();
            assert!(empty.is_empty());
        },
    );
}

/// Exercises zero-depth rejection on both sides of the wire, then checks exact set and byte equality.
#[test]
fn selected_region_replay_depth_limit_rejects_then_retries_exactly() {
    use hypercurve::{
        BooleanOp, FillRule, SvgError, SvgOptions, export_svg_document_with_options,
        import_svg_document_with_options,
    };
    let region = CurveRegion2::try_from_boundary_paths(
        &[
            selected_full_circle(2, true),
            selected_full_circle(1, false),
        ],
        FillRule::NonZero,
    )
    .unwrap();
    let source = SvgGeometry2::new(region.clone(), vec![], vec![]);
    let text = export_svg_document(&source).unwrap();
    let options = SvgOptions {
        max_point_definition_depth: 0,
        ..SvgOptions::default()
    };
    assert!(matches!(
        export_svg_document_with_options(&source, options),
        Err(SvgError::SizeOverflow { .. })
    ));
    assert!(matches!(
        import_svg_document_with_options(&text, options),
        Err(SvgError::SizeOverflow { .. })
    ));
    let replay = import_svg_document(&text).unwrap();
    assert!(
        replay
            .region()
            .boolean_region(&region, BooleanOp::Xor)
            .unwrap()
            .is_empty()
    );
    assert_eq!(export_svg_document(&replay).unwrap(), text);
}

/// Checks concentric Boolean identities and consumes an erased disk in another offset and union.
#[test]
fn selected_circle_regions_boolean_annulus_and_empty_offsets() {
    use hypercurve::{BooleanOp, FillRule, OffsetCornerStyle2, RegionPointLocation};
    let disk = |radius| {
        CurveRegion2::try_from_boundary_paths(
            &[selected_full_circle(radius, true)],
            FillRule::NonZero,
        )
        .unwrap()
    };
    let outer = disk(2);
    let inner = disk(1);
    let annulus = outer.boolean_region(&inner, BooleanOp::Difference).unwrap();
    assert_eq!(annulus.loop_role_counts().unwrap(), (1, 1));
    for (x, location) in [
        (q(0, 1), RegionPointLocation::Outside),
        (q(1, 1), RegionPointLocation::Boundary),
        (q(3, 2), RegionPointLocation::Inside),
        (q(2, 1), RegionPointLocation::Boundary),
        (q(3, 1), RegionPointLocation::Outside),
    ] {
        assert_eq!(
            annulus
                .classify_point(&translate(&center(), x, Real::zero()))
                .unwrap(),
            location
        );
    }
    let xor = outer.boolean_region(&inner, BooleanOp::Xor).unwrap();
    assert!(
        xor.boolean_region(&annulus, BooleanOp::Xor)
            .unwrap()
            .is_empty()
    );
    assert!(
        annulus
            .boolean_region(&inner, BooleanOp::Intersection)
            .unwrap()
            .is_empty()
    );
    let union = annulus.boolean_region(&inner, BooleanOp::Union).unwrap();
    assert!(
        union
            .boolean_region(&outer, BooleanOp::Xor)
            .unwrap()
            .is_empty()
    );
    let erased = inner
        .offset((-2).into(), &OffsetCornerStyle2::Round)
        .unwrap();
    assert!(erased.is_empty());
    assert!(
        erased
            .offset(q(1, 4), &OffsetCornerStyle2::Round)
            .unwrap()
            .is_empty()
    );
    assert!(
        erased
            .boolean_region(&inner, BooleanOp::Union)
            .unwrap()
            .boolean_region(&inner, BooleanOp::Xor)
            .unwrap()
            .is_empty()
    );
}

/// Finds the unique reported contact at an independently specified exact point.
fn contact_at<'a>(
    result: &'a hypercurve::CurveIntersectionResult2,
    expected: &CurvePoint2,
) -> &'a hypercurve::CurveIntersectionContact2 {
    let mut matches = result
        .contacts()
        .iter()
        .filter(|hit| hit.point().coincides_with(expected).unwrap());
    let contact = matches.next().expect("missing expected contact");
    assert!(
        matches.next().is_none(),
        "duplicate contact at the same point"
    );
    contact
}

/// Evaluates both operand parameters and reconstructs the point definition, comparing all three exact images.
fn assert_replayable_contact_on_both_curves(
    first: &hypercurve::Curve2,
    second: &hypercurve::Curve2,
    contact: &hypercurve::CurveIntersectionContact2,
) {
    assert!(
        first
            .point_at(&contact.first().parameter().unwrap())
            .unwrap()
            .coincides_with(contact.point())
            .unwrap()
    );
    assert!(
        second
            .point_at(&contact.second().parameter().unwrap())
            .unwrap()
            .coincides_with(contact.point())
            .unwrap()
    );
    assert!(
        contact
            .point()
            .definition()
            .unwrap()
            .into_point()
            .unwrap()
            .coincides_with(contact.point())
            .unwrap()
    );
}

/// Checks both diameter contacts and their transverse signs for all radius, half and chord directions.
#[test]
fn selected_circle_one_incident_radial_chords_keep_signed_radius_and_traversal() {
    use hypercurve::{Curve2, RealSign};
    let n = translate(&center(), q(-4, 5), q(3, 5));
    let minus_n = translate(&center(), q(4, 5), q(-3, 5));
    let far = translate(&center(), q(-12, 5), q(9, 5));
    for radius in [-1, 1] {
        for clockwise in [false, true] {
            let circle = circle_path_in_frame(radius, clockwise).curves()[0].clone();
            for reverse_line in [false, true] {
                let chord = if reverse_line {
                    Curve2::try_line(minus_n.clone(), far.clone()).unwrap()
                } else {
                    Curve2::try_line(far.clone(), minus_n.clone()).unwrap()
                };
                let result = circle.intersect_curve(&chord).unwrap();
                assert!(result.blockers().is_empty(), "{:?}", result.blockers());
                assert!(result.overlaps().is_empty());
                assert_eq!(result.contacts().len(), 2);
                for (point, at_n) in [(&n, true), (&minus_n, false)] {
                    let contact = contact_at(&result, point);
                    let positive = (!at_n) ^ (!clockwise) ^ reverse_line;
                    assert!(contact.is_certified_transverse());
                    assert_eq!(
                        contact.tangent_cross_sign(),
                        Some(if positive {
                            RealSign::Positive
                        } else {
                            RealSign::Negative
                        })
                    );
                    assert_replayable_contact_on_both_curves(&circle, &chord, contact);
                }
            }
        }
    }
}

/// Distinguishes a clipped second root from a double tangent root at the same endpoint.
#[test]
fn selected_circle_one_incident_chords_clip_the_second_root_and_keep_tangency() {
    use hypercurve::{Curve2, RealSign};
    let circle = circle_path().curves()[0].clone();
    let n = translate(&center(), q(-4, 5), q(3, 5));
    // The opposite radial contact lies outside each finite chord. The last
    // chord is tangent because N dot T=0 for T=(3/5,4/5).
    for (other, tangent) in [
        (translate(&center(), q(-12, 5), q(9, 5)), false),
        (center(), false),
        (translate(&center(), q(-1, 5), q(7, 5)), true),
    ] {
        for reverse in [false, true] {
            let chord = if reverse {
                Curve2::try_line(other.clone(), n.clone()).unwrap()
            } else {
                Curve2::try_line(n.clone(), other.clone()).unwrap()
            };
            let result = circle.intersect_curve(&chord).unwrap();
            assert!(result.blockers().is_empty(), "{:?}", result.blockers());
            assert!(result.overlaps().is_empty());
            assert_eq!(result.contacts().len(), 1);
            let contact = &result.contacts()[0];
            assert!(contact.point().coincides_with(&n).unwrap());
            assert_eq!(contact.is_certified_transverse(), !tangent);
            assert_eq!(
                contact.tangent_cross_sign() == Some(RealSign::Zero),
                tangent
            );
            assert_replayable_contact_on_both_curves(&circle, &chord, contact);
        }
    }
}

/// Checks both points and cross signs of an oblique secant through independent reversals.
#[test]
fn selected_circle_one_incident_oblique_chord_retains_both_exact_contacts() {
    use hypercurve::{Curve2, RealSign};
    let circle = circle_path().curves()[0].clone();
    let a = translate(&center(), q(-7, 25), q(24, 25));
    let second = translate(&center(), Real::one(), Real::zero());
    // B=A+2(Q-A); A and Q are independently specified unit-circle points.
    let b = translate(&center(), q(57, 25), q(-24, 25));
    for reverse_circle in [false, true] {
        let circle = if reverse_circle {
            circle.reversed().unwrap()
        } else {
            circle.clone()
        };
        for reverse_line in [false, true] {
            let chord = if reverse_line {
                Curve2::try_line(b.clone(), a.clone()).unwrap()
            } else {
                Curve2::try_line(a.clone(), b.clone()).unwrap()
            };
            let result = circle.intersect_curve(&chord).unwrap();
            assert!(result.blockers().is_empty(), "{:?}", result.blockers());
            assert!(result.overlaps().is_empty());
            assert_eq!(result.contacts().len(), 2);
            for (point, at_a) in [(&a, true), (&second, false)] {
                let contact = contact_at(&result, point);
                assert!(contact.is_certified_transverse());
                let positive = (!at_a) ^ reverse_circle ^ reverse_line;
                assert_eq!(
                    contact.tangent_cross_sign(),
                    Some(if positive {
                        RealSign::Positive
                    } else {
                        RealSign::Negative
                    })
                );
                assert_replayable_contact_on_both_curves(&circle, &chord, contact);
            }
        }
    }
}

/// Retains the appropriate antipode on each half, then splits at that contact and replays it.
#[test]
fn selected_circle_one_incident_fiber_chord_keeps_correlated_second_contact() {
    use hypercurve::{Curve2, RealSign};
    let a = algebraic_angular_point(1, true, Real::one(), Real::zero());
    let b = algebraic_angular_point(-2, true, Real::one(), Real::zero());
    let opposite = algebraic_angular_point(-1, true, Real::one(), Real::zero());
    let line = Curve2::try_line(a.clone(), b).unwrap();
    // Independently constructed antipodal points lie on the two selected
    // semicircles. Each half keeps exactly its own contact.
    for clockwise in [false, true] {
        let circle = circle_path_in_frame(1, clockwise).curves()[0].clone();
        let expected = if clockwise { &a } else { &opposite };
        let result = circle.intersect_curve(&line).unwrap();
        assert!(result.blockers().is_empty(), "{:?}", result.blockers());
        assert!(result.overlaps().is_empty());
        assert_eq!(result.contacts().len(), 1);
        let contact = &result.contacts()[0];
        assert!(contact.point().coincides_with(expected).unwrap());
        assert!(contact.is_certified_transverse());
        assert_eq!(contact.tangent_cross_sign(), Some(RealSign::Negative));
        assert_replayable_contact_on_both_curves(&circle, &line, contact);
        let parameter = contact.first().parameter().unwrap();
        let (first, second) = circle.split_at(parameter).unwrap();
        let saved = encode_path(hypercurve::CurvePath2::try_new(vec![first, second]).unwrap());
        let replay = import_svg_document(&saved).unwrap();
        assert!(
            replay.paths()[0].curves()[0]
                .end()
                .coincides_with(expected)
                .unwrap()
        );
        assert_eq!(export_svg_document(&replay).unwrap(), saved);
    }
}

/// Checks endpoint correspondence and orientation of an exact overlap in both operand orders after translation.
#[test]
fn selected_field_chords_retain_partial_overlap_through_similarity_and_reversal() {
    use hypercurve::{Curve2, CurveOverlapOrientation2, Similarity2};
    let radial = |scale: i32| translate(&center(), q(-4 * scale, 5), q(3 * scale, 5));
    let first = Curve2::try_line(radial(3), radial(-1)).unwrap();
    let second = Curve2::try_line(radial(1), radial(-3)).unwrap();
    for shift in [0, 3] {
        let transform = Similarity2::try_from_real_affine(
            1.into(),
            0.into(),
            0.into(),
            1.into(),
            shift.into(),
            (-shift).into(),
        )
        .unwrap();
        let expected =
            [radial(1), radial(-1)].map(|point| translate(&point, shift.into(), (-shift).into()));
        for reverse_first in [false, true] {
            let first = first.transform_similarity(&transform).unwrap();
            let first = if reverse_first {
                first.reversed().unwrap()
            } else {
                first
            };
            for reverse_second in [false, true] {
                let second = second.transform_similarity(&transform).unwrap();
                let second = if reverse_second {
                    second.reversed().unwrap()
                } else {
                    second
                };
                for (a, b) in [(&first, &second), (&second, &first)] {
                    let result = a.intersect_curve(b).unwrap();
                    assert!(result.blockers().is_empty(), "{:?}", result.blockers());
                    assert!(result.contacts().is_empty());
                    assert_eq!(result.overlaps().len(), 1);
                    let overlap = &result.overlaps()[0];
                    assert_eq!(
                        overlap.orientation(),
                        if reverse_first ^ reverse_second {
                            CurveOverlapOrientation2::Reversed
                        } else {
                            CurveOverlapOrientation2::Same
                        }
                    );
                    assert!(overlap.includes_start() && overlap.includes_end());
                    let endpoints = [
                        (
                            overlap.first_range().start(),
                            overlap.second_range().start(),
                        ),
                        (overlap.first_range().end(), overlap.second_range().end()),
                    ];
                    let mut found = [false; 2];
                    for (pa, pb) in endpoints {
                        let point = a.point_at(pa).unwrap();
                        assert!(point.coincides_with(&b.point_at(pb).unwrap()).unwrap());
                        let index = expected
                            .iter()
                            .position(|p| point.coincides_with(p).unwrap())
                            .unwrap();
                        assert!(!found[index]);
                        found[index] = true;
                    }
                    assert_eq!(found, [true, true]);
                }
            }
        }
    }
}

/// Separates a 2⁻⁸⁰ parallel gap and a collinear gap from a transverse crossing at the selected center.
#[test]
fn selected_field_chord_sides_distinguish_near_parallel_and_transverse_supports() {
    use hypercurve::{Curve2, RealSign};
    let radial = |scale: i32| translate(&center(), q(-4 * scale, 5), q(3 * scale, 5));
    let first = Curve2::try_line(radial(3), radial(-1)).unwrap();
    let tiny = (Real::one() / Real::from(1_u128 << 80)).unwrap();
    let shifted = |point: CurvePoint2| translate(&point, &tiny * q(3, 5), &tiny * q(4, 5));
    let near = Curve2::try_line(shifted(radial(1)), shifted(radial(-3))).unwrap();
    let separate = Curve2::try_line(radial(4), radial(5)).unwrap();
    for chord in [near, separate] {
        let result = first.intersect_curve(&chord).unwrap();
        assert!(result.blockers().is_empty(), "{:?}", result.blockers());
        assert!(result.contacts().is_empty());
        assert!(result.overlaps().is_empty());
    }
    let transverse = Curve2::try_line(
        translate(&center(), q(-3, 5), q(-4, 5)),
        translate(&center(), q(3, 5), q(4, 5)),
    )
    .unwrap();
    let result = first.intersect_curve(&transverse).unwrap();
    assert!(result.blockers().is_empty(), "{:?}", result.blockers());
    assert!(result.overlaps().is_empty());
    assert_eq!(result.contacts().len(), 1);
    let contact = &result.contacts()[0];
    assert!(contact.point().coincides_with(&center()).unwrap());
    assert!(center().coincides_with(contact.point()).unwrap());
    let nearby = translate(&center(), &tiny * q(3, 5), &tiny * q(4, 5));
    assert!(!contact.point().coincides_with(&nearby).unwrap());
    assert!(!nearby.coincides_with(contact.point()).unwrap());
    assert!(contact.is_certified_transverse());
    assert_eq!(contact.tangent_cross_sign(), Some(RealSign::Positive));
    assert_replayable_contact_on_both_curves(&first, &transverse, contact);
}

/// Reaches the zero limit before certifying the antipodal contact on bounded retries under both policies.
#[test]
fn selected_circle_one_incident_contacts_retry_and_preserve_policy_receipts() {
    use hypercurve::{Curve2, CurveCertainty, PredicatePolicy};
    let circle = circle_path_in_frame(1, false).curves()[0].clone();
    let a = algebraic_angular_point(1, true, Real::one(), Real::zero());
    let b = algebraic_angular_point(-2, true, Real::one(), Real::zero());
    let opposite = algebraic_angular_point(-1, true, Real::one(), Real::zero());
    let line = Curve2::try_line(a, b).unwrap();
    let query = || circle.intersect_curve(&line);
    for _ in 0..2 {
        let denied =
            hypersolve::work_budget::with_budget(hypersolve::work_budget::WorkBudget::ZERO, query);
        let reached = denied.result.unwrap_err();
        assert_eq!((reached.limit(), reached.used()), (0, 0));
        assert!(reached.requested() > 0);
        let retry = hypersolve::work_budget::with_budget(
            hypersolve::work_budget::WorkBudget {
                refinements: 4096,
                promotions: 0,
            },
            query,
        );
        let result = retry.result.unwrap().unwrap();
        assert!(result.blockers().is_empty(), "{:?}", result.blockers());
        assert_eq!(result.contacts().len(), 1);
        assert!(
            result.contacts()[0]
                .point()
                .coincides_with(&opposite)
                .unwrap()
        );
        assert_eq!(retry.usage.promotions, 0);
    }
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let outcome = hypercurve::evaluate_under(policy, || {
            let result = query().unwrap();
            assert!(result.blockers().is_empty(), "{:?}", result.blockers());
            assert_eq!(result.contacts().len(), 1);
            let contact = &result.contacts()[0];
            assert!(contact.point().coincides_with(&opposite).unwrap());
            assert_replayable_contact_on_both_curves(&circle, &line, contact);
        });
        assert_eq!(outcome.certainty(), CurveCertainty::Certified);
    }
}

/// Closes the clockwise selected unit semicircle with its end-to-start diameter.
fn selected_corner_half_disk() -> hypercurve::CurvePath2 {
    let arc = circle_path().curves()[0].clone();
    let diameter = hypercurve::Curve2::try_line(arc.end(), arc.start()).unwrap();
    hypercurve::CurvePath2::try_new(vec![arc, diameter]).unwrap()
}

/// Checks both edited joins and the removed corner, rebuilds the filled path and exercises offsets after replay.
fn selected_corner_continuation(
    path: hypercurve::CurvePath2,
    previous: &CurvePoint2,
    next: &CurvePoint2,
) {
    use hypercurve::{BooleanOp, FillRule, OffsetCornerStyle2, RegionPointLocation};
    assert_eq!(path.curves().len(), 3);
    assert!(path.curves()[0].end().coincides_with(previous).unwrap());
    assert!(path.curves()[1].start().coincides_with(previous).unwrap());
    assert!(path.curves()[1].end().coincides_with(next).unwrap());
    assert!(path.curves()[2].start().coincides_with(next).unwrap());
    let original = selected_corner_half_disk();
    assert!(path.start().coincides_with(&original.start()).unwrap());
    assert!(path.end().coincides_with(&original.end()).unwrap());
    let region =
        CurveRegion2::try_from_boundary_paths(std::slice::from_ref(&path), FillRule::NonZero)
            .unwrap();
    assert_eq!(region.loop_role_counts().unwrap(), (1, 0));
    let original_corner = translate(&center(), q(4, 5), q(-3, 5));
    let interior = translate(&center(), q(3, 20), q(1, 5));
    for (point, expected) in [
        (previous, RegionPointLocation::Boundary),
        (next, RegionPointLocation::Boundary),
        (&original_corner, RegionPointLocation::Outside),
        (&interior, RegionPointLocation::Inside),
    ] {
        assert_eq!(region.classify_point(point).unwrap(), expected);
    }
    let text = encode_path(path);
    let path_replay = import_svg_document(&text).unwrap();
    assert_eq!(export_svg_document(&path_replay).unwrap(), text);
    let rebuilt =
        CurveRegion2::try_from_boundary_paths(path_replay.paths(), FillRule::NonZero).unwrap();
    assert!(
        rebuilt
            .boolean_region(&region, BooleanOp::Xor)
            .unwrap()
            .is_empty()
    );
    let filled =
        export_svg_document(&SvgGeometry2::new(rebuilt.clone(), Vec::new(), Vec::new())).unwrap();
    let replay = import_svg_document(&filled).unwrap();
    assert_eq!(export_svg_document(&replay).unwrap(), filled);
    assert!(
        replay
            .region()
            .boolean_region(&rebuilt, BooleanOp::Xor)
            .unwrap()
            .is_empty()
    );
    let grown = replay
        .region()
        .offset(q(1, 16), &OffsetCornerStyle2::Round)
        .unwrap();
    let restored = grown.offset(q(-1, 16), &OffsetCornerStyle2::Round).unwrap();
    assert!(
        restored
            .boolean_region(&rebuilt, BooleanOp::Xor)
            .unwrap()
            .is_empty()
    );
}

/// Checks the quarter-unit chord setbacks on the semicircle and its closing diameter.
#[test]
fn selected_circle_diameter_chamfer_reconstructs_replays_and_offsets() {
    use hypercurve::CurveCornerMode2;
    let root = Real::from(63).sqrt().unwrap();
    let previous = translate(
        &center(),
        q(31, 40) + &root * q(3, 160),
        q(-93, 160) + &root * q(1, 40),
    );
    let next = translate(&center(), q(3, 5), q(-9, 20));
    let solutions = selected_corner_half_disk()
        .chamfer_vertex_by_setbacks(1, q(1, 4), q(1, 4), CurveCornerMode2::TrimOnly)
        .unwrap();
    assert_eq!(solutions.candidate_count(), 1);
    selected_corner_continuation(solutions.into_solutions().pop().unwrap(), &previous, &next);
}

/// Selects the quarter-radius fillet by its radical center and both contacts, then consumes the edited boundary.
#[test]
fn selected_circle_diameter_constrained_fillet_reconstructs_replays_and_offsets() {
    use hypercurve::{CurveCornerMode2, CurveFillet2, CurveFilletContact2};
    let s = q(1, 2).sqrt().unwrap();
    let fillet_center = translate(&center(), &s * q(4, 5) + q(3, 20), &s * q(-3, 5) + q(1, 5));
    let previous = translate(
        &center(),
        &s * q(16, 15) + q(1, 5),
        &s * q(-4, 5) + q(4, 15),
    );
    let next = translate(&center(), &s * q(4, 5), &s * q(-3, 5));
    let request = CurveFillet2 {
        radius: q(1, 4),
        center: Some(fillet_center),
        contacts: [
            Some(CurveFilletContact2::Point(previous.clone())),
            Some(CurveFilletContact2::Point(next.clone())),
        ],
    };
    let solutions = selected_corner_half_disk()
        .fillet_vertex(1, &request, CurveCornerMode2::TrimOnly)
        .unwrap();
    assert_eq!(solutions.candidate_count(), 1);
    selected_corner_continuation(solutions.into_solutions().pop().unwrap(), &previous, &next);
}

/// Translates a selected unit semicircle by a signed distance along the (3/5, 4/5) axis.
fn shifted_selected_circle(distance: Real, clockwise: bool) -> hypercurve::Curve2 {
    let transform = hypercurve::Similarity2::try_from_real_affine(
        Real::one(),
        Real::zero(),
        Real::zero(),
        Real::one(),
        &distance * q(3, 5),
        &distance * q(4, 5),
    )
    .unwrap();
    circle_path_in_frame(1, clockwise).curves()[0]
        .transform_similarity(&transform)
        .unwrap()
}

/// Checks the two radical intersections of unit circles with centers one apart and their signs under reversal.
#[test]
fn selected_circle_shared_center_pair_contacts_preserve_exact_points_and_cross_signs() {
    use hypercurve::RealSign;
    let root = Real::from(3).sqrt().unwrap();
    let upper = translate(
        &center(),
        q(3, 10) - &root * q(2, 5),
        q(2, 5) + &root * q(3, 10),
    );
    let lower = translate(
        &center(),
        q(3, 10) + &root * q(2, 5),
        q(2, 5) - &root * q(3, 10),
    );
    for reverse_first in [false, true] {
        for reverse_second in [false, true] {
            let first = circle_path().curves()[0].clone();
            let second = shifted_selected_circle(Real::one(), false);
            let first = if reverse_first {
                first.reversed().unwrap()
            } else {
                first
            };
            let second = if reverse_second {
                second.reversed().unwrap()
            } else {
                second
            };
            let result = first.intersect_curve(&second).unwrap();
            assert!(result.blockers().is_empty(), "{:?}", result.blockers());
            assert!(result.overlaps().is_empty());
            assert_eq!(result.contacts().len(), 2);
            for (point, at_upper) in [(&upper, true), (&lower, false)] {
                let contact = contact_at(&result, point);
                assert!(contact.is_certified_transverse());
                // CW J-negated first tangent and CCW second tangent give
                // cross(T1,T2)=-cross(P-C1,P-C2): negative at +N.
                let positive = !at_upper ^ reverse_first ^ reverse_second;
                assert_eq!(
                    contact.tangent_cross_sign(),
                    Some(if positive {
                        RealSign::Positive
                    } else {
                        RealSign::Negative
                    })
                );
                assert_replayable_contact_on_both_curves(&first, &second, contact);
            }
        }
    }
}

/// Distinguishes external tangency from a 2⁻⁸⁰ gap and crossings outside the chosen half.
#[test]
fn selected_circle_shared_center_pair_contacts_keep_tangency_halves_and_separation() {
    use hypercurve::RealSign;
    let first = circle_path().curves()[0].clone();
    let second = shifted_selected_circle(Real::from(2), false);
    let expected = translate(&center(), q(3, 5), q(4, 5));
    for (first, second) in [(&first, &second), (&second, &first)] {
        let result = first.intersect_curve(second).unwrap();
        assert!(result.blockers().is_empty(), "{:?}", result.blockers());
        assert!(result.overlaps().is_empty());
        assert_eq!(result.contacts().len(), 1);
        let contact = &result.contacts()[0];
        assert!(!contact.is_certified_transverse());
        assert_eq!(contact.tangent_cross_sign(), Some(RealSign::Zero));
        assert!(contact.point().coincides_with(&expected).unwrap());
        assert_replayable_contact_on_both_curves(first, second, contact);
    }
    let tiny = (Real::one() / Real::from(1_u128 << 80)).unwrap();
    for second in [
        shifted_selected_circle(Real::from(2) + tiny, false),
        shifted_selected_circle(Real::one(), true),
    ] {
        let result = first.intersect_curve(&second).unwrap();
        assert!(result.blockers().is_empty(), "{:?}", result.blockers());
        assert!(result.contacts().is_empty());
        assert!(result.overlaps().is_empty());
    }
}

/// Checks the two radical secant roots and the loss of one root on a shortened chord.
#[test]
fn selected_circle_shared_center_nonincident_chords_keep_roots_and_clipping() {
    use hypercurve::{Curve2, RealSign};
    let first = circle_path().curves()[0].clone();
    let root = Real::from(3).sqrt().unwrap();
    let upper = translate(
        &center(),
        q(3, 10) - &root * q(2, 5),
        q(2, 5) + &root * q(3, 10),
    );
    let lower = translate(
        &center(),
        q(3, 10) + &root * q(2, 5),
        q(2, 5) - &root * q(3, 10),
    );
    let at = |n: i32| translate(&center(), q(3, 10) + q(-4 * n, 5), q(2, 5) + q(3 * n, 5));
    let roots = [(&upper, true), (&lower, false)];
    for (lo, expected) in [(-2, &roots[..]), (0, &roots[..1])] {
        let second = Curve2::try_line(at(lo), at(2)).unwrap();
        for reverse in [false, true] {
            let second = if reverse {
                second.reversed().unwrap()
            } else {
                second.clone()
            };
            let result = first.intersect_curve(&second).unwrap();
            assert!(result.blockers().is_empty(), "{:?}", result.blockers());
            assert!(result.overlaps().is_empty());
            assert_eq!(result.contacts().len(), expected.len());
            for &(point, at_upper) in expected {
                let contact = contact_at(&result, point);
                assert!(contact.is_certified_transverse());
                assert_eq!(
                    contact.tangent_cross_sign(),
                    Some(if at_upper ^ reverse {
                        RealSign::Positive
                    } else {
                        RealSign::Negative
                    })
                );
                assert_replayable_contact_on_both_curves(&first, &second, contact);
            }
        }
    }
}

/// Checks both roots just inside tangency using the independent unit frame
/// T=(3/5,4/5), N=(-4/5,3/5) and contacts C+dT±√(1−d²)N.
/// Restricts the arc and checks the thin cap's interior and both boundary pieces after native replay.
#[test]
fn selected_circle_near_tangent_secant_retains_two_distinct_parameters() {
    use hypercurve::{Curve2, RealSign};
    let circle = circle_path().curves()[0].clone();
    let d = Real::one() - (Real::one() / Real::from(1_u128 << 80)).unwrap();
    let height = (Real::one() - &d * &d).sqrt().unwrap();
    let at = |n: &Real| {
        translate(
            &center(),
            &d * q(3, 5) - n * q(4, 5),
            &d * q(4, 5) + n * q(3, 5),
        )
    };
    let chord = Curve2::try_line(at(&(-Real::one())), at(&Real::one())).unwrap();
    let hits = circle.intersect_curve(&chord).unwrap();
    assert!(hits.blockers().is_empty() && hits.overlaps().is_empty());
    assert_eq!(hits.contacts().len(), 2);
    let [last_cut, first_cut] = [
        (-height.clone(), RealSign::Negative),
        (height, RealSign::Positive),
    ]
    .map(|(n, sign)| {
        let expected = at(&n);
        let hit = contact_at(&hits, &expected);
        assert!(hit.is_certified_transverse());
        assert_eq!(hit.tangent_cross_sign(), Some(sign));
        assert_replayable_contact_on_both_curves(&circle, &chord, hit);
        hit.first().parameter().unwrap()
    });
    let apex_parameter = q(1, 2).into();
    assert_eq!(first_cut.compare(&apex_parameter).unwrap(), Ordering::Less);
    assert_eq!(
        last_cut.compare(&apex_parameter).unwrap(),
        Ordering::Greater
    );
    let arc = circle
        .restrict_source(hypercurve::CurveParameterRange2::try_new(first_cut, last_cut).unwrap())
        .unwrap();
    let closing_chord = Curve2::try_line(arc.end(), arc.start()).unwrap();
    let cap = hypercurve::CurvePath2::try_new(vec![arc, closing_chord]).unwrap();
    let path_svg = encode_path(cap);
    let replay = import_svg_document(&path_svg).unwrap();
    let region =
        CurveRegion2::try_from_boundary_paths(replay.paths(), hypercurve::FillRule::NonZero)
            .unwrap();
    let along_normal = |r: &Real| translate(&center(), r * q(3, 5), r * q(4, 5));
    use hypercurve::RegionPointLocation::{Boundary, Inside, Outside};
    for (r, location) in [
        (Real::one(), Boundary),
        ((Real::one() + &d) * q(1, 2), Inside),
        (d, Boundary),
        (Real::zero(), Outside),
    ] {
        assert_eq!(region.classify_point(&along_normal(&r)).unwrap(), location);
    }
    assert_eq!(export_svg_document(&replay).unwrap(), path_svg);
}

/// Distinguishes a tangent line from a parallel displacement of 2⁻⁸⁰ in the shared field.
#[test]
fn selected_circle_shared_center_nonincident_chords_keep_tangency_and_small_gaps() {
    use hypercurve::{Curve2, RealSign};
    let first = circle_path().curves()[0].clone();
    let tiny = (Real::one() / Real::from(1_u128 << 80)).unwrap();
    for (distance, expected_count) in [(Real::one(), 1), (Real::one() + tiny, 0)] {
        let at = |n: i32| {
            translate(
                &center(),
                &distance * q(3, 5) + q(-4 * n, 5),
                &distance * q(4, 5) + q(3 * n, 5),
            )
        };
        let second = Curve2::try_line(at(-2), at(2)).unwrap();
        let result = first.intersect_curve(&second).unwrap();
        assert!(result.blockers().is_empty(), "{:?}", result.blockers());
        assert!(result.overlaps().is_empty());
        assert_eq!(result.contacts().len(), expected_count);
        if let Some(contact) = result.contacts().first() {
            assert_eq!(contact.tangent_cross_sign(), Some(RealSign::Zero));
            assert!(!contact.is_certified_transverse());
            assert!(
                contact
                    .point()
                    .coincides_with(&translate(&center(), q(3, 5), q(4, 5)))
                    .unwrap()
            );
            assert_replayable_contact_on_both_curves(&first, &second, contact);
        }
    }
}

/// Checks exact signed endpoint displacements, zero-width bounds and rejection of a zero denominator.
#[test]
fn selected_circle_shared_center_generated_endpoint_queries_keep_the_original_field() {
    let center = center();
    let coordinate = |point: &CurvePoint2, axis| {
        point
            .rational_form(
                if axis == 0 {
                    polynomial(&[&[0], &[1]])
                } else {
                    polynomial(&[&[0, 1]])
                },
                polynomial(&[&[1]]),
            )
            .unwrap()
    };
    for radius in [-1, 1] {
        let circle = circle_path_in_frame(radius, true).curves()[0].clone();
        for (point, direction) in [(circle.start(), radius), (circle.end(), -radius)] {
            assert!(point.coordinates().is_none());
            for (axis, expected) in [(0, q(-4 * direction, 5)), (1, q(3 * direction, 5))] {
                let form = coordinate(&point, axis);
                assert!(form.source().coincides_with(&point).unwrap());
                let difference = form.subtract(&coordinate(&center, axis)).unwrap();
                assert_eq!(
                    difference.compare_to_real(&expected).unwrap(),
                    Ordering::Equal
                );
                assert_eq!(difference.bounds().unwrap(), (expected.clone(), expected));
            }
            assert!(matches!(
                point.rational_form(polynomial(&[&[1]]), polynomial(&[&[0]])),
                Err(hypercurve::ExactCurveError::Invalid {
                    cause: hypercurve::CurveError::ZeroRationalPointDenominator,
                    ..
                })
            ));
        }
    }
}

/// Applies the projective involution (1/x, y/x) to a generated diameter endpoint.
/// Both mapped coordinates and the recovered endpoint must survive native replay.
#[test]
fn generated_circle_endpoint_reenters_a_guarded_rational_map() {
    let curve = circle_path().curves()[0].clone();
    let map = RationalMap2::new(
        [polynomial(&[&[1]]), polynomial(&[&[0, 1]])],
        polynomial(&[&[0], &[1]]),
    );
    for (point, sign) in [(curve.start(), 1), (curve.end(), -1)] {
        let expected = translate(&center(), q(-4 * sign, 5), q(3 * sign, 5));
        let image = point.rational_image(&map).unwrap();
        let x = polynomial(&[&[0], &[1]]);
        let y = polynomial(&[&[0, 1]]);
        for (axis, numerator) in [(x.clone(), polynomial(&[&[1]])), (y.clone(), y)] {
            let actual = image.rational_form(axis, polynomial(&[&[1]])).unwrap();
            let independent = expected.rational_form(numerator, x.clone()).unwrap();
            assert_eq!(actual.compare(&independent).unwrap(), Ordering::Equal);
        }
        let line =
            hypercurve::Curve2::try_line(image.clone(), translate(&expected, 1.into(), 0.into()))
                .unwrap();
        let svg = encode_path(hypercurve::CurvePath2::try_new(vec![line]).unwrap());
        let replay = import_svg_document(&svg).unwrap();
        let restored = replay.paths()[0].start();
        assert!(restored.coincides_with(&image).unwrap());
        let recovered = restored.rational_image(&map).unwrap();
        assert!(recovered.coincides_with(&expected).unwrap());
        assert_eq!(
            unique_parameter_at(&curve, &recovered)
                .compare(if sign == 1 {
                    curve.parameter_domain().start()
                } else {
                    curve.parameter_domain().end()
                })
                .unwrap(),
            Ordering::Equal
        );
        assert_eq!(export_svg_document(&replay).unwrap(), svg);
    }
}

/// Checks both circle contacts after a bounded retry, allowing zero-charge completion when evidence suffices.
#[test]
fn selected_circle_shared_center_contacts_retry_and_keep_certainty() {
    let first = circle_path().curves()[0].clone();
    let second = shifted_selected_circle(Real::one(), false);
    let query = || first.intersect_curve(&second);
    let verify = |result: hypercurve::CurveIntersectionResult2| {
        assert!(result.blockers().is_empty(), "{:?}", result.blockers());
        assert_eq!(result.contacts().len(), 2);
        assert!(result.overlaps().is_empty());
        for contact in result.contacts() {
            assert_replayable_contact_on_both_curves(&first, &second, contact);
        }
        assert!(
            !result.contacts()[0]
                .point()
                .coincides_with(result.contacts()[1].point())
                .unwrap()
        );
    };
    for _ in 0..2 {
        let small =
            hypersolve::work_budget::with_budget(hypersolve::work_budget::WorkBudget::ZERO, query);
        assert_eq!((small.usage.refinements, small.usage.promotions), (0, 0));
        match small.result {
            Ok(result) => verify(result.unwrap()),
            Err(reached) => {
                assert_eq!((reached.limit(), reached.used()), (0, 0));
                assert!(reached.requested() > 0);
            }
        }
        let retry = hypersolve::work_budget::with_budget(
            hypersolve::work_budget::WorkBudget {
                refinements: 4096,
                promotions: 0,
            },
            query,
        );
        verify(retry.result.unwrap().unwrap());
        assert_eq!(retry.usage.promotions, 0);
    }
    for policy in [
        hypercurve::PredicatePolicy::STRICT,
        hypercurve::PredicatePolicy::APPROXIMATE_512,
        hypercurve::PredicatePolicy::STRICT,
    ] {
        let outcome = hypercurve::evaluate_under(policy, || verify(query().unwrap()));
        assert_eq!(outcome.certainty(), hypercurve::CurveCertainty::Certified);
    }
}

/// Splits at the upper radical contact and checks the expected contact set on each reloaded piece in a child.
#[test]
fn selected_circle_shared_center_contact_replays_before_further_intersection() {
    let verify = |text: &str| {
        let replay = import_svg_document(text).unwrap();
        assert_eq!(export_svg_document(&replay).unwrap(), text);
        let root = Real::from(3).sqrt().unwrap();
        let upper = translate(
            &center(),
            q(3, 10) - &root * q(2, 5),
            q(2, 5) + &root * q(3, 10),
        );
        assert!(
            replay.paths()[0].curves()[0]
                .end()
                .coincides_with(&upper)
                .unwrap()
        );
        let lower = translate(
            &center(),
            q(3, 10) + &root * q(2, 5),
            q(2, 5) - &root * q(3, 10),
        );
        let second = shifted_selected_circle(Real::one(), false);
        for (index, curve) in replay.paths()[0].curves().iter().enumerate() {
            let result = curve.intersect_curve(&second).unwrap();
            assert!(result.blockers().is_empty(), "{:?}", result.blockers());
            let expected = if index == 0 {
                vec![&upper]
            } else {
                vec![&upper, &lower]
            };
            assert!(result.is_complete());
            assert!(result.overlaps().is_empty());
            assert_eq!(result.contacts().len(), expected.len());
            for point in expected {
                let contact = contact_at(&result, point);
                assert_replayable_contact_on_both_curves(curve, &second, contact);
            }
        }
        assert_eq!(replay.paths()[0].curves().len(), 2);
    };
    svg_replay::in_fresh_process(
        "selected_circle_shared_center_contact_replays_before_further_intersection",
        || {
            let first = circle_path().curves()[0].clone();
            let second = shifted_selected_circle(Real::one(), false);
            let root = Real::from(3).sqrt().unwrap();
            let upper = translate(
                &center(),
                q(3, 10) - &root * q(2, 5),
                q(2, 5) + &root * q(3, 10),
            );
            let result = first.intersect_curve(&second).unwrap();
            assert!(result.blockers().is_empty());
            let contact = result
                .contacts()
                .iter()
                .find(|contact| contact.point().coincides_with(&upper).unwrap())
                .unwrap();
            let (a, b) = first
                .split_at(contact.first().parameter().unwrap())
                .unwrap();
            let text = encode_path(hypercurve::CurvePath2::try_new(vec![a, b]).unwrap());
            verify(&text);
            text
        },
        verify,
    );
}

/// Compares reversed corner edits by symmetric difference and rejects inconsistent center or contact constraints.
#[test]
fn selected_circle_corner_reversal_preserves_set_and_constraints() {
    use hypercurve::{BooleanOp, CurveCornerMode2, CurveFillet2, CurveFilletContact2, FillRule};
    let s = q(1, 2).sqrt().unwrap();
    let center = translate(&center(), &s * q(4, 5) + q(3, 20), &s * q(-3, 5) + q(1, 5));
    let previous = translate(
        &crate::center(),
        &s * q(16, 15) + q(1, 5),
        &s * q(-4, 5) + q(4, 15),
    );
    let next = translate(&crate::center(), &s * q(4, 5), &s * q(-3, 5));
    let source = selected_corner_half_disk();
    let mut references = Vec::new();
    for reverse in [false, true] {
        let path = if reverse {
            source.reversed().unwrap()
        } else {
            source.clone()
        };
        let contacts = if reverse {
            [next.clone(), previous.clone()]
        } else {
            [previous.clone(), next.clone()]
        };
        let request = CurveFillet2 {
            radius: q(1, 4),
            center: Some(center.clone()),
            contacts: contacts.map(|p| Some(CurveFilletContact2::Point(p))),
        };
        for (index, solutions) in [
            path.chamfer_vertex_by_setbacks(1, q(1, 4), q(1, 4), CurveCornerMode2::TrimOnly)
                .unwrap(),
            path.fillet_vertex(1, &request, CurveCornerMode2::TrimOnly)
                .unwrap(),
        ]
        .into_iter()
        .enumerate()
        {
            assert_eq!(solutions.candidate_count(), 1);
            let region = CurveRegion2::try_from_boundary_paths(
                &solutions.into_solutions(),
                FillRule::NonZero,
            )
            .unwrap();
            if reverse {
                assert!(
                    region
                        .boolean_region(&references[index], BooleanOp::Xor)
                        .unwrap()
                        .is_empty()
                );
            } else {
                references.push(region);
            }
        }
        for request in [
            CurveFillet2 {
                center: Some(crate::center()),
                ..request.clone()
            },
            CurveFillet2 {
                contacts: [
                    Some(CurveFilletContact2::Point(crate::center())),
                    request.contacts[1].clone(),
                ],
                ..request
            },
        ] {
            assert_eq!(
                path.fillet_vertex(1, &request, CurveCornerMode2::TrimOnly)
                    .unwrap()
                    .candidate_count(),
                0
            );
        }
    }
}

/// Classifies interior, boundary and exterior points after a round offset of the chamfered half disk.
#[test]
fn selected_corner_offset_queries_retain_mapped_endpoint_domains() {
    use hypercurve::{CurveCornerMode2, FillRule, OffsetCornerStyle2, RegionPointLocation};
    let path = selected_corner_half_disk()
        .chamfer_vertex_by_setbacks(1, q(1, 4), q(1, 4), CurveCornerMode2::TrimOnly)
        .unwrap()
        .into_solutions()
        .pop()
        .unwrap();
    let region = CurveRegion2::try_from_boundary_paths(&[path], FillRule::NonZero).unwrap();
    let grown = region.offset(q(1, 16), &OffsetCornerStyle2::Round).unwrap();
    for (scale, expected) in [
        (q(1, 4), RegionPointLocation::Inside),
        (q(17, 16), RegionPointLocation::Boundary),
        (Real::from(2), RegionPointLocation::Outside),
    ] {
        let point = translate(&center(), &scale * q(3, 5), &scale * q(4, 5));
        assert_eq!(grown.classify_point(&point).unwrap(), expected);
    }
}

/// Checks paired quarter-circle overlap endpoints in rotated frames, restricted replay and concentric separation.
#[test]
fn selected_circle_shared_center_rotated_frames_keep_partial_overlap() {
    use hypercurve::CurveOverlapOrientation2;
    let first = circle_path().curves()[0].clone();
    let second = circle_path_with_anchor(1, true, -4, 3).curves()[0].clone();
    let expected = [
        translate(&center(), q(-4, 5), q(3, 5)),
        translate(&center(), q(3, 5), q(4, 5)),
    ];
    for reverse_first in [false, true] {
        for reverse_second in [false, true] {
            let first = if reverse_first {
                first.reversed().unwrap()
            } else {
                first.clone()
            };
            let second = if reverse_second {
                second.reversed().unwrap()
            } else {
                second.clone()
            };
            let result = first.intersect_curve(&second).unwrap();
            assert!(result.blockers().is_empty(), "{:?}", result.blockers());
            assert!(result.contacts().is_empty());
            assert_eq!(result.overlaps().len(), 1);
            let overlap = &result.overlaps()[0];
            assert_eq!(
                overlap.orientation(),
                if reverse_first ^ reverse_second {
                    CurveOverlapOrientation2::Reversed
                } else {
                    CurveOverlapOrientation2::Same
                }
            );
            assert!(overlap.includes_start() && overlap.includes_end());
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
            for (curve, range) in [
                (&first, overlap.first_range()),
                (&second, overlap.second_range()),
            ] {
                let mut found = [false, false];
                for parameter in [range.start(), range.end()] {
                    let point = curve.point_at(parameter).unwrap();
                    let index = expected
                        .iter()
                        .position(|p| point.coincides_with(p).unwrap())
                        .unwrap();
                    assert!(!found[index]);
                    found[index] = true;
                }
                assert_eq!(found, [true, true]);
                // Public overlap bounds follow paired traversal; restriction
                // explicitly requires ascending source-chart bounds.
                let range = match range.start().compare(range.end()).unwrap() {
                    Ordering::Less => range.clone(),
                    Ordering::Greater => hypercurve::CurveParameterRange2::try_new(
                        range.end().clone(),
                        range.start().clone(),
                    )
                    .unwrap(),
                    Ordering::Equal => panic!("a quarter-circle overlap has positive extent"),
                };
                let restricted = curve.restrict_source(range).unwrap();
                let path = hypercurve::CurvePath2::try_new(vec![restricted.clone()]).unwrap();
                let text = encode_path(path);
                let replay = import_svg_document(&text).unwrap();
                assert_eq!(export_svg_document(&replay).unwrap(), text);
                assert!(
                    replay.paths()[0]
                        .start()
                        .coincides_with(&restricted.start())
                        .unwrap()
                );
                assert!(
                    replay.paths()[0]
                        .end()
                        .coincides_with(&restricted.end())
                        .unwrap()
                );
            }
        }
    }
    let concentric = circle_path_with_anchor(2, true, -4, 3).curves()[0].clone();
    let result = first.intersect_curve(&concentric).unwrap();
    assert!(result.blockers().is_empty(), "{:?}", result.blockers());
    assert!(result.contacts().is_empty() && result.overlaps().is_empty());
}
