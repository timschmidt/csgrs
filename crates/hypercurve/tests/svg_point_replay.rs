//! Native SVG graph fixtures for algebraic point constructions and their dependent chords.
#![cfg(feature = "svg")]

/// Runs this suite’s native document checks in a separate process.
#[path = "support/svg_replay.rs"]
mod svg_replay;

use hypercurve::{
    BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
    BezierParameterPolynomial, Curve2, CurveCertainty, CurveCornerMode2, CurveError, CurveFillet2,
    CurveParameter2, CurvePath2, CurvePoint2, CurvePointDefinition2, CurvePointLocations2,
    CurveRegion2, ExactCurveError, Point2, PredicatePolicy, RationalMap2, Real, Similarity2,
    SvgError, SvgGeometry2, SvgOptions, export_svg_document, export_svg_document_with_options,
    import_svg_document, import_svg_document_with_options,
};
use hypersolve::{BivariatePolynomial, IsolatedRootInterval};
use std::cmp::Ordering;

/// Build an exact rational fixture coefficient with nonzero denominator.
fn q(n: i32, d: i32) -> Real {
    (Real::from(n) / Real::from(d)).unwrap()
}
/// Construct a bivariate polynomial from integer rows in ascending x and y powers.
fn polynomial(rows: &[&[i32]]) -> BivariatePolynomial {
    BivariatePolynomial::new(
        rows.iter()
            .map(|r| r.iter().copied().map(Real::from).collect())
            .collect(),
    )
}
/// Select the root of 2tⁿ − 1 in [3/4, 1] for the fixture degrees five and seven.
fn selected(degree: usize) -> BezierParameter2 {
    let mut c = vec![Real::zero(); degree + 1];
    c[0] = (-1).into();
    c[degree] = 2.into();
    BezierParameter2::Algebraic(
        BezierAlgebraicParameter2::try_isolate(
            BezierParameterPolynomial::try_new_power_basis(c).unwrap(),
            BezierParameterInterval::try_new(q(3, 4), Real::one()).unwrap(),
        )
        .unwrap(),
    )
}
/// Retain the point (β + x, y) as an affine image of the selected parameter.
fn at(beta: &CurveParameter2, x: Real, y: Real) -> CurvePoint2 {
    beta.affine_point(1.into(), x, 0.into(), y).unwrap()
}
/// Keep a single test path as a stroke with no filled region or native wires.
fn geometry(path: CurvePath2) -> SvgGeometry2 {
    SvgGeometry2::new(CurveRegion2::empty(), vec![], vec![path])
}
/// Export the exact definitions and display path for a single stroke.
fn document(path: CurvePath2) -> String {
    export_svg_document(&geometry(path)).unwrap()
}
/// Select the positive pair α² = 2, β³ = α using independent base and ordinate isolators.
fn fiber() -> CurvePoint2 {
    // alpha^2=2, beta^3=alpha, with alpha>1 and beta>1.
    CurvePointDefinition2::PolynomialFiber {
        equation: polynomial(&[&[0, 0, 0, 1], &[-1]]),
        parameter: BezierParameter2::Algebraic(
            BezierAlgebraicParameter2::try_isolate(
                BezierParameterPolynomial::try_new_power_basis(vec![
                    (-2).into(),
                    0.into(),
                    1.into(),
                ])
                .unwrap(),
                BezierParameterInterval::try_new(1.into(), 2.into()).unwrap(),
            )
            .unwrap(),
        )
        .into(),
        root: IsolatedRootInterval {
            lower: 1.into(),
            upper: q(3, 2),
            exact_root: None,
            distinct_root_count: 1,
        },
    }
    .into_point()
    .unwrap()
}
/// Build the polynomial map (x, y) ↦ (x + 1, y) over denominator one.
fn translation() -> RationalMap2 {
    RationalMap2::new(
        [polynomial(&[&[1], &[1]]), polynomial(&[&[0, 1]])],
        polynomial(&[&[1]]),
    )
}
/// Verify the fillet cut at β + 3/4 and the midpoint split at β + 3/8 in the receiver.
fn verify_fillet_line(text: &str) {
    let replay = import_svg_document(text).unwrap();
    let curve = &replay.paths()[0].curves()[0];
    let beta: CurveParameter2 = selected(7).into();
    assert!(
        curve
            .start()
            .coincides_with(&at(&beta, 0.into(), 0.into()))
            .unwrap()
    );
    assert!(
        curve
            .end()
            .coincides_with(&at(&beta, q(3, 4), 0.into()))
            .unwrap()
    );
    assert!(matches!(
        curve.end().definition().unwrap(),
        CurvePointDefinition2::SupportingLineIntersection { .. }
    ));
    let midpoint = at(&beta, q(3, 8), 0.into());
    let CurvePointLocations2::Locations(locations) = curve.point_locations(&midpoint).unwrap()
    else {
        panic!("one exact midpoint")
    };
    assert_eq!(locations.len(), 1);
    let (first, second) = curve
        .split_at(locations[0].parameter().unwrap().clone())
        .unwrap();
    assert!(first.end().coincides_with(&midpoint).unwrap());
    assert!(second.start().coincides_with(&midpoint).unwrap());
    let next =
        import_svg_document(&document(CurvePath2::try_new(vec![first, second]).unwrap())).unwrap();
    assert!(
        next.paths()[0]
            .end()
            .coincides_with(&at(&beta, q(3, 4), 0.into()))
            .unwrap()
    );
    assert_eq!(document(replay.paths()[0].clone()), text);
}
/// Fillet the translated right angle at radius 1/4 and archive its retained incoming edge.
#[test]
fn a_fillet_trimmed_line_replays_in_a_fresh_process_before_further_split() {
    svg_replay::in_fresh_process(
        "a_fillet_trimmed_line_replays_in_a_fresh_process_before_further_split",
        || {
            let beta: CurveParameter2 = selected(7).into();
            let path = CurvePath2::try_new(vec![
                Curve2::try_line(at(&beta, 0.into(), 0.into()), at(&beta, 1.into(), 0.into()))
                    .unwrap(),
                Curve2::try_line(at(&beta, 1.into(), 0.into()), at(&beta, 1.into(), 1.into()))
                    .unwrap(),
            ])
            .unwrap();
            let mut solutions = path
                .fillet_vertex(1, &CurveFillet2::new(q(1, 4)), CurveCornerMode2::TrimOnly)
                .unwrap()
                .into_solutions();
            assert_eq!(solutions.len(), 1);
            let filleted = solutions.pop().unwrap();
            assert_eq!(filleted.curves().len(), 3);
            assert!(
                filleted.curves()[1]
                    .start()
                    .coincides_with(&at(&beta, q(3, 4), 0.into()))
                    .unwrap()
            );
            assert!(
                filleted.curves()[1]
                    .end()
                    .coincides_with(&at(&beta, 1.into(), q(1, 4)))
                    .unwrap()
            );
            document(CurvePath2::try_new(vec![filleted.curves()[0].clone()]).unwrap())
        },
        verify_fillet_line,
    );
}

/// Recheck both fiber equations, invert the rational image and verify the reflected similarity across policy changes.
#[test]
fn polynomial_fibers_maps_and_algebraic_similarities_keep_their_defining_relations() {
    let source = fiber();
    let map = RationalMap2::new(
        [polynomial(&[&[], &[1]]), polynomial(&[&[0, 1]])],
        polynomial(&[&[1, 1]]),
    );
    let inverse = RationalMap2::new(
        [polynomial(&[&[], &[1]]), polynomial(&[&[0, 1]])],
        polynomial(&[&[1, -1]]),
    );
    let mapped = source.rational_image(&map).unwrap();
    let scale = Real::from(2).sqrt().unwrap();
    let transform = Similarity2::try_from_real_affine(
        -scale.clone(),
        0.into(),
        0.into(),
        scale,
        3.into(),
        2.into(),
    )
    .unwrap();
    let image = CurvePointDefinition2::Similarity {
        source: mapped.clone(),
        transform: transform.clone(),
    }
    .into_point()
    .unwrap();
    let path = CurvePath2::try_new(vec![Curve2::try_line(mapped, image).unwrap()]).unwrap();
    let text = document(path);
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let outcome = hypercurve::evaluate_under(policy, || import_svg_document(&text));
        assert_eq!(outcome.certainty(), CurveCertainty::Certified);
        let replay = outcome.into_unverified().unwrap();
        let curve = &replay.paths()[0].curves()[0];
        let CurvePointDefinition2::RationalImage {
            source: retained,
            map: retained_map,
        } = curve.start().definition().unwrap()
        else {
            panic!("retain rational image")
        };
        assert_eq!(retained_map, map);
        assert!(retained.coordinates().is_none());
        assert!(matches!(
            retained.definition().unwrap(),
            CurvePointDefinition2::PolynomialFiber { .. }
        ));
        for relation in [
            polynomial(&[&[0, 0, 0, 1], &[-1]]),
            polynomial(&[&[-2], &[], &[1]]),
        ] {
            assert_eq!(
                retained
                    .rational_form(relation, polynomial(&[&[1]]))
                    .unwrap()
                    .compare_to_real(&Real::zero())
                    .unwrap(),
                Ordering::Equal
            );
        }
        assert!(
            curve
                .start()
                .rational_image(&inverse)
                .unwrap()
                .coincides_with(&source)
                .unwrap()
        );
        let CurvePointDefinition2::Similarity {
            source: shared,
            transform: replayed_transform,
        } = curve.end().definition().unwrap()
        else {
            panic!("retain similarity")
        };
        assert_eq!(replayed_transform, transform);
        assert_eq!(shared, curve.start());
        assert!(
            curve
                .end()
                .coincides_with(
                    &CurvePointDefinition2::Similarity {
                        source: curve.start(),
                        transform: transform.clone()
                    }
                    .into_point()
                    .unwrap()
                )
                .unwrap()
        );
        let reversed = curve.reversed().unwrap();
        assert!(reversed.end().coincides_with(&curve.start()).unwrap());
        assert_eq!(document(replay.paths()[0].clone()), text);
    }
}

/// Recover a crossing outside two finite segments and recover both independently selected coordinates.
#[test]
fn intersections_keep_independent_selected_supports_and_exterior_parameters() {
    let x: CurveParameter2 = selected(7).into();
    let y: CurveParameter2 = selected(5).into();
    let vertical = [at(&x, 0.into(), 2.into()), at(&x, 0.into(), 3.into())];
    let horizontal = [
        y.affine_point(0.into(), 2.into(), 1.into(), 0.into())
            .unwrap(),
        y.affine_point(0.into(), 3.into(), 1.into(), 0.into())
            .unwrap(),
    ];
    let point = CurvePointDefinition2::SupportingLineIntersection {
        first: vertical.clone(),
        second: horizontal.clone(),
    }
    .into_point()
    .unwrap();
    let path =
        CurvePath2::try_new(vec![Curve2::try_line(point, vertical[0].clone()).unwrap()]).unwrap();
    let text = document(path);
    let replay = import_svg_document(&text).unwrap();
    let actual = replay.paths()[0].start();
    assert!(actual.coordinates().is_none());
    for (a, b, expected) in [(1, 0, &x), (0, 1, &y)] {
        assert_eq!(
            actual
                .affine_form(a.into(), b.into(), 0.into())
                .parameter()
                .unwrap()
                .compare(expected)
                .unwrap(),
            Ordering::Equal
        );
    }
    let CurvePointDefinition2::SupportingLineIntersection { first, second } =
        actual.definition().unwrap()
    else {
        panic!("retain both supports")
    };
    for (a, b) in first
        .iter()
        .chain(&second)
        .zip(vertical.iter().chain(&horizontal))
    {
        assert!(a.coincides_with(b).unwrap());
    }
    assert_eq!(document(replay.paths()[0].clone()), text);
}

/// Append a length-prefixed exact scalar definition to the fixture payload.
fn wire_real(bytes: &mut Vec<u8>, value: Real) {
    let value = value.to_bytes();
    bytes.extend_from_slice(&u32::try_from(value.len()).unwrap().to_be_bytes());
    bytes.extend(value);
}
/// Encode each coefficient row with its own length, including empty rows.
fn wire_polynomial(bytes: &mut Vec<u8>, polynomial: &BivariatePolynomial) {
    bytes.extend_from_slice(
        &u32::try_from(polynomial.coefficients.len())
            .unwrap()
            .to_be_bytes(),
    );
    for row in &polynomial.coefficients {
        bytes.extend_from_slice(&u32::try_from(row.len()).unwrap().to_be_bytes());
        for value in row {
            wire_real(bytes, value.clone());
        }
    }
}
/// Declare two integral coordinates in a version 4 point record.
fn wire_point(x: i32, y: i32) -> Vec<u8> {
    let mut bytes = vec![7];
    wire_real(&mut bytes, x.into());
    wire_real(&mut bytes, y.into());
    bytes
}
/// Declare an integral scalar parameter for a subsequent fiber or curve selection.
fn wire_parameter(value: i32) -> Vec<u8> {
    let mut bytes = vec![1];
    wire_real(&mut bytes, value.into());
    bytes
}
/// Encode a base reference, fiber equation, isolating interval and optional claimed root.
fn wire_fiber(
    parameter: u32,
    equation: &BivariatePolynomial,
    lower: Real,
    upper: Real,
    exact: Option<Real>,
) -> Vec<u8> {
    let mut bytes = vec![14];
    bytes.extend_from_slice(&parameter.to_be_bytes());
    wire_polynomial(&mut bytes, equation);
    wire_real(&mut bytes, lower);
    wire_real(&mut bytes, upper);
    bytes.push(u8::from(exact.is_some()));
    if let Some(exact) = exact {
        wire_real(&mut bytes, exact);
    }
    bytes
}
/// Encode a rational image referencing an earlier point and its original denominator.
fn wire_map(source: u32, map: &RationalMap2) -> Vec<u8> {
    let mut bytes = vec![15];
    bytes.extend_from_slice(&source.to_be_bytes());
    for p in map.numerators().iter().chain([map.denominator()]) {
        wire_polynomial(&mut bytes, p);
    }
    bytes
}
/// Propose six affine coefficients for the reader to validate as a similarity.
fn wire_similarity(source: u32, matrix: [i32; 6]) -> Vec<u8> {
    let mut bytes = vec![16];
    bytes.extend_from_slice(&source.to_be_bytes());
    for value in matrix {
        wire_real(&mut bytes, value.into());
    }
    bytes
}
/// Declare two supporting lines by four point indices in endpoint order.
fn wire_intersection(references: [u32; 4]) -> Vec<u8> {
    let mut bytes = vec![17];
    for r in references {
        bytes.extend_from_slice(&r.to_be_bytes());
    }
    bytes
}
/// Propose an increasing x chart on the line through the two referenced points.
fn wire_support(start: u32, end: u32) -> Vec<u8> {
    let mut bytes = vec![11];
    for r in [start, end] {
        bytes.extend_from_slice(&r.to_be_bytes());
    }
    bytes.extend([0, 1]);
    bytes
}
/// Select a finite range with an increasing x chart on an earlier supporting chord.
fn wire_range(support: u32, start: u32, end: u32) -> Vec<u8> {
    let mut bytes = vec![12];
    for r in [support, start, end] {
        bytes.extend_from_slice(&r.to_be_bytes());
    }
    bytes.extend([0, 1]);
    bytes
}
/// Select the start of a prior curve while retaining the dependency on that curve.
fn wire_endpoint(source: u32) -> Vec<u8> {
    let mut bytes = vec![13];
    bytes.extend_from_slice(&source.to_be_bytes());
    bytes.push(1);
    bytes
}
/// Package the supplied records and ordered curve indices in a version 4 SVG path extension.
fn wire(nodes: Vec<Vec<u8>>, paths: &[u32]) -> String {
    use std::fmt::Write;
    let mut bytes = b"HCP4".to_vec();
    bytes.extend_from_slice(&u32::try_from(nodes.len()).unwrap().to_be_bytes());
    bytes.extend(nodes.into_iter().flatten());
    bytes.extend_from_slice(&u32::try_from(paths.len()).unwrap().to_be_bytes());
    for p in paths {
        bytes.extend_from_slice(&p.to_be_bytes());
    }
    let mut metadata = String::from("4:");
    for byte in bytes {
        write!(&mut metadata, "{byte:02x}").unwrap();
    }
    format!(
        r#"<svg xmlns="http://www.w3.org/2000/svg"><path fill="none" stroke="black" data-hypercurve-path="{metadata}" d="M0 0 L1 1"/></svg>"#
    )
}
/// Require a geometric construction error when record syntax is valid.
fn invalid(text: &str) {
    assert!(
        matches!(
            import_svg_document(text),
            Err(SvgError::Exact(ExactCurveError::Invalid { .. }))
        ),
        "a malformed construction must not become empty success"
    );
}
/// Check graph reference types, similarity constraints and uniqueness of line intersections even for unused records.
#[test]
fn new_point_records_reject_wrong_typed_forward_and_self_references() {
    let equation = polynomial(&[&[-2, 0, 1]]);
    let cases = vec![
        vec![
            wire_point(0, 0),
            wire_fiber(0, &equation, 1.into(), 2.into(), None),
        ],
        vec![wire_fiber(0, &equation, 1.into(), 2.into(), None)],
        vec![wire_parameter(0), wire_map(0, &translation())],
        vec![wire_map(1, &translation()), wire_point(0, 0)],
        vec![wire_parameter(0), wire_similarity(0, [1, 0, 0, 1, 0, 0])],
        vec![wire_similarity(0, [1, 0, 0, 1, 0, 0])],
        vec![
            wire_point(0, 0),
            wire_point(1, 0),
            wire_parameter(0),
            wire_intersection([0, 1, 0, 2]),
        ],
        vec![
            wire_point(0, 0),
            wire_point(1, 0),
            wire_intersection([0, 1, 0, 3]),
        ],
    ];
    for nodes in cases {
        assert!(matches!(
            import_svg_document(&wire(nodes, &[])),
            Err(SvgError::MalformedInput(_))
        ));
    }
    for matrix in [[2, 0, 0, 1, 0, 0], [1, 1, 0, 1, 0, 0], [0, 0, 0, 0, 0, 0]] {
        invalid(&wire(
            vec![wire_point(0, 0), wire_similarity(0, matrix)],
            &[],
        ));
    }
    for references in [[0, 0, 2, 3], [0, 1, 0, 1], [0, 1, 2, 3]] {
        invalid(&wire(
            vec![
                wire_point(0, 0),
                wire_point(1, 0),
                wire_point(0, 1),
                wire_point(1, 1),
                wire_intersection(references),
            ],
            &[],
        ));
    }
}
/// Compare invalid √2 selectors and exact-root claims with valid isolated and singleton fibers.
#[test]
fn polynomial_fiber_replay_proves_the_selector_and_exact_root_witness() {
    let equation = polynomial(&[&[-2, 0, 1]]);
    for (lower, upper, exact) in [
        ((-2).into(), 2.into(), None),
        (2.into(), 3.into(), None),
        (1.into(), 2.into(), Some(1.into())),
        (2.into(), 1.into(), None),
        (0.into(), 1.into(), Some(1.into())),
    ] {
        invalid(&wire(
            vec![
                wire_parameter(0),
                wire_fiber(0, &equation, lower, upper, exact),
            ],
            &[],
        ));
    }
    let input = wire(
        vec![
            wire_parameter(0),
            wire_fiber(0, &equation, 1.into(), 2.into(), None),
            wire_point(1, 2),
            wire_support(1, 2),
            wire_range(3, 1, 2),
        ],
        &[4],
    );
    let replay = import_svg_document(&input).unwrap();
    assert!(
        replay.paths()[0]
            .start()
            .coincides_with(&Point2::new(0.into(), Real::from(2).sqrt().unwrap()).into())
            .unwrap()
    );
    let exact = wire(
        vec![
            wire_parameter(0),
            wire_fiber(
                0,
                &polynomial(&[&[-1, 1]]),
                1.into(),
                1.into(),
                Some(1.into()),
            ),
            wire_point(1, 2),
            wire_support(1, 2),
            wire_range(3, 1, 2),
        ],
        &[4],
    );
    invalid(&wire(
        vec![
            wire_parameter(0),
            wire_fiber(
                0,
                &polynomial(&[&[-1, 1]]),
                0.into(),
                1.into(),
                Some(1.into()),
            ),
        ],
        &[],
    ));
    let replay = import_svg_document(&exact).unwrap();
    assert!(
        replay.paths()[0]
            .start()
            .coincides_with(&Point2::from_values(0, 1).into())
            .unwrap()
    );
}
/// Require the original denominator guard at the selected ordinate, including a common removable factor.
#[test]
fn original_rational_map_poles_are_checked_on_the_selected_fiber() {
    let equation = polynomial(&[&[-2, 0, 1]]);
    let pole = equation.clone();
    let removable = RationalMap2::new([pole.clone(), pole.clone()], pole);
    let zero = RationalMap2::new(
        [polynomial(&[&[1]]), polynomial(&[&[1]])],
        polynomial(&[&[0]]),
    );
    for map in [removable, zero] {
        let text = wire(
            vec![
                wire_parameter(0),
                wire_fiber(0, &equation, 1.into(), 2.into(), None),
                wire_map(1, &map),
            ],
            &[],
        );
        assert!(matches!(
            import_svg_document(&text),
            Err(SvgError::Exact(ExactCurveError::Invalid {
                cause: CurveError::ZeroRationalPointDenominator,
                ..
            }))
        ));
    }
    let text = wire(
        vec![
            wire_parameter(0),
            wire_fiber(0, &equation, 1.into(), 2.into(), None),
            wire_map(1, &translation()),
            wire_point(2, 2),
            wire_support(2, 3),
            wire_range(4, 2, 3),
        ],
        &[5],
    );
    let replay = import_svg_document(&text).unwrap();
    assert!(
        replay.paths()[0]
            .start()
            .coincides_with(&Point2::new(1.into(), Real::from(2).sqrt().unwrap()).into())
            .unwrap()
    );
}
/// Exercise depth zero for leaves, propagation through chord endpoints and successful retries on nested maps.
#[test]
fn point_depth_limits_cover_endpoint_indirection_and_retry_without_cached_failure() {
    let input = wire(
        vec![
            wire_point(0, 0),
            wire_similarity(0, [1, 0, 0, 1, 1, 0]),
            wire_point(2, 0),
            wire_support(1, 2),
            wire_range(3, 1, 2),
            wire_endpoint(4),
            wire_similarity(5, [1, 0, 0, 1, 1, 0]),
        ],
        &[4],
    );
    let one = SvgOptions {
        max_point_definition_depth: 1,
        ..SvgOptions::default()
    };
    assert!(matches!(
        import_svg_document_with_options(&input, one),
        Err(SvgError::SizeOverflow {
            limit: "configured exact point-definition depth"
        })
    ));
    assert!(
        import_svg_document_with_options(
            &input,
            SvgOptions {
                max_point_definition_depth: 2,
                ..one
            }
        )
        .is_ok()
    );
    let mut nodes = vec![wire_point(0, 0)];
    for i in 0..300 {
        nodes.push(wire_similarity(i, [1, 0, 0, 1, 1, 0]));
    }
    nodes.extend([
        wire_point(301, 0),
        wire_support(300, 301),
        wire_range(302, 300, 301),
    ]);
    let deep = wire(nodes, &[303]);
    assert!(matches!(
        import_svg_document(&deep),
        Err(SvgError::SizeOverflow {
            limit: "configured exact point-definition depth"
        })
    ));
    assert!(
        import_svg_document_with_options(
            &deep,
            SvgOptions {
                max_point_definition_depth: 300,
                ..one
            }
        )
        .is_ok()
    );
    let mut point = fiber();
    for _ in 0..8 {
        point = point.rational_image(&translation()).unwrap();
    }
    let end = point.rational_image(&translation()).unwrap();
    let model = geometry(CurvePath2::try_new(vec![Curve2::try_line(point, end).unwrap()]).unwrap());
    assert!(matches!(
        export_svg_document_with_options(&model, one),
        Err(SvgError::SizeOverflow {
            limit: "configured exact point-definition depth"
        })
    ));
    let larger = SvgOptions {
        max_point_definition_depth: 9,
        ..one
    };
    let encoded = export_svg_document_with_options(&model, larger).unwrap();
    assert_eq!(
        export_svg_document_with_options(
            &import_svg_document_with_options(&encoded, larger).unwrap(),
            larger
        )
        .unwrap(),
        encoded
    );
    let leaf = wire(
        vec![
            wire_point(0, 0),
            wire_point(1, 0),
            wire_support(0, 1),
            wire_range(2, 0, 1),
        ],
        &[3],
    );
    assert!(
        import_svg_document_with_options(
            &leaf,
            SvgOptions {
                max_point_definition_depth: 0,
                ..one
            }
        )
        .is_ok()
    );
}
/// Read the big-endian table length immediately after the HCP4 magic in the hex metadata.
fn record_count(text: &str) -> usize {
    let metadata = text
        .split("data-hypercurve-path=\"")
        .nth(1)
        .unwrap()
        .split('"')
        .next()
        .unwrap();
    assert!(metadata.starts_with("4:"));
    usize::from_str_radix(&metadata[10..18], 16).unwrap()
}
/// Bound record growth for 4, 8 and 16 successive map prefixes and retry both byte-limited codec directions.
#[test]
fn shared_rational_map_prefixes_stay_linear_and_byte_exhaustion_recovers() {
    let mut counts = Vec::new();
    for n in [4usize, 8, 16] {
        let mut point = fiber();
        let mut curves = Vec::new();
        for _ in 0..n {
            let next = point.rational_image(&translation()).unwrap();
            curves.push(Curve2::try_line(point, next.clone()).unwrap());
            point = next;
        }
        let model = geometry(CurvePath2::try_new(curves).unwrap());
        let text = export_svg_document(&model).unwrap();
        let count = record_count(&text);
        counts.push(count);
        println!(
            "{n} mapped spans: {count} definition records, {} bytes",
            text.len()
        );
        assert!(
            count <= 4 * n + 8,
            "shared prefixes must not expand into repeated definition trees"
        );
        assert_eq!(
            export_svg_document(&import_svg_document(&text).unwrap()).unwrap(),
            text
        );
        let small = SvgOptions {
            max_extension_bytes: 64,
            ..SvgOptions::default()
        };
        assert!(matches!(
            export_svg_document_with_options(&model, small),
            Err(SvgError::SizeOverflow { .. })
        ));
        assert!(matches!(
            import_svg_document_with_options(&text, small),
            Err(SvgError::SizeOverflow { .. })
        ));
        assert_eq!(export_svg_document(&model).unwrap(), text);
        assert!(import_svg_document(&text).is_ok());
    }
    assert!(counts[1] <= 2 * counts[0] + 8 && counts[2] <= 2 * counts[1] + 8);
}

/// Verify signed 3–4–5 tangent and normal displacements with each traversal, origin and endpoint choice.
#[test]
fn chord_displacements_preserve_direction_origin_translation_and_source() {
    let beta: CurveParameter2 = selected(7).into();
    let first = at(&beta, 0.into(), 0.into());
    let last = at(&beta, 3.into(), 4.into());
    let forward = Curve2::try_line(first, last).unwrap();
    for reversed in [false, true] {
        let source = if reversed {
            forward.reversed().unwrap()
        } else {
            forward.clone()
        };
        for left_normal in [false, true] {
            for distance in [q(5, 2), q(-5, 2), Real::zero()] {
                for explicit_origin in [false, true] {
                    let origin = explicit_origin.then(|| at(&beta, (-2).into(), 7.into()));
                    let mut points = Vec::new();
                    let mut expected = Vec::new();
                    for at_end in [false, true] {
                        let (ox, oy) = if explicit_origin {
                            (-2, 7)
                        } else if at_end != reversed {
                            (3, 4)
                        } else {
                            (0, 0)
                        };
                        let (dx, dy) = if left_normal { (-4, 3) } else { (3, 4) };
                        let sign = if reversed { -1 } else { 1 };
                        let x = Real::from(ox) + &distance * q(sign * dx, 5) + q(7, 3);
                        let y = Real::from(oy) + &distance * q(sign * dy, 5) - q(1, 2);
                        expected.push(at(&beta, x, y));
                        points.push(
                            CurvePointDefinition2::ChordDisplacement {
                                source: source.clone(),
                                origin: origin.clone(),
                                at_end,
                                distance: distance.clone(),
                                translation: [q(7, 3), q(-1, 2)],
                                left_normal,
                            }
                            .into_point()
                            .unwrap(),
                        );
                    }
                    // An arbitrary origin intentionally makes both endpoint
                    // selections coincide; use a distinct fixed endpoint.
                    if explicit_origin {
                        points[1] = at(&beta, 20.into(), 20.into());
                        expected[1] = points[1].clone();
                    }
                    let text = document(
                        CurvePath2::try_new(vec![
                            Curve2::try_line(points[0].clone(), points[1].clone()).unwrap(),
                        ])
                        .unwrap(),
                    );
                    let replay = import_svg_document(&text).unwrap();
                    let curve = &replay.paths()[0].curves()[0];
                    for (point, expected) in [curve.start(), curve.end()].iter().zip(&expected) {
                        assert!(point.coincides_with(expected).unwrap());
                    }
                    let CurvePointDefinition2::ChordDisplacement {
                        source: retained,
                        origin: retained_origin,
                        distance: retained_distance,
                        translation,
                        left_normal: retained_normal,
                        ..
                    } = curve.start().definition().unwrap()
                    else {
                        panic!("retain displacement definition")
                    };
                    assert!(retained.start().coincides_with(&source.start()).unwrap());
                    assert!(retained.end().coincides_with(&source.end()).unwrap());
                    assert_eq!(retained_distance, distance);
                    assert_eq!(translation, [q(7, 3), q(-1, 2)]);
                    assert_eq!(retained_normal, left_normal);
                    assert_eq!(retained_origin.is_some(), explicit_origin);
                    if let (Some(a), Some(b)) = (retained_origin, &origin) {
                        assert!(a.coincides_with(b).unwrap());
                    }
                    assert_eq!(document(replay.paths()[0].clone()), text);
                }
            }
        }
    }
}

/// Encode a 5/2 displacement and its fixed translation from the supplied chord and optional origin.
fn wire_displacement(source: u32, origin: Option<u32>, left_normal: bool) -> Vec<u8> {
    let mut bytes = vec![18];
    bytes.extend_from_slice(&source.to_be_bytes());
    bytes.push(u8::from(origin.is_some()));
    if let Some(origin) = origin {
        bytes.extend_from_slice(&origin.to_be_bytes());
    }
    for value in [q(5, 2), q(7, 3), q(-1, 2)] {
        wire_real(&mut bytes, value);
    }
    bytes.push(u8::from(left_normal));
    bytes
}
/// Choose the start or end evaluation of a shared displacement recipe.
fn wire_displaced_point(recipe: u32, at_end: bool) -> Vec<u8> {
    let mut bytes = vec![19];
    bytes.extend_from_slice(&recipe.to_be_bytes());
    bytes.push(u8::from(at_end));
    bytes
}

/// Reject mistyped recipes and recover two translated endpoints from one depth-charged normal displacement.
#[test]
fn displacement_recipes_validate_references_and_share_endpoint_selections() {
    let nodes = vec![
        wire_point(0, 0),
        wire_point(3, 4),
        wire_support(0, 1),
        wire_range(2, 0, 1),
    ];
    for invalid_node in [
        wire_displacement(0, None, true),
        wire_displacement(4, None, true),
        wire_displacement(3, Some(2), true),
        wire_displacement(3, Some(4), true),
        wire_displaced_point(3, false),
        wire_displaced_point(4, false),
    ] {
        let mut nodes = nodes.clone();
        nodes.push(invalid_node);
        assert!(matches!(
            import_svg_document(&wire(nodes, &[])),
            Err(SvgError::MalformedInput(_))
        ));
    }
    let mut nodes = nodes;
    nodes.extend([
        wire_displacement(3, None, true),
        wire_displaced_point(4, false),
        wire_displaced_point(4, true),
        wire_support(5, 6),
        wire_range(7, 5, 6),
    ]);
    let input = wire(nodes, &[8]);
    let zero = SvgOptions {
        max_point_definition_depth: 0,
        ..SvgOptions::default()
    };
    assert!(matches!(
        import_svg_document_with_options(&input, zero),
        Err(SvgError::SizeOverflow {
            limit: "configured exact point-definition depth"
        })
    ));
    let model = import_svg_document(&input).unwrap();
    let curve = &model.paths()[0].curves()[0];
    for (point, (x, y)) in [curve.start(), curve.end()]
        .iter()
        .zip([(q(1, 3), 1.into()), (q(10, 3), 5.into())])
    {
        assert!(point.coincides_with(&Point2::new(x, y).into()).unwrap());
    }
    let text = export_svg_document(&model).unwrap();
    assert_eq!(
        record_count(&text),
        9,
        "one source range and displacement recipe serve both endpoints"
    );
    assert_eq!(
        export_svg_document(&import_svg_document(&text).unwrap()).unwrap(),
        text
    );
}

/// Decode both historical endpoint bits for one explicit-origin recipe.
/// The chosen point and its re-exported graph are identical in both cases.
#[test]
fn explicit_origin_displacement_canonicalizes_both_wire_selectors() {
    let canonical = [false, true].map(|at_end| {
        let nodes = vec![
            wire_point(0, 0),
            wire_point(3, 4),
            wire_support(0, 1),
            wire_range(2, 0, 1),
            wire_point(7, 11),
            wire_displacement(3, Some(4), true),
            wire_displaced_point(5, at_end),
            wire_point(20, 20),
            wire_support(6, 7),
            wire_range(8, 6, 7),
        ];
        let model = import_svg_document(&wire(nodes, &[9])).unwrap();
        let start = model.paths()[0].curves()[0].start();
        // (7,11) + (5/2)*(-4/5,3/5) + (7/3,-1/2).
        assert!(
            start
                .coincides_with(&Point2::new(q(22, 3), 12.into()).into())
                .unwrap()
        );
        assert!(matches!(
            start.definition().unwrap(),
            CurvePointDefinition2::ChordDisplacement {
                origin: Some(_),
                at_end: false,
                ..
            }
        ));
        export_svg_document(&model).unwrap()
    });
    assert_eq!(canonical[0], canonical[1]);
}

/// Validate reference kinds and poles, then recover both independent fiber ordinates and their denominators.
#[test]
fn rational_query_pair_records_replay_both_sources_and_original_guards() {
    let pair = |references: [u32; 2], second_denominator: BivariatePolynomial| {
        let mut bytes = vec![26];
        for (reference, denominator) in references
            .into_iter()
            .zip([polynomial(&[&[1]]), second_denominator])
        {
            bytes.extend_from_slice(&reference.to_be_bytes());
            wire_polynomial(&mut bytes, &polynomial(&[&[0, 1]]));
            wire_polynomial(&mut bytes, &denominator);
        }
        bytes
    };
    for nodes in [
        vec![wire_parameter(0), pair([0, 0], polynomial(&[&[1]]))],
        vec![wire_point(0, 0), pair([0, 1], polynomial(&[&[1]]))],
        vec![
            wire_point(0, 0),
            pair([0, 2], polynomial(&[&[1]])),
            wire_point(1, 1),
        ],
    ] {
        assert!(matches!(
            import_svg_document(&wire(nodes, &[])),
            Err(SvgError::MalformedInput(_))
        ));
    }
    invalid(&wire(
        vec![wire_point(0, 2), pair([0, 0], polynomial(&[&[-2, 1]]))],
        &[],
    ));
    // A valid unused record is still admitted before the nonempty path.
    let text = wire(
        vec![
            wire_point(0, 2),
            pair([0, 0], polynomial(&[&[1]])),
            wire_point(3, 2),
            wire_support(0, 2),
            wire_range(3, 0, 2),
        ],
        &[4],
    );
    assert_eq!(import_svg_document(&text).unwrap().paths().len(), 1);

    // Select the positive roots on independent fibers. The coordinate pair
    // reads the first ordinate and half of the second one.
    let used = wire(
        vec![
            wire_parameter(0),
            wire_fiber(0, &polynomial(&[&[-2, 0, 1]]), 1.into(), 2.into(), None),
            wire_fiber(0, &polynomial(&[&[-3, 0, 1]]), 1.into(), 2.into(), None),
            pair([1, 2], polynomial(&[&[2]])),
            wire_point(3, 2),
            wire_support(3, 4),
            wire_range(5, 3, 4),
        ],
        &[6],
    );
    let geometry = import_svg_document(&used).unwrap();
    let saved = export_svg_document(&geometry).unwrap();
    let replay = import_svg_document(&saved).unwrap();
    for model in [&geometry, &replay] {
        let point = model.paths()[0].start();
        let expected = Point2::new(
            Real::from(2).sqrt().unwrap(),
            Real::from(3).sqrt().unwrap() * q(1, 2),
        );
        assert!(point.coincides_with(&expected.into()).unwrap());
        let CurvePointDefinition2::RationalQueryPair {
            sources,
            denominators,
            ..
        } = point.definition().unwrap()
        else {
            panic!("joined point must retain both ordinate queries");
        };
        assert_eq!(denominators, [polynomial(&[&[1]]), polynomial(&[&[2]])]);
        for (source, n) in sources.iter().zip([2, 3]) {
            assert!(
                source
                    .coincides_with(
                        &Point2::new(Real::zero(), Real::from(n).sqrt().unwrap()).into()
                    )
                    .unwrap()
            );
        }
    }
}

/// Check source, denominator and depth even for a query parameter absent from the output path.
#[test]
fn query_parameter_records_validate_references_guards_and_depth_before_use() {
    let query = |reference: u32, denominator: BivariatePolynomial| {
        let mut bytes = vec![27];
        bytes.extend_from_slice(&reference.to_be_bytes());
        wire_polynomial(&mut bytes, &polynomial(&[&[0, 1]]));
        wire_polynomial(&mut bytes, &denominator);
        bytes
    };
    for nodes in [
        vec![wire_parameter(0), query(0, polynomial(&[&[1]]))],
        vec![query(0, polynomial(&[&[1]]))],
        vec![query(1, polynomial(&[&[1]])), wire_point(0, 2)],
    ] {
        assert!(matches!(
            import_svg_document(&wire(nodes, &[])),
            Err(SvgError::MalformedInput(_))
        ));
    }
    invalid(&wire(
        vec![wire_point(0, 2), query(0, polynomial(&[&[-2, 1]]))],
        &[],
    ));
    let text = wire(
        vec![
            wire_point(0, 2),
            query(0, polynomial(&[&[1]])),
            wire_point(3, 2),
            wire_support(0, 2),
            wire_range(3, 0, 2),
        ],
        &[4],
    );
    let small = SvgOptions {
        max_point_definition_depth: 0,
        ..SvgOptions::default()
    };
    assert!(matches!(
        import_svg_document_with_options(&text, small),
        Err(SvgError::SizeOverflow {
            limit: "configured exact point-definition depth"
        })
    ));
    assert_eq!(import_svg_document(&text).unwrap().paths().len(), 1);
}

/// Restrict a parabola by half a selected cubic ordinate and verify its endpoint relations before further splitting.
#[test]
fn query_parameter_over_original_fiber_survives_reexport() {
    let mut query = vec![27];
    query.extend_from_slice(&1_u32.to_be_bytes());
    wire_polynomial(&mut query, &polynomial(&[&[0, 1]]));
    wire_polynomial(&mut query, &polynomial(&[&[2]]));
    let mut curve = vec![0, 2];
    for coordinate in [
        Real::zero(),
        Real::zero(),
        q(1, 2),
        Real::zero(),
        Real::one(),
        Real::one(),
    ] {
        wire_real(&mut curve, coordinate);
    }
    let mut restriction = vec![4];
    for reference in [3_u32, 4, 2] {
        restriction.extend_from_slice(&reference.to_be_bytes());
    }
    restriction.push(0);
    let text = wire(
        vec![
            wire_parameter(2),
            wire_fiber(
                0,
                &polynomial(&[&[0, 0, 0, 1], &[-1]]),
                1.into(),
                2.into(),
                None,
            ),
            query,
            curve,
            wire_parameter(0),
            restriction,
        ],
        &[5],
    );
    let imported = import_svg_document(&text).expect("valid source query record imports");
    let endpoint = imported.paths()[0].end();
    assert_eq!(
        endpoint
            .rational_form(polynomial(&[&[0, -1], &[], &[1]]), polynomial(&[&[1]]))
            .unwrap()
            .compare_to_real(&Real::zero())
            .unwrap(),
        Ordering::Equal
    );
    assert_eq!(
        endpoint
            .rational_form(polynomial(&[&[0], &[], &[], &[4]]), polynomial(&[&[1]]))
            .unwrap()
            .compare_to_real(&Real::one())
            .unwrap(),
        Ordering::Equal
    );
    let saved =
        export_svg_document(&imported).expect("an admitted query parameter must remain exportable");
    let replay = import_svg_document(&saved).unwrap();
    assert!(replay.paths()[0].end().coincides_with(&endpoint).unwrap());
    let curve = &replay.paths()[0].curves()[0];
    let middle = curve
        .parameter_domain()
        .end()
        .affine_image(&q(1, 2), &Real::zero())
        .unwrap();
    let (first, second) = curve.split_at(middle).unwrap();
    assert!(first.end().coincides_with(&second.start()).unwrap());
}

/// Validate coefficient queries and their isolator before accepting the positive square root of two.
#[test]
fn selected_coefficient_root_records_validate_source_guards_and_selection() {
    let root = |reference: u32, denominator: BivariatePolynomial, lower: Real, upper: Real| {
        let mut bytes = vec![28];
        bytes.extend_from_slice(&3_u32.to_be_bytes());
        for numerator in [
            polynomial(&[&[-2]]),
            polynomial(&[&[0]]),
            polynomial(&[&[1]]),
        ] {
            bytes.extend_from_slice(&reference.to_be_bytes());
            wire_polynomial(&mut bytes, &numerator);
            wire_polynomial(&mut bytes, &denominator);
        }
        wire_real(&mut bytes, lower);
        wire_real(&mut bytes, upper);
        bytes.push(0);
        bytes
    };
    for nodes in [
        vec![root(0, polynomial(&[&[1]]), 1.into(), 2.into())],
        vec![
            wire_parameter(0),
            root(0, polynomial(&[&[1]]), 1.into(), 2.into()),
        ],
        vec![
            root(1, polynomial(&[&[1]]), 1.into(), 2.into()),
            wire_point(0, 0),
        ],
    ] {
        assert!(matches!(
            import_svg_document(&wire(nodes, &[])),
            Err(SvgError::MalformedInput(_))
        ));
    }
    for (denominator, lower, upper) in [
        (polynomial(&[&[0]]), Real::one(), Real::from(2)),
        (polynomial(&[&[1]]), Real::from(2), Real::from(3)),
        (polynomial(&[&[1]]), Real::from(-2), Real::from(2)),
    ] {
        // Even unused definitions must be checked; invalid roots are not empty geometry.
        invalid(&wire(
            vec![wire_point(0, 0), root(0, denominator, lower, upper)],
            &[],
        ));
    }
    let text = wire(
        vec![
            wire_point(0, 0),
            root(0, polynomial(&[&[1]]), 1.into(), 2.into()),
            wire_point(3, 0),
            wire_support(1, 2),
            wire_range(3, 1, 2),
        ],
        &[4],
    );
    let geometry = import_svg_document(&text).unwrap();
    let point = geometry.paths()[0].curves()[0].start();
    assert_eq!(
        point
            .rational_form(polynomial(&[&[-2], &[], &[1]]), polynomial(&[&[1]]))
            .unwrap()
            .compare_to_real(&Real::zero())
            .unwrap(),
        Ordering::Equal
    );
    assert_eq!(
        point
            .affine_form(1.into(), 0.into(), 0.into())
            .compare_to_real(&Real::zero())
            .unwrap(),
        Ordering::Greater
    );
}

/// Apply an oblique similarity to a displaced selected chord and check independent endpoint, split and projection equations.
#[test]
fn oblique_chord_displacement_replays_before_independent_split_and_projection() {
    let beta: CurveParameter2 = selected(7).into();
    let source =
        Curve2::try_line(at(&beta, 0.into(), 0.into()), at(&beta, 3.into(), 4.into())).unwrap();
    let displaced = |at_end| {
        CurvePointDefinition2::ChordDisplacement {
            source: source.clone(),
            origin: None,
            at_end,
            distance: q(5, 2),
            translation: [q(7, 3), q(-1, 2)],
            left_normal: false,
        }
        .into_point()
        .unwrap()
    };
    let transform = Similarity2::try_from_real_affine(
        3.into(),
        (-4).into(),
        4.into(),
        3.into(),
        2.into(),
        (-1).into(),
    )
    .unwrap();
    let curve = Curve2::try_line(displaced(false), displaced(true))
        .unwrap()
        .transform_similarity(&transform)
        .unwrap();
    let text = document(CurvePath2::try_new(vec![curve]).unwrap());
    for policy in [
        PredicatePolicy::STRICT,
        PredicatePolicy::APPROXIMATE_512,
        PredicatePolicy::STRICT,
    ] {
        let outcome = hypercurve::evaluate_under(policy, || {
            let replay = import_svg_document(&text).unwrap();
            let curve = &replay.paths()[0].curves()[0];
            // Independent coefficients of S(beta+23/6,3/2), with
            // displacement vector S(3,4)=(-7,24), not transformed wrappers.
            let independent: CurveParameter2 = selected(7).into();
            let expected = |x, y| independent.affine_point(3.into(), x, 4.into(), y).unwrap();
            assert!(
                curve
                    .start()
                    .coincides_with(&expected(q(15, 2), q(113, 6)))
                    .unwrap()
            );
            assert!(
                curve
                    .end()
                    .coincides_with(&expected(q(1, 2), q(257, 6)))
                    .unwrap()
            );
            let midpoint = expected(4.into(), q(185, 6));
            // A vertical displacement cannot lie on the line with direction (−7,24).
            let off_line = expected(4.into(), q(185, 6) + Real::from(2).powi_i64(-80).unwrap());
            assert!(matches!(curve.point_locations(&off_line).unwrap(),
                CurvePointLocations2::Locations(visits) if visits.is_empty()));

            let CurvePointLocations2::Locations(locations) =
                curve.point_locations(&midpoint).unwrap()
            else {
                panic!("one independent incident point")
            };
            assert_eq!(locations.len(), 1);
            let (first, second) = curve
                .split_at(locations[0].parameter().unwrap().clone())
                .unwrap();
            assert!(first.end().coincides_with(&midpoint).unwrap());
            assert!(second.start().coincides_with(&midpoint).unwrap());
            let path = CurvePath2::try_new(vec![first, second]).unwrap();
            let again = import_svg_document(&document(path)).unwrap();
            let [path] = again.paths() else {
                panic!("expected one split path")
            };
            let [first, second] = path.curves() else {
                panic!("expected two oriented pieces")
            };
            assert!(
                first
                    .start()
                    .coincides_with(&expected(q(15, 2), q(113, 6)))
                    .unwrap()
            );
            assert!(first.end().coincides_with(&midpoint).unwrap());
            assert!(second.start().coincides_with(&midpoint).unwrap());
            assert!(
                second
                    .end()
                    .coincides_with(&expected(q(1, 2), q(257, 6)))
                    .unwrap()
            );
            let projection = path
                .project_to_finite_polyline(
                    &hypercurve::FiniteProjectionOptions::try_new(1e-6).unwrap(),
                )
                .unwrap();
            let b = 0.5_f64.powf(1.0 / 7.0);
            let endpoints = [
                projection.points().first().unwrap(),
                projection.points().last().unwrap(),
            ];
            for (point, [x, y]) in endpoints.into_iter().zip([
                [3.0 * b + 7.5, 4.0 * b + 113.0 / 6.0],
                [3.0 * b + 0.5, 4.0 * b + 257.0 / 6.0],
            ]) {
                assert!((point[0] - x).abs() < 1e-10 && (point[1] - y).abs() < 1e-10);
            }
            assert_eq!(document(replay.paths()[0].clone()), text);
        });
        assert_eq!(outcome.certainty(), CurveCertainty::Certified);
    }
}
