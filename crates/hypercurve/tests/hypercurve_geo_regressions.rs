//! Regression tests adapted from Geo and JTS-inspired Geo cases.
//!
//! The source suites exercise linear polygon topology. These tests keep the
//! same line-only geometry so the cases map directly to `hypercurve` contours
//! and regions. Segment contacts are replayed at both exact parameters.
//! Polygon Booleans are compared with Geo at selected off-boundary samples.

mod support;
use geo::{BooleanOps as _, Contains as _, Coord, LineString, MultiPolygon, Point, Polygon};
use hypercurve::{
    BooleanOp, BulgeVertex2, Contour2, CurveRegion2, FillRule, IntersectionKind,
    LineLineIntersection, LineSeg2, Point2, PredicatePolicy, Real, RegionPointLocation,
};
use support::IntoCertified;

/// Cartesian position for an authored vertex or an exact contact.
type HPoint = Point2;
/// Scalar holding the exact binary value of a fixture ordinate.
type HReal = Real;
/// Closed nonzero-fill loop assembled from straight segments.
type HContour = Contour2;
/// Regularized filled operand or Boolean result used for point classification.
type HRegion = CurveRegion2;

/// Convert the finite binary64 input exactly. A nonfinite fixture value fails the test.
fn s(value: f64) -> HReal {
    HReal::try_from(value).unwrap()
}

/// Build a point from two independently converted fixture coordinates.
fn p(x: f64, y: f64) -> HPoint {
    HPoint::new(s(x), s(y))
}

/// Set zero bulge so the edge from this vertex to the next vertex is straight.
fn vertex(x: f64, y: f64) -> BulgeVertex2 {
    BulgeVertex2::new(p(x, y), s(0.0))
}

/// Require strict predicate decisions for the Hypercurve fixture operations.
fn policy() -> PredicatePolicy {
    PredicatePolicy::STRICT
}

/// Drop a repeated closing coordinate and construct the implicit closing edge
/// using nonzero winding. Invalid vertex sequences fail fixture construction.
fn contour(coords: &[(f64, f64)]) -> HContour {
    let mut vertices: Vec<_> = coords.iter().map(|&(x, y)| vertex(x, y)).collect();
    if vertices.len() > 1 && coords.first() == coords.last() {
        vertices.pop();
    }
    Contour2::from_bulge_vertices_with_fill_rule(&vertices, FillRule::NonZero).unwrap()
}

/// Construct a certified native region with the supplied material and hole roles.
fn region_from_rings(materials: &[&[(f64, f64)]], holes: &[&[(f64, f64)]]) -> HRegion {
    crate::support::under(&policy(), || {
        CurveRegion2::try_from_native_contours(
            materials.iter().map(|ring| contour(ring)).collect(),
            holes.iter().map(|ring| contour(ring)).collect(),
        )
    })
    .unwrap()
    .into_certified()
}

/// Return the certified classification, preserving the distinction between a boundary and the interior.
fn location(region: &HRegion, point: HPoint) -> RegionPointLocation {
    crate::support::under(&policy(), || region.classify_point(&point.into()))
        .unwrap()
        .into_certified()
}

/// Build an exterior-only Geo polygon from the original binary64 ring for sample comparisons.
fn geo_polygon(ring: &[(f64, f64)]) -> Polygon<f64> {
    Polygon::new(
        LineString::from(
            ring.iter()
                .copied()
                .map(|(x, y)| Coord { x, y })
                .collect::<Vec<_>>(),
        ),
        Vec::new(),
    )
}

/// Construct a directed segment from the finite coordinate pairs. A zero-length fixture fails.
fn line(start: (f64, f64), end: (f64, f64)) -> LineSeg2 {
    LineSeg2::try_new(p(start.0, start.1), p(end.0, end.1)).unwrap()
}

/// Intersect two directed fixture segments under strict policy. For every claimed
/// contact, verify both finite-segment parameters against the same exact point.
fn line_relation(first: LineSeg2, second: LineSeg2) -> LineLineIntersection {
    let result = support::under(&policy(), || first.intersect_line(&second))
        .unwrap()
        .into_certified();
    let replay = |segment: &LineSeg2, t: &Real, point: &Point2| {
        assert!(
            t.certified_cmp_until(&Real::zero(), Real::DEFAULT_COMPARISON_FLOOR)
                .ordering()
                .unwrap()
                .is_ge()
                && t.certified_cmp_until(&Real::one(), Real::DEFAULT_COMPARISON_FLOOR)
                    .ordering()
                    .unwrap()
                    .is_le()
        );
        assert_eq!(&segment.point_at(t.clone()).unwrap(), point);
    };
    match &result {
        LineLineIntersection::Point {
            point,
            a_param,
            b_param,
            kind,
        } => {
            replay(&first, a_param, point);
            replay(&second, b_param, point);
            let endpoint = [a_param, b_param]
                .into_iter()
                .any(|t| t == &Real::zero() || t == &Real::one());
            assert_eq!(
                *kind,
                if endpoint {
                    IntersectionKind::Endpoint
                } else {
                    IntersectionKind::Crossing
                }
            );
        }
        LineLineIntersection::Overlap {
            segment,
            a_range,
            b_range,
        } => {
            for (source, range) in [(&first, a_range), (&second, b_range)] {
                replay(source, range.start(), segment.start());
                replay(source, range.end(), segment.end());
            }
        }
        LineLineIntersection::None => {}
        LineLineIntersection::Uncertain { reason } => {
            panic!("unresolved rational segment relation: {reason:?}")
        }
    }
    result
}

/// Compare each displayed coordinate to the historical binary64 reference using its absolute tolerance.
fn assert_point_close(actual: &HPoint, expected: (f64, f64), tolerance: f64) {
    let actual = (
        actual.x().to_f64_lossy().unwrap(),
        actual.y().to_f64_lossy().unwrap(),
    );
    assert!(
        (actual.0 - expected.0).abs() <= tolerance && (actual.1 - expected.1).abs() <= tolerance,
        "expected {expected:?}, got {actual:?}",
    );
}

/// Require a single replayed contact and compare its displayed coordinates with the reference.
fn assert_single_line_hit(
    first: ((f64, f64), (f64, f64)),
    second: ((f64, f64), (f64, f64)),
    expected: (f64, f64),
    tolerance: f64,
) {
    let result = line_relation(line(first.0, first.1), line(second.0, second.1));
    let LineLineIntersection::Point { point, .. } = result else {
        panic!("expected a single line intersection point, got {result:?}");
    };
    assert_point_close(&point, expected, tolerance);
}

/// Require disjoint finite segments under strict predicates.
fn assert_no_line_hit(first: ((f64, f64), (f64, f64)), second: ((f64, f64), (f64, f64))) {
    assert_eq!(
        line_relation(line(first.0, first.1), line(second.0, second.1)),
        LineLineIntersection::None
    );
}

/// Require a replayable point contact for a fixture without a reliable reference coordinate.
fn assert_single_line_hit_exists(
    first: ((f64, f64), (f64, f64)),
    second: ((f64, f64), (f64, f64)),
) {
    let result = line_relation(line(first.0, first.1), line(second.0, second.1));
    assert!(
        matches!(result, LineLineIntersection::Point { .. }),
        "expected a single line intersection point, got {result:?}"
    );
}

/// Apply the corresponding Geo set operation to the exterior-only polygons.
fn geo_boolean(first: &Polygon<f64>, second: &Polygon<f64>, op: BooleanOp) -> MultiPolygon<f64> {
    match op {
        BooleanOp::Union => first.union(second),
        BooleanOp::Intersection => first.intersection(second),
        BooleanOp::Difference => first.difference(second),
        BooleanOp::Xor => first.xor(second),
    }
}

/// Check that the strict Hypercurve result agrees with Geo containment at the
/// supplied off-boundary probes. These samples cover only the queried positions.
fn assert_boolean_samples_match_geo(
    first: &[(f64, f64)],
    second: &[(f64, f64)],
    op: BooleanOp,
    samples: &[(f64, f64)],
) {
    let first_region = region_from_rings(&[first], &[]);
    let second_region = region_from_rings(&[second], &[]);
    let first_geo = geo_polygon(first);
    let second_geo = geo_polygon(second);
    let expected = geo_boolean(&first_geo, &second_geo, op);

    let result = crate::support::under(&policy(), || {
        first_region.boolean_region(&second_region, op)
    })
    .unwrap()
    .into_certified();

    for &(x, y) in samples {
        let expected_inside = expected.contains(&Point::new(x, y));
        let actual = location(&result, p(x, y));
        assert_eq!(
            actual,
            if expected_inside {
                RegionPointLocation::Inside
            } else {
                RegionPointLocation::Outside
            },
            "sample ({x}, {y}) differed for {op:?}"
        );
    }
}

/// Check proper crossing, parallel separation, endpoint contact and an oriented overlap with exact endpoints.
#[test]
fn geo_line_intersection_examples_match_hypercurve_topology() {
    let crossing = line_relation(line((0.0, 0.0), (5.0, 5.0)), line((0.0, 5.0), (5.0, 0.0)));
    let LineLineIntersection::Point { point, kind, .. } = crossing else {
        panic!("expected crossing point, got {crossing:?}");
    };
    assert_eq!(kind, IntersectionKind::Crossing);
    assert_eq!(point, p(2.5, 2.5));

    assert_no_line_hit(((0.0, 0.0), (5.0, 5.0)), ((0.0, 1.0), (5.0, 6.0)));

    let endpoint = line_relation(line((0.0, 0.0), (5.0, 5.0)), line((5.0, 5.0), (5.0, 0.0)));
    let LineLineIntersection::Point { point, kind, .. } = endpoint else {
        panic!("expected endpoint point, got {endpoint:?}");
    };
    assert_eq!(kind, IntersectionKind::Endpoint);
    assert_eq!(point, p(5.0, 5.0));

    let overlap = line_relation(line((0.0, 0.0), (5.0, 5.0)), line((3.0, 3.0), (6.0, 6.0)));
    let LineLineIntersection::Overlap { segment, .. } = overlap else {
        panic!("expected collinear overlap, got {overlap:?}");
    };
    assert_eq!(segment.start(), &p(3.0, 3.0));
    assert_eq!(segment.end(), &p(5.0, 5.0));
}

/// Replay the near-endpoint and ill-conditioned JTS-inspired segment cases on the exact binary inputs.
#[test]
fn geo_jts_line_intersection_regressions_are_classified() {
    // These cases come from Geo's JTS-inspired RobustLineIntersector regression
    // tests and stress near-endpoint and large-coordinate line intersections.
    assert_single_line_hit(
        ((163.81867067, -211.31840378), (165.9174252, -214.1665075)),
        ((2.84139601, -57.95412726), (469.59990601, -502.63851732)),
        (163.81867067, -211.31840378),
        1e-8,
    );
    assert_single_line_hit(
        (
            (-58.00593335955, -1.43739086465),
            (-513.86101637525, -457.29247388035),
        ),
        (
            (-215.22279674875, -158.65425425385),
            (-218.1208801283, -160.68343590235),
        ),
        (-215.22279674875, -158.65425425385),
        1e-8,
    );
    assert_no_line_hit(
        ((-42.0, 163.2), (21.2, 265.2)),
        ((-26.2, 188.7), (37.0, 290.7)),
    );
    assert_no_line_hit(
        ((-5.9, 163.1), (76.1, 250.7)),
        ((14.6, 185.0), (96.6, 272.6)),
    );
    assert_single_line_hit(
        (
            (305690.0434123494, 254176.46578338774),
            (305601.9999843455, 254243.19999846347),
        ),
        (
            (305689.6153764265, 254177.33102743194),
            (305692.4999844298, 254171.4999983967),
        ),
        (305690.0434123494, 254176.46578338774),
        1e-7,
    );
    assert_single_line_hit(
        (
            (588743.626135934, 4518924.610969561),
            (588732.2822865889, 4518925.4314047815),
        ),
        (
            (588739.1191384895, 4518927.235700594),
            (588731.7854614238, 4518924.578370095),
        ),
        (588733.8306132929, 4518925.319423238),
        1e-6,
    );
    assert_single_line_hit(
        (
            (588750.7429703881, 4518950.493668233),
            (588748.2060409798, 4518933.9452804085),
        ),
        (
            (588745.824857241, 4518940.742239175),
            (588748.2060437313, 4518933.9452791475),
        ),
        (588748.2060416829, 4518933.945284994),
        1e-6,
    );
    // Geo asserts a normalized surrogate coordinate for this
    // ill-conditioned case. `hypercurve` only needs the topological fact here:
    // the certified line relation is a single crossing, not none or overlap.
    assert_single_line_hit_exists(
        (
            (2089426.5233462777, 1180182.387733969),
            (2085646.6891757075, 1195618.7333999649),
        ),
        (
            (1889281.8148903656, 1997547.0560044837),
            (2259977.3672236, 483675.17050843034),
        ),
    );
    assert_single_line_hit(
        (
            (4348433.262114629, 5552595.478385733),
            (4348440.849387404, 5552599.272022122),
        ),
        (
            (4348433.26211463, 5552595.47838573),
            (4348440.8493874, 5552599.27202212),
        ),
        (4348440.8493874, 5552599.27202212),
        1e-6,
    );
}

/// Distinguish square and triangle edges from exterior probes and verify hole membership with both ring orientations.
#[test]
fn geo_contains_boundary_and_hole_point_cases_match_region_classification() {
    let square = region_from_rings(
        &[&[(-1.0, 1.0), (1.0, 1.0), (1.0, -1.0), (-1.0, -1.0)]],
        &[],
    );
    assert_eq!(location(&square, p(0.0, 0.0)), RegionPointLocation::Inside);
    for point in [(-1.0, 1.0), (-1.0, 0.5), (-1.0, 0.0)] {
        assert_eq!(
            location(&square, p(point.0, point.1)),
            RegionPointLocation::Boundary
        );
    }
    assert_eq!(
        location(&square, p(-2.0, 0.0)),
        RegionPointLocation::Outside
    );

    let triangle = region_from_rings(&[&[(-1.0, 0.0), (0.0, 1.0), (1.0, 0.0)]], &[]);
    for point in [(-0.75, 1.0), (-0.5, 0.5), (0.0, 1.0), (0.75, 1.0)] {
        let expected = if point == (-0.5, 0.5) || point == (0.0, 1.0) {
            RegionPointLocation::Boundary
        } else {
            RegionPointLocation::Outside
        };
        assert_eq!(location(&triangle, p(point.0, point.1)), expected);
    }

    let hollow_ccw_outer = region_from_rings(
        &[&[(-2.0, -2.0), (2.0, -2.0), (2.0, 2.0), (-2.0, 2.0)]],
        &[&[(-1.0, -1.0), (-1.0, 1.0), (1.0, 1.0), (1.0, -1.0)]],
    );
    let hollow_cw_outer = region_from_rings(
        &[&[(-2.0, -2.0), (-2.0, 2.0), (2.0, 2.0), (2.0, -2.0)]],
        &[&[(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]],
    );
    for hollow in [hollow_ccw_outer, hollow_cw_outer] {
        assert_eq!(location(&hollow, p(0.0, 0.0)), RegionPointLocation::Outside);
        assert_eq!(location(&hollow, p(1.5, 0.0)), RegionPointLocation::Inside);
    }
}

/// Compare all four set operations on two triangles meeting at a shared vertex.
#[test]
fn geo_boolean_issue_867_shared_vertex_triangles_match_geo_samples() {
    let first = &[
        (17.724912058920285, -16.37118892052372),
        (18.06452454246989, -17.693907532504),
        (19.09389292605319, -17.924001641855178),
    ];
    let second = &[
        (17.576085274796423, -15.791540153598898),
        (17.19432983818328, -17.499393422066746),
        (18.06452454246989, -17.693907532504),
    ];
    let samples = &[
        (17.72, -16.8),
        (17.55, -16.5),
        (18.4, -17.75),
        (17.8, -17.45),
        (19.0, -17.8),
    ];

    for op in [
        BooleanOp::Union,
        BooleanOp::Intersection,
        BooleanOp::Difference,
        BooleanOp::Xor,
    ] {
        assert_boolean_samples_match_geo(first, second, op, samples);
    }
}

/// Compare five off-boundary probes for each Boolean on the narrow triangle pair.
#[test]
fn geo_boolean_triangle_pair_matches_geo_samples() {
    let first = &[
        (204.0, 287.0),
        (203.69670020700084, 288.2213844497616),
        (200.38308697914755, 288.338793163584),
    ];
    let second = &[
        (210.0, 290.0),
        (204.07584923592933, 288.2701221108328),
        (212.24082541367974, 285.47846008552216),
    ];
    let samples = &[
        (203.8, 288.1),
        (204.2, 288.25),
        (210.0, 289.0),
        (211.0, 286.5),
        (201.0, 287.2),
    ];

    for op in [
        BooleanOp::Union,
        BooleanOp::Intersection,
        BooleanOp::Difference,
        BooleanOp::Xor,
    ] {
        assert_boolean_samples_match_geo(first, second, op, samples);
    }
}
/// Compare union membership after widening the first triangle in the issue 913 fixture.
#[test]
fn geo_issue_913_polygon_union_pair_matches_geo_samples() {
    let first = &[
        (204.0, 287.0),
        (206.69670020700084, 288.2213844497616),
        (200.38308697914755, 288.338793163584),
    ];
    let second = &[
        (210.0, 290.0),
        (204.07584923592933, 288.2701221108328),
        (212.24082541367974, 285.47846008552216),
    ];
    let samples = &[
        (203.8, 288.1),
        (204.2, 288.25),
        (206.0, 288.0),
        (210.0, 289.0),
        (211.0, 286.5),
    ];

    assert_boolean_samples_match_geo(first, second, BooleanOp::Union, samples);
}
