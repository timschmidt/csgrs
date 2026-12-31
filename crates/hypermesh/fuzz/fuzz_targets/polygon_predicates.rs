//! Eight input bytes choose an axial clip, a query point, box extents and two
//! positively sized rectangles. Check closed box membership and distinguish
//! empty, point, segment and area contact in either polygon order.
#![cfg_attr(all(doc, not(test)), doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(
    all(doc, not(test)),
    doc = "\n\n`fn __libfuzzer_sys_run(data: [u8; 8]) -> ()`"
)]
#![cfg_attr(not(test), no_main)]

mod support;

use hypermesh::clip::{ClipResult, ClipSide, clip_polygon, clip_polygon_to_aabb};
use hypermesh::{
    Aabb, Classification, ConvexPolygon, HypermeshError, MeshCertainty, MeshContext,
    PairwiseIntersection, Plane, Point3, PredicatePolicy, classify_point, convex_quad,
    convex_triangle, intersect_polygons,
};
use support::{CONTEXT, certified, p, r};

/// Construct a nonempty xy rectangle and optionally reverse its boundary.
fn rectangle(context: &MeshContext, bounds: [i64; 4], reverse: bool) -> ConvexPolygon {
    let [x0, x1, y0, y1] = bounds;
    let polygon = certified(
        convex_quad(
            context,
            &p(x0, y0, 0),
            &p(x1, y0, 0),
            &p(x1, y1, 0),
            &p(x0, y1, 0),
            0,
            0,
        )
        .unwrap(),
    );
    if reverse { polygon.inverted() } else { polygon }
}

/// Compare the two exact endpoints independently of reported traversal.
fn unordered_segment_matches(actual: [&Point3; 2], expected: [Point3; 2]) -> bool {
    (actual[0] == &expected[0] && actual[1] == &expected[1])
        || (actual[0] == &expected[1] && actual[1] == &expected[0])
}

/// Check dimension and source tag against integer intervals. Point and
/// segment contacts also carry coordinates. An area result supplies only a tag.
fn assert_rectangle_intersection(
    context: &MeshContext,
    left: &ConvexPolygon,
    right: &ConvexPolygon,
    left_bounds: [i64; 4],
    right_bounds: [i64; 4],
) {
    /// Distinct source tag that every nonempty contact must retain.
    const OTHER_POLYGON: usize = 73;
    let outcome = intersect_polygons(context, left, right, OTHER_POLYGON).unwrap();
    assert_eq!(outcome.certainty, MeshCertainty::Certified);

    let [ax0, ax1, ay0, ay1] = left_bounds;
    let [bx0, bx1, by0, by1] = right_bounds;
    let x0 = ax0.max(bx0);
    let x1 = ax1.min(bx1);
    let y0 = ay0.max(by0);
    let y1 = ay1.min(by1);
    match outcome.value {
        PairwiseIntersection::Disjoint => assert!(x0 > x1 || y0 > y1),
        PairwiseIntersection::CoplanarPoint(contact) => {
            assert_eq!(contact.other_polygon_idx, OTHER_POLYGON);
            assert_eq!((x0, y0), (x1, y1));
            assert_eq!(contact.point, p(x0, y0, 0));
        }
        PairwiseIntersection::CoplanarSegment(segment) => {
            assert_eq!(segment.other_polygon_idx, OTHER_POLYGON);
            assert!((x0 == x1 && y0 < y1) || (y0 == y1 && x0 < x1));
            let expected = if x0 == x1 {
                [p(x0, y0, 0), p(x0, y1, 0)]
            } else {
                assert_eq!(y0, y1);
                [p(x0, y0, 0), p(x1, y0, 0)]
            };
            assert!(unordered_segment_matches(
                [&segment.v0, &segment.v1],
                expected
            ));
        }
        PairwiseIntersection::CoplanarOverlap(overlap) => {
            assert_eq!(overlap.other_polygon_idx, OTHER_POLYGON);
            assert!(x0 < x1 && y0 < y1);
        }
        PairwiseIntersection::NonCoplanarPoint(_) | PairwiseIntersection::NonCoplanarSegment(_) => {
            panic!("coplanar rectangles produced a non-coplanar intersection")
        }
    }
}

/// Compare an xy cycle up to cyclic shift, preserving winding and every
/// vertex. A missing face must expose no vertices. For a surviving face
/// check the original mesh and polygon labels as well as validity.
fn assert_cycle(polygon: &ConvexPolygon, source: isize, expected: &[[i64; 2]]) {
    assert_eq!(polygon.vertex_count(), expected.len());
    let mut actual = certified(polygon.vertices(&CONTEXT).unwrap());
    if expected.is_empty() {
        assert!(actual.is_empty());
        return;
    }
    assert!(certified(polygon.is_valid(&CONTEXT).unwrap()));
    assert_eq!((polygon.mesh_index, polygon.polygon_index), (0, source));
    let expected = expected
        .iter()
        .map(|&[x, y]| p(x, y, 0))
        .collect::<Vec<_>>();
    let start = actual
        .iter()
        .position(|q| q == &expected[0])
        .expect("missing corner");
    actual.rotate_left(start);
    assert_eq!(actual, expected);
}

/// The diagonal lies on x + y = 2. For cuts in −3..=3 the only
/// tangent in xy is y = −3. Only the positive side retains area.
/// The wholly coplanar z = 0 cut keeps the source on the left.
fn check_triangle_cut(cut: &ClipResult, axis: usize, s: i64) {
    let [a, b, c] = [[-4, -3], [5, -3], [-4, 6]];
    let (left, right): (&[_], &[_]) = match axis {
        0 => (&[a, [s, -3], [s, 2 - s], c], &[[s, -3], b, [s, 2 - s]]),
        1 if s == -3 => (&[], &[a, b, c]),
        1 => (&[a, b, [2 - s, s], [-4, s]], &[[-4, s], [2 - s, s], c]),
        2 if s >= 0 => (&[a, b, c], &[]),
        2 => (&[], &[a, b, c]),
        _ => unreachable!(),
    };
    let side = if right.is_empty() {
        ClipSide::Left
    } else if left.is_empty() {
        ClipSide::Right
    } else {
        ClipSide::Both
    };
    assert_eq!(cut.side, side);
    assert_cycle(&cut.left, 0, left);
    assert_cycle(&cut.right, 0, right);
}

/// Intersect the source rectangle with a box of radius 1..=4 whose
/// upper endpoint on one axis was replaced. A zero-width xy section
/// has no polygonal area. A z endpoint on the face includes the face.
fn check_box_cut(polygon: &ConvexPolygon, extent: i64, axis: usize, upper: i64) {
    let x0 = -extent;
    let y0 = (-extent).max(-3);
    let x1 = if axis == 0 { upper } else { extent };
    let y1 = if axis == 1 { upper } else { extent };
    if x0 >= x1 || y0 >= y1 || (axis == 2 && upper < 0) {
        assert_cycle(polygon, 1, &[]);
    } else {
        assert_cycle(polygon, 1, &[[x0, y0], [x1, y0], [x1, y1], [x0, y1]]);
    }
}

/// Compare exact plane cuts, box intersections, containment and rectangle contacts.
fn check_polygons(data: [u8; 8]) {
    let split_axis = usize::from(data[0] % 3);
    let split_value = i64::from(data[1] % 7) - 3;
    let [x, y, z] = [data[2], data[3], data[4]].map(|byte| i64::from(byte % 9) - 4);
    let query = p(x, y, z);
    let triangle = certified(
        convex_triangle(&CONTEXT, &p(-4, -3, 0), &p(5, -3, 0), &p(-4, 6, 0), 0, 0).unwrap(),
    );
    let quad = certified(
        convex_quad(
            &CONTEXT,
            &p(-4, -3, 0),
            &p(5, -3, 0),
            &p(5, 6, 0),
            &p(-4, 6, 0),
            0,
            1,
        )
        .unwrap(),
    );
    assert!(certified(triangle.is_valid(&CONTEXT).unwrap()));
    assert!(certified(quad.is_valid(&CONTEXT).unwrap()));
    assert_eq!(certified(triangle.vertices(&CONTEXT).unwrap()).len(), 3);
    assert_eq!(certified(quad.vertices(&CONTEXT).unwrap()).len(), 4);

    let split = Plane::axis_aligned(split_axis, r(split_value));
    let expression = split.expression_at_point(&query);
    let classification = certified(classify_point(&CONTEXT, &query, &split).unwrap());
    assert_eq!(
        classification == Classification::On,
        expression.definitely_zero()
    );
    let delta = [x, y, z][split_axis] - split_value;
    assert_eq!(expression, r(delta));
    assert_eq!(
        classification,
        match delta.cmp(&0) {
            std::cmp::Ordering::Less => Classification::Negative,
            std::cmp::Ordering::Equal => Classification::On,
            std::cmp::Ordering::Greater => Classification::Positive,
        }
    );
    assert_eq!(split.inverted().inverted(), split);
    assert_eq!(
        certified(split.axis_split_value(&CONTEXT).unwrap()),
        Some((split_axis, r(split_value)))
    );
    let _ = split.as_projective();

    let clipped = certified(clip_polygon(&CONTEXT, &triangle, &split).unwrap());
    check_triangle_cut(&clipped, split_axis, split_value);

    let extent = i64::from(data[5] % 4) + 1;
    let bounds = Aabb::new(p(-extent, -extent, -1), p(extent, extent, 1));
    let half_extent = if split_axis == 2 { 1 } else { extent };
    assert_eq!(bounds.extent(split_axis), r(2 * half_extent));
    assert_eq!(bounds.midpoint(split_axis), r(0));
    assert_eq!(
        bounds.splitting_plane(split_axis),
        Plane::axis_aligned(split_axis, r(0))
    );
    assert_eq!(certified(bounds.longest_axis(&CONTEXT).unwrap()), 0);
    assert_eq!(
        certified(bounds.contains_point(&CONTEXT, &query).unwrap()),
        x.abs() <= extent && y.abs() <= extent && z.abs() <= 1
    );
    let cut = bounds.left_half(split_axis, r(split_value));
    let clipped = clip_polygon_to_aabb(&CONTEXT, &quad, &cut);
    if split_value < -half_extent {
        assert_eq!(
            clipped.unwrap_err(),
            HypermeshError::InvertedBounds {
                axis: split_axis,
                certainty: MeshCertainty::Certified
            }
        );
    } else {
        check_box_cut(
            &certified(clipped.unwrap()),
            extent,
            split_axis,
            split_value,
        );
    }
    let left = bounds.left_half(split_axis, r(0));
    let right = bounds.right_half(split_axis, r(0));
    let left_boundary = [&left.max.x, &left.max.y, &left.max.z][split_axis];
    let right_boundary = [&right.min.x, &right.min.y, &right.min.z][split_axis];
    assert_eq!(left_boundary, right_boundary);

    let clipped_to_bounds = certified(clip_polygon_to_aabb(&CONTEXT, &quad, &bounds).unwrap());
    check_box_cut(&clipped_to_bounds, extent, split_axis, half_extent);

    let vertex = triangle.vertex(usize::from(data[6] % 3));
    assert!(certified(
        triangle.contains_point(&CONTEXT, &vertex).unwrap()
    ));
    assert!(!certified(
        triangle.contains_point_strictly(&CONTEXT, &vertex).unwrap()
    ));
    let magnitude = 1 + i64::from(data[6] % 4);
    let scale = if data[7] & 1 == 0 {
        magnitude
    } else {
        -magnitude
    };
    let point =
        hyperlattice::HomogeneousPoint3::new(r(x * scale), r(y * scale), r(z * scale), r(scale));
    let closed = triangle.contains_point(&CONTEXT, &point).unwrap();
    let interior = triangle.contains_point_strictly(&CONTEXT, &point).unwrap();
    assert_eq!(closed.value, z == 0 && x >= -4 && y >= -3 && x + y <= 2);
    assert_eq!(interior.value, z == 0 && x > -4 && y > -3 && x + y < 2);
    assert_eq!(closed.certainty, MeshCertainty::Certified);
    assert_eq!(interior.certainty, MeshCertainty::Certified);
    let inverted = triangle.inverted();
    assert!(certified(inverted.is_valid(&CONTEXT).unwrap()));
    assert_eq!(
        certified(inverted.inverted().vertices(&CONTEXT).unwrap()),
        certified(triangle.vertices(&CONTEXT).unwrap())
    );

    let left_bounds = [
        i64::from(data[0] % 11) - 5,
        i64::from(data[0] % 11) - 4 + i64::from(data[1] % 5),
        i64::from(data[2] % 11) - 5,
        i64::from(data[2] % 11) - 4 + i64::from(data[3] % 5),
    ];
    let right_bounds = [
        i64::from(data[4] % 11) - 5,
        i64::from(data[4] % 11) - 4 + i64::from(data[5] % 5),
        i64::from(data[6] % 11) - 5,
        i64::from(data[6] % 11) - 4 + i64::from(data[7] % 5),
    ];
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let context = MeshContext::new(policy);
        let left = rectangle(&context, left_bounds, data[0] & 1 != 0);
        let right = rectangle(&context, right_bounds, data[1] & 1 != 0);
        if data[2] & 1 == 0 {
            assert_rectangle_intersection(&context, &left, &right, left_bounds, right_bounds);
        } else {
            assert_rectangle_intersection(&context, &right, &left, right_bounds, left_bounds);
        }
    }
}

#[cfg(not(test))]
libfuzzer_sys::fuzz_target!(|data: [u8; 8]| check_polygons(data));

/// Replay a central split and cover all 84 axis, split and radius
/// combinations, including inverted boxes, exact contacts and extensions.
#[test]
fn axial_clips_keep_their_oriented_cycles() {
    check_polygons([0, 3, 4, 4, 4, 1, 0, 0]);
    for axis in 0..3 {
        for split in 0..7 {
            for radius in 0..4 {
                check_polygons([axis, split, split, radius, axis + 3, radius, split, radius]);
            }
        }
    }
}
