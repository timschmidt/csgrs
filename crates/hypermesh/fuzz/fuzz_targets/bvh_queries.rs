//! Checks polygon box queries and point half-spaces on integer triangle clouds.
//! Each 33-byte input selects one to sixteen triangles. The queries compare
//! point callbacks with direct classification and exercise source mutation.
#![cfg_attr(all(doc, not(test)), doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(
    all(doc, not(test)),
    doc = "\n\n`fn __libfuzzer_sys_run(data: [u8; 33]) -> ()`"
)]
#![cfg_attr(not(test), no_main)]

/// Integer constructors and certified receipt checks for the campaign policy.
mod support;

use std::collections::BTreeSet;

use hypermesh::bvh::bounds_overlap;
use hypermesh::{
    ApproxBounds, Classification, ExactBvh, ExactPointBvh, HypermeshError, MeshCertainty, Plane,
    classify_point, convex_triangle,
};
use support::{CONTEXT, certified, p, r};

/// Build both hierarchies and check ordered closed-box hits and strict point sides.
fn check_queries(data: [u8; 33]) {
    let count = usize::from(data[0] % 16) + 1;
    let origins = data[1..]
        .as_chunks::<2>()
        .0
        .iter()
        .take(count)
        .map(|bytes| (i64::from(bytes[0] % 17) - 8, i64::from(bytes[1] % 17) - 8))
        .collect::<Vec<_>>();
    let polygons = origins
        .iter()
        .enumerate()
        .map(|(index, &(x, y))| {
            certified(
                convex_triangle(
                    &CONTEXT,
                    &p(x, y, 0),
                    &p(x + 2, y, 0),
                    &p(x, y + 2, 0),
                    0,
                    index as isize,
                )
                .unwrap(),
            )
        })
        .collect::<Vec<_>>();
    let bvh = certified(ExactBvh::build(&CONTEXT, &polygons).unwrap());
    assert_eq!(bvh.len(), polygons.len());
    assert_eq!(bvh.is_empty(), polygons.is_empty());
    assert!(bvh.node_count() > 0);
    assert_eq!(bvh.primitives().len(), polygons.len());

    assert_eq!(bvh.certainty(), MeshCertainty::Certified);
    for (index, &(x, y)) in origins.iter().enumerate() {
        let primitive = &bvh.primitives()[index];
        assert_eq!(primitive.polygon_index, index);
        assert_eq!(
            primitive.bounds,
            ApproxBounds::new(p(x, y, 0), p(x + 2, y + 2, 0))
        );
    }

    let query_min = p(-2, -2, -1);
    let query_max = p(2, 2, 1);
    let query = ApproxBounds::new(query_min, query_max);
    let mut actual = Vec::new();
    certified(
        bvh.query_bounds(&CONTEXT, &query, |index| actual.push(index))
            .unwrap(),
    );
    let expected = bvh
        .primitives()
        .iter()
        .filter(|primitive| certified(bounds_overlap(&CONTEXT, &primitive.bounds, &query).unwrap()))
        .map(|primitive| primitive.polygon_index)
        .collect::<Vec<_>>();
    assert_eq!(actual, expected);

    // A length-two interval intersects [-2,2] for origins in [-4,2].
    let expected_hits = origins
        .iter()
        .enumerate()
        .filter_map(|(i, &(x, y))| ((-4..=2).contains(&x) && (-4..=2).contains(&y)).then_some(i));
    assert!(actual.into_iter().eq(expected_hits));

    let mut pairs = Vec::new();
    certified(
        bvh.intersect_pairs(&CONTEXT, &bvh, |left, right| {
            pairs.push((left, right));
        })
        .unwrap(),
    );
    assert!(
        pairs
            .iter()
            .all(|(left, right)| *left < count && *right < count)
    );

    // This ordered product includes the diagonal and both directions.
    let mut expected_pairs = Vec::new();
    for (i, &(x, y)) in origins.iter().enumerate() {
        for (j, &(u, v)) in origins.iter().enumerate() {
            if x.abs_diff(u) <= 2 && y.abs_diff(v) <= 2 {
                expected_pairs.push((i, j));
            }
        }
    }
    assert_eq!(pairs, expected_pairs);

    let mut points = polygons
        .iter()
        .map(|polygon| certified(polygon.vertices(&CONTEXT).unwrap())[0].clone())
        .collect::<Vec<_>>();
    let point_bvh = certified(ExactPointBvh::build(&CONTEXT, &points).unwrap());
    assert_eq!(point_bvh.len(), points.len());
    assert_eq!(point_bvh.is_empty(), points.is_empty());
    assert!(point_bvh.node_count() > 0);

    assert_eq!(point_bvh.points(), points);
    for (i, &(x, y)) in origins.iter().enumerate() {
        assert_eq!(points[i], p(x, y, 0));
    }

    let plane = Plane::axis_aligned(0, r(0));
    let mut positive = Vec::new();
    let positive_query =
        point_bvh.query_positive_halfspace(&CONTEXT, &points, &plane, |index| positive.push(index));
    certified(positive_query.unwrap());
    positive.sort_unstable();
    let expected_positive = points
        .iter()
        .enumerate()
        .filter(|(_, point)| {
            certified(classify_point(&CONTEXT, point, &plane).unwrap()) == Classification::Positive
        })
        .map(|(index, _)| index)
        .collect::<Vec<_>>();
    assert_eq!(positive, expected_positive);
    assert!(
        positive.into_iter().eq(origins
            .iter()
            .enumerate()
            .filter_map(|(i, &(x, _))| (x > 0).then_some(i)))
    );
    let short = &points[..count - 1];
    assert_eq!(
        point_bvh
            .query_positive_halfspace(&CONTEXT, short, &plane, |_| panic!("unexpected hit"))
            .unwrap_err(),
        HypermeshError::PointCountMismatch {
            expected: count,
            actual: count - 1
        },
    );

    let a = p(0, 0, 0);
    let b = p(1, 0, 0);
    let c = p(0, 1, 0);
    let mut oriented_positive = BTreeSet::new();
    certified(
        point_bvh
            .query_positive_oriented_plane(&CONTEXT, &points, &a, &b, &c, |index| {
                assert!(oriented_positive.insert(index));
            })
            .unwrap(),
    );
    let mut oriented_negative = BTreeSet::new();
    certified(
        point_bvh
            .query_negative_oriented_plane(&CONTEXT, &points, &a, &b, &c, |index| {
                assert!(oriented_negative.insert(index));
            })
            .unwrap(),
    );
    assert!(oriented_positive.is_empty() && oriented_negative.is_empty());

    // Move points to either side of the indexed plane without reallocating.
    let mut expected_positive = BTreeSet::new();
    let mut expected_negative = BTreeSet::new();
    for (i, point) in points.iter_mut().enumerate() {
        let z = i64::from(data[1 + 2 * i] % 3) - 1;
        point.z = r(z);
        if z < 0 {
            expected_positive.insert(i);
        } else if z > 0 {
            expected_negative.insert(i);
        }
    }
    certified(
        point_bvh
            .query_positive_oriented_plane(&CONTEXT, &points, &a, &b, &c, |index| {
                assert!(oriented_positive.insert(index));
            })
            .unwrap(),
    );
    certified(
        point_bvh
            .query_negative_oriented_plane(&CONTEXT, &points, &a, &b, &c, |index| {
                assert!(oriented_negative.insert(index));
            })
            .unwrap(),
    );
    assert_eq!(oriented_positive, expected_positive);
    assert_eq!(oriented_negative, expected_negative);
    assert!(point_bvh.points().iter().all(|point| point.z == r(0)));
}

#[cfg(not(test))]
libfuzzer_sys::fuzz_target!(|data: [u8; 33]| check_queries(data));

/// Check repeated origins across a full tree, point and edge contacts,
/// separated boxes, and the first and last inclusive query coordinates.
#[test]
fn closed_box_pairs_keep_order_multiplicity_and_self_hits() {
    let mut data = [8; 33];
    data[0] = 15;
    check_queries(data);
    data[1..].copy_from_slice(&[
        4, 4, 6, 4, 6, 6, 3, 3, 10, 10, 11, 11, 8, 8, 8, 8, 0, 0, 16, 16, 9, 10, 9, 12, 11, 12, 7,
        8, 4, 10, 10, 4,
    ]);
    for count in 1..=16 {
        data[0] = count - 1;
        check_queries(data);
    }
}
