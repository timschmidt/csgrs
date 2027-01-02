//! Integer oracle for the local regularized set of two axis-aligned rectangles.
//! Used by both the byte driver and deterministic contact regressions.

use hypercurve::{
    BooleanOp, BulgeVertex2, Contour2, CurveRegion2, Point2, PredicatePolicy, Real,
    RegionPointLocation, evaluate_under,
};

/// Build a counterclockwise material contour and independently determine which
/// open quadrants next to the query lie inside it. Return the integer
/// bounds too, to test emptiness globally. The low four bits denote
/// NE, NW, SW and SE. At a lower endpoint only the positive direction enters
/// the interval, and at an upper endpoint only the negative direction does.
fn rectangle([x, y, width, height]: [u8; 4], qx: i32, qy: i32) -> (CurveRegion2, u8, [i32; 4]) {
    let left = i32::from(x) - 128;
    let bottom = i32::from(y) - 128;
    let right = left + i32::from(width % 32) + 1;
    let top = bottom + i32::from(height % 32) + 1;
    let east = left <= qx && qx < right;
    let west = left < qx && qx <= right;
    let north = bottom <= qy && qy < top;
    let south = bottom < qy && qy <= top;
    let sectors = u8::from(east && north)
        | (u8::from(west && north) << 1)
        | (u8::from(west && south) << 2)
        | (u8::from(east && south) << 3);

    let vertices = [(left, bottom), (right, bottom), (right, top), (left, top)]
        .map(|(x, y)| BulgeVertex2::new(Point2::new(x.into(), y.into()), Real::zero()));
    let contour = Contour2::from_bulge_vertices(&vertices)
        .expect("positive rectangle dimensions form a valid contour");
    let region = CurveRegion2::try_from_native_material_contours(vec![contour])
        .expect("positive rectangle must promote exactly");
    (region, sectors, [left, bottom, right, top])
}

/// Regularization retains the closure of the occupied open sectors. An
/// isolated contact disappears and a seam surrounded by material is interior.
fn location(sectors: u8) -> RegionPointLocation {
    match sectors {
        0 => RegionPointLocation::Outside,
        0b1111 => RegionPointLocation::Inside,
        _ => RegionPointLocation::Boundary,
    }
}

/// Decode two origins and side-length pairs followed by one integer probe.
/// Require certified classifications before and after all four operations.
/// For positive rectangles, intersection needs strict overlap on both axes.
/// Subtraction erases the first operand exactly when it is contained, and
/// XOR erases both exactly when their bounds coincide. Reuse each empty
/// result as the left operand of union with the original first rectangle.
/// Return union, intersection, left difference and XOR locations in that order.
pub(crate) fn check_rectangles(
    [x, y, w, h, u, v, s, t, qx, qy]: [u8; 10],
    policy: PredicatePolicy,
) -> [RegionPointLocation; 4] {
    evaluate_under(policy, || {
        let (qx, qy) = (i32::from(qx) - 128, i32::from(qy) - 128);
        let query = Point2::new(qx.into(), qy.into()).into();
        let (first, a, bounds) = rectangle([x, y, w, h], qx, qy);
        let (second, b, other) = rectangle([u, v, s, t], qx, qy);
        let [x0, y0, x1, y1] = bounds;
        let [u0, v0, u1, v1] = other;
        let overlap = x0 < u1 && u0 < x1 && y0 < v1 && v0 < y1;
        let contained = u0 <= x0 && x1 <= u1 && v0 <= y0 && y1 <= v1;
        let decided_location = |region: &CurveRegion2| {
            region
                .classify_point(&query)
                .expect("integer probe must classify")
        };
        assert_eq!(decided_location(&first), location(a));
        assert_eq!(decided_location(&second), location(b));
        let actual = [
            (BooleanOp::Union, a | b, false),
            (BooleanOp::Intersection, a & b, !overlap),
            (BooleanOp::Difference, a & !b, contained),
            (BooleanOp::Xor, a ^ b, bounds == other),
        ]
        .map(|(op, expected, empty)| {
            let result = first
                .boolean_region(&second, op)
                .unwrap_or_else(|error| panic!("{op:?} of rectangles must complete: {error:?}"));
            assert_eq!(
                result.is_empty(),
                empty,
                "{op:?} on {bounds:?} and {other:?}"
            );
            if empty {
                let replay = result
                    .boolean_region(&first, BooleanOp::Union)
                    .expect("union with an empty result must complete");
                assert_eq!(replay, first);
            }
            let actual = decided_location(&result);
            assert_eq!(actual, location(expected), "{op:?} at ({qx}, {qy})");
            actual
        });
        assert_eq!(decided_location(&first), location(a));
        assert_eq!(decided_location(&second), location(b));
        actual
    })
    .certified()
    .expect("integer rectangle Booleans must remain exact")
}
