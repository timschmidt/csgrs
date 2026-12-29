//! Exact Green-area regressions for translated unit-radius capsules with
//! irrational edge directions, including reconstruction and hole subtraction.

use hypercurve::{
    CircularArc2, Contour2, CurveRegion2, CurveRegionLoopRole, FillRule, LineSeg2, Point2,
    PredicatePolicy, Real, Segment2, evaluate_under,
};
use std::cmp::Ordering;

/// Require a decided equality under strict arithmetic for the symbolic areas.
fn equal(actual: &Real, expected: &Real) {
    assert_eq!(
        hyperlimit::compare_reals(actual, expected, PredicatePolicy::STRICT).value(),
        Some(Ordering::Equal),
    );
}

/// Construct the indexed capsule directly from its unit normal and two
/// semicircles. Each group of three repeats the directions (1,2), (2,3),
/// and (3,5), with the start translated by ten units between capsules.
fn capsule(index: i32) -> Contour2 {
    let [dx, dy] = [[1, 2], [2, 3], [3, 5]][index as usize % 3];
    let length = Real::from(dx * dx + dy * dy).sqrt().unwrap();
    let nx = (Real::from(-dy) / &length).unwrap();
    let ny = (Real::from(dx) / &length).unwrap();
    let start = Point2::new(Real::from(10 * index) + Real::pi(), Real::from(17));
    let end = Point2::new(start.x() + Real::from(dx), start.y() + Real::from(dy));
    let left_start = Point2::new(start.x() + &nx, start.y() + &ny);
    let right_start = Point2::new(start.x() - &nx, start.y() - &ny);
    let left_end = Point2::new(end.x() + &nx, end.y() + &ny);
    let right_end = Point2::new(end.x() - &nx, end.y() - &ny);
    Contour2::try_new(vec![
        Segment2::Line(LineSeg2::try_new(right_start.clone(), right_end.clone()).unwrap()),
        Segment2::Arc(
            CircularArc2::try_from_center(right_end, left_end.clone(), end, false).unwrap(),
        ),
        Segment2::Line(LineSeg2::try_new(left_end, left_start.clone()).unwrap()),
        Segment2::Arc(
            CircularArc2::try_from_center(left_start, right_start, start, false).unwrap(),
        ),
    ])
    .unwrap()
}

/// Sum 2 times the segment length plus π per capsule, with fourteen
/// occurrences of the first direction and thirteen of each other direction.
fn expected() -> Real {
    Real::from(28) * Real::from(5).sqrt().unwrap()
        + Real::from(26) * Real::from(13).sqrt().unwrap()
        + Real::from(26) * Real::from(34).sqrt().unwrap()
        + Real::from(40) * Real::pi()
}

/// Reversal negates signed area. Rebuilding the forty disconnected material
/// loops with nonzero winding preserves their roles and total filled area.
#[test]
fn forty_analytic_capsules_keep_exact_contour_and_rebuilt_region_area() {
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        evaluate_under(policy, || {
            let contours = (0..40).map(capsule).collect::<Vec<_>>();
            let mut sum = Real::zero();
            for contour in &contours {
                let area = contour.signed_area().unwrap().unwrap();
                let reversed = Contour2::try_new(
                    contour
                        .segments()
                        .iter()
                        .rev()
                        .map(|segment| segment.reversed().unwrap())
                        .collect(),
                )
                .unwrap();
                equal(&reversed.signed_area().unwrap().unwrap(), &(-&area));
                equal(&contour.clone().signed_area().unwrap().unwrap(), &area);
                sum += area;
            }
            equal(&sum, &expected());
            let region = CurveRegion2::try_from_native_contours(contours, vec![]).unwrap();
            equal(&region.filled_area().unwrap().unwrap(), &expected());
            let rebuilt = CurveRegion2::try_from_boundary_paths(
                &region.boundary_paths().unwrap(),
                FillRule::NonZero,
            )
            .unwrap();
            assert_eq!(
                rebuilt.loop_roles().unwrap(),
                vec![CurveRegionLoopRole::Material; 40]
            );
            equal(&rebuilt.filled_area().unwrap().unwrap(), &expected());
        })
        .certified()
        .unwrap();
    }
}

/// Forty disjoint capsule holes each subtract their analytic area once
/// from a surrounding 410-by-40 rectangle.
#[test]
fn forty_analytic_capsule_holes_keep_exact_material_minus_hole_area() {
    let points = [(0, 0), (410, 0), (410, 40), (0, 40)];
    let outer = Contour2::try_new(
        (0..4)
            .map(|index| {
                let start = points[index];
                let end = points[(index + 1) % 4];
                Segment2::Line(
                    LineSeg2::try_new(
                        Point2::from_values(start.0, start.1),
                        Point2::from_values(end.0, end.1),
                    )
                    .unwrap(),
                )
            })
            .collect(),
    )
    .unwrap();
    let region =
        CurveRegion2::try_from_native_contours(vec![outer], (0..40).map(capsule).collect())
            .unwrap();
    let roles = region.loop_roles().unwrap();
    assert_eq!(roles.len(), 41);
    assert_eq!(
        roles
            .iter()
            .filter(|&&role| role == CurveRegionLoopRole::Hole)
            .count(),
        40
    );
    equal(
        &region.filled_area().unwrap().unwrap(),
        &(Real::from(410 * 40) - expected()),
    );
}
