//! Public self-contact decisions for open strings, closed contours and circular wavefronts.

/// Shared helpers for exercising the public predicate policy and its certainty.
mod support;
use hypercurve::{
    BulgeVertex2, Classification, Contour2, CurveString2, LineSeg2, Point2, PredicatePolicy, Real,
    Segment2,
};

/// Lift a signed integer to its exact real value.
fn s(value: i32) -> Real {
    value.into()
}

/// Construct a Cartesian point from exact integer coordinates.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(s(x), s(y))
}

/// Assign an exact bulge to the outgoing edge at this source vertex.
fn vertex(x: i32, y: i32, bulge: i32) -> BulgeVertex2 {
    BulgeVertex2::new(p(x, y), s(bulge))
}

/// Connect the cyclic bulge sequence with the default winding rule.
fn contour(vertices: &[BulgeVertex2]) -> Contour2 {
    Contour2::from_bulge_vertices(vertices).unwrap()
}

/// Create a nondegenerate directed line between two integer points.
fn line_segment(start_x: i32, start_y: i32, end_x: i32, end_y: i32) -> Segment2 {
    Segment2::Line(LineSeg2::try_new(p(start_x, start_y), p(end_x, end_y)).unwrap())
}

/// Require every fixture decision to complete under the strict policy.
fn policy() -> PredicatePolicy {
    PredicatePolicy::STRICT
}

/// The endpoints of an open three-edge traversal have no cyclic adjacency exemption.
#[test]
fn curve_string_self_contact_detector_does_not_ignore_closing_endpoint() {
    let curve = CurveString2::try_new(vec![
        line_segment(0, 0, 2, 0),
        line_segment(2, 0, 2, 2),
        line_segment(2, 2, 0, 0),
    ])
    .unwrap();

    assert_eq!(
        crate::support::under_classified_result(&policy(), || curve.has_self_contacts()).unwrap(),
        Classification::Decided(true)
    );
}

/// Opposite diagonals of a bow tie cross in their interiors.
#[test]
fn self_contact_detector_finds_nonadjacent_crossing() {
    let bowtie = contour(&[
        vertex(0, 0, 0),
        vertex(4, 4, 0),
        vertex(0, 4, 0),
        vertex(4, 0, 0),
    ]);

    assert_eq!(
        crate::support::under_classified_result(&policy(), || bowtie.has_self_contacts()).unwrap(),
        Classification::Decided(true)
    );
}

/// A nonincident vertical edge crosses the first edge’s circular sweep.
#[test]
fn self_contact_detector_finds_nonadjacent_line_arc_crossing() {
    let contour = contour(&[
        vertex(0, 0, 1),
        vertex(2, 0, 0),
        vertex(3, 2, 0),
        vertex(1, 2, 0),
        vertex(1, -2, 0),
        vertex(3, -3, 0),
        vertex(-1, -3, 0),
    ]);

    assert_eq!(
        crate::support::under_classified_result(&policy(), || contour.has_self_contacts()).unwrap(),
        Classification::Decided(true)
    );
}

/// A second intersection between consecutive edges counts despite their shared join.
#[test]
fn self_contact_detector_finds_adjacent_line_arc_crossing_beyond_shared_endpoint() {
    let contour = contour(&[
        vertex(0, 0, 1),
        vertex(2, 0, 0),
        vertex(0, -2, 0),
        vertex(-1, 0, 0),
    ]);

    assert_eq!(
        crate::support::under_classified_result(&policy(), || contour.has_self_contacts()).unwrap(),
        Classification::Decided(true)
    );
}

/// Returning to a nonadjacent vertex pinches an otherwise connected ring.
#[test]
fn self_contact_detector_finds_repeated_nonadjacent_endpoint() {
    let pinched = contour(&[
        vertex(0, 0, 0),
        vertex(2, 0, 0),
        vertex(1, 1, 0),
        vertex(2, 2, 0),
        vertex(0, 2, 0),
        vertex(1, 1, 0),
    ]);

    assert_eq!(
        crate::support::under_classified_result(&policy(), || pinched.has_self_contacts()).unwrap(),
        Classification::Decided(true)
    );
}

/// Two radius-one disks tangent at the origin each return to the same seam.
/// The two visits are distinct positions in the cyclic source traversal.
#[test]
fn tangent_full_circles_revisit_the_seam() {
    for centers in [[-1, 1], [1, -1]] {
        let edges = centers.map(|x| {
            Segment2::Arc(
                hypercurve::CircularArc2::try_from_center(p(0, 0), p(0, 0), p(x, 0), false)
                    .unwrap(),
            )
        });
        let ring = Contour2::try_new(edges.into()).unwrap();
        let check = || {
            assert!(ring.has_self_contacts().unwrap());
            let evidence = ring.straight_skeleton().unwrap();
            assert_eq!(
                evidence.blocker(),
                Some(&hypercurve::StraightSkeletonBlocker2::SelfContact)
            );
            assert!(evidence.skeleton().is_none());
            for result in [
                ring.straight_skeleton_local_arc_events().map(|_| ()),
                ring.straight_skeleton_global_contact_events().map(|_| ()),
            ] {
                assert!(matches!(
                    result,
                    Err(hypercurve::ExactCurveError::Invalid {
                        operation: hypercurve::CurveOperation2::StraightSkeleton,
                        cause: hypercurve::CurveError::Topology(_),
                        ..
                    })
                ));
            }
        };
        check();
        hypercurve::provisional(check).certified().unwrap();
    }
}

/// Splitting either or both tangent circles at their antipodes preserves the repeated seam.
#[test]
fn subdivided_tangent_circles_still_revisit_the_seam() {
    for split in [[true, false], [false, true], [true, true]] {
        let mut edges = Vec::new();
        for (x, subdivide) in [-1, 1].into_iter().zip(split) {
            let endpoints = if subdivide {
                vec![0, 2 * x, 0]
            } else {
                vec![0, 0]
            };
            for pair in endpoints.windows(2) {
                edges.push(Segment2::Arc(
                    hypercurve::CircularArc2::try_from_center(
                        p(pair[0], 0),
                        p(pair[1], 0),
                        p(x, 0),
                        false,
                    )
                    .unwrap(),
                ));
            }
        }
        let ring = Contour2::try_new(edges).unwrap();
        assert!(ring.has_self_contacts().unwrap(), "subdivision {split:?}");
        assert_eq!(
            ring.straight_skeleton().unwrap().blocker(),
            Some(&hypercurve::StraightSkeletonBlocker2::SelfContact)
        );
    }
}

/// Oppositely traversed semicircles retrace their entire sweep. Replacing the
/// return arc with a chord gives a simple ring, but an open string still has
/// two intersections with only one declared join.
#[test]
fn two_edge_contacts_depend_on_the_sweep_and_the_cyclic_seam() {
    let arc = Segment2::Arc(
        hypercurve::CircularArc2::try_from_center(p(1, 0), p(-1, 0), p(0, 0), false).unwrap(),
    );
    let chord = line_segment(-1, 0, 1, 0);
    assert!(
        Contour2::try_new(vec![arc.clone(), arc.reversed().unwrap()])
            .unwrap()
            .has_self_contacts()
            .unwrap()
    );
    let cap = vec![arc, chord];
    assert!(
        !Contour2::try_new(cap.clone())
            .unwrap()
            .has_self_contacts()
            .unwrap()
    );
    assert!(
        CurveString2::try_new(cap)
            .unwrap()
            .has_self_contacts()
            .unwrap()
    );
}
