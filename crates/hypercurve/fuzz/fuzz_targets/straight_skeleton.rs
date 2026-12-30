//! Replay strict line-polygon skeletons under integer similarities and reversal.
//! Five bytes select the fixture, scale, two translations and traversal.
//! Check the finite split on the sloping notch, graph references on every
//! fixture, and the same graph through the contour and path entry points.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

mod support;

use hypercurve::{
    BulgeVertex2, Classification, Contour2, Curve2, CurvePath2, Point2, PredicatePolicy, Real,
    Segment2, StraightSkeletonGlobalContactKind2, StraightSkeletonStage2,
};
use libfuzzer_sys::fuzz_target;

/// Consecutive vertices of a rectangle, an L, a polygon with a sloping
/// notch, and a polygon with a rectangular notch. Each ring closes cyclically.
const FIXTURES: &[&[(i32, i32)]] = &[
    &[(0, 0), (4, 0), (4, 3), (0, 3)],
    &[(0, 0), (3, 0), (3, 1), (1, 1), (1, 3), (0, 3)],
    &[
        (0, 0),
        (30, 0),
        (30, 24),
        (20, 24),
        (20, 7),
        (17, 11),
        (17, 24),
        (0, 24),
    ],
    &[
        (0, 0),
        (6, 0),
        (6, 6),
        (4, 6),
        (4, 2),
        (2, 2),
        (2, 6),
        (0, 6),
    ],
];

/// Apply a positive integer scale from 1 through 16, translate each axis
/// by −128 through 127, and optionally reverse the ordered vertices.
/// The caller supplies at least five bytes. Zero outgoing bulges give lines.
fn transformed_fixture(data: &[u8]) -> Contour2 {
    let source = FIXTURES[data[0] as usize % FIXTURES.len()];
    let scale = i32::from(data[1] % 16 + 1);
    let translate_x = i32::from(data[2]) - 128;
    let translate_y = i32::from(data[3]) - 128;
    let mut points = source
        .iter()
        .map(|&(x, y)| {
            Point2::new(
                Real::from(x * scale + translate_x),
                Real::from(y * scale + translate_y),
            )
        })
        .collect::<Vec<_>>();
    if data[4] & 1 != 0 {
        points.reverse();
    }
    Contour2::from_bulge_vertices(
        &points
            .into_iter()
            .map(|point| BulgeVertex2::new(point, Real::zero()))
            .collect::<Vec<_>>(),
    )
    .expect("topology-preserving fixture transform remains valid")
}

fuzz_target!(|data: &[u8]| {
    if data.len() < 5 {
        return;
    }
    let contour = transformed_fixture(data);
    let policy = PredicatePolicy::STRICT;

    let Classification::Decided(trajectories) = support::under_classified_result(&policy, || {
        contour.straight_skeleton_vertex_trajectories()
    })
    .expect("integer fixture trajectories remain exact") else {
        panic!("integer fixture trajectories became uncertain")
    };
    assert_eq!(trajectories.len(), contour.len());

    let Classification::Decided(local_events) =
        support::under_classified_result(&policy, || contour.straight_skeleton_local_arc_events())
            .expect("line fixture local queue remains exact")
    else {
        panic!("line fixture local queue became uncertain")
    };
    assert!(local_events.is_empty());

    assert!(matches!(
        support::under_classified_result(&policy, || contour.straight_skeleton_splice_events())
            .expect("fixture splice query remains exact"),
        Classification::Decided(_)
    ));
    let contacts = support::certified_under(&policy, || {
        contour.straight_skeleton_global_contact_events()
    })
    .expect("fixture contacts must be certified");
    if data[0] as usize % FIXTURES.len() == 2 {
        // The reflex corner hits the bottom edge at (87/4, 7/4) at time
        // 7/4. Reversal exchanges its incident supports and renumbers them.
        let [split] = contacts.as_slice() else {
            panic!("expected one sloping-notch split")
        };
        let scale = i32::from(data[1] % 16 + 1);
        let time = (Real::from(7 * scale) / Real::from(4)).unwrap();
        let x = (Real::from(87 * scale) / Real::from(4)).unwrap();
        assert_eq!(split.time(), &time);
        assert_eq!(
            split.point(),
            &Point2::new(
                x + Real::from(i32::from(data[2]) - 128),
                time + Real::from(i32::from(data[3]) - 128),
            )
        );
        let (vertex, left, right, hit) = if data[4] & 1 == 0 {
            (4, 3, 4, 0)
        } else {
            (3, 2, 3, 6)
        };
        assert_eq!(
            split.kind(),
            &StraightSkeletonGlobalContactKind2::Split {
                source_vertex: vertex,
                left_source_edge: left,
                right_source_edge: right,
                hit_source_edge: hit,
            }
        );
    }

    let contour_evidence = support::under_value(&policy, || contour.straight_skeleton())
        .expect("fixture construction remains exact");
    assert_eq!(contour_evidence.stage(), StraightSkeletonStage2::Complete);
    let skeleton = contour_evidence
        .skeleton()
        .expect("fixture construction remains complete");
    assert_eq!(skeleton.source_edge_count(), contour.len());
    assert!(skeleton.arcs().iter().all(|arc| {
        arc.start_node() < skeleton.nodes().len()
            && arc.end_node() < skeleton.nodes().len()
            && arc.start_node() != arc.end_node()
    }));

    let path = CurvePath2::try_new(
        contour
            .segments()
            .iter()
            .cloned()
            .map(|segment| match segment {
                Segment2::Line(line) => Curve2::try_from(line).unwrap(),
                Segment2::Arc(arc) => Curve2::try_from(arc).unwrap(),
            })
            .collect(),
    )
    .expect("fixture path remains connected");
    assert_eq!(
        support::under_value(&policy, || path.straight_skeleton())
            .expect("native path dispatch remains exact"),
        contour_evidence,
    );
});
