//! Exact line-wavefront timings on a fixed concave contour and orthogonal combs.
//! Set `HYPERCURVE_STRAIGHT_SKELETON_GROUP` to a group-name substring and
//! `HYPERCURVE_STRAIGHT_SKELETON_ITERATIONS` to an unsigned count. Zero
//! skips the selected measurements. Comb checksums include blocked outcomes.

#[path = "../tests/support/mod.rs"]
mod support;
use std::hint::black_box;
use std::time::Instant;

use hypercurve::{
    Classification, Contour2, Curve2, CurvePath2, LineSeg2, Point2, PredicatePolicy, Real,
    Segment2, StraightSkeletonArc2, StraightSkeletonArcGeometry2, StraightSkeletonArcKind2,
    StraightSkeletonNode2, StraightSkeletonStage2,
};

/// Embed a fixture integer exactly in the scalar domain.
fn r(value: i32) -> Real {
    value.into()
}

/// Close a cyclic integer vertex list with nonzero directed line segments.
fn contour(points: &[(i32, i32)]) -> Contour2 {
    let points = points
        .iter()
        .map(|&(x, y)| Point2::new(r(x), r(y)))
        .collect::<Vec<_>>();
    Contour2::try_new(
        (0..points.len())
            .map(|index| {
                Segment2::Line(
                    LineSeg2::try_new(
                        points[index].clone(),
                        points[(index + 1) % points.len()].clone(),
                    )
                    .expect("benchmark edge is nonzero"),
                )
            })
            .collect(),
    )
    .expect("benchmark contour is connected")
}

/// Build a simple comb whose successively deeper notches add reflex vertices.
fn orthogonal_comb(teeth: i32) -> Contour2 {
    let width = 4 * teeth + 2;
    let height = 4 * teeth + 4;
    let mut points = vec![(0, 0), (width, 0), (width, height)];
    for tooth in (0..teeth).rev() {
        let right = 4 * tooth + 4;
        let left = 4 * tooth + 2;
        let depth = tooth + 1;
        points.extend([
            (right, height),
            (right, depth),
            (left, depth),
            (left, height),
        ]);
    }
    points.push((0, height));
    contour(&points)
}

/// Preserve segment order and family when measuring the path dispatcher.
fn as_curve_path(source: &Contour2) -> CurvePath2 {
    CurvePath2::try_new(
        source
            .segments()
            .iter()
            .cloned()
            .map(|segment| match segment {
                Segment2::Line(line) => Curve2::try_from(line).unwrap(),
                Segment2::Arc(arc) => Curve2::try_from(arc).unwrap(),
            })
            .collect(),
    )
    .expect("benchmark path is connected")
}

/// Time the selected workload and sum its returned counts with wrapping addition.
fn measure(name: &str, iterations: u32, mut workload: impl FnMut() -> usize) {
    if let Ok(group) = std::env::var("HYPERCURVE_STRAIGHT_SKELETON_GROUP")
        && !name.contains(&group)
    {
        return;
    }
    let iterations = std::env::var("HYPERCURVE_STRAIGHT_SKELETON_ITERATIONS")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(iterations);
    if iterations == 0 {
        println!("{name}: skipped (0 iterations)");
        return;
    }
    let started = Instant::now();
    let mut checksum = 0_usize;
    for _ in 0..iterations {
        checksum = checksum.wrapping_add(black_box(workload()));
    }
    let elapsed = started.elapsed();
    println!(
        "{name}: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / iterations
    );
}

/// Report carrier sizes, then time trajectory, event and graph consumers.
fn main() {
    println!(
        "straight_skeleton/carrier_bytes: node={}, arc={}, arc_kind={}, arc_geometry={}",
        std::mem::size_of::<StraightSkeletonNode2>(),
        std::mem::size_of::<StraightSkeletonArc2>(),
        std::mem::size_of::<StraightSkeletonArcKind2>(),
        std::mem::size_of::<StraightSkeletonArcGeometry2>(),
    );
    let policy = PredicatePolicy::STRICT;
    let concave = contour(&[
        (0, 0),
        (30, 0),
        (30, 24),
        (20, 24),
        (20, 7),
        (17, 11),
        (17, 24),
        (0, 24),
    ]);
    let concave_path = as_curve_path(&concave);

    measure("straight_skeleton/concave/trajectories", 1_000, || {
        let Classification::Decided(trajectories) =
            crate::support::under_classified_result(black_box(&policy), || {
                concave.straight_skeleton_vertex_trajectories()
            })
            .expect("trajectory query is exact")
        else {
            panic!("trajectory query became uncertain")
        };
        trajectories.len()
    });
    measure("straight_skeleton/concave/global_contacts", 250, || {
        let Classification::Decided(events) =
            crate::support::under_classified_result(black_box(&policy), || {
                concave.straight_skeleton_global_contact_events()
            })
            .expect("global contact query is exact")
        else {
            panic!("global contact query became uncertain")
        };
        events.len()
    });
    measure("straight_skeleton/concave/contour", 100, || {
        let evidence =
            crate::support::under_value(black_box(&policy), || concave.straight_skeleton())
                .expect("contour construction is exact");
        assert_eq!(evidence.stage(), StraightSkeletonStage2::Complete);
        let skeleton = evidence.skeleton().expect("construction completes");
        skeleton.nodes().len() + skeleton.arcs().len()
    });
    measure("straight_skeleton/concave/curve_path", 100, || {
        let evidence =
            crate::support::under_value(black_box(&policy), || concave_path.straight_skeleton())
                .expect("path dispatch is exact");
        assert_eq!(evidence.stage(), StraightSkeletonStage2::Complete);
        let skeleton = evidence.skeleton().expect("construction completes");
        skeleton.nodes().len() + skeleton.arcs().len()
    });

    for teeth in [1, 2, 4] {
        let source = orthogonal_comb(teeth);
        let iterations = match teeth {
            1 => 500,
            2 => 100,
            _ => 10,
        };
        measure(
            &format!("straight_skeleton/comb_{}/evidence", source.len()),
            iterations,
            || {
                let evidence =
                    crate::support::under_value(black_box(&policy), || source.straight_skeleton())
                        .expect("comb construction evidence is exact");
                evidence.event_count()
                    + evidence
                        .skeleton()
                        .map_or(0, |skeleton| skeleton.nodes().len() + skeleton.arcs().len())
                    + usize::from(evidence.blocker().is_some())
            },
        );
    }
}
