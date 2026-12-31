//! Exact line-wavefront timings on a fixed concave contour and orthogonal combs.
//! Set `HYPERCURVE_STRAIGHT_SKELETON_GROUP` to a group-name substring and
//! `HYPERCURVE_STRAIGHT_SKELETON_ITERATIONS` to an unsigned count. Zero
//! skips the selected measurements. Every timed call requires certified
//! completion. A blocked comb must fail before reporting a timing.

#[path = "../tests/support/skeleton_comb.rs"]
mod skeleton_comb;
use std::hint::black_box;
use std::time::Instant;

use hypercurve::{
    Contour2, Curve2, CurvePath2, LineSeg2, Point2, PredicatePolicy, Real, Segment2,
    StraightSkeletonArc2, StraightSkeletonArcGeometry2, StraightSkeletonArcKind2,
    StraightSkeletonNode2, StraightSkeletonStage2, evaluate_under,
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

/// Filter by substring and sum completed result counts with wrapping addition.
/// An invalid iteration override uses the workload default. Zero prints only
/// a skip notice for each match and avoids division by zero.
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

/// Report carrier sizes and time strict queries. The comb checksum adds the
/// event-time count to the number of nodes and arcs. Input setup is untimed.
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
        evaluate_under(black_box(policy), || {
            concave.straight_skeleton_vertex_trajectories()
        })
        .certified()
        .expect("certified vertex trajectories")
        .expect("complete trajectories")
        .len()
    });
    measure("straight_skeleton/concave/global_contacts", 250, || {
        evaluate_under(black_box(policy), || {
            concave.straight_skeleton_global_contact_events()
        })
        .certified()
        .expect("certified contact prediction")
        .expect("complete contact list")
        .len()
    });
    measure("straight_skeleton/concave/contour", 100, || {
        let evidence = evaluate_under(black_box(policy), || concave.straight_skeleton())
            .certified()
            .expect("certified contour construction")
            .expect("valid contour");
        assert_eq!(evidence.stage(), StraightSkeletonStage2::Complete);
        let skeleton = evidence.skeleton().expect("construction completes");
        skeleton.nodes().len() + skeleton.arcs().len()
    });
    measure("straight_skeleton/concave/curve_path", 100, || {
        let evidence = evaluate_under(black_box(policy), || concave_path.straight_skeleton())
            .certified()
            .expect("certified path dispatch")
            .expect("valid path");
        assert_eq!(evidence.stage(), StraightSkeletonStage2::Complete);
        let skeleton = evidence.skeleton().expect("construction completes");
        skeleton.nodes().len() + skeleton.arcs().len()
    });

    for teeth in [1, 2, 4] {
        let source = contour(&skeleton_comb::comb_vertices(teeth));
        let iterations = match teeth {
            1 => 500,
            2 => 100,
            _ => 10,
        };
        measure(
            &format!("straight_skeleton/comb_{}/contour", source.len()),
            iterations,
            || {
                let evidence = evaluate_under(black_box(policy), || source.straight_skeleton())
                    .certified()
                    .expect("certified comb construction")
                    .expect("valid comb");
                assert_eq!(
                    evidence.stage(),
                    StraightSkeletonStage2::Complete,
                    "{:?}",
                    evidence.blocker()
                );
                let graph = evidence.skeleton().expect("complete comb graph");
                evidence.event_count() + graph.nodes().len() + graph.arcs().len()
            },
        );
    }
}
