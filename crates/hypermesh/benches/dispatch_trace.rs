//! Record dispatch for fixed Boolean, hull, soup, clipping and intersection
//! workloads. Each measured mesh operation must complete with a certified local
//! receipt under the 512-bit terminal policy. Trace counts describe the work
//! performed with caches in their current process state.

/// Rational fixtures, subdivisions and the measured-receipt check.
mod common;
/// Prepare the optional snapped YeahRight hull and box outside the recording.
#[path = "../competitive/support.rs"]
#[allow(dead_code)]
mod competitive_support;

use common::certified;
use hypermesh::clip::clip_polygon;
use hypermesh::{
    BooleanExpression, BooleanOp, BooleanProgram, ExactBvh, HypermeshResult, MeshContext, Plane,
    Point3, PredicatePolicy, Real, TriangleMeshRef, boolean, convex_hull,
    convex_hull_with_coplanar_groups, convex_hull_with_retained_facts, convex_triangle,
    intersect_polygons, polygon_soup,
};

/// Allow terminal decisions during evaluation so that any consumption is observable.
const CONTEXT: MeshContext = MeshContext::new(PredicatePolicy::APPROXIMATE_512);

/// Reset the thread trace, run the workload once and print its correlation and
/// per-path counts. An operation failure or an empty trace terminates the run.
fn trace_workload<T>(name: &str, workload: impl FnOnce() -> HypermeshResult<T>) -> T {
    hyperreal::dispatch_trace::reset();
    let result = hyperreal::dispatch_trace::with_recording(workload)
        .unwrap_or_else(|error| panic!("{name} trace workload must remain certified: {error}"));
    let trace = hyperreal::dispatch_trace::take_trace();
    let correlation = trace.correlation_summary();
    assert!(
        correlation.dispatch_events > 0 || correlation.rational_temporaries > 0,
        "{name} did not emit an exact-computation path trace"
    );
    println!("{name}: correlation={correlation:?}");
    for summary in &trace.dispatch {
        println!(
            "  {}/{}/{}/{}",
            summary.layer, summary.operation, summary.path, summary.count
        );
    }
    result
}

/// Record individual Booleans, a shared four-root arrangement and supporting
/// kernels. Ordinary cases require at least one dispatch or temporary event.
/// The optional YeahRight union prints its trace without imposing a count floor.
fn main() {
    if competitive_support::yeahright_enabled() {
        let yeahright_case = competitive_support::yeahright_boolean_case();
        let yeahright_inputs = competitive_support::prepare_yeahright(&yeahright_case);
        hyperreal::dispatch_trace::reset();
        let yeahright_output = hyperreal::dispatch_trace::with_recording(|| {
            certified(competitive_support::run_hypermesh_batch(
                &yeahright_inputs.hypermesh,
                competitive_support::Operation::Union,
            ))
        });
        let trace = hyperreal::dispatch_trace::take_trace();
        println!(
            "{}/Union: triangles={}, correlation={:?}",
            yeahright_case.name,
            yeahright_output.results[0].triangles.len(),
            trace.correlation_summary(),
        );
        for summary in &trace.dispatch {
            println!(
                "  {}/{}/{}/{}",
                summary.layer, summary.operation, summary.path, summary.count
            );
        }
    }

    for (name, meshes) in [
        ("cubes", common::cube_pair()),
        ("nested_cubes", common::nested_cube_pair()),
        ("octahedra", common::octahedron_pair()),
    ] {
        for op in [
            BooleanOp::Union,
            BooleanOp::Intersection,
            BooleanOp::Difference,
            BooleanOp::SymmetricDifference,
        ] {
            hyperreal::dispatch_trace::reset();
            let result = hyperreal::dispatch_trace::with_recording(|| {
                boolean(
                    &CONTEXT,
                    &[meshes[0].as_ref(), meshes[1].as_ref()],
                    BooleanProgram::Operation(op),
                )
            });
            let output = certified(result.expect("trace workload must complete"));
            let trace = hyperreal::dispatch_trace::take_trace();
            let correlation = trace.correlation_summary();
            assert!(
                correlation.dispatch_events > 0 || correlation.rational_temporaries > 0,
                "{name}/{op:?} did not emit an exact-computation path trace"
            );
            println!(
                "{name}/{op:?}: triangles={}, correlation={:?}",
                output.results[0].triangles.len(),
                correlation
            );
            for summary in &trace.dispatch {
                println!(
                    "  {}/{}/{}/{}",
                    summary.layer, summary.operation, summary.path, summary.count
                );
            }
        }
    }

    let nested_tools = common::nested_tool_cubes();
    let nested_tool_refs = nested_tools
        .iter()
        .map(|mesh| mesh.as_ref())
        .collect::<Vec<_>>();
    hyperreal::dispatch_trace::reset();
    let nested_tool_result = certified(
        hyperreal::dispatch_trace::with_recording(|| {
            boolean(
                &CONTEXT,
                &nested_tool_refs,
                BooleanProgram::Operation(BooleanOp::Difference),
            )
        })
        .expect("trace variadic difference must remain certified"),
    );
    let trace = hyperreal::dispatch_trace::take_trace();
    let correlation = trace.correlation_summary();
    assert!(
        correlation.dispatch_events > 0 || correlation.rational_temporaries > 0,
        "nested_tools_5/Difference did not emit an exact-computation path trace"
    );
    println!(
        "nested_tools_5/Difference: triangles={}, correlation={:?}",
        nested_tool_result.results[0].triangles.len(),
        correlation
    );
    for summary in &trace.dispatch {
        println!(
            "  {}/{}/{}/{}",
            summary.layer, summary.operation, summary.path, summary.count
        );
    }

    let subdivided_cubes = common::subdivided_cube_pair(2);
    hyperreal::dispatch_trace::reset();
    let subdivided_result = certified(
        hyperreal::dispatch_trace::with_recording(|| {
            boolean(
                &CONTEXT,
                &[subdivided_cubes[0].as_ref(), subdivided_cubes[1].as_ref()],
                BooleanProgram::Operation(BooleanOp::Union),
            )
        })
        .expect("subdivided cube union must remain certified"),
    );
    let trace = hyperreal::dispatch_trace::take_trace();
    let correlation = trace.correlation_summary();
    assert!(
        correlation.dispatch_events > 0 || correlation.rational_temporaries > 0,
        "subdivided_cubes_192/Union did not emit an exact-computation path trace"
    );
    println!(
        "subdivided_cubes_192/Union: triangles={}, correlation={:?}",
        subdivided_result.results[0].triangles.len(),
        correlation
    );
    for summary in &trace.dispatch {
        println!(
            "  {}/{}/{}/{}",
            summary.layer, summary.operation, summary.path, summary.count
        );
    }

    let hull_points = (-8..=8)
        .flat_map(|x| {
            (-8..=8).flat_map(move |y| {
                (-8..=8).map(move |z| Point3::new(Real::from(x), Real::from(y), Real::from(z)))
            })
        })
        .collect::<Vec<_>>();
    hyperreal::dispatch_trace::reset();
    let hull = certified(
        hyperreal::dispatch_trace::with_recording(|| convex_hull(&CONTEXT, &hull_points))
            .expect("trace point set must span 3D"),
    );
    let trace = hyperreal::dispatch_trace::take_trace();
    let correlation = trace.correlation_summary();
    assert!(
        correlation.dispatch_events > 0 || correlation.rational_temporaries > 0,
        "convex_hull/grid_4913 did not emit an exact-computation path trace"
    );
    println!(
        "convex_hull/grid_4913: vertices={}, triangles={}, correlation={:?}",
        hull.positions.len(),
        hull.triangles.len(),
        correlation
    );
    for summary in &trace.dispatch {
        println!(
            "  {}/{}/{}/{}",
            summary.layer, summary.operation, summary.path, summary.count
        );
    }

    let cube_pair = common::cube_pair();
    let cube_refs = [
        TriangleMeshRef::new(&cube_pair[0].positions, &cube_pair[0].triangles),
        TriangleMeshRef::new(&cube_pair[1].positions, &cube_pair[1].triangles),
    ];
    let native_cube_refs = [cube_pair[0].as_ref(), cube_pair[1].as_ref()];
    let soup = trace_workload("mesh_build_polygon_soup", || {
        Ok(certified(polygon_soup(&CONTEXT, &cube_refs)?))
    });
    assert_eq!(soup.num_meshes, 2);
    assert!(!soup.polygons.is_empty());

    trace_workload("surface_arrangement_single_result", || {
        let result = certified(boolean(
            &CONTEXT,
            &native_cube_refs,
            BooleanProgram::Operation(BooleanOp::Union),
        )?);
        Ok(result.results[0].triangles.len())
    });
    let nodes = [
        BooleanExpression::Operation(BooleanOp::Union),
        BooleanExpression::Operation(BooleanOp::Intersection),
        BooleanExpression::Operation(BooleanOp::Difference),
        BooleanExpression::Operation(BooleanOp::SymmetricDifference),
    ];
    let roots = [0, 1, 2, 3];
    trace_workload("surface_arrangement_shared_four_results", || {
        let batch = certified(boolean(
            &CONTEXT,
            &native_cube_refs,
            BooleanProgram::Expressions {
                nodes: &nodes,
                roots: &roots,
            },
        )?);
        Ok(batch
            .results
            .iter()
            .map(|result| result.triangles.len())
            .sum::<usize>())
    });

    let p = |x, y, z| Point3::new(Real::from(x), Real::from(y), Real::from(z));
    let host = certified(
        convex_triangle(&CONTEXT, &p(0, 0, 0), &p(4, 0, 0), &p(0, 4, 0), 0, 0)
            .expect("host triangle must be valid"),
    );
    let cutter = certified(
        convex_triangle(&CONTEXT, &p(2, -1, -1), &p(2, 5, -1), &p(2, 2, 1), 1, 0)
            .expect("cutter triangle must be valid"),
    );
    trace_workload("polygon_clip_intersection_bvh", || {
        let clipped = certified(clip_polygon(
            &CONTEXT,
            &host,
            &Plane::axis_aligned(0, Real::from(1)),
        )?);
        assert!(
            certified(clipped.left.is_valid(&CONTEXT)?)
                || certified(clipped.right.is_valid(&CONTEXT)?)
        );

        let intersection = certified(intersect_polygons(&CONTEXT, &host, &cutter, 1)?);

        let left = certified(ExactBvh::build(&CONTEXT, std::slice::from_ref(&host))?);
        let right = certified(ExactBvh::build(&CONTEXT, std::slice::from_ref(&cutter))?);
        let mut pair_count = 0;
        certified(left.intersect_pairs(&CONTEXT, &right, |_, _| pair_count += 1)?);
        assert_eq!(pair_count, 1);
        assert!(matches!(
            intersection,
            hypermesh::PairwiseIntersection::NonCoplanarSegment(_)
        ));
        Ok(())
    });

    let retained_points = vec![p(0, 0, 0), p(2, 0, 0), p(0, 2, 0), p(0, 0, 2)];
    let coordinate_ids = vec![
        [0, 1, 2, 10, 20],
        [3, 4, 5, 10, 21],
        [6, 7, 8, 10, 22],
        [9, 10, 11, 10, 23],
    ];
    trace_workload("convex_hull_public_variants", || {
        let grouped = certified(convex_hull_with_coplanar_groups(
            &CONTEXT,
            &retained_points,
            &[],
        )?);
        let retained = certified(convex_hull_with_retained_facts(
            &CONTEXT,
            &retained_points,
            &[],
            &coordinate_ids,
        )?);
        Ok((grouped.triangles.len(), retained.triangles.len()))
    });
}
