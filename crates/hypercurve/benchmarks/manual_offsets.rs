//! Binary64 comparison workloads for Hypercurve's five private offset
//! drivers. Bulges encode circular arcs and zero bulges encode chords. Counts
//! concern returned vertices, with no claim of equal geometry or joins.

#[path = "../tests/support/offset_bench.rs"]
mod offset_bench;
use cavalier_contours::polyline::{PlineSource, PlineSourceMut as _, Polyline};
use offset_bench::{report, settings};
use std::hint::black_box;

/// Count all vertices after an outward parallel of a counterclockwise
/// fixture. Cavalier uses a signed left offset. Empty output counts as
/// an incomplete measurement on these nonempty comparison cases.
fn offset_vertices(input: &Polyline, distance: f64) -> usize {
    input
        .parallel_offset(black_box(-distance))
        .iter()
        .map(PlineSource::vertex_count)
        .sum()
}

/// Offset a unit circle by half a unit or apply the double-scale quarter
/// turn and translation. `cavalier_transformed_offset` prepares the
/// transformed input before timing. `cavalier_transform_offset` includes
/// the transform. `cavalier_transform` counts only transformed vertices.
#[test]
#[ignore = "manual performance checkpoint driver"]
fn benchmark_correlated_circle_partition_offset_driver() {
    let (mode, warmups, iterations) = settings("MAPPED_CIRCLE", "cavalier", 64);
    let mut cavalier = Polyline::new_closed();
    cavalier.add(1.0, 0.0, 1.0);
    cavalier.add(-1.0, 0.0, 1.0);
    let transform_cavalier = || {
        let mut transformed = Polyline::new_closed();
        for vertex in cavalier.iter_vertexes() {
            transformed.add(5.0 - 2.0 * vertex.y, -3.0 + 2.0 * vertex.x, vertex.bulge);
        }
        transformed
    };
    let transformed_cavalier = (mode == "cavalier_transformed_offset").then(transform_cavalier);

    let operation = || match mode.as_str() {
        "cavalier" => offset_vertices(&cavalier, 0.5),
        "cavalier_transform" => transform_cavalier().vertex_count(),
        "cavalier_transformed_offset" => {
            offset_vertices(transformed_cavalier.as_ref().unwrap(), 1.0)
        }
        "cavalier_transform_offset" => offset_vertices(&transform_cavalier(), 1.0),
        _ => panic!("unknown HYPERCURVE_MAPPED_CIRCLE_BENCH_MODE={mode:?}"),
    };
    report(
        "correlated_circle_partition_offset",
        &mode,
        warmups,
        iterations,
        operation,
    );
}

/// Offset the circular cap cut at the two reflected rational-arc images.
#[test]
#[ignore = "manual performance checkpoint driver"]
fn benchmark_nonendpoint_rational_mapped_cap_offset_driver() {
    let (mode, warmups, iterations) = settings("RATIONAL_MAPPED_CAP", "cavalier_f64_offset", 32);
    // t^2=1/2 on the rational quarter maps exactly to
    // (1/3, 2*sqrt(2)/3). The minor-arc bulge is 3-2*sqrt(2).
    let sqrt_two = 2.0_f64.sqrt();
    let mut cavalier = Polyline::new_closed();
    cavalier.add(1.0 / 3.0, 2.0 * sqrt_two / 3.0, 3.0 - 2.0 * sqrt_two);
    cavalier.add(-1.0 / 3.0, 2.0 * sqrt_two / 3.0, 0.0);

    let operation = || match mode.as_str() {
        "cavalier_f64_offset" => offset_vertices(&cavalier, 0.125),
        _ => panic!("unknown HYPERCURVE_RATIONAL_MAPPED_CAP_BENCH_MODE={mode:?}"),
    };
    report(
        "nonendpoint_rational_mapped_cap",
        &mode,
        warmups,
        iterations,
        operation,
    );
}

/// Offset the unit-circle lens bounded by two arcs of 120 degrees each.
#[test]
#[ignore = "manual performance checkpoint driver"]
fn benchmark_pair_mapped_lens_offset_driver() {
    let (mode, warmups, iterations) = settings("PAIR_MAPPED_LENS", "cavalier_f64_offset", 32);
    let sqrt_three = 3.0_f64.sqrt();
    let mut cavalier = Polyline::new_closed();
    cavalier.add(0.5, -sqrt_three / 2.0, 1.0 / sqrt_three);
    cavalier.add(0.5, sqrt_three / 2.0, 1.0 / sqrt_three);

    let operation = || match mode.as_str() {
        "cavalier_f64_offset" => offset_vertices(&cavalier, 0.125),
        _ => panic!("unknown HYPERCURVE_PAIR_MAPPED_LENS_BENCH_MODE={mode:?}"),
    };
    report(
        "pair_mapped_lens_offset",
        &mode,
        warmups,
        iterations,
        operation,
    );
}

/// Offset the cap above the horizontal chord at four fifths of the radius.
#[test]
#[ignore = "manual performance checkpoint driver"]
fn benchmark_nested_chord_mapped_cap_offset_driver() {
    let (mode, warmups, iterations) = settings("NESTED_CHORD_CAP", "cavalier_f64_offset", 32);
    let mut cavalier = Polyline::new_closed();
    cavalier.add(0.6, 0.8, 1.0 / 3.0);
    cavalier.add(-0.6, 0.8, 0.0);

    let operation = || match mode.as_str() {
        "cavalier_f64_offset" => offset_vertices(&cavalier, 0.125),
        _ => panic!("unknown HYPERCURVE_NESTED_CHORD_CAP_BENCH_MODE={mode:?}"),
    };
    report(
        "nested_chord_mapped_cap",
        &mode,
        warmups,
        iterations,
        operation,
    );
}

/// Offset the oblique cap by one eighth. In `cavalier_f64_reoffset`
/// also offset every first result by one sixteenth and sum its vertices.
#[test]
#[ignore = "manual performance checkpoint driver"]
fn benchmark_independent_oblique_chord_cap_offset_driver() {
    let (mode, warmups, iterations) = settings("OBLIQUE_CHORD_CAP", "cavalier_f64_offset", 8);
    let root_51 = 51.0_f64.sqrt();
    let mut cavalier = Polyline::new_closed();
    cavalier.add(
        0.42 + 2.0 * root_51 / 25.0,
        0.56 - 3.0 * root_51 / 50.0,
        (3.0_f64 / 17.0).sqrt(),
    );
    cavalier.add(
        0.42 - 2.0 * root_51 / 25.0,
        0.56 + 3.0 * root_51 / 50.0,
        0.0,
    );

    let operation = || match mode.as_str() {
        "cavalier_f64_offset" => offset_vertices(&cavalier, 0.125),
        "cavalier_f64_reoffset" => cavalier
            .parallel_offset(black_box(-0.125))
            .iter()
            .flat_map(|polyline| polyline.parallel_offset(black_box(-0.0625)))
            .map(|polyline| polyline.vertex_count())
            .sum(),
        _ => panic!("unknown HYPERCURVE_OBLIQUE_CHORD_CAP_BENCH_MODE={mode:?}"),
    };
    report(
        "independent_oblique_chord_cap",
        &mode,
        warmups,
        iterations,
        operation,
    );
}
