//! Time single and batched containment queries and filled area on separated rectangles.
//! Each fixture is constructed before its timer starts. The area timing includes formatting.

/// Compile the shared predicate-scope adapters used by the strict queries.
#[path = "../tests/support/mod.rs"]
mod support;
use std::hint::black_box;
use std::time::Instant;

use hypercurve::{
    BulgeVertex2, Classification, Contour2, ContourPointLocation, CurveRegion2, CurveResult,
    Point2, PredicatePolicy, Real, RegionPointLocation,
};

/// Lift an integer fixture coordinate or bulge into the exact scalar domain.
fn s(value: i32) -> Real {
    value.into()
}

/// Construct a Cartesian fixture point from two integers.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(s(x), s(y))
}

/// Give the vertex a zero bulge so its outgoing edge is straight.
fn vertex(x: i32, y: i32) -> BulgeVertex2 {
    BulgeVertex2::new(p(x, y), s(0))
}

/// Build the closed rectangle in increasing x and y bounds, requiring contour admission.
fn rectangle(xmin: i32, ymin: i32, xmax: i32, ymax: i32) -> Contour2 {
    Contour2::from_bulge_vertices(&[
        vertex(xmin, ymin),
        vertex(xmax, ymin),
        vertex(xmax, ymax),
        vertex(xmin, ymax),
    ])
    .unwrap()
}

/// Admit one four-unit material square per index, with a ten-unit horizontal pitch.
fn sparse_region(contour_count: i32) -> CurveRegion2 {
    let mut contours = Vec::with_capacity(contour_count as usize);
    for index in 0..contour_count {
        let x = index * 10;
        contours.push(rectangle(x, 0, x + 4, 4));
    }
    CurveRegion2::try_from_native_material_contours(contours).unwrap()
}

/// Time repeated strict classifications beyond the square bounds, requiring Outside each time.
fn bench_contour_bbox_miss(iterations: u32) -> CurveResult<()> {
    let contour = rectangle(0, 0, 10, 10);
    let point = p(100, 100);
    let policy = PredicatePolicy::STRICT;
    let started = Instant::now();
    let mut outside_count = 0_usize;

    for _ in 0..iterations {
        match crate::support::under_classified(&policy, || contour.classify_point(&point)) {
            Classification::Decided(ContourPointLocation::Outside) => {
                outside_count += black_box(1);
            }
            other => panic!("contour bbox miss benchmark expected outside, got {other:?}"),
        }
    }

    let elapsed = started.elapsed();
    println!(
        "contour_bbox_miss_classify: {iterations} iterations in {elapsed:?} ({:?}/iter), outside={outside_count}",
        elapsed / iterations
    );
    Ok(())
}

/// Time batches of 64 identical exterior points under the default policy and check every result.
fn bench_batched_contour_bbox_miss(iterations: u32) -> CurveResult<()> {
    let contour = rectangle(0, 0, 10, 10);
    let points = vec![p(100, 100); 64];
    let _policy = PredicatePolicy::STRICT;
    let started = Instant::now();
    let mut outside_count = 0_usize;

    for _ in 0..iterations {
        for result in contour.classify_points(black_box(&points)) {
            match result {
                Ok(ContourPointLocation::Outside) => {
                    outside_count += black_box(1);
                }
                other => panic!("batched contour bbox miss expected outside, got {other:?}"),
            }
        }
    }

    let elapsed = started.elapsed();
    println!(
        "batched_contour_bbox_miss_classify_64: {iterations} batches in {elapsed:?} ({:?}/batch), outside={outside_count}",
        elapsed / iterations
    );
    Ok(())
}

/// Time strict queries beyond the complete 120-contour region and require Outside.
fn bench_sparse_region_outside(iterations: u32) -> Result<(), Box<dyn std::error::Error>> {
    let region = sparse_region(120);
    let point = hypercurve::CurvePoint2::from(p(5_000, 5_000));
    let policy = PredicatePolicy::STRICT;
    let started = Instant::now();
    let mut outside_count = 0_usize;

    for _ in 0..iterations {
        match crate::support::under(&policy, || region.classify_point(&point))?.into_value() {
            RegionPointLocation::Outside => {
                outside_count += black_box(1);
            }
            other => panic!("sparse outside benchmark expected outside, got {other:?}"),
        }
    }

    let elapsed = started.elapsed();
    println!(
        "sparse_region_outside_classify: {iterations} iterations in {elapsed:?} ({:?}/iter), outside={outside_count}",
        elapsed / iterations
    );
    Ok(())
}

/// Alternate distant and interior probes across a 64-point batch and count decided nonboundary locations.
fn bench_batched_sparse_region(iterations: u32) -> Result<(), Box<dyn std::error::Error>> {
    let region = sparse_region(120);
    let points = (0..64)
        .map(|index| {
            hypercurve::CurvePoint2::from(if index % 2 == 0 {
                p(5_000, 5_000)
            } else {
                p(612, 2)
            })
        })
        .collect::<Vec<_>>();
    let policy = PredicatePolicy::STRICT;
    let started = Instant::now();
    let mut decided_count = 0_usize;

    for _ in 0..iterations {
        for result in crate::support::under(&policy, || region.classify_points(black_box(&points)))?
            .into_value()
        {
            match result {
                RegionPointLocation::Inside | RegionPointLocation::Outside => {
                    decided_count += black_box(1)
                }
                other => panic!("batched sparse region benchmark became non-decided: {other:?}"),
            }
        }
    }

    let elapsed = started.elapsed();
    println!(
        "batched_sparse_region_classify_64: {iterations} batches in {elapsed:?} ({:?}/batch), decided={decided_count}",
        elapsed / iterations
    );
    Ok(())
}

/// Query one square interior repeatedly and require Inside on every strict classification.
fn bench_sparse_region_single_hit(iterations: u32) -> Result<(), Box<dyn std::error::Error>> {
    let region = sparse_region(120);
    let point = hypercurve::CurvePoint2::from(p(612, 2));
    let policy = PredicatePolicy::STRICT;
    let started = Instant::now();
    let mut inside_count = 0_usize;

    for _ in 0..iterations {
        match crate::support::under(&policy, || region.classify_point(&point))?.into_value() {
            RegionPointLocation::Inside => {
                inside_count += black_box(1);
            }
            other => panic!("sparse single-hit benchmark expected inside, got {other:?}"),
        }
    }

    let elapsed = started.elapsed();
    println!(
        "sparse_region_single_hit_classify: {iterations} iterations in {elapsed:?} ({:?}/iter), inside={inside_count}",
        elapsed / iterations
    );
    Ok(())
}

/// Require a filled area on each call and fold its debug-text length into the timing checksum.
fn bench_sparse_region_filled_area(iterations: u32) -> Result<(), Box<dyn std::error::Error>> {
    let region = sparse_region(120);
    let policy = PredicatePolicy::STRICT;
    let started = Instant::now();
    let mut checksum = 0_usize;

    for _ in 0..iterations {
        match crate::support::under(&policy, || region.filled_area())?.into_value() {
            Some(area) => {
                checksum ^= format!("{area:?}").len();
            }
            other => panic!("sparse area benchmark expected exact filled area, got {other:?}"),
        }
    }

    let elapsed = started.elapsed();
    println!(
        "sparse_region_filled_area: {iterations} iterations in {elapsed:?} ({:?}/iter), checksum={checksum}",
        elapsed / iterations
    );
    Ok(())
}

/// Run the six fixed workloads with positive repetition counts for the per-call or per-batch timings.
fn main() -> Result<(), Box<dyn std::error::Error>> {
    bench_contour_bbox_miss(100_000)?;
    bench_batched_contour_bbox_miss(10_000)?;
    bench_sparse_region_outside(10_000)?;
    bench_sparse_region_single_hit(10_000)?;
    bench_batched_sparse_region(1_000)?;
    bench_sparse_region_filled_area(10_000)?;
    Ok(())
}
