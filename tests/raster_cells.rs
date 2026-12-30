//! Verify raster ownership and inherited certainty in downstream native operations.
#![cfg(feature = "image-io")]

use csgrs::{GeometryCertainty, GeometryContext, curve};
use hypercurve::{BooleanOp, RegionPointLocation};
use image::{GrayImage, Luma};

/// A diagonal contact with the exterior cannot fill the central white-space cell.
/// The selected seven cells touch the inclusive cutoff. Keep the distinction
/// between exposed unit edges and the simplified boundary through another cut.
#[test]
fn pinched_ring_preserves_the_void_and_the_contact() {
    let image = GrayImage::from_fn(3, 3, |x, y| {
        if x == y && x != 2 {
            Luma([127])
        } else {
            Luma([128])
        }
    });
    for context in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        let trace = curve::from_image(&image, 128, context).unwrap();
        assert_eq!(trace.certainty, GeometryCertainty::Certified);
        assert_eq!(trace.value.solid_pixel_count(), 7);
        assert_eq!(trace.value.boundary_edge_count(), 16);
        let region = trace.value.region();
        for (x, y, location) in [
            (0.5, 0.5, RegionPointLocation::Outside),
            (1.5, 1.5, RegionPointLocation::Outside),
            (1.0, 1.0, RegionPointLocation::Boundary),
            (1.5, 0.5, RegionPointLocation::Inside),
        ] {
            assert_eq!(
                curve::classify_xy(region, x, y, context)
                    .unwrap()
                    .require_certified()
                    .unwrap(),
                location
            );
        }
        let empty = trace
            .and_then(|report| {
                curve::boolean(
                    report.region(),
                    report.region(),
                    BooleanOp::Difference,
                    context,
                )
            })
            .unwrap()
            .require_certified()
            .unwrap();
        assert!(empty.is_empty());
    }
}

/// Independently cancel opposite cell edges in every three-by-three selection.
/// Expand each retained straight boundary back to oriented unit edges. Exact
/// endpoints and multiplicity detect reversed holes, internal seams, missing
/// cells and duplicate coverage even when areas or loop counts agree.
#[test]
fn every_three_by_three_selection_preserves_directed_cell_edges() {
    use hypercurve::{CurveFamily2, CurvePoint2};
    use std::collections::BTreeSet;

    let grid = |point: CurvePoint2| {
        let p = point.coordinates().expect("integer endpoint");
        let index = |coordinate: &csgrs::Real| {
            (0_i32..=3)
                .find(|&n| *coordinate == csgrs::Real::from(n))
                .expect("on grid")
        };
        (index(p.x()), index(p.y()))
    };
    for mask in 0_u16..512 {
        let image = GrayImage::from_fn(3, 3, |x, y| {
            Luma([if mask & (1 << (3 * y + x)) == 0 {
                0
            } else {
                255
            }])
        });
        let mut exposed = BTreeSet::new();
        for bit in 0..9 {
            if mask & (1 << bit) == 0 {
                continue;
            }
            let (x, y) = (bit % 3, bit / 3);
            let corners = [(x, y), (x + 1, y), (x + 1, y + 1), (x, y + 1), (x, y)];
            for pair in corners.windows(2) {
                if !exposed.remove(&(pair[1], pair[0])) {
                    assert!(exposed.insert((pair[0], pair[1])));
                }
            }
        }
        for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
            let report = curve::from_image(&image, 255, policy)
                .unwrap()
                .require_certified()
                .unwrap();
            assert_eq!(report.solid_pixel_count(), mask.count_ones() as usize);
            assert_eq!(report.boundary_edge_count(), exposed.len());
            let mut actual = BTreeSet::new();
            for boundary in report.region().boundary_loops() {
                for line in boundary.curves().unwrap() {
                    assert_eq!(line.family(), CurveFamily2::Line);
                    let mut p = grid(line.start());
                    let end = grid(line.end());
                    let step = ((end.0 - p.0).signum(), (end.1 - p.1).signum());
                    assert_eq!(step.0.abs() + step.1.abs(), 1);
                    while p != end {
                        let next = (p.0 + step.0, p.1 + step.1);
                        assert!(actual.insert((p, next)), "duplicate edge for mask {mask}");
                        p = next;
                    }
                }
            }
            assert_eq!(actual, exposed, "mask {mask}, {policy:?}");
        }
    }
}

/// Zero dimensions do no row work, even at the largest opposite dimension.
/// A zero threshold includes black pixels and never consumes approximation.
#[test]
fn zero_dimensions_and_zero_threshold_have_distinct_meanings() {
    for (width, height) in [(0, u32::MAX), (u32::MAX, 0), (4, 2)] {
        let image = GrayImage::new(width, height);
        let report = curve::from_image(&image, 0, GeometryContext::APPROXIMATE_512)
            .unwrap()
            .require_certified()
            .unwrap();
        assert_eq!((report.width(), report.height()), (width, height));
        assert_eq!(report.solid_pixel_count(), (width * height) as usize);
        assert_eq!(report.region().is_empty(), width == 0 || height == 0);
    }
}

/// The hole's first emitted edge begins in a straight run. Closing the walk
/// removes that redundant vertex without losing the material island inside.
#[test]
fn nested_cells_keep_three_rectangles_and_two_material_components() {
    let image = GrayImage::from_fn(5, 5, |x, y| {
        Luma([u8::from(
            x == 0 || x == 4 || y == 0 || y == 4 || (x, y) == (2, 2),
        )])
    });
    for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        let report = curve::from_image(&image, 1, policy)
            .unwrap()
            .require_certified()
            .unwrap();
        assert_eq!(report.contour_count(), 3);
        assert_eq!(report.solid_pixel_count(), 17);
        assert_eq!(report.boundary_edge_count(), 36);
        let region = report.into_region();
        assert_eq!(region.loop_role_counts().unwrap(), (2, 1));
        assert_eq!(region.boundary_loops().len(), 3);
        for boundary in region.boundary_loops() {
            assert_eq!(boundary.curves().unwrap().len(), 4);
        }
        for (x, location) in [
            (0.5, RegionPointLocation::Inside),
            (1.5, RegionPointLocation::Outside),
            (2.5, RegionPointLocation::Inside),
        ] {
            assert_eq!(
                curve::classify_xy(&region, x, 2.5, policy)
                    .unwrap()
                    .require_certified()
                    .unwrap(),
                location
            );
        }
    }
}

/// Keep the original directed line endpoints independent. Sharing their
/// owners changed both scalar construction counts and the native SVG graph
/// even for a single cell. Run each policy on a fresh thread.
#[cfg(feature = "dispatch-trace")]
#[test]
fn unit_cell_preserves_endpoint_construction_and_admission_dispatch() {
    use hyperreal::dispatch_trace as trace;
    for policy in [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512] {
        std::thread::spawn(move || {
            let image = GrayImage::from_pixel(1, 1, Luma([128]));
            trace::reset();
            let report = trace::with_recording(|| curve::from_image(&image, 128, policy))
                .unwrap()
                .require_certified()
                .unwrap();
            let counts = trace::take_trace();
            assert_eq!(report.boundary_edge_count(), 4);
            assert_eq!(counts.path_count("real", "constructor", "one"), 51);
            assert_eq!(counts.path_count("real", "constructor", "zero"), 70);
            assert_eq!(counts.path_count("real", "constructor", "rational"), 143);
            assert_eq!(
                counts.path_count(
                    "hypercurve",
                    "line-endpoint-admission",
                    "distinct-rational"
                ),
                24
            );
            assert_eq!(
                counts.path_count(
                    "hypercurve",
                    "regularization-successor",
                    "forced-bijection"
                ),
                4
            );
            assert_eq!(counts.correlation_summary().approximation_events, 0);
        })
        .join()
        .unwrap();
    }
}
