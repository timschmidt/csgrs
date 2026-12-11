//! Polygon reconstruction, Boolean and round-offset fixtures for narrow slots, comb teeth and self-contact.

mod support;
use hypercurve::{
    Aabb2, BooleanOp, BulgeVertex2, Classification, Contour2, CurveRegion2, FillRule,
    OffsetCornerStyle2, Point2, PolylineReconstructionOptions, PredicatePolicy, Real, Segment2,
};
use proptest::prelude::*;

/// A generated integer walk and the native operands built from it.
#[derive(Clone, Debug)]
struct PolygonCase {
    /// Ordered integer samples for reconstruction, without a repeated closing point.
    source_points: Vec<(i32, i32)>,
    /// Closed nonzero-fill walk built from the original vertices.
    material: Contour2,
    /// Rectangular candidate holes supplied to native region admission.
    holes: Vec<Contour2>,
    /// Rectangle intersecting the lower portion of the source.
    cutter: CurveRegion2,
}

/// Embed a fixture coordinate or offset as an exact integer.
fn s(value: i32) -> Real {
    value.into()
}

/// Construct a Cartesian point with exact integer coordinates.
fn p(x: i32, y: i32) -> Point2 {
    Point2::new(s(x), s(y))
}

/// Create a zero-bulge vertex whose outgoing edge is straight.
fn vertex(x: i32, y: i32) -> BulgeVertex2 {
    BulgeVertex2::new(p(x, y), Real::zero())
}

/// Close the integer walk with straight edges under nonzero winding.
fn contour_from_points(points: &[(i32, i32)]) -> Contour2 {
    let vertices: Vec<_> = points.iter().map(|&(x, y)| vertex(x, y)).collect();
    Contour2::from_bulge_vertices_with_fill_rule(&vertices, FillRule::NonZero).unwrap()
}

/// Traverse the four corners counterclockwise for ordered extrema.
fn rectangle(xmin: i32, ymin: i32, xmax: i32, ymax: i32) -> Contour2 {
    contour_from_points(&[(xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax)])
}

/// Require strict predicate decisions for geometry operations in this target.
fn policy() -> PredicatePolicy {
    PredicatePolicy::STRICT
}

/// Set duplicate and distance tolerances and reserve arc fitting for runs of at least 64 points.
fn reconstruction_options() -> PolylineReconstructionOptions {
    PolylineReconstructionOptions {
        // These adversarial cases are polygonal by construction. Keep arc
        // promotion out of this test so failures localize to polygon
        // reconstruction, clipping, and offset topology rather than sampled
        // curve fitting heuristics.
        min_arc_points: 64,
        distance_tolerance: 1e-8,
        duplicate_point_tolerance: 1e-12,
        ..PolylineReconstructionOptions::default()
    }
}

/// Require finite binary64 display coordinates for this small exact fixture.
fn assert_point_finite(point: &Point2) {
    assert!(point.x().to_f64_lossy().is_some_and(f64::is_finite));
    assert!(point.y().to_f64_lossy().is_some_and(f64::is_finite));
}

/// Check display coordinates of the endpoints and, for arcs, the center and squared radius.
fn assert_segment_finite(segment: &Segment2) {
    match segment {
        Segment2::Line(line) => {
            assert_point_finite(line.start());
            assert_point_finite(line.end());
        }
        Segment2::Arc(arc) => {
            assert_point_finite(arc.start());
            assert_point_finite(arc.end());
            assert_point_finite(arc.center());
            assert!(
                arc.radius_squared()
                    .to_f64_lossy()
                    .is_some_and(f64::is_finite)
            );
        }
    }
}

/// Require a nonempty contour, inspect every segment and check any decided bounds.
fn assert_contour_finite(contour: &Contour2) {
    assert!(!contour.is_empty());
    for segment in contour.segments() {
        assert_segment_finite(segment);
    }
    if let Classification::Decided(bounds) = Aabb2::from_contour(contour).unwrap() {
        assert_point_finite(bounds.min());
        assert_point_finite(bounds.max());
    }
}

/// Admit material and candidate hole contours together under strict predicates.
fn curve_region(material: Vec<Contour2>, holes: Vec<Contour2>) -> CurveRegion2 {
    crate::support::under(&policy(), || {
        CurveRegion2::try_from_native_contours(material, holes)
    })
    .unwrap()
    .into_value()
}

/// Inspect available native contours, or check retained loop-role counts and nonempty boundaries.
fn assert_region_topology(region: &CurveRegion2, _operation: &str) {
    let classification = crate::support::under(&policy(), || region.native_contours_fast_path())
        .unwrap()
        .into_value();
    if let Some(native) = classification {
        for contour in native
            .material_contours()
            .iter()
            .chain(native.hole_contours())
        {
            assert_contour_finite(contour);
        }
        return;
    }

    let role_counts = crate::support::under(&policy(), || region.loop_role_counts())
        .unwrap()
        .into_value();
    let (material_count, hole_count) = role_counts;
    assert_eq!(material_count + hole_count, region.boundary_loops().len());
    for boundary in region.boundary_loops() {
        assert!(!boundary.is_empty());
    }
}

/// Build a material region, apply the signed round offset and inspect the resulting boundary.
fn exercise_offsets(contour: &Contour2, distance: i32) -> CurveRegion2 {
    let policy = policy();
    assert_contour_finite(contour);

    let _ =
        crate::support::under_classified_result(&policy, || contour.has_self_contacts()).unwrap();
    let source = crate::support::under(&policy, || {
        CurveRegion2::try_from_native_material_contours(vec![contour.clone()])
    })
    .unwrap()
    .into_value();
    let offset = crate::support::under(&policy, || {
        source.offset(s(distance), &OffsetCornerStyle2::Round)
    })
    .unwrap()
    .into_value();
    assert_region_topology(&offset, "offset");
    offset
}

/// Run all four regularized Booleans against the cutter and inspect each result.
fn exercise_clipping(a: &CurveRegion2, b: &CurveRegion2) {
    let policy = policy();

    for op in [
        BooleanOp::Union,
        BooleanOp::Intersection,
        BooleanOp::Difference,
        BooleanOp::Xor,
    ] {
        let region = crate::support::under(&policy, || a.boolean_region(b, op))
            .unwrap()
            .into_value();
        assert_region_topology(&region, "Boolean");
    }
}

/// Duplicate a sample and close the input, then reconstruct the contour and query self-intersections.
fn reconstruct(points: &[(i32, i32)]) -> Contour2 {
    let mut samples: Vec<_> = points.iter().map(|&(x, y)| p(x, y)).collect();
    if samples.len() > 3 {
        samples.insert(1, samples[1].clone());
        samples.push(samples[0].clone());
    }

    let contour =
        Contour2::reconstruct_from_closed_polyline(&samples, reconstruction_options()).unwrap();
    assert_contour_finite(&contour);
    let _ = crate::support::under_value(&policy(), || contour.intersect_self()).unwrap();
    contour
}

/// Offset a reconstruction when its self-contact query decides it is simple.
fn exercise_reconstruction(points: &[(i32, i32)]) {
    let contour = reconstruct(points);
    if crate::support::under_classified_result(&policy(), || contour.has_self_contacts()).unwrap()
        == Classification::Decided(false)
    {
        exercise_offsets(&contour, 1);
    }
}

/// Create a U-shaped walk with arms and base of the requested thickness.
fn large_concavity(width: i32, height: i32, throat: i32) -> Vec<(i32, i32)> {
    let arm = throat.max(1);
    vec![
        (0, 0),
        (width, 0),
        (width, height),
        (width - arm, height),
        (width - arm, arm),
        (arm, arm),
        (arm, height),
        (0, height),
    ]
}

/// Cut an interior slot down to one unit above the base.
fn slender_concavity(width: i32, height: i32, slot_x: i32, slot_width: i32) -> Vec<(i32, i32)> {
    let left = slot_x.clamp(1, width - slot_width - 1);
    let right = left + slot_width;
    vec![
        (0, 0),
        (width, 0),
        (width, height),
        (right, height),
        (right, 1),
        (left, 1),
        (left, height),
        (0, height),
    ]
}

/// Generate a row of rectangular recesses with their floors at unit height.
fn comb_concavity(width: i32, height: i32, teeth: usize) -> Vec<(i32, i32)> {
    let mut points = vec![(0, 0), (width, 0), (width, height)];
    let step = (width / (teeth as i32 * 2 + 1)).max(1);
    for tooth in (0..teeth).rev() {
        let x_outer = (2 * tooth as i32 + 2) * step;
        let x_inner = (2 * tooth as i32 + 1) * step;
        points.push((x_outer, height));
        points.push((x_outer, 1));
        points.push((x_inner, 1));
        points.push((x_inner, height));
    }
    points.push((0, height));
    points
}

/// Cross two diagonal edges at the center of a square.
fn bowtie(size: i32) -> Vec<(i32, i32)> {
    vec![(0, 0), (size, size), (0, size), (size, 0)]
}

/// Select a concave walk and construct its candidate hole and clipping rectangle.
fn polygon_case(kind: u8, width: i32, height: i32, offset: i32, teeth: usize) -> PolygonCase {
    let width = width.max(8);
    let height = height.max(8);
    let source_points = match kind % 4 {
        0 => large_concavity(width, height, offset.max(2).min(width.min(height) / 3)),
        1 => slender_concavity(width, height, offset.max(1).min(width - 3), 1),
        2 => comb_concavity(width, height, teeth.clamp(2, 5)),
        _ => {
            let mut points = large_concavity(width, height, 2);
            points.splice(3..3, [(width / 2, height + offset.max(2))]);
            points
        }
    };
    let material = contour_from_points(&source_points);
    let hole = rectangle(
        width / 3,
        2,
        (width / 3 + 2).min(width - 2),
        4.min(height - 2),
    );
    let cutter = curve_region(
        vec![rectangle(
            width / 4,
            -1,
            width + offset.max(2),
            (height / 2).max(3),
        )],
        Vec::new(),
    );

    PolygonCase {
        source_points,
        material,
        holes: vec![hole],
        cutter,
    }
}

proptest! {
    #![proptest_config(ProptestConfig {
        cases: 96,
        failure_persistence: Some(Box::new(proptest::test_runner::FileFailurePersistence::WithSource("proptest-regressions"))),
        max_shrink_iters: 256,
        ..ProptestConfig::default()
    })]

    /// Expand generated material walks and erode the rectangular fixtures under strict policy.
    #[test]
    fn adversarial_concave_polygons_keep_offset_outputs_finite(
        kind in 0_u8..4,
        width in 12_i32..80,
        height in 12_i32..80,
        offset in 1_i32..24,
        teeth in 2_usize..6,
        distance in 1_i32..4,
    ) {
        let case = polygon_case(kind, width, height, offset, teeth);
        exercise_offsets(&case.material, distance);
        for hole in &case.holes {
            exercise_offsets(hole, -distance);
        }
    }

    /// Exercise regularized clipping on generated contours supplied with a hole.
    #[test]
    fn adversarial_regions_with_holes_support_clipping(
        kind in 0_u8..4,
        width in 16_i32..96,
        height in 16_i32..96,
        offset in 2_i32..32,
        teeth in 2_usize..6,
    ) {
        let case = polygon_case(kind, width, height, offset, teeth);
        let region = curve_region(vec![case.material], case.holes);
        exercise_clipping(&region, &case.cutter);
    }

    /// Reconstruct generated concavities with repeated points before inspecting contacts and offsets.
    #[test]
    fn adversarial_closed_polyline_reconstruction_feeds_topology_safely(
        kind in 0_u8..4,
        width in 12_i32..80,
        height in 12_i32..80,
        offset in 1_i32..24,
        teeth in 2_usize..6,
    ) {
        let case = polygon_case(kind, width, height, offset, teeth);
        exercise_reconstruction(&case.source_points);
    }
}

/// Check that the authored bowtie reports its crossing and exercise its reconstruction.
#[test]
fn self_intersecting_closed_polyline_reconstruction_evidence_contacts() {
    let points = bowtie(12);
    let contour = contour_from_points(&points);

    assert_eq!(
        crate::support::under_classified_result(&policy(), || contour.has_self_contacts()).unwrap(),
        Classification::Decided(true)
    );
    exercise_reconstruction(&points);
}

/// Offset a reconstructed narrow slot after adding duplicate and closing samples.
#[test]
fn reconstructed_slender_concavity_offsets_through_authoritative_region() {
    let case = polygon_case(1, 60, 12, 1, 2);
    let mut samples: Vec<_> = case.source_points.iter().map(|&(x, y)| p(x, y)).collect();
    samples.insert(1, samples[1].clone());
    samples.push(samples[0].clone());

    let contour =
        Contour2::reconstruct_from_closed_polyline(&samples, reconstruction_options()).unwrap();
    let source = crate::support::under(&policy(), || {
        CurveRegion2::try_from_native_material_contours(vec![contour])
    })
    .unwrap()
    .into_value();
    let offset = crate::support::under(&policy(), || {
        source.offset(s(1), &OffsetCornerStyle2::Round)
    })
    .unwrap()
    .into_value();
    assert_region_topology(&offset, "offset");
}

/// Require the reconstructed comb to reach offset and retain its tooth, open slot and outer edge.
#[test]
fn reconstructed_collapsed_comb_offsets_through_authoritative_region() {
    use hypercurve::RegionPointLocation::{Boundary, Inside, Outside};
    // Three teeth is the persisted minimum. Four teeth is the original dedicated fixture.
    for (teeth, slot_x) in [(3, 7), (4, 6)] {
        let case = polygon_case(2, 40, 12, 1, teeth);
        let contour = reconstruct(&case.source_points);
        assert!(!crate::support::under_value(&policy(), || contour.has_self_contacts()).unwrap());
        let offset = exercise_offsets(&contour, 1);
        for (x, y, expected) in [
            (2, 6, Inside),
            (slot_x, 6, Outside),
            (-1, 4, Boundary),
            (-2, 4, Outside),
        ] {
            assert_eq!(
                crate::support::under_value(&policy(), || offset.classify_point(&p(x, y).into()))
                    .unwrap(),
                expected,
                "at ({x}, {y}) with {teeth} teeth"
            );
        }
    }
}

/// Replay the two minimized offset-only seeds with exact probes on the expanded left edge.
#[test]
fn persisted_spike_and_comb_offsets_retain_exterior_boundary() {
    use hypercurve::RegionPointLocation::{Boundary, Inside, Outside};
    for (case, distance) in [
        (polygon_case(3, 32, 50, 14, 2), 2),
        (polygon_case(2, 70, 12, 1, 4), 1),
    ] {
        let expanded = exercise_offsets(&case.material, distance);
        for (x, expected) in [(-distance - 1, Outside), (-distance, Boundary), (0, Inside)] {
            assert_eq!(
                crate::support::under_value(&policy(), || expanded.classify_point(&p(x, 5).into()))
                    .unwrap(),
                expected
            );
        }
        for hole in &case.holes {
            assert!(exercise_offsets(hole, -distance).is_empty());
        }
    }
}

/// Exercise offsets, four Booleans and reconstruction on a fixed narrow-slot polygon.
#[test]
fn polygon_with_hole_cut_through_slender_concavity_stays_structurally_valid() {
    let case = polygon_case(1, 64, 40, 31, 3);
    let region = curve_region(vec![case.material.clone()], case.holes.clone());

    exercise_offsets(&case.material, 1);
    for hole in &case.holes {
        exercise_offsets(hole, -1);
    }
    exercise_clipping(&region, &case.cutter);
    exercise_reconstruction(&case.source_points);
}
