//! Check source graphics through the public loader and native board handoff.

use super::{BoardModel, load_kicad_pcb};
use crate::{
    Scalar,
    scalar::{scalar, try_compare},
};

/// Parse an isolated board, including the same file and source-context path as the CLI.
fn board(items: &str) -> BoardModel {
    load(items).unwrap()
}

/// Exercise malformed placements through the same temporary board path.
fn load(items: &str) -> anyhow::Result<BoardModel> {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("graphic.kicad_pcb");
    std::fs::write(&path, format!("(kicad_pcb {items})")).unwrap();
    load_kicad_pcb(&path)
}

/// A diagonal radius from the center has squared length two exactly.
#[test]
fn circle_area_does_not_square_a_rounded_radius() {
    let model = board("(gr_circle (center 0 0) (end 1 1) (layer Edge.Cuts))");
    let disk = model.board_outline.unwrap();
    assert_eq!(
        try_compare(&disk.try_area().unwrap(), &(Scalar::from(2) * Scalar::pi())),
        Ok(std::cmp::Ordering::Equal)
    );
    assert_eq!(
        disk.classify_xy(1.into(), 1.into()),
        Ok(hypercurve::RegionPointLocation::Boundary)
    );
}

/// A decimal radius of one survives a translation of 10²⁰.
#[test]
fn distinct_circle_points_with_identical_display_coordinates() {
    let model = board(
        "(gr_circle (center 100000000000000000000 0) (end 100000000000000000001 0) (layer Edge.Cuts))",
    );
    let disk = model.board_outline.unwrap();
    assert_eq!(
        try_compare(&disk.try_area().unwrap(), &Scalar::pi()),
        Ok(std::cmp::Ordering::Equal)
    );
}

/// Tiny and huge radii are legal regardless of the square's binary64 range.
#[test]
fn panel_radius_is_a_source_measurement() {
    for size in ["1e-200", "1e200"] {
        let model = board(&format!(
            "(gr_circle (center 0 0) (end {size} 0) (layer Panel))"
        ));
        let disk = model.panel_features.unwrap();
        assert_eq!(
            disk.classify_xy(scalar(size), 0.into()),
            Ok(hypercurve::RegionPointLocation::Boundary)
        );
    }
}

/// Form the midpoint before projecting the anchor. The sum would overflow.
#[test]
fn large_footprint_anchor_stays_finite() {
    let model =
        board("(footprint X (fp_line (start 1e308 0) (end 1e308 2) (width 1e307) (layer F.Cu)))");
    assert_eq!(model.copper.len(), 1);
    assert_eq!(model.copper[0].location, [scalar("1e308"), 1.into()]);
    assert_eq!(model.copper[0].region.try_area().unwrap(), scalar("2e307"));
}

/// Translation must not collapse an entire positive-width local line.
#[test]
fn shifted_line_keeps_exact_width_and_source_anchor() {
    let model =
        board("(footprint X (at 1e20 0) (fp_line (start 0 0) (end 1 0) (width 0.1) (layer F.Cu)))");
    assert_eq!(model.copper.len(), 1);
    assert_eq!(
        model.copper[0].location,
        [scalar("100000000000000000000.5"), 0.into()]
    );
    assert_eq!(
        model.all_copper().unwrap().try_area().unwrap(),
        scalar("0.1")
    );
}

/// A failed curve remains a source error, including alongside valid copper.
#[test]
fn failed_stroke_cannot_be_filtered_by_exterior_length() {
    let model = board(
        "(footprint X (fp_line (start 0 0) (end 1 0) (width 1) (layer F.Cu)) (fp_curve (pts (xy 0 0) (xy 1e308 1) (xy -1e308 1) (xy 2 0)) (width 1) (layer F.Cu)))",
    );
    assert_eq!(model.copper.len(), 2);
    assert!(model.copper[0].region.try_area().is_ok());
    assert!(model.copper[1].region.try_area().is_err());
    assert!(model.all_copper().is_err());
}

/// Positive KiCad rotation maps the local X axis toward negative board Y.
/// The strip and anchor must agree on each selected layer.
#[test]
fn quarter_turn_uses_pad_coordinates_on_both_layers() {
    let model = board(
        "(footprint X (at 10 20 90) (fp_line (start 1 0) (end 3 0) (stroke (width 0.2)) (layer *.Cu)))",
    );
    assert_eq!(model.copper.len(), 2);
    for (feature, layer) in model.copper.iter().zip(["F.Cu", "B.Cu"]) {
        assert_eq!(feature.layer, layer);
        assert_eq!(feature.location, [Scalar::from(10), Scalar::from(18)]);
        assert_eq!(
            feature.region.classify_xy(scalar("10.1"), 18.into()),
            Ok(hypercurve::RegionPointLocation::Boundary)
        );
        assert_eq!(
            feature.region.classify_xy(10.into(), 22.into()),
            Ok(hypercurve::RegionPointLocation::Outside)
        );
    }
}

/// Both graphics survive the custom-pad aggregation and native placement.
#[test]
fn custom_pad_retains_separate_source_primitives() {
    let model = board(
        "(footprint X (pad 1 smd custom (at 10 2) (size 1 1) (layers F.Cu) (primitives
        (gr_line (start 0 0) (end 1 0) (width 1e-400))
        (gr_circle (center 2 0) (end 3 1) (fill yes)))))",
    );
    assert_eq!(model.copper.len(), 2);
    assert_eq!(model.copper[0].region.try_area().unwrap(), scalar("1e-400"));
    assert_eq!(
        model.copper[1].region.classify_xy(13.into(), 3.into()),
        Ok(hypercurve::RegionPointLocation::Boundary)
    );
}

/// Omitting the placement defaults to the origin. A present malformed
/// placement matters only to artwork selected for copper.
#[test]
fn placement_failure_reaches_the_loader_with_path() {
    let art = |layer: &str| {
        format!("(footprint X (at invalid 0) (fp_circle (center 0 0) (end 1 0) (layer {layer})))")
    };
    assert!(board(&art("F.SilkS")).copper.is_empty());
    let error = load(&art("F.Cu")).err().unwrap();
    assert!(error.to_string().contains("graphic.kicad_pcb"));
    assert!(
        error
            .downcast_ref::<crate::PcbGeometryUncertainty>()
            .is_some()
    );
}

/// A native disk can outlive its drawing. The hollow adapter depends
/// on that finite radius for constructing chords and must fail visibly.
#[test]
fn nonprojectable_radius_distinguishes_disk_and_chords() {
    let art = |fill: &str| {
        board(&format!(
            "(footprint X (fp_circle (center 0 0) (end 1e400 0) (fill {fill}) (layer F.Cu)))"
        ))
    };
    let disk = art("yes");
    assert_eq!(disk.copper.len(), 1);
    assert_eq!(
        disk.copper[0].region.classify_xy(scalar("1e400"), 0.into()),
        Ok(hypercurve::RegionPointLocation::Boundary)
    );
    let stroke = art("no");
    assert_eq!(stroke.copper.len(), 1);
    assert!(stroke.all_copper().is_err());
}

/// Shuffled, reversed edges close on equivalent rational tokens.
/// Both X coordinates map to one display value, yet enclose a unit strip.
#[test]
fn stitched_edges_use_source_coordinates_through_boolean_replay() {
    let outline = board(
        "
       (gr_line (start 1e20 0) (end 1e20 3) (layer Edge.Cuts))
       (gr_line (start 100000000000000000001 0) (end 1e20 0) (layer Edge.Cuts))
       (gr_line (start 100000000000000000001 3) (end 100000000000000000000.0 3) (layer Edge.Cuts))
       (gr_line (start 100000000000000000001 3) (end 100000000000000000001 0) (layer Edge.Cuts))",
    )
    .board_outline
    .unwrap();
    assert_eq!(outline.try_area().unwrap(), Scalar::from(3));
    let reference =
        board("(gr_rect (start 100000000000000000001 0) (end 1e20 3) (layer Edge.Cuts))")
            .board_outline
            .unwrap();
    assert_eq!(reference.try_area().unwrap(), Scalar::from(3));
    assert!(outline.try_xor(&reference).unwrap().try_is_empty().unwrap());
    assert_eq!(
        outline.classify_xy(scalar("100000000000000000000.5"), 2.into()),
        Ok(hypercurve::RegionPointLocation::Inside)
    );
}

/// A nonrepresentable translation cannot delete an open edge.
/// The independent Edge.Cuts stroke has a fixed 0.05 mm width.
#[test]
fn open_edge_retains_the_decimal_fallback_outside_display_range() {
    use crate::PcbRegionExt;
    let outline = board("(gr_line (start 1e400 0) (end 1e400 2) (width 8) (layer Edge.Cuts))")
        .board_outline
        .unwrap();
    assert_eq!(outline.try_area().unwrap(), scalar("0.1"));
    assert!(outline.try_to_multipolygon().is_err());
}

/// Panels keep the 0.01 mm width floor and honor larger decimal widths.
#[test]
fn panel_width_floor_is_exact() {
    for (width, area) in [("0.001", "0.03"), ("0.11", "0.33")] {
        let profile=board(&format!("(gr_line (start 100000000000000000000 0) (end 100000000000000000003 0) (stroke (width {width})) (layer User.Panel))")).panel_features.unwrap();
        assert_eq!(profile.try_area().unwrap(), scalar(area));
    }
}

/// Two nested rings made of line records are separate outline occurrences.
/// The cutout screen needs both even though the fill union covers the inner one.
#[test]
fn multiple_line_loops_survive_as_independent_outlines() {
    use crate::PcbRegionExt;
    let ring = |a, b| {
        format!(
            "
        (gr_line (start {a} {a}) (end {b} {a}) (layer Edge.Cuts))
        (gr_line (start {a} {b}) (end {b} {b}) (layer Edge.Cuts))
        (gr_line (start {a} {a}) (end {a} {b}) (layer Edge.Cuts))
        (gr_line (start {b} {a}) (end {b} {b}) (layer Edge.Cuts))"
        )
    };
    let outline = board(&(ring(0, 10) + &ring(1, 3))).board_outline.unwrap();
    let rings = outline.try_to_multipolygon().unwrap();
    assert_eq!(rings.0.len(), 2);
    assert_eq!(rings.0[0].try_area().unwrap(), Scalar::from(100));
    assert_eq!(rings.0[1].try_area().unwrap(), Scalar::from(4));
    assert_eq!(outline.try_area().unwrap(), Scalar::from(100));
    let nesting = crate::checks::board_outline_nesting_readiness("Edge.Cuts", &outline);
    assert_eq!(nesting.len(), 1);
    assert_eq!(nesting[0].locations(), vec![[2., 2.]]);
    let inside = board("(gr_circle (center 2 2) (end 2.5 2) (layer Panel))")
        .panel_features
        .unwrap();
    let findings = crate::checks::board_outline_cutout_clearance(
        "panel",
        &inside,
        "Edge.Cuts",
        &outline,
        &Scalar::zero(),
        &Scalar::zero(),
    );
    assert_eq!(findings.len(), 1);
    assert_eq!(findings[0].check(), "board-outline-cutout-clearance");
}

/// A source bow tie crosses at (0.15, 0.15) even if its two faces
/// regularize to separate material loops.
#[test]
fn source_crossing_retains_exact_area_and_original_visit() {
    let profile =
        board("(gr_poly (pts (xy 0 0) (xy 0.3 0.3) (xy 0 0.3) (xy 0.3 0)) (layer Edge.Cuts))")
            .board_outline
            .unwrap();
    assert_eq!(profile.try_area().unwrap(), scalar("0.045"));
    let hits = crate::checks::board_outline_self_intersection_readiness("Edge.Cuts", &profile);
    assert_eq!(hits.len(), 1);
    assert_eq!(hits[0].check(), "board-outline-self-intersection-readiness");
    assert_eq!(hits[0].locations(), vec![[0.15, 0.15]]);
}

/// Zone coordinates and their anchor must come from the same source
/// sequence, including the first point outside the binary64 range.
#[test]
fn zone_retains_all_source_vertices() {
    let model = board("(zone (layer F.Cu) (polygon (pts (xy 1e400 0) (xy 0 1) (xy 0 0))))");
    assert_eq!(model.copper.len(), 1);
    assert_eq!(model.copper[0].location, [scalar("1e400"), Scalar::zero()]);
    assert_eq!(model.copper[0].region.try_area().unwrap(), scalar("5e399"));
}

/// A missing numeric field inside a source ring must not splice the
/// flanking edges into an apparently valid triangle.
#[test]
fn malformed_vertex_prevents_partial_fill() {
    let text = "(pts (xy 0 0) (xy 2 0) (xy missing 2) (xy 0 2))";
    let outline = board(&format!("(gr_poly {text} (layer Edge.Cuts))"))
        .board_outline
        .unwrap();
    assert!(outline.try_area().is_err());
    let zone = board(&format!("(zone (layer F.Cu) (polygon {text}))"));
    assert!(zone.all_copper().is_err());
}

/// Both filled and open artwork are placed after constructing their
/// source vertices. Local vertices separated by one still define a side.
#[test]
fn footprint_and_custom_rings_keep_decimal_sides() {
    let points = "(pts (xy 1e20 0) (xy 100000000000000000001 0) (xy 1e20 2))";
    let corners = "(start 1e20 0) (end 100000000000000000001 2)";
    for item in [
        format!("(fp_poly {points} (layer F.Cu))"),
        format!("(pad 1 smd custom (size 7 7) (layers F.Cu) (primitives (gr_poly {points})))"),
    ] {
        let model = board(&format!("(footprint X {item})"));
        assert_eq!(model.copper.len(), 1);
        assert_eq!(model.copper[0].region.try_area().unwrap(), Scalar::one());
    }
    let model = board(&format!(
        "(footprint X (fp_rect {corners} (layer F.Cu) (fill no) (width 0.1)))"
    ));
    assert_eq!(model.copper.len(), 4);
    for (i, feature) in model.copper.iter().enumerate() {
        assert_eq!(
            feature.region.try_area().unwrap(),
            scalar(if i % 2 == 0 { "0.1" } else { "0.2" })
        );
        assert_eq!(
            feature.location,
            [scalar("100000000000000000000.5"), Scalar::one()]
        );
    }
}

/// A closed prefix with a dangling edge is an open component. Do not
/// discard its branch or demote the separate closed triangle.
#[test]
fn attached_branch_and_disjoint_component_keep_their_own_roles() {
    use crate::PcbRegionExt;
    let outline = board(
        "
    (gr_line (start 0 0) (end 1 0) (layer Edge.Cuts))
    (gr_line (start 5 0) (end 7 0) (layer Edge.Cuts))
    (gr_line (start 1 0) (end 1 1) (layer Edge.Cuts))
    (gr_line (start 1 1) (end 0 1) (layer Edge.Cuts))
    (gr_line (start 0 1) (end 0 0) (layer Edge.Cuts))
    (gr_line (start 7 0) (end 5 1) (layer Edge.Cuts))
    (gr_line (start 5 1) (end 5 0) (layer Edge.Cuts))
    (gr_line (start 1 1) (end 2 1) (layer Edge.Cuts))",
    )
    .board_outline
    .unwrap();
    let report = outline.try_to_multipolygon().unwrap();
    assert_eq!(report.0.len(), 6);
    for (i, p) in report.0.iter().enumerate() {
        assert_eq!(
            p.try_area().unwrap(),
            if i == 1 {
                Scalar::one()
            } else {
                scalar("0.05")
            }
        );
    }
}

/// The final endpoint is one exact decimal unit away despite coincident
/// projections. Opposite signs at the first edge must also stay distinct.
#[test]
fn equal_display_positions_do_not_close_a_gap() {
    use crate::PcbRegionExt;
    let profile = board(
        "
    (gr_line (start -1 0) (end 1 0) (layer Edge.Cuts))
    (gr_line (start 1 0) (end 1 1) (layer Edge.Cuts))
    (gr_line (start 1 1) (end -1 1) (layer Edge.Cuts))
    (gr_line (start -1 1) (end -1 1e-400) (layer Edge.Cuts))",
    )
    .board_outline
    .unwrap();
    let report = profile.try_to_multipolygon().unwrap();
    assert_eq!(report.0.len(), 4);
    assert_eq!(
        report.0[3].try_area().unwrap(),
        scalar("0.05") * (Scalar::one() - scalar("1e-400"))
    );
}

/// Malformed required coordinates cannot justify the custom pad size
/// rectangle, partial copper or a missing footprint feature.
#[test]
fn invalid_source_pairs_cannot_be_omitted_from_copper() {
    for (name, field) in [("rect", "start"), ("circle", "center"), ("line", "start")] {
        let item = format!("({field} invalid 0) (end 2 2)");
        for prior in ["", "(gr_line (start 0 0) (end 1 0))"] {
            let model = board(&format!(
                "(footprint X (pad 1 smd custom (size 8 8) (layers F.Cu) (primitives {prior} (gr_{name} {item}))))"
            ));
            assert!(model.all_copper().is_err(), "{name}");
        }
        let art = |layer: &str| format!("(footprint X (fp_{name} {item} (layer {layer})))");
        assert!(load(&art("F.Cu")).is_err());
        assert!(board(&art("F.SilkS")).copper.is_empty());
        assert!(
            board(&format!("(gr_{name} {item} (layer Edge.Cuts))"))
                .board_outline
                .unwrap()
                .try_area()
                .is_err()
        );
    }
}

/// A placed crossing moves with its source, even after two placements.
#[test]
fn mapped_source_visit_survives_multiple_placements() {
    use crate::geometry::{Polygon, polygon_to_profile, transform_polygon};
    let ring = [[0, 0], [3, 3], [0, 3], [3, 0]].map(|p| p.map(|v| Scalar::from(v) * scalar("0.1")));
    let local = Polygon::from_source_ring(&ring);
    let first = transform_polygon(&local, [2., 1.], 90.);
    let final_ring = transform_polygon(&first, [3., 4.], 90.);
    let profile = polygon_to_profile(final_ring, None);
    let hits = crate::checks::board_outline_self_intersection_readiness("Edge.Cuts", &profile);
    assert_eq!(hits.len(), 1);
    assert_eq!(hits[0].locations(), vec![[1.85, 5.85]]);
}

/// A refused build cannot publish a usable ring. Retry from the same tokens.
#[test]
fn source_ring_denial_and_retry() {
    let triangle = [[0, 0], [2, 0], [0, 1]].map(|p| p.map(Scalar::from));
    let mut refused = None;
    let result = hypercurve::evaluate_with_budget(
        crate::PREDICATE_POLICY,
        hypercurve::WorkBudget::ZERO,
        || {
            crate::test_support::deny_refinement();
            refused = Some(crate::geometry::Polygon::from_source_ring(&triangle));
        },
    );
    assert!(result.result.is_err());
    assert!(refused.unwrap().try_area().is_err());
    assert_eq!(
        crate::geometry::Polygon::from_source_ring(&triangle)
            .try_area()
            .unwrap(),
        Scalar::one()
    );
}

/// A present invalid width cannot select an absent-field default, a
/// nested substitute or a partial copper union with a valid neighbor.
#[test]
fn invalid_graphic_width_blocks_footprint_copper() {
    for width in [
        "(width invalid)",
        "(width invalid) (stroke (width 1))",
        "(stroke (width))",
        "(width (value 1))",
        "(width 1 2)",
        "(width 1) (width 2)",
        "(stroke (width 1) (width 2))",
        "(width -1e-400)",
    ] {
        let model = board(&format!(
            "(footprint X (fp_line (start 2 0) (end 3 0) (layer F.Cu))
             (fp_line (start 0 0) (end 1 0) {width} (layer F.Cu)))"
        ));
        assert_eq!(model.copper.len(), 2, "{width}");
        assert_eq!(model.copper[0].region.try_area().unwrap(), scalar("0.01"));
        let error = model.copper[1].region.try_area().expect_err(width);
        assert!(error.to_string().contains("width"), "{error}");
        assert!(model.all_copper().is_err(), "{width}");
    }
}

/// Invalid strokes must prevent a custom pad from reverting to its
/// size rectangle, even when the projected width would vanish.
#[test]
fn invalid_graphic_width_blocks_custom_pad_fallback() {
    for primitive in [
        "gr_line (start 0 0) (end 1 0) (width bad)",
        "gr_rect (start 0 0) (end 1 1) (fill no) (stroke (width bad))",
        "gr_poly (pts (xy 0 0) (xy 2 0)) (fill no) (width bad)",
        "gr_circle (center 0 0) (end 1 0) (fill no) (width 1e-400)",
        "gr_arc (start 0 0) (mid 1 1) (end 2 0) (width 1e400)",
        "gr_curve (pts (xy 0 0) (xy 1 1) (xy 2 1) (xy 3 0)) (width NaN)",
    ] {
        let model = board(&format!(
            "(footprint X (pad 1 smd custom (size 9 9) (layers F.Cu) (primitives ({primitive}))))"
        ));
        assert_eq!(model.copper.len(), 1, "{primitive}");
        let error = model.copper[0].region.try_area().expect_err(primitive);
        assert!(error.to_string().contains("width"), "{error}");
        assert!(model.all_copper().is_err(), "{primitive}");
    }
}

/// Sampled curves require a usable projection of every positive width.
/// Unrelated artwork and filled disks do not consume those widths.
#[test]
fn invalid_graphic_width_blocks_only_selected_strokes() {
    for primitive in [
        "fp_circle (center 0 0) (end 1 0) (fill no) (width 1e400)",
        "fp_arc (start 0 0) (mid 1 1) (end 2 0) (stroke (width 1e-400))",
        "fp_curve (pts (xy 0 0) (xy 1 1) (xy 2 1) (xy 3 0)) (width bad)",
    ] {
        let art = |layer: &str| format!("(footprint X ({primitive} (layer {layer})))");
        assert!(board(&art("F.SilkS")).copper.is_empty());
        let model = board(&art("F.Cu"));
        assert_eq!(model.copper.len(), 1, "{primitive}");
        assert!(model.all_copper().is_err(), "{primitive}");
    }
    let disk = board(
        "(footprint X (fp_circle (center 0 0) (end 1 0) (fill yes) (width bad) (layer F.Cu)))",
    );
    assert_eq!(disk.copper[0].region.try_area().unwrap(), Scalar::pi());
}

/// Board profiling must validate a width before applying the 0.01 mm
/// floor. Stitched Edge.Cuts lines use a fixed independent width.
#[test]
fn invalid_graphic_width_cannot_be_clamped_to_board_floor() {
    for primitive in [
        "gr_line (start 0 0) (end 1 0) (width malformed)",
        "gr_arc (start 0 0) (mid 1 1) (end 2 0) (stroke (width NaN))",
        "gr_curve (pts (xy 0 0) (xy 1 1) (xy 2 1) (xy 3 0)) (width -1)",
    ] {
        let panel = board(&format!("({primitive} (layer Panel))"))
            .panel_features
            .unwrap();
        assert!(panel.try_area().is_err(), "{primitive}");
    }
    let model = board(
        "(gr_line (start 0 0) (end 1 0) (layer Edge.Cuts) (width bad))
        (gr_line (start 0 0) (end 1 0) (layer Panel))",
    );
    assert_eq!(
        model.board_outline.unwrap().try_area().unwrap(),
        scalar("0.05")
    );
    assert_eq!(
        model.panel_features.unwrap().try_area().unwrap(),
        scalar("0.05")
    );
}

/// An incomplete filled polygon cannot disappear into another part of
/// the board or leave that part as the entire accepted profile.
#[test]
fn short_graphic_polygon_invalidates_board_profile() {
    for layer in ["Panel", "Edge.Cuts"] {
        for points in ["", "(xy 1 0)", "(xy 1 0) (xy 2 0)"] {
            let model = board(&format!(
                "(gr_rect (start 2 2) (end 4 4) (layer {layer}))
                (gr_poly (pts {points}) (layer {layer}))"
            ));
            let profile = if layer == "Panel" {
                model.panel_features
            } else {
                model.board_outline
            };
            let profile = profile.unwrap();
            assert!(profile.try_area().is_err(), "{layer} {points}");
            assert!(profile.try_is_empty().is_err());
        }
    }
}

/// Require the minimum number of source positions for the selected
/// fill or stroke before considering any custom pad fallback rectangle.
#[test]
fn short_graphic_polygon_prevents_custom_pad_substitution() {
    for art in [
        "(fill yes) (pts (xy 1 1) (xy 2 2))",
        "(fill no) (pts (xy 1 1))",
        "(fill yes)",
    ] {
        for prior in ["", "(gr_line (start 0 0) (end 0 2) (width 1))"] {
            let model = board(&format!(
                "(footprint X (pad 1 smd custom (size 8 8) (layers F.Cu)
                    (primitives {prior} (gr_poly {art}))))"
            ));
            assert_eq!(model.copper.len(), 1);
            assert!(model.copper[0].region.try_area().is_err(), "{prior} {art}");
            assert!(model.all_copper().is_err());
        }
    }
}

/// An open two-point stroke has one butt-ended strip. A filled pair
/// or a lone vertex cannot define the requested copper geometry.
#[test]
fn short_graphic_polygon_depends_on_fill_and_selected_layer() {
    let pair = "(xy 1 1) (xy 3 1)";
    let art = |layer: &str, fill: &str, points: &str| {
        format!(
            "(footprint X (at 10 20 90)
            (fp_poly (pts {points}) (width 0.2) (fill {fill}) (layer {layer})))"
        )
    };
    let strip = board(&art("F.Cu", "no", pair));
    assert_eq!(strip.copper.len(), 1);
    let region = strip.all_copper().unwrap();
    assert_eq!(region.try_area().unwrap(), scalar("0.4"));
    assert_eq!(
        region.classify_xy(scalar("11.1"), 18.into()),
        Ok(hypercurve::RegionPointLocation::Boundary)
    );
    for (fill, points) in [("yes", pair), ("no", "(xy 1 1)"), ("no", "")] {
        assert!(board(&art("F.SilkS", fill, points)).copper.is_empty());
        let model = board(&art("F.Cu", fill, points));
        assert_eq!(model.copper.len(), 1);
        assert!(model.all_copper().is_err(), "{fill} {points}");
    }
}

/// The estimated box for one scalar is 7 by 2.5 mm. Compare the
/// complete placed set against independently specified board corners.
fn check_text_box(items: &str, anchor: [&str; 2], corners: &str) {
    let model = board(items);
    assert_eq!(model.copper.len(), 1);
    assert_eq!(model.copper[0].location, anchor.map(scalar));
    let region = model.all_copper().unwrap();
    let expected = board(&format!("(gr_rect {corners} (layer Edge.Cuts))"))
        .board_outline
        .unwrap();
    assert!(
        region.try_xor(&expected).unwrap().try_is_empty().unwrap(),
        "{items}"
    );
}

/// KiCad positive rotation turns rightward writing toward negative Y.
/// Rotate the justification offset along with all four box corners.
#[test]
fn text_anchor_rotates_justification() {
    for (justify, corners) in [
        ("left top", "(start 3 -3) (end 5.5 4)"),
        ("right bottom", "(start 0.5 4) (end 3 11)"),
        ("", "(start 1.75 0.5) (end 4.25 7.5)"),
    ] {
        check_text_box(
            &format!(
                "(footprint X (fp_text user A (at 3 4 90) (layer F.Cu)
            (effects (font (size 2 10) (thickness 0.5)) (justify {justify}))))"
            ),
            ["3", "4"],
            corners,
        );
    }
}

/// The local insertion (3,4) maps to (14,17). A missing board angle
/// is zero even on a rotated footprint. Legacy unlocked flags are valid.
#[test]
fn text_anchor_separates_parent_and_board_angle() {
    for (angle, corners) in [
        ("", "(start 14 17) (end 21 19.5)"),
        ("unlocked", "(start 14 17) (end 21 19.5)"),
        ("90 unlocked", "(start 14 10) (end 16.5 17)"),
    ] {
        check_text_box(
            &format!(
                "(footprint X (at 10 20 90) (fp_text user A (at 3 4 {angle}) (layer F.Cu)
            (effects (font (size 2 10) (thickness 0.5)) (justify left top))))"
            ),
            ["14", "17"],
            corners,
        );
    }
}

/// A large source coordinate cannot swallow the displacement to the
/// box center. The insertion itself stays on the justified boundary.
#[test]
fn text_anchor_survives_report_projection() {
    for x in ["100000000000000000001.1", "1e400"] {
        let model = board(&format!(
            "(footprint X (fp_text user A (at {x} 0) (layer F.Cu)
            (effects (font (size 2 10) (thickness 0.5)) (justify left top))))"
        ));
        assert_eq!(model.copper[0].location, [scalar(x), 0.into()]);
        let region = model.all_copper().unwrap();
        assert_eq!(
            region.classify_xy(scalar(x), 0.into()),
            Ok(hypercurve::RegionPointLocation::Boundary)
        );
        assert_eq!(
            region.classify_xy(scalar(x) + Scalar::from(7), scalar("2.5")),
            Ok(hypercurve::RegionPointLocation::Boundary)
        );
    }
}

/// Pad primitives use local coordinates and angles before pad placement.
/// The feature marker remains the pad center.
#[test]
fn text_anchor_custom_pad_composes_local_rotation() {
    check_text_box(
        "(footprint X (pad 1 smd custom (at 10 20 90) (size 8 8) (layers F.Cu)
        (primitives (gr_text A (at 3 4 -90)
            (effects (font (size 2 10) (thickness 0.5)) (justify left top))))))",
        ["10", "20"],
        "(start 14 17) (end 21 19.5)",
    );
}

/// A present, invalid insertion must not move artwork to the origin
/// or cause a custom pad to fall back to its size rectangle.
#[test]
fn text_anchor_invalid_fields_block_selected_copper() {
    for at in ["3", "bad 4", "3 4 wrong", "3 4 5 6"] {
        let art = |layer: &str| format!("(footprint X (fp_text user A (at {at}) (layer {layer})))");
        assert!(load(&art("F.Cu")).is_err(), "{at}");
        assert!(board(&art("F.SilkS")).copper.is_empty());
        let pad = board(&format!(
            "(footprint X (pad 1 smd custom (size 8 8) (layers F.Cu)
            (primitives (gr_text A (at {at})))))"
        ));
        assert!(pad.all_copper().is_err(), "{at}");
    }
}

/// Rounding the first control before placement moves the anchor.
#[test]
fn sampled_cubic_keeps_the_exact_footprint_anchor() {
    let model = board(
        "(footprint X (at 2 3) (fp_curve (pts (xy 0.1 0) (xy 1 0) (xy 2 0) (xy 3 0)) (layer F.Cu)))",
    );
    assert_eq!(model.copper.len(), 16);
    for feature in model.copper {
        assert_eq!(feature.location, [scalar("2.1"), scalar("3")]);
    }
}

/// A malformed, unprojectable or truncated curve must not turn into
/// a different path, disappear from a layer or restore the pad rectangle.
#[test]
fn sampled_curves_cannot_drop_defining_points() {
    for primitive in [
        "curve (pts (xy 0 0) bogus (xy 1 1) (xy 2 1) (xy 3 0))",
        "curve (pts (xy 0 0) (xy 1 1 2) (xy 2 1) (xy 3 0))",
        "curve (pts (xy 0 0) (xy 1 bad) (xy 1 1) (xy 2 1) (xy 3 0))",
        "curve (pts (xy 0 0) (xy 1e400 1) (xy 2 1) (xy 3 0))",
        "curve (pts (xy 0 0) (xy 1 1) (xy 2 1))",
        "curve (pts (xy 0 0) (xy 1 1) (xy 2 1) (xy 3 0) (xy 4 0))",
        "arc (start 0 0) (mid 1e400 1) (end 2 0)",
        "arc (start 1 1) (mid 2 2.0000000000000000001) (end 3 3)",
        "arc (start 0 0) (mid bad 1) (end 2 0)",
        "arc (start 0 0) (mid 1 1) (mid 1 -1) (end 2 0)",
        "arc (start 0 0) (mid 1 1 3) (end 2 0)",
    ] {
        let panel = board(&format!(
            "(gr_rect (start 3 3) (end 4 4) (layer Panel)) (gr_{primitive} (layer Panel))"
        ));
        assert!(
            panel.panel_features.unwrap().try_area().is_err(),
            "{primitive}"
        );
        let pad = board(&format!(
            "(footprint X (pad 1 smd custom (size 9 9) (layers F.Cu) (primitives (gr_{primitive}))))"
        ));
        assert!(pad.all_copper().is_err(), "{primitive}");
        let art = |layer: &str| format!("(footprint X (fp_{primitive} (layer {layer})))");
        assert!(board(&art("F.SilkS")).copper.is_empty());
        let error = load(&art("F.Cu")).expect_err(primitive);
        assert!(error.to_string().contains("graphic.kicad_pcb"));
        assert!(
            error
                .downcast_ref::<crate::PcbGeometryUncertainty>()
                .is_some()
        );
    }
}

/// Each control of a nonconstant second span rounds to its first
/// point. The first span must not escape as a complete drawing.
#[test]
fn sampled_cubic_cannot_lose_a_whole_span() {
    let error = load(
        "(footprint X (fp_curve (layer F.Cu) (pts
        (xy 0 0) (xy 1 0) (xy 2 0) (xy 3 0)
        (xy 3.0000000000000000001 0) (xy 3 0) (xy 3 0))))",
    )
    .unwrap_err();
    let failure = error
        .downcast_ref::<crate::PcbGeometryUncertainty>()
        .unwrap();
    assert!(failure.detail.contains("span 2 collapsed"));
}

/// Source coordinates and finite range are independent. Parsing
/// must retain the unit and grid even when no finite point is available.
#[test]
fn arc_source_retains_large_decimal_grid() {
    let node = crate::sexp::parse("(gr_arc (start 1e400 0.010))").unwrap();
    let p = super::xy_from_child_source(&node, "start").unwrap();
    assert_eq!(p.exact, [scalar("1e400"), scalar("0.01")]);
    assert_eq!(
        p.grid,
        crate::geometry::SourceGridFacts::source_grid(
            crate::geometry::SourceUnit::KiCadMillimeter,
            1000
        )
    );
    assert!(crate::projection::report_point(&p.exact).is_err());
}

/// The board screen omits a proved degenerate triple, while a selected
/// copper arc needs a circle. Neither may substitute a pad rectangle.
#[test]
fn collinear_copper_arc_blocks_substitution() {
    let arc = "(start 0 0) (mid 1 0) (end 2 0)";
    assert!(
        board(&format!("(gr_arc {arc} (layer Panel))"))
            .panel_features
            .is_none()
    );
    let error = load(&format!("(footprint X (fp_arc {arc} (layer F.Cu)))")).unwrap_err();
    let failure = error
        .downcast_ref::<crate::PcbGeometryUncertainty>()
        .unwrap();
    assert!(failure.detail.contains("collinear copper arc"));
    let model = board(&format!(
        "(footprint X (pad 1 smd custom (size 9 9) (layers F.Cu) (primitives (gr_arc {arc}))))"
    ));
    assert!(model.all_copper().is_err());
}
