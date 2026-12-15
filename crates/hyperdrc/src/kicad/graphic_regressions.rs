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
