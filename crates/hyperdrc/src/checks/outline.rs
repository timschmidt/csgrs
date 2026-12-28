//! Shared board-outline geometry predicates for readiness checks.
//!
//! These helpers keep common rectangular-board fast paths in one place. They are
//! exact only for the narrow predicates they name, and callers still fall back
//! to CSG for non-rectangular outlines, cutouts, or boundary candidates.

use hyperlimit::compare_reals;

use crate::PREDICATE_POLICY;
use crate::PcbRegion;
use crate::geometry::{Rect, RuleGeometryProvenance, SourceGridFacts};
use crate::kicad::CopperFeature;

/// Return the board rectangle when the outline is one simple axis-aligned box.
pub(super) fn axis_aligned_outline_rect(outline: &PcbRegion) -> Option<Rect<f64>> {
    axis_aligned_outline_rect_with_grid(outline, SourceGridFacts::PRIMITIVE_FLOAT_EDGE)
}

/// Require a native rectangle and losslessly representable extrema.
/// A retained grid cannot certify rounded report coordinates. Fall back
/// to the full geometry query if any check or conversion fails.
pub(super) fn axis_aligned_outline_rect_with_grid(
    outline: &PcbRegion,
    grid: SourceGridFacts,
) -> Option<Rect<f64>> {
    let bounds = outline
        .evaluate_native("outline-rectangle", |native| {
            Ok(crate::geometry::axis_aligned_rectangle(native))
        })
        .ok()??;
    let coordinate = |value: &crate::Scalar| {
        let finite = value.to_f64_exact_dyadic()?;
        (grid.lift_f64(finite)? == *value).then_some(finite)
    };
    let point = |p: &hypercurve::Point2| {
        Some(crate::geometry::Coord {
            x: coordinate(p.x())?,
            y: coordinate(p.y())?,
        })
    };
    Some(Rect::new(point(bounds.min())?, point(bounds.max())?))
}

/// Return whether feature bounds are fully inside the rectangular board.
pub(super) fn feature_bounds_inside_rect(feature: &CopperFeature, rect: &Rect<f64>) -> bool {
    feature_bounds_inside_rect_with_grid(feature, rect, SourceGridFacts::PRIMITIVE_FLOAT_EDGE)
}

/// Return whether feature bounds are inside a rectangle using retained grid facts.
pub(super) fn feature_bounds_inside_rect_with_grid(
    feature: &CopperFeature,
    rect: &Rect<f64>,
    grid: SourceGridFacts,
) -> bool {
    let Some(bounds) = feature.region.conservative_bounds() else {
        return false;
    };
    let min = rect.min();
    let max = rect.max();
    let feature_min = bounds.min();
    let feature_max = bounds.max();

    // This rectangular containment gate can skip expensive CSG for clearly
    // interior copper. Keep the decision certified with source-grid facts.
    exact_ge_with_grid(feature_min.x, min.x, grid)
        && exact_le_with_grid(feature_max.x, max.x, grid)
        && exact_ge_with_grid(feature_min.y, min.y, grid)
        && exact_le_with_grid(feature_max.y, max.y, grid)
}

/// Require a nonnegative upper bound on the edge width and strict
/// separation on all four sides. An unavailable bound keeps the feature.
pub(super) fn feature_bounds_inside_rect_margin(
    feature: &CopperFeature,
    rect: &Rect<f64>,
    margin: f64,
) -> bool {
    feature_bounds_inside_rect_margin_with_grid(
        feature,
        rect,
        margin,
        SourceGridFacts::PRIMITIVE_FLOAT_EDGE,
    )
}

/// Reject interior features only for a finite nonnegative upper margin.
/// Each edge combines two binary64 values in one correctly rounded step.
/// A representable feature bound strictly beyond the rounded sum must
/// also be beyond the exact sum by monotonicity of rounding. Equality
/// must remain a candidate. Grid lifting cannot repair an underestimated
/// margin, so callers supply the upper enclosure of the native rule.
pub(super) fn feature_bounds_inside_rect_margin_with_grid(
    feature: &CopperFeature,
    rect: &Rect<f64>,
    margin: f64,
    grid: SourceGridFacts,
) -> bool {
    if !margin.is_finite() || margin < 0.0 {
        return false;
    }
    let Some(bounds) = feature.region.conservative_bounds() else {
        return false;
    };
    let min = rect.min();
    let max = rect.max();
    let feature_min = bounds.min();
    let feature_max = bounds.max();

    // Strict comparisons preserve existing edge-band behavior at the exact
    // review threshold while skipping obvious interior features. Rectangle
    // predicates reject safe interior candidates; exact CSG and boundary
    // distance remain authoritative near edges.
    //
    // Retain source-grid facts so exact input structure survives until the
    // predicate chooses its arithmetic.
    exact_gt_with_grid(feature_min.x, min.x + margin, grid)
        && exact_lt_with_grid(feature_max.x, max.x - margin, grid)
        && exact_gt_with_grid(feature_min.y, min.y + margin, grid)
        && exact_lt_with_grid(feature_max.y, max.y - margin, grid)
}

/// Require a certified non-strict lower bound on the supplied finite value.
fn exact_ge_with_grid(left: f64, right: f64, grid: SourceGridFacts) -> bool {
    exact_cmp_with_grid(left, right, grid)
        .is_some_and(|ordering| ordering != std::cmp::Ordering::Less)
}

/// Require a strict lower bound so equality stays in the review band.
fn exact_gt_with_grid(left: f64, right: f64, grid: SourceGridFacts) -> bool {
    exact_cmp_with_grid(left, right, grid)
        .is_some_and(|ordering| ordering == std::cmp::Ordering::Greater)
}

/// Require a certified non-strict upper bound on the supplied finite value.
fn exact_le_with_grid(left: f64, right: f64, grid: SourceGridFacts) -> bool {
    exact_cmp_with_grid(left, right, grid)
        .is_some_and(|ordering| ordering != std::cmp::Ordering::Greater)
}

/// Require a strict upper bound so equality stays in the review band.
fn exact_lt_with_grid(left: f64, right: f64, grid: SourceGridFacts) -> bool {
    exact_cmp_with_grid(left, right, grid)
        .is_some_and(|ordering| ordering == std::cmp::Ordering::Less)
}

/// Lift both binary64 values exactly and compare under STRICT. Grid metadata
/// does not recover precision lost before the lift. Decline nonfinite inputs.
fn exact_cmp_with_grid(left: f64, right: f64, grid: SourceGridFacts) -> Option<std::cmp::Ordering> {
    // These outline helpers are broad/narrow phase gates: accepting a rectangle
    // or an interior feature may bypass a slower CSG check, so the comparison
    // itself must be certified. Finite parser coordinates are lifted to exact
    // dyadic `Real`s and ordered through `hyperlimit`.
    //
    let provenance = RuleGeometryProvenance::new("axis-aligned-outline-rect", grid);
    let left = provenance.lift_f64(left)?;
    let right = provenance.lift_f64(right)?;
    compare_reals(&left, &right, PREDICATE_POLICY).value()
}

/// Native outline recognition and finite broad-phase boundary cases.
#[cfg(test)]
mod tests {
    use crate::LayerMetadata;
    use crate::checks::drill::{drill_keepout_inside_rect, drill_radius_with_clearance};
    use crate::geometry::{SourceUnit, polygons_to_profile, rect_polygon};
    use crate::kicad::{CopperKind, DrillFeature};

    use super::*;

    /// Construct an unrotated rectangle with a diagnostic layer label.
    fn region_rect(center: [f64; 2], size: [f64; 2]) -> PcbRegion {
        polygons_to_profile(
            vec![rect_polygon(center, size, 0.0)],
            Some(LayerMetadata {
                name: "outline helper test".to_string(),
            }),
        )
    }

    /// Attach an exact center and a high-voltage net to the test feature.
    fn copper_rect(center: [f64; 2], size: [f64; 2]) -> CopperFeature {
        CopperFeature {
            layer: "F.Cu".to_string(),
            net: Some("HV_BUS".to_string()),
            kind: CopperKind::Segment,
            location: [
                crate::geometry::exact_real(center[0]),
                crate::geometry::exact_real(center[1]),
            ],
            region: region_rect(center, size),
        }
    }

    /// All four vertices lie on box edges. The missing corner still
    /// places this drill outside the diamond and must reach difference.
    #[test]
    fn diamond_outline_cannot_hide_a_drill_outside_the_board() {
        let outline = crate::geometry::polygon_to_profile(
            crate::geometry::polygon_from_points(vec![[0., 5.], [5., 0.], [10., 5.], [5., 10.]]),
            None,
        );
        let drill = DrillFeature {
            location: [1.into(), 1.into()],
            diameter: 1.into(),
            net: None,
            plated: false,
        };
        let violations = crate::checks::board_outline_drill_clearance_with_grid(
            "holes",
            "diamond",
            &outline,
            &[drill],
            &[],
            &0.into(),
            &0.into(),
            SourceGridFacts::PRIMITIVE_FLOAT_EDGE,
        );
        assert_eq!(violations.len(), 1);
        assert_eq!(violations[0].check(), "board-outline-drill-clearance");
        assert!(axis_aligned_outline_rect(&outline).is_none());
    }

    /// A square report cannot supply a rectangle certificate for a disk.
    #[test]
    fn rectangle_requires_a_native_line_loop() {
        let disk = crate::geometry::circle_polygon([0., 0.], 1., 16);
        let square = rect_polygon([0., 0.], [2., 2.], 0.);
        let polygon = crate::geometry::Polygon::from_shared_exact_region(
            disk.shared_exact_region(),
            square.exterior().clone(),
            vec![],
        );
        assert!(axis_aligned_outline_rect(&polygons_to_profile(vec![polygon], None)).is_none());
    }

    /// At 2^54 the two native X bounds are distinct but round to
    /// the same report coordinate. The finite rectangle gate must decline.
    #[test]
    fn rectangle_rejects_rounded_extrema() {
        let outline = region_rect([2_f64.powi(54), 0.], [1., 2.]);
        assert!(axis_aligned_outline_rect(&outline).is_none());
    }

    /// Recover all four extrema of a square with representable corners.
    #[test]
    fn axis_aligned_outline_rect_accepts_simple_box() {
        let outline = region_rect([50.0, 50.0], [100.0, 100.0]);

        let rect =
            axis_aligned_outline_rect(&outline).expect("simple rectangle should be detected");

        assert_eq!(rect.min().x, 0.0);
        assert_eq!(rect.min().y, 0.0);
        assert_eq!(rect.max().x, 100.0);
        assert_eq!(rect.max().y, 100.0);
    }

    /// Retain the simple-box shortcut with Gerber source metadata.
    #[test]
    fn axis_aligned_outline_rect_accepts_retained_gerber_grid() {
        let outline = region_rect([50.0, 50.0], [100.0, 100.0]);
        let grid = SourceGridFacts::source_grid(SourceUnit::Gerber, 1_000_000);

        let rect = axis_aligned_outline_rect_with_grid(&outline, grid)
            .expect("simple rectangle should be detected with retained Gerber grid facts");

        assert_eq!(rect.min().x, 0.0);
    }

    /// A slanted fourth edge cannot be snapped to a vertical board side.
    #[test]
    fn axis_aligned_outline_rect_rejects_near_edge_epsilon_drift() {
        let polygon = crate::geometry::polygon_from_points(vec![
            [0.0, 0.0],
            [100.0, 0.0],
            [100.0, 100.0],
            [5.0e-10, 50.0],
        ]);
        let outline = crate::geometry::polygon_to_profile(
            polygon,
            Some(LayerMetadata {
                name: "near rectangle".to_string(),
            }),
        );

        assert!(
            axis_aligned_outline_rect(&outline).is_none(),
            "near-rectangular outlines must stay on the exact geometry path"
        );
    }

    /// Cull the clear interior feature while retaining exact contact with the review band.
    #[test]
    fn feature_margin_predicate_is_strict_at_edge_band_boundary() {
        let outline = region_rect([50.0, 50.0], [100.0, 100.0]);
        let rect =
            axis_aligned_outline_rect(&outline).expect("simple rectangle should be detected");
        let clearly_inside = copper_rect([50.0, 50.0], [10.0, 10.0]);
        let touches_margin = copper_rect([2.0, 50.0], [2.0, 2.0]);

        assert!(feature_bounds_inside_rect_margin(
            &clearly_inside,
            &rect,
            1.0
        ));
        assert!(
            !feature_bounds_inside_rect_margin(&touches_margin, &rect, 1.0),
            "features touching the review band must stay on the exact CSG path"
        );
    }

    /// A margin just above one rounds to one under nearest conversion.
    /// Its certified upper bound retains exact band contact and a missing
    /// upper bound must disable all rejection, even at the center.
    #[test]
    fn edge_band_uses_a_certified_upper_margin() {
        let rect = axis_aligned_outline_rect(&region_rect([4., 4.], [8., 8.])).unwrap();
        let margin = crate::scalar::scalar("1.00000000000000001");
        let upper = crate::checks::spatial::native_radius_upper(&margin);
        // Rational enclosures may be wider than one ulp. Compare the
        // lifted endpoint with the exact decimal, then check a dyadic
        // input whose tight upper endpoint is representable.
        assert!(upper.is_finite());
        assert!(
            crate::scalar::try_compare(&crate::geometry::exact_real(upper), &margin)
                .unwrap()
                .is_gt()
        );
        let adjacent = crate::geometry::exact_real(1_f64.next_up());
        assert_eq!(
            crate::checks::spatial::native_radius_upper(&adjacent),
            1_f64.next_up()
        );
        let contact = copper_rect([2., 4.], [2., 2.]);
        let inside = copper_rect([4., 4.], [2., 2.]);
        assert!(!feature_bounds_inside_rect_margin(&contact, &rect, upper));
        assert!(feature_bounds_inside_rect_margin(&inside, &rect, upper));
        for rejected in [f64::INFINITY, f64::NAN, -1.] {
            assert!(!feature_bounds_inside_rect_margin(&inside, &rect, rejected));
        }
    }

    /// The Excellon grid admits a rectangular outline and the native
    /// drill with a 0.25 mm margin fits well inside it.
    #[test]
    fn drill_keepout_inside_rect_accepts_retained_excellon_grid() {
        let outline = region_rect([50.0, 50.0], [100.0, 100.0]);
        let rect =
            axis_aligned_outline_rect(&outline).expect("simple rectangle should be detected");
        let drill = DrillFeature {
            location: [
                crate::geometry::exact_real(50.0),
                crate::geometry::exact_real(50.0),
            ],
            diameter: crate::scalar::scalar("0.30"),
            net: None,
            plated: false,
        };
        let grid = SourceGridFacts::source_grid(SourceUnit::Excellon, 1_000);
        let radius = drill_radius_with_clearance(&drill, &crate::scalar::scalar("0.25")).unwrap();
        assert!(drill_keepout_inside_rect(&drill, &rect, &radius));
        let retained = axis_aligned_outline_rect_with_grid(&outline, grid).unwrap();
        assert!(drill_keepout_inside_rect(&drill, &retained, &radius));
    }

    /// A center just outside a tangent position rounds to the tangent
    /// coordinate. The exact disk crosses the left edge by 10^-40 mm.
    #[test]
    fn report_anchor_cannot_certify_a_drill_keepout() {
        let outline = region_rect([50.0, 50.0], [100.0, 100.0]);
        let grid = SourceGridFacts::source_grid(SourceUnit::Excellon, 1_000);
        let rect = axis_aligned_outline_rect_with_grid(&outline, grid).unwrap();
        let mut drill = DrillFeature {
            location: [
                crate::Scalar::one() - crate::scalar::scalar("1e-40"),
                50.into(),
            ],
            diameter: 1.into(),
            net: None,
            plated: false,
        };
        let radius = drill_radius_with_clearance(&drill, &crate::scalar::scalar("0.5")).unwrap();
        assert_eq!(drill.try_location_f64().unwrap(), [1., 50.]);
        assert!(!drill_keepout_inside_rect(&drill, &rect, &radius));
        drill.location[0] = crate::Scalar::one();
        assert!(drill_keepout_inside_rect(&drill, &rect, &radius));
    }
}
