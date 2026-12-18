//! KiCad footprint copper-graphics parsing.
//!
//! Footprint graphics can live on copper layers and are commonly used for RF
//! structures, odd shields, decorative copper, and manufacturer footprints that
//! are not expressible as ordinary pads. These graphics are parsed as unnetted
//! copper so existing clearance and manufacturability checks can see them.

use crate::geometry::{
    Polygon, arc_line_polygons, bezier_line_polygons, place_polygon, polygons_to_profile,
};
use crate::sexp::Sexp;
use crate::{LayerMetadata, PcbGeometryUncertainty, Scalar};

use super::graphic_primitives::{
    Stroke, circle_polygons as circle_graphic_polygons, fill_enabled,
    polygon_polygons as polygon_graphic_polygons, rect_polygons as rect_graphic_polygons,
};
use super::{
    CopperFeature, CopperKind, arcs::arc_center_start_angle_source, expand_copper_layers,
    midpoint_scalar, points_from_pts, rotate_translate_scalar, text::text_bbox_polygon,
    xy_from_child_source,
};

/// Either all selected graphics can be placed or the board load fails.
type GraphicResult<T> = Result<T, PcbGeometryUncertainty>;

/// One placement and layer table shared by the seven graphics passes.
struct Graphics<'a> {
    /// Retain a parse error until a copper graphic actually needs the transform.
    placement: &'a GraphicResult<super::pads::Placement>,
    /// Wildcard expansion follows the board stack in declared order.
    layers: &'a [String],
    /// Board features appended in family, source, layer and polygon order.
    copper: &'a mut Vec<CopperFeature>,
}

/// Collect unnetted footprint artwork in board space. Parse geometry
/// locally before applying the same KiCad placement as pad centers.
/// An unusable required placement or missing defining point on a
/// selected line, rectangle, circle or text box fails the board load. A polygon
/// failure, including an invalid stroke width, stays attached to its
/// feature for downstream checks.
pub(super) fn parse_footprint_graphics(
    footprint: &Sexp,
    placement: &GraphicResult<super::pads::Placement>,
    declared_copper_layers: &[String],
    copper: &mut Vec<CopperFeature>,
) -> GraphicResult<()> {
    let before = copper.len();
    let mut graphics = Graphics {
        placement,
        layers: declared_copper_layers,
        copper,
    };
    parse_line_graphics(footprint, &mut graphics)?;
    parse_rect_graphics(footprint, &mut graphics)?;
    parse_circle_graphics(footprint, &mut graphics)?;
    parse_arc_graphics(footprint, &mut graphics)?;
    parse_poly_graphics(footprint, &mut graphics)?;
    parse_curve_graphics(footprint, &mut graphics)?;
    parse_text_graphics(footprint, &mut graphics)?;
    let added = copper.len() - before;
    if added > 0 {
        log::trace!("parsed KiCad footprint copper graphics: added={added}");
    }
    Ok(())
}

/// Use the exact midpoint of each decimal butt stroke as its anchor.
fn parse_line_graphics(footprint: &Sexp, graphics: &mut Graphics<'_>) -> GraphicResult<()> {
    for line in footprint.named_children("fp_line") {
        let Some([start, end]) = graphics.pair(line, "start")? else {
            continue;
        };
        if let Some(polygon) = super::graphic_primitives::source_line(line, &start, &end) {
            let location = midpoint_scalar(&start, &end);
            graphics.push(
                line,
                vec![polygon],
                CopperKind::Segment,
                location,
                "KiCad footprint line",
            )?;
        }
    }
    Ok(())
}

/// Use opposite source corners for filled rectangles, separate side
/// strokes and the exact midpoint anchor.
fn parse_rect_graphics(footprint: &Sexp, graphics: &mut Graphics<'_>) -> GraphicResult<()> {
    for rect in footprint.named_children("fp_rect") {
        let Some([start, end]) = graphics.pair(rect, "start")? else {
            continue;
        };
        let filled = fill_enabled(rect, true);
        let polygons = rect_graphic_polygons(&start, &end, rect, filled);
        if !filled {
            log::trace!(
                "parsed KiCad footprint unfilled rectangle graphic: segments={}",
                polygons.len()
            );
        }
        graphics.push(
            rect,
            polygons,
            if filled {
                CopperKind::Zone
            } else {
                CopperKind::Segment
            },
            midpoint_scalar(&start, &end),
            "KiCad footprint rectangle",
        )?;
    }
    Ok(())
}

/// Retain the decimal center as anchor. Filled disks use native radii,
/// while the hollow screen requests 48 chord strokes.
fn parse_circle_graphics(footprint: &Sexp, graphics: &mut Graphics<'_>) -> GraphicResult<()> {
    for circle in footprint.named_children("fp_circle") {
        let Some([center, end]) = graphics.pair(circle, "center")? else {
            continue;
        };
        let filled = fill_enabled(circle, true);
        let polygons = circle_graphic_polygons(&center, &end, circle, filled, 48);
        if !filled {
            log::trace!(
                "parsed KiCad footprint unfilled circle graphic: segments={}",
                polygons.len()
            );
        }
        graphics.push(
            circle,
            polygons,
            if filled {
                CopperKind::Zone
            } else {
                CopperKind::Segment
            },
            center,
            "KiCad footprint circle",
        )?;
    }
    Ok(())
}

/// Keep source orientation for the circumcircle test and stroke 16
/// projected chords. Skip triples that fail arc reconstruction. The
/// anchor bisects the chord between the original endpoints.
fn parse_arc_graphics(footprint: &Sexp, graphics: &mut Graphics<'_>) -> GraphicResult<()> {
    for arc in footprint.named_children("fp_arc") {
        let Some(start) = xy_from_child_source(arc, "start") else {
            continue;
        };
        let Some(mid) = xy_from_child_source(arc, "mid") else {
            continue;
        };
        let Some(end) = xy_from_child_source(arc, "end") else {
            continue;
        };

        // Footprint arcs are still converted to compatibility polygons for the
        // current DRC model, but their degenerate/nondegenerate decision uses
        // retained decimal-token `Real` coordinates. Exact predicates decide
        // topology before approximation adapters sample geometry.
        let Some((arc_center, arc_start, angle)) =
            arc_center_start_angle_source(&start, &mid, &end)
        else {
            continue;
        };
        let polygons = Stroke::Copper.sample(arc, |width| {
            arc_line_polygons(arc_center, arc_start, angle, width, 16)
        });
        graphics.push(
            arc,
            polygons,
            CopperKind::Segment,
            midpoint_scalar(&start.exact, &end.exact),
            "KiCad footprint arc",
        )?;
    }
    Ok(())
}

/// Use the footprint origin as anchor for filled and stroked polygons.
/// A malformed vertex blocks the entire source polygon.
fn parse_poly_graphics(footprint: &Sexp, graphics: &mut Graphics<'_>) -> GraphicResult<()> {
    for poly in footprint.named_children("fp_poly") {
        let filled = fill_enabled(poly, true);
        let polygons = match super::graphic_primitives::vertices(poly) {
            Ok(points) => polygon_graphic_polygons(&points, poly, filled),
            Err(error) => vec![super::graphic_primitives::failed(error)],
        };
        graphics.push(
            poly,
            polygons,
            if filled {
                CopperKind::Zone
            } else {
                CopperKind::Segment
            },
            super::exact_origin(),
            "KiCad footprint polygon",
        )?;
    }
    Ok(())
}

/// Stroke 16 projected chords per complete cubic span. Group aliases
/// in fixed order and anchor each curve at its first readable control.
fn parse_curve_graphics(footprint: &Sexp, graphics: &mut Graphics<'_>) -> GraphicResult<()> {
    for curve_name in ["fp_curve", "bezier", "gr_curve"] {
        for curve in footprint.named_children(curve_name) {
            let points = points_from_pts(curve);

            let polygons =
                Stroke::Copper.sample(curve, |width| bezier_line_polygons(&points, width, 16));
            if !polygons.is_empty() {
                log::trace!(
                    "parsed KiCad footprint Bezier graphic: primitive={curve_name} control_points={} segments={}",
                    points.len(),
                    polygons.len()
                );
            }
            graphics.push(
                curve,
                polygons,
                CopperKind::Segment,
                points
                    .first()
                    .map(|point| point.map(crate::geometry::exact_real))
                    .unwrap_or_else(super::exact_origin),
                "KiCad footprint Bezier",
            )?;
        }
    }
    Ok(())
}

/// Interpret the KiCad 9 footprint format. The insertion point is local
/// but the angle is already in board coordinates, defaulting to zero.
/// Place the whole justified box about that point. Skip unselected
/// layers, missing text and unusable dimensions. Require a valid
/// placement for each remaining box. This loader does not select
/// newer affine footprint conventions by file version.
fn parse_text_graphics(footprint: &Sexp, graphics: &mut Graphics<'_>) -> GraphicResult<()> {
    for text in footprint.named_children("fp_text") {
        let layers = graphics.selected_layers(text);
        if layers.is_empty() {
            continue;
        }
        let Some(polygon) = text_bbox_polygon(text) else {
            continue;
        };
        let footprint = graphics.placement.as_ref().map_err(Clone::clone)?;
        let at = super::pads::Placement::parse(text, "text at")?.in_footprint(footprint);
        let placed = place_polygon(&polygon, &at.center, &(-at.angle));
        graphics.push_placed(
            layers,
            [placed],
            CopperKind::Zone,
            at.center,
            "KiCad footprint text",
        );
    }
    Ok(())
}

impl Graphics<'_> {
    /// Resolve an item's layer list, dropping noncopper names.
    fn selected_layers(&self, item: &Sexp) -> Vec<String> {
        super::atom_values(item.named_child("layer"))
            .map(|layers| expand_copper_layers(&layers, self.layers))
            .unwrap_or_default()
    }

    /// Require complete defining points when a failure would omit copper.
    /// Ignore invalid artwork confined to unrelated layers.
    fn pair(&self, item: &Sexp, first: &str) -> GraphicResult<Option<[[Scalar; 2]; 2]>> {
        match super::graphic_primitives::source_pair(item, first) {
            Ok(pair) => Ok(Some(pair)),
            Err(_) if self.selected_layers(item).is_empty() => Ok(None),
            Err(error) => Err(error),
        }
    }

    /// Select copper layers before requiring placement. Share each
    /// transformed region across those layers. A missing or short
    /// drawing cannot justify dropping either native copper or errors.
    fn push(
        &mut self,
        item: &Sexp,
        polygons: Vec<Polygon>,
        kind: CopperKind,
        location: [Scalar; 2],
        metadata_name: &str,
    ) -> GraphicResult<()> {
        if polygons.is_empty() {
            return Ok(());
        }
        let layers = self.selected_layers(item);
        if layers.is_empty() {
            return Ok(());
        }
        let placement = self.placement.as_ref().map_err(Clone::clone)?;
        let location = rotate_translate_scalar(&location, &placement.center, &placement.angle);
        let angle = -&placement.angle;
        let placed = polygons
            .iter()
            .map(|p| place_polygon(p, &placement.center, &angle));
        self.push_placed(layers, placed, kind, location, metadata_name);
        Ok(())
    }

    /// Share each board-space profile and marker across the selected layers.
    /// Keep a failed profile available to the checked aggregation path.
    fn push_placed(
        &mut self,
        layers: Vec<String>,
        polygons: impl IntoIterator<Item = Polygon>,
        kind: CopperKind,
        location: [Scalar; 2],
        metadata_name: &str,
    ) {
        let regions = polygons
            .into_iter()
            .map(|placed| {
                polygons_to_profile(
                    vec![placed],
                    Some(LayerMetadata {
                        name: metadata_name.to_owned(),
                    }),
                )
            })
            .collect::<Vec<_>>();
        for layer in layers {
            for region in &regions {
                self.copper.push(CopperFeature {
                    layer: layer.clone(),
                    net: None,
                    kind,
                    region: region.clone(),
                    location: location.clone(),
                });
            }
        }
    }
}
