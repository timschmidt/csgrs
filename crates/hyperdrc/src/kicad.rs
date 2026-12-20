//! KiCad PCB loader.
//!
//! This module keeps parser mechanics close to KiCad S-expression handling and
//! re-exports the board model used by checks.
//!
//! Reliability note: KiCad syntax evolves and custom footprint primitives can
//! encode geometry in ways this parser does not fully model. Suspect parsed
//! copper, drill, or panel results should be verified against KiCad's own DRC
//! and plotted manufacturing outputs.

#[cfg(test)]
mod graphic_regressions;

mod arcs;
mod custom_pad;
mod footprint_graphics;
mod graphic_primitives;
mod graphics;
mod model;
mod pads;
mod text;
mod tracks;

/// Identify the rejected straight segment through the loader's error chain.
pub use tracks::TrackLoadError;
/// Distinguish invalid source fields, undecided width, budget denial and construction errors.
pub use tracks::TrackLoadFailure;

use custom_pad::custom_pad_polygons;
use footprint_graphics::parse_footprint_graphics;
use graphics::parse_graphics;
/// Collect layer features, drills and optional board and panel profiles for checks.
pub use model::BoardModel;
/// Keep a single layer's copper region together with its anchor and optional net.
pub use model::CopperFeature;
/// Select applicable checks by the source role of a copper feature.
pub use model::CopperKind;
/// Describe a circular drill or slot diameter proxy without a routed path.
pub use model::DrillFeature;

use std::collections::HashMap;
use std::path::Path;

use anyhow::{Context, Result};
use hyperreal::Real;

use crate::geometry::{Polygon, SourceGridFacts, SourceScalar, SourceUnit, polygons_to_profile};
use crate::sexp::{self, Sexp};
use crate::{LayerMetadata, PcbGeometryUncertainty, Scalar};

/// Read a UTF-8 board into layer-specific copper, drill hits and optional
/// outline and panel profiles. Native pads and vias retain source expressions
/// where supported. Via centers and local drill offsets accept source
/// decimals beyond the finite display range. Required report markers
/// can still fail. Footprint and custom-pad straight lines and filled
/// circles retain decimal coordinates, as do board circles, lines,
/// rectangles, polygon vertices and zone boundaries. Malformed polygon
/// vertices and invalid widths on consumed graphic strokes leave a failed
/// profile. Filled graphic polygons require at least three positions
/// excluding a repeated closing point. Open strokes require two. Short
/// zone outlines are handled separately and still skipped.
/// A direct width takes precedence over nested stroke widths.
/// Only an absent width selects a default. Panel lines and sampled board
/// curves apply a 0.01 mm minimum after validation. A positive width that
/// cannot project for chord sampling leaves a failure as well.
///
/// Text uses estimated boxes without a glyph containment bound. Rotate
/// the justified box about its decimal insertion. Footprint text uses
/// KiCad 9 local coordinates and board angles even when a newer file
/// declares a different format. Custom-pad text uses local angles.
/// A malformed insertion on an estimated custom-pad box fails the pad.
/// Mirror and automatic upright adjustments are ignored.
/// Arcs, cubics, text sizes and some tracks pass
/// through finite geometry. Loading alone cannot certify source fidelity.
///
/// Missing layers can suppress pads, malformed positions can suppress vias
/// and failed pad or via construction can leave a region carrying an error.
/// Consumers must check the region before using it.
///
/// # Errors
///
/// File and S-expression errors carry the source path. A malformed
/// placement needed by footprint copper or an invalid defining point
/// on a selected footprint line, rectangle or circle returns a
/// [`PcbGeometryUncertainty`] with path context.
/// Straight tracks require one `start` and `end` pair and one nonnegative
/// `width`. Malformed fields, unresolved signs, exhausted shared work budgets,
/// and failed positive-width construction return a [`TrackLoadError`] through
/// the error chain before a board is published. Callers can downcast through
/// the path context. Validated zero-width tracks denote the empty set.
///
/// Coincident exact endpoints produce a native disk with radius `width / 2`.
/// Distinct endpoints give a rectangle with perpendicular ends constructed
/// from the source coordinates and width. The importer still requires a
/// finite projection with noncollapsed edges. It does not add round caps.
/// Other KiCad object families retain their existing validation contracts.
/// No total source-size, parsing-work, memory, or cancellation bound is added.
pub fn load_kicad_pcb(path: &Path) -> Result<BoardModel> {
    Ok(load_for_checks(path)?.0)
}

/// Load the board and the export origin from the same parsed document.
/// Malformed or duplicate origins are unusable for IPC registration but
/// do not change the board's own geometry or its public loading contract.
pub(crate) fn load_for_checks(path: &Path) -> Result<(BoardModel, Option<[Scalar; 2]>)> {
    let text = std::fs::read_to_string(path)
        .with_context(|| format!("failed to read {}", path.display()))?;
    let root = sexp::parse(&text).with_context(|| format!("failed to parse {}", path.display()))?;
    let nets = parse_nets(&root);
    let declared_copper_layers = parse_declared_copper_layers(&root);
    let mut copper = Vec::new();
    let mut drills = Vec::new();
    let mut edge_polygons = Vec::new();
    let mut panel_polygons = Vec::new();

    parse_footprints(
        &root,
        &nets,
        &declared_copper_layers,
        &mut copper,
        &mut drills,
    )
    .with_context(|| format!("failed to place footprint graphics from {}", path.display()))?;
    parse_tracks_and_vias(
        &root,
        &nets,
        &declared_copper_layers,
        &mut copper,
        &mut drills,
    )
    .with_context(|| format!("failed to load tracks from {}", path.display()))?;
    parse_zones(&root, &nets, &mut copper);
    parse_graphics(&root, &mut edge_polygons, &mut panel_polygons);

    let board = BoardModel {
        source: path.display().to_string(),
        copper,
        drills,
        board_outline: (!edge_polygons.is_empty()).then(|| {
            polygons_to_profile(
                edge_polygons,
                Some(LayerMetadata {
                    name: "KiCad Edge.Cuts".to_string(),
                }),
            )
        }),
        panel_features: (!panel_polygons.is_empty()).then(|| {
            polygons_to_profile(
                panel_polygons,
                Some(LayerMetadata {
                    name: "KiCad panel features".to_string(),
                }),
            )
        }),
    };
    Ok((board, auxiliary_origin(&root)))
}

/// An absent export origin denotes board zero. Require exactly one
/// complete coordinate pair when supplied, retaining native millimetres.
fn auxiliary_origin(root: &Sexp) -> Option<[Scalar; 2]> {
    let mut origins = root
        .named_children("setup")
        .flat_map(|setup| setup.named_children("aux_axis_origin"));
    let Some(origin) = origins.next() else {
        return Some(exact_origin());
    };
    if origins.next().is_some() || origin.children().len() != 3 {
        return None;
    }
    Some(source_xy(origin)?.map(|coordinate| coordinate.value))
}

/// Index complete code and name pairs. The last declaration for a code wins.
fn parse_nets(root: &Sexp) -> HashMap<i32, String> {
    root.named_children("net")
        .filter_map(|net| Some((net.i32_at(1)?, net.atom_at(2)?.to_string())))
        .collect()
}

/// Collect `.Cu` names in the first layer table in source order. Ignore slot
/// numbers and retain repeated names until selector expansion.
fn parse_declared_copper_layers(root: &Sexp) -> Vec<String> {
    // KiCad's board-level `(layers ...)` table is the authoritative expansion
    // context for `"*.Cu"` pad/via/graphics layer wildcards. See the KiCad
    // S-expression layer documentation referenced in the project README.
    let layers = root
        .named_child("layers")
        .into_iter()
        .flat_map(|layers| layers.children().iter().skip(1))
        .filter_map(|layer| layer.atom_at(1))
        .filter(|name| name.ends_with(".Cu"))
        .map(str::to_string)
        .collect::<Vec<_>>();

    if !layers.is_empty() {
        log::trace!(
            "parsed KiCad declared copper layers: count={} layers={:?}",
            layers.len(),
            layers
        );
    }

    layers
}

/// Place each retained pad region on every selected layer and append footprint
/// graphics separately. Keep regions whose emptiness check fails so downstream
/// checks can report construction errors. Reject a malformed footprint
/// placement if needed by copper artwork. An invalid pad placement uses a zero
/// diagnostic anchor and suppresses the drill. A missing layer list skips the
/// whole pad. An empty selection can still contribute a drill.
fn parse_footprints(
    root: &Sexp,
    nets: &HashMap<i32, String>,
    declared_copper_layers: &[String],
    copper: &mut Vec<CopperFeature>,
    drills: &mut Vec<DrillFeature>,
) -> Result<(), PcbGeometryUncertainty> {
    for footprint in root.named_children("footprint") {
        let footprint_placement = pads::Placement::parse(footprint, "footprint at");

        for pad in footprint.named_children("pad") {
            let placement = footprint_placement.clone().and_then(|footprint| {
                pads::Placement::parse(pad, "pad at").map(|pad| pad.in_footprint(&footprint))
            });
            let location_exact = placement
                .as_ref()
                .map(|placement| placement.center.clone())
                .unwrap_or_else(|_| exact_origin());
            let Some(layers) = atom_values(pad.named_child("layers")) else {
                continue;
            };
            let shape = pad.atom_at(3).unwrap_or("circle");
            let net = net_name(pad, nets);

            let regions = pads::regions(pad, shape, placement.clone())
                .into_iter()
                .filter(|region| !matches!(region.try_is_empty(), Ok(true)))
                .collect::<Vec<_>>();

            for layer in expand_copper_layers(&layers, declared_copper_layers) {
                for region in &regions {
                    copper.push(CopperFeature {
                        layer: layer.clone(),
                        net: net.clone(),
                        kind: CopperKind::Pad,
                        region: region.clone(),
                        location: location_exact.clone(),
                    });
                }
            }

            if let Ok(placement) = &placement
                && let Some(drill_spec) = pad.named_child("drill")
                && let Some(drill) = drill_diameter_scalar(drill_spec)
            {
                let drill_location =
                    drill_location_from_pad_scalar(drill_spec, &location_exact, &placement.angle);
                drills.push(DrillFeature {
                    location: drill_location,
                    diameter: drill,
                    net,
                    plated: pad.atom_at(2) != Some("np_thru_hole"),
                });
            }
        }

        parse_footprint_graphics(
            footprint,
            &footprint_placement,
            declared_copper_layers,
            copper,
        )?;
    }
    Ok(())
}

/// Flag named corners clockwise from top left. Missing or unknown names
/// leave the corresponding corners unselected.
fn chamfered_corners(pad: &Sexp) -> [bool; 4] {
    let Some(chamfer) = pad.named_child("chamfer") else {
        return [false; 4];
    };
    [
        chamfer
            .children()
            .iter()
            .any(|item| item.as_atom() == Some("top_left")),
        chamfer
            .children()
            .iter()
            .any(|item| item.as_atom() == Some("top_right")),
        chamfer
            .children()
            .iter()
            .any(|item| item.as_atom() == Some("bottom_right")),
        chamfer
            .children()
            .iter()
            .any(|item| item.as_atom() == Some("bottom_left")),
    ]
}

/// Stop on a straight-track error. Skip vias without a readable decimal
/// position. Both lands and drills use the same native center, even if
/// the coordinates have no finite display projection.
/// Keep a failed via disk as a guarded region. Each positioned via contributes
/// one plated hit with the parsed drill diameter, falling back to the via size
/// and then zero. Explicit via layers name individual lands here.
fn parse_tracks_and_vias(
    root: &Sexp,
    nets: &HashMap<i32, String>,
    declared_copper_layers: &[String],
    copper: &mut Vec<CopperFeature>,
    drills: &mut Vec<DrillFeature>,
) -> Result<(), TrackLoadError> {
    tracks::parse_segments(root, nets, copper)?;

    for via in root.named_children("via") {
        let Some(location_exact) = exact_xy_from_child(via, "at") else {
            continue;
        };
        let size_scalar = via
            .named_child("size")
            .and_then(|size| SourceScalar::parse(SourceUnit::KiCadMillimeter, size.atom_at(1)?))
            .map(|size| size.value);
        let circle = size_scalar
            .as_ref()
            .ok_or_else(|| "via diameter is missing or invalid".to_owned())
            .and_then(|diameter| {
                if !crate::scalar::gt(diameter, &Scalar::zero()) {
                    return Err("via diameter must be certified positive".to_owned());
                }
                crate::geometry::circle_region(&location_exact, &crate::scalar::half(diameter))
                    .map_err(|error| error.to_string())
            });
        let metadata = Some(LayerMetadata {
            name: "KiCad via".to_string(),
        });
        let region = match circle {
            Ok(circle) => crate::PcbRegion::new(circle, metadata),
            Err(error) => crate::PcbRegion::new(hypercurve::CurveRegion2::empty(), metadata)
                .with_exact_construction_error(error),
        };
        let drill = via
            .named_child("drill")
            .and_then(drill_diameter_scalar)
            .unwrap_or_else(|| size_scalar.unwrap_or_else(Scalar::zero));
        let net = net_name(via, nets);
        let layers = atom_values(via.named_child("layers"))
            .unwrap_or_else(|| vec!["F.Cu".to_string(), "B.Cu".to_string()]);

        for layer in expand_copper_layers(&layers, declared_copper_layers) {
            copper.push(CopperFeature {
                layer,
                net: net.clone(),
                kind: CopperKind::Via,
                region: region.clone(),
                location: location_exact.clone(),
            });
        }

        drills.push(DrillFeature {
            location: location_exact,
            diameter: drill,
            net,
            plated: true,
        });
    }
    Ok(())
}

/// Read a round diameter or the larger dimension of an oval or rectangular
/// slot in millimeters. Return `None` for a missing or invalid dimension.
/// This scalar omits slot orientation and does not validate positivity.
fn drill_diameter_scalar(drill: &Sexp) -> Option<Scalar> {
    if drill.atom_at(1) == Some("oval") || drill.atom_at(1) == Some("rect") {
        let width = SourceScalar::parse(SourceUnit::KiCadMillimeter, drill.atom_at(2)?)?.value;
        let height = SourceScalar::parse(SourceUnit::KiCadMillimeter, drill.atom_at(3)?)?.value;
        return Some(if width >= height { width } else { height });
    }

    Some(SourceScalar::parse(SourceUnit::KiCadMillimeter, drill.atom_at(1)?)?.value)
}

/// Resolve the drilled center of a KiCad pad.
///
/// KiCad pad drill offsets are stored in the pad-local coordinate system, so
/// the parser applies the same affine rotation and translation used for pad
/// copper. This keeps annular-ring and drill-spacing readiness checks aligned
/// with the physical drill hit instead of the pad anchor. The affine transform
/// convention matches the source field defined by the KiCad S-expression pad
/// drill grammar. Missing or malformed offsets fall back to zero.
/// Valid decimals never require display coordinates.
fn drill_location_from_pad_scalar(
    drill: &Sexp,
    pad_location: &[Scalar; 2],
    pad_angle_degrees: &Scalar,
) -> [Scalar; 2] {
    let offset = exact_xy_from_child(drill, "offset").unwrap_or_else(exact_origin);
    let location = rotate_translate_scalar(&offset, pad_location, pad_angle_degrees);
    if crate::scalar::ne(&offset[0], &Scalar::zero())
        || crate::scalar::ne(&offset[1], &Scalar::zero())
    {
        log::trace!(
            "parsed KiCad pad drill offset: pad=({},{}) offset=({},{}) drill=({},{}) angle={}",
            pad_location[0],
            pad_location[1],
            offset[0],
            offset[1],
            location[0],
            location[1],
            pad_angle_degrees
        );
    }
    location
}

/// Import each zone outline as an independent source ring on the first
/// `layer` or `unknown`. Use its first vertex as the anchor. Fewer than
/// three positions contribute nothing. Malformed rings retain a failed
/// region and a diagnostic origin. This skips fill reconstruction,
/// clearances and multilayer expansion.
fn parse_zones(root: &Sexp, nets: &HashMap<i32, String>, copper: &mut Vec<CopperFeature>) {
    for zone in root.named_children("zone") {
        let net = net_name(zone, nets);
        let layer = zone
            .named_child("layer")
            .and_then(|layer| layer.atom_at(1))
            .unwrap_or("unknown")
            .to_string();
        for polygon_source in zone.named_children("polygon") {
            let (location, polygon) = match graphic_primitives::vertices(polygon_source) {
                Ok(points) if points.len() < 3 => continue,
                Ok(points) => (points[0].clone(), Polygon::from_source_ring(&points)),
                Err(error) => (exact_origin(), graphic_primitives::failed(error)),
            };
            copper.push(CopperFeature {
                layer: layer.clone(),
                net: net.clone(),
                kind: CopperKind::Zone,
                location: location.clone(),
                region: polygons_to_profile(
                    vec![polygon],
                    Some(LayerMetadata {
                        name: "KiCad zone".to_string(),
                    }),
                ),
            });
        }
    }
}

/// Project the retained source vertices into binary64 in encounter order.
pub(super) fn points_from_pts(parent: &Sexp) -> Vec<[f64; 2]> {
    points_from_pts_source(parent)
        .into_iter()
        .map(|point| point.approximate)
        .collect()
}

/// Concatenate the `xy` children of all `pts` lists, skipping unreadable pairs.
pub(super) fn points_from_pts_source(parent: &Sexp) -> Vec<ParsedPoint2> {
    parent
        .named_children("pts")
        .flat_map(|pts| pts.named_children("xy"))
        .filter_map(parsed_xy)
        .collect()
}

/// Parse a KiCad two-coordinate child while retaining source-token exactness.
///
/// Return `None` if the first matching child is absent, either token is
/// invalid or the compatibility projection fails. Successful reads retain
/// both [`Real`] values and the combined source-grid facts.
pub(super) fn xy_from_child_source(parent: &Sexp, child_name: &str) -> Option<ParsedPoint2> {
    let child = parent.named_child(child_name)?;
    parsed_xy(child)
}

/// Copy immediate atoms after the list head. A missing list returns `None`
/// and a present list without such atoms returns an empty vector.
fn atom_values(list: Option<&Sexp>) -> Option<Vec<String>> {
    Some(
        list?
            .children()
            .iter()
            .skip(1)
            .filter_map(|item| item.as_atom().map(str::to_string))
            .collect(),
    )
}

/// KiCad point parsed from decimal millimeter source tokens.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct ParsedPoint2 {
    /// Finite coordinates retained for parser diagnostics and reports.
    pub approximate: [f64; 2],
    /// Exact source-token coordinates.
    pub exact: [Real; 2],
    /// Combined source-grid facts for both coordinates.
    pub grid: SourceGridFacts,
}

/// Read the first two millimeter tokens after the list head. Missing or
/// invalid coordinates fail the pair. Leave later fields such as angles
/// to the enclosing record and retain both native values and grid facts.
fn source_xy(node: &Sexp) -> Option<[SourceScalar; 2]> {
    Some([
        SourceScalar::parse(SourceUnit::KiCadMillimeter, node.atom_at(1)?)?,
        SourceScalar::parse(SourceUnit::KiCadMillimeter, node.atom_at(2)?)?,
    ])
}

/// Return exact coordinates of the first named child for native geometry.
/// An absent child or malformed pair gives `None`. No rounding is needed.
fn exact_xy_from_child(parent: &Sexp, child_name: &str) -> Option<[Scalar; 2]> {
    Some(source_xy(parent.named_child(child_name)?)?.map(|coordinate| coordinate.value))
}

/// Combine source grids and require both compatibility projections for
/// consumers that still use finite coordinates alongside the exact point.
fn parsed_xy(node: &Sexp) -> Option<ParsedPoint2> {
    let [x, y] = source_xy(node)?;
    let grid = x.grid.combine(y.grid);
    let approximate = [x.to_f64_compatibility()?, y.to_f64_compatibility()?];
    let exact = [x.value, y.value];
    Some(ParsedPoint2 {
        approximate,
        exact,
        grid,
    })
}

/// Resolve a numeric net through the table, then its inline label. Use a
/// noninteger first atom directly. Missing names stay unassigned.
fn net_name(item: &Sexp, nets: &HashMap<i32, String>) -> Option<String> {
    let net = item.named_child("net")?;
    if let Some(code) = net.i32_at(1) {
        return nets
            .get(&code)
            .cloned()
            .or_else(|| net.atom_at(2).map(str::to_string));
    }
    net.atom_at(1).map(str::to_string)
}

/// Select each copper name once in first-use order. `F&B.Cu` selects the
/// two faces. `*.Cu` uses the declared stack or both faces if absent.
/// `*In.Cu` needs declared `InN.Cu` names with positive indices. Explicit
/// `.Cu` names pass through even without a matching declaration.
pub(super) fn expand_copper_layers(
    layers: &[String],
    declared_copper_layers: &[String],
) -> Vec<String> {
    let mut out = Vec::new();
    let mut include = |name: &str| {
        if !out.iter().any(|previous| previous == name) {
            out.push(name.to_owned());
        }
    };
    for layer in layers {
        match layer.as_str() {
            "*.Cu" if !declared_copper_layers.is_empty() => {
                for name in declared_copper_layers {
                    include(name);
                }
                log::trace!(
                    "expanded KiCad *.Cu wildcard over declared copper layers: count={}",
                    declared_copper_layers.len()
                );
            }
            "F&B.Cu" | "*.Cu" => {
                include("F.Cu");
                include("B.Cu");
            }
            "*In.Cu" => {
                for name in declared_copper_layers {
                    if let Some(number) =
                        name.strip_prefix("In").and_then(|n| n.strip_suffix(".Cu"))
                        && number.parse::<u16>().is_ok_and(|index| index > 0)
                    {
                        include(name);
                    }
                }
            }
            layer if layer.ends_with(".Cu") => include(layer),
            _ => {}
        }
    }
    out
}

/// Apply KiCad pad rotation in the source frame before adding the origin.
/// Positive 90 degrees maps `(x, y)` to `(y, -x)` using real expressions.
fn rotate_translate_scalar(
    point: &[Scalar; 2],
    origin: &[Scalar; 2],
    angle_degrees: &Scalar,
) -> [Scalar; 2] {
    let theta = (angle_degrees * Real::pi() / Real::from(180_u16))
        .expect("180 is a nonzero exact degree-to-radian denominator");
    let cosine = theta.clone().cos();
    let sine = theta.sin();
    [
        &origin[0] + &point[0] * &cosine + &point[1] * &sine,
        &origin[1] - &point[0] * &sine + &point[1] * &cosine,
    ]
}

/// Supply two exact zeros for omitted offsets and fallback diagnostic anchors.
fn exact_origin() -> [Scalar; 2] {
    [Scalar::zero(), Scalar::zero()]
}

/// Average the exact coordinates before any diagnostic projection.
pub(crate) fn midpoint_scalar(start: &[Scalar; 2], end: &[Scalar; 2]) -> [Scalar; 2] {
    let two = Scalar::from(2_u8);
    [
        ((&start[0] + &end[0]) / &two).expect("two is nonzero"),
        ((&start[1] + &end[1]) / &two).expect("two is nonzero"),
    ]
}

/// Exercise mixed board imports, exact source fields and finite report adapters.
#[cfg(test)]
mod tests {
    use std::collections::HashMap;
    use std::fs;

    use crate::PcbRegionExt;
    use crate::Scalar;
    use crate::geometry::{SourceGridFacts, SourceUnit};
    use crate::sexp::{self, Sexp};

    use super::{
        CopperKind, TrackLoadError, TrackLoadFailure, load_kicad_pcb, parse_footprints,
        parse_tracks_and_vias, parse_zones, xy_from_child_source,
    };

    /// Check that a mixed board yields copper, a via drill and an outline.
    #[test]
    fn parses_basic_kicad_board_features() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture.path().join("hyperdrc-basic.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (net 1 "GND")
              (footprint "R"
                (at 10 20 0)
                (pad "1" smd rect (at 0 0) (size 1 2) (layers "F.Cu") (net 1 "GND")))
              (segment (start 0 0) (end 10 0) (width 0.25) (layer "F.Cu") (net 1))
              (via (at 5 5) (size 0.8) (drill 0.4) (layers "F.Cu" "B.Cu") (net 1))
              (gr_line (start 0 0) (end 20 0) (layer "Edge.Cuts") (width 0.1))
              (gr_line (start 20 0) (end 20 10) (layer "Edge.Cuts") (width 0.1))
              (gr_line (start 20 10) (end 0 10) (layer "Edge.Cuts") (width 0.1))
              (gr_line (start 0 10) (end 0 0) (layer "Edge.Cuts") (width 0.1)))
            "#,
        )
        .unwrap();

        let board = load_kicad_pcb(&path).unwrap();
        assert!(!board.copper.is_empty());
        assert_eq!(board.drills.len(), 1);
        assert!(board.board_outline.is_some());
    }

    /// Check the placed anchor and nonempty projection of a custom polygon pad.
    #[test]
    fn parses_custom_pad_primitives() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture.path().join("hyperdrc-custom-pad.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (net 1 "GND")
              (footprint "CUSTOM"
                (at 0 0 0)
                (pad "1" smd custom
                  (at 1 2 0)
                  (size 1 1)
                  (layers "F.Cu")
                  (net 1 "GND")
                  (primitives
                    (gr_poly
                      (pts (xy -0.5 -0.5) (xy 0.5 -0.5) (xy 0.0 0.5))
                      (width 0)
                      (fill yes))))))
            "#,
        )
        .unwrap();

        let board = load_kicad_pcb(&path).unwrap();
        assert_eq!(board.copper.len(), 1);
        assert_eq!(board.copper[0].location, [1.0, 2.0]);
        assert!(
            !board.copper[0]
                .region
                .try_to_multipolygon()
                .unwrap()
                .0
                .is_empty()
        );
    }

    /// Bound the projected area and piece count of hollow custom pad strokes.
    #[test]
    fn parses_custom_pad_unfilled_primitives_as_stroked_geometry() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture
            .path()
            .join("hyperdrc-custom-pad-unfilled.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (net 1 "GND")
              (footprint "CUSTOM_STROKE"
                (at 0 0 0)
                (pad "1" smd custom
                  (at 1 2 0)
                  (size 1 1)
                  (layers "F.Cu")
                  (net 1 "GND")
                  (primitives
                    (gr_rect
                      (start -1 -0.5)
                      (end 1 0.5)
                      (width 0.1)
                      (fill no))
                    (gr_circle
                      (center 2 0)
                      (end 2.5 0)
                      (width 0.1)
                      (fill no))
                    (gr_poly
                      (pts (xy 3 0) (xy 4 0) (xy 3.5 0.8))
                      (width 0.1)
                      (fill no))))))
            "#,
        )
        .unwrap();

        let board = load_kicad_pcb(&path).unwrap();
        let total_area = board
            .copper
            .iter()
            .map(|feature| {
                feature
                    .region
                    .try_to_multipolygon()
                    .unwrap()
                    .unsigned_area()
            })
            .sum::<f64>();

        assert_eq!(board.copper.len(), 55);
        assert!(board.copper.iter().all(|feature| {
            feature.kind == CopperKind::Pad
                && feature.layer == "F.Cu"
                && feature.location == [1.0, 2.0]
        }));
        assert!(total_area > 1.0);
        assert!(total_area < 1.8);
    }

    /// Check the sampled arc pieces and rotated pad anchor together.
    #[test]
    fn parses_custom_pad_arc_primitives() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture.path().join("hyperdrc-custom-pad-arc.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (net 1 "GND")
              (footprint "CUSTOM_ARC"
                (at 10 20 90)
                (pad "1" smd custom
                  (at 1 0 0)
                  (size 1 1)
                  (layers "F.Cu")
                  (net 1 "GND")
                  (primitives
                    (gr_arc
                      (start 0.5 0)
                      (mid 0 0.5)
                      (end -0.5 0)
                      (width 0.1))))))
            "#,
        )
        .unwrap();

        let board = load_kicad_pcb(&path).unwrap();
        let total_area = board
            .copper
            .iter()
            .map(|feature| {
                feature
                    .region
                    .try_to_multipolygon()
                    .unwrap()
                    .unsigned_area()
            })
            .sum::<f64>();

        assert_eq!(board.copper.len(), 16);
        assert!(
            board
                .copper
                .iter()
                .all(|feature| feature.kind == CopperKind::Pad
                    && feature.location == [10.0, 19.0]
                    && feature.layer == "F.Cu")
        );
        assert!(total_area > 0.15);
    }

    /// Check that curve strokes and the text proxy inherit pad ownership.
    #[test]
    fn parses_custom_pad_bezier_and_text_primitives() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture
            .path()
            .join("hyperdrc-custom-pad-bezier-text.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (net 1 "GND")
              (footprint "CUSTOM_CURVE_TEXT"
                (at 2 3 90)
                (pad "1" smd custom
                  (at 1 0 0)
                  (size 1 1)
                  (layers "F.Cu")
                  (net 1 "GND")
                  (primitives
                    (bezier
                      (pts (xy 0 0) (xy 0 1) (xy 1 1) (xy 1 0))
                      (stroke (width 0.1) (type default)))
                    (gr_text "A1"
                      (at 0.25 -0.25 45)
                      (effects
                        (font (size 0.5 0.4) (thickness 0.05))
                        (justify left top)))))))
            "#,
        )
        .unwrap();

        let board = load_kicad_pcb(&path).unwrap();
        let total_area = board
            .copper
            .iter()
            .map(|feature| {
                feature
                    .region
                    .try_to_multipolygon()
                    .unwrap()
                    .unsigned_area()
            })
            .sum::<f64>();

        assert_eq!(board.copper.len(), 17);
        assert!(
            board
                .copper
                .iter()
                .all(|feature| feature.kind == CopperKind::Pad
                    && feature.layer == "F.Cu"
                    && feature.net.as_deref() == Some("GND")
                    && feature.location == [2.0, 2.0])
        );
        assert!(total_area > 0.45);
    }

    /// Measure nested stroke widths through both pad and panel projections.
    #[test]
    fn parses_modern_stroke_width_for_graphics_and_custom_pad_primitives() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture.path().join("hyperdrc-stroke-widths.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (footprint "STROKE"
                (at 0 0 0)
                (pad "1" smd custom
                  (at 0 0 0)
                  (size 1 1)
                  (layers "F.Cu")
                  (primitives
                    (gr_line
                      (start -0.5 0)
                      (end 0.5 0)
                      (stroke (width 0.2) (type default))))))
              (gr_line
                (start 0 0)
                (end 10 0)
                (layer "User.Panel")
                (stroke (width 0.4) (type default))))
            "#,
        )
        .unwrap();

        let board = load_kicad_pcb(&path).unwrap();
        let pad_area = board.copper[0]
            .region
            .try_to_multipolygon()
            .unwrap()
            .unsigned_area();
        let panel_area = board
            .panel_features
            .unwrap()
            .try_to_multipolygon()
            .unwrap()
            .unsigned_area();

        assert_eq!(board.copper.len(), 1);
        assert!(pad_area > 0.19);
        assert!(pad_area < 0.21);
        assert!(panel_area > 3.99);
        assert!(panel_area < 4.01);
    }

    /// Check the projected effect of the corner radius and retain the pad net.
    #[test]
    fn parses_roundrect_pads_with_rratio() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture.path().join("hyperdrc-roundrect-pad.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (net 1 "GND")
              (footprint "RR"
                (at 0 0 0)
                (pad "1" smd roundrect
                  (at 0 0 0)
                  (size 2 1)
                  (layers "F.Cu")
                  (roundrect_rratio 0.25)
                  (net 1 "GND"))))
            "#,
        )
        .unwrap();

        let board = load_kicad_pcb(&path).unwrap();

        assert_eq!(board.copper.len(), 1);
        let area = board.copper[0]
            .region
            .try_to_multipolygon()
            .unwrap()
            .unsigned_area();
        assert_eq!(board.copper[0].kind, CopperKind::Pad);
        assert_eq!(board.copper[0].net.as_deref(), Some("GND"));
        assert!(area > 1.94);
        assert!(area < 1.95);
    }

    /// Locate all four displaced trapezoid corners in the projected outline.
    #[test]
    fn parses_trapezoid_pads_with_rect_delta() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture.path().join("hyperdrc-trapezoid-pad.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (net 1 "GND")
              (footprint "TRAP"
                (at 0 0 0)
                (pad "1" smd trapezoid
                  (at 0 0 0)
                  (size 2 1)
                  (rect_delta 0.2 0.1)
                  (layers "F.Cu")
                  (net 1 "GND"))))
            "#,
        )
        .unwrap();

        let board = load_kicad_pcb(&path).unwrap();
        let multipolygon = board.copper[0].region.try_to_multipolygon().unwrap();
        let area = multipolygon.unsigned_area();
        let coords = &multipolygon.0[0].exterior().0;

        assert_eq!(board.copper.len(), 1);
        assert_eq!(board.copper[0].kind, CopperKind::Pad);
        assert!((area - 2.0).abs() < 1.0e-9);
        for [x, y] in [[-1.05, 0.6], [1.05, 0.4], [0.95, -0.4], [-0.95, -0.6]] {
            assert!(
                coords
                    .iter()
                    .any(|point| (point.x - x).abs() < 1.0e-9 && (point.y - y).abs() < 1.0e-9)
            );
        }
    }

    /// Verify exact mixed-corner area and boundary incidence before comparing the report.
    #[test]
    fn parses_chamfered_roundrect_pads() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture.path().join("hyperdrc-chamfered-pad.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (net 1 "GND")
              (footprint "CHAMFER"
                (at 0 0 0)
                (pad "1" smd roundrect
                  (at 0 0 0)
                  (size 2 1)
                  (roundrect_rratio 0.25)
                  (chamfer_ratio 0.2)
                  (chamfer top_left bottom_right)
                  (layers "F.Cu")
                  (net 1 "GND"))))
            "#,
        )
        .unwrap();

        let board = load_kicad_pcb(&path).unwrap();
        let multipolygon = board.copper[0].region.try_to_multipolygon().unwrap();
        let area = multipolygon.unsigned_area();

        assert_eq!(board.copper.len(), 1);
        assert_eq!(board.copper[0].kind, CopperKind::Pad);
        // Two chamfers each remove c²/2, and two round corners remove
        // (1 - π/4)r² each; the finite report chords approximate the arcs.
        let expected =
            crate::scalar::scalar("1.835") + crate::scalar::scalar("0.03125") * Scalar::pi();
        assert_eq!(
            crate::scalar::try_compare(&board.copper[0].region.try_area().unwrap(), &expected)
                .unwrap(),
            std::cmp::Ordering::Equal
        );
        assert!((area - expected.to_f64_lossy().unwrap()).abs() < 0.001);
        assert_eq!(
            board.copper[0]
                .region
                .classify_xy(crate::scalar::scalar("-0.8"), crate::scalar::scalar("-0.5")),
            Ok(hypercurve::RegionPointLocation::Boundary)
        );
    }

    /// Check the drilled center, diameter and net after applying a local offset.
    #[test]
    fn parses_pad_drill_offsets_in_rotated_pad_coordinates() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture.path().join("hyperdrc-pad-drill-offset.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (net 1 "GND")
              (footprint "OFFSET_DRILL"
                (at 10 20 90)
                (pad "1" thru_hole circle
                  (at 2 0 90)
                  (size 1.4 1.4)
                  (drill 0.5 (offset 0.4 0.0))
                  (layers "*.Cu" "*.Mask")
                  (net 1 "GND"))))
            "#,
        )
        .unwrap();

        let board = load_kicad_pcb(&path).unwrap();

        assert_eq!(board.drills.len(), 1);
        assert_eq!(board.drills[0].diameter, 0.5);
        assert_eq!(board.drills[0].location[0], crate::scalar::scalar("10"));
        assert_eq!(board.drills[0].location[1], crate::scalar::scalar("17.6"));
        assert_eq!(board.drills[0].net.as_deref(), Some("GND"));
    }

    /// Check both outer copies of a rotated pad and their projected area.
    #[test]
    fn parses_rotated_footprint_and_pad_geometry_on_expanded_copper_layers() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture.path().join("hyperdrc-rotated-pad.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (net 1 "GND")
              (footprint "ROT"
                (at 10 20 90)
                (pad "1" smd rect
                  (at 2 0 45)
                  (size 2 4)
                  (layers "*.Cu" "F.Mask")
                  (net 1 "GND"))))
            "#,
        )
        .unwrap();

        let board = load_kicad_pcb(&path).unwrap();

        assert_eq!(board.copper.len(), 2);
        assert!(board.copper.iter().any(|feature| feature.layer == "F.Cu"));
        assert!(board.copper.iter().any(|feature| feature.layer == "B.Cu"));
        assert!(
            board
                .copper
                .iter()
                .all(|feature| feature.kind == CopperKind::Pad
                    && feature.net.as_deref() == Some("GND")
                    && feature.location == [10.0, 18.0])
        );
        for feature in &board.copper {
            assert!(
                (feature
                    .region
                    .try_to_multipolygon()
                    .unwrap()
                    .unsigned_area()
                    - 8.0)
                    .abs()
                    < 1.0e-9
            );
        }
    }

    /// Exclude the degenerate line while retaining both rotated primitives.
    #[test]
    fn custom_pad_primitives_skip_degenerate_lines_and_rotate_shapes() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture
            .path()
            .join("hyperdrc-custom-pad-antagonistic.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (footprint "CUSTOM"
                (at 5 5 90)
                (pad "1" smd custom
                  (at 1 0 90)
                  (size 1 1)
                  (layers "F.Cu")
                  (primitives
                    (gr_rect (start -1 -0.5) (end 1 0.5) (width 0))
                    (gr_circle (center 2 0) (end 2.5 0) (width 0))
                    (gr_line (start 0 0) (end 0 0) (width 0.2))))))
            "#,
        )
        .unwrap();

        let board = load_kicad_pcb(&path).unwrap();

        assert_eq!(board.copper.len(), 2);
        assert!(
            board
                .copper
                .iter()
                .all(|feature| feature.location == [5.0, 4.0])
        );
        assert!(board.copper.iter().all(|feature| {
            feature
                .region
                .try_to_multipolygon()
                .unwrap()
                .unsigned_area()
                > 0.0
        }));
    }

    /// Check the placement, ownership and kinds of unnetted front graphics.
    #[test]
    fn parses_footprint_copper_graphics() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture
            .path()
            .join("hyperdrc-footprint-copper-graphics.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (footprint "GRAPHICS"
                (at 10 20 90)
                (fp_line
                  (start 0 0)
                  (end 1 0)
                  (layer "F.Cu")
                  (stroke (width 0.1) (type default)))
                (fp_rect
                  (start 0 0)
                  (end 1 1)
                  (layer "F.Cu")
                  (stroke (width 0.1) (type default))
                  (fill yes))
                (fp_circle
                  (center 2 0)
                  (end 2.5 0)
                  (layer "F.Cu")
                  (stroke (width 0.1) (type default)))
                (fp_arc
                  (start 1 0)
                  (mid 0 1)
                  (end -1 0)
                  (layer "F.Cu")
                  (stroke (width 0.1) (type default)))
                (fp_poly
                  (pts (xy 0 0) (xy 1 0) (xy 0 1))
                  (layer "F.Cu")
                  (stroke (width 0.1) (type default))
                  (fill yes))
                (fp_curve
                  (pts (xy 0 0) (xy 0 1) (xy 1 1) (xy 1 0))
                  (layer "F.Cu")
                  (stroke (width 0.1) (type default)))
                (fp_text user "CU"
                  (at 0.5 0.5 45)
                  (layer "F.Cu")
                  (effects (font (size 0.5 0.4) (thickness 0.05))))
                (fp_line
                  (start 0 0)
                  (end 10 0)
                  (layer "F.SilkS")
                  (stroke (width 0.5) (type default)))))
            "#,
        )
        .unwrap();

        let board = load_kicad_pcb(&path).unwrap();
        let total_area = board
            .copper
            .iter()
            .map(|feature| {
                feature
                    .region
                    .try_to_multipolygon()
                    .unwrap()
                    .unsigned_area()
            })
            .sum::<f64>();

        assert_eq!(board.copper.len(), 37);
        assert!(board.copper.iter().all(|feature| {
            feature.layer == "F.Cu" && feature.net.is_none() && feature.location[0].is_finite()
        }));
        assert!(
            board
                .copper
                .iter()
                .any(|feature| feature.kind == CopperKind::Segment)
        );
        assert!(
            board
                .copper
                .iter()
                .any(|feature| feature.kind == CopperKind::Zone)
        );
        assert!(total_area > 3.0);
    }

    /// A pad that names a face twice still contributes one land on that face.
    #[test]
    fn overlapping_copper_masks_preserve_first_occurrence() {
        let layers = ["B.Cu".into(), "F&B.Cu".into(), "*.Cu".into()];
        let declared = ["F.Cu".into(), "In1.Cu".into(), "B.Cu".into()];
        assert_eq!(
            super::expand_copper_layers(&layers, &declared),
            ["B.Cu", "F.Cu", "In1.Cu"]
        );
    }

    /// Check actual pad placement on a stack whose inner slots precede the back face.
    #[test]
    fn inner_copper_mask_selects_only_declared_inner_lands() {
        let root = sexp::parse(
            r#"(kicad_pcb
              (layers (0 "F.Cu" signal) (4 "In1.Cu" signal)
                      (6 "In2.Cu" signal) (2 "B.Cu" signal))
              (footprint "P" (at 1 2)
                (pad "1" thru_hole circle (at 0 0) (size 2 2)
                  (drill 1) (layers "*In.Cu" "*.Mask"))))"#,
        )
        .unwrap();
        let mut copper = Vec::new();
        let mut drills = Vec::new();
        parse_footprints(
            &root,
            &HashMap::new(),
            &super::parse_declared_copper_layers(&root),
            &mut copper,
            &mut drills,
        )
        .unwrap();
        assert_eq!(drills.len(), 1);
        assert_eq!(
            copper
                .iter()
                .map(|pad| pad.layer.as_str())
                .collect::<Vec<_>>(),
            ["In1.Cu", "In2.Cu"]
        );
        assert!(super::expand_copper_layers(&["*In.Cu".into()], &[]).is_empty());
    }

    /// Count four copies each of a pad, graphic and via with just one drill hit.
    #[test]
    fn expands_wildcard_copper_layers_from_declared_kicad_layers() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture
            .path()
            .join("hyperdrc-declared-copper-layers.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (layers
                (0 "F.Cu" signal)
                (1 "In1.Cu" signal)
                (2 "In2.Cu" signal)
                (31 "B.Cu" signal)
                (32 "B.Adhes" user))
              (net 1 "GND")
              (footprint "STACK"
                (at 0 0 0)
                (pad "1" smd rect
                  (at 0 0)
                  (size 1 1)
                  (layers "*.Cu")
                  (net 1 "GND"))
                (fp_line
                  (start 0 0)
                  (end 1 0)
                  (layer "*.Cu")
                  (stroke (width 0.1) (type default))))
              (via
                (at 2 0)
                (size 0.8)
                (drill 0.4)
                (layers "*.Cu")
                (net 1)))
            "#,
        )
        .unwrap();

        let board = load_kicad_pcb(&path).unwrap();
        let layers = board
            .copper
            .iter()
            .map(|feature| feature.layer.as_str())
            .collect::<std::collections::BTreeSet<_>>();

        assert_eq!(board.copper.len(), 12);
        assert_eq!(layers.len(), 4);
        assert!(layers.contains("F.Cu"));
        assert!(layers.contains("In1.Cu"));
        assert!(layers.contains("In2.Cu"));
        assert!(layers.contains("B.Cu"));
        assert_eq!(
            board
                .copper
                .iter()
                .filter(|feature| feature.kind == CopperKind::Pad)
                .count(),
            4
        );
        assert_eq!(
            board
                .copper
                .iter()
                .filter(|feature| feature.kind == CopperKind::Via)
                .count(),
            4
        );
        assert_eq!(
            board
                .copper
                .iter()
                .filter(|feature| feature.kind == CopperKind::Segment)
                .count(),
            4
        );
        assert_eq!(board.drills.len(), 1);
    }

    /// Check that both curve spellings produce positive-area front strokes.
    #[test]
    fn parses_footprint_bezier_alias_graphics() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture
            .path()
            .join("hyperdrc-footprint-bezier-alias.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (footprint "GRAPHICS"
                (at 2 3 90)
                (bezier
                  (pts (xy 0 0) (xy 0 1) (xy 1 1) (xy 1 0))
                  (layer "F.Cu")
                  (stroke (width 0.1) (type default)))
                (gr_curve
                  (pts (xy 2 0) (xy 2 1) (xy 3 1) (xy 3 0))
                  (layer "F.Cu")
                  (stroke (width 0.1) (type default)))))
            "#,
        )
        .unwrap();

        let board = load_kicad_pcb(&path).unwrap();

        assert_eq!(board.copper.len(), 32);
        assert!(
            board
                .copper
                .iter()
                .all(|feature| feature.kind == CopperKind::Segment && feature.layer == "F.Cu")
        );
        assert!(board.copper.iter().all(|feature| {
            feature
                .region
                .try_to_multipolygon()
                .unwrap()
                .unsigned_area()
                > 0.0
        }));
    }

    /// Bound the area of unfilled graphic strokes and check their unnetted ownership.
    #[test]
    fn parses_footprint_unfilled_copper_graphics_as_strokes() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture
            .path()
            .join("hyperdrc-footprint-unfilled-graphics.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (footprint "GRAPHICS"
                (at 0 0 0)
                (fp_rect
                  (start -1 -0.5)
                  (end 1 0.5)
                  (layer "F.Cu")
                  (stroke (width 0.1) (type default))
                  (fill no))
                (fp_circle
                  (center 2 0)
                  (end 2.5 0)
                  (layer "F.Cu")
                  (stroke (width 0.1) (type default))
                  (fill no))
                (fp_poly
                  (pts (xy 3 0) (xy 4 0) (xy 3.5 0.8))
                  (layer "F.Cu")
                  (stroke (width 0.1) (type default))
                  (fill no))))
            "#,
        )
        .unwrap();

        let board = load_kicad_pcb(&path).unwrap();
        let total_area = board
            .copper
            .iter()
            .map(|feature| {
                feature
                    .region
                    .try_to_multipolygon()
                    .unwrap()
                    .unsigned_area()
            })
            .sum::<f64>();

        assert_eq!(board.copper.len(), 55);
        assert!(board.copper.iter().all(|feature| {
            feature.kind == CopperKind::Segment
                && feature.layer == "F.Cu"
                && feature.net.is_none()
                && feature.location[0].is_finite()
        }));
        assert!(total_area > 1.0);
        assert!(total_area < 1.8);
    }

    /// Check that arc graphics contribute a panel profile.
    #[test]
    fn parses_panel_arcs() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture.path().join("hyperdrc-panel-arc.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (gr_arc
                (start 1 0)
                (mid 0 1)
                (end -1 0)
                (layer "User.Panel")
                (width 0.1)))
            "#,
        )
        .unwrap();

        let board = load_kicad_pcb(&path).unwrap();
        assert!(board.panel_features.is_some());
    }

    /// Require a positive projected panel area from the curve strokes.
    #[test]
    fn parses_panel_bezier_graphics() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture.path().join("hyperdrc-panel-bezier.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (bezier
                (pts (xy 0 0) (xy 0 2) (xy 4 2) (xy 4 0))
                (layer "User.Panel")
                (stroke (width 0.2) (type default))))
            "#,
        )
        .unwrap();

        let board = load_kicad_pcb(&path).unwrap();
        let panel_area = board
            .panel_features
            .unwrap()
            .try_to_multipolygon()
            .unwrap()
            .unsigned_area();

        assert!(panel_area > 0.8);
    }

    /// Separate board and panel polygon areas by their declared layers.
    #[test]
    fn parses_graphic_polygons_for_edge_and_panel_layers() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture.path().join("hyperdrc-graphic-polygons.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (gr_poly
                (pts (xy 0 0) (xy 4 0) (xy 4 3) (xy 0 3))
                (layer "Edge.Cuts")
                (width 0.1)
                (fill yes))
              (gr_poly
                (pts (xy 10 10) (xy 12 10) (xy 10 11))
                (layer "User.Panel")
                (width 0.1)
                (fill yes)))
            "#,
        )
        .unwrap();

        let board = load_kicad_pcb(&path).unwrap();
        let outline_area = board
            .board_outline
            .unwrap()
            .try_to_multipolygon()
            .unwrap()
            .unsigned_area();
        let panel_area = board
            .panel_features
            .unwrap()
            .try_to_multipolygon()
            .unwrap()
            .unsigned_area();

        assert!((outline_area - 12.0).abs() < 1.0e-9);
        assert!((panel_area - 1.0).abs() < 1.0e-9);
    }

    /// Check slot diameter proxies and plating alongside a round hit.
    #[test]
    fn parses_oval_and_rect_drills_as_slot_keepouts() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture.path().join("hyperdrc-slot-drills.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (net 1 "GND")
              (footprint "SLOT"
                (at 0 0 0)
                (pad "1" np_thru_hole oval
                  (at 1 2)
                  (size 1.2 2.0)
                  (drill oval 0.6 1.8)
                  (layers "*.Cu" "*.Mask")
                  (net 1 "GND"))
                (pad "2" np_thru_hole rect
                  (at 3 2)
                  (size 1.1 2.4)
                  (drill rect 0.5 2.1)
                  (layers "*.Cu" "*.Mask")
                  (net 1 "GND")))
              (via
                (at 5 5)
                (size 1.2)
                (drill oval 0.4 0.9)
                (layers "F.Cu" "B.Cu")
                (net 1)))
            "#,
        )
        .unwrap();

        let board = load_kicad_pcb(&path).unwrap();

        assert_eq!(board.drills.len(), 3);
        assert_eq!(board.drills[0].diameter, crate::scalar::scalar("1.8"));
        assert!(!board.drills[0].plated);
        assert_eq!(board.drills[1].diameter, crate::scalar::scalar("2.1"));
        assert!(!board.drills[1].plated);
        assert_eq!(board.drills[2].diameter, crate::scalar::scalar("0.9"));
    }

    /// Require multiple panel outlines from the accepted layer aliases.
    #[test]
    fn parses_common_panelization_layer_names() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture.path().join("hyperdrc-panel-layer-names.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (gr_line
                (start 0 0)
                (end 10 0)
                (layer "User.TabRoute")
                (width 0.2))
              (gr_line
                (start 0 1)
                (end 10 1)
                (layer "User.V-Score")
                (width 0.2))
              (gr_circle
                (center 1 1)
                (end 1.5 1)
                (layer "User.Castellated"))
              (gr_rect
                (start 2 2)
                (end 3 3)
                (layer "User.Edge.Plating")))
            "#,
        )
        .unwrap();

        let board = load_kicad_pcb(&path).unwrap();
        let panel_features = board.panel_features.unwrap();

        assert!(panel_features.try_to_multipolygon().unwrap().0.len() >= 4);
    }

    /// Join shuffled edges into one projected outline of the expected area.
    #[test]
    fn unordered_edge_lines_are_stitched_into_single_outline_polygon() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture
            .path()
            .join("hyperdrc-unordered-edge-lines.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (gr_line (start 10 0) (end 10 5) (layer "Edge.Cuts"))
              (gr_line (start 0 0) (end 10 0) (layer "Edge.Cuts"))
              (gr_line (start 0 5) (end 0 0) (layer "Edge.Cuts"))
              (gr_line (start 10 5) (end 0 5) (layer "Edge.Cuts")))
            "#,
        )
        .unwrap();

        let board = load_kicad_pcb(&path).unwrap();
        let outline = board.board_outline.unwrap().try_to_multipolygon().unwrap();

        assert_eq!(outline.0.len(), 1);
        assert!((outline.unsigned_area() - 50.0).abs() < 1.0e-9);
    }

    /// Keep distinct nearby endpoints separate during outline stitching.
    #[test]
    fn near_endpoint_edge_lines_are_not_stitched_by_float_tolerance() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture.path().join("hyperdrc-near-edge-lines.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (gr_line (start 10.0000005 0) (end 10 5) (layer "Edge.Cuts"))
              (gr_line (start 0 0) (end 10 0) (layer "Edge.Cuts"))
              (gr_line (start 0 5) (end 0 0) (layer "Edge.Cuts"))
              (gr_line (start 10 5) (end 0 5) (layer "Edge.Cuts")))
            "#,
        )
        .unwrap();

        let board = load_kicad_pcb(&path).unwrap();
        let outline = board.board_outline.unwrap().try_to_multipolygon().unwrap();

        assert!(
            outline.0.len() > 1,
            "near but unequal outline endpoints must remain unstiched fallback geometry"
        );
    }

    /// Preserve trailing decimal places in grid facts alongside exact coordinates.
    #[test]
    fn kicad_decimal_points_retain_exact_source_denominator() {
        let parsed = sexp::parse("(gr_line (start -1.25 2.500) (end 0 0))").unwrap();
        let point = xy_from_child_source(&parsed, "start").unwrap();

        assert_eq!(point.approximate, [-1.25, 2.5]);
        assert_eq!(
            point.grid,
            SourceGridFacts::source_grid(SourceUnit::KiCadMillimeter, 1_000)
        );
        assert_eq!(point.exact[0], "-1.25".parse::<Scalar>().unwrap());
        assert_eq!(point.exact[1], "2.500".parse::<Scalar>().unwrap());
    }

    /// Verify disk area and point classifications on the original mixed fixture.
    #[test]
    fn coincident_track_keeps_its_disk_without_non_copper_fallback_shapes() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture
            .path()
            .join("hyperdrc-degenerate-geometry.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (footprint "NOCU"
                (pad "1" smd rect
                  (at 0 0)
                  (size 1 1)
                  (layers "F.Mask" "B.SilkS")))
              (segment (start 0 0) (end 10 0) (width 0) (layer "F.Cu"))
              (segment (start 1 1) (end 1 1) (width 0.2) (layer "F.Cu"))
              (gr_arc
                (start 0 0)
                (mid 1 0)
                (end 2 0)
                (layer "User.Panel")
                (width 0.1)))
            "#,
        )
        .unwrap();

        // Keep the complete original fixture. Its positive-width coincident
        // track is the disk centered at (1, 1) with radius 1/10.
        let board = load_kicad_pcb(&path).unwrap();
        assert_eq!(board.copper.len(), 1);
        let disk = &board.copper[0];
        assert_eq!(disk.kind, CopperKind::Segment);
        assert_eq!(disk.location, [Scalar::one(), Scalar::one()]);
        assert_eq!(
            crate::scalar::compare(
                &disk.region.try_area().unwrap(),
                &(Scalar::pi() / Scalar::from(100)).unwrap()
            ),
            Some(std::cmp::Ordering::Equal)
        );
        assert_eq!(
            disk.region.classify_xy(Scalar::one(), Scalar::one()),
            Ok(hypercurve::RegionPointLocation::Inside)
        );
        assert_eq!(
            disk.region.classify_xy(Scalar::from(2), Scalar::one()),
            Ok(hypercurve::RegionPointLocation::Outside)
        );
        assert!(board.panel_features.is_none());
    }

    /// Skip a short zone outline while retaining the valid polygon and its net.
    #[test]
    fn zones_skip_underdefined_polygons_and_keep_valid_area() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture.path().join("hyperdrc-zone-antagonistic.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (net 7 "PWR")
              (zone
                (net 7)
                (layer "F.Cu")
                (polygon (pts (xy 0 0) (xy 1 0))))
              (zone
                (net 7)
                (layer "F.Cu")
                (polygon (pts (xy 0 0) (xy 2 0) (xy 2 1) (xy 0 1)))))
            "#,
        )
        .unwrap();

        let board = load_kicad_pcb(&path).unwrap();

        assert_eq!(board.copper.len(), 1);
        assert_eq!(board.copper[0].kind, CopperKind::Zone);
        assert_eq!(board.copper[0].net.as_deref(), Some("PWR"));
        assert!(
            (board.copper[0]
                .region
                .try_to_multipolygon()
                .unwrap()
                .unsigned_area()
                - 2.0)
                .abs()
                < 1.0e-9
        );
    }

    /// Reject a board whose outer expression never closes.
    #[test]
    fn malformed_kicad_file_returns_error() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture.path().join("hyperdrc-malformed.kicad_pcb");
        fs::write(&path, "(kicad_pcb (net 1 GND)").unwrap();

        let result = load_kicad_pcb(&path);

        assert!(result.is_err());
    }

    /// Allow a board without copper, drill hits or an outline.
    #[test]
    fn minimal_empty_board_is_valid_and_empty() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture.path().join("hyperdrc-empty.kicad_pcb");
        fs::write(&path, "(kicad_pcb)").unwrap();

        let board = load_kicad_pcb(&path).unwrap();

        assert!(board.copper.is_empty());
        assert!(board.drills.is_empty());
        assert!(board.board_outline.is_none());
    }

    /// Check the terminal segment error separately from guarded pad uncertainty.
    #[test]
    fn incomplete_track_rejects_load_while_pad_failure_remains_guarded() {
        let fixture = tempfile::tempdir().unwrap();
        let path = fixture.path().join("hyperdrc-incomplete.kicad_pcb");
        fs::write(
            &path,
            r#"
            (kicad_pcb
              (segment (start 0 0) (width 0.2) (layer "F.Cu"))
              (via (size 0.8))
              (footprint "BAD" (pad "1" smd rect (layers "F.Cu")))
              (zone (layer "F.Cu") (polygon (pts (xy 0 0) (xy 1 0)))))
            "#,
        )
        .unwrap();

        // Keep the complete original fixture and require the missing track
        // endpoint to stop loading before a partial board can be published.
        let error = load_kicad_pcb(&path).unwrap_err();
        let track = error.downcast_ref::<TrackLoadError>().unwrap();
        assert_eq!(track.segment_index, 0);
        assert_eq!(
            track.failure,
            TrackLoadFailure::MissingField { field: "end" }
        );

        // Exercise the same malformed pad directly, retaining its independent
        // failure and downstream layer-sanity assertions from the original test.
        let root = sexp::parse(&fs::read_to_string(&path).unwrap()).unwrap();
        let mut copper = Vec::new();
        let mut drills = Vec::new();
        parse_footprints(&root, &HashMap::new(), &[], &mut copper, &mut drills).unwrap();
        for via in root.named_children("via") {
            let via_source = Sexp::List(vec![Sexp::Atom("kicad_pcb".into()), via.clone()]);
            parse_tracks_and_vias(&via_source, &HashMap::new(), &[], &mut copper, &mut drills)
                .expect("unchanged via-only source contract");
        }
        parse_zones(&root, &HashMap::new(), &mut copper);
        assert_eq!(copper.len(), 1);
        assert_eq!(copper[0].kind, CopperKind::Pad);
        assert!(copper[0].region.try_area().is_err());
        let findings = crate::checks::layer::layer_sanity("F.Cu", &copper[0].region, None);
        assert_eq!(findings.len(), 1);
        assert_eq!(findings[0].check, "geometry-uncertainty");
        assert!(drills.is_empty());
    }
}

/// Compare native circular features with their report chords.
#[cfg(test)]
mod native_circle_tests;

/// Exercise pad placement, layer selection and source dimensions beyond binary64.
#[cfg(test)]
mod rectangle_tests;

/// Check native pad areas and boundary incidence at large coordinate offsets.
#[cfg(test)]
mod pad_primitive_tests;
