//! KiCad board-graphics parsing.
//!
//! Board graphics are used for physical outlines and manufacturing features,
//! not electrical copper. Keeping them separate makes the main loader easier to
//! scan and keeps arc/outline reconstruction in one place.

use super::{
    arcs::arc_center_start_angle_source,
    graphic_primitives::{
        failed, polygon_polygons, rect_polygons, source_pair, source_width, vertices,
    },
    points_from_pts, stroke_width, xy_from_child_source,
};
use crate::geometry::{Polygon, arc_line_polygons, bezier_line_polygons, stroke_polygon};
use crate::sexp::Sexp;
use crate::{PcbGeometryUncertainty, Scalar};
use hyperreal::Rational;
use std::collections::HashMap;

/// Select a board destination for the first layer atom. Ignore
/// unrelated graphics before parsing their coordinates.
fn destination<'a>(
    item: &Sexp,
    edge: &'a mut Vec<Polygon>,
    panel: &'a mut Vec<Polygon>,
) -> Option<&'a mut Vec<Polygon>> {
    if is_edge_cuts(item) {
        Some(edge)
    } else if is_panel_layer(item) {
        Some(panel)
    } else {
        None
    }
}

/// Append board outlines and panel features in family order. Stitch
/// Edge.Cuts components independently. Open chains use 0.05 mm strokes.
/// Panel lines use at least 0.01 mm. Lines, disks, rectangles and
/// polygons retain source coordinates. Arcs and cubic spans request
/// 24 chords. Missing data, unrecognized layers and failed arc
/// reconstruction can omit graphics.
pub(super) fn parse_graphics(
    root: &Sexp,
    edge_polygons: &mut Vec<Polygon<f64>>,
    panel_polygons: &mut Vec<Polygon<f64>>,
) {
    let mut edge_lines = Vec::new();
    for line in root.named_children("gr_line") {
        let Some(output) = destination(line, edge_polygons, panel_polygons) else {
            continue;
        };
        let [start, end] = match source_pair(line, "start") {
            Ok(points) => points,
            Err(error) => {
                output.push(failed(error));
                continue;
            }
        };
        if is_edge_cuts(line) {
            edge_lines.push([start, end]);
        } else if start != end {
            let width = source_width(line, "0.05");
            let floor = crate::scalar::scalar("0.01");
            output.push(match crate::scalar::try_compare(&width, &floor) {
                Ok(order) => {
                    stroke_polygon(&start, &end, if order.is_lt() { &floor } else { &width })
                }
                Err(error) => failed(error),
            });
        }
    }
    if !edge_lines.is_empty() {
        match crate::operations::evaluate("kicad-edge-lines", None, || stitch(&edge_lines)) {
            Ok(outlines) => edge_polygons.extend(outlines),
            Err(error) => edge_polygons.push(failed(error)),
        }
    }

    for rect in root.named_children("gr_rect") {
        let Some(output) = destination(rect, edge_polygons, panel_polygons) else {
            continue;
        };
        let [start, end] = match source_pair(rect, "start") {
            Ok(points) => points,
            Err(error) => {
                output.push(failed(error));
                continue;
            }
        };
        output.extend(rect_polygons(&start, &end, rect, true));
    }

    for circle in root.named_children("gr_circle") {
        let Some(output) = destination(circle, edge_polygons, panel_polygons) else {
            continue;
        };
        let [center, end] = match source_pair(circle, "center") {
            Ok(points) => points,
            Err(error) => {
                output.push(failed(error));
                continue;
            }
        };
        output.extend(super::graphic_primitives::circle_polygons(
            &center, &end, 0., true, 64,
        ));
    }

    for poly in root.named_children("gr_poly") {
        let Some(output) = destination(poly, edge_polygons, panel_polygons) else {
            continue;
        };
        match vertices(poly) {
            Ok(points) => output.extend(polygon_polygons(&points, poly, true)),
            Err(error) => output.push(failed(error)),
        }
    }

    for arc in root.named_children("gr_arc") {
        let Some(center) =
            xy_from_child_source(arc, "start").or_else(|| xy_from_child_source(arc, "center"))
        else {
            continue;
        };
        let Some(mid) = xy_from_child_source(arc, "mid") else {
            continue;
        };
        let Some(end) = xy_from_child_source(arc, "end") else {
            continue;
        };
        let width = stroke_width(arc, 0.05).max(0.01);
        let Some((arc_center, start, angle)) = arc_center_start_angle_source(&center, &mid, &end)
        else {
            continue;
        };
        let polygons = arc_line_polygons(arc_center, start, angle, width, 24);
        if is_edge_cuts(arc) {
            edge_polygons.extend(polygons);
        } else if is_panel_layer(arc) {
            panel_polygons.extend(polygons);
        }
    }

    for curve_name in ["bezier", "gr_curve"] {
        for curve in root.named_children(curve_name) {
            let points = points_from_pts(curve);
            let width = stroke_width(curve, 0.05).max(0.01);
            let polygons = bezier_line_polygons(&points, width, 24);
            if polygons.is_empty() {
                continue;
            }
            if is_edge_cuts(curve) {
                log::trace!(
                    "parsed KiCad Edge.Cuts Bezier graphics: control_points={} segments={}",
                    points.len(),
                    polygons.len()
                );
                edge_polygons.extend(polygons);
            } else if is_panel_layer(curve) {
                log::trace!(
                    "parsed KiCad panel Bezier graphics: control_points={} segments={}",
                    points.len(),
                    polygons.len()
                );
                panel_polygons.extend(polygons);
            }
        }
    }
}

/// One occurrence per source segment, in file order.
type EdgeLine = [[Scalar; 2]; 2];

/// Index rational endpoints by their mathematical values. Equal decimal
/// spellings and equivalent fractions share one vertex. A future nonrational
/// parser must supply its own equality proof before entering this path.
fn endpoint(point: &[Scalar; 2]) -> Result<[Rational; 2], PcbGeometryUncertainty> {
    let coordinate = |v: &Scalar| {
        v.exact_rational().ok_or_else(|| {
            crate::operations::failure("kicad-edge-lines", None, "nonrational endpoint")
        })
    };
    Ok([coordinate(&point[0])?, coordinate(&point[1])?])
}

/// Endpoint incidence before choosing a traversal. Vertex numbers
/// follow first appearance and never depend on hash table order.
struct Incidence {
    /// Two vertex indices per source line, in the authored direction.
    edges: Vec<[usize; 2]>,
    /// Reverse source order so popping chooses the earliest unused line.
    at: Vec<Vec<usize>>,
}

impl Incidence {
    /// Borrow immutable canonical magnitudes for hashing. Raw ratio parts
    /// can carry common factors. Include the sign even when magnitudes match.
    fn build(lines: &[EdgeLine]) -> Result<Self, PcbGeometryUncertainty> {
        let coordinates = lines
            .iter()
            .map(|[a, b]| Ok([endpoint(a)?, endpoint(b)?]))
            .collect::<Result<Vec<_>, PcbGeometryUncertainty>>()?;
        let mut ids = HashMap::new();
        let mut at = Vec::new();
        let mut edges = Vec::with_capacity(lines.len());
        for (i, line) in coordinates.iter().enumerate() {
            edges.push(line.each_ref().map(|point| {
                let key = point
                    .each_ref()
                    .map(|v| (v.sign(), v.numerator(), v.denominator()));
                let id = *ids.entry(key).or_insert_with(|| {
                    at.push(Vec::new());
                    at.len() - 1
                });
                at[id].push(i);
                id
            }));
        }
        for list in &mut at {
            list.reverse();
        }
        Ok(Self { edges, at })
    }

    /// Remove stale incidences lazily, including the second copy of a self-loop.
    fn next(&mut self, vertex: usize, used: &[bool]) -> Option<usize> {
        let list = &mut self.at[vertex];
        while let Some(i) = list.pop() {
            if !used[i] {
                return Some(i);
            }
        }
        None
    }

    /// Drain every branch reachable from the walk. Each newly discovered
    /// edge contributes both its endpoints to this iterative search.
    fn complete_component(&mut self, walk: &mut Vec<usize>, used: &mut [bool]) {
        let mut cursor = 0;
        while cursor < walk.len() {
            for vertex in self.edges[walk[cursor]] {
                while let Some(i) = self.next(vertex, used) {
                    used[i] = true;
                    walk.push(i);
                }
            }
            cursor += 1;
        }
    }
}

/// Follow the first unused incident edge in either direction, starting
/// with the earliest remaining source record. Only fill a closed walk
/// of at least three links that exhausts its connected component. Keep
/// a failed walk and all its attached branches as separate strips.
/// Preserve source order for independent rings and fallback strokes.
///
/// Each endpoint occurs twice in the index for a self-loop. Each incidence
/// is removed at most once. Hashing and equality include rational costs.
/// The index needs linear storage. Hypercurve owns subsequent nonzero
/// fill. Self-contact and cutout checks receive the individual contours.
fn stitch(lines: &[EdgeLine]) -> Result<Vec<Polygon>, PcbGeometryUncertainty> {
    let mut graph = Incidence::build(lines)?;
    let mut used = vec![false; lines.len()];
    let mut output = vec![None; lines.len()];
    let width = crate::scalar::scalar("0.05");
    for seed in 0..lines.len() {
        if used[seed] {
            continue;
        }
        let start = graph.edges[seed][0];
        let mut point = start;
        let mut walk = Vec::new();
        let mut points = vec![lines[seed][0].clone()];
        while let Some(next) = graph.next(point, &used) {
            used[next] = true;
            walk.push(next);
            let other = usize::from(graph.edges[next][0] == point);
            point = graph.edges[next][other];
            points.push(lines[next][other].clone());
        }
        let count = walk.len();
        graph.complete_component(&mut walk, &mut used);
        if point == start && count >= 3 && count == walk.len() {
            output[seed] = Some(Polygon::from_source_ring(&points));
        } else {
            for i in walk {
                let [a, b] = &lines[i];
                if a != b {
                    output[i] = Some(stroke_polygon(a, b, &width));
                }
            }
        }
    }
    Ok(output.into_iter().flatten().collect())
}

/// Match the first layer atom against the case-sensitive board edge name.
fn is_edge_cuts(item: &Sexp) -> bool {
    item.named_child("layer")
        .and_then(|layer| layer.atom_at(1))
        .is_some_and(|layer| layer == "Edge.Cuts")
}

/// Recognize case-sensitive substrings for panels, scoring, tab routing,
/// castellation and edge plating. No layer-stack lookup is performed.
fn is_panel_layer(item: &Sexp) -> bool {
    item.named_child("layer")
        .and_then(|layer| layer.atom_at(1))
        .is_some_and(|layer| {
            layer.contains("Panel")
                || layer.contains("VScore")
                || layer.contains("V-Score")
                || layer.contains("TabRoute")
                || layer.contains("Tab.Route")
                || layer.contains("Castellated")
                || layer.contains("Castellation")
                || layer.contains("EdgePlating")
                || layer.contains("Edge.Plating")
        })
}
