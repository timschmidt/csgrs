//! Sample editor geometry for screen rendering, handle picking and plot bounds.
//!
//! Keep distinct binary64 positions until the plot transform applies the
//! current zoom. Screen positions can still coincide after conversion to
//! binary32. The sampled mesh carries no exact membership guarantee.

use std::ops::RangeInclusive;
use std::sync::Arc;

use egui::{Color32, Shape as EguiShape};
use egui_plot::{
    PlotBounds, PlotGeometry, PlotItem, PlotItemBase, PlotPoint, PlotPoints, PlotTransform, PlotUi,
    Points,
};
use lyon::path::Path;
use lyon::tessellation::{
    BuffersBuilder, FillOptions, FillTessellator, StrokeOptions, StrokeTessellator, VertexBuffers,
};

use crate::geometry::{Polyline, Shape};

/// Handle radius in egui screen points, also included in the pointer hit box.
pub const PLOT_VERTEX_RADIUS: f32 = 4.0;
/// Requested angular increment in radians for the display sampler’s circular segments.
const SAMPLE_ANGLE_STEP: f64 = 0.04;

/// Submit one sampled wire with optional fill and handle markers. Invalid coordinates or nonfinite
/// samples suppress the item.
pub fn draw_polyline(
    plot_ui: &mut PlotUi<'_>,
    name: impl Into<String>,
    polyline: &Polyline,
    stroke: Color32,
    fill: Option<Color32>,
    vertex_color: Option<Color32>,
) {
    let Some(item) = PolylinePlotItem::new(name, polyline) else {
        return;
    };
    plot_ui.add(
        item.stroke_color(stroke)
            .fill_color(fill.unwrap_or(Color32::TRANSPARENT))
            .vertex_color(vertex_color.unwrap_or(Color32::TRANSPARENT)),
    );
}

/// Submit materials and holes in one compound plot item. A nonfinite loop suppresses the whole item
/// so its other loops cannot paint a misleading fill.
pub fn draw_shape(
    plot_ui: &mut PlotUi<'_>,
    name: &str,
    shape: &Shape,
    stroke: Color32,
    fill: Option<Color32>,
    vertex_color: Option<Color32>,
) {
    let Some(item) = ShapePlotItem::new(name, shape) else {
        return;
    };
    plot_ui.add(
        item.stroke_color(stroke)
            .fill_color(fill.unwrap_or(Color32::TRANSPARENT))
            .vertex_color(vertex_color.unwrap_or(Color32::TRANSPARENT)),
    );
}

/// Plot the finite members of an independent point overlay with markers at 1.5 times the handle
/// radius.
pub fn draw_points(plot_ui: &mut PlotUi<'_>, name: &str, points: &[[f64; 2]], color: Color32) {
    let points: Vec<_> = points
        .iter()
        .copied()
        .filter(|point| point.iter().all(|v| v.is_finite()))
        .collect();
    if points.is_empty() {
        return;
    }
    plot_ui.points(
        Points::new(name, PlotPoints::from(points))
            .radius(PLOT_VERTEX_RADIUS * 1.5)
            .color(color),
    );
}

/// Return the first polyline and flattened handle indices whose screen-space box contains the
/// pointer. The box includes the input device’s aim radius.
pub fn find_near_vertex(
    plot_ui: &PlotUi<'_>,
    coord: egui::Pos2,
    polylines: &[Polyline],
) -> Option<(usize, usize)> {
    for (pline_index, polyline) in polylines.iter().enumerate() {
        for (vertex_index, vertex) in polyline.handles().into_iter().enumerate() {
            let screen = plot_ui.screen_from_plot(PlotPoint::new(vertex.x, vertex.y));
            if !screen.is_finite() {
                continue;
            }
            let hit_size = 2.0 * (plot_ui.ctx().input(|i| i.aim_radius()) + PLOT_VERTEX_RADIUS);
            let hit_box = egui::Rect::from_center_size(screen, egui::Vec2::splat(hit_size));
            if hit_box.contains(coord) {
                return Some((pline_index, vertex_index));
            }
        }
    }
    None
}

/// Finite display samples and editable handle positions in plot coordinates.
#[derive(Clone, Debug)]
struct DrawPolyline {
    /// Ordered chord endpoints used for path tessellation and plot bounds.
    points: Vec<[f64; 2]>,
    /// Handle centers drawn independently of sampled chords.
    vertices: Vec<[f64; 2]>,
    /// Whether to close the last chord back to the first sample.
    closed: bool,
}

impl DrawPolyline {
    /// Reject invalid controls or nonfinite samples. Preserve nearby
    /// positions because they may be far apart on screen after zooming.
    fn from_polyline(polyline: &Polyline) -> Option<Self> {
        let points = polyline.plot_samples(SAMPLE_ANGLE_STEP).ok()?;
        Some(Self {
            points,
            vertices: polyline.handles().into_iter().map(|v| [v.x, v.y]).collect(),
            closed: polyline.is_closed(),
        })
    }
}

/// One sampled editor wire painted as a custom egui plot item.
struct PolylinePlotItem {
    /// Label returned to the plot legend.
    name: String,
    /// Single sampled wire consumed by the common path renderer.
    polylines: Vec<DrawPolyline>,
    /// Outline paint, with transparent selecting no stroke.
    stroke_color: Color32,
    /// Interior paint, with transparent selecting no fill.
    fill_color: Color32,
    /// Handle marker paint, with transparent hiding the handles.
    vertex_color: Color32,
    /// Item identity and common plot metadata used by egui_plot.
    base: PlotItemBase,
}

impl PolylinePlotItem {
    /// Create an initially transparent item when the wire supplies finite controls and samples.
    fn new(name: impl Into<String>, polyline: &Polyline) -> Option<Self> {
        let name = name.into();
        Some(Self {
            base: PlotItemBase::new(name.clone()),
            name,
            polylines: vec![DrawPolyline::from_polyline(polyline)?],
            stroke_color: Color32::TRANSPARENT,
            fill_color: Color32::TRANSPARENT,
            vertex_color: Color32::TRANSPARENT,
        })
    }

    /// Set the sampled path outline color.
    fn stroke_color(mut self, color: Color32) -> Self {
        self.stroke_color = color;
        self
    }

    /// Set the color for Lyon’s default even-odd fill.
    fn fill_color(mut self, color: Color32) -> Self {
        self.fill_color = color;
        self
    }

    /// Set the color of the circular control-handle markers.
    fn vertex_color(mut self, color: Color32) -> Self {
        self.vertex_color = color;
        self
    }
}

impl PlotItem for PolylinePlotItem {
    /// Tessellate a representable screen-space path and append any representable handle markers.
    fn shapes(&self, _ui: &egui::Ui, transform: &PlotTransform, shapes: &mut Vec<EguiShape>) {
        if let Some(path) = polylines_path(&self.polylines, transform) {
            push_path_shapes(&path, self.stroke_color, self.fill_color, shapes);
        }
        push_polyline_vertices(&self.polylines, self.vertex_color, transform, shapes);
    }

    /// Samples are fixed when the item is built, independent of the visible x range.
    fn initialize(&mut self, _x_range: RangeInclusive<f64>) {}

    /// Borrow the scene-supplied plot label.
    fn name(&self) -> &str {
        &self.name
    }

    /// Use fill paint for the legend when enabled, otherwise use the stroke.
    fn color(&self) -> Color32 {
        if self.fill_color == Color32::TRANSPARENT {
            self.stroke_color
        } else {
            self.fill_color
        }
    }

    /// Ignore highlight requests for this custom-painted geometry.
    fn highlight(&mut self) {}

    /// Report the fixed unhighlighted state.
    fn highlighted(&self) -> bool {
        false
    }

    /// Disable the standard plot hover overlay for the sampled contours.
    fn allow_hover(&self) -> bool {
        false
    }

    /// Expose no generic plot geometry for cursor inspection.
    fn geometry(&self) -> PlotGeometry<'_> {
        PlotGeometry::None
    }

    /// Enclose the sampled path points for plot auto-ranging.
    fn bounds(&self) -> PlotBounds {
        draw_polylines_bounds(&self.polylines)
    }

    /// Borrow the common item metadata for plot bookkeeping.
    fn base(&self) -> &PlotItemBase {
        &self.base
    }

    /// Allow the plot to update the shared item metadata.
    fn base_mut(&mut self) -> &mut PlotItemBase {
        &mut self.base
    }
}

/// A compound display path containing material contours followed by holes.
struct ShapePlotItem {
    /// Label returned to the plot legend.
    name: String,
    /// Sampled material contours followed by sampled holes in display order.
    polylines: Vec<DrawPolyline>,
    /// Outline paint, with transparent selecting no stroke.
    stroke_color: Color32,
    /// Interior paint, with transparent selecting no fill.
    fill_color: Color32,
    /// Handle marker paint, with transparent hiding the handles.
    vertex_color: Color32,
    /// Item identity and common plot metadata used by egui_plot.
    base: PlotItemBase,
}

impl ShapePlotItem {
    /// Collect every contour before creating the item. A failed contour cancels the compound
    /// display.
    fn new(name: impl Into<String>, shape: &Shape) -> Option<Self> {
        let name = name.into();
        Some(Self {
            base: PlotItemBase::new(name.clone()),
            name,
            polylines: shape
                .materials
                .iter()
                .chain(shape.holes.iter())
                .map(DrawPolyline::from_polyline)
                .collect::<Option<_>>()?,
            stroke_color: Color32::TRANSPARENT,
            fill_color: Color32::TRANSPARENT,
            vertex_color: Color32::TRANSPARENT,
        })
    }

    /// Set the sampled path outline color.
    fn stroke_color(mut self, color: Color32) -> Self {
        self.stroke_color = color;
        self
    }

    /// Set the color for Lyon’s default even-odd fill.
    fn fill_color(mut self, color: Color32) -> Self {
        self.fill_color = color;
        self
    }

    /// Set the color of the circular control-handle markers.
    fn vertex_color(mut self, color: Color32) -> Self {
        self.vertex_color = color;
        self
    }
}

impl PlotItem for ShapePlotItem {
    /// Tessellate a representable screen-space path and append any representable handle markers.
    fn shapes(&self, _ui: &egui::Ui, transform: &PlotTransform, shapes: &mut Vec<EguiShape>) {
        if let Some(path) = polylines_path(&self.polylines, transform) {
            push_path_shapes(&path, self.stroke_color, self.fill_color, shapes);
        }
        push_polyline_vertices(&self.polylines, self.vertex_color, transform, shapes);
    }

    /// Samples are fixed when the item is built, independent of the visible x range.
    fn initialize(&mut self, _x_range: RangeInclusive<f64>) {}

    /// Borrow the scene-supplied plot label.
    fn name(&self) -> &str {
        &self.name
    }

    /// Use fill paint for the legend when enabled, otherwise use the stroke.
    fn color(&self) -> Color32 {
        if self.fill_color == Color32::TRANSPARENT {
            self.stroke_color
        } else {
            self.fill_color
        }
    }

    /// Ignore highlight requests for this custom-painted geometry.
    fn highlight(&mut self) {}

    /// Report the fixed unhighlighted state.
    fn highlighted(&self) -> bool {
        false
    }

    /// Disable the standard plot hover overlay for the sampled contours.
    fn allow_hover(&self) -> bool {
        false
    }

    /// Expose no generic plot geometry for cursor inspection.
    fn geometry(&self) -> PlotGeometry<'_> {
        PlotGeometry::None
    }

    /// Enclose the sampled path points for plot auto-ranging.
    fn bounds(&self) -> PlotBounds {
        draw_polylines_bounds(&self.polylines)
    }

    /// Borrow the common item metadata for plot bookkeeping.
    fn base(&self) -> &PlotItemBase {
        &self.base
    }

    /// Allow the plot to update the shared item metadata.
    fn base_mut(&mut self) -> &mut PlotItemBase {
        &mut self.base
    }
}

/// Build one screen-space path across all contours. Discard it if any required point overflows the
/// transform.
fn polylines_path(polylines: &[DrawPolyline], transform: &PlotTransform) -> Option<Path> {
    let mut builder = Path::builder();
    for polyline in polylines {
        append_polyline_path(polyline, transform, &mut builder)?;
    }
    Some(builder.build())
}

/// Append a subpath for two or more samples. A failed screen conversion invalidates the enclosing
/// builder.
fn append_polyline_path(
    polyline: &DrawPolyline,
    transform: &PlotTransform,
    builder: &mut lyon::path::Builder,
) -> Option<()> {
    if let [first, rest @ ..] = polyline.points.as_slice()
        && !rest.is_empty()
    {
        builder.begin(lyon_point(*first, transform)?);
        for point in rest {
            builder.line_to(lyon_point(*point, transform)?);
        }
        builder.end(polyline.closed);
    }
    Some(())
}

/// Tessellate enabled paint layers independently, appending a mesh for each successful fill or
/// 1.4-point stroke.
fn push_path_shapes(
    path: &Path,
    stroke_color: Color32,
    fill_color: Color32,
    shapes: &mut Vec<EguiShape>,
) {
    if fill_color != Color32::TRANSPARENT {
        let mut buffers: VertexBuffers<egui::epaint::Vertex, u32> = VertexBuffers::new();
        let mut tessellator = FillTessellator::new();
        if tessellator
            .tessellate_path(
                path.as_slice(),
                &FillOptions::DEFAULT,
                &mut BuffersBuilder::new(&mut buffers, VertexConstructor { color: fill_color }),
            )
            .is_ok()
        {
            shapes.push(EguiShape::mesh(Arc::new(egui::epaint::Mesh {
                vertices: buffers.vertices,
                indices: buffers.indices,
                texture_id: Default::default(),
            })));
        }
    }

    if stroke_color != Color32::TRANSPARENT {
        let mut buffers: VertexBuffers<egui::epaint::Vertex, u32> = VertexBuffers::new();
        let mut tessellator = StrokeTessellator::new();
        if tessellator
            .tessellate_path(
                path.as_slice(),
                &StrokeOptions::DEFAULT.with_line_width(1.4),
                &mut BuffersBuilder::new(
                    &mut buffers,
                    VertexConstructor {
                        color: stroke_color,
                    },
                ),
            )
            .is_ok()
        {
            shapes.push(EguiShape::mesh(Arc::new(egui::epaint::Mesh {
                vertices: buffers.vertices,
                indices: buffers.indices,
                texture_id: Default::default(),
            })));
        }
    }
}

/// Draw enabled handles whose transformed positions are finite, including controls outside the
/// sampled boundary.
fn push_polyline_vertices(
    polylines: &[DrawPolyline],
    vertex_color: Color32,
    transform: &PlotTransform,
    shapes: &mut Vec<EguiShape>,
) {
    if vertex_color == Color32::TRANSPARENT {
        return;
    }

    for polyline in polylines {
        for vertex in &polyline.vertices {
            let position = transform.position_from_point(&PlotPoint::new(vertex[0], vertex[1]));
            if !position.is_finite() {
                continue;
            }
            shapes.push(EguiShape::circle_filled(
                position,
                PLOT_VERTEX_RADIUS,
                vertex_color,
            ));
        }
    }
}

/// Transform a plot sample to a finite screen-space point representable by Lyon.
fn lyon_point(point: [f64; 2], transform: &PlotTransform) -> Option<lyon::math::Point> {
    let position = transform.position_from_point(&PlotPoint::new(point[0], point[1]));
    position
        .is_finite()
        .then(|| lyon::math::point(position.x, position.y))
}

/// Convert Lyon’s tessellated screen vertices into uniformly colored egui mesh vertices.
struct VertexConstructor {
    /// Color copied to each output vertex of this mesh.
    color: Color32,
}

impl lyon::tessellation::FillVertexConstructor<egui::epaint::Vertex> for VertexConstructor {
    /// Copy the tessellated position and assigned paint into a vertex with default texture
    /// coordinates.
    fn new_vertex(&mut self, vertex: lyon::tessellation::FillVertex) -> egui::epaint::Vertex {
        egui::epaint::Vertex {
            pos: egui::pos2(vertex.position().x, vertex.position().y),
            uv: Default::default(),
            color: self.color,
        }
    }
}

impl lyon::tessellation::StrokeVertexConstructor<egui::epaint::Vertex> for VertexConstructor {
    /// Copy the tessellated position and assigned paint into a vertex with default texture
    /// coordinates.
    fn new_vertex(&mut self, vertex: lyon::tessellation::StrokeVertex) -> egui::epaint::Vertex {
        egui::epaint::Vertex {
            pos: egui::pos2(vertex.position().x, vertex.position().y),
            uv: Default::default(),
            color: self.color,
        }
    }
}

/// Enclose all chord endpoints in plot coordinates. Return empty bounds when finite extrema are
/// unavailable.
fn draw_polylines_bounds(polylines: &[DrawPolyline]) -> PlotBounds {
    let mut min = [f64::INFINITY, f64::INFINITY];
    let mut max = [f64::NEG_INFINITY, f64::NEG_INFINITY];
    for polyline in polylines {
        for point in &polyline.points {
            min[0] = min[0].min(point[0]);
            min[1] = min[1].min(point[1]);
            max[0] = max[0].max(point[0]);
            max[1] = max[1].max(point[1]);
        }
    }

    if min[0].is_finite() && min[1].is_finite() && max[0].is_finite() && max[1].is_finite() {
        PlotBounds::from_min_max(min, max)
    } else {
        PlotBounds::NOTHING
    }
}

#[cfg(test)]
mod tests {
    //! Invalid authoring records and overflow at the plot-to-screen boundary.
    use super::*;
    use crate::geometry::{CurvePrimitive, Vertex};

    /// A sub-nanounit hole spans 128 screen points at this zoom. Both
    /// authoring formats must cut the same square out of the fill mesh.
    #[test]
    fn zoom_preserves_visible_holes_in_both_wire_formats() {
        let unit = 2.0_f64.powi(-31);
        let transform = PlotTransform::new(
            egui::Rect::from_min_size(egui::Pos2::ZERO, egui::Vec2::splat(256.0)),
            PlotBounds::from_min_max([0.0; 2], [4.0 * unit; 2]),
            [false, false],
        );
        let outer = Polyline::closed(&[
            (0.0, 0.0, 0.0),
            (4.0 * unit, 0.0, 0.0),
            (4.0 * unit, 4.0 * unit, 0.0),
            (0.0, 4.0 * unit, 0.0),
        ]);
        let legacy = Polyline::closed(&[
            (unit, unit, 0.0),
            (unit, 3.0 * unit, 0.0),
            (3.0 * unit, 3.0 * unit, 0.0),
            (3.0 * unit, unit, 0.0),
        ]);
        let explicit = Polyline::from_curve_data(
            legacy
                .legacy_segments()
                .into_iter()
                .map(|(start, end)| CurvePrimitive::Line { start, end })
                .collect(),
            true,
        );
        let expected = legacy
            .legacy_segments()
            .into_iter()
            .map(|(start, _)| [start.x, start.y])
            .chain([[unit, unit]])
            .collect::<Vec<_>>();
        for hole in [legacy, explicit] {
            let shape = Shape::from_marked_loops(vec![outer.clone(), hole.marked_hole()]);
            let item = ShapePlotItem::new("square frame", &shape).unwrap();
            let path = polylines_path(&item.polylines, &transform).unwrap();
            let mut meshes = Vec::new();
            push_path_shapes(&path, Color32::TRANSPARENT, Color32::WHITE, &mut meshes);
            let [EguiShape::Mesh(mesh)] = meshes.as_slice() else {
                panic!("expected a single fill mesh");
            };
            let mut area = 0.0;
            let (triangles, remainder) = mesh.indices.as_chunks::<3>();
            assert!(remainder.is_empty());
            for triangle in triangles {
                let [a, b, c] = triangle.map(|i| mesh.vertices[i as usize].pos);
                let ab = b - a;
                let ac = c - a;
                area += (ab.x * ac.y - ab.y * ac.x).abs() / 2.0;
            }
            assert_eq!(area, 256.0 * 256.0 - 128.0 * 128.0);
            assert_eq!(item.polylines[1].points, expected);
        }
    }

    /// A malformed Bézier control in a hole must never reach exact scalar conversion during drawing.
    #[test]
    fn malformed_hole_cannot_panic_during_shape_plotting() {
        let material = Polyline::closed(&[(0.0, 0.0, 0.0), (2.0, 0.0, 0.0), (0.0, 2.0, 0.0)]);
        let hole = Polyline::from_curve_data(
            vec![CurvePrimitive::QuadraticBezier {
                start: Vertex::new(0.0, 0.0, 0.0),
                control: Vertex::new(f64::NAN, 1.0, 0.0),
                end: Vertex::new(1.0, 0.0, 0.0),
            }],
            true,
        )
        .marked_hole();
        let shape = Shape::from_marked_loops(vec![material, hole]);
        assert!(ShapePlotItem::new("invalid hole", &shape).is_none());
    }

    /// Squaring the radius used to overflow on this finite semicircle.
    /// Check its direction, normalized radius and complete screen path.
    #[test]
    fn large_semicircle_reaches_the_screen_when_samples_fit() {
        let arc = Polyline::closed(&[(1e300, 0.0, 1.0), (-1e300, 0.0, 0.0)]);
        assert!(arc.validate_finite().is_ok());
        let item = PolylinePlotItem::new("semicircle", &arc).unwrap();
        let points = &item.polylines[0].points;
        assert_eq!(points.first(), Some(&[1e300, 0.0]));
        assert!(points.contains(&[-1e300, 0.0]));
        assert!(points.iter().any(|p| p[1] > 0.99e300));
        for &[x, y] in points {
            assert!(y >= 0.0);
            assert!(((x / 1e300).hypot(y / 1e300) - 1.0).abs() < 1e-14);
        }
        let transform = PlotTransform::new(
            egui::Rect::from_min_size(egui::Pos2::ZERO, egui::Vec2::splat(256.0)),
            PlotBounds::from_min_max([-1e300; 2], [1e300; 2]),
            [false, false],
        );
        assert!(polylines_path(&item.polylines, &transform).is_some());
    }

    /// With the same endpoints a bulge of 1e10 requires a sagitta
    /// of 1e310. Neither a finite prefix nor the other loops may render.
    #[test]
    fn overflowing_arc_samples_omit_the_plot_item() {
        let arc = Polyline::closed(&[(1e300, 0.0, 1e10), (-1e300, 0.0, 0.0)]);
        assert!(arc.validate_finite().is_ok());
        assert!(arc.plot_samples(SAMPLE_ANGLE_STEP).is_err());
        assert!(PolylinePlotItem::new("overflow", &arc).is_none());
        let material = Polyline::closed(&[(0., 0., 0.), (1., 0., 0.), (0., 1., 0.)]);
        let shape = Shape::from_marked_loops(vec![material, arc.marked_hole()]);
        assert!(ShapePlotItem::new("overflow in hole", &shape).is_none());
    }

    /// A finite model-space point can overflow the screen coordinate type after zooming.
    #[test]
    fn unrepresentable_screen_point_withholds_the_compound_path() {
        let transform = PlotTransform::new(
            egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(100.0, 100.0)),
            PlotBounds::from_min_max([0.0, 0.0], [1.0, 1.0]),
            [false, false],
        );
        let outer = Polyline::closed(&[(0.0, 0.0, 0.0), (2.0, 0.0, 0.0), (0.0, 2.0, 0.0)]);
        let mut loops = vec![DrawPolyline::from_polyline(&outer).unwrap()];
        assert!(polylines_path(&loops, &transform).is_some());
        loops.push(DrawPolyline {
            points: vec![[0.0, 0.0], [1e200, 1.0]],
            vertices: vec![],
            closed: true,
        });
        assert!(polylines_path(&loops, &transform).is_none());
    }
}
