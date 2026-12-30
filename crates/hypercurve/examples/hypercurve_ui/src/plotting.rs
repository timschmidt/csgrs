//! Sample editor geometry for screen rendering, handle picking and plot bounds.
//!
//! Fit all visible layers in one binary64 frame. Extreme scale differences
//! can underflow small coordinates, and distinct positions can coincide
//! on the binary32 screen. The mesh gives no exact membership guarantee.

use std::ops::RangeInclusive;
use std::sync::Arc;

use egui::{Color32, Shape as EguiShape};
use egui_plot::{
    PlotBounds, PlotGeometry, PlotItem, PlotItemBase, PlotPoint, PlotTransform, PlotUi,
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

/// Common origin and power-of-two scale for the editable plot layers.
/// Only display copies change. All axes, overlays and pointer edits in a
/// frame use the same factor.
#[derive(Clone, Copy, PartialEq)]
pub(crate) struct PlotScale {
    /// Center of each translated constant axis in the original model.
    origin: [f64; 2],
    /// Plot units per model unit. Always finite and strictly positive.
    factor: f64,
}

impl PlotScale {
    /// No change of units on ordinary scenes and fixed demo plots.
    pub(crate) const MODEL: Self = Self {
        origin: [0.; 2],
        factor: 1.,
    };

    /// Center a constant axis when a half-span of padding could vanish
    /// or its midpoint calculation could overflow. This keeps a unit line
    /// visible even at a constant abscissa of 10¹⁵⁰. For nonconstant
    /// axes, examine extrema before subtracting possibly opposite limits.
    fn for_bounds(bounds: PlotBounds) -> Self {
        if !bounds.is_finite() {
            return Self::MODEL;
        }
        let lo = bounds.min();
        let hi = bounds.max();
        let mut origin = [0.; 2];
        let mut magnitude = 0_f64;
        for i in 0..2 {
            if lo[i] == hi[i] && lo[i] != 0. {
                let span = hi[1 - i] - lo[1 - i];
                let padding = if span > 0. { span * 0.5 } else { 0.5 };
                if lo[i] + padding == lo[i]
                    || lo[i] - padding == lo[i]
                    || !padding.is_finite()
                    || !(lo[i] + hi[i]).is_finite()
                {
                    origin[i] = lo[i];
                    continue;
                }
            }
            magnitude = magnitude.max(lo[i].abs()).max(hi[i].abs());
        }
        // Leave room to grow by a factor of at least 2¹²⁰,
        // or lift the smallest subnormal clear of slope overflow.
        let factor = if magnitude > 2_f64.powi(900) {
            2_f64.powi(-128)
        } else if magnitude != 0. && magnitude < 2_f64.powi(-900) {
            2_f64.powi(1023)
        } else {
            1.
        };
        Self { origin, factor }
    }

    /// Map a model coordinate to the frame. Values on a very different
    /// scale from the visible samples can still round together or overflow.
    pub(crate) fn project(self, [x, y]: [f64; 2]) -> [f64; 2] {
        [
            (x - self.origin[0]) * self.factor,
            (y - self.origin[1]) * self.factor,
        ]
    }

    /// Apply the horizontal and vertical plot displacements to the authored position.
    /// Keep unmoved components verbatim, even when the frame lost precision.
    pub(crate) fn moved(self, position: [f64; 2], delta: [f64; 2]) -> [f64; 2] {
        let projected = self.project(position);
        std::array::from_fn(|i| {
            if delta[i] == 0. {
                position[i]
            } else {
                (projected[i] + delta[i]) / self.factor + self.origin[i]
            }
        })
    }

    /// Label ticks and hovered points in the model units used in the
    /// editor. Off-model margins can exceed the range of binary64.
    fn label(self, axis: usize, value: f64) -> String {
        let model = value / self.factor + self.origin[axis];
        if !model.is_finite() || (value != 0. && value / self.factor == 0.) {
            return "out of range".into();
        }
        if model != 0. && !(1e-5..1e7).contains(&model.abs()) {
            format!("{model:e}")
        } else {
            model.to_string()
        }
    }
}

/// Collect the visible layers before choosing units. A manual viewport
/// keeps its previous units until the plot returns to automatic bounds.
/// The callback receives the previous frame's scale for hit testing.
/// The returned transform uses plot units, while labels use model units.
pub(crate) fn show_editor<R>(
    ui: &mut egui::Ui,
    id: &'static str,
    draw: impl FnOnce(&mut PlotUi<'_>, &mut Layers, PlotScale) -> R,
) -> egui_plot::PlotResponse<R> {
    let key = ui.make_persistent_id(("editor plot units", id));
    let previous = ui
        .data_mut(|data| data.get_temp(key))
        .unwrap_or(PlotScale::MODEL);
    let units = std::cell::Cell::new(previous);
    let tick = |axis: usize, mark: egui_plot::GridMark| {
        let scale = units.get();
        if scale == PlotScale::MODEL && mark.value.abs() < 1e7 {
            let decimals = (-mark.step_size.log10().round()) as usize;
            egui::emath::format_with_decimals_in_range(mark.value, decimals..=decimals)
        } else {
            scale.label(axis, mark.value)
        }
    };
    egui_plot::Plot::new(id)
        .data_aspect(1.)
        .allow_drag(false)
        .x_axis_formatter(|mark, _| tick(0, mark))
        .y_axis_formatter(|mark, _| tick(1, mark))
        .label_formatter(|name, p| {
            format!(
                "{name}\nx = {}\ny = {}",
                units.get().label(0, p.x),
                units.get().label(1, p.y)
            )
        })
        .show(ui, |plot| {
            let mut layers = Layers::default();
            let result = draw(plot, &mut layers, previous);
            let scale = if plot.auto_bounds().all() {
                PlotScale::for_bounds(layers.bounds())
            } else {
                previous
            };
            units.set(scale);
            plot.ctx().data_mut(|data| data.insert_temp(key, scale));
            layers.submit(plot, scale);
            result
        })
}

/// Ordered paint requests for one frame, sampled in binary64 model space.
#[derive(Default)]
pub(crate) struct Layers {
    /// Each layer is a whole compound path or an independent set of markers.
    #[expect(
        clippy::vec_box,
        reason = "PlotUi::add_item takes ownership of each box"
    )]
    items: Vec<Box<Layer>>,
}

impl Layers {
    /// Sample one wire, omitting a malformed or nonfinite display.
    pub(crate) fn polyline(
        &mut self,
        name: impl Into<String>,
        wire: &Polyline,
        stroke: Color32,
        fill: Option<Color32>,
        handles: Option<Color32>,
    ) {
        self.paths(name, std::iter::once(wire), stroke, fill, handles);
    }

    /// Sample material and holes together. A malformed hole must suppress
    /// its entire layer so the fill cannot silently cover it.
    pub(crate) fn shape(
        &mut self,
        name: &str,
        shape: &Shape,
        stroke: Color32,
        fill: Option<Color32>,
        handles: Option<Color32>,
    ) {
        self.paths(
            name,
            shape.materials.iter().chain(&shape.holes),
            stroke,
            fill,
            handles,
        );
    }

    /// Preserve loop order for one even-odd fill. Only retain handle
    /// coordinates if this layer actually paints markers.
    fn paths<'a>(
        &mut self,
        name: impl Into<String>,
        wires: impl Iterator<Item = &'a Polyline>,
        stroke: Color32,
        fill: Option<Color32>,
        handles: Option<Color32>,
    ) {
        let handles = handles.unwrap_or(Color32::TRANSPARENT);
        let mut polylines = Vec::with_capacity(wires.size_hint().0);
        for wire in wires {
            let Some(path) = DrawPolyline::from_polyline(wire, handles != Color32::TRANSPARENT)
            else {
                return;
            };
            polylines.push(path);
        }
        let bounds = draw_polylines_bounds(&polylines);
        let fill = fill.unwrap_or(Color32::TRANSPARENT);
        self.items.push(Box::new(Layer {
            base: PlotItemBase::new(name.into()),
            bounds,
            content: Content::Paths {
                polylines,
                stroke,
                fill,
                handles,
            },
        }));
    }

    /// Keep finite members of an independent point overlay, with the
    /// usual egui hover information and markers at 1.5 times handle size.
    pub(crate) fn points(&mut self, name: &str, points: &[[f64; 2]], color: Color32) {
        let mut bounds = PlotBounds::NOTHING;
        let points: Vec<_> = points
            .iter()
            .copied()
            .filter(|p| p.iter().all(|v| v.is_finite()))
            .map(PlotPoint::from)
            .inspect(|p| bounds.extend_with(p))
            .collect();
        if !points.is_empty() {
            self.items.push(Box::new(Layer {
                base: PlotItemBase::new(name.into()),
                bounds,
                content: Content::Markers { points, color },
            }));
        }
    }

    /// Enclose all visible samples and overlays, excluding off-curve handles.
    fn bounds(&self) -> PlotBounds {
        let mut bounds = PlotBounds::NOTHING;
        for item in &self.items {
            bounds.merge(&item.bounds);
        }
        bounds
    }

    /// The fixed corner examples and generated stress corpus use ordinary
    /// model units shared with their labels and explicit fit rectangles.
    pub(crate) fn draw(self, plot: &mut PlotUi<'_>) {
        self.submit(plot, PlotScale::MODEL);
    }

    /// Publish every layer in order with one representable automatic
    /// viewport. Empty layers do not contribute to automatic bounds.
    fn submit(mut self, plot: &mut PlotUi<'_>, scale: PlotScale) {
        if scale != PlotScale::MODEL {
            for item in &mut self.items {
                item.rescale(scale);
            }
        }
        let bounds = self.bounds();
        if let Some(first) = self.items.first_mut()
            && bounds.is_finite()
        {
            first.bounds = fit_bounds(bounds);
        }
        for item in self.items {
            plot.add_item(item);
        }
    }
}

/// Widen collapsed axes when the ordinary padding would round away.
/// The relative floor protects the equal-aspect expansion even
/// when one axis is subnormal beside a much wider span. No samples
/// or model coordinates are changed by this viewport adjustment.
fn fit_bounds(bounds: PlotBounds) -> PlotBounds {
    let mut lo = bounds.min();
    let mut hi = bounds.max();
    let span = bounds.width().max(bounds.height());
    for i in 0..2 {
        let width = hi[i] - lo[i];
        let floor = span * f64::EPSILON;
        if width == 0. {
            let usual = if span == 0. { 0.5 } else { span * 0.5 };
            if lo[i] - usual == hi[i] + usual {
                lo[i] = lo[i].next_down();
                hi[i] = hi[i].next_up();
            }
        } else if width < floor {
            lo[i] -= floor;
            hi[i] += floor;
        }
    }
    PlotBounds::from_min_max(lo, hi)
}

/// Return the first polyline and flattened handle indices whose screen-space box contains the
/// pointer. The box includes the input device’s aim radius.
pub fn find_near_vertex(
    plot_ui: &PlotUi<'_>,
    scale: PlotScale,
    coord: egui::Pos2,
    polylines: &[Polyline],
) -> Option<(usize, usize)> {
    let hit_size = 2.0 * (plot_ui.ctx().input(|i| i.aim_radius()) + PLOT_VERTEX_RADIUS);
    for (pline_index, polyline) in polylines.iter().enumerate() {
        for (vertex_index, vertex) in polyline.handles().enumerate() {
            let screen =
                plot_ui.screen_from_plot(PlotPoint::from(scale.project([vertex.x, vertex.y])));
            if !screen.is_finite() {
                continue;
            }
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
    /// Handle centers when requested, independent of sampled chords.
    vertices: Vec<[f64; 2]>,
    /// Whether to close the last chord back to the first sample.
    closed: bool,
}

impl DrawPolyline {
    /// Reject invalid controls or nonfinite samples. Preserve nearby
    /// positions because they may be far apart on screen after zooming.
    fn from_polyline(polyline: &Polyline, with_handles: bool) -> Option<Self> {
        let points = polyline.plot_samples(SAMPLE_ANGLE_STEP).ok()?;
        Some(Self {
            points,
            vertices: if with_handles {
                polyline.handles().map(|v| [v.x, v.y]).collect()
            } else {
                Vec::new()
            },
            closed: polyline.is_closed(),
        })
    }
}

/// Plot metadata, automatic range and display copies for one paint layer.
struct Layer {
    /// Name, identity and hover state used by egui.
    base: PlotItemBase,
    /// Sample bounds in current units. The first layer also carries
    /// any padding required to fit the full frame.
    bounds: PlotBounds,
    /// Screen paths and overlays share a single plot coordinate system.
    content: Content,
}

/// Two kinds of geometry with different failure and picking semantics.
enum Content {
    /// One sampled path with any number of subpaths.
    Paths {
        /// Material loops followed by holes, or one open or closed wire.
        polylines: Vec<DrawPolyline>,
        /// Outline paint or transparent for no outline.
        stroke: Color32,
        /// Even-odd interior paint or transparent for no fill.
        fill: Color32,
        /// Marker paint or transparent for no handles.
        handles: Color32,
    },
    /// Independent positions which can each supply a hover label.
    Markers {
        /// Finite intersections in submission order.
        points: Vec<PlotPoint>,
        /// Paint shared by all markers in this overlay.
        color: Color32,
    },
}

impl Layer {
    /// Convert only sampled display copies. A marker outside the
    /// representable manual view cannot supply a position or hover label.
    fn rescale(&mut self, scale: PlotScale) {
        let convert = |point| scale.project(point);
        self.bounds =
            PlotBounds::from_min_max(convert(self.bounds.min()), convert(self.bounds.max()));
        match &mut self.content {
            Content::Paths { polylines, .. } => {
                for wire in polylines {
                    for point in wire.points.iter_mut().chain(&mut wire.vertices) {
                        *point = convert(*point);
                    }
                }
            }
            Content::Markers { points, .. } => points.retain_mut(|p| {
                [p.x, p.y] = convert([p.x, p.y]);
                p.x.is_finite() && p.y.is_finite()
            }),
        }
    }
}

impl PlotItem for Layer {
    /// Reject an entire compound path if any chord cannot reach the
    /// screen. Markers and handles can be drawn independently.
    fn shapes(&self, _ui: &egui::Ui, transform: &PlotTransform, shapes: &mut Vec<EguiShape>) {
        match &self.content {
            Content::Paths {
                polylines,
                stroke,
                fill,
                handles,
            } => {
                if let Some(path) = polylines_path(polylines, transform) {
                    push_path_shapes(&path, *stroke, *fill, shapes);
                }
                push_polyline_vertices(polylines, *handles, transform, shapes);
            }
            Content::Markers { points, color } => {
                let radius = 1.5
                    * PLOT_VERTEX_RADIUS
                    * if self.highlighted() {
                        std::f32::consts::SQRT_2
                    } else {
                        1.
                    };
                for point in points {
                    let pos = transform.position_from_point(point);
                    if pos.is_finite() {
                        shapes.push(EguiShape::circle_filled(pos, radius, *color));
                    }
                }
            }
        }
    }

    /// Sampling is independent of the visible x range.
    fn initialize(&mut self, _x_range: RangeInclusive<f64>) {}

    /// Prefer the fill color for a filled path in the legend.
    fn color(&self) -> Color32 {
        match &self.content {
            Content::Markers { color, .. } => *color,
            Content::Paths { stroke, fill, .. } => {
                if *fill == Color32::TRANSPARENT {
                    *stroke
                } else {
                    *fill
                }
            }
        }
    }

    /// Only independent points participate in egui's standard hover overlay.
    fn allow_hover(&self) -> bool {
        matches!(self.content, Content::Markers { .. })
    }

    /// Curves use separate handle picking. Give egui only intersection points.
    fn geometry(&self) -> PlotGeometry<'_> {
        match &self.content {
            Content::Markers { points, .. } => PlotGeometry::Points(points),
            Content::Paths { .. } => PlotGeometry::None,
        }
    }

    /// Include the padded viewport during automatic fitting.
    fn bounds(&self) -> PlotBounds {
        self.bounds
    }

    /// Borrow the layer identity and hover metadata.
    fn base(&self) -> &PlotItemBase {
        &self.base
    }

    /// Allow egui to highlight a selected overlay.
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
            let mut layers = Layers::default();
            layers.shape(
                "square frame",
                &shape,
                Color32::TRANSPARENT,
                Some(Color32::WHITE),
                None,
            );
            let Content::Paths { polylines, .. } = &layers.items[0].content else {
                panic!("missing paths")
            };
            let path = polylines_path(polylines, &transform).unwrap();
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
            assert_eq!(polylines[1].points, expected);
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
        let mut layers = Layers::default();
        layers.shape("invalid hole", &shape, Color32::WHITE, None, None);
        assert!(layers.items.is_empty());
    }

    /// Squaring the radius used to overflow on this finite semicircle.
    /// Check its direction, normalized radius and complete screen path.
    #[test]
    fn large_semicircle_reaches_the_screen_when_samples_fit() {
        let arc = Polyline::closed(&[(1e300, 0.0, 1.0), (-1e300, 0.0, 0.0)]);
        assert!(arc.validate_finite().is_ok());
        let mut layers = Layers::default();
        layers.polyline("semicircle", &arc, Color32::WHITE, None, None);
        let Content::Paths { polylines, .. } = &layers.items[0].content else {
            panic!("missing arc")
        };
        let points = &polylines[0].points;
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
        assert!(polylines_path(polylines, &transform).is_some());
    }

    /// With the same endpoints a bulge of 1e10 requires a sagitta
    /// of 1e310. Neither a finite prefix nor the other loops may render.
    #[test]
    fn overflowing_arc_samples_omit_the_plot_item() {
        let arc = Polyline::closed(&[(1e300, 0.0, 1e10), (-1e300, 0.0, 0.0)]);
        assert!(arc.validate_finite().is_ok());
        assert!(arc.plot_samples(SAMPLE_ANGLE_STEP).is_err());
        let mut layers = Layers::default();
        layers.polyline("overflow", &arc, Color32::WHITE, None, None);
        assert!(layers.items.is_empty());
        let material = Polyline::closed(&[(0., 0., 0.), (1., 0., 0.), (0., 1., 0.)]);
        let shape = Shape::from_marked_loops(vec![material, arc.marked_hole()]);
        let mut layers = Layers::default();
        layers.shape("overflow in hole", &shape, Color32::WHITE, None, None);
        assert!(layers.items.is_empty());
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
        let mut loops = vec![DrawPolyline::from_polyline(&outer, true).unwrap()];
        assert!(polylines_path(&loops, &transform).is_some());
        loops.push(DrawPolyline {
            points: vec![[0.0, 0.0], [1e200, 1.0]],
            vertices: vec![],
            closed: true,
        });
        assert!(polylines_path(&loops, &transform).is_none());
    }

    /// Auto-fit real plot items without a display server. Check the
    /// resulting transform instead of just the raw data extrema.
    fn fit_plot(mut draw: impl FnMut(&mut Layers)) -> (PlotTransform, PlotScale) {
        let ctx = egui::Context::default();
        let mut transform = None;
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::Vec2::splat(528.),
            )),
            ..Default::default()
        };
        let _ = ctx.run(input, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let plot = show_editor(ui, "fit", |_, layers, _| {
                    draw(layers);
                    PlotScale::for_bounds(layers.bounds())
                });
                transform = Some((plot.transform, plot.inner));
            });
        });
        transform.unwrap()
    }

    /// A one-unit vertical segment has no horizontal extent. Its
    /// ordinate span cannot pad an abscissa with much coarser spacing.
    #[test]
    fn auto_fit_translated_vertical_wire() {
        let x = 2.0_f64.powi(60);
        let mut wire = Polyline::new();
        wire.add(x, 0., 0.);
        wire.add(x, 1., 0.);
        wire.validate_editor_record(false).unwrap();
        let (transform, scale) =
            fit_plot(|ui| ui.polyline("line", &wire, Color32::WHITE, None, None));
        let [sx, sy] = transform.dpos_dvalue();
        assert!(sx.is_finite() && sy.is_finite());
        assert!(sy.abs() > transform.frame().height() as f64 * 0.75);
        for y in [0., 1.] {
            let pos = transform.position_from_point(&PlotPoint::from(scale.project([x, y])));
            assert!(transform.frame().contains(pos), "{pos:?}");
        }
    }

    /// A single retained intersection far from the origin needs a
    /// representable range even with no other plot items.
    #[test]
    fn auto_fit_isolated_marker() {
        let marker = [-1e150, 1e150];
        let (transform, scale) = fit_plot(|ui| ui.points("hit", &[marker], Color32::WHITE));
        let p = transform.position_from_point(&PlotPoint::from(scale.project(marker)));
        assert!(transform.frame().contains(p), "{p:?}");
    }

    /// Subnormal coordinate spans must not produce infinite slopes
    /// or prevent a triangle from spanning the viewport.
    #[test]
    fn auto_fit_subnormal_compound() {
        let unit = f64::from_bits(1);
        let wire = Polyline::closed(&[(0., 0., 0.), (unit, 0., 0.), (0., unit, 0.)]);
        let shape = Shape::from_marked_loops(vec![wire]);
        let (transform, scale) =
            fit_plot(|ui| ui.shape("tiny", &shape, Color32::WHITE, None, None));
        assert!(transform.dpos_dvalue().into_iter().all(f64::is_finite));
        let a = transform.position_from_point(&PlotPoint::from(scale.project([0., 0.])));
        let b = transform.position_from_point(&PlotPoint::from(scale.project([unit, unit])));
        assert!(a.distance(b) > transform.frame().width().min(transform.frame().height()));
        for vertex in shape.materials[0].handles() {
            let p = transform
                .position_from_point(&PlotPoint::from(scale.project([vertex.x, vertex.y])));
            assert!(transform.frame().contains(p), "{p:?}");
        }
    }

    /// Opposite extrema overflow a raw width. One scale must place
    /// the midpoint and both endpoints consistently across layers.
    #[test]
    fn auto_fit_opposite_limits_and_shared_marker() {
        let mut line = Polyline::new();
        line.add(f64::MIN, 0., 0.);
        line.add(f64::MAX, 0., 0.);
        let before = line.clone();
        let (transform, scale) = fit_plot(|layers| {
            layers.polyline("wide", &line, Color32::WHITE, None, Some(Color32::WHITE));
            layers.points("hits", &[[0., 0.], [f64::NAN, 1.]], Color32::RED);
            assert_eq!(layers.items.len(), 2);
            let hits = &layers.items[1];
            assert_eq!(hits.name(), "hits");
            assert!(hits.allow_hover());
            assert!(matches!(hits.geometry(),PlotGeometry::Points(points) if points.len()==1));
        });
        assert_eq!(line, before);
        assert!(transform.bounds().width().is_finite());
        let [left, center, right] = [f64::MIN, 0., f64::MAX].map(|x| {
            let p = scale.project([x, 0.]);
            assert_eq!(scale.label(0, p[0]).parse::<f64>().unwrap(), x);
            let screen = transform.position_from_point(&PlotPoint::from(p));
            assert!(transform.frame().contains(screen));
            screen
        });
        assert!(right.x - left.x > 0.75 * transform.frame().width());
        assert!((center.x - transform.frame().center().x).abs() < 0.01);
        assert_eq!(scale.label(0, f64::MAX), "out of range");
    }

    /// Tabs reuse the same panel allocation slot. Manual bounds must
    /// retain the tab's own coordinate system across intervening plots.
    #[test]
    fn auto_fit_preserves_per_plot_units() {
        let ctx = egui::Context::default();
        let run = |id: &'static str, x: f64| {
            let mut previous = None;
            let _ = ctx.run(egui::RawInput::default(), |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    show_editor(ui, id, |plot, layers, scale| {
                        previous = Some(scale);
                        layers.points("marker", &[[x, x]], Color32::WHITE);
                        plot.set_plot_bounds(PlotBounds::new_symmetrical(1.));
                    });
                });
            });
            previous.unwrap()
        };
        for x in [1e180, -1e180] {
            let id = if x > 0. { "a" } else { "b" };
            assert!(run(id, x) == PlotScale::MODEL);
        }
        for (id, x) in [("a", 1e180), ("b", -1e180)] {
            let scale = run(id, x);
            assert_eq!(scale.project([x, x]), [0., 0.]);
            assert_eq!(scale.label(0, 0.).parse::<f64>().unwrap(), x);
        }
    }

    /// A thin but nonconstant axis beside a unit span would overflow
    /// the aspect ratio. The viewport can grow without rewriting a sample.
    #[test]
    fn auto_fit_mixed_spans_keep_the_long_axis_visible() {
        let tiny = f64::from_bits(1);
        let points = [[0., 0.], [tiny, 1.]];
        let (transform, scale) = fit_plot(|layers| layers.points("mixed", &points, Color32::RED));
        assert!(scale == PlotScale::MODEL);
        assert_eq!(scale.project(points[1]), points[1]);
        let [sx, sy] = transform.dpos_dvalue();
        assert!(sx.is_finite() && sy.is_finite());
        assert!((sx / sy + 1.).abs() < 1e-5);
        assert!(sy.abs() > f64::from(transform.frame().height()) * 0.75);
    }
}
