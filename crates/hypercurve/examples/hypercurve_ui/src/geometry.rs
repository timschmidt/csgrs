//! Finite editor controls, exact curve conversion and sampled plotting geometry.
//! Retained paths and regions keep generated boundaries available to later kernel operations.

use std::ops::{Index, IndexMut};
use std::sync::Arc;

mod retained;
use retained::{RetainedPath, RetainedRegion, native_path_segments, path_from_segments};

use geo::{BooleanOps, BoundingRect, Buffer, Coord, LineString, MultiPolygon, Polygon};
use hypercurve::{
    BooleanOp as HBooleanOp, BulgeVertex2, CircularArc2, Classification, Contour2,
    ContourFragmentSet, ContourIntersection, ContourIntersectionSet, ContourOperand,
    ContourSplitMarkers, CubicBezier2, Curve2, CurveGeometry2, CurveIntersectionPairBlockerKind2,
    CurvePath2, CurvePreviewOptions, CurveRegion2, CurveRegionLoopRole, CurveString2, FillRule,
    LineSeg2, OffsetCap, OffsetCornerStyle2, Point2, QuadraticBezier2, RationalQuadraticBezier2,
    Real, Segment2, finite_display_scalar,
};
use i_overlay::core::{
    fill_rule::FillRule as GridFill,
    overlay::{ContourDirection, Overlay, ShapeType},
    overlay_rule::OverlayRule,
};
use i_overlay::i_float::{adapter::FloatPointAdapter, float::rect::FloatRect};
use i_overlay::i_shape::float::adapter::PathToFloat;
use serde::{Deserialize, Serialize};

/// Exact kernel point used at the UI projection boundary.
type HPoint = Point2;
/// Kernel scalar used to lift finite editor inputs.
type HReal = Real;
/// Native line-or-arc segment accepted by contour tools.
type HSegment = Segment2;
/// Closed kernel contour used by the native slicing tools.
type HContour = Contour2;
/// Componentwise threshold for preview sampling and Geo ring cleanup.
/// Direct plotting preserves distinct samples at arbitrary zoom.
const DISPLAY_COORD_EPS: f64 = 2e-5;
/// Minimum absolute binary64 area retained when importing a Geo display ring.
const MIN_DISPLAY_LOOP_AREA: f64 = 1e-6;

/// A bulge polyline vertex. `bulge` describes the outgoing segment.
///
/// These `f64` fields are UI/editor records and Geo display data only.
/// Geometry operations lift them into hyperreal-backed `hypercurve` values at
/// the operation boundary before asking the exact curve kernel for topology.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Vertex {
    /// Horizontal editor coordinate, lifted at its binary64 value.
    pub x: f64,
    /// Vertical editor coordinate, lifted at its binary64 value.
    pub y: f64,
    /// Tangent of one quarter of the signed sweep to the next bulge vertex. Zero gives a line.
    pub bulge: f64,
}

impl Vertex {
    /// Store editor coordinates and an outgoing bulge. Conversion validates finiteness.
    pub const fn new(x: f64, y: f64, bulge: f64) -> Self {
        Self { x, y, bulge }
    }

    /// Lift the position and outgoing bulge at their exact binary64
    /// values. Include the wire index if a component cannot be lifted.
    fn bulge_vertex(self, index: usize) -> Result<BulgeVertex2, String> {
        Ok(BulgeVertex2::new(
            Point2::new(
                real_checked(self.x, &format!("vertex {index} x"))?,
                real_checked(self.y, &format!("vertex {index} y"))?,
            ),
            real_checked(self.bulge, &format!("vertex {index} bulge"))?,
        ))
    }

    /// Report the index and component of a nonfinite vertex.
    fn validate_finite(self, index: usize) -> Result<(), String> {
        validate_finite(self.x, &format!("vertex {index} x"))?;
        validate_finite(self.y, &format!("vertex {index} y"))?;
        validate_finite(self.bulge, &format!("vertex {index} bulge"))
    }
}

/// One editable primitive in a serialized path. Coordinates and weights are
/// stored as binary64. A matching retained path carries the exact generated geometry.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum CurvePrimitive {
    /// Straight segment between ordered endpoints.
    Line {
        /// Endpoint at parameter zero.
        start: Vertex,
        /// Endpoint at parameter one.
        end: Vertex,
    },
    /// Signed circular arc specified by endpoints and outgoing bulge.
    CircularArc {
        /// Endpoint at parameter zero.
        start: Vertex,
        /// Endpoint at parameter one.
        end: Vertex,
        /// Tangent of a quarter of the signed sweep. A zero value authors a line.
        bulge: f64,
    },
    /// Polynomial quadratic with one interior control.
    QuadraticBezier {
        /// Endpoint at parameter zero.
        start: Vertex,
        /// Middle Bézier control point.
        control: Vertex,
        /// Endpoint at parameter one.
        end: Vertex,
    },
    /// Polynomial cubic with two interior controls.
    CubicBezier {
        /// Endpoint at parameter zero.
        start: Vertex,
        /// Interior control adjacent to the start.
        control1: Vertex,
        /// Interior control adjacent to the end.
        control2: Vertex,
        /// Endpoint at parameter one.
        end: Vertex,
    },
    /// Rational quadratic with three Euclidean controls and individual homogeneous weights.
    RationalQuadratic {
        /// Endpoint at parameter zero.
        start: Vertex,
        /// Middle Bézier control point.
        control: Vertex,
        /// Endpoint at parameter one.
        end: Vertex,
        /// Weight of the start control.
        start_weight: f64,
        /// Weight of the middle control.
        control_weight: f64,
        /// Weight of the end control.
        end_weight: f64,
    },
}

impl CurvePrimitive {
    /// Number of editable positions, including the two endpoints. Weights and arc bulge have no positional handle.
    fn handle_count(&self) -> usize {
        match self {
            Self::Line { .. } | Self::CircularArc { .. } => 2,
            Self::QuadraticBezier { .. } | Self::RationalQuadratic { .. } => 3,
            Self::CubicBezier { .. } => 4,
        }
    }

    /// Visit both endpoints and any interior controls in table order
    /// without allocating a temporary vector for each primitive.
    fn handles(&self) -> impl Iterator<Item = Vertex> {
        let (start, first, second, end) = match *self {
            Self::Line { start, end } | Self::CircularArc { start, end, .. } => {
                (start, None, None, end)
            }
            Self::QuadraticBezier {
                start,
                control,
                end,
            }
            | Self::RationalQuadratic {
                start,
                control,
                end,
                ..
            } => (start, Some(control), None, end),
            Self::CubicBezier {
                start,
                control1,
                control2,
                end,
            } => (start, Some(control1), Some(control2), end),
        };
        [Some(start), first, second, Some(end)]
            .into_iter()
            .flatten()
    }

    /// Replace the selected handle coordinates. An index beyond the primitive leaves it unchanged.
    fn set_handle(&mut self, index: usize, x: f64, y: f64) {
        let target = match self {
            Self::Line { start, end } | Self::CircularArc { start, end, .. } => match index {
                0 => Some(start),
                1 => Some(end),
                _ => None,
            },
            Self::QuadraticBezier {
                start,
                control,
                end,
            }
            | Self::RationalQuadratic {
                start,
                control,
                end,
                ..
            } => match index {
                0 => Some(start),
                1 => Some(control),
                2 => Some(end),
                _ => None,
            },
            Self::CubicBezier {
                start,
                control1,
                control2,
                end,
            } => match index {
                0 => Some(start),
                1 => Some(control1),
                2 => Some(control2),
                3 => Some(end),
                _ => None,
            },
        };
        if let Some(vertex) = target {
            vertex.x = x;
            vertex.y = y;
        }
    }

    /// Validate the stored handles and the scalar parameters specific to this primitive.
    fn validate_finite(&self, index: usize) -> Result<(), String> {
        for (handle_index, handle) in self.handles().enumerate() {
            handle.validate_finite(handle_index)?;
        }
        if let Self::CircularArc { bulge, .. } = self {
            validate_finite(*bulge, &format!("primitive {index} circular arc bulge"))?;
        }
        if let Self::RationalQuadratic {
            start_weight,
            control_weight,
            end_weight,
            ..
        } = self
        {
            for (label, weight) in [
                ("start", *start_weight),
                ("control", *control_weight),
                ("end", *end_weight),
            ] {
                validate_finite(weight, &format!("primitive {index} {label} weight"))?;
            }
        }
        Ok(())
    }

    /// Append finite samples, using the caller's coordinate tolerance at
    /// joins and between Bézier samples. Arcs use angular subdivision.
    /// Polynomial spans use fixed parameter steps. A rational span requires a finite unit chart.
    fn append_samples(
        &self,
        points: &mut Vec<[f64; 2]>,
        max_angle_step: f64,
        tolerance: f64,
    ) -> Result<(), String> {
        match *self {
            Self::Line { start, end } => {
                push_sample_point(points, [start.x, start.y], tolerance)?;
                push_sample_point(points, [end.x, end.y], tolerance)?;
            }
            Self::CircularArc { start, end, bulge } => {
                push_sample_point(points, [start.x, start.y], tolerance)?;
                append_segment_samples(
                    points,
                    Vertex::new(start.x, start.y, bulge),
                    end,
                    max_angle_step,
                );
            }
            Self::QuadraticBezier {
                start,
                control,
                end,
            } => {
                let curve = QuadraticBezier2::new(
                    point_from_vertex(start),
                    point_from_vertex(control),
                    point_from_vertex(end),
                );
                for vertex in sample_bezier_vertices(18, |t| {
                    curve.point_at(t).map_err(|error| error.to_string())
                })? {
                    push_sample_point(points, [vertex.x, vertex.y], tolerance)?;
                }
            }
            Self::CubicBezier {
                start,
                control1,
                control2,
                end,
            } => {
                let curve = CubicBezier2::new(
                    point_from_vertex(start),
                    point_from_vertex(control1),
                    point_from_vertex(control2),
                    point_from_vertex(end),
                );
                for vertex in sample_bezier_vertices(24, |t| {
                    curve.point_at(t).map_err(|error| error.to_string())
                })? {
                    push_sample_point(points, [vertex.x, vertex.y], tolerance)?;
                }
            }
            Self::RationalQuadratic {
                start,
                control,
                end,
                start_weight,
                control_weight,
                end_weight,
            } => {
                let curve = rational_quadratic_from_controls(
                    [start, control, end],
                    [start_weight, control_weight, end_weight],
                )?;
                if (start_weight.signum() != control_weight.signum()
                    || start_weight.signum() != end_weight.signum())
                    && let Classification::Uncertain(reason) = curve.certified_bounds()
                {
                    return Err(format!(
                        "rational quadratic has no certified finite display bound on [0, 1]: {reason:?}"
                    ));
                }
                for vertex in sample_bezier_vertices(24, |t| {
                    curve.point_at(t).map_err(|error| error.to_string())
                })? {
                    push_sample_point(points, [vertex.x, vertex.y], tolerance)?;
                }
            }
        }
        Ok(())
    }

    /// Reverse traversal, exchanging endpoint weights and cubic controls or negating arc bulge as applicable.
    fn reversed(self) -> Self {
        match self {
            Self::Line { start, end } => Self::Line {
                start: end,
                end: start,
            },
            Self::CircularArc { start, end, bulge } => Self::CircularArc {
                start: end,
                end: start,
                bulge: -bulge,
            },
            Self::QuadraticBezier {
                start,
                control,
                end,
            } => Self::QuadraticBezier {
                start: end,
                control,
                end: start,
            },
            Self::CubicBezier {
                start,
                control1,
                control2,
                end,
            } => Self::CubicBezier {
                start: end,
                control1: control2,
                control2: control1,
                end: start,
            },
            Self::RationalQuadratic {
                start,
                control,
                end,
                start_weight,
                control_weight,
                end_weight,
            } => Self::RationalQuadratic {
                start: end,
                control,
                end: start,
                start_weight: end_weight,
                control_weight,
                end_weight: start_weight,
            },
        }
    }

    /// Build the native curve from validated finite handle coordinates and the original scalar parameters.
    fn to_curve(&self) -> Result<Curve2, String> {
        match *self {
            Self::Line { start, end } => {
                LineSeg2::try_new(point_from_vertex(start), point_from_vertex(end))
                    .and_then(Curve2::try_from)
                    .map_err(|error| error.to_string())
            }
            Self::CircularArc { start, end, bulge } => {
                let bulge = real_checked(bulge, "circular arc bulge")?;
                if bulge == Real::zero() {
                    return LineSeg2::try_new(point_from_vertex(start), point_from_vertex(end))
                        .and_then(Curve2::try_from)
                        .map_err(|error| error.to_string());
                }
                CircularArc2::from_bulge(point_from_vertex(start), point_from_vertex(end), bulge)
                    .and_then(Curve2::try_from)
                    .map_err(|error| error.to_string())
            }
            Self::QuadraticBezier {
                start,
                control,
                end,
            } => Curve2::try_from(QuadraticBezier2::new(
                point_from_vertex(start),
                point_from_vertex(control),
                point_from_vertex(end),
            ))
            .map_err(|error| error.to_string()),
            Self::CubicBezier {
                start,
                control1,
                control2,
                end,
            } => Curve2::try_from(CubicBezier2::new(
                point_from_vertex(start),
                point_from_vertex(control1),
                point_from_vertex(control2),
                point_from_vertex(end),
            ))
            .map_err(|error| error.to_string()),
            Self::RationalQuadratic {
                start,
                control,
                end,
                start_weight,
                control_weight,
                end_weight,
            } => rational_quadratic_from_controls(
                [start, control, end],
                [start_weight, control_weight, end_weight],
            )
            .and_then(|curve| Curve2::try_from(curve).map_err(|error| error.to_string())),
        }
    }

    /// Project authored controls or a proved native segment image for editing.
    /// The containing wire retains the source chart. A failed native-image proof
    /// keeps its typed diagnostic so the caller can distinguish resource refusal.
    /// Display conversion errors identify the source family and retain the
    /// interruption or range failure. Rational weights share a scale when
    /// necessary and must preserve a finite chart on the whole unit interval.
    /// A full circle appends two semicircles with the exact antipode
    /// projected once. A caller discards the buffer on any failure.
    fn append_curve(out: &mut Vec<Self>, curve: &Curve2) -> hypercurve::ExactCurveResult<()> {
        let invalid = |cause| hypercurve::ExactCurveError::Invalid {
            operation: hypercurve::CurveOperation2::Evaluation,
            family: Some(curve.family()),
            cause,
        };
        let vertex = |point: &Point2| vertex_from_point(point).map_err(invalid);
        let line_controls = |line: &LineSeg2| {
            Ok(Self::Line {
                start: vertex(line.start())?,
                end: vertex(line.end())?,
            })
        };
        let mut arc_controls = |arc: &CircularArc2| {
            let start = vertex(arc.start())?;
            let end = vertex(arc.end())?;
            let (bulge, seam) = arc_bulge_and_seam(arc, start, end)?;
            if let Some(seam) = seam {
                out.push(Self::CircularArc {
                    start,
                    end: seam,
                    bulge,
                });
            }
            Ok(Self::CircularArc {
                start: seam.unwrap_or(start),
                end,
                bulge,
            })
        };
        let controls: hypercurve::ExactCurveResult<Self> = match curve.geometry() {
            Some(CurveGeometry2::Line(line)) => line_controls(line),
            Some(CurveGeometry2::CircularArc(arc)) => arc_controls(arc),
            Some(CurveGeometry2::QuadraticBezier(curve)) => {
                let [start, control, end] = curve.control_points();
                Ok(Self::QuadraticBezier {
                    start: vertex(start)?,
                    control: vertex(control)?,
                    end: vertex(end)?,
                })
            }
            Some(CurveGeometry2::CubicBezier(curve)) => {
                let [start, control1, control2, end] = curve.control_points();
                Ok(Self::CubicBezier {
                    start: vertex(start)?,
                    control1: vertex(control1)?,
                    control2: vertex(control2)?,
                    end: vertex(end)?,
                })
            }
            Some(CurveGeometry2::RationalQuadraticBezier(curve)) => {
                let [start, control, end] = curve.control_points();
                let start = vertex(start)?;
                let control = vertex(control)?;
                let end = vertex(end)?;
                let [start_weight, control_weight, end_weight] = curve.finite_display_weights()?;
                Ok(Self::RationalQuadratic {
                    start,
                    control,
                    end,
                    start_weight,
                    control_weight,
                    end_weight,
                })
            }
            _ => match curve.native_segment()?.segment() {
                Segment2::Line(line) => line_controls(line),
                Segment2::Arc(arc) => arc_controls(arc),
            },
        };
        out.push(controls?);
        Ok(())
    }
}

/// Construct the same weighted span for exact import and plotting. The caller
/// validates Cartesian controls. Invalid weights propagate from the scalar or curve constructor.
fn rational_quadratic_from_controls(
    [start, control, end]: [Vertex; 3],
    [start_weight, control_weight, end_weight]: [f64; 3],
) -> Result<RationalQuadraticBezier2, String> {
    RationalQuadraticBezier2::try_new(
        point_from_vertex(start),
        point_from_vertex(control),
        point_from_vertex(end),
        real_checked(start_weight, "rational quadratic start weight")?,
        real_checked(control_weight, "rational quadratic control weight")?,
        real_checked(end_weight, "rational quadratic end weight")?,
    )
    .map_err(|error| error.to_string())
}

/// Append a finite sample if either coordinate differs by more than the
/// chosen tolerance. Zero removes only repeated positions.
fn push_sample_point(
    points: &mut Vec<[f64; 2]>,
    point: [f64; 2],
    tolerance: f64,
) -> Result<(), String> {
    validate_finite(point[0], "sample x")?;
    validate_finite(point[1], "sample y")?;
    if points.last().is_none_or(|last| {
        (last[0] - point[0]).abs() > tolerance || (last[1] - point[1]).abs() > tolerance
    }) {
        points.push(point);
    }
    Ok(())
}

/// Compare both finite editor coordinates for joint dragging, independently of the outgoing bulge.
fn same_vertex_position(first: Vertex, second: Vertex) -> bool {
    first.x == second.x && first.y == second.y
}

/// Lift the binary coordinates of a prevalidated handle into the exact scalar domain.
fn point_from_vertex(vertex: Vertex) -> Point2 {
    Point2::new(
        real_checked(vertex.x, "curve handle x").expect("finite curve handle x"),
        real_checked(vertex.y, "curve handle y").expect("finite curve handle y"),
    )
}

/// Editable finite control records with an optional retained exact path.
///
/// Unedited generated previews reuse their exact path. Changing the control
/// records authors new geometry. Serialization exports the finite editor state. The
/// retained exact sources remain in memory.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Polyline {
    /// Explicit primitives in traversal order. A populated list takes precedence over legacy vertices.
    pub curve_data: Vec<CurvePrimitive>,
    /// Legacy bulge vertices or sampled display points in traversal order.
    pub vertex_data: Vec<Vertex>,
    /// Join the last bulge vertex to the first when authoring a closed contour.
    pub is_closed: bool,
    /// Hole marker used when grouping editor loops into a shape.
    pub is_hole: bool,
    /// Snapshot linking this in-memory display to its exact path or its display-only marker.
    #[serde(skip)]
    retained: Option<Arc<RetainedPath>>,
}

impl Polyline {
    /// Start an open wire with no vertices, controls or retained source.
    pub const fn new() -> Self {
        Self {
            curve_data: Vec::new(),
            vertex_data: Vec::new(),
            is_closed: false,
            is_hole: false,
            retained: None,
        }
    }

    /// Store ordered primitive controls and the supplied closure flag for later validation.
    pub fn from_curve_data(curve_data: Vec<CurvePrimitive>, is_closed: bool) -> Self {
        Self {
            curve_data,
            vertex_data: Vec::new(),
            is_closed,
            is_hole: false,
            retained: None,
        }
    }

    /// Mark this loop for the hole bin without altering its traversal.
    pub fn marked_hole(mut self) -> Self {
        self.is_hole = true;
        self
    }

    /// Build a closed legacy bulge loop from binary64 fixture triples.
    #[cfg(test)]
    pub fn closed(vertices: &[(f64, f64, f64)]) -> Self {
        Self {
            curve_data: Vec::new(),
            vertex_data: vertices
                .iter()
                .map(|&(x, y, bulge)| Vertex::new(x, y, bulge))
                .collect(),
            is_closed: true,
            is_hole: false,
            retained: None,
        }
    }

    /// Append one outgoing bulge vertex when using the legacy vertex representation.
    pub fn add(&mut self, x: f64, y: f64, bulge: f64) {
        if self.curve_data.is_empty() {
            self.vertex_data.push(Vertex::new(x, y, bulge));
        }
    }

    /// Remove an existing legacy vertex by index. Explicit primitive handles use their own edit path.
    pub fn remove(&mut self, index: usize) {
        if self.curve_data.is_empty() && index < self.vertex_data.len() {
            self.vertex_data.remove(index);
        }
    }

    /// Look up a bulge vertex or a flattened primitive handle in traversal order.
    pub fn handle(&self, index: usize) -> Option<Vertex> {
        if self.curve_data.is_empty() {
            self.vertex_data.get(index).copied()
        } else {
            let (span, local) = self.locate_handle(index)?;
            self.curve_data[span].handles().nth(local)
        }
    }

    /// Resolve a flattened table row to its explicit span and local handle.
    /// Repeated copies of a joint retain their own indices.
    fn locate_handle(&self, mut index: usize) -> Option<(usize, usize)> {
        for (span, primitive) in self.curve_data.iter().enumerate() {
            let count = primitive.handle_count();
            if index < count {
                return Some((span, index));
            }
            index -= count;
        }
        None
    }

    /// Return the preceding and following indices in a nonempty wire.
    /// Only a closed wire wraps across the seam.
    fn neighbors(&self, index: usize, count: usize) -> [Option<usize>; 2] {
        let previous = index
            .checked_sub(1)
            .or_else(|| self.is_closed.then_some(count - 1));
        let next = if index + 1 < count {
            Some(index + 1)
        } else {
            self.is_closed.then_some(0)
        };
        [previous, next]
    }

    /// Stage the selected control and at most one neighboring endpoint.
    /// Require the original joint to match. Other visits to a crossing,
    /// equal interior controls and the ends of an open path are independent.
    /// Both ends of a single closed span share one replacement.
    fn primitive_edits(
        &self,
        index: usize,
        x: f64,
        y: f64,
    ) -> [Option<(usize, CurvePrimitive)>; 2] {
        let Some((span, local)) = self.locate_handle(index) else {
            return [None, None];
        };
        let curves = &self.curve_data;
        let mut edited = curves[span].clone();
        let [previous, next] = self.neighbors(span, curves.len());
        let adjacent = if local == 0 {
            previous.map(|i| (i, curves[i].handle_count() - 1))
        } else if local + 1 == edited.handle_count() {
            next.map(|i| (i, 0))
        } else {
            None
        };
        let mut other = None;
        if let Some((i, j)) = adjacent
            && let Some(a) = curves[span].handles().nth(local)
            && let Some(b) = curves[i].handles().nth(j)
            && same_vertex_position(a, b)
        {
            if span == i {
                edited.set_handle(j, x, y);
            } else {
                let mut neighbor = curves[i].clone();
                neighbor.set_handle(j, x, y);
                other = Some((i, neighbor));
            }
        }
        edited.set_handle(local, x, y);
        [Some((span, edited)), other]
    }

    /// Edit a table draft. Preserve each outgoing bulge and propagate
    /// only across the incident joint. Ignore an absent row. Drafts may
    /// be incomplete until Apply validates the entire wire.
    pub fn set_handle(&mut self, index: usize, x: f64, y: f64) {
        if self.curve_data.is_empty() {
            if let Some(vertex) = self.vertex_data.get_mut(index) {
                vertex.x = x;
                vertex.y = y;
            }
        } else {
            for (i, curve) in self.primitive_edits(index, x, y).into_iter().flatten() {
                self.curve_data[i] = curve;
            }
        }
    }

    /// Move a handle on an admitted live wire. Reject nonfinite positions,
    /// stale indices or failed incident constructions before writing either
    /// side of a joint. Weights and the remaining spans are unchanged, so
    /// existing denominator and connectivity checks still apply. This
    /// does not guarantee simple geometry or a successful next operation.
    pub fn drag_handle(&mut self, index: usize, x: f64, y: f64) -> Result<(), String> {
        validate_finite(x, "dragged x")?;
        validate_finite(y, "dragged y")?;
        if self.curve_data.is_empty() {
            let vertices = &self.vertex_data;
            let old = vertices.get(index).ok_or("missing drag vertex")?;
            let vertex = Vertex::new(x, y, old.bulge);
            let moved = vertex.bulge_vertex(index)?;
            let [previous, next] = self.neighbors(index, vertices.len());
            if let Some(i) = previous {
                vertices[i]
                    .bulge_vertex(i)?
                    .segment_to(&moved)
                    .map_err(|e| e.to_string())?;
            }
            if let Some(i) = next {
                moved
                    .segment_to(&vertices[i].bulge_vertex(i)?)
                    .map_err(|e| e.to_string())?;
            }
            self.vertex_data[index] = vertex;
        } else {
            let edits = self.primitive_edits(index, x, y);
            if edits[0].is_none() {
                return Err("missing drag handle".into());
            }
            for (i, curve) in edits.iter().flatten() {
                curve.validate_finite(*i)?;
                curve
                    .to_curve()
                    .map_err(|error| format!("curve primitive {i}: {error}"))?;
            }
            for (i, curve) in edits.into_iter().flatten() {
                self.curve_data[i] = curve;
            }
        }
        Ok(())
    }

    /// Return the stored request for a closing edge.
    pub const fn is_closed(&self) -> bool {
        self.is_closed
    }

    /// Borrow legacy bulge vertices in either direction. Explicit primitive handles live separately.
    pub fn iter_vertexes(&self) -> impl DoubleEndedIterator<Item = &Vertex> {
        self.vertex_data.iter()
    }

    /// Count exposed positions without allocating the flattened table.
    /// A joint shared by adjacent primitives occupies two handle slots.
    pub fn handle_count(&self) -> usize {
        if self.curve_data.is_empty() {
            self.vertex_data.len()
        } else {
            self.curve_data
                .iter()
                .map(CurvePrimitive::handle_count)
                .sum()
        }
    }

    /// Visit bulge vertices or flattened primitive handles in table
    /// order. Repeated joints appear twice, once per incident primitive.
    pub fn handles(&self) -> impl Iterator<Item = Vertex> + '_ {
        let vertices = if self.curve_data.is_empty() {
            self.vertex_data.as_slice()
        } else {
            &[]
        };
        vertices
            .iter()
            .copied()
            .chain(self.curve_data.iter().flat_map(CurvePrimitive::handles))
    }

    /// Pair consecutive bulge vertices and add the last-to-first edge for a closed loop with at least two vertices.
    pub fn legacy_segments(&self) -> Vec<(Vertex, Vertex)> {
        let mut segments: Vec<_> = self
            .vertex_data
            .windows(2)
            .map(|pair| (pair[0], pair[1]))
            .collect();
        if self.is_closed && self.vertex_data.len() > 1 {
            segments.push((
                self.vertex_data[self.vertex_data.len() - 1],
                self.vertex_data[0],
            ));
        }
        segments
    }

    /// Sample the preview wire with the coordinate tolerance used by the
    /// Geo adapter on explicit primitives. Preserve legacy bulge samples.
    pub fn sample_points(&self, max_angle_step: f64) -> Result<Vec<[f64; 2]>, String> {
        self.sample_chords(max_angle_step, DISPLAY_COORD_EPS)
    }

    /// Sample for direct plotting without imposing a minimum feature size
    /// in model coordinates. Keep every distinct adjacent binary64 sample.
    pub(super) fn plot_samples(&self, max_angle_step: f64) -> Result<Vec<[f64; 2]>, String> {
        let mut points = self.sample_chords(max_angle_step, 0.0)?;
        if self.curve_data.is_empty() {
            points.dedup();
        }
        Ok(points)
    }

    /// Generate binary64 chords from finite editor controls. Reject a failed
    /// span or nonfinite sample before returning any part of the wire.
    fn sample_chords(&self, max_angle_step: f64, tolerance: f64) -> Result<Vec<[f64; 2]>, String> {
        self.validate_finite()?;
        validate_finite(max_angle_step, "display angle step")?;
        let mut points = Vec::new();
        if self.curve_data.is_empty() {
            for (start, end) in self.legacy_segments() {
                if points.is_empty() {
                    points.push([start.x, start.y]);
                }
                append_segment_samples(&mut points, start, end, max_angle_step);
            }
        } else {
            for (index, primitive) in self.curve_data.iter().enumerate() {
                primitive
                    .append_samples(&mut points, max_angle_step, tolerance)
                    .map_err(|error| format!("curve primitive {index}: {error}"))?;
            }
            points.dedup_by(|a, b| {
                (a[0] - b[0]).abs() <= tolerance && (a[1] - b[1]).abs() <= tolerance
            });
        }
        if !points.iter().flatten().all(|value| value.is_finite()) {
            return Err("display sample exceeds finite coordinates".into());
        }
        Ok(points)
    }

    /// Estimate signed area from the Geo preview samples in a local coordinate frame.
    /// Open paths and paths with fewer than two handles give zero. Sampling failures
    /// and nonfinite sums return an error. Near degeneracy, rounding can affect the sign.
    pub fn signed_area_estimate(&self) -> Result<f64, String> {
        if !self.is_closed || self.handle_count() < 2 {
            return Ok(0.0);
        }

        let points = self.sample_points(SAMPLE_ANGLE_STEP_FOR_GEO)?;
        let area = sampled_signed_area(&points);
        validate_finite(area, "sampled signed area")?;
        Ok(area)
    }

    /// Treat a nonnegative sampled area as counterclockwise for display, including zero-area projections.
    pub fn is_counter_clockwise(&self) -> Result<bool, String> {
        Ok(self.signed_area_estimate()? >= 0.0)
    }

    /// Validate that all editable UI coordinates are finite primitive floats.
    ///
    /// The UI stores `f64` values because egui, plotting, and Geo interop are
    /// primitive-float boundaries. Before any topology operation, those values
    /// must lift cleanly into hyperreal-backed Real values; non-finite values are
    /// reported as ordinary UI errors instead of reaching exact kernels.
    pub fn validate_finite(&self) -> Result<(), String> {
        for (index, vertex) in self.vertex_data.iter().copied().enumerate() {
            vertex.validate_finite(index)?;
        }
        for (index, primitive) in self.curve_data.iter().enumerate() {
            primitive
                .validate_finite(index)
                .map_err(|error| format!("curve primitive {index}: {error}"))?;
        }
        Ok(())
    }

    /// Imports a connected native wire. Closed records include the closing edge.
    /// A higher-order support requires the general path interface.
    pub fn to_curve_string(&self) -> Result<CurveString2, String> {
        if self.is_closed {
            return self
                .to_contour()
                .map(|contour| contour.curve_string().clone());
        }
        if let Some(segments) = self.native_path_segments()? {
            return CurveString2::try_new(segments).map_err(|error| error.to_string());
        }
        self.open_bulge_string()
    }

    /// Import consecutive bulge vertices without adding a closing edge.
    fn open_bulge_string(&self) -> Result<CurveString2, String> {
        CurveString2::from_bulge_vertices(&self.hyper_vertices()?)
            .map_err(|error| error.to_string())
    }

    /// Requires a closed chain of exact lines and circular arcs. Bulge records
    /// close cyclically using the outgoing bulge on the last vertex.
    pub fn to_contour(&self) -> Result<HContour, String> {
        if !self.is_closed {
            return Err("polyline must be closed".into());
        }
        if let Some(segments) = self.native_path_segments()? {
            return Contour2::try_new(segments).map_err(|error| error.to_string());
        }
        self.bulge_contour()
    }

    /// Import the cyclic chain, including the final outgoing bulge.
    fn bulge_contour(&self) -> Result<HContour, String> {
        Contour2::from_bulge_vertices_with_fill_rule(&self.hyper_vertices()?, FillRule::NonZero)
            .map_err(|error| error.to_string())
    }

    /// Prefer the retained source. With fresh controls, validate and build each
    /// primitive exactly. The caller imports legacy bulge vertices on `None`.
    fn native_path_segments(&self) -> Result<Option<Vec<Segment2>>, String> {
        if let Some(path) = self.retained_path()? {
            return native_path_segments(path).map(Some);
        }
        if self.curve_data.is_empty() {
            return Ok(None);
        }
        native_path_segments(&self.to_curve_path()?).map(Some)
    }

    /// Validates the finite editor records and recovers the selected exact path.
    /// Newly authored bulge vertices form an open or closed chain according to
    /// the editor flag. A projection lacking an exact source cannot supply a path.
    pub fn to_curve_path(&self) -> Result<CurvePath2, String> {
        self.validate_finite()?;
        if let Some(path) = self.retained_path()? {
            return Ok(path.clone());
        }
        if self.curve_data.is_empty() {
            return path_from_segments(self.to_curve_string()?.segments());
        }
        self.primitive_path()
    }

    /// Import a nonempty list of finite primitives in order and check
    /// each internal join. An open path is still a valid kernel path.
    fn primitive_path(&self) -> Result<CurvePath2, String> {
        let curves = self
            .curve_data
            .iter()
            .enumerate()
            .map(|(index, primitive)| {
                primitive
                    .to_curve()
                    .map_err(|error| format!("curve primitive {index}: {error}"))
            })
            .collect::<Result<Vec<_>, _>>()?;
        CurvePath2::try_new(curves).map_err(|error| error.to_string())
    }

    /// Prove the seam before omitting an endpoint or accepting a closed record.
    /// Distinct exact endpoints can project to the same screen coordinates.
    fn validate_closed_seam(path: &CurvePath2) -> Result<(), String> {
        if !path
            .end()
            .coincides_with(&path.start())
            .map_err(|error| error.to_string())?
        {
            return Err("closed wire has distinct start and end points".into());
        }
        Ok(())
    }

    /// Validate the controls that a fresh editor would receive, even
    /// when an in-memory snapshot could answer exact queries. Check
    /// joins, each claimed seam and the whole rational parameter chart.
    /// This proves neither simplicity nor finite screen coordinates.
    pub fn validate_editor_record(&self, require_closed: bool) -> Result<(), String> {
        self.validate_finite()?;
        if require_closed && !self.is_closed {
            return Err("expected a closed wire".into());
        }
        if self.curve_data.is_empty() {
            if self.is_closed {
                self.bulge_contour()?;
            } else {
                self.open_bulge_string()?;
            }
            return Ok(());
        }
        let path = self.primitive_path()?;
        if self.is_closed {
            Self::validate_closed_seam(&path)?;
        }
        for (index, curve) in path.curves().iter().enumerate() {
            if let Some(CurveGeometry2::RationalQuadraticBezier(span)) = curve.geometry() {
                span.finite_display_weights()
                    .map_err(|error| format!("curve primitive {index}: {error}"))?;
            }
        }
        Ok(())
    }

    /// Return the first loop of the display offset, if any, for the rendering fixtures.
    #[cfg(test)]
    pub fn offset_for_display(&self, distance: f64) -> Result<Option<Self>, String> {
        Ok(self.offsets_for_display(distance)?.into_iter().next())
    }

    /// Flatten one display generation for the individual-loop geometry fixtures.
    #[cfg(test)]
    fn offsets_for_display(&self, distance: f64) -> Result<Vec<Self>, String> {
        Ok(self
            .display_offsets(distance, 1)?
            .into_iter()
            .flat_map(Shape::into_polylines)
            .collect())
    }

    /// Apply a traversal-left offset repeatedly to the whole preceding region. Choose
    /// the filled distance once from the original loop. Keep Geo polygon ownership
    /// through splits, merges and holes. Chord cleanup affects only the plotted shapes.
    /// A closed source with no drawable polygon uses the exact region path.
    pub fn display_offsets(&self, distance: f64, count: usize) -> Result<Vec<Shape>, String> {
        if count == 0 {
            return Ok(Vec::new());
        }
        self.validate_finite()?;
        validate_finite(distance, "offset distance")?;
        if self.is_closed
            && let Some(polygon) = polyline_to_geo_polygon(self)?
        {
            let ccw = sampled_signed_area(&polygon.exterior().0) >= 0.0;
            overlay_adapter(std::iter::once(&polygon), 0.0)?;
            let region = polygon.union(&MultiPolygon(Vec::new()));
            return buffered_displays(region, if ccw { -distance } else { distance }, count);
        }

        let (mut region, distance) = self.left_offset_operand(distance)?;
        let mut displays = Vec::new();
        for _ in 0..count {
            region = region
                .offset(distance.clone(), &OffsetCornerStyle2::Round)
                .map_err(|error| error.to_string())?;
            displays.push(required_region_display(Shape::from_curve_region(&region)?)?);
            if region.is_empty() {
                break;
            }
        }
        Ok(displays)
    }

    /// Project the whole exact round offset of a closed loop, keeping all hole assignments.
    pub fn hypercurve_offset(&self, distance: f64) -> Result<Shape, String> {
        required_region_display(Shape::from_curve_region(
            &self.left_offset_region(distance)?,
        )?)
    }

    /// Offset the admitted filled set by the signed distance determined by its source wire.
    fn left_offset_region(&self, distance: f64) -> Result<CurveRegion2, String> {
        let (source, distance) = self.left_offset_operand(distance)?;
        source
            .offset(distance, &OffsetCornerStyle2::Round)
            .map_err(|error| error.to_string())
    }

    /// Admit the original exact loop and convert traversal-left distance to outward
    /// distance. A zero offset needs no orientation decision.
    fn left_offset_operand(&self, distance: f64) -> Result<(CurveRegion2, Real), String> {
        if !self.is_closed {
            return Err(
                "filled-region offset requires a closed shape; use Outline for an open path".into(),
            );
        }
        let path = self.to_curve_path()?;
        let mut filled_distance = real_checked(distance, "offset distance")?;
        if distance != 0.0
            && retained::loop_is_counterclockwise(Some(&path), || {
                path.boundary_loop()?.signed_area()
            })?
            .ok_or_else(|| "the source loop orientation is unresolved".to_owned())?
        {
            filled_distance = -filled_distance;
        }
        let source =
            CurveRegion2::try_from_boundary_paths(std::slice::from_ref(&path), FillRule::NonZero)
                .map_err(|error| error.to_string())?;
        Ok((source, filled_distance))
    }

    /// Stroke an open or closed exact path and project the compound boundary with its holes.
    pub fn outline(&self, distance: f64, cap: OffsetCap) -> Result<Shape, String> {
        let path = self.to_curve_path()?;
        let distance = real_checked(distance, "outline distance")?;
        let outline = CurveRegion2::stroke_path(&path, distance, &OffsetCornerStyle2::Round, cap)
            .map_err(|error| error.to_string())?;
        required_region_display(Shape::from_curve_region(&outline)?)
    }

    /// Offset each native segment to its traversal left. Propagate a failed edge before publishing the raw preview.
    pub fn raw_offset_segments(&self, distance: f64) -> Result<Vec<Self>, String> {
        let distance = real_checked(distance, "offset distance")?;
        let segments = if self.is_closed {
            self.to_contour()?.segments().to_vec()
        } else {
            self.to_curve_string()?.segments().to_vec()
        };
        let mut out = Vec::new();
        for segment in segments {
            let offset = segment
                .offset_left(distance.clone())
                .map_err(|error| error.to_string())?;
            out.push(Self::from_segments(&[offset], false)?);
        }
        Ok(out)
    }

    /// Projects native edges to editable bulge vertices and keeps their exact path
    /// for reuse. An empty or disconnected sequence fails path construction.
    /// A cyclic wire must have coincident exact endpoints before the terminal
    /// vertex can be omitted. An unavailable coordinate or bulge aborts
    /// the whole display, including a failed terminal vertex on an open path.
    pub fn from_segments(segments: &[HSegment], closed: bool) -> Result<Self, String> {
        let path = path_from_segments(segments)?;
        if closed {
            Self::validate_closed_seam(&path)?;
        }
        let mut vertices = Vec::new();
        for segment in segments {
            let mut start =
                vertex_from_point(segment.start()).map_err(|error| error.to_string())?;
            if let Segment2::Arc(arc) = segment {
                let end = vertex_from_point(arc.end()).map_err(|error| error.to_string())?;
                let (bulge, seam) =
                    arc_bulge_and_seam(arc, start, end).map_err(|error| error.to_string())?;
                start.bulge = bulge;
                vertices.push(start);
                if let Some(mut seam) = seam {
                    seam.bulge = bulge;
                    vertices.push(seam);
                }
            } else {
                vertices.push(start);
            }
        }
        if !closed && let Some(last) = segments.last() {
            vertices.push(vertex_from_point(last.end()).map_err(|error| error.to_string())?);
        }
        let mut display = Self {
            curve_data: Vec::new(),
            vertex_data: vertices,
            is_closed: closed,
            is_hole: false,
            retained: None,
        };
        display.retain_path(Some(path));
        Ok(display)
    }

    /// Project supported native controls and retain the original path for later operations.
    /// The caller supplies the display closure flag. A failed image proof
    /// or scalar projection returns the underlying error before binding
    /// the path to any editable controls.
    pub fn from_curve_path(path: &CurvePath2, closed: bool) -> hypercurve::ExactCurveResult<Self> {
        let mut curve_data = Vec::with_capacity(path.curves().len());
        for curve in path.curves() {
            CurvePrimitive::append_curve(&mut curve_data, curve)?;
        }
        let mut display = Self {
            curve_data,
            vertex_data: Vec::new(),
            is_closed: closed,
            is_hole: false,
            retained: None,
        };
        display.retain_path(Some(path.clone()));
        Ok(display)
    }

    /// Sample for display and bind the new vertex records to the unsampled path.
    /// If the source has no reusable path, the sampled copy remains display-only.
    fn to_sampled_polyline(&self, max_angle_step: f64) -> Result<Self, String> {
        let source = match self
            .retained
            .as_ref()
            .and_then(|snapshot| snapshot.source_for(self))
        {
            Some(source) => source.clone(),
            None => Some(self.to_curve_path()?),
        };
        let mut display = Self::from_projected_points(
            self.sample_points(max_angle_step)?,
            self.is_closed,
            source,
        );
        display.is_hole = self.is_hole;
        Ok(display)
    }

    /// Bind straight display chords to their unsampled path or a display-only
    /// marker. A cyclic wire already joins its last vertex to its first.
    /// Remove one repeated closing sample only on closed wires. An open
    /// traversal may deliberately end where it started.
    pub(crate) fn from_projected_points(
        mut points: Vec<[f64; 2]>,
        closed: bool,
        source: Option<CurvePath2>,
    ) -> Self {
        if closed && points.len() > 1 && points.first() == points.last() {
            points.pop();
        }
        let mut display = Self {
            vertex_data: points
                .into_iter()
                .map(|[x, y]| Vertex::new(x, y, 0.0))
                .collect(),
            is_closed: closed,
            ..Self::new()
        };
        display.retain_path(source);
        display
    }

    /// Validate and lift each legacy vertex and outgoing bulge in source order.
    fn hyper_vertices(&self) -> Result<Vec<BulgeVertex2>, String> {
        self.vertex_data
            .iter()
            .enumerate()
            .map(|(index, vertex)| vertex.bulge_vertex(index))
            .collect()
    }
}

impl Index<usize> for Polyline {
    /// Legacy bulge vertex or display sample at the requested storage index.
    type Output = Vertex;

    /// Borrow from the vertex array. An index outside that array panics, including on primitive-only records.
    fn index(&self, index: usize) -> &Self::Output {
        &self.vertex_data[index]
    }
}

impl IndexMut<usize> for Polyline {
    /// Mutably borrow a stored vertex. Out-of-range indices panic. A changed value invalidates a matching path snapshot.
    fn index_mut(&mut self, index: usize) -> &mut Self::Output {
        &mut self.vertex_data[index]
    }
}

/// Authority for the material and hole assignments of an in-memory shape.
#[derive(Clone, Debug, Default)]
enum RegionSource {
    /// Use the supplied bins when constructing a fresh region.
    #[default]
    Authored,
    /// Winding of sampled chords chose the bins. Only the individual
    /// paths can carry exact evidence, even after editing or resampling.
    DisplayWinding,
    /// Reuse the saved region or empty buffer marker while both bins match.
    Snapshot(
        /// Shared source and the loop records against which reuse is checked.
        Arc<RetainedRegion>,
    ),
}

/// Multi-contour shape with explicit material and hole bins.
///
/// An exact preview retains its source until its editable records or roles change.
/// A Geo buffer marks its sampled boundaries as display-only. An empty sampled
/// result keeps the marker on the shape itself. Segmentation preserves these distinctions.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Shape {
    /// Loops assigned the material role when the region is rebuilt.
    pub materials: Vec<Polyline>,
    /// Loops assigned the hole role when the region is rebuilt.
    pub holes: Vec<Polyline>,
    /// Origin of the loop roles. JSON imports author new finite records.
    #[serde(skip)]
    source: RegionSource,
}

/// Build the translated and uniformly scaled mixed line, arc, quadratic, cubic and rational demo contour.
pub fn curve_showcase_contour(origin_x: f64, origin_y: f64, scale: f64) -> Polyline {
    let a = demo_vertex(origin_x, origin_y, scale, -3.0, -1.0, 0.0);
    let b = demo_vertex(origin_x, origin_y, scale, -1.9, -1.25, 0.0);
    let c = demo_vertex(origin_x, origin_y, scale, -0.65, -0.7, 0.0);
    let d = demo_vertex(origin_x, origin_y, scale, 0.65, -0.65, 0.0);
    let e = demo_vertex(origin_x, origin_y, scale, 2.2, -0.8, 0.0);
    let f = demo_vertex(origin_x, origin_y, scale, 3.25, 1.1, 0.0);
    let g = demo_vertex(origin_x, origin_y, scale, 1.2, 1.75, 0.0);
    let h = demo_vertex(origin_x, origin_y, scale, -2.65, 1.15, 0.0);

    Polyline::from_curve_data(
        vec![
            CurvePrimitive::Line { start: a, end: b },
            CurvePrimitive::CircularArc {
                start: b,
                end: c,
                bulge: 0.46,
            },
            CurvePrimitive::QuadraticBezier {
                start: c,
                control: demo_vertex(origin_x, origin_y, scale, -0.05, 1.15, 0.0),
                end: d,
            },
            CurvePrimitive::CubicBezier {
                start: d,
                control1: demo_vertex(origin_x, origin_y, scale, 0.8, -2.15, 0.0),
                control2: demo_vertex(origin_x, origin_y, scale, 1.75, 0.95, 0.0),
                end: e,
            },
            CurvePrimitive::RationalQuadratic {
                start: e,
                control: demo_vertex(origin_x, origin_y, scale, 3.05, 1.0, 0.0),
                end: f,
                start_weight: 1.0,
                control_weight: 0.36,
                end_weight: 1.0,
            },
            CurvePrimitive::Line { start: f, end: g },
            CurvePrimitive::Line { start: g, end: h },
            CurvePrimitive::Line { start: h, end: a },
        ],
        true,
    )
}

/// Build the upper clipping operand with a cubic upper edge and three straight sides.
pub fn curve_boolean_clip_contour(origin_x: f64, origin_y: f64, scale: f64) -> Polyline {
    let lower_left = demo_vertex(origin_x, origin_y, scale, -1.0, 0.9, 0.0);
    let lower_right = demo_vertex(origin_x, origin_y, scale, 1.0, 0.9, 0.0);
    let upper_right = demo_vertex(origin_x, origin_y, scale, 1.0, 2.3, 0.0);
    let upper_left = demo_vertex(origin_x, origin_y, scale, -1.0, 2.3, 0.0);
    Polyline::from_curve_data(
        vec![
            CurvePrimitive::Line {
                start: lower_left,
                end: lower_right,
            },
            CurvePrimitive::Line {
                start: lower_right,
                end: upper_right,
            },
            CurvePrimitive::CubicBezier {
                start: upper_right,
                control1: demo_vertex(origin_x, origin_y, scale, 0.55, 2.7, 0.0),
                control2: demo_vertex(origin_x, origin_y, scale, -0.55, 2.7, 0.0),
                end: upper_left,
            },
            CurvePrimitive::Line {
                start: upper_left,
                end: lower_left,
            },
        ],
        true,
    )
}

/// Build the wide lower clipping operand with a cubic bottom and three straight sides.
pub fn curve_boolean_lower_clip_contour(origin_x: f64, origin_y: f64, scale: f64) -> Polyline {
    let lower_left = demo_vertex(origin_x, origin_y, scale, -4.0, -3.0, 0.0);
    let lower_right = demo_vertex(origin_x, origin_y, scale, 4.0, -3.0, 0.0);
    let upper_right = demo_vertex(origin_x, origin_y, scale, 4.0, 1.3, 0.0);
    let upper_left = demo_vertex(origin_x, origin_y, scale, -4.0, 1.3, 0.0);
    Polyline::from_curve_data(
        vec![
            CurvePrimitive::CubicBezier {
                start: lower_left,
                control1: demo_vertex(origin_x, origin_y, scale, -2.0, -3.35, 0.0),
                control2: demo_vertex(origin_x, origin_y, scale, 2.0, -3.35, 0.0),
                end: lower_right,
            },
            CurvePrimitive::Line {
                start: lower_right,
                end: upper_right,
            },
            CurvePrimitive::Line {
                start: upper_right,
                end: upper_left,
            },
            CurvePrimitive::Line {
                start: upper_left,
                end: lower_left,
            },
        ],
        true,
    )
}

/// Assemble the mixed-family scene, including its explicitly marked hole loops.
pub fn curve_showcase_polylines(origin_x: f64, origin_y: f64, scale: f64) -> Vec<Polyline> {
    vec![
        curve_showcase_contour(origin_x, origin_y, scale),
        quadratic_lens(
            origin_x - 1.15 * scale,
            origin_y + 0.18 * scale,
            0.48 * scale,
            false,
        )
        .marked_hole(),
        cubic_lens(
            origin_x + 0.55 * scale,
            origin_y + 0.18 * scale,
            0.46 * scale,
            true,
        ),
        rational_lens(
            origin_x + 1.85 * scale,
            origin_y + 0.18 * scale,
            0.43 * scale,
            false,
        )
        .marked_hole(),
        circular_lens(
            origin_x + 0.15 * scale,
            origin_y - 0.56 * scale,
            0.38 * scale,
            false,
        )
        .marked_hole(),
    ]
}

impl Shape {
    /// Assign every supplied loop to the material bin without reconstructing a region.
    pub fn from_materials(materials: Vec<Polyline>) -> Self {
        Self {
            materials,
            holes: Vec::new(),
            source: RegionSource::Authored,
        }
    }

    /// Group loops whose author supplied their roles. Unmarked loops are material
    /// in either traversal direction. Region construction validates each path.
    pub fn from_marked_loops(polylines: Vec<Polyline>) -> Self {
        let (holes, materials) = polylines.into_iter().partition(|polyline| polyline.is_hole);
        Self {
            materials,
            holes,
            source: RegionSource::Authored,
        }
    }

    /// Group loops for the sampled Geo buffer preview. Skip loops with fewer
    /// than two handles and use display winding for loops without a hole marker.
    /// The inferred roles are display-only. Supply authored roles through
    /// [`Self::from_marked_loops`] before an exact region operation.
    pub fn from_display_winding(polylines: Vec<Polyline>) -> Result<Self, String> {
        let mut materials = Vec::new();
        let mut holes = Vec::new();
        for polyline in polylines {
            if polyline.handle_count() < 2 {
                continue;
            }
            if polyline.is_hole || !polyline.is_counter_clockwise()? {
                holes.push(polyline);
            } else {
                materials.push(polyline);
            }
        }
        Ok(Self {
            materials,
            holes,
            source: RegionSource::DisplayWinding,
        })
    }

    /// Check both role lists and include the loop index in any invalid-coordinate diagnostic.
    pub fn validate_finite(&self) -> Result<(), String> {
        for (index, material) in self.materials.iter().enumerate() {
            material
                .validate_finite()
                .map_err(|error| format!("material {index}: {error}"))?;
        }
        for (index, hole) in self.holes.iter().enumerate() {
            hole.validate_finite()
                .map_err(|error| format!("hole {index}: {error}"))?;
        }
        Ok(())
    }

    /// Project the regularized Boolean of the two exact regions. An empty
    /// region has an empty display. An unresolved display is an error even
    /// when the Boolean itself succeeded. A geometric blocker may include
    /// additional loop and fragment indices from a boundary search.
    pub fn boolean(&self, other: &Self, op: BooleanMode) -> Result<Self, String> {
        self.validate_finite()?;
        other.validate_finite()?;
        let first = self.to_curve_region()?;
        let second = other.to_curve_region()?;
        let result = first
            .boolean_region(&second, op.into())
            .map_err(|error| boolean_diagnostic(&error, || first.intersect_boundaries(&second)))?;
        required_region_display(Self::from_curve_region(&result)?)
    }

    /// Buffer the sampled compound region by the negated UI distance at each step.
    /// Each generation retains the complete Geo result for the next operation.
    pub fn display_offsets(&self, distance: f64, count: usize) -> Result<Vec<Self>, String> {
        if count == 0 {
            return Ok(Vec::new());
        }
        validate_finite(distance, "offset distance")?;
        buffered_displays(shape_to_geo(self)?, -distance, count)
    }

    /// Return one sampled generation, including its empty display marker, for geometry fixtures.
    #[cfg(test)]
    fn offset_once(&self, distance: f64) -> Result<Self, String> {
        Ok(self
            .display_offsets(distance, 1)?
            .pop()
            .expect("one requested generation"))
    }

    /// Export materials followed by holes, preserving their current assignments
    /// in the editor markers. Each loop keeps its individual path snapshot.
    #[cfg(test)]
    pub fn into_polylines(mut self) -> Vec<Polyline> {
        for material in &mut self.materials {
            material.is_hole = false;
        }
        self.materials
            .into_iter()
            .chain(self.holes.into_iter().map(Polyline::marked_hole))
            .collect()
    }

    /// Sample each loop while retaining its exact source or display-only marker.
    /// Invalid edits fail before any new shape is published.
    pub fn segmented_for_display(&self) -> Result<Self, String> {
        let mut display = Self {
            materials: self
                .materials
                .iter()
                .map(|polyline| polyline.to_sampled_polyline(0.04))
                .collect::<Result<_, _>>()?,
            holes: self
                .holes
                .iter()
                .map(|polyline| polyline.to_sampled_polyline(0.04))
                .collect::<Result<_, _>>()?,
            source: RegionSource::Authored,
        };
        match &self.source {
            RegionSource::DisplayWinding => display.source = RegionSource::DisplayWinding,
            RegionSource::Snapshot(snapshot) => {
                if let Some(source) = snapshot.source_for(self) {
                    display.retain_region(source.clone());
                }
            }
            RegionSource::Authored => {}
        }
        Ok(display)
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq, Serialize, Deserialize)]
/// Regularized set operation selected by the editor.
pub enum BooleanMode {
    /// Material in either operand.
    Union,
    /// Material common to both operands.
    Intersection,
    /// Material of the first operand outside the second.
    Difference,
    /// Material belonging to exactly one operand.
    Xor,
}

impl From<BooleanMode> for HBooleanOp {
    /// Keep the selected operation identical in interactive and batched scenes.
    fn from(mode: BooleanMode) -> Self {
        match mode {
            BooleanMode::Union => Self::Union,
            BooleanMode::Intersection => Self::Intersection,
            BooleanMode::Difference => Self::Difference,
            BooleanMode::Xor => Self::Xor,
        }
    }
}

/// Run with the fixed strict demo preview settings and their curve-local display tolerances.
fn preview<T>(evaluate: impl FnOnce() -> T) -> T {
    // The test article is an interactive rendering boundary, so it uses
    // explicit preview options for curve-local display tolerances. The
    // predicate context remains strict, and the UI must not
    // treat sampled `f64`/Geo fallback output as exact topology provenance.
    // Finite output remains useful only with explicit boundary handling.
    CurvePreviewOptions::try_strict(1e-7, 1e-7)
        .expect("the fixed UI preview tolerances are valid")
        .evaluate(evaluate)
}

/// Inspect the first blocking pair only after a geometric decline.
/// Preserve the original error if a second search fails and report
/// that failure alongside it. Never restart work after resource refusal.
fn boolean_diagnostic(
    error: &hypercurve::ExactCurveError,
    inspect: impl FnOnce() -> hypercurve::ExactCurveResult<hypercurve::BoundaryIntersectionResult2>,
) -> String {
    if !matches!(error, hypercurve::ExactCurveError::Blocked(blocker)
        if !blocker.reason().is_resource_failure())
    {
        return error.to_string();
    }
    let result = match inspect() {
        Ok(result) => result,
        Err(cause) => return format!("{error}. Boundary inspection failed with {cause}"),
    };
    let Some(blocker) = result.blockers().first() else {
        return error.to_string();
    };
    let kind = if let Some(native) = blocker.pair_blocker() {
        match native.kind() {
            CurveIntersectionPairBlockerKind2::Uncertain(reason) => {
                format!("uncertain predicate ({reason:?})")
            }
            CurveIntersectionPairBlockerKind2::IncompleteReplay => {
                "incomplete contact replay".into()
            }
            CurveIntersectionPairBlockerKind2::SharedComponent => {
                "shared algebraic component".into()
            }
        }
    } else if let Some(reason) = blocker.uncertainty_reason() {
        format!("uncertain predicate ({reason:?})")
    } else if blocker.is_incomplete_replay() {
        "incomplete contact replay".into()
    } else if blocker.is_point_image_parameter_component() {
        "point-image parameter component".into()
    } else {
        "incomplete curve-region evidence".into()
    };
    format!(
        "{error}. Found {kind} between {:?} loop {} fragment {} and {:?} loop {} fragment {}",
        blocker.first().curve().family(),
        blocker.first().loop_index(),
        blocker.first().fragment_index(),
        blocker.second().curve().family(),
        blocker.second().loop_index(),
        blocker.second().fragment_index(),
    )
}

/// Require a resolved boundary display after an exact operation.
/// An explicitly empty shape represents successful empty geometry.
pub(crate) fn required_region_display(display: Option<Shape>) -> Result<Shape, String> {
    display.ok_or_else(|| "the exact region has no resolved boundary display".to_owned())
}

/// Treat the two loops as individual material regions and project the selected Boolean result.
pub fn boolean_polylines(
    first: &Polyline,
    second: &Polyline,
    op: BooleanMode,
) -> Result<Shape, String> {
    Shape::from_materials(vec![first.clone()])
        .boolean(&Shape::from_materials(vec![second.clone()]), op)
}

/// Obtain native contour intersection events and convert their coordinates to a display overlay.
pub fn contour_intersections(
    first: &Polyline,
    second: &Polyline,
) -> Result<(Vec<[f64; 2]>, Vec<Polyline>), String> {
    let first = first.to_contour()?;
    let second = second.to_contour()?;
    let events = preview(|| first.intersect_contour(&second)).map_err(|e| e.to_string())?;
    display_intersection_events(&events)
}

/// Project point coordinates and retain exact overlap segments in scan order.
/// Discard the entire overlay on an unresolved event or projection error.
fn display_intersection_events(
    events: &ContourIntersectionSet,
) -> Result<(Vec<[f64; 2]>, Vec<Polyline>), String> {
    let mut points = Vec::new();
    let mut overlaps = Vec::new();
    for event in events.events() {
        match event {
            ContourIntersection::Point(point) => {
                points.push(hpoint_array(&point.point).map_err(|error| error.to_string())?)
            }
            ContourIntersection::Overlap(overlap) => {
                overlaps.push(Polyline::from_segments(
                    std::slice::from_ref(&overlap.segment),
                    false,
                )?);
            }
            ContourIntersection::Uncertain(event) => {
                return Err(format!(
                    "intersection of segments {} and {} is unresolved: {:?}",
                    event.a_segment_index, event.b_segment_index, event.reason
                ));
            }
        }
    }
    Ok((points, overlaps))
}

/// Split native contours at pair and self events, then retain the visible fragments for each operand.
pub fn contour_slices(
    first: &Polyline,
    second: &Polyline,
) -> Result<(Vec<Polyline>, Vec<Polyline>), String> {
    let first_contour = first.to_contour()?;
    let second_contour = second.to_contour()?;
    let events =
        preview(|| first_contour.intersect_contour(&second_contour)).map_err(|e| e.to_string())?;
    let first_fragments = split_contour_for_slices(&first_contour, &events, ContourOperand::First)?;
    let second_fragments =
        split_contour_for_slices(&second_contour, &events, ContourOperand::Second)?;
    let display_fragments = |fragments: &ContourFragmentSet| -> Result<Vec<Polyline>, String> {
        let mut visible = Vec::new();
        for fragment in fragments.fragments() {
            let wire = Polyline::from_segments(std::slice::from_ref(&fragment.segment), false)?;
            if display_slice_is_non_degenerate(&wire)? {
                visible.push(wire);
            }
        }
        Ok(visible)
    };
    Ok((
        display_fragments(&first_fragments)?,
        display_fragments(&second_fragments)?,
    ))
}

/// Keep a fragment when a pair of consecutive samples spans a visible distance along either axis.
fn display_slice_is_non_degenerate(slice: &Polyline) -> Result<bool, String> {
    let points = slice.sample_points(0.03)?;
    Ok(points.len() >= 2
        && points.windows(2).any(|pair| {
            (pair[0][0] - pair[1][0]).abs() > DISPLAY_COORD_EPS
                || (pair[0][1] - pair[1][1]).abs() > DISPLAY_COORD_EPS
        }))
}

/// Merge pair and self markers for one operand. An ordinary geometric decline falls back to its original unsplit edges for plotting.
fn split_contour_for_slices(
    contour: &HContour,
    pair_events: &ContourIntersectionSet,
    operand: ContourOperand,
) -> Result<ContourFragmentSet, String> {
    // Slice mode is a visualization tool: it should expose every displayable
    // split but remain drawable when preview ordering cannot be certified. The
    // fallback to source fragments is intentionally local to the UI boundary;
    // exact library booleans still propagate uncertainty. Keeping finite output
    // separate avoids presenting a broken branch graph as exact topology.
    preview(|| {
        let self_events = contour
            .intersect_self()
            .map_err(|error| error.to_string())?;
        let mut markers =
            ContourSplitMarkers::endpoints(contour).map_err(|error| error.to_string())?;

        match crate::geometry::classified(markers.merge_intersections(pair_events, operand))
            .map_err(|error| error.to_string())?
        {
            Classification::Decided(()) => {}
            Classification::Uncertain(_) => return source_contour_fragments(contour),
        }
        match crate::geometry::classified(markers.merge_self_intersections(&self_events))
            .map_err(|error| error.to_string())?
        {
            Classification::Decided(()) => {}
            Classification::Uncertain(_) => return source_contour_fragments(contour),
        }

        match crate::geometry::classified(ContourFragmentSet::from_split_markers(contour, &markers))
            .map_err(|error| error.to_string())?
        {
            Classification::Decided(fragments) => Ok(fragments),
            Classification::Uncertain(_) => source_contour_fragments(contour),
        }
    })
}

/// Wrap each unsplit edge with its source index, exact endpoints and full unit parameter range.
fn source_contour_fragments(contour: &HContour) -> Result<ContourFragmentSet, String> {
    ContourFragmentSet::new(
        contour
            .segments()
            .iter()
            .cloned()
            .enumerate()
            .map(|(source_segment_index, segment)| {
                let source_segment_start_point = segment.start().clone();
                let source_segment_end_point = segment.end().clone();
                hypercurve::ContourFragment {
                    source_segment_index,
                    source_segment_start_point,
                    source_segment_end_point,
                    source_range: hypercurve::ParamRange::new(Real::zero(), Real::one()),
                    segment,
                }
            })
            .collect(),
    )
    .map_err(|error| error.to_string())
}

/// Sum the signed binary64 area of the cyclic sample edges in a local frame.
/// Centering the bounds removes the world-coordinate translation from the products.
/// The midpoint also keeps local coordinates finite for bounds spanning ±f64::MAX.
/// Fewer than three points give zero. Callers check for nonfinite area.
fn sampled_signed_area<T: Copy + Into<Coord<f64>>>(points: &[T]) -> f64 {
    if points.len() < 3 {
        return 0.0;
    }
    let first = points[0].into();
    let mut min = first;
    let mut max = first;
    for &point in &points[1..] {
        let point = point.into();
        min.x = min.x.min(point.x);
        min.y = min.y.min(point.y);
        max.x = max.x.max(point.x);
        max.y = max.y.max(point.y);
    }
    let origin = Coord {
        x: min.x.midpoint(max.x),
        y: min.y.midpoint(max.y),
    };
    let mut previous = points[points.len() - 1].into() - origin;
    let mut twice_area = 0.0;
    for &point in points {
        let current = point.into() - origin;
        twice_area += previous.x * current.y - previous.y * current.x;
        previous = current;
    }
    0.5 * twice_area
}

/// Construct and validate the common coordinate frame before Geo converts the operands to its integer grid.
/// Geo's round buffer pads its bounds by 110% of each inner and outer radius.
/// Unpadded bounds apply to ordinary overlays. Empty input needs no coordinate frame.
fn overlay_adapter<'a>(
    polygons: impl Iterator<Item = &'a Polygon<f64>>,
    distance: f64,
) -> Result<Option<FloatPointAdapter<[f64; 2], f64>>, String> {
    let mut bounds = polygons.filter_map(BoundingRect::bounding_rect);
    let Some(first) = bounds.next() else {
        return Ok(None);
    };
    let mut rect = FloatRect::new(first.min().x, first.max().x, first.min().y, first.max().y);
    for bounds in bounds {
        rect.add_point(&[bounds.min().x, bounds.min().y]);
        rect.add_point(&[bounds.max().x, bounds.max().y]);
    }
    let padding = 1.1 * distance.abs();
    rect.add_offset(padding + padding);
    validate_finite(rect.width(), "overlay horizontal span")?;
    validate_finite(rect.height(), "overlay vertical span")?;
    let adapter = FloatPointAdapter::<[f64; 2], f64>::new(rect);
    validate_finite(adapter.dir_scale, "overlay grid scale")?;
    validate_finite(adapter.inv_scale, "inverse overlay grid scale")?;
    Ok(Some(adapter))
}

/// Keep complete binary64 polygons as the buffer operands, projecting a separate
/// shape per step. Stop after the first empty region or propagate a failed display.
fn buffered_displays(
    mut region: MultiPolygon<f64>,
    distance: f64,
    count: usize,
) -> Result<Vec<Shape>, String> {
    let mut displays = Vec::new();
    for _ in 0..count {
        if !region.0.is_empty() {
            overlay_adapter(region.0.iter(), distance)?;
            region = region.buffer(distance);
        }
        displays.push(shape_from_geo(&region)?);
        if region.0.is_empty() {
            break;
        }
    }
    Ok(displays)
}

/// Resolve each sampled wire's even-odd interior, including any holes created by
/// retracing. Each occupied material contributes +1 and each occupied hole −1.
/// Select positive total depth, using one grid for all wires and both fill steps.
/// Rings that collapse on this grid contribute nothing. Invalid samples or
/// unrepresentable grid bounds fail the preview.
fn shape_to_geo(shape: &Shape) -> Result<MultiPolygon<f64>, String> {
    let mut rings = Vec::new();
    for (loops, direction) in [
        (&shape.materials, ContourDirection::CounterClockwise),
        (&shape.holes, ContourDirection::Clockwise),
    ] {
        for wire in loops {
            if let Some(polygon) = polyline_to_geo_polygon(wire)? {
                rings.push((polygon, direction));
            }
        }
    }
    let Some(adapter) = overlay_adapter(rings.iter().map(|(polygon, _)| polygon), 0.0)? else {
        return Ok(MultiPolygon(Vec::new()));
    };

    let mut normalize = Overlay::new(0);
    let mut combined = Overlay::new(0);
    for (polygon, direction) in rings {
        let ring = &polygon.exterior().0;
        let contour: Vec<_> = ring[..ring.len() - 1]
            .iter()
            .map(|p| adapter.float_to_int(&[p.x, p.y]))
            .collect();
        normalize.options.output_direction = direction;
        // A simple ring already oriented for its role needs no replacement.
        match normalize.simplify_contour(&contour, GridFill::EvenOdd) {
            Some(shapes) => combined.add_shapes(&shapes, ShapeType::Subject),
            None => combined.add_contour(&contour, ShapeType::Subject),
        }
    }
    let mut polygons = Vec::new();
    for shape in combined.overlay(OverlayRule::Subject, GridFill::Positive) {
        let mut rings = shape
            .iter()
            .map(|ring| LineString::from(ring.to_float(&adapter)));
        let exterior = rings.next().ok_or("overlay component has no exterior")?;
        polygons.push(Polygon::new(exterior, rings.collect()));
    }
    Ok(MultiPolygon(polygons))
}

/// Sample a path at the Geo angle step and build an exterior-only polygon if a ring can be closed.
fn polyline_to_geo_polygon(polyline: &Polyline) -> Result<Option<Polygon<f64>>, String> {
    if !polyline.is_closed {
        return Err("a filled offset preview requires a closed loop".into());
    }
    let mut coords: Vec<_> = polyline
        .sample_points(SAMPLE_ANGLE_STEP_FOR_GEO)?
        .into_iter()
        .map(|point| Coord {
            x: point[0],
            y: point[1],
        })
        .collect();
    if close_geo_ring(&mut coords).is_none() {
        return Ok(None);
    }
    validate_finite(sampled_signed_area(&coords), "sampled ring area")?;
    Ok(Some(Polygon::new(LineString::new(coords), Vec::new())))
}

/// Publish display-only wires, marking each surviving interior ring as a hole.
/// Skip holes belonging to a collapsed exterior and retain the provenance of an empty projection.
fn shape_from_geo(polygons: &MultiPolygon<f64>) -> Result<Shape, String> {
    let mut materials = Vec::new();
    let mut holes = Vec::new();
    for polygon in &polygons.0 {
        let Some(material) = polyline_from_geo_ring(polygon.exterior())? else {
            continue;
        };
        materials.push(material);
        for interior in polygon.interiors() {
            if let Some(hole) = polyline_from_geo_ring(interior)? {
                holes.push(hole.marked_hole());
            }
        }
    }
    let mut shape = Shape {
        materials,
        holes,
        source: RegionSource::Authored,
    };
    if shape.materials.is_empty() && shape.holes.is_empty() {
        // An empty projection has no loop on which to retain its display-only status.
        shape.retain_region(None);
    }
    Ok(shape)
}

/// A sampled edge tagged with its material loop for the Geo intersection sweep.
#[derive(Clone, Copy)]
struct DisplayEdge {
    /// Index in the displayed shape's material list.
    material: usize,
    /// Binary64 chord in plot coordinates.
    chord: geo::Line<f64>,
}

impl geo::sweep::Cross for DisplayEdge {
    /// Coordinate precision of the display buffer.
    type Scalar = f64;
    /// Supply the chord used to locate contacts in the plot overlay.
    fn line(&self) -> geo::Line<f64> {
        self.chord
    }
}

impl Shape {
    /// Locate single-point contacts between distinct sampled material rings.
    /// Collinear overlaps have no isolated marker. The result describes the
    /// chord overlay and carries no incidence evidence for the source curves.
    pub fn display_material_intersections(&self) -> Result<Vec<[f64; 2]>, String> {
        let mut edges = Vec::new();
        for (material, wire) in self.materials.iter().enumerate() {
            if let Some(polygon) = polyline_to_geo_polygon(wire)? {
                edges.extend(
                    polygon
                        .exterior()
                        .lines()
                        .map(|chord| DisplayEdge { material, chord }),
                );
            }
        }
        Ok(edges
            .into_iter()
            .collect::<geo::sweep::Intersections<_>>()
            .filter_map(|(first, second, hit)| match hit {
                geo::LineIntersection::SinglePoint { intersection, .. }
                    if first.material != second.material =>
                {
                    Some([intersection.x, intersection.y])
                }
                _ => None,
            })
            .collect())
    }
}

/// Remove duplicate closure and sanitize sampled vertices. Discard visibly degenerate rings before making a closed line loop.
fn polyline_from_geo_ring(ring: &LineString<f64>) -> Result<Option<Polyline>, String> {
    for coord in &ring.0 {
        validate_finite(coord.x, "buffer ring x")?;
        validate_finite(coord.y, "buffer ring y")?;
    }
    let mut coords = ring.0.clone();
    if coords.len() > 1 && coords.first() == coords.last() {
        coords.pop();
    }
    sanitize_geo_ring_coords(&mut coords);
    if coords.len() < 3 {
        return Ok(None);
    }
    let area = sampled_signed_area(&coords);
    validate_finite(area, "buffer ring area")?;
    if area.abs() <= MIN_DISPLAY_LOOP_AREA {
        return Ok(None);
    }
    let mut wire = Polyline {
        curve_data: Vec::new(),
        vertex_data: coords
            .into_iter()
            .map(|coord| Vertex::new(coord.x, coord.y, 0.0))
            .collect(),
        is_closed: true,
        is_hole: false,
        retained: None,
    };
    wire.retain_path(None);
    Ok(Some(wire))
}

/// Repeatedly remove near-duplicate or nearly collinear neighbors using the display thresholds.
fn sanitize_geo_ring_coords(coords: &mut Vec<Coord<f64>>) {
    coords.dedup_by(|a, b| coords_nearly_same(*a, *b));
    if coords.len() > 1 && coords_nearly_same(coords[0], *coords.last().unwrap()) {
        coords.pop();
    }

    let mut changed = true;
    while changed && coords.len() >= 3 {
        changed = false;
        let mut index = 0;
        while index < coords.len() && coords.len() >= 3 {
            let previous = coords[(index + coords.len() - 1) % coords.len()];
            let current = coords[index];
            let next = coords[(index + 1) % coords.len()];
            if coords_nearly_same(previous, current)
                || coords_nearly_same(current, next)
                || coords_nearly_collinear(previous, current, next)
            {
                coords.remove(index);
                changed = true;
            } else {
                index += 1;
            }
        }
    }
}

/// Compare the two Geo coordinates componentwise against the display distance threshold.
fn coords_nearly_same(first: Coord<f64>, second: Coord<f64>) -> bool {
    (first.x - second.x).abs() <= DISPLAY_COORD_EPS
        && (first.y - second.y).abs() <= DISPLAY_COORD_EPS
}

/// Compare the absolute 2D cross product with a tolerance scaled by the adjacent edge lengths.
fn coords_nearly_collinear(previous: Coord<f64>, current: Coord<f64>, next: Coord<f64>) -> bool {
    let abx = current.x - previous.x;
    let aby = current.y - previous.y;
    let bcx = next.x - current.x;
    let bcy = next.y - current.y;
    let cross = abx * bcy - aby * bcx;
    let scale = (abx.hypot(aby) + bcx.hypot(bcy)).max(1.0);
    cross.abs() <= DISPLAY_COORD_EPS * scale
}

/// Append the first coordinate when needed and require at least four entries including closure.
fn close_geo_ring(coords: &mut Vec<Coord<f64>>) -> Option<()> {
    if coords.len() < 3 {
        return None;
    }
    if coords.first() != coords.last() {
        let first = *coords.first()?;
        coords.push(first);
    }
    if coords.len() < 4 { None } else { Some(()) }
}

/// Nominal circular sampling angle in radians for the Geo polygon preview.
const SAMPLE_ANGLE_STEP_FOR_GEO: f64 = 0.04;

/// Convert a finite binary64 input to its exact binary rational value and label validation errors.
fn real_checked(value: f64, label: &str) -> Result<HReal, String> {
    // UI/editor coordinates are accepted only as finite edge values and are
    // lifted to the exact binary rational represented by the `f64`.
    validate_finite(value, label)?;
    HReal::try_from(value).map_err(|_| format!("{label} could not be lifted exactly"))
}

/// Reject nonfinite primitive values with the supplied field label.
pub(crate) fn validate_finite(value: f64, label: &str) -> Result<(), String> {
    if value.is_finite() {
        Ok(())
    } else {
        Err(format!("{label} must be finite"))
    }
}

/// Project both coordinates. A declined axis stops the complete display.
fn hpoint_array(point: &HPoint) -> hypercurve::CurveResult<[f64; 2]> {
    Ok([
        finite_display_scalar(point.x())?,
        finite_display_scalar(point.y())?,
    ])
}

/// Scale and translate a fixture coordinate while preserving its outgoing bulge.
fn demo_vertex(origin_x: f64, origin_y: f64, scale: f64, x: f64, y: f64, bulge: f64) -> Vertex {
    Vertex::new(origin_x + x * scale, origin_y + y * scale, bulge)
}

/// Close a quadratic cap with three lines and choose its displayed traversal.
fn quadratic_lens(origin_x: f64, origin_y: f64, scale: f64, ccw: bool) -> Polyline {
    let a = demo_vertex(origin_x, origin_y, scale, -1.0, 0.0, 0.0);
    let b = demo_vertex(origin_x, origin_y, scale, 1.0, 0.0, 0.0);
    let c = demo_vertex(origin_x, origin_y, scale, 1.0, -0.42, 0.0);
    let d = demo_vertex(origin_x, origin_y, scale, -1.0, -0.42, 0.0);
    oriented_curve_data(
        vec![
            CurvePrimitive::QuadraticBezier {
                start: a,
                control: demo_vertex(origin_x, origin_y, scale, 0.0, 0.85, 0.0),
                end: b,
            },
            CurvePrimitive::Line { start: b, end: c },
            CurvePrimitive::Line { start: c, end: d },
            CurvePrimitive::Line { start: d, end: a },
        ],
        ccw,
    )
}

/// Build a two-cubic closed lens in the requested displayed orientation.
fn cubic_lens(origin_x: f64, origin_y: f64, scale: f64, ccw: bool) -> Polyline {
    let a = demo_vertex(origin_x, origin_y, scale, -1.0, -0.1, 0.0);
    let b = demo_vertex(origin_x, origin_y, scale, 1.0, 0.12, 0.0);
    oriented_curve_data(
        vec![
            CurvePrimitive::CubicBezier {
                start: a,
                control1: demo_vertex(origin_x, origin_y, scale, -0.45, 0.95, 0.0),
                control2: demo_vertex(origin_x, origin_y, scale, 0.45, -0.75, 0.0),
                end: b,
            },
            CurvePrimitive::CubicBezier {
                start: b,
                control1: demo_vertex(origin_x, origin_y, scale, 0.5, -0.9, 0.0),
                control2: demo_vertex(origin_x, origin_y, scale, -0.55, 0.35, 0.0),
                end: a,
            },
        ],
        ccw,
    )
}

/// Build a rational cap with middle weight 0.34 and close it with three straight edges.
fn rational_lens(origin_x: f64, origin_y: f64, scale: f64, ccw: bool) -> Polyline {
    let a = demo_vertex(origin_x, origin_y, scale, -1.0, -0.05, 0.0);
    let b = demo_vertex(origin_x, origin_y, scale, 1.0, -0.05, 0.0);
    let c = demo_vertex(origin_x, origin_y, scale, 1.0, -0.48, 0.0);
    let d = demo_vertex(origin_x, origin_y, scale, -1.0, -0.48, 0.0);
    oriented_curve_data(
        vec![
            CurvePrimitive::RationalQuadratic {
                start: a,
                control: demo_vertex(origin_x, origin_y, scale, 0.0, 1.1, 0.0),
                end: b,
                start_weight: 1.0,
                control_weight: 0.34,
                end_weight: 1.0,
            },
            CurvePrimitive::Line { start: b, end: c },
            CurvePrimitive::Line { start: c, end: d },
            CurvePrimitive::Line { start: d, end: a },
        ],
        ccw,
    )
}

/// Join two equal-bulge arcs and orient the closed lens for the demo.
fn circular_lens(origin_x: f64, origin_y: f64, scale: f64, ccw: bool) -> Polyline {
    let a = demo_vertex(origin_x, origin_y, scale, -0.9, 0.0, 0.0);
    let b = demo_vertex(origin_x, origin_y, scale, 0.9, 0.0, 0.0);
    oriented_curve_data(
        vec![
            CurvePrimitive::CircularArc {
                start: a,
                end: b,
                bulge: 0.42,
            },
            CurvePrimitive::CircularArc {
                start: b,
                end: a,
                bulge: 0.42,
            },
        ],
        ccw,
    )
}

/// Evaluate a Bézier span at both endpoints and at uniform binary64
/// parameter steps. The caller chooses a positive step count. Each parameter
/// enters the curve as its exact binary value. Withhold the entire span
/// on a parameter, evaluation or display projection error.
fn sample_bezier_vertices(
    steps: usize,
    evaluate: impl Fn(Real) -> Result<Point2, String>,
) -> Result<Vec<Vertex>, String> {
    (0..=steps)
        .map(|index| {
            let t = real_checked(index as f64 / steps as f64, "sample parameter")?;
            let point = evaluate(t)?;
            vertex_from_point(&point).map_err(|error| error.to_string())
        })
        .collect()
}

/// Require finite display coordinates on both axes and set the outgoing
/// bulge to zero. Propagate interruption and overflow without changing the point.
fn vertex_from_point(point: &Point2) -> hypercurve::CurveResult<Vertex> {
    let [x, y] = hpoint_array(point)?;
    Ok(Vertex::new(x, y, 0.0))
}

/// Orient the built-in fixture by its sampled area. The finite fixture coordinates
/// and pole-free rational weights must yield a representable area.
fn oriented_curve_data(mut curve_data: Vec<CurvePrimitive>, ccw: bool) -> Polyline {
    let polyline = Polyline::from_curve_data(curve_data.clone(), true);
    if polyline
        .is_counter_clockwise()
        .expect("showcase loops have finite controls and pole-free charts")
        != ccw
    {
        curve_data = reverse_curve_data(curve_data);
    }
    Polyline::from_curve_data(curve_data, true)
}

/// Reverse primitive order and each primitive’s traversal.
fn reverse_curve_data(curve_data: Vec<CurvePrimitive>) -> Vec<CurvePrimitive> {
    curve_data
        .into_iter()
        .rev()
        .map(CurvePrimitive::reversed)
        .collect()
}

/// Return the coefficient for each displayed piece and an optional
/// interior vertex. Split full circles at the antipode. When distinct
/// endpoints share display coordinates, try the exact sweep midpoint.
/// Its projected displacement can survive even if the chord disappears.
/// These cuts affect only the controls, never the retained source path.
fn arc_bulge_and_seam(
    arc: &CircularArc2,
    start: Vertex,
    end: Vertex,
) -> hypercurve::ExactCurveResult<(f64, Option<Vertex>)> {
    let invalid = |cause| hypercurve::ExactCurveError::Invalid {
        operation: hypercurve::CurveOperation2::Evaluation,
        family: Some(hypercurve::CurveFamily2::CircularArc),
        cause,
    };
    if let Some(bulge) = arc.finite_display_bulge()? {
        if start == end {
            let half = Real::try_from(0.5_f64).map_err(|e| invalid(e.into()))?;
            let midpoint = arc.point_at_sweep_fraction(&half)?;
            let seam = vertex_from_point(&midpoint).map_err(invalid)?;
            if seam != start {
                // tan(atan(b)/2), avoiding the square of a large b.
                let split = bulge / (1.0 + bulge.hypot(1.0));
                if split == 0.0 {
                    return Err(invalid(hypercurve::CurveError::AmbiguousBulge));
                }
                return Ok((split, Some(seam)));
            }
        }
        return Ok((bulge, None));
    }
    let antipode = |center: &Real, start: &Real| {
        finite_display_scalar(&(center + (center - start))).map_err(invalid)
    };
    let seam = Vertex::new(
        antipode(arc.center().x(), arc.start().x())?,
        antipode(arc.center().y(), arc.start().y())?,
        0.0,
    );
    Ok((if arc.is_clockwise() { -1.0 } else { 1.0 }, Some(seam)))
}

/// Append a line endpoint or 4 to 96 angular samples of a displayed
/// bulge arc. Compute offsets from the chord midpoint so a small but
/// nonzero bulge can still give a large sagitta on a long chord.
/// The caller checks the emitted coordinates before publishing the wire.
fn append_segment_samples(
    points: &mut Vec<[f64; 2]>,
    start: Vertex,
    end: Vertex,
    max_angle_step: f64,
) {
    let b = start.bulge;
    if b != 0.0 {
        let a = 2.0 * b.atan();
        let steps = ((2.0 * a.abs() / max_angle_step.max(0.01)).ceil() as usize).clamp(4, 96);
        let mx = start.x.midpoint(end.x);
        let my = start.y.midpoint(end.y);
        // Halve the chord only when the full difference overflows.
        // Otherwise even the least subnormal chord can carry a large arc.
        let (dx, dy) = (end.x - start.x, end.y - start.y);
        let (dx, dy, scale) = if dx.is_finite() && dy.is_finite() {
            (dx, dy, 0.5)
        } else {
            (end.x.midpoint(-start.x), end.y.midpoint(-start.y), 1.0)
        };
        for step in 1..steps {
            let t = step as f64 / steps as f64;
            // In half-chord units the coordinates are sin(z)/sin(a)
            // and (cos(a)-cos(z))/sin(a), with z = (2t-1)a. Expand
            // the cosine difference as a product and use 1/sin(a)
            // = (b+1/b)/2 without squaring b or forming 1/b alone.
            if b.abs() < f64::EPSILON {
                // Relative corrections are O(b²). Scale the chord by
                // b before halving to preserve subnormal coefficients.
                let u = (2.0 * t - 1.0) * scale;
                let v = -4.0 * t * (1.0 - t) * scale;
                points.push([mx + (u * dx - v * (b * dy)), my + (u * dy + v * (b * dx))]);
                continue;
            }
            let (along, normal) = if step * 2 == steps {
                (0.0, -b)
            } else {
                let s = ((2.0 * t - 1.0) * a).sin();
                let product = (t * a).sin() * ((1.0 - t) * a).sin();
                ((s / b + s * b) * 0.5, -(product / b + product * b))
            };
            let (u, v) = (along * scale, normal * scale);
            points.push([mx + (u * dx - v * dy), my + (u * dy + v * dx)]);
        }
    }
    points.push([end.x, end.y]);
}

/// Permit another view when a geometric predicate declines. Preserve resource
/// refusals with their original operation and any participating curve families.
pub(crate) fn classified<T>(
    result: hypercurve::ExactCurveResult<T>,
) -> Result<Classification<T>, hypercurve::ExactCurveError> {
    match result {
        Ok(value) => Ok(Classification::Decided(value)),
        Err(hypercurve::ExactCurveError::Blocked(blocker))
            if !blocker.reason().is_resource_failure() =>
        {
            Ok(Classification::Uncertain(blocker.reason()))
        }
        Err(error) => Err(error),
    }
}

#[cfg(test)]
mod tests {
    //! Native contour splitting and finite rendering checks for clipped offsets and slice overlays.
    use proptest::prelude::*;

    use super::*;

    /// Angular sampling step in radians for display-fragment checks.
    const SAMPLE_STEP: f64 = 0.03;
    /// Coordinate and determinant tolerance for the sampled linework oracle.
    const GEOM_EPS: f64 = 1e-7;

    /// Check a unit offset of the default bulge outline produces at least one simple plotted loop.
    #[test]
    fn display_offset_clips_default_article_shape() {
        let source = default_article_polyline();

        assert!(source.offset_for_display(1.0).unwrap().is_some());
        assert_valid_offset_set(&source.offsets_for_display(1.0).unwrap(), true);
    }

    /// A nonadjacent self-intersection splits the first contour into nine visible edges. The second contributes four.
    #[test]
    fn contour_slices_include_nonadjacent_line_arc_self_intersections() {
        let first = Polyline::closed(&[
            (0.0, 0.0, 1.0),
            (2.0, 0.0, 0.0),
            (3.0, 2.0, 0.0),
            (1.0, 2.0, 0.0),
            (1.0, -2.0, 0.0),
            (3.0, -3.0, 0.0),
            (-1.0, -3.0, 0.0),
        ]);
        let second = Polyline::closed(&[
            (20.0, 20.0, 0.0),
            (22.0, 20.0, 0.0),
            (22.0, 22.0, 0.0),
            (20.0, 22.0, 0.0),
        ]);

        let (first_slices, second_slices) = contour_slices(&first, &second).unwrap();

        assert_eq!(first_slices.len(), 9);
        assert_eq!(second_slices.len(), 4);
    }

    /// An adjacent arc and line cross away from their joint. The overlay must show six pieces on the first contour and four on the second.
    #[test]
    fn contour_slices_include_adjacent_line_arc_crossings_beyond_shared_endpoint() {
        let first = Polyline::closed(&[
            (0.0, 0.0, 1.0),
            (2.0, 0.0, 0.0),
            (0.0, -2.0, 0.0),
            (-1.0, 0.0, 0.0),
        ]);
        let second = Polyline::closed(&[
            (20.0, 20.0, 0.0),
            (22.0, 20.0, 0.0),
            (22.0, 22.0, 0.0),
            (20.0, 22.0, 0.0),
        ]);

        let (first_slices, second_slices) = contour_slices(&first, &second).unwrap();

        assert_eq!(first_slices.len(), 6);
        assert_eq!(second_slices.len(), 4);
    }

    /// Check both mirrored nine-band operands yield visible open fragments.
    #[test]
    fn contour_slices_handle_dense_multipolygon_style_linework() {
        let first = alternating_band_polyline(9, 0.0, 0.0, 1.0);
        let second = alternating_band_polyline(9, 0.45, 0.25, -1.0);

        let (first_slices, second_slices) = contour_slices(&first, &second).unwrap();

        assert_valid_slice_set(&first_slices, true);
        assert_valid_slice_set(&second_slices, true);
    }

    /// Replay the minimized thirteen-band crossing. Each ring must be
    /// split into more visible pieces than its original unsplit edges.
    #[test]
    fn saved_skewed_bands_split_both_operands() {
        let first = alternating_band_polyline(13, -0.2822396729320754, 0.0, 1.0);
        let second = alternating_band_polyline(
            13,
            -0.5264437235793004 + 0.09635435237081484,
            0.9146525117886866,
            -1.0,
        );
        for (a, b) in [(&first, &second), (&second, &first)] {
            let (left, right) = contour_slices(a, b).unwrap();
            for (source, pieces) in [(a, left), (b, right)] {
                assert_valid_slice_set(&pieces, true);
                assert!(pieces.len() > source.vertex_data.len());
            }
        }
    }

    /// Replay the clipped triangle and the nearly straight arc of the
    /// pentagon. The generator maps its minimized zero distance to 0.05.
    /// Both sampled buffers must survive and retain their display provenance.
    #[test]
    fn saved_radial_buffers_keep_simple_display_loops() {
        let triangle = radial_fuzz_polyline(
            3,
            &[0.65, 1.0592008343858168, 0.65],
            &[0.0, -0.20930518593300657, -0.6380424852109222],
        );
        let pentagon = radial_fuzz_polyline(
            5,
            &[0.7416602278530471, 0.65, 0.65, 0.9600842336022619, 0.65],
            &[0.0, 0.0, 0.00021962217678880462, 0.0, 0.0],
        );
        for (source, distance) in [(triangle, -0.1622236109756774), (pentagon, 0.05)] {
            let offsets = source.offsets_for_display(distance).unwrap();
            assert_valid_offset_set(&offsets, true);
            for wire in offsets {
                assert!(wire.to_curve_path().is_err());
                assert!(wire.to_contour().is_err());
            }
        }
    }

    /// Reproduce a dense mixed-event radial fixture and require drawable fragments for both operands.
    #[test]
    fn contour_slices_keep_display_fragments_for_many_line_arc_events() {
        let first = radial_polyline_with_transform(
            9,
            &[
                0.55,
                0.55,
                0.55,
                0.55,
                1.0102264538592962,
                0.753525233986273,
                0.55,
                0.55,
                0.55,
                0.55,
                0.55,
                0.55,
            ],
            &[0.0; 12],
            0.0,
            0.0,
            0.0,
        );
        let second = radial_polyline_with_transform(
            9,
            &[
                0.55,
                0.55,
                0.55,
                1.0777534861273332,
                1.2886771796815553,
                0.55,
                0.55,
                0.55,
                0.55,
                0.55,
                0.55,
                0.55,
            ],
            &[
                0.0,
                0.0,
                0.0,
                -0.5614702594038522,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            ],
            0.6637692991378273,
            -1.7664711101724753,
            0.6566402803495361,
        );

        assert!(contour_has_slice_events(&first, &second).unwrap());
        let (first_slices, second_slices) = contour_slices(&first, &second).unwrap();

        assert_valid_slice_set(&first_slices, true);
        assert_valid_slice_set(&second_slices, true);
    }

    /// Check that a retained radial fixture with arc self-events yields nonempty visible slice sets.
    #[test]
    fn contour_slices_keep_display_fragments_for_self_arc_events() {
        let first = radial_polyline_with_transform(
            11,
            &[
                0.55,
                0.55,
                0.55,
                0.55,
                0.55,
                1.3184567971532413,
                0.9584085075790264,
                0.55,
                0.55,
                0.55,
                0.55,
                0.55,
            ],
            &[
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.8094809229883586,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            ],
            0.0,
            0.0,
            0.0,
        );
        let second = radial_polyline_with_transform(
            11,
            &[
                0.55,
                0.55,
                0.55,
                0.55,
                1.245577180132649,
                0.6548306493289698,
                0.55,
                0.55,
                0.55,
                0.55,
                0.55,
                0.55,
            ],
            &[0.0; 12],
            0.0,
            -2.408158343355632,
            0.7955786457885817,
        );

        assert!(contour_has_slice_events(&first, &second).unwrap());
        let (first_slices, second_slices) = contour_slices(&first, &second).unwrap();

        assert_valid_slice_set(&first_slices, true);
        assert_valid_slice_set(&second_slices, true);
    }

    /// Replay the small arc-triangle fixture with competing split markers and require drawable pieces on each operand.
    #[test]
    fn contour_slices_keep_display_fragments_for_small_arc_triangle() {
        let first = radial_polyline_with_transform(
            3,
            &[
                1.0006825808205817,
                1.0673754962372333,
                0.55,
                0.55,
                0.55,
                0.55,
                0.55,
                0.55,
                0.55,
                0.55,
                0.55,
                0.55,
            ],
            &[
                0.0,
                -0.7886604849578752,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            ],
            0.0,
            0.0,
            0.0,
        );
        let second = radial_polyline_with_transform(
            3,
            &[
                0.55,
                1.2160624638373176,
                0.55,
                0.55,
                0.55,
                0.55,
                0.55,
                0.55,
                0.55,
                0.55,
                0.55,
                0.55,
            ],
            &[0.0; 12],
            3.0610844304447027,
            3.025470516022391,
            0.8196939276745006,
        );

        assert!(contour_has_slice_events(&first, &second).unwrap());
        let (first_slices, second_slices) = contour_slices(&first, &second).unwrap();

        assert_valid_slice_set(&first_slices, true);
        assert_valid_slice_set(&second_slices, true);
    }

    /// Check the display buffer on convex corners from 8° through 172° at distance 0.35.
    #[test]
    fn clipped_offsets_handle_convex_line_line_corners_across_angles() {
        for degrees in [8.0_f64, 15.0, 30.0, 60.0, 90.0, 120.0, 150.0, 172.0] {
            let theta = degrees.to_radians();
            let source = Polyline::closed(&[
                (0.0, 0.0, 0.0),
                (32.0, 0.0, 0.0),
                (32.0 * theta.cos(), 32.0 * theta.sin(), 0.0),
            ]);

            assert_valid_offset_set(&source.offsets_for_display(0.35).unwrap(), true);
        }
    }

    /// Vary the width of a reflex corner and check all surviving display loops at offset 0.8, including complete collapse.
    #[test]
    fn clipped_offsets_handle_reflex_line_line_corners_across_angles() {
        for width in [0.35_f64, 0.75, 1.5, 3.0, 5.0] {
            let source = Polyline::closed(&[
                (0.0, 0.0, 0.0),
                (20.0, 0.0, 0.0),
                (20.0, 12.0, 0.0),
                (10.0 + width, 12.0, 0.0),
                (10.0, 7.0, 0.0),
                (10.0 - width, 12.0, 0.0),
                (0.0, 12.0, 0.0),
            ]);

            assert_valid_offset_set(&source.offsets_for_display(0.8).unwrap(), false);
        }
    }

    /// Check both signs of a 0.75-unit buffer on mixed line and arc fixtures.
    #[test]
    fn clipped_offsets_handle_line_arc_corners() {
        let cases = [
            Polyline::closed(&[
                (0.0, 0.0, 0.0),
                (10.0, 0.0, 0.55),
                (10.0, 8.0, 0.0),
                (0.0, 8.0, 0.0),
            ]),
            Polyline::closed(&[
                (0.0, 0.0, 0.0),
                (14.0, 0.0, -0.45),
                (14.0, 8.0, 0.0),
                (6.5, 3.5, 0.0),
                (0.0, 8.0, 0.35),
            ]),
        ];

        for source in cases {
            assert_valid_offset_set(&source.offsets_for_display(0.75).unwrap(), true);
            assert_valid_offset_set(&source.offsets_for_display(-0.75).unwrap(), true);
        }
    }

    /// Check both signs of a quarter-unit display offset on adjacent arc fixtures.
    #[test]
    fn clipped_offsets_handle_arc_arc_corners() {
        let cases = [
            Polyline::closed(&[
                (0.0, 0.0, 0.25),
                (8.0, 0.0, 0.25),
                (8.0, 8.0, 0.25),
                (0.0, 8.0, 0.25),
            ]),
            Polyline::closed(&[
                (0.0, 0.0, -0.15),
                (9.0, 0.0, 0.35),
                (9.0, 6.0, -0.15),
                (0.0, 6.0, 0.35),
            ]),
        ];

        for source in cases {
            assert_valid_offset_set(&source.offsets_for_display(0.25).unwrap(), true);
            assert_valid_offset_set(&source.offsets_for_display(-0.25).unwrap(), true);
        }
    }

    /// Author an axis-aligned square in the requested traversal for sampled overlay tests.
    fn preview_square(left: f64, bottom: f64, size: f64, clockwise: bool) -> Polyline {
        let mut vertices = [
            (left, bottom, 0.0),
            (left + size, bottom, 0.0),
            (left + size, bottom + size, 0.0),
            (left, bottom + size, 0.0),
        ];
        if clockwise {
            vertices.reverse();
        }
        Polyline::closed(&vertices)
    }

    /// Each nested loop alternates the occupied band. Both annuli and their holes
    /// survive two erosions and importing the sampled output into another operation.
    #[test]
    fn compound_preview_retains_nested_material_and_its_hole() {
        let source = Shape::from_display_winding(vec![
            preview_square(6.0, 6.0, 8.0, false),
            preview_square(8.0, 8.0, 4.0, true),
            preview_square(0.0, 0.0, 20.0, false),
            preview_square(3.0, 3.0, 14.0, true),
        ])
        .unwrap();
        let generations = source.display_offsets(0.25, 2).unwrap();
        assert_eq!(generations.len(), 2);
        for shape in &generations {
            assert!(shape.holes.iter().all(|wire| wire.is_hole));
            assert!(
                shape
                    .to_curve_region()
                    .unwrap_err()
                    .contains("no reusable exact path")
            );
        }
        let resumed = generations[0].offset_once(0.25).unwrap();
        for (step, shape) in [
            (0, &source),
            (1, &generations[0]),
            (2, &generations[1]),
            (2, &resumed),
        ] {
            let region = shape_to_geo(shape).unwrap();
            assert_eq!(region.0.len(), 2);
            assert!(
                region
                    .0
                    .iter()
                    .all(|polygon| polygon.interiors().len() == 1)
            );
            let mut bands: Vec<_> = region
                .0
                .iter()
                .map(|p| {
                    (
                        p.exterior().bounding_rect().unwrap().min().x,
                        p.interiors()[0].bounding_rect().unwrap().min().x,
                    )
                })
                .collect();
            bands.sort_by(|a, b| a.0.total_cmp(&b.0));
            let inset = f64::from(step) * 0.25;
            for ((exterior, hole), (left, hole_left)) in
                bands.into_iter().zip([(0.0, 3.0), (6.0, 8.0)])
            {
                assert!((exterior - left - inset).abs() < 1e-6);
                assert!((hole - hole_left + inset).abs() < 1e-6);
            }
            for (x, inside) in [
                (1.0, true),
                (4.0, false),
                (7.0, true),
                (10.0, false),
                (21.0, false),
            ] {
                assert_eq!(
                    geo::Contains::contains(&region, &geo::Point::new(x, 10.0)),
                    inside,
                    "x={x}"
                );
            }
        }
    }

    /// Crossing and coincident rings contribute once per filled wire. Check
    /// every open cell of the rectangle arrangement in both input orders.
    #[test]
    fn compound_preview_counts_material_and_hole_roles_independently() {
        let squares = [
            (0, 0, 6, 1),
            (3, 0, 6, 1),
            (4, -1, 4, -1),
            (4, 1, 2, -1),
            (10, 1, 2, -1),
            (12, 0, 2, 1),
            (12, 0, 2, -1),
        ];
        for reverse in [false, true] {
            let mut loops = Vec::new();
            for (left, bottom, size, role) in squares {
                let wire = preview_square(left.into(), bottom.into(), size.into(), reverse);
                loops.push(if role > 0 { wire } else { wire.marked_hole() });
            }
            if reverse {
                loops.reverse();
            }
            let region = shape_to_geo(&Shape::from_marked_loops(loops)).unwrap();
            for x in -1..15 {
                for y in -2..8 {
                    let depth: i32 = squares
                        .iter()
                        .filter(|&&(left, bottom, size, _)| {
                            (left..left + size).contains(&x) && (bottom..bottom + size).contains(&y)
                        })
                        .map(|square| square.3)
                        .sum();
                    let point = geo::Point::new(f64::from(x) + 0.5, f64::from(y) + 0.5);
                    assert_eq!(
                        geo::Contains::contains(&region, &point),
                        depth > 0,
                        "{point:?}, depth={depth}"
                    );
                }
            }
        }
    }

    /// Walking the same square twice cancels under the sampled wire's even-odd
    /// rule. Such a hole leaves the occupied material underneath it intact.
    #[test]
    fn compound_preview_resolves_even_odd_fill_before_counting_roles() {
        let single = preview_square(0., 0., 4., false);
        let mut twice = single.clone();
        twice.vertex_data.extend_from_slice(&single.vertex_data);
        let cancelled = shape_to_geo(&Shape::from_materials(vec![twice.clone()])).unwrap();
        assert!(cancelled.0.is_empty());
        let material = shape_to_geo(&Shape::from_marked_loops(vec![
            single.clone(),
            twice.marked_hole(),
        ]))
        .unwrap();
        assert_eq!(material.0.len(), 1);
        assert!(material.0[0].interiors().is_empty());
        assert!(geo::Contains::contains(
            &material,
            &geo::Point::new(2.0, 2.0)
        ));
        let lone_hole = Shape::from_marked_loops(vec![single.marked_hole()]);
        let empty = lone_hole.display_offsets(0., 2).unwrap();
        assert_eq!(empty.len(), 1);
        assert!(empty[0].materials.is_empty() && empty[0].holes.is_empty());
        assert!(empty[0].to_curve_region().is_err());
    }

    /// Translation by an exactly representable distance leaves the sampled area
    /// and traversal-left offset direction unchanged for squares in either traversal.
    #[test]
    fn translated_preview_preserves_area_and_offset_direction() {
        let origin = 2.0_f64.powi(34);
        for clockwise in [false, true] {
            let wire = preview_square(origin, origin, 16.0, clockwise);
            assert_eq!(
                wire.signed_area_estimate().unwrap(),
                if clockwise { -256.0 } else { 256.0 }
            );
            let shapes = wire.display_offsets(1.0, 2).unwrap();
            assert_eq!(shapes.len(), 2);
            for (i, shape) in shapes.iter().enumerate() {
                assert_eq!((shape.materials.len(), shape.holes.len()), (1, 0));
                let bounds = shape_to_geo(shape).unwrap().bounding_rect().unwrap();
                let inset = (i + 1) as f64 * if clockwise { -1.0 } else { 1.0 };
                assert!((bounds.min().x - origin - inset).abs() < 1e-5);
                assert!((bounds.max().x - origin - 16.0 + inset).abs() < 1e-5);
            }
        }
    }

    /// Buffer an outer square with a square hole, requiring surviving material and validating any remaining holes.
    #[test]
    fn shape_offset_clips_between_nearby_loops() {
        let shape = Shape::from_display_winding(vec![
            Polyline::closed(&[
                (0.0, 0.0, 0.0),
                (18.0, 0.0, 0.0),
                (18.0, 10.0, 0.0),
                (0.0, 10.0, 0.0),
            ]),
            Polyline::closed(&[
                (6.0, 3.0, 0.0),
                (6.0, 7.0, 0.0),
                (12.0, 7.0, 0.0),
                (12.0, 3.0, 0.0),
            ]),
        ])
        .unwrap();

        let offset = shape.offset_once(1.25).unwrap();
        assert_valid_offset_set(&offset.materials, true);
        assert_valid_offset_set(&offset.holes, false);
    }

    /// A NaN vertex must report a finite-coordinate diagnostic for contour import, offset and Boolean construction.
    #[test]
    fn non_finite_ui_values_are_reported_before_exact_lifting() {
        let invalid = Polyline::closed(&[(0.0, 0.0, 0.0), (f64::NAN, 0.0, 0.0), (1.0, 1.0, 0.0)]);
        let valid = Polyline::closed(&[(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)]);

        assert!(invalid.to_contour().unwrap_err().contains("must be finite"));
        assert!(
            invalid
                .offsets_for_display(1.0)
                .unwrap_err()
                .contains("must be finite")
        );
        assert!(
            Shape::from_materials(vec![invalid])
                .boolean(&Shape::from_materials(vec![valid]), BooleanMode::Union)
                .unwrap_err()
                .contains("must be finite")
        );
    }

    /// Close a rational quadratic cap with three lines so a missing cap can
    /// otherwise masquerade as an ordinary buffered polygon.
    fn weighted_cap(weights: [f64; 3]) -> Polyline {
        let mut loop_record = rational_lens(0.0, 0.0, 1.0, false);
        for primitive in &mut loop_record.curve_data {
            if let CurvePrimitive::RationalQuadratic {
                start_weight,
                control_weight,
                end_weight,
                ..
            } = primitive
            {
                [*start_weight, *control_weight, *end_weight] = weights;
            }
        }
        loop_record
    }

    /// Reject zero weights and poles both on and between the 24 preview steps.
    /// A negative middle weight with a finite whole chart still buffers.
    #[test]
    fn display_buffer_requires_a_finite_whole_rational_chart() {
        for weights in [[1.0, 0.0, 1.0], [1.0, -1.0, 1.0], [1.0, -4.0, 16.0]] {
            let source = weighted_cap(weights);
            assert!(source.offsets_for_display(-0.01).is_err(), "{weights:?}");
        }
        // At x=0 the cap is near y=-13/30 and the straight base is at y=-0.48.
        // The probe at -0.46 survives a 0.01 erosion. The origin is above the cap.
        let loops = weighted_cap([1.0, -0.25, 1.0])
            .offsets_for_display(-0.01)
            .unwrap();
        assert!(!loops.is_empty());
        let region = shape_to_geo(&Shape::from_marked_loops(loops)).unwrap();
        assert!(geo::Contains::contains(
            &region,
            &geo::Point::new(0.0, -0.46)
        ));
        assert!(!geo::Contains::contains(
            &region,
            &geo::Point::new(0.0, 0.0)
        ));
    }

    /// Invalid editor controls must be reported before preview winding samples the loop.
    #[test]
    fn offset_winding_rejects_a_nonfinite_curve_handle() {
        let mut source = quadratic_lens(0.0, 0.0, 1.0, false);
        source.set_handle(1, f64::NAN, 1.0);
        assert!(
            Shape::from_display_winding(vec![source])
                .unwrap_err()
                .contains("must be finite")
        );
    }

    /// A valid exterior cannot hide a hole with a pole, an open loop, or a
    /// nonfinite buffer distance. Empty geometry remains a valid finite preview.
    #[test]
    fn compound_buffer_propagates_invalid_operand_and_distance() {
        let exterior = Polyline::closed(&[(-3.0, -3.0, 0.0), (3.0, -3.0, 0.0), (0.0, 3.0, 0.0)]);
        let mut shape = Shape::from_materials(vec![exterior]);
        shape.holes.push(weighted_cap([1.0, -4.0, 16.0]));
        assert!(
            shape
                .offset_once(0.25)
                .unwrap_err()
                .contains("finite display bound")
        );
        shape.holes[0].is_closed = false;
        assert!(shape.offset_once(0.25).unwrap_err().contains("closed loop"));
        let empty = Shape::default();
        assert!(
            empty
                .offset_once(f64::NAN)
                .unwrap_err()
                .contains("offset distance")
        );
        assert!(empty.offset_once(1.0).unwrap().into_polylines().is_empty());
    }

    /// Finite inputs can overflow the overlay's coordinate span or its buffered bounds.
    /// A tiny ring can also require a nonfinite binary64-to-grid scale.
    #[test]
    fn overlay_rejects_unrepresentable_grid_bounds() {
        let square = Polyline::closed(&[(0., 0., 0.), (1., 0., 0.), (1., 1., 0.), (0., 1., 0.)]);
        assert!(
            square
                .display_offsets(-f64::MAX, 1)
                .unwrap_err()
                .contains("overlay")
        );
        let thin = Polyline::closed(&[
            (-1e308, 0., 0.),
            (1e308, 0., 0.),
            (1e308, 1e-308, 0.),
            (-1e308, 1e-308, 0.),
        ]);
        assert!(thin.display_offsets(0., 1).unwrap_err().contains("overlay"));
        let tiny = Polyline::closed(&[
            (0., 0., 0.),
            (1e-310, 0., 0.),
            (1e-310, 1e-310, 0.),
            (0., 1e-310, 0.),
        ]);
        assert!(tiny.display_offsets(0., 1).unwrap_err().contains("overlay"));
    }

    /// A sampled buffer around a square has rounded corners. Its displayed straight
    /// chords can feed another preview but cannot reconstruct the exact offset.
    #[test]
    fn sampled_buffer_chords_remain_display_only() {
        let square = Polyline::closed(&[
            (0.0, 0.0, 0.0),
            (4.0, 0.0, 0.0),
            (4.0, 4.0, 0.0),
            (0.0, 4.0, 0.0),
        ]);
        let shape = Shape::from_materials(vec![square.clone()]);
        let buffered = shape.offset_once(-0.5).unwrap();
        assert!(!buffered.materials.is_empty());
        assert!(
            buffered
                .to_curve_region()
                .unwrap_err()
                .contains("no reusable exact path")
        );
        let vanished = buffered.offset_once(100.0).unwrap();
        assert!(vanished.materials.is_empty());
        assert!(
            vanished
                .segmented_for_display()
                .unwrap()
                .to_curve_region()
                .unwrap_err()
                .contains("no reusable exact region")
        );
        assert!(!buffered.offset_once(-0.5).unwrap().materials.is_empty());
        for wire in square.offsets_for_display(-0.5).unwrap() {
            assert!(wire.to_curve_path().is_err());
            assert!(
                wire.to_sampled_polyline(0.04)
                    .unwrap()
                    .to_contour()
                    .is_err()
            );
        }
    }

    /// Crossings of two sampled rectangles yield two overlay points. Corners
    /// shared by consecutive edges of one material produce no extra markers.
    #[test]
    fn buffer_overlay_intersects_only_distinct_display_materials() {
        let first = Polyline::closed(&[
            (0.0, 0.0, 0.0),
            (2.0, 0.0, 0.0),
            (2.0, 2.0, 0.0),
            (0.0, 2.0, 0.0),
        ]);
        let second = Polyline::closed(&[
            (1.0, 1.0, 0.0),
            (3.0, 1.0, 0.0),
            (3.0, 3.0, 0.0),
            (1.0, 3.0, 0.0),
        ]);
        let mut shape = Shape::from_materials(vec![first, second]);
        for wire in &mut shape.materials {
            wire.retain_path(None);
        }
        let mut points = shape.display_material_intersections().unwrap();
        points.sort_by(|a, b| a[0].total_cmp(&b[0]));
        assert_eq!(points, [[1.0, 2.0], [2.0, 1.0]]);
    }

    proptest! {
        #![proptest_config(ProptestConfig {
            cases: 512,
            max_shrink_iters: 128,
            ..ProptestConfig::default()
        })]

        /// Generate radial rings with straight and bulged edges. Validate every surviving display buffer loop.
        #[test]
        fn clipped_offset_fuzzes_line_line_line_arc_and_arc_arc_corners(
            vertex_count in 3_usize..10,
            radius_scale in proptest::collection::vec(0.65_f64..1.35, 10),
            bulge_values in proptest::collection::vec(-0.65_f64..0.65, 10),
            distance in -1.25_f64..1.25,
        ) {
            let distance = if distance.abs() < 0.05 { 0.05 } else { distance };
            let source = radial_fuzz_polyline(vertex_count, &radius_scale, &bulge_values);
            let offsets = source.offsets_for_display(distance).unwrap();
            assert_valid_offset_set(&offsets, false);
        }

        /// Vary the skew and translation of opposing bands, requiring visible slice fragments on both contours.
        #[test]
        fn contour_slices_fuzz_dense_intersection_sets(
            bands in 4_usize..14,
            dx in -1.25_f64..1.25,
            dy in -1.25_f64..1.25,
            first_skew in -0.85_f64..0.85,
            second_skew in -0.85_f64..0.85,
        ) {
            let first = alternating_band_polyline(bands, first_skew, 0.0, 1.0);
            let second = alternating_band_polyline(bands, second_skew + dx, dy, -1.0);

            let (first_slices, second_slices) = contour_slices(&first, &second).unwrap();

            assert_valid_slice_set(&first_slices, true);
            assert_valid_slice_set(&second_slices, true);
        }

        /// Vary radii, bulges and transforms. A pair or self event requires a nonempty overlay on both operands.
        #[test]
        fn contour_slices_fuzz_arc_heavy_display_state(
            vertex_count in 3_usize..12,
            first_radii in proptest::collection::vec(0.55_f64..1.45, 12),
            second_radii in proptest::collection::vec(0.55_f64..1.45, 12),
            first_bulges in proptest::collection::vec(-0.95_f64..0.95, 12),
            second_bulges in proptest::collection::vec(-0.95_f64..0.95, 12),
            dx in -4.0_f64..4.0,
            dy in -4.0_f64..4.0,
            angle_shift in 0.0_f64..0.9,
        ) {
            let first = radial_polyline_with_transform(
                vertex_count,
                &first_radii,
                &first_bulges,
                0.0,
                0.0,
                0.0,
            );
            let second = radial_polyline_with_transform(
                vertex_count,
                &second_radii,
                &second_bulges,
                dx,
                dy,
                angle_shift,
            );

            let first_has_events = contour_has_slice_events(&first, &second).unwrap();
            let (first_slices, second_slices) = contour_slices(&first, &second).unwrap();

            assert_valid_slice_set(&first_slices, first_has_events);
            assert_valid_slice_set(&second_slices, first_has_events);
        }
    }

    /// Recreate the default closed line-and-arc article outline as legacy editor vertices.
    fn default_article_polyline() -> Polyline {
        Polyline::closed(&[
            (10.0, 10.0, -0.5),
            (8.0, 9.0, 0.374794619217547),
            (21.0, 0.0, 0.0),
            (23.0, 0.0, 1.0),
            (32.0, 0.0, -0.5),
            (28.0, 0.0, 0.5),
            (39.0, 21.0, 0.0),
            (28.0, 12.0, 0.5),
        ])
    }

    /// Build the radial generator at its default translation and angular phase.
    fn radial_fuzz_polyline(
        vertex_count: usize,
        radius_scale: &[f64],
        bulge_values: &[f64],
    ) -> Polyline {
        radial_polyline_with_transform(vertex_count, radius_scale, bulge_values, 0.0, 0.0, 0.0)
    }

    /// Place vertices at equal angular steps with independently scaled radii. Every fourth edge is straight. The others use the supplied bulges.
    fn radial_polyline_with_transform(
        vertex_count: usize,
        radius_scale: &[f64],
        bulge_values: &[f64],
        dx: f64,
        dy: f64,
        angle_shift: f64,
    ) -> Polyline {
        let vertices: Vec<_> = (0..vertex_count)
            .map(|index| {
                let angle =
                    angle_shift + index as f64 * std::f64::consts::TAU / vertex_count as f64;
                let radius = 12.0 * radius_scale[index];
                let bulge = if index % 4 == 0 {
                    0.0
                } else {
                    bulge_values[index]
                };
                (dx + radius * angle.cos(), dy + radius * angle.sin(), bulge)
            })
            .collect();
        Polyline::closed(&vertices)
    }

    /// Check for any cross-contour or self event that would require the fixture to display pieces.
    fn contour_has_slice_events(first: &Polyline, second: &Polyline) -> Result<bool, String> {
        let first = first.to_contour()?;
        let second = second.to_contour()?;
        Ok(!preview(|| first.intersect_contour(&second))
            .map_err(|error| error.to_string())?
            .is_empty()
            || !preview(|| first.intersect_self())
                .map_err(|error| error.to_string())?
                .is_empty()
            || !preview(|| second.intersect_self())
                .map_err(|error| error.to_string())?
                .is_empty())
    }

    /// Build a closed zigzag band contour with alternating upper and lower vertices and the supplied skew.
    fn alternating_band_polyline(
        bands: usize,
        skew: f64,
        y_offset: f64,
        direction: f64,
    ) -> Polyline {
        let mut vertices = Vec::with_capacity(bands * 2 + 2);
        let height = 18.0;
        let step = 2.0;
        vertices.push((0.0, y_offset, 0.0));
        for index in 0..=bands {
            let x = index as f64 * step;
            let top_x = x + skew * (index as f64 / bands.max(1) as f64);
            if index % 2 == 0 {
                vertices.push((top_x, y_offset + direction * height, 0.0));
            } else {
                vertices.push((x - skew, y_offset - direction * height * 0.12, 0.0));
            }
        }
        vertices.push((bands as f64 * step + 1.5, y_offset, 0.0));
        Polyline::closed(&vertices)
    }

    /// Check each open fragment has usable endpoints and visible sampled extent. Optionally require at least one fragment.
    fn assert_valid_slice_set(slices: &[Polyline], require_non_empty: bool) {
        if require_non_empty {
            assert!(!slices.is_empty(), "expected at least one slice");
        }

        for slice in slices {
            assert!(!slice.is_closed(), "slices should be open fragments");
            assert!(
                slice.vertex_data.len() >= 2,
                "slice fragments should have at least two vertices"
            );
            for vertex in &slice.vertex_data {
                assert!(vertex.x.is_finite(), "slice vertex x must be finite");
                assert!(vertex.y.is_finite(), "slice vertex y must be finite");
                assert!(
                    vertex.bulge.is_finite(),
                    "slice vertex bulge must be finite"
                );
            }
            let points = slice.sample_points(SAMPLE_STEP).unwrap();
            assert!(
                points.len() >= 2,
                "slice sampling should retain at least two points"
            );
            assert!(
                points
                    .windows(2)
                    .any(|pair| !nearly_same_point(pair[0], pair[1])),
                "slice should not collapse to a zero-length display fragment"
            );
        }
    }

    /// Require closed rings of measurable display area with at least three vertices and no sampled self-intersections. Emptiness is caller-selected.
    fn assert_valid_offset_set(polylines: &[Polyline], require_non_empty: bool) {
        if require_non_empty {
            assert!(
                !polylines.is_empty(),
                "expected at least one clipped offset loop"
            );
        }

        for polyline in polylines {
            assert!(polyline.is_closed(), "offset loops must be closed");
            assert!(
                polyline.vertex_data.len() >= 3,
                "offset loops must have at least three vertices"
            );
            assert!(
                polyline.signed_area_estimate().unwrap().abs() > MIN_DISPLAY_LOOP_AREA,
                "offset loops must enclose measurable area"
            );
            assert!(
                !sampled_polyline_has_self_intersections(polyline),
                "offset loop should be clipped to simple sampled linework: {polyline:?}"
            );
        }
    }

    /// Close the sampled linework if needed and test all nonadjacent segment pairs for a displayed self-contact.
    fn sampled_polyline_has_self_intersections(polyline: &Polyline) -> bool {
        let mut points = polyline.sample_points(SAMPLE_STEP).unwrap();
        points.dedup_by(|a, b| nearly_same_point(*a, *b));
        if points.len() < 4 {
            return false;
        }
        if !nearly_same_point(points[0], *points.last().unwrap()) {
            points.push(points[0]);
        }

        let segment_count = points.len() - 1;
        for first in 0..segment_count {
            for second in (first + 1)..segment_count {
                if sampled_segments_are_adjacent(first, second, segment_count) {
                    continue;
                }
                if sampled_segments_intersect(
                    points[first],
                    points[first + 1],
                    points[second],
                    points[second + 1],
                ) {
                    return true;
                }
            }
        }

        false
    }

    /// Recognize consecutive indices and the wraparound joint of the sampled closed loop.
    fn sampled_segments_are_adjacent(first: usize, second: usize, len: usize) -> bool {
        first.abs_diff(second) == 1 || (first == 0 && second + 1 == len)
    }

    /// Test overlapping boxes, near-collinear endpoint incidence and opposite orientation signs on display samples.
    fn sampled_segments_intersect(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
        if !sampled_boxes_overlap(a, b, c, d) {
            return false;
        }

        let ab_c = orient(a, b, c);
        let ab_d = orient(a, b, d);
        let cd_a = orient(c, d, a);
        let cd_b = orient(c, d, b);

        if ab_c.abs() <= GEOM_EPS && point_on_sampled_segment(c, a, b) {
            return true;
        }
        if ab_d.abs() <= GEOM_EPS && point_on_sampled_segment(d, a, b) {
            return true;
        }
        if cd_a.abs() <= GEOM_EPS && point_on_sampled_segment(a, c, d) {
            return true;
        }
        if cd_b.abs() <= GEOM_EPS && point_on_sampled_segment(b, c, d) {
            return true;
        }

        (ab_c > GEOM_EPS) != (ab_d > GEOM_EPS) && (cd_a > GEOM_EPS) != (cd_b > GEOM_EPS)
    }

    /// Compare both coordinate intervals with the sampled-geometry tolerance.
    fn sampled_boxes_overlap(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
        a[0].min(b[0]) <= c[0].max(d[0]) + GEOM_EPS
            && c[0].min(d[0]) <= a[0].max(b[0]) + GEOM_EPS
            && a[1].min(b[1]) <= c[1].max(d[1]) + GEOM_EPS
            && c[1].min(d[1]) <= a[1].max(b[1]) + GEOM_EPS
    }

    /// Check inclusion in the padded rectangular bounds of a segment after a separate collinearity test.
    fn point_on_sampled_segment(point: [f64; 2], start: [f64; 2], end: [f64; 2]) -> bool {
        point[0] >= start[0].min(end[0]) - GEOM_EPS
            && point[0] <= start[0].max(end[0]) + GEOM_EPS
            && point[1] >= start[1].min(end[1]) - GEOM_EPS
            && point[1] <= start[1].max(end[1]) + GEOM_EPS
    }

    /// Evaluate the signed binary64 determinant of two displacements from the first sample.
    fn orient(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
        (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    }

    /// Compare both plotting coordinates against the sampled-geometry tolerance.
    fn nearly_same_point(first: [f64; 2], second: [f64; 2]) -> bool {
        (first[0] - second[0]).abs() <= GEOM_EPS && (first[1] - second[1]).abs() <= GEOM_EPS
    }
}
