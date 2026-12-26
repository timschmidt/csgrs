//! Blueprint and exploded-view line drawing reports.
//!
//! Hidden-line drawing follows Appel's quantitative invisibility for line
//! drawings of solids ("The Notion of Quantitative Invisibility and the Machine
//! Rendering of Solids," *Proceedings of the 1967 22nd ACM National Conference*,
//! 1967), bounded to orthographic views and to comparisons `hyperlimit` can
//! decide. The axis-aligned pass classifies projected box outlines; these are
//! bounds drawings, not silhouettes of the enclosed meshes. The mesh pass has
//! the splitting and evidence limitations documented by
//! [`crate::parts::blueprint_from_posed_mesh`]. Status names and authored
//! certainty labels do not by themselves certify a complete drawing.

use crate::errors::ValidationError;
use hyperlattice::{Aabb, Point2, Point3, Real};
use std::fmt::Write;

#[cfg(feature = "attributed")]
use crate::AttributedMesh;

use super::metadata::{AssemblyFlag, GeometryCertainty, PartMetadata};
use super::scalar::{real_cmp, real_eq, real_ge, real_gt, real_le, real_lt};

/// Orthographic projection used for blueprint extraction.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BlueprintProjection {
    /// X/Y drawing, depth along Z. Larger Z is nearer.
    Front,
    /// X/Z drawing, depth along Y. Larger Y is nearer.
    Top,
    /// Y/Z drawing, depth along X. Larger X is nearer.
    Right,
}

/// Projected rectangle plus depth interval.
/// Public fields are unchecked; bounds consumers assume ordered endpoints.
#[derive(Clone, Debug, PartialEq)]
pub struct ProjectedRect {
    /// Minimum projected x.
    pub min_x: Real,
    /// Minimum projected y.
    pub min_y: Real,
    /// Maximum projected x.
    pub max_x: Real,
    /// Maximum projected y.
    pub max_y: Real,
    /// Nearest depth endpoint under the chosen orthographic view.
    pub front_depth: Real,
    /// Farthest depth endpoint under the chosen orthographic view.
    pub back_depth: Real,
}

/// Display style chosen for a blueprint edge.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BlueprintEdgeStyle {
    /// Draw as a visible solid line.
    Visible,
    /// Draw as a dashed hidden line.
    HiddenDashed,
    /// Suppress the line entirely.
    Suppressed,
    /// Visibility is unresolved.
    Unknown,
    /// Explode guide. Occlusion may replace this with a hidden style.
    Guide,
    /// Dimension or witness line.
    Dimension,
}

/// Status of the occlusion decision.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BlueprintOcclusionStatus {
    /// Box projection/depth comparisons chose the style under the bounds-pass assumptions.
    ExactAabb,
    /// A covering rectangle has overlapping depth intervals, leaving visibility unresolved.
    /// Emitted after projected splitting; further planar splitting alone need not resolve it.
    PartialOverlapNeedsSplit,
    /// The part is deliberately not exploded. Visibility is decided separately.
    /// Available vocabulary; the current bounds/mesh passes do not emit this status.
    NoExplodeFlag,
    /// The source did not include an installation or explode vector.
    /// Available vocabulary; the bounds pass currently reports this only in blocker text.
    MissingInstallationVector,
    /// A placement or explode vector could not be applied.
    /// Available vocabulary; the current mesh pass reports placement failures in blocker text.
    InvalidInstallationVector,
    /// A `hyperlimit` comparison did not decide the style.
    UndecidedComparison,
    /// A feature-edge or guide piece received a decided midpoint classification.
    /// Does not prove visibility is constant across an unsplit depth crossing.
    ExactMesh,
    /// Nonmanifold incidence or a failed/undecided dihedral or cover test leaves the edge unknown.
    UndecidedMesh,
    /// The segment is a dimension or witness, not an occluded solid edge.
    DrawingEntity,
}

/// Drawing status and explanatory notes, without retained predicate receipts or replay proofs.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct OcclusionEvidence {
    /// Decision status.
    pub status: BlueprintOcclusionStatus,
    /// Explanations or blockers; descriptive text is not an independently checked certificate.
    pub notes: Vec<String>,
}

/// An oriented stroke in the view's native orthographic coordinates.
/// A part or annotation supplies the handle. Display conversion happens at export.
#[derive(Clone, Debug, PartialEq)]
pub struct BlueprintEdge {
    /// Source part handle.
    pub part_handle: String,
    /// Exact drawing coordinates at the start of traversal.
    pub start: Point2,
    /// Exact drawing coordinates at the end of traversal.
    pub end: Point2,
    /// Drawing style.
    pub style: BlueprintEdgeStyle,
    /// Evidence for the style.
    pub evidence: OcclusionEvidence,
}

/// Blueprint line drawing for one pose.
#[derive(Clone, Debug, PartialEq)]
pub struct BlueprintView {
    /// Projection used for this view.
    pub projection: BlueprintProjection,
    /// Whether this is the requested exploded view; offsets may be absent or suppressed.
    pub exploded: bool,
    /// Edges in deterministic source order.
    pub edges: Vec<BlueprintEdge>,
}

/// Drawing views plus diagnostic text and a separate authored-geometry label.
/// The bounds pass fills both views; the posed-mesh pass fills only the requested
/// pose and leaves the other empty. A report can retain partial output with blockers.
#[derive(Clone, Debug, PartialEq)]
pub struct BlueprintReport {
    /// Assembled pose.
    pub assembled: BlueprintView,
    /// Exploded pose.
    pub exploded: BlueprintView,
    /// Report-level blockers; per-edge unknown statuses need not add a message here.
    pub blockers: Vec<String>,
    /// Geometry label, not a visibility receipt. The mesh pass takes the weakest
    /// encountered node label, including nodes whose geometry is absent/rejected;
    /// the bounds pass currently returns `NativeExactCsg` regardless of input labels.
    pub certainty: GeometryCertainty,
}

/// One axis-aligned part submitted to the box blueprint pass.
#[derive(Clone, Debug)]
pub struct BoundsPart {
    /// Handle used to skip self-occlusion; distinct parts must use distinct handles.
    pub handle: String,
    /// Authored bounds; ordering and enclosure of any underlying mesh are not validated here.
    pub bounds: Aabb,
    /// Installation and explode metadata.
    pub metadata: PartMetadata,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
/// Separation of a candidate depth interval from the target's interval.
enum DepthRelation {
    /// Candidate back is at or ahead of target front, including equality.
    InFront,
    /// Target back is at or ahead of candidate front, after the first test was false.
    Behind,
    /// Neither whole-interval separation holds.
    Ambiguous,
    /// A consumed strict scalar comparison was unresolved.
    Undecided,
}

impl ProjectedRect {
    /// Returns minimum/minimum, maximum/minimum, maximum/maximum and minimum/maximum.
    /// This is counterclockwise only for ordered, nondegenerate bounds.
    fn corners(&self) -> [Point2; 4] {
        [
            Point2 {
                x: self.min_x.clone(),
                y: self.min_y.clone(),
            },
            Point2 {
                x: self.max_x.clone(),
                y: self.min_y.clone(),
            },
            Point2 {
                x: self.max_x.clone(),
                y: self.max_y.clone(),
            },
            Point2 {
                x: self.min_x.clone(),
                y: self.max_y.clone(),
            },
        ]
    }

    /// Joins consecutive corners and closes the rectangle, retaining degenerate edges.
    fn edges(&self) -> [(Point2, Point2); 4] {
        let corners = self.corners();
        [
            (corners[0].clone(), corners[1].clone()),
            (corners[1].clone(), corners[2].clone()),
            (corners[2].clone(), corners[3].clone()),
            (corners[3].clone(), corners[0].clone()),
        ]
    }
}

/// Builds assembled and exploded blueprint reports from CSG part meshes.
/// Uses only the first face's metadata and native bounding box for each mesh;
/// does not check that metadata is uniform or the mesh fills that box. Missing
/// metadata, empty bounds or a bounding-box error produces blockers and discards
/// all drawings, including otherwise usable inputs. Error categories are flattened.
/// Successful inputs use [`blueprint_from_bounds`], including its certainty limits.
#[cfg(feature = "attributed")]
pub fn blueprint_from_aabb_parts(
    parts: &[AttributedMesh<PartMetadata>],
    projection: BlueprintProjection,
    suppress_hidden: bool,
) -> BlueprintReport {
    let mut bounds_parts = Vec::with_capacity(parts.len());
    let mut blockers = Vec::new();
    for (index, mesh) in parts.iter().enumerate() {
        let Some(metadata) = mesh.face_metadata().first().cloned() else {
            blockers.push(format!("part at input index {index} has no face metadata"));
            continue;
        };
        let Ok(Some(bounds)) = crate::solid::bounding_box(mesh.geometry()) else {
            blockers.push(format!(
                "{} has no certifiable exact axis-aligned bounds",
                metadata.handle
            ));
            continue;
        };
        bounds_parts.push(BoundsPart {
            handle: metadata.handle.clone(),
            bounds,
            metadata,
        });
    }
    if !blockers.is_empty() {
        return empty_report(projection, blockers);
    }
    blueprint_from_bounds(&bounds_parts, projection, suppress_hidden)
}

/// Builds assembled and exploded reports from exact part bounds.
/// Draws four projected rectangle edges per part before splitting/merging, not
/// all twelve spatial box edges or the source mesh's outline. Requires ordered
/// bounds and distinct handles; neither is validated. A covering box whose back
/// depth equals the target's front is treated as in front (`>=`, not `>`).
///
/// Missing installation metadata adds a blocker unless `NoExplode` is set.
/// Exploded bounds use only `explode_offset`; absent/suppressed offsets leave
/// the box in place. Direction, pose hints, guide and propagation metadata are
/// not consumed. Unknown edges retain their status even when hidden lines are
/// suppressed. The report label is always `NativeExactCsg`, including empty
/// input; inherited metadata certainty and unknown drawing decisions are not
/// folded into it. No total-work, allocation or cancellation budget is enforced.
pub fn blueprint_from_bounds(
    parts: &[BoundsPart],
    projection: BlueprintProjection,
    suppress_hidden: bool,
) -> BlueprintReport {
    let mut blockers = Vec::new();
    for part in parts {
        let interface = &part.metadata.interface;
        if interface.documentation.installation.is_none()
            && !interface
                .documentation
                .flags
                .contains(&AssemblyFlag::NoExplode)
        {
            blockers.push(format!("{} missing installation vector", part.handle));
        }
    }
    let assembled = blueprint_view_from_bounds(parts, projection, false, suppress_hidden);
    let exploded = blueprint_view_from_bounds(parts, projection, true, suppress_hidden);
    BlueprintReport {
        assembled,
        exploded,
        blockers,
        certainty: GeometryCertainty::NativeExactCsg,
    }
}

#[cfg(feature = "attributed")]
/// Returns both requested projection slots empty with `Missing` certainty and supplied blockers.
const fn empty_report(
    projection: BlueprintProjection,
    blockers: Vec<String>,
) -> BlueprintReport {
    BlueprintReport {
        assembled: BlueprintView {
            projection,
            exploded: false,
            edges: Vec::new(),
        },
        exploded: BlueprintView {
            projection,
            exploded: true,
            edges: Vec::new(),
        },
        blockers,
        certainty: GeometryCertainty::Missing,
    }
}

/// Projects one assembled/exploded bounds set and classifies rectangle edges in input order.
/// Each edge is split independently; coincident edges across parts are not deduplicated.
fn blueprint_view_from_bounds(
    parts: &[BoundsPart],
    projection: BlueprintProjection,
    exploded: bool,
    suppress_hidden: bool,
) -> BlueprintView {
    let rects = parts
        .iter()
        .map(|part| {
            let bounds = if exploded {
                exploded_bounds(part)
            } else {
                part.bounds.clone()
            };
            (part, project_aabb(&bounds, projection))
        })
        .collect::<Vec<_>>();
    let mut edges = Vec::new();
    for (part, rect) in &rects {
        for (start, end) in rect.edges() {
            edges.extend(split_bounds_edge(
                part,
                rect,
                &start,
                &end,
                &rects,
                suppress_hidden,
            ));
        }
    }
    BlueprintView {
        projection,
        exploded,
        edges,
    }
}

/// Applies the installation's stored explode offset unless `NoExplode` is set.
/// Missing installation keeps the original bounds; direction/other flags are ignored.
fn exploded_bounds(part: &BoundsPart) -> Aabb {
    if part
        .metadata
        .interface
        .documentation
        .flags
        .contains(&AssemblyFlag::NoExplode)
    {
        return part.bounds.clone();
    }
    let Some(installation) = &part.metadata.interface.documentation.installation else {
        return part.bounds.clone();
    };
    translate_aabb(&part.bounds, &installation.explode_offset)
}

/// Adds the exact offset to both corners without validating bounds or metadata.
fn translate_aabb(bounds: &Aabb, offset: &hyperlattice::Vector3) -> Aabb {
    Aabb::new(
        Point3::new(
            bounds.mins.x.clone() + offset.0[0].clone(),
            bounds.mins.y.clone() + offset.0[1].clone(),
            bounds.mins.z.clone() + offset.0[2].clone(),
        ),
        Point3::new(
            bounds.maxs.x.clone() + offset.0[0].clone(),
            bounds.maxs.y.clone() + offset.0[1].clone(),
            bounds.maxs.z.clone() + offset.0[2].clone(),
        ),
    )
}

/// Selects XY/Z, XZ/Y or YZ/X coordinates/depth directly from authored bounds.
/// Larger depth is nearer; no coordinate ordering or geometry check is performed.
pub(super) fn project_aabb(bounds: &Aabb, projection: BlueprintProjection) -> ProjectedRect {
    match projection {
        BlueprintProjection::Front => ProjectedRect {
            min_x: bounds.mins.x.clone(),
            min_y: bounds.mins.y.clone(),
            max_x: bounds.maxs.x.clone(),
            max_y: bounds.maxs.y.clone(),
            front_depth: bounds.maxs.z.clone(),
            back_depth: bounds.mins.z.clone(),
        },
        BlueprintProjection::Top => ProjectedRect {
            min_x: bounds.mins.x.clone(),
            min_y: bounds.mins.z.clone(),
            max_x: bounds.maxs.x.clone(),
            max_y: bounds.maxs.z.clone(),
            front_depth: bounds.maxs.y.clone(),
            back_depth: bounds.mins.y.clone(),
        },
        BlueprintProjection::Right => ProjectedRect {
            min_x: bounds.mins.y.clone(),
            min_y: bounds.mins.z.clone(),
            max_x: bounds.maxs.y.clone(),
            max_y: bounds.maxs.z.clone(),
            front_depth: bounds.maxs.x.clone(),
            back_depth: bounds.mins.x.clone(),
        },
    }
}

/// Selects XY/Z, XZ/Y or YZ/X drawing coordinates/depth without numeric projection loss.
pub(super) fn project_point(
    point: &Point3,
    projection: BlueprintProjection,
) -> (Point2, Real) {
    match projection {
        BlueprintProjection::Front => (
            Point2 {
                x: point.x.clone(),
                y: point.y.clone(),
            },
            point.z.clone(),
        ),
        BlueprintProjection::Top => (
            Point2 {
                x: point.x.clone(),
                y: point.z.clone(),
            },
            point.y.clone(),
        ),
        BlueprintProjection::Right => (
            Point2 {
                x: point.y.clone(),
                y: point.z.clone(),
            },
            point.x.clone(),
        ),
    }
}

/// Splits at other-handle rectangle coordinate crossings and classifies interval midpoints.
/// A failed split/order returns one unknown original edge. Successful neighboring
/// pieces may merge by handle/style/status, retaining only the earlier note.
fn split_bounds_edge(
    part: &BoundsPart,
    rect: &ProjectedRect,
    start: &Point2,
    end: &Point2,
    all_rects: &[(&BoundsPart, ProjectedRect)],
    suppress_hidden: bool,
) -> Vec<BlueprintEdge> {
    let mut parameters = vec![Real::zero(), Real::one()];
    for (other, other_rect) in all_rects {
        if other.handle == part.handle {
            continue;
        }
        if !push_split_parameters(&mut parameters, start, end, other_rect) {
            return vec![edge(
                &part.handle,
                start,
                end,
                BlueprintEdgeStyle::Unknown,
                BlueprintOcclusionStatus::UndecidedComparison,
                "split parameters are undecided",
            )];
        }
    }
    if !sort_unique_parameters(&mut parameters) {
        return vec![edge(
            &part.handle,
            start,
            end,
            BlueprintEdgeStyle::Unknown,
            BlueprintOcclusionStatus::UndecidedComparison,
            "split parameters could not be ordered",
        )];
    }
    let mut pieces = Vec::new();
    for pair in parameters.windows(2) {
        if real_eq(&pair[0], &pair[1]) == Some(true) {
            continue;
        }
        let parameter = midpoint_parameter(&pair[0], &pair[1]);
        let point = lerp_projected(start, end, &parameter);
        let (style, status, note) =
            classify_bounds_point(&point, rect, all_rects, &part.handle, suppress_hidden);
        let piece_start = lerp_projected(start, end, &pair[0]);
        let piece_end = lerp_projected(start, end, &pair[1]);
        push_merged(
            &mut pieces,
            edge(&part.handle, &piece_start, &piece_end, style, status, note),
        );
    }
    pieces
}

/// Classifies one point against other-handle closed rectangles and depth intervals.
/// Returns on the first decided cover or undecided test, so an early uncertainty
/// can precede a later covering box. Depth overlap is remembered if neither occurs.
/// The emitted "strictly nearer" note includes equality in the actual depth test.
fn classify_bounds_point(
    point: &Point2,
    target: &ProjectedRect,
    all_rects: &[(&BoundsPart, ProjectedRect)],
    handle: &str,
    suppress_hidden: bool,
) -> (BlueprintEdgeStyle, BlueprintOcclusionStatus, &'static str) {
    let mut ambiguous = false;
    for (other, other_rect) in all_rects {
        if other.handle == handle {
            continue;
        }
        match point_in_rect(point, other_rect) {
            Some(false) => {},
            Some(true) => match depth_relation(target, other_rect) {
                DepthRelation::InFront => {
                    return (
                        if suppress_hidden {
                            BlueprintEdgeStyle::Suppressed
                        } else {
                            BlueprintEdgeStyle::HiddenDashed
                        },
                        BlueprintOcclusionStatus::ExactAabb,
                        "covered by a strictly nearer box",
                    );
                },
                DepthRelation::Behind => {},
                DepthRelation::Ambiguous => ambiguous = true,
                DepthRelation::Undecided => {
                    return (
                        BlueprintEdgeStyle::Unknown,
                        BlueprintOcclusionStatus::UndecidedComparison,
                        "depth comparison is undecided",
                    );
                },
            },
            None => {
                return (
                    BlueprintEdgeStyle::Unknown,
                    BlueprintOcclusionStatus::UndecidedComparison,
                    "projected bounds comparison is undecided",
                );
            },
        }
    }
    if ambiguous {
        (
            BlueprintEdgeStyle::Unknown,
            BlueprintOcclusionStatus::PartialOverlapNeedsSplit,
            "projected boxes overlap in depth",
        )
    } else {
        (
            BlueprintEdgeStyle::Visible,
            BlueprintOcclusionStatus::ExactAabb,
            "no nearer covering box",
        )
    }
}

/// Tests candidate-back >= target-front first, then the reversed whole-interval relation.
/// Endpoint equality counts as separation; zero-thickness equal intervals prefer `InFront`.
fn depth_relation(target: &ProjectedRect, candidate: &ProjectedRect) -> DepthRelation {
    match real_ge(&candidate.back_depth, &target.front_depth) {
        Some(true) => DepthRelation::InFront,
        Some(false) => match real_ge(&target.back_depth, &candidate.front_depth) {
            Some(true) => DepthRelation::Behind,
            Some(false) => DepthRelation::Ambiguous,
            None => DepthRelation::Undecided,
        },
        None => DepthRelation::Undecided,
    }
}

/// Tests closed-rectangle membership with short-circuit comparisons in X then Y.
/// Returns `None` only for an undecided comparison actually reached.
fn point_in_rect(point: &Point2, rect: &ProjectedRect) -> Option<bool> {
    Some(
        real_le(&rect.min_x, &point.x)?
            && real_le(&point.x, &rect.max_x)?
            && real_le(&rect.min_y, &point.y)?
            && real_le(&point.y, &rect.max_y)?,
    )
}

/// Appends open-segment crossings of both X and Y bounds, including redundant cuts.
/// Does not test the other coordinate. Failure can leave already-appended parameters;
/// the caller discards that partial split list.
fn push_split_parameters(
    parameters: &mut Vec<Real>,
    start: &Point2,
    end: &Point2,
    rect: &ProjectedRect,
) -> bool {
    for value in [&rect.min_x, &rect.max_x] {
        match parameter_along(&start.x, &end.x, value) {
            AxisHit::Miss => {},
            AxisHit::Split(parameter) => parameters.push(parameter),
            AxisHit::Undecided => return false,
        }
    }
    for value in [&rect.min_y, &rect.max_y] {
        match parameter_along(&start.y, &end.y, value) {
            AxisHit::Miss => {},
            AxisHit::Split(parameter) => parameters.push(parameter),
            AxisHit::Undecided => return false,
        }
    }
    true
}

/// Result of intersecting one scalar segment coordinate with a bound value.
enum AxisHit {
    /// Constant coordinate or a decided crossing outside the open parameter interval.
    Miss,
    /// Interior crossing selected by the scalar axis equation.
    Split(
        /// Exact parameter strictly between zero and one.
        Real,
    ),
    /// Sign/order was unresolved or native division failed.
    Undecided,
}

/// Solves `(value - start) / (end - start)` and admits only `0 < t < 1`.
/// A constant coordinate is a miss even when equal to the bound. Both parameter
/// comparisons are evaluated, and any undecided result makes the hit undecided.
fn parameter_along(start: &Real, end: &Real, value: &Real) -> AxisHit {
    let span = end - start;
    match real_eq(&span, &Real::zero()) {
        Some(true) => AxisHit::Miss,
        None => AxisHit::Undecided,
        Some(false) => {
            let Ok(parameter) = (value - start) / &span else {
                return AxisHit::Undecided;
            };
            match (
                real_gt(&parameter, &Real::zero()),
                real_lt(&parameter, &Real::one()),
            ) {
                (Some(true), Some(true)) => AxisHit::Split(parameter),
                (Some(_), Some(_)) => AxisHit::Miss,
                _ => AxisHit::Undecided,
            }
        },
    }
}

/// Preflights all parameter pairs, sorts with repeated strict comparisons, then deduplicates.
/// Returns false before mutation on failed preflight; sorting expects those decisions
/// to remain available. Undecided equality during deduplication retains both entries.
fn sort_unique_parameters(parameters: &mut Vec<Real>) -> bool {
    for (index, left) in parameters.iter().enumerate() {
        for right in parameters.iter().skip(index + 1) {
            if real_cmp(left, right).is_none() {
                return false;
            }
        }
    }
    parameters.sort_by(|left, right| {
        real_cmp(left, right).expect("every split parameter comparison was decided")
    });
    parameters.dedup_by(|left, right| real_eq(left, right) == Some(true));
    true
}

/// Computes the native arithmetic midpoint using the known nonzero divisor two.
fn midpoint_parameter(start: &Real, end: &Real) -> Real {
    let two = Real::from(2);
    ((start.clone() + end.clone()) / &two).expect("two is nonzero")
}

/// Applies componentwise affine interpolation without restricting the parameter.
pub(super) fn lerp_projected(start: &Point2, end: &Point2, parameter: &Real) -> Point2 {
    Point2 {
        x: &start.x + (&end.x - &start.x) * parameter,
        y: &start.y + (&end.y - &start.y) * parameter,
    }
}

/// Copies endpoints/handle and attaches the caller's style/status plus one explanatory note.
/// Does not establish the claimed status or validate geometry.
pub(super) fn edge(
    handle: &str,
    start: &Point2,
    end: &Point2,
    style: BlueprintEdgeStyle,
    status: BlueprintOcclusionStatus,
    note: &str,
) -> BlueprintEdge {
    BlueprintEdge {
        part_handle: handle.to_string(),
        start: start.clone(),
        end: end.clone(),
        style,
        evidence: OcclusionEvidence {
            status,
            notes: vec![note.to_string()],
        },
    }
}

/// Extends the last edge on matching handle/style/status and proved endpoint equality.
/// Keeps its original notes. Assumes consecutive pieces of one support; collinearity
/// and traversal equivalence are not checked by this drawing-only helper.
fn push_merged(edges: &mut Vec<BlueprintEdge>, next: BlueprintEdge) {
    if let Some(previous) = edges.last_mut()
        && previous.part_handle == next.part_handle
        && previous.style == next.style
        && previous.evidence.status == next.evidence.status
        && real_eq(&previous.end.x, &next.start.x) == Some(true)
        && real_eq(&previous.end.y, &next.start.y) == Some(true)
    {
        previous.end = next.end;
        return;
    }
    edges.push(next);
}

/// Renders unsuppressed strokes in drawing order as SVG, keeping Y unchanged.
///
/// Converts each endpoint once to finite lossy binary64. The view box adds
/// one drawing unit per side where representable. A collapsed axis expands
/// to its finite floating-point neighbors. An empty drawing uses a unit box.
/// An unavailable coordinate or unrepresentable span returns
/// [`ValidationError::UnsupportedPrimitive`] without publishing partial SVG.
///
/// Fixed line styles carry no handles, notes, exact definitions or certainty.
/// The display conversion has no fidelity or topology guarantee. String
/// allocations are outside the checked geometry resource budget.
pub fn export_blueprint_svg(view: &BlueprintView) -> Result<String, ValidationError> {
    let display = |point: &Point2| {
        point
            .to_f64_array_lossy()
            .ok_or(ValidationError::UnsupportedPrimitive {
                reason: "blueprint coordinate has no finite binary64 display value",
            })
    };
    let mut svg = String::new();
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for edge in &view.edges {
        if edge.style == BlueprintEdgeStyle::Suppressed {
            continue;
        }
        let [x1, y1] = display(&edge.start)?;
        let [x2, y2] = display(&edge.end)?;
        min_x = min_x.min(x1).min(x2);
        min_y = min_y.min(y1).min(y2);
        max_x = max_x.max(x1).max(x2);
        max_y = max_y.max(y1).max(y2);
        let (stroke, dash) = svg_style(edge.style);
        write!(svg, "<line x1=\"{x1}\" y1=\"{y1}\" x2=\"{x2}\" y2=\"{y2}\" stroke=\"{stroke}\" stroke-width=\"0.05\"")
            .expect("writing scalar values to a String cannot fail");
        if let Some(pattern) = dash {
            write!(svg, " stroke-dasharray=\"{pattern}\"")
                .expect("writing text to a String cannot fail");
        }
        svg.push_str("/>\n");
    }
    if svg.is_empty() {
        return Ok(empty_svg());
    }
    let (min_x, width) = svg_axis(min_x, max_x)?;
    let (min_y, height) = svg_axis(min_y, max_y)?;
    svg.insert_str(0, &format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"{min_x} {min_y} {width} {height}\">\n"
    ));
    svg.push_str("</svg>\n");
    Ok(svg)
}

/// Derives an origin and positive extent from ordered finite display extrema.
/// When both margins round away at one coordinate, expand by one floating-point
/// step on each available side. Opposite finite limits may still overflow.
fn svg_axis(min: f64, max: f64) -> Result<(f64, f64), ValidationError> {
    let mut low = min - 1.0;
    let mut high = max + 1.0;
    if low == high {
        low = min.next_down().max(f64::MIN);
        high = max.next_up().min(f64::MAX);
    }
    let span = high - low;
    if !span.is_finite() || span <= 0.0 {
        return Err(ValidationError::UnsupportedPrimitive {
            reason: "blueprint view box requires finite positive spans",
        });
    }
    Ok((low, span))
}

/// Returns the canonical no-line SVG with unit view box.
fn empty_svg() -> String {
    "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 1 1\"></svg>\n".to_string()
}

/// Maps drawing styles to fixed colors/dashes; suppression is normally filtered earlier.
const fn svg_style(style: BlueprintEdgeStyle) -> (&'static str, Option<&'static str>) {
    match style {
        BlueprintEdgeStyle::Visible | BlueprintEdgeStyle::Dimension => ("#111111", None),
        BlueprintEdgeStyle::HiddenDashed => ("#111111", Some("0.4 0.25")),
        BlueprintEdgeStyle::Unknown => ("#666666", Some("0.15 0.15")),
        BlueprintEdgeStyle::Guide => ("#b8860b", None),
        BlueprintEdgeStyle::Suppressed => ("none", None),
    }
}

#[cfg(test)]
/// Box classification, display range and SVG style witnesses.
mod tests {
    use super::*;
    use crate::parts::{
        AssemblyDocumentation, AssemblyFlag, CsgPartInterface, InstallationVector,
        PartMetadata, PartSource,
    };
    use hyperlattice::Vector3;

    /// Padding at a finite limit has just one available neighbor.
    #[test]
    fn svg_axis_expands_inward_at_binary64_limits() {
        assert_eq!(svg_axis(0.0, 1.0), Ok((-1.0, 3.0)));
        let step = f64::MAX - f64::MAX.next_down();
        assert_eq!(svg_axis(f64::MAX, f64::MAX), Ok((f64::MAX.next_down(), step)));
        assert_eq!(svg_axis(f64::MIN, f64::MIN), Ok((f64::MIN, step)));
    }

    /// Constructs an exact integer displacement.
    fn vector(x: i64, y: i64, z: i64) -> Vector3 {
        Vector3::new([Real::from(x), Real::from(y), Real::from(z)])
    }

    /// Constructs integer bounds without independent endpoint-order validation.
    fn bounds(min_x: i64, min_y: i64, min_z: i64, max_x: i64, max_y: i64, max_z: i64) -> Aabb {
        Aabb::new(
            Point3::new(Real::from(min_x), Real::from(min_y), Real::from(min_z)),
            Point3::new(Real::from(max_x), Real::from(max_y), Real::from(max_z)),
        )
    }

    /// Attaches authored exact-CSG metadata and optional offset with fixed +Z installation.
    fn part(
        handle: &str,
        bounds: Aabb,
        flags: Vec<AssemblyFlag>,
        offset: Option<Vector3>,
    ) -> BoundsPart {
        let mut interface = CsgPartInterface::exact_csg(
            "family",
            handle,
            PartSource {
                family: "test".into(),
                revision: "local".into(),
            },
        );
        interface.documentation = AssemblyDocumentation {
            installation: offset.map(|offset| {
                InstallationVector::new(vector(0, 0, 1), offset, false, false)
                    .expect("fixture installs along positive Z")
            }),
            pose_hint: None,
            flags,
        };
        BoundsPart {
            handle: handle.to_string(),
            bounds,
            metadata: PartMetadata::new(handle, interface),
        }
    }

    /// Collects styles for a matching handle while preserving iterator order.
    fn styles_for<'a>(
        report_edges: impl Iterator<Item = &'a BlueprintEdge>,
        handle: &str,
    ) -> Vec<BlueprintEdgeStyle> {
        report_edges
            .filter(|edge| edge.part_handle == handle)
            .map(|edge| edge.style)
            .collect()
    }

    #[test]
    /// Checks assembled rear-box hiding and a visible front edge; does not assert
    /// exploded output despite setting `NoExplode` on the rear fixture.
    fn nearer_box_hides_a_covered_edge_and_no_explode_still_occludes() {
        let rear = part(
            "rear",
            bounds(1, 1, 0, 3, 3, 1),
            vec![AssemblyFlag::NoExplode],
            None,
        );
        let front = part("front", bounds(0, 0, 2, 4, 4, 4), Vec::new(), None);
        let report = blueprint_from_bounds(&[rear, front], BlueprintProjection::Front, false);
        let rear_styles = styles_for(report.assembled.edges.iter(), "rear");
        assert!(!rear_styles.is_empty());
        assert!(
            rear_styles
                .iter()
                .all(|style| *style == BlueprintEdgeStyle::HiddenDashed)
        );
        assert!(
            styles_for(report.assembled.edges.iter(), "front")
                .contains(&BlueprintEdgeStyle::Visible)
        );
    }

    #[test]
    /// Checks visible and unknown pieces among edges starting on the rear box's bottom line.
    /// Does not compare a complete split-point list or all edge endpoints.
    fn overlapping_depth_splits_an_edge_into_visible_and_unknown() {
        let left = part(
            "left",
            bounds(0, 0, 0, 2, 2, 1),
            Vec::new(),
            Some(vector(0, 0, 0)),
        );
        let right = part(
            "right",
            bounds(1, 0, 0, 3, 2, 1),
            Vec::new(),
            Some(vector(0, 0, 0)),
        );
        let report = blueprint_from_bounds(&[left, right], BlueprintProjection::Front, false);
        let bottom: Vec<_> = report
            .assembled
            .edges
            .iter()
            .filter(|edge| {
                edge.part_handle == "left"
                    && real_eq(&edge.start.y, &Real::zero()) == Some(true)
            })
            .collect();
        assert!(
            bottom
                .iter()
                .any(|edge| edge.style == BlueprintEdgeStyle::Visible)
        );
        assert!(
            bottom
                .iter()
                .any(|edge| edge.style == BlueprintEdgeStyle::Unknown)
        );
    }

    #[test]
    /// Checks a dash attribute and one expected X token, not full SVG or round-trip fidelity.
    fn svg_export_records_hidden_dashes() {
        let rear = part(
            "rear",
            bounds(1, 1, 0, 3, 3, 1),
            Vec::new(),
            Some(vector(0, 0, 0)),
        );
        let front = part(
            "front",
            bounds(0, 0, 2, 4, 4, 4),
            Vec::new(),
            Some(vector(0, 0, 0)),
        );
        let report = blueprint_from_bounds(&[rear, front], BlueprintProjection::Front, false);
        let svg = export_blueprint_svg(&report.assembled).expect("svg");
        assert!(svg.contains("stroke-dasharray"));
        assert!(svg.contains("x1=\"1\"") || svg.contains("x1=\"1.0\""));
    }
}
