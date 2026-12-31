//! Exact PCB contours, regularized substrate queries and their construction diagnostics.
use super::points_equal;
use crate::predicate::RealPredicateExt as _;
use hypercurve::{
    Aabb2 as CurveAabb2, CircularArc2, Classification, CubicBezier2, Curve2, CurveGeometry2,
    CurvePath2, CurveRegion2, CurveRegionLoopRole, ExactCurveError, FillRule, LineSeg2,
    OffsetCornerStyle2, Point2 as CurvePoint2, Provisional, RegionPointLocation, UncertaintyReason,
};
use hyperlattice::Point2;
use hyperlimit::PredicatePolicy;
use hyperpath::{CubicBezier, ExplicitCircularArc, LinePathSegment, LinePathSegmentError};
use hyperreal::Real;
use std::{
    cmp::Ordering,
    fmt::{Display, Formatter},
};

/// One exact segment of a closed board contour.
#[derive(Clone, Debug, PartialEq)]
pub enum BoardContourSegment {
    /// Straight edge owned by hyperpath.
    Line(
        /// Directed endpoints of the authored straight edge.
        LinePathSegment,
    ),
    /// Directed circular edge with Hyperpath incidence and chord receipts.
    /// Exact native replay requires certified endpoints.
    CircularArc(
        /// Center, endpoints, radius and sweep direction of the authored arc.
        ExplicitCircularArc,
    ),
    /// Exact polynomial cubic Bezier edge owned by hyperpath.
    CubicBezier(
        /// Ordered endpoints and controls of the polynomial segment.
        CubicBezier,
    ),
}

impl From<LinePathSegment> for BoardContourSegment {
    /// Keep the directed Hyperpath segment as a straight board edge.
    fn from(segment: LinePathSegment) -> Self {
        Self::Line(segment)
    }
}

impl From<ExplicitCircularArc> for BoardContourSegment {
    /// Retain the circular arc and its authored traversal.
    fn from(arc: ExplicitCircularArc) -> Self {
        Self::CircularArc(arc)
    }
}

impl From<CubicBezier> for BoardContourSegment {
    /// Keep all four Bézier points in their authored order.
    fn from(bezier: CubicBezier) -> Self {
        Self::CubicBezier(bezier)
    }
}

impl BoardContourSegment {
    /// Exact start point.
    pub fn start(&self) -> &Point2 {
        match self {
            Self::Line(segment) => segment.start(),
            Self::CircularArc(arc) => arc.start(),
            Self::CubicBezier(bezier) => bezier.start(),
        }
    }

    /// Exact end point.
    pub fn end(&self) -> &Point2 {
        match self {
            Self::Line(segment) => segment.end(),
            Self::CircularArc(arc) => arc.end(),
            Self::CubicBezier(bezier) => bezier.end(),
        }
    }
}

/// Authored line, arc and cubic Bézier sequence intended to close a board loop.
/// Construction from segments does not check closure or filled-region validity.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BoardContour {
    /// Authored traversal order, including any as-yet unvalidated joins.
    segments: Vec<BoardContourSegment>,
}

impl BoardContour {
    /// Retains an authored ordered contour without silently repairing topology.
    pub const fn from_segments(segments: Vec<BoardContourSegment>) -> Self {
        Self { segments }
    }

    /// Join consecutive vertices and close the last edge under the circuit predicate policy.
    /// Empty input yields an empty contour. Repeated vertices can produce
    /// zero-length edges that fail [`Self::is_valid`]. Undecided endpoint
    /// order prevents construction of the affected line.
    pub fn polygon(vertices: Vec<Point2>) -> Result<Self, LinePathSegmentError> {
        if vertices.is_empty() {
            return Ok(Self::default());
        }
        let mut segments = Vec::with_capacity(vertices.len());
        for index in 0..vertices.len() {
            segments.push(BoardContourSegment::Line(LinePathSegment::new(
                vertices[index].clone(),
                vertices[(index + 1) % vertices.len()].clone(),
                crate::PREDICATE_POLICY,
            )?));
        }
        Ok(Self { segments })
    }

    /// Ordered exact contour segments.
    pub fn segments(&self) -> &[BoardContourSegment] {
        &self.segments
    }

    /// True when at least one edge is curved.
    pub fn is_curved(&self) -> bool {
        self.segments
            .iter()
            .any(|segment| !matches!(segment, BoardContourSegment::Line(_)))
    }

    /// Recovers polygon vertices only when every retained edge is straight.
    pub fn linear_vertices(&self) -> Option<Vec<Point2>> {
        self.segments
            .iter()
            .map(|segment| match segment {
                BoardContourSegment::Line(line) => Some(line.start().clone()),
                BoardContourSegment::CircularArc(_) | BoardContourSegment::CubicBezier(_) => None,
            })
            .collect()
    }

    /// Check distinct edge endpoints and cyclic adjacency, requiring at least two edges
    /// for a curved loop or three straight edges. One unequal coordinate
    /// proves an edge is nontrivial. Each join needs equality on both axes.
    /// A missing proof for either condition returns `false`.
    /// Filled-region admission is handled by Hypercurve.
    pub fn is_valid(&self) -> bool {
        if self.segments.len() < 2
            || (!self.is_curved() && self.segments.len() < 3)
            || self
                .segments
                .iter()
                .any(|segment| points_equal(segment.start(), segment.end()) != Ok(false))
        {
            return false;
        }
        self.segments
            .iter()
            .zip(self.segments.iter().cycle().skip(1))
            .all(|(left, right)| points_equal(left.end(), right.start()) == Ok(true))
    }
}

impl TryFrom<Vec<Point2>> for BoardContour {
    /// The first closing or interior line that fails construction supplies the error.
    type Error = LinePathSegmentError;

    /// Join each vertex to its successor and close the polygon back to its first vertex.
    fn try_from(vertices: Vec<Point2>) -> Result<Self, Self::Error> {
        Self::polygon(vertices)
    }
}

/// Failure to construct or query the exact mixed-curve board boundary.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum BoardBoundaryGeometryError {
    /// A primitive curve could not be built or used.
    Primitive {
        /// Board feature or query step that called Hypercurve.
        context: String,
        /// Native primitive diagnostic.
        source: hypercurve::CurveError,
    },
    /// A principal path, region or incidence operation failed.
    Exact {
        /// Authored contour or consuming query step.
        context: String,
        /// Exact operation, support and original invalidity or blocker.
        source: ExactCurveError,
    },
    /// A distance or projection required a scalar operation that failed.
    Arithmetic {
        /// Scalar construction attempted by the query.
        context: &'static str,
        /// Original arithmetic failure.
        source: hyperreal::Problem,
    },
    /// A disc, segment or inset requested a strictly negative clearance.
    NegativeClearance,
    /// A placement rectangle lacked strictly increasing bounds on both axes.
    InvalidBox,
    /// The empty substrate has no exterior coordinate extrema.
    EmptyBounds,
}

impl BoardBoundaryGeometryError {
    /// A failed reservation or exhausted work allowance must stop a search
    /// even if other candidate spans have yet to be tried.
    pub(crate) const fn is_resource_failure(&self) -> bool {
        match self {
            Self::Exact {
                source: ExactCurveError::Blocked(blocker),
                ..
            } => blocker.reason().is_resource_failure(),
            Self::Primitive {
                source: hypercurve::CurveError::StorageUnavailable,
                ..
            } => true,
            _ => false,
        }
    }

    /// Whether the retained cause concerns an unresolved predicate or policy replay.
    /// Capability, invalidity and resource failures have separate causes.
    pub const fn is_policy_blocked(&self) -> bool {
        match self {
            Self::Exact {
                source: ExactCurveError::Blocked(blocker),
                ..
            } => matches!(
                blocker.reason(),
                UncertaintyReason::RealSign
                    | UncertaintyReason::Ordering
                    | UncertaintyReason::Predicate
            ),
            Self::Primitive {
                source: hypercurve::CurveError::IncompatiblePredicatePolicy,
                ..
            } => true,
            _ => false,
        }
    }
}

impl Display for BoardBoundaryGeometryError {
    /// Describe the failed board operation and its originating diagnostic.
    fn fmt(&self, f: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Primitive { context, source } => write!(f, "{context}: {source}"),
            Self::Exact { context, source } => write!(f, "{context}: {source}"),
            Self::Arithmetic { context, source } => write!(f, "{context}: {source}"),
            Self::NegativeClearance => f.write_str("board clearance must be nonnegative"),
            Self::InvalidBox => {
                f.write_str("board query box requires strictly increasing bounds on both axes")
            }
            Self::EmptyBounds => f.write_str("an empty board substrate has no exterior bounds"),
        }
    }
}

impl std::error::Error for BoardBoundaryGeometryError {
    /// Keep the original kernel error accessible through the standard error chain.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Primitive { source, .. } => Some(source),
            Self::Exact { source, .. } => Some(source),
            Self::Arithmetic { source, .. } => Some(source),
            Self::NegativeClearance | Self::InvalidBox | Self::EmptyBounds => None,
        }
    }
}

/// Require a terminal-free receipt before a strict layout consumer can use
/// a boundary result. Keep the original error or uncertain classification
/// when the operation used only certified decisions.
pub(crate) fn certified_boundary<T>(
    outcome: Provisional<Result<T, BoardBoundaryGeometryError>>,
) -> Result<T, BoardBoundaryGeometryError> {
    outcome
        .certified()
        .ok_or_else(|| BoardBoundaryGeometryError::Primitive {
            context: "strict board query consumed an approximate decision".into(),
            source: hypercurve::CurveError::IncompatiblePredicatePolicy,
        })?
}

/// Canonical exact query carrier for a board exterior and its cutouts.
///
/// Hypercircuit owns the PCB meaning of the loops while Hypercurve owns their
/// exact line/arc/Bezier topology and predicates. Geometry materialization,
/// placement, routing, stitching, and DRC handoffs should all derive from this
/// carrier instead of reconstructing polygon-only interpretations.
///
/// Construction and each policy-bearing query return a [`Provisional`] receipt.
/// [`Provisional::certified`] yields the inner result only if no approximate
/// terminal contributed. That result can still contain an error or an
/// uncertain classification. Hypercurve uses the requested policy. Local
/// scalar distance and box order comparisons require strict proofs.
///
/// Keep the construction and inset receipts when chaining operations.
/// A later query reports its own decisions and cannot certify an earlier
/// unverified input. [`Provisional::map`] retains the input qualification
/// alongside decisions observed during the callback.
#[derive(Clone)]
pub struct BoardBoundaryGeometry {
    /// Regularized material used for point membership and offsets.
    region: CurveRegion2,
    /// Authored exterior and cutouts on construction, or reconstructed loops after erosion.
    contour_paths: Vec<CurvePath2>,
    /// Enclosure in board coordinates, absent when erosion leaves no loops.
    exterior_bounds: Option<CurveAabb2>,
}

impl std::fmt::Debug for BoardBoundaryGeometry {
    /// Report the number and enclosure of the contours without expanding the curve graph.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        formatter
            .debug_struct("BoardBoundaryGeometry")
            .field("contour_count", &self.contour_paths.len())
            .field("exterior_bounds", &self.exterior_bounds)
            .finish_non_exhaustive()
    }
}

impl BoardBoundaryGeometry {
    /// Exact filled exterior-minus-cutouts region.
    pub const fn region(&self) -> &CurveRegion2 {
        &self.region
    }

    /// Authored exterior followed by cutouts, or every reconstructed loop of an inset.
    pub fn contour_paths(&self) -> &[CurvePath2] {
        &self.contour_paths
    }

    /// Return the authored exterior enclosure, or the envelope of all contours after
    /// an inset. A collapsed substrate has no extrema and returns a typed error.
    pub fn exterior_bounds(&self) -> Result<(Point2, Point2), BoardBoundaryGeometryError> {
        let bounds = self
            .exterior_bounds
            .as_ref()
            .ok_or(BoardBoundaryGeometryError::EmptyBounds)?;
        Ok((lattice_point(bounds.min()), lattice_point(bounds.max())))
    }

    /// Distinguish interior, boundary and exterior of the filled substrate.
    /// Blocked predicates retain their reason inside the query receipt.
    pub fn classify_point(
        &self,
        point: &Point2,
        policy: PredicatePolicy,
    ) -> Provisional<Result<Classification<RegionPointLocation>, BoardBoundaryGeometryError>> {
        hypercurve::evaluate_under(policy, || self.locate(point))
    }

    /// Locate a lattice point in the active query scope, retaining any blocked predicate.
    fn locate(
        &self,
        point: &Point2,
    ) -> Result<Classification<RegionPointLocation>, BoardBoundaryGeometryError> {
        match self
            .region
            .classify_point(&hypercurve::CurvePoint2::from(curve_point(point)))
        {
            Ok(location) => Ok(Classification::Decided(location)),
            Err(ExactCurveError::Blocked(blocker)) => {
                Ok(Classification::Uncertain(blocker.reason()))
            }
            Err(error) => Err(BoardBoundaryGeometryError::Exact {
                context: "board point classification failed".into(),
                source: error,
            }),
        }
    }

    /// Erode by a nonnegative distance with round corners. The result may be
    /// disconnected or empty. A negative distance is a domain error, and
    /// unresolved geometry returns a classification with its blocker.
    pub fn inset(
        &self,
        clearance: Real,
        policy: PredicatePolicy,
    ) -> Provisional<Result<Classification<Self>, BoardBoundaryGeometryError>> {
        hypercurve::evaluate_under(policy, || self.erode(clearance))
    }

    /// Erode under the enclosing query policy and rebuild the bounds of all surviving loops.
    fn erode(&self, clearance: Real) -> Result<Classification<Self>, BoardBoundaryGeometryError> {
        hypersolve::decided!(checked_clearance(&clearance)?, Ok);
        let region = match self
            .region
            .offset(-clearance.clone(), &OffsetCornerStyle2::Round)
        {
            Ok(region) => region,
            Err(ExactCurveError::Blocked(blocker)) => {
                return Ok(Classification::Uncertain(blocker.reason()));
            }
            Err(error) => {
                return Err(BoardBoundaryGeometryError::Exact {
                    context: "board inset failed".into(),
                    source: error,
                });
            }
        };
        let contour_paths = match region.boundary_paths() {
            Ok(paths) => paths,
            Err(ExactCurveError::Blocked(blocker)) => {
                return Ok(Classification::Uncertain(blocker.reason()));
            }
            Err(error) => {
                return Err(BoardBoundaryGeometryError::Exact {
                    context: "board inset boundary extraction failed".into(),
                    source: error,
                });
            }
        };
        let mut exterior_bounds: Option<CurveAabb2> = None;
        for path in &contour_paths {
            let bounds = path
                .bounds()
                .map_err(|source| BoardBoundaryGeometryError::Exact {
                    context: "board inset bounds".into(),
                    source,
                })?;
            exterior_bounds = Some(match exterior_bounds {
                None => bounds.clone(),
                Some(current) => hypersolve::decided!(current.union(bounds), Ok),
            });
        }
        Ok(Classification::Decided(Self {
            region,
            contour_paths,
            exterior_bounds,
        }))
    }

    /// Check a nonnegative clearance radius about a center strictly inside
    /// the substrate. A line or arc may touch the disc at exactly that
    /// clearance. Other boundary families may require a round inset.
    pub fn contains_disc(
        &self,
        point: &Point2,
        clearance: Real,
        policy: PredicatePolicy,
    ) -> Provisional<Result<Classification<bool>, BoardBoundaryGeometryError>> {
        hypercurve::evaluate_under(policy, || {
            hypersolve::decided!(checked_clearance(&clearance)?, Ok);
            if let Some(decision) =
                self.contains_disc_against_native_primitives(point, &clearance)?
            {
                return Ok(decision);
            }
            let inset = hypersolve::decided!(self.erode(clearance)?, Ok);
            Ok(inset
                .locate(point)?
                .map(|location| location != RegionPointLocation::Outside))
        })
    }

    /// Test strict center membership, then compare squared distances to the retained lines and arcs. A different support requests the inset fallback.
    fn contains_disc_against_native_primitives(
        &self,
        point: &Point2,
        clearance: &Real,
    ) -> Result<Option<Classification<bool>>, BoardBoundaryGeometryError> {
        match self.locate(point)? {
            Classification::Decided(RegionPointLocation::Inside) => {}
            Classification::Decided(
                RegionPointLocation::Outside | RegionPointLocation::Boundary,
            ) => return Ok(Some(Classification::Decided(false))),
            Classification::Uncertain(reason) => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
        }
        let point = curve_point(point);
        let required_squared = clearance.clone() * clearance.clone();
        for contour in &self.contour_paths {
            for curve in contour.curves() {
                let distance_squared = match curve.geometry() {
                    Some(CurveGeometry2::Line(line)) => {
                        point_line_segment_distance_squared(&point, line)?
                    }
                    Some(CurveGeometry2::CircularArc(arc)) => {
                        point_arc_distance_squared(&point, arc)?
                    }
                    _ => return Ok(None),
                };
                let distance_squared = match distance_squared {
                    Classification::Decided(distance) => distance,
                    Classification::Uncertain(reason) => {
                        return Ok(Some(Classification::Uncertain(reason)));
                    }
                };
                match distance_squared.predicate_cmp(&required_squared) {
                    Some(Ordering::Less) => {
                        return Ok(Some(Classification::Decided(false)));
                    }
                    Some(Ordering::Equal | Ordering::Greater) => {}
                    None => {
                        return Ok(Some(Classification::Uncertain(UncertaintyReason::Ordering)));
                    }
                }
            }
        }
        Ok(Some(Classification::Decided(true)))
    }

    /// Check a straight, nondegenerate centerline at nonnegative clearance.
    /// Native lines and arcs use endpoint and interior clearance tests.
    /// For other supports, require both endpoints in the round inset and
    /// reject any contact with its contours, including tangency. This can
    /// reject equality at the clearance accepted by the native distance test.
    pub fn contains_segment(
        &self,
        start: &Point2,
        end: &Point2,
        clearance: Real,
        policy: PredicatePolicy,
    ) -> Provisional<Result<Classification<bool>, BoardBoundaryGeometryError>> {
        hypercurve::evaluate_under(policy, || {
            hypersolve::decided!(checked_clearance(&clearance)?, Ok);
            let line =
                LineSeg2::try_new(curve_point(start), curve_point(end)).map_err(|error| {
                    BoardBoundaryGeometryError::Primitive {
                        context: "board segment construction failed".into(),
                        source: error,
                    }
                })?;
            if let Some(decision) =
                self.contains_segment_against_native_primitives(start, end, &line, &clearance)?
            {
                return Ok(decision);
            }
            let inset = hypersolve::decided!(self.erode(clearance)?, Ok);
            for point in [start, end] {
                match inset.locate(point)? {
                    Classification::Decided(RegionPointLocation::Outside) => {
                        return Ok(Classification::Decided(false));
                    }
                    Classification::Decided(
                        RegionPointLocation::Boundary | RegionPointLocation::Inside,
                    ) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            let centerline = CurvePath2::try_from(CurveGeometry2::Line(line)).map_err(|error| {
                BoardBoundaryGeometryError::Exact {
                    context: "board segment path construction failed".into(),
                    source: error,
                }
            })?;
            for contour in &inset.contour_paths {
                let result = centerline.intersect_path(contour).map_err(|error| {
                    BoardBoundaryGeometryError::Exact {
                        context: "board segment intersection failed".into(),
                        source: error,
                    }
                })?;
                if let Some(blocker) = result.blockers().first() {
                    return Ok(Classification::Uncertain(
                        blocker.blocker().kind().uncertainty_reason(),
                    ));
                }
                if !result.is_disjoint() {
                    return Ok(Classification::Decided(false));
                }
            }
            Ok(Classification::Decided(true))
        })
    }

    /// For line and arc boards, test the endpoint discs, reject boundary contact and check the interior span clearance. Other supports request erosion.
    fn contains_segment_against_native_primitives(
        &self,
        start: &Point2,
        end: &Point2,
        line: &LineSeg2,
        clearance: &Real,
    ) -> Result<Option<Classification<bool>>, BoardBoundaryGeometryError> {
        if self.contour_paths.iter().any(|contour| {
            contour.curves().iter().any(|curve| {
                !matches!(
                    curve.geometry(),
                    Some(CurveGeometry2::Line(_)) | Some(CurveGeometry2::CircularArc(_))
                )
            })
        }) {
            return Ok(None);
        }
        for point in [start, end] {
            match self.contains_disc_against_native_primitives(point, clearance)? {
                Some(Classification::Decided(true)) => {}
                Some(Classification::Decided(false)) => {
                    return Ok(Some(Classification::Decided(false)));
                }
                Some(Classification::Uncertain(reason)) => {
                    return Ok(Some(Classification::Uncertain(reason)));
                }
                None => unreachable!("native primitive inventory was checked"),
            }
        }
        let centerline =
            CurvePath2::try_from(CurveGeometry2::Line(line.clone())).map_err(|error| {
                BoardBoundaryGeometryError::Exact {
                    context: "board segment path construction failed".into(),
                    source: error,
                }
            })?;
        let required_squared = clearance.clone() * clearance.clone();
        for contour in &self.contour_paths {
            let result = centerline.intersect_path(contour).map_err(|error| {
                BoardBoundaryGeometryError::Exact {
                    context: "board segment intersection failed".into(),
                    source: error,
                }
            })?;
            if let Some(blocker) = result.blockers().first() {
                return Ok(Some(Classification::Uncertain(
                    blocker.blocker().kind().uncertainty_reason(),
                )));
            }
            if !result.is_disjoint() {
                return Ok(Some(Classification::Decided(false)));
            }
            for curve in contour.curves() {
                let distance_squared = match curve.geometry() {
                    Some(CurveGeometry2::Line(boundary)) => {
                        line_line_segment_distance_squared(line, boundary)?
                    }
                    Some(CurveGeometry2::CircularArc(boundary)) => {
                        line_arc_distance_squared(line, boundary)?
                    }
                    _ => unreachable!("native primitive inventory was checked"),
                };
                let distance_squared = match distance_squared {
                    Classification::Decided(distance) => distance,
                    Classification::Uncertain(reason) => {
                        return Ok(Some(Classification::Uncertain(reason)));
                    }
                };
                match distance_squared.predicate_cmp(&required_squared) {
                    Some(Ordering::Less) => {
                        return Ok(Some(Classification::Decided(false)));
                    }
                    Some(Ordering::Equal | Ordering::Greater) => {}
                    None => {
                        return Ok(Some(Classification::Uncertain(UncertaintyReason::Ordering)));
                    }
                }
            }
        }
        Ok(Some(Classification::Decided(true)))
    }

    /// Check strict containment of a closed rectangle, including wholly
    /// enclosed boundary loops. Each minimum coordinate must be strictly
    /// less than the corresponding maximum. A reversed or collapsed axis
    /// proves the box invalid even if the other order is unresolved.
    pub fn contains_axis_aligned_box(
        &self,
        min: &Point2,
        max: &Point2,
        policy: PredicatePolicy,
    ) -> Provisional<Result<Classification<bool>, BoardBoundaryGeometryError>> {
        hypercurve::evaluate_under(policy, || {
            let mut undecided = false;
            for (lower, upper) in [(&min.x, &max.x), (&min.y, &max.y)] {
                match lower.predicate_cmp(upper) {
                    Some(Ordering::Less) => {}
                    Some(_) => return Err(BoardBoundaryGeometryError::InvalidBox),
                    None => undecided = true,
                }
            }
            if undecided {
                return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
            }
            let corners = [
                Point2::new(min.x.clone(), min.y.clone()),
                Point2::new(max.x.clone(), min.y.clone()),
                Point2::new(max.x.clone(), max.y.clone()),
                Point2::new(min.x.clone(), max.y.clone()),
            ];
            for corner in &corners {
                match self.locate(corner)? {
                    Classification::Decided(RegionPointLocation::Inside) => {}
                    Classification::Decided(
                        RegionPointLocation::Outside | RegionPointLocation::Boundary,
                    ) => return Ok(Classification::Decided(false)),
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            let rectangle = CurvePath2::try_new(
                (0..corners.len())
                    .map(|index| {
                        LineSeg2::try_new(
                            curve_point(&corners[index]),
                            curve_point(&corners[(index + 1) % corners.len()]),
                        )
                        .and_then(Curve2::try_from)
                    })
                    .collect::<Result<Vec<_>, _>>()
                    .map_err(|error| BoardBoundaryGeometryError::Primitive {
                        context: "placement envelope construction failed".into(),
                        source: error,
                    })?,
            )
            .map_err(|error| BoardBoundaryGeometryError::Exact {
                context: "placement envelope path construction failed".into(),
                source: error,
            })?;
            for contour in &self.contour_paths {
                let result = rectangle.intersect_path(contour).map_err(|error| {
                    BoardBoundaryGeometryError::Exact {
                        context: "placement envelope intersection failed".into(),
                        source: error,
                    }
                })?;
                if let Some(blocker) = result.blockers().first() {
                    return Ok(Classification::Uncertain(
                        blocker.blocker().kind().uncertainty_reason(),
                    ));
                }
                if !result.is_disjoint() {
                    return Ok(Classification::Decided(false));
                }
            }
            for contour in &self.contour_paths {
                match curve_point_in_closed_box(&contour.start(), min, max)? {
                    Classification::Decided(true) => return Ok(Classification::Decided(false)),
                    Classification::Decided(false) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            Ok(Classification::Decided(true))
        })
    }
}

/// Validate clearance before a sign change, squaring or point-location shortcut.
fn checked_clearance(clearance: &Real) -> Result<Classification<()>, BoardBoundaryGeometryError> {
    let value = hypercurve::CurvePoint2::from(CurvePoint2::new(clearance.clone(), Real::zero()));
    let origin = hypercurve::CurvePoint2::from(CurvePoint2::new(Real::zero(), Real::zero()));
    match value.compare_coordinate(&origin, hypercurve::Axis2::X) {
        Ok(Ordering::Less) => Err(BoardBoundaryGeometryError::NegativeClearance),
        Ok(_) => Ok(Classification::Decided(())),
        Err(ExactCurveError::Blocked(blocker)) => Ok(Classification::Uncertain(blocker.reason())),
        Err(source) => Err(BoardBoundaryGeometryError::Exact {
            context: "board clearance sign".into(),
            source,
        }),
    }
}

/// Compare a selected boundary point with both closed coordinate intervals, preserving comparison blockers.
fn curve_point_in_closed_box(
    point: &hypercurve::CurvePoint2,
    min: &Point2,
    max: &Point2,
) -> Result<Classification<bool>, BoardBoundaryGeometryError> {
    let min = hypercurve::CurvePoint2::from(curve_point(min));
    let max = hypercurve::CurvePoint2::from(curve_point(max));
    for axis in [hypercurve::Axis2::X, hypercurve::Axis2::Y] {
        for (bound, outside) in [(&min, Ordering::Less), (&max, Ordering::Greater)] {
            let order = match point.compare_coordinate(bound, axis) {
                Ok(order) => order,
                Err(ExactCurveError::Blocked(blocker)) => {
                    return Ok(Classification::Uncertain(blocker.reason()));
                }
                Err(source) => {
                    return Err(BoardBoundaryGeometryError::Exact {
                        context: "enclosed boundary comparison".into(),
                        source,
                    });
                }
            };
            if order == outside {
                return Ok(Classification::Decided(false));
            }
        }
    }
    Ok(Classification::Decided(true))
}

/// Clamp the projection to the endpoints or compute squared perpendicular distance for an interior projection. An unresolved ordering leaves the distance undecided.
fn point_line_segment_distance_squared(
    point: &CurvePoint2,
    line: &LineSeg2,
) -> Result<Classification<Real>, BoardBoundaryGeometryError> {
    let dx = line.end().x() - line.start().x();
    let dy = line.end().y() - line.start().y();
    let length_squared = dx.clone() * dx.clone() + dy.clone() * dy.clone();
    let px = point.x() - line.start().x();
    let py = point.y() - line.start().y();
    let projection = px.clone() * dx.clone() + py.clone() * dy.clone();
    let projection_order = projection.predicate_cmp(&Real::zero());
    let length_order = projection.predicate_cmp(&length_squared);
    match (projection_order, length_order) {
        (Some(Ordering::Less | Ordering::Equal), _) => {
            Ok(Classification::Decided(px.clone() * px + py.clone() * py))
        }
        (_, Some(Ordering::Greater | Ordering::Equal)) => {
            Ok(Classification::Decided(point.distance_squared(line.end())))
        }
        (Some(Ordering::Greater), Some(Ordering::Less)) => {
            let cross = px * dy - py * dx;
            let distance = (cross.clone() * cross / length_squared).map_err(|error| {
                BoardBoundaryGeometryError::Arithmetic {
                    context: "point-to-line distance failed",
                    source: error,
                }
            })?;
            Ok(Classification::Decided(distance))
        }
        _ => Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
    }
}

/// Use the radial projection when it lies on the directed sweep, otherwise compare endpoint distances. At the circle center every point has the same distance.
fn point_arc_distance_squared(
    point: &CurvePoint2,
    arc: &CircularArc2,
) -> Result<Classification<Real>, BoardBoundaryGeometryError> {
    let radial = point.distance_squared(arc.center());
    match radial.predicate_cmp(&Real::zero()) {
        Some(Ordering::Equal) => {
            return Ok(Classification::Decided(arc.radius_squared_ref().clone()));
        }
        Some(Ordering::Greater) => {}
        Some(Ordering::Less) | None => {
            return Ok(Classification::Uncertain(UncertaintyReason::Ordering));
        }
    }
    let radial_length = radial
        .sqrt()
        .map_err(|error| BoardBoundaryGeometryError::Arithmetic {
            context: "point-to-arc radial root failed",
            source: error,
        })?;
    let radius = arc.radius_squared_ref().clone().sqrt().map_err(|error| {
        BoardBoundaryGeometryError::Arithmetic {
            context: "arc radius root failed",
            source: error,
        }
    })?;
    let scale = (radius.clone() / &radial_length).map_err(|error| {
        BoardBoundaryGeometryError::Arithmetic {
            context: "point-to-arc radial scale failed",
            source: error,
        }
    })?;
    let candidate = CurvePoint2::new(
        arc.center().x() + (point.x() - arc.center().x()) * &scale,
        arc.center().y() + (point.y() - arc.center().y()) * scale,
    );
    match arc.contains_sweep_point(&candidate) {
        Ok(true) => {
            let delta = radial_length - radius;
            Ok(Classification::Decided(delta.clone() * delta))
        }
        Ok(false) => classified_minimum(
            point.distance_squared(arc.start()),
            point.distance_squared(arc.end()),
        ),
        Err(ExactCurveError::Blocked(blocker)) => Ok(Classification::Uncertain(blocker.reason())),
        Err(error) => Err(BoardBoundaryGeometryError::Exact {
            context: "arc sweep containment failed".into(),
            source: error,
        }),
    }
}

/// Find the least of the four endpoint distances for segments already shown to be disjoint.
fn line_line_segment_distance_squared(
    first: &LineSeg2,
    second: &LineSeg2,
) -> Result<Classification<Real>, BoardBoundaryGeometryError> {
    let distances = [
        point_line_segment_distance_squared(first.start(), second)?,
        point_line_segment_distance_squared(first.end(), second)?,
        point_line_segment_distance_squared(second.start(), first)?,
        point_line_segment_distance_squared(second.end(), first)?,
    ];
    classified_minimum_many(distances)
}

/// Compare the arc endpoints and the projection of its center onto a disjoint segment. The caller checks the segment endpoints separately.
fn line_arc_distance_squared(
    line: &LineSeg2,
    arc: &CircularArc2,
) -> Result<Classification<Real>, BoardBoundaryGeometryError> {
    let center_projection = closest_point_on_line_segment(arc.center(), line)?;
    match center_projection {
        Classification::Decided(point) => classified_minimum_many([
            point_arc_distance_squared(&point, arc)?,
            point_line_segment_distance_squared(arc.start(), line)?,
            point_line_segment_distance_squared(arc.end(), line)?,
        ]),
        Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
    }
}

/// Clamp the dot-product projection to a nondegenerate closed segment.
/// Keep ordering, storage and work refusals visible to the clearance search.
/// Division and other construction errors retain their underlying cause.
fn closest_point_on_line_segment(
    point: &CurvePoint2,
    line: &LineSeg2,
) -> Result<Classification<CurvePoint2>, BoardBoundaryGeometryError> {
    let dx = line.end().x() - line.start().x();
    let dy = line.end().y() - line.start().y();
    let length_squared = dx.clone() * dx.clone() + dy.clone() * dy.clone();
    let projection = (point.x() - line.start().x()) * dx + (point.y() - line.start().y()) * dy;
    match (
        projection.predicate_cmp(&Real::zero()),
        projection.predicate_cmp(&length_squared),
    ) {
        (Some(Ordering::Less | Ordering::Equal), _) => {
            Ok(Classification::Decided(line.start().clone()))
        }
        (_, Some(Ordering::Greater | Ordering::Equal)) => {
            Ok(Classification::Decided(line.end().clone()))
        }
        (Some(Ordering::Greater), Some(Ordering::Less)) => {
            let parameter = (projection / length_squared).map_err(|error| {
                BoardBoundaryGeometryError::Arithmetic {
                    context: "line projection parameter failed",
                    source: error,
                }
            })?;
            match line.point_at(parameter) {
                Ok(point) => Ok(Classification::Decided(point)),
                Err(hypercurve::CurveError::StorageUnavailable) => Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable,
                )),
                Err(hypercurve::CurveError::UncertainFiniteCurveProjection { reason }) => {
                    Ok(Classification::Uncertain(reason))
                }
                Err(source) => Err(BoardBoundaryGeometryError::Primitive {
                    context: "line projection point failed".into(),
                    source,
                }),
            }
        }
        _ => Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
    }
}

/// Select the least of a nonempty array of distance candidates, propagating the first unresolved candidate or ordering.
fn classified_minimum_many<const N: usize>(
    values: [Classification<Real>; N],
) -> Result<Classification<Real>, BoardBoundaryGeometryError> {
    let mut minimum: Option<Real> = None;
    for value in values {
        let Classification::Decided(value) = value else {
            return Ok(value);
        };
        minimum = Some(match minimum {
            Some(current) => match current.predicate_cmp(&value) {
                Some(Ordering::Less | Ordering::Equal) => current,
                Some(Ordering::Greater) => value,
                None => return Ok(Classification::Uncertain(UncertaintyReason::Ordering)),
            },
            None => value,
        });
    }
    Ok(Classification::Decided(
        minimum.expect("distance candidate array is nonempty"),
    ))
}

/// Compare the two endpoint distances and keep the first on equality.
fn classified_minimum(
    first: Real,
    second: Real,
) -> Result<Classification<Real>, BoardBoundaryGeometryError> {
    Ok(match first.predicate_cmp(&second) {
        Some(Ordering::Less | Ordering::Equal) => Classification::Decided(first),
        Some(Ordering::Greater) => Classification::Decided(second),
        None => Classification::Uncertain(UncertaintyReason::Ordering),
    })
}

/// Promote directed edges without tessellation, then ask Hypercurve to validate their joins. Attach the board feature name to either construction error.
fn board_contour_curve_path(
    contour: &BoardContour,
    source: &str,
) -> Result<CurvePath2, BoardBoundaryGeometryError> {
    let curves = contour
        .segments()
        .iter()
        .map(|segment| match segment {
            BoardContourSegment::Line(line) => {
                LineSeg2::try_new(curve_point(line.start()), curve_point(line.end()))
                    .and_then(Curve2::try_from)
            }
            BoardContourSegment::CircularArc(arc) => CircularArc2::try_from_center(
                curve_point(arc.start()),
                curve_point(arc.end()),
                curve_point(arc.center()),
                arc.direction() == hyperpath::ArcDirection::Cw,
            )
            .and_then(Curve2::try_from),
            BoardContourSegment::CubicBezier(bezier) => Curve2::try_from(CubicBezier2::new(
                curve_point(bezier.start()),
                curve_point(bezier.control0()),
                curve_point(bezier.control1()),
                curve_point(bezier.end()),
            )),
        })
        .collect::<Result<Vec<_>, _>>()
        .map_err(|error| BoardBoundaryGeometryError::Primitive {
            context: source.into(),
            source: error,
        })?;
    CurvePath2::try_new(curves).map_err(|error| BoardBoundaryGeometryError::Exact {
        context: source.into(),
        source: error,
    })
}

/// Carry the exact board coordinates into a Cartesian Hypercurve point.
fn curve_point(point: &Point2) -> CurvePoint2 {
    CurvePoint2::new(point.x.clone(), point.y.clone())
}

/// Copy the exact Cartesian extrema back into board coordinates.
fn lattice_point(point: &CurvePoint2) -> Point2 {
    Point2::new(point.x().clone(), point.y().clone())
}

/// Closed mixed-curve substrate outline plus closed internal cutouts.
#[cfg_attr(feature = "interchange", derive(serde::Deserialize, serde::Serialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct BoardOutline {
    /// Exterior contour in authored order.
    #[cfg_attr(
        feature = "interchange",
        serde(with = "crate::interchange::board_contour")
    )]
    pub exterior: BoardContour,
    /// Interior contours representing substrate cutouts.
    #[cfg_attr(
        feature = "interchange",
        serde(with = "crate::interchange::board_contours")
    )]
    pub cutouts: Vec<BoardContour>,
}

impl BoardOutline {
    /// Creates an axis-aligned rectangular board from the origin to `(width, height)`.
    ///
    /// A negative dimension places the corresponding side on the negative
    /// axis. Zero retains collapsed edges, which fail [`BoardContour::is_valid`]
    /// and [`Self::boundary_geometry`]. An undecided endpoint order prevents
    /// construction of the corresponding line.
    pub fn rectangle(width: Real, height: Real) -> Result<Self, LinePathSegmentError> {
        Ok(Self {
            exterior: vec![
                Point2::new(Real::zero(), Real::zero()),
                Point2::new(width.clone(), Real::zero()),
                Point2::new(width.clone(), height.clone()),
                Point2::new(Real::zero(), height),
            ]
            .try_into()?,
            cutouts: Vec::new(),
        })
    }

    /// Build the exterior-minus-cutouts carrier and report terminal decisions across
    /// segment promotion, path connectivity, region admission and exterior bounds.
    /// The receipt also covers failed construction. Check [`Provisional::certified`]
    /// before using the resulting board as a certified input to later queries.
    pub fn boundary_geometry(
        &self,
        policy: PredicatePolicy,
    ) -> Provisional<Result<BoardBoundaryGeometry, BoardBoundaryGeometryError>> {
        hypercurve::evaluate_under(policy, || self.build_boundary())
    }

    /// Promote authored paths in order and apply the nonzero fill with explicit material and hole roles.
    fn build_boundary(&self) -> Result<BoardBoundaryGeometry, BoardBoundaryGeometryError> {
        let mut contour_paths = Vec::with_capacity(1 + self.cutouts.len());
        contour_paths.push(board_contour_curve_path(&self.exterior, "board exterior")?);
        for (index, cutout) in self.cutouts.iter().enumerate() {
            contour_paths.push(board_contour_curve_path(
                cutout,
                &format!("board cutout {index}"),
            )?);
        }
        let roles = std::iter::once(CurveRegionLoopRole::Material)
            .chain(std::iter::repeat_n(
                CurveRegionLoopRole::Hole,
                self.cutouts.len(),
            ))
            .collect::<Vec<_>>();
        let fill_rules = vec![FillRule::NonZero; contour_paths.len()];
        let region = CurveRegion2::try_from_boundary_paths_with_loop_semantics(
            &contour_paths,
            &roles,
            &fill_rules,
        )
        .map_err(|error| BoardBoundaryGeometryError::Exact {
            context: "board outline".into(),
            source: error,
        })?;
        let exterior_bounds = contour_paths[0]
            .bounds()
            .map_err(|error| BoardBoundaryGeometryError::Exact {
                context: "board exterior bounds".into(),
                source: error,
            })?
            .clone();
        Ok(BoardBoundaryGeometry {
            region,
            contour_paths,
            exterior_bounds: Some(exterior_bounds),
        })
    }
}

/// Interior projection must preserve a refused work scope and retry exactly.
/// Exterior projections use the nearest endpoint on the closed segment.
#[test]
fn board_line_projection_retains_work_refusal_and_retries() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, consume, with_budget};

    let line = LineSeg2::try_new(
        CurvePoint2::from_values(0, 1),
        CurvePoint2::from_values(4, 1),
    )
    .unwrap();
    let point = CurvePoint2::from_values(2, 4);
    let denied = with_budget(WorkBudget::ZERO, || {
        consume(WorkKind::RootRefinement, 1).unwrap_err();
        assert_eq!(
            closest_point_on_line_segment(&point, &line).unwrap(),
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        );
    });
    assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
    for (x, expected) in [(-1, 0), (0, 0), (2, 2), (4, 4), (5, 4)] {
        assert_eq!(
            closest_point_on_line_segment(&CurvePoint2::from_values(x, 4), &line).unwrap(),
            Classification::Decided(CurvePoint2::from_values(expected, 1))
        );
    }
}
