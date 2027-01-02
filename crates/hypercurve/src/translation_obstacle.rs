//! Exact translation obstacles (no-fit regions) for convex line contours.
//!
//! A translation `t` puts the two closed filled polygons in contact or
//! overlap exactly when `a = b + t` for some fixed point `a` and moving
//! point `b`. The forbidden set is therefore `A + (-B)`. The edge merge
//! walks both convex boundaries once after validation. Self-contact
//! validation can inspect quadratically many pairs. No decomposition,
//! rotation search or sampled substitute is attempted.

use std::cmp::Ordering;

use hyperreal::{Real, RealSign};

use crate::classify::{compare_reals, real_sign};
use crate::{
    Classification, Contour2, ContourPointLocation, CurveContext, CurveError, CurveOperation2,
    ExactCurveError, ExactCurveResult, LineSeg2, Point2, Segment2, UncertaintyReason,
    policy::decided_after_work,
};

/// Operand named by a translation-obstacle blocker.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TranslationObstacleOperand2 {
    /// Stationary contour.
    Fixed,
    /// Contour translated during placement.
    Moving,
}

/// Explicit reason an exact translation obstacle was not materialized.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum TranslationObstacleBlocker2 {
    /// The operand contains a non-line segment.
    UnsupportedSegment {
        /// Input being normalized when the check stopped.
        operand: TranslationObstacleOperand2,
        /// Zero-based index in the original segment sequence.
        segment_index: usize,
    },
    /// The operand has a self-contact or self-intersection.
    SelfContact {
        /// Input being normalized when the check stopped.
        operand: TranslationObstacleOperand2,
    },
    /// Operand self-contact classification was indeterminate.
    UncertainSelfContact {
        /// Input being normalized when the check stopped.
        operand: TranslationObstacleOperand2,
    },
    /// The signed area was unavailable or zero.
    InvalidOrientation {
        /// Input being normalized when the check stopped.
        operand: TranslationObstacleOperand2,
    },
    /// Convex edge merging needs a decomposition of this concave operand.
    ConvexDecompositionRequired {
        /// Input being normalized when the check stopped.
        operand: TranslationObstacleOperand2,
        /// Zero-based index after reversal and collinear cleanup, before cyclic rotation.
        vertex_index: usize,
    },
    /// A sign, coordinate order or edge-angle comparison was indeterminate.
    UncertainOrdering,
    /// Collinear cleanup left fewer than three vertices.
    DegenerateContour {
        /// Input being normalized when the check stopped.
        operand: TranslationObstacleOperand2,
    },
}

/// Pair of input vertices producing one obstacle vertex by subtraction.
///
/// Both indices refer to segment starts in the original contours, before
/// reversal or removal of collinear vertices.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct TranslationObstacleVertexSource2 {
    /// Index of the stationary vertex `a` in `a - b`.
    pub fixed: usize,
    /// Index of the translated operand's local vertex `b` in `a - b`.
    pub moving: usize,
}

/// Closed set of translations giving contact or overlap, with vertex provenance.
/// Equality includes source indices and counts. Different traversals can
/// represent the same set. Keep the enclosing policy receipt with this value
/// when using [provisional evaluation](crate::provisional).
#[derive(Clone, Debug, PartialEq)]
pub struct TranslationObstacle2 {
    /// Counterclockwise polygon starting at the lowest, then leftmost vertex.
    boundary: Contour2,
    /// Surviving corners of the stationary polygon.
    fixed_vertex_count: usize,
    /// Surviving corners of the polygon before reflection through the origin.
    moving_vertex_count: usize,
    /// One pair for each segment start, without a repeated closing vertex.
    vertex_sources: Vec<TranslationObstacleVertexSource2>,
}

impl TranslationObstacle2 {
    /// Return the exact boundary of the forbidden translation set.
    pub const fn boundary(&self) -> &Contour2 {
        &self.boundary
    }

    /// Return the normalized fixed-shape vertex count.
    pub const fn fixed_vertex_count(&self) -> usize {
        self.fixed_vertex_count
    }

    /// Return the normalized moving-shape vertex count.
    pub const fn moving_vertex_count(&self) -> usize {
        self.moving_vertex_count
    }

    /// Return the number of output edge directions after parallel-edge merging.
    pub const fn merged_edge_count(&self) -> usize {
        self.vertex_sources.len()
    }

    /// Return the input vertex pair at each [boundary](Self::boundary) segment start.
    ///
    /// Compare adjacent pairs cyclically. An unchanged index contributes a
    /// single vertex to the output edge. A changed index sweeps the input
    /// edges between the two vertices in counterclockwise order, backwards
    /// for a clockwise input. Both indices change for a merged direction.
    pub fn vertex_sources(&self) -> &[TranslationObstacleVertexSource2] {
        &self.vertex_sources
    }

    /// Classify a candidate moving-shape translation against the forbidden set.
    ///
    /// `Inside` means overlap, `Boundary` means contact, and `Outside` means the
    /// two closed filled polygons are separated. Supply the moving
    /// translation minus the fixed translation. An undecided predicate
    /// or denied work scope returns a classification blocker. This query
    /// does not revalidate the construction policy of the obstacle.
    pub fn classify_translation(
        &self,
        translation: &Point2,
    ) -> ExactCurveResult<ContourPointLocation> {
        let operation = CurveOperation2::Classification;
        ExactCurveError::decided(operation, decided_after_work(()))?;
        let location = self.boundary.classify_point(translation);
        ExactCurveError::decided(operation, decided_after_work(location))?
    }
}

/// Construction report with exactly one of an obstacle and a geometric blocker.
/// Counts are available only for operands that finished normalization, fixed first.
#[derive(Clone, Debug, PartialEq)]
pub struct TranslationObstacleEvidence2 {
    /// Number of stationary source edges before validation.
    source_fixed_segment_count: usize,
    /// Number of moving source edges before validation.
    source_moving_segment_count: usize,
    /// Stationary corners retained on successful normalization.
    normalized_fixed_vertex_count: Option<usize>,
    /// Moving corners retained on successful normalization.
    normalized_moving_vertex_count: Option<usize>,
    /// Completed polygon and input vertex pairs on success.
    obstacle: Option<TranslationObstacle2>,
    /// First geometry or ordering obstacle to construction.
    blocker: Option<TranslationObstacleBlocker2>,
}

impl TranslationObstacleEvidence2 {
    /// Return the source fixed-contour segment count.
    pub const fn source_fixed_segment_count(&self) -> usize {
        self.source_fixed_segment_count
    }

    /// Return the source moving-contour segment count.
    pub const fn source_moving_segment_count(&self) -> usize {
        self.source_moving_segment_count
    }

    /// Return the fixed vertex count after collinear normalization.
    pub const fn normalized_fixed_vertex_count(&self) -> Option<usize> {
        self.normalized_fixed_vertex_count
    }

    /// Return the moving vertex count after collinear normalization.
    pub const fn normalized_moving_vertex_count(&self) -> Option<usize> {
        self.normalized_moving_vertex_count
    }

    /// Return the completed forbidden translation region.
    pub const fn obstacle(&self) -> Option<&TranslationObstacle2> {
        self.obstacle.as_ref()
    }

    /// Return the explicit construction blocker.
    pub const fn blocker(&self) -> Option<&TranslationObstacleBlocker2> {
        self.blocker.as_ref()
    }

    /// Take the completed obstacle, discarding the source counts and any blocker.
    /// Inspect [`Self::blocker`] first if a missing obstacle needs explanation.
    pub fn into_obstacle(self) -> Option<TranslationObstacle2> {
        self.obstacle
    }
}

/// Construct the closed forbidden translation set `fixed + (-moving)`.
///
/// Each operand must be a simple convex polygon of line segments. Either
/// winding is accepted. Collinear runs contribute one direction. Inspect
/// [`TranslationObstacleEvidence2::blocker`] even on `Ok`. A geometric
/// blocker means no obstacle was built and says nothing about feasibility.
/// Invalid junctions, failed segment construction and resource refusals
/// return [`ExactCurveError`]. A refused reflected vertex or boundary
/// difference blocks construction with [`UncertaintyReason::StorageUnavailable`].
/// A denied attempt can be retried in a fresh scope.
///
/// The default policy is strict. Keep the receipt of [`crate::evaluate_under`]
/// when requesting provisional decisions. The merge takes linear work and
/// storage in the input vertex counts, excluding scalar costs and the
/// potentially quadratic self-contact checks. The shared work budget covers
/// instrumented predicates. It does not bound all arithmetic or allocations.
///
/// ```
/// use hypercurve::{Contour2, ContourPointLocation, Point2, translation_obstacle_convex};
///
/// let square = Contour2::from_real_ring(&[[0.into(), 0.into()], [1.into(), 0.into()],
///     [1.into(), 1.into()], [0.into(), 1.into()]])?;
/// let report = translation_obstacle_convex(&square, &square)?;
/// let obstacle = report.obstacle().expect("simple convex squares");
/// assert_eq!(obstacle.classify_translation(&Point2::from_values(1, 0))?,
///     ContourPointLocation::Boundary);
/// assert_eq!(obstacle.vertex_sources().len(), 4);
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
pub fn translation_obstacle_convex(
    fixed: &Contour2,
    moving: &Contour2,
) -> ExactCurveResult<TranslationObstacleEvidence2> {
    let operation = CurveOperation2::Construction;
    ExactCurveError::decided(operation, decided_after_work(()))?;
    let report =
        translation_obstacle_convex_with_policy(fixed, moving, &crate::policy::principal_context());
    ExactCurveError::decided(operation, decided_after_work(report))?
}

/// Attach contour or segment validation errors to the enclosing construction.
fn construction_error(cause: CurveError) -> ExactCurveError {
    ExactCurveError::invalid_unattributed(CurveOperation2::Construction, cause)
}

/// Reserve the known upper bound before filling one obstacle work vector.
fn obstacle_buffer<T>(capacity: usize) -> ExactCurveResult<Vec<T>> {
    let mut buffer = Vec::new();
    buffer.try_reserve_exact(capacity).map_err(|_| {
        ExactCurveError::blocked_unattributed(
            CurveOperation2::Construction,
            UncertaintyReason::StorageUnavailable,
        )
    })?;
    Ok(buffer)
}

/// Normalize the fixed polygon first, reflect the moving one and merge
/// their edge directions. Retain counts up to the first geometric blocker.
fn translation_obstacle_convex_with_policy(
    fixed: &Contour2,
    moving: &Contour2,
    policy: &CurveContext,
) -> ExactCurveResult<TranslationObstacleEvidence2> {
    let source_fixed_segment_count = fixed.segments().len();
    let source_moving_segment_count = moving.segments().len();
    let blocked = |fixed_count, moving_count, blocker| TranslationObstacleEvidence2 {
        source_fixed_segment_count,
        source_moving_segment_count,
        normalized_fixed_vertex_count: fixed_count,
        normalized_moving_vertex_count: moving_count,
        obstacle: None,
        blocker: Some(blocker),
    };

    let fixed_vertices =
        match normalized_convex_vertices(fixed, TranslationObstacleOperand2::Fixed, policy)? {
            Ok(vertices) => vertices,
            Err(blocker) => return Ok(blocked(None, None, blocker)),
        };
    let moving_vertices =
        match normalized_convex_vertices(moving, TranslationObstacleOperand2::Moving, policy)? {
            Ok(vertices) => vertices,
            Err(blocker) => {
                return Ok(blocked(Some(fixed_vertices.len()), None, blocker));
            }
        };
    let fixed_count = fixed_vertices.len();
    let moving_count = moving_vertices.len();
    let mut reflected = moving_vertices;
    for vertex in &mut reflected {
        vertex.point =
            Point2::try_new(-vertex.point.x(), -vertex.point.y()).map_err(construction_error)?;
    }
    let mut vertex_sources = obstacle_buffer(fixed_count + moving_count)?;
    if merge_convex_minkowski(fixed_vertices, reflected, policy, &mut vertex_sources).is_err() {
        return Ok(blocked(
            Some(fixed_count),
            Some(moving_count),
            TranslationObstacleBlocker2::UncertainOrdering,
        ));
    }
    let boundary = contour_from_points(vertex_sources.iter().map(|pair| {
        let a = fixed.segments()[pair.fixed].start();
        let b = moving.segments()[pair.moving].start();
        let (x, y) = a.delta_from(b);
        Point2::try_new(x, y)
    }))?;
    Ok(TranslationObstacleEvidence2 {
        source_fixed_segment_count,
        source_moving_segment_count,
        normalized_fixed_vertex_count: Some(fixed_count),
        normalized_moving_vertex_count: Some(moving_count),
        obstacle: Some(TranslationObstacle2 {
            vertex_sources,
            boundary,
            fixed_vertex_count: fixed_count,
            moving_vertex_count: moving_count,
        }),
        blocker: None,
    })
}

/// Vertex used for ordering, retaining its address in the input after reflection.
#[derive(Clone)]
struct Vertex {
    /// Segment starting at the untransformed vertex in the input contour.
    source: usize,
    /// Input position or its central reflection for the moving edge merge.
    point: Point2,
}

/// Reject curved and self-contacting boundaries, orient by signed area,
/// remove collinear points and require a strictly positive turn at each corner.
fn normalized_convex_vertices(
    contour: &Contour2,
    operand: TranslationObstacleOperand2,
    policy: &CurveContext,
) -> ExactCurveResult<Result<Vec<Vertex>, TranslationObstacleBlocker2>> {
    let mut vertices = obstacle_buffer(contour.segments().len())?;
    for (segment_index, segment) in contour.segments().iter().enumerate() {
        match segment {
            Segment2::Line(line) => vertices.push(Vertex {
                source: segment_index,
                point: line.start().clone(),
            }),
            _ => {
                return Ok(Err(TranslationObstacleBlocker2::UnsupportedSegment {
                    operand,
                    segment_index,
                }));
            }
        }
    }
    match contour
        .has_self_contacts_with_policy(policy)
        .map_err(construction_error)?
    {
        Classification::Decided(false) => {}
        Classification::Decided(true) => {
            return Ok(Err(TranslationObstacleBlocker2::SelfContact { operand }));
        }
        Classification::Uncertain(reason) if reason.is_resource_failure() => {
            return Err(ExactCurveError::blocked_unattributed(
                CurveOperation2::Construction,
                reason,
            ));
        }
        Classification::Uncertain(_) => {
            return Ok(Err(TranslationObstacleBlocker2::UncertainSelfContact {
                operand,
            }));
        }
    }
    let Some(area) = contour
        .signed_area_with_policy(policy)
        .map_err(construction_error)?
    else {
        return Ok(Err(TranslationObstacleBlocker2::InvalidOrientation {
            operand,
        }));
    };
    match real_sign(&area, policy) {
        Some(RealSign::Positive) => {}
        Some(RealSign::Negative) => vertices.reverse(),
        None => return Ok(Err(TranslationObstacleBlocker2::UncertainOrdering)),
        Some(RealSign::Zero) => {
            return Ok(Err(TranslationObstacleBlocker2::InvalidOrientation {
                operand,
            }));
        }
    }

    vertices = match remove_collinear_vertices(vertices, policy)? {
        Ok(vertices) => vertices,
        Err(()) => return Ok(Err(TranslationObstacleBlocker2::UncertainOrdering)),
    };
    if vertices.len() < 3 {
        return Ok(Err(TranslationObstacleBlocker2::DegenerateContour {
            operand,
        }));
    }
    for vertex_index in 0..vertices.len() {
        let previous = &vertices[(vertex_index + vertices.len() - 1) % vertices.len()].point;
        let current = &vertices[vertex_index].point;
        let next = &vertices[(vertex_index + 1) % vertices.len()].point;
        let (incoming_x, incoming_y) = current.delta_from(previous);
        let (outgoing_x, outgoing_y) = next.delta_from(current);
        let turn = &incoming_x * &outgoing_y - &incoming_y * &outgoing_x;
        match real_sign(&turn, policy) {
            Some(RealSign::Positive) => {}
            Some(RealSign::Negative | RealSign::Zero) => {
                return Ok(Err(
                    TranslationObstacleBlocker2::ConvexDecompositionRequired {
                        operand,
                        vertex_index,
                    },
                ));
            }
            None => return Ok(Err(TranslationObstacleBlocker2::UncertainOrdering)),
        }
    }
    if rotate_to_lowest(&mut vertices, policy).is_err() {
        return Ok(Err(TranslationObstacleBlocker2::UncertainOrdering));
    }
    Ok(Ok(vertices))
}

/// Remove the interior points of straight runs including runs across
/// the closing junction. Self-contact validation has excluded backtracking.
fn remove_collinear_vertices(
    mut vertices: Vec<Vertex>,
    policy: &CurveContext,
) -> ExactCurveResult<Result<Vec<Vertex>, ()>> {
    if vertices.len() <= 3 {
        return Ok(Ok(vertices));
    }
    let mut retained = obstacle_buffer(vertices.len())?;
    loop {
        for index in 0..vertices.len() {
            let previous = &vertices[(index + vertices.len() - 1) % vertices.len()].point;
            let current = &vertices[index];
            let next = &vertices[(index + 1) % vertices.len()].point;
            let (incoming_x, incoming_y) = current.point.delta_from(previous);
            let (outgoing_x, outgoing_y) = next.delta_from(&current.point);
            let turn = &incoming_x * &outgoing_y - &incoming_y * &outgoing_x;
            match real_sign(&turn, policy) {
                Some(RealSign::Zero) => {}
                Some(_) => retained.push(current.clone()),
                None => return Ok(Err(())),
            }
        }
        if retained.len() == vertices.len() || retained.len() <= 3 {
            return Ok(Ok(retained));
        }
        std::mem::swap(&mut vertices, &mut retained);
        retained.clear();
    }
}

/// Rotate a convex cycle to minimum (y, x) so its first outgoing edge
/// starts the increasing polar-angle sequence. Stop on undecided ties.
fn rotate_to_lowest(vertices: &mut [Vertex], policy: &CurveContext) -> Result<(), ()> {
    let mut lowest = 0usize;
    for index in 1..vertices.len() {
        let y_order = compare_reals(
            vertices[index].point.y(),
            vertices[lowest].point.y(),
            policy,
        )
        .ok_or(())?;
        if y_order == Ordering::Less
            || (y_order == Ordering::Equal
                && compare_reals(
                    vertices[index].point.x(),
                    vertices[lowest].point.x(),
                    policy,
                )
                .ok_or(())?
                    == Ordering::Less)
        {
            lowest = index;
        }
    }
    vertices.rotate_left(lowest);
    Ok(())
}

/// Merge strictly increasing edge angles. Both first edges are in the
/// upper half-plane (including positive x). After advancing, the next
/// edge turns by less than a half-turn from the emitted direction.
/// Thus while both lists are live their heads differ by less than π,
/// and a zero cross product means equal directions. Emit the source
/// pair *before* advancing, so closure never needs a scalar equality test.
fn merge_convex_minkowski(
    mut first: Vec<Vertex>,
    mut second: Vec<Vertex>,
    policy: &CurveContext,
    output: &mut Vec<TranslationObstacleVertexSource2>,
) -> Result<(), ()> {
    rotate_to_lowest(&mut first, policy)?;
    rotate_to_lowest(&mut second, policy)?;
    let mut a = polygon_edges(&first).peekable();
    let mut b = polygon_edges(&second).peekable();
    loop {
        let order = match (a.peek(), b.peek()) {
            (None, None) => break,
            (Some(_), None) => RealSign::Positive,
            (None, Some(_)) => RealSign::Negative,
            (Some((_, u)), Some((_, v))) => {
                let cross = &u.0 * &v.1 - &u.1 * &v.0;
                real_sign(&cross, policy).ok_or(())?
            }
        };
        output.push(TranslationObstacleVertexSource2 {
            fixed: a.peek().map_or(first[0].source, |edge| edge.0),
            moving: b.peek().map_or(second[0].source, |edge| edge.0),
        });
        if order != RealSign::Negative {
            a.next();
        }
        if order != RealSign::Positive {
            b.next();
        }
    }
    Ok(())
}

/// Yield each start index and outgoing vector, including the closing edge.
fn polygon_edges(vertices: &[Vertex]) -> impl Iterator<Item = (usize, (Real, Real))> + '_ {
    vertices.iter().enumerate().map(|(index, vertex)| {
        let next = &vertices[(index + 1) % vertices.len()];
        (vertex.source, next.point.delta_from(&vertex.point))
    })
}

/// Materialize each vertex once and close onto the first point by shared
/// handle. Stop on a failed point before constructing its incoming line.
/// Require valid nonzero lines and check the contour junctions.
fn contour_from_points(
    mut points: impl ExactSizeIterator<Item = crate::CurveResult<Point2>>,
) -> ExactCurveResult<Contour2> {
    let mut segments = obstacle_buffer(points.len())?;
    let first = points
        .next()
        .ok_or_else(|| construction_error(CurveError::InsufficientVertices))?
        .map_err(construction_error)?;
    let mut previous = first.clone();
    for next in points.chain(std::iter::once(Ok(first))) {
        let next = next.map_err(construction_error)?;
        let line = LineSeg2::try_new(previous, next.clone()).map_err(construction_error)?;
        segments.push(Segment2::Line(line));
        previous = next;
    }
    Contour2::try_new(segments).map_err(construction_error)
}

/// Exact no-fit sets, source incidence and retry after a denied attempt.
#[cfg(test)]
mod tests {
    use super::*;

    /// Close a checked polygon through the integer fixture vertices.
    fn contour(points: &[(i32, i32)]) -> Contour2 {
        contour_from_points(points.iter().map(|&(x, y)| Ok(pt!(x, y)))).unwrap()
    }

    /// The configuration square spans both the fixed width and the moving width.
    #[test]
    fn rectangle_translation_obstacle_is_exact_expanded_rectangle() {
        let fixed = contour(&[(0, 0), (2, 0), (2, 2), (0, 2)]);
        let moving = contour(&[(0, 0), (1, 0), (1, 1), (0, 1)]);
        let evidence = translation_obstacle_convex(&fixed, &moving).unwrap();
        let obstacle = evidence.obstacle().unwrap();
        assert_eq!(obstacle.merged_edge_count(), 4);
        for (x, location) in [
            (0, ContourPointLocation::Inside),
            (2, ContourPointLocation::Boundary),
            (3, ContourPointLocation::Outside),
        ] {
            assert_eq!(obstacle.classify_translation(&pt!(x, 0)).unwrap(), location);
        }
        assert_eq!(obstacle.boundary().signed_area().unwrap(), Some(r!(9)));
    }

    /// Reversing both inputs leaves the area of the forbidden set unchanged.
    #[test]
    fn clockwise_inputs_normalize_without_changing_forbidden_set() {
        let fixed = contour(&[(0, 0), (0, 2), (2, 2), (2, 0)]);
        let moving = contour(&[(0, 0), (0, 1), (1, 1), (1, 0)]);
        let evidence = translation_obstacle_convex(&fixed, &moving).unwrap();
        assert_eq!(
            evidence
                .obstacle()
                .unwrap()
                .boundary()
                .signed_area()
                .unwrap(),
            Some(r!(9))
        );
    }

    /// The first reflex vertex blocks construction before the moving operand is inspected.
    #[test]
    fn concave_operand_requires_exact_convex_decomposition() {
        let fixed = contour(&[(0, 0), (3, 0), (3, 1), (1, 1), (1, 3), (0, 3)]);
        let moving = contour(&[(0, 0), (1, 0), (1, 1), (0, 1)]);
        let evidence = translation_obstacle_convex(&fixed, &moving).unwrap();
        assert!(evidence.obstacle().is_none());
        assert!(matches!(
            evidence.blocker(),
            Some(TranslationObstacleBlocker2::ConvexDecompositionRequired {
                operand: TranslationObstacleOperand2::Fixed,
                ..
            })
        ));
    }

    /// Cancellation must stop both cache construction and a query with a cheap bounds miss.
    #[test]
    fn cancelled_obstacles_cannot_escape_to_a_cache() {
        use crate::{
            CancellationToken, CurveOperation2, ExactCurveError, UncertaintyReason, WorkBudget,
            WorkKind,
        };
        let square = contour(&[(0, 0), (1, 0), (1, 1), (0, 1)]);
        let build = || translation_obstacle_convex(&square, &square);
        let obstacle = build().unwrap().into_obstacle().unwrap();
        let far = pt!(3, 0);
        let token = CancellationToken::new();
        let run = hypersolve::work_budget::with_cancellable_budget(
            WorkBudget::UNLIMITED,
            &token,
            || {
                token.cancel();
                let constructed = build();
                let location = obstacle.classify_translation(&far);
                assert!(
                    matches!(constructed, Err(ExactCurveError::Blocked(b))
                if b.operation() == CurveOperation2::Construction && b.reason() == UncertaintyReason::BudgetExhausted),
                    "construction returned {:?}",
                    constructed.as_ref().map(|e| e.blocker())
                );
                assert!(
                    matches!(location, Err(ExactCurveError::Blocked(b))
                if b.operation() == CurveOperation2::Classification && b.reason() == UncertaintyReason::BudgetExhausted),
                    "classification returned {location:?}"
                );
            },
        );
        assert_eq!(run.result.unwrap_err().kind(), WorkKind::Cancellation);
        assert_eq!(build().unwrap().obstacle(), Some(&obstacle));
        assert_eq!(
            obstacle.classify_translation(&far).unwrap(),
            ContourPointLocation::Outside
        );
    }

    /// A prior promotion denial also stops a cached contact query under either policy.
    #[test]
    fn denied_work_cannot_publish_contact() {
        use crate::{
            CurveOperation2, ExactCurveError, PredicatePolicy, UncertaintyReason, WorkBudget,
            WorkKind,
        };
        let square = contour(&[(0, 0), (1, 0), (1, 1), (0, 1)]);
        let obstacle = translation_obstacle_convex(&square, &square)
            .unwrap()
            .into_obstacle()
            .unwrap();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let run = crate::evaluate_with_budget(policy, WorkBudget::ZERO, || {
                hypersolve::work_budget::consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
                let location = obstacle.classify_translation(&pt!(1, 0));
                assert!(
                    matches!(location, Err(ExactCurveError::Blocked(b))
                    if b.operation() == CurveOperation2::Classification && b.reason() == UncertaintyReason::BudgetExhausted),
                    "classification returned {location:?}"
                );
            });
            assert_eq!(run.result.unwrap_err().kind(), WorkKind::AlgebraicPromotion);
            let retry = crate::evaluate_under(policy, || obstacle.classify_translation(&pt!(1, 0)));
            assert_eq!(
                retry.certified().unwrap().unwrap(),
                ContourPointLocation::Boundary
            );
        }
    }

    /// Every corner of these distinct right triangles has a known input pair.
    /// Check all six supports in traversal order, including edges produced
    /// after one angle sequence runs out.
    #[test]
    fn asymmetric_obstacle_preserves_every_source_pair() {
        let fixed = contour(&[(0, 0), (4, 0), (0, 3)]);
        let moving = contour(&[(0, 0), (2, 0), (0, 1)]);
        let expected = [(0, -1), (4, -1), (4, 0), (0, 3), (-2, 3), (-2, 0)];
        let pairs = [(0, 2), (1, 2), (1, 0), (2, 0), (2, 1), (0, 1)];
        for policy in [
            crate::PredicatePolicy::STRICT,
            crate::PredicatePolicy::APPROXIMATE_512,
        ] {
            let attempt = crate::evaluate_under(policy, || {
                let obstacle = translation_obstacle_convex(&fixed, &moving)
                    .unwrap()
                    .into_obstacle()
                    .unwrap();
                assert_eq!(obstacle.merged_edge_count(), 6);
                assert_eq!(
                    obstacle.vertex_sources(),
                    pairs.map(|(fixed, moving)| TranslationObstacleVertexSource2 { fixed, moving })
                );
                let boundary = obstacle.boundary();
                assert_eq!(boundary.segments().len(), 6);
                for (edge, (x, y)) in boundary.segments().iter().zip(expected) {
                    assert_eq!(edge.start(), &pt!(x, y));
                }
                assert!(!boundary.has_self_contacts().unwrap());
                assert_eq!(boundary.signed_area().unwrap(), Some(r!(17)));
                assert_eq!(
                    obstacle.classify_translation(&pt!(2, 1)).unwrap(),
                    ContourPointLocation::Inside
                );
                assert_eq!(
                    obstacle.classify_translation(&pt!(2, r!(3 / 2))).unwrap(),
                    ContourPointLocation::Boundary
                );
                assert_eq!(
                    obstacle.classify_translation(&pt!(2, 2)).unwrap(),
                    ContourPointLocation::Outside
                );
            });
            assert!(attempt.is_certified());
        }
    }

    /// The first stationary vertex lies inside a collinear run across the seam.
    /// The moving contour is off the origin and has the opposite winding.
    #[test]
    fn reversed_and_collapsed_runs_keep_their_authored_indices() {
        let fixed = contour(&[(1, 0), (0, 0), (0, 2), (4, 2), (4, 0)]);
        let moving = contour(&[(3, 1), (1, 1), (1, 0), (2, 0), (3, 0)]);
        let report = translation_obstacle_convex(&fixed, &moving).unwrap();
        assert_eq!(
            (
                report.source_fixed_segment_count(),
                report.source_moving_segment_count()
            ),
            (5, 5)
        );
        assert_eq!(
            (
                report.normalized_fixed_vertex_count(),
                report.normalized_moving_vertex_count()
            ),
            (Some(4), Some(4))
        );
        let obstacle = report.obstacle().unwrap();
        assert_eq!(
            (
                obstacle.fixed_vertex_count(),
                obstacle.moving_vertex_count()
            ),
            (4, 4)
        );
        assert_eq!(
            obstacle.vertex_sources(),
            [(1, 0), (4, 1), (3, 2), (2, 4)]
                .map(|(fixed, moving)| TranslationObstacleVertexSource2 { fixed, moving })
        );
        assert_eq!(
            obstacle.boundary(),
            &contour(&[(-3, -1), (3, -1), (3, 2), (-3, 2)])
        );
        let next = translation_obstacle_convex(obstacle.boundary(), &moving)
            .unwrap()
            .into_obstacle()
            .unwrap();
        assert_eq!(
            next.boundary(),
            &contour(&[(-6, -2), (2, -2), (2, 2), (-6, 2)])
        );
    }

    /// Unsupported curves and proved crossings retain the operand and stage that stopped the merge.
    #[test]
    fn blocked_moving_operand_keeps_the_fixed_count() {
        use crate::CircularArc2;
        let fixed = contour(&[(0, 0), (2, 0), (0, 1)]);
        let line = LineSeg2::try_new(pt!(-1, 0), pt!(1, 0)).unwrap();
        let arc = CircularArc2::try_from_center(pt!(1, 0), pt!(-1, 0), pt!(0, 0), false).unwrap();
        let curved = Contour2::try_new(vec![Segment2::Line(line), Segment2::Arc(arc)]).unwrap();
        let crossing = contour(&[(0, 0), (2, 2), (0, 2), (2, 0)]);
        let operand = TranslationObstacleOperand2::Moving;
        for (moving, reason) in [
            (
                curved,
                TranslationObstacleBlocker2::UnsupportedSegment {
                    operand,
                    segment_index: 1,
                },
            ),
            (
                crossing,
                TranslationObstacleBlocker2::SelfContact { operand },
            ),
        ] {
            let report = translation_obstacle_convex(&fixed, &moving).unwrap();
            assert_eq!(report.blocker(), Some(&reason));
            assert_eq!(report.normalized_fixed_vertex_count(), Some(3));
            assert_eq!(report.normalized_moving_vertex_count(), None);
            assert!(report.into_obstacle().is_none());
        }
    }

    /// A scalar identity outside the strict proof frontier can only remove
    /// the middle vertex provisionally. Strict replay must still decline.
    #[test]
    fn provisional_collinearity_keeps_its_receipt() {
        let fixed = contour_from_points(
            [
                pt!(0, 0),
                pt!(1, crate::test_support::terminally_unresolved_zero()),
                pt!(2, 0),
                pt!(2, 1),
                pt!(0, 1),
            ]
            .into_iter()
            .map(Ok),
        )
        .unwrap();
        let moving = contour(&[(0, 0), (1, 0), (1, 1), (0, 1)]);
        let build = || translation_obstacle_convex(&fixed, &moving).unwrap();
        let strict = build();
        assert!(matches!(
            strict.blocker(),
            Some(
                TranslationObstacleBlocker2::UncertainOrdering
                    | TranslationObstacleBlocker2::UncertainSelfContact {
                        operand: TranslationObstacleOperand2::Fixed
                    }
            )
        ));
        let provisional = crate::provisional(build);
        assert!(!provisional.is_certified());
        assert_eq!(
            provisional.as_unverified().obstacle().unwrap().boundary(),
            &contour(&[(-1, -1), (2, -1), (2, 1), (-1, 1)])
        );
        assert_eq!(build(), strict);
    }

    /// Unaddressable source storage is distinct from a denied work budget.
    #[test]
    fn vertex_storage_overflow_is_typed() {
        assert!(
            matches!(obstacle_buffer::<TranslationObstacleVertexSource2>(usize::MAX),
            Err(ExactCurveError::Blocked(b)) if b.operation()==CurveOperation2::Construction && b.reason()==UncertaintyReason::StorageUnavailable)
        );
    }

    /// Six source line boxes need twelve corner owners. After validation
    /// refuse each of the three reflected vertices and six differences.
    /// Retry must recover the complete directed hexagon and provenance.
    #[test]
    fn obstacle_vertex_storage_retry() {
        let fixed = contour(&[(0, 0), (4, 0), (0, 3)]);
        let moving = contour(&[(0, 0), (2, 0), (0, 1)]);
        for policy in [
            crate::PredicatePolicy::STRICT,
            crate::PredicatePolicy::APPROXIMATE_512,
        ] {
            let build = || {
                crate::evaluate_under(policy, || translation_obstacle_convex(&fixed, &moving))
                    .certified()
                    .unwrap()
            };
            for skip in 12..21 {
                assert!(matches!(
                    Point2::refuse_storage(skip, build),
                    Err(ExactCurveError::Blocked(b)) if b.operation() == CurveOperation2::Construction
                        && b.reason() == UncertaintyReason::StorageUnavailable
                ));
            }
            let obstacle = build().unwrap().into_obstacle().unwrap();
            assert_eq!(
                obstacle.boundary(),
                &contour(&[(0, -1), (4, -1), (4, 0), (0, 3), (-2, 3), (-2, 0)])
            );
            assert_eq!(
                obstacle.vertex_sources(),
                [(0, 2), (1, 2), (1, 0), (2, 0), (2, 1), (0, 1)]
                    .map(|(fixed, moving)| TranslationObstacleVertexSource2 { fixed, moving })
            );
        }
    }
}
