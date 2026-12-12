//! Constrained topology and Delaunay triangulation.
//!
//! The implementation handles exact incremental Delaunay point sets, planarizes
//! crossing constraints with exact Steiner points, recovers protected edges by
//! flipping or exact cavity retriangulation, and re-legalizes unprotected
//! edges. Topology-only consumers can omit empty-circle quality work and use a
//! deterministic lexicographic triangulation. The production paths own their
//! topology implementation and have no external triangulation dependency.

use crate::cdt_constraints;
/// Caller-supplied line memberships for constrained triangulation of the indexed point slice.
pub use crate::collinear::CollinearPointFacts;
use crate::context::{TriangulationContext, TriangulationOutcome};
use crate::error::{Error, Result};
use crate::predicate_evaluator::PredicateEvaluator;
use crate::predicates;
use crate::types::{Constraint, ExactPoint, Point2, Real, Triangle};
use crate::types::{Sign, TriangleLocation};

mod topology;
pub(crate) use topology::insert_point as insert_topology_point;

// Sorting a handful of integer edge handles costs more than the exhaustive
// exact test, so retain the simple path until a nontrivial mesh exists.
const LOCATED_CAVITY_THRESHOLD: usize = 4;

// Below this size, rebuilding the compact sparse edge table costs less than
// proving and patching reciprocal local topology. Once the triangulation is
// nontrivial, retain the first checked adjacency and update only the one- or
// two-triangle point split.
const RETAINED_ADJACENCY_THRESHOLD: usize = 16;

/// Triangulation result for an unconstrained 2D point set.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct DelaunayTriangulation {
    /// Stored sites in the order addressed by every triangle.
    points: Vec<ExactPoint>,
    /// Indexed faces. Raw construction leaves their winding and incidence unchecked.
    triangles: Vec<Triangle>,
}

impl DelaunayTriangulation {
    /// Store points and triangle indices unchecked. Use [`Self::validate`] to audit the record.
    pub fn from_parts(points: Vec<ExactPoint>, triangles: Vec<Triangle>) -> Self {
        Self { points, triangles }
    }

    /// Input points stored by the triangulation.
    pub fn points(&self) -> &[ExactPoint] {
        &self.points
    }

    /// Output triangles as input point indices.
    pub fn triangles(&self) -> &[Triangle] {
        &self.triangles
    }

    /// Consume the triangulation into its point and triangle buffers.
    pub fn into_parts(self) -> (Vec<ExactPoint>, Vec<Triangle>) {
        (self.points, self.triangles)
    }

    /// Validate exact Delaunay topology and local empty-circle legality.
    ///
    /// Checks distinct sites, embedded faces, convex-hull coverage and interior
    /// edges under the supplied predicate policy. Distinct collinear sites may
    /// have no faces. The audit can examine quadratically many site and edge
    /// pairs. Predicate cost depends on the coordinates.
    pub fn validate(&self, context: &TriangulationContext) -> Result<TriangulationOutcome<()>> {
        let evaluator = PredicateEvaluator::new(context);
        crate::cdt_validate::validate_delaunay(&evaluator, &self.points, &self.triangles)?;
        Ok(evaluator.finish(()))
    }
}

/// Triangulation result for a 2D point set with constrained edges.
///
/// Constraint insertion can append exact Steiner vertices where caller
/// constraints properly intersect. [`Self::constraints`] returns the original
/// caller constraints, while [`Self::triangles`] indexes into [`Self::points`],
/// which may be longer than the caller's input point buffer.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Debug, PartialEq)]
pub struct ConstrainedTriangulation {
    /// Source sites followed by any Steiner sites used to split crossings.
    points: Vec<ExactPoint>,
    /// Segments in the original caller index space, before splitting.
    constraints: Vec<Constraint>,
    /// Protected subsegments indexed into the complete site table.
    constraint_edges: Vec<Constraint>,
    /// Face indices into the same table, including generated sites.
    triangles: Vec<Triangle>,
}

impl ConstrainedTriangulation {
    /// Store raw parts unchecked, treating every caller constraint as a single protected edge.
    pub fn from_parts(
        points: Vec<ExactPoint>,
        constraints: Vec<Constraint>,
        triangles: Vec<Triangle>,
    ) -> Self {
        Self::from_parts_with_constraint_edges(points, constraints.clone(), constraints, triangles)
    }

    /// Construct a constrained triangulation record with explicit protected
    /// subsegments. The buffers are stored unchecked.
    ///
    /// `constraints` are the caller-visible constraints. `constraint_edges` are
    /// the planarized PSLG edges actually present in the triangulation and may
    /// reference Steiner vertices appended to [`Self::points`].
    pub fn from_parts_with_constraint_edges(
        points: Vec<ExactPoint>,
        constraints: Vec<Constraint>,
        constraint_edges: Vec<Constraint>,
        triangles: Vec<Triangle>,
    ) -> Self {
        Self {
            points,
            constraints,
            constraint_edges,
            triangles,
        }
    }

    /// Points stored by the triangulation.
    ///
    /// For intersecting constraints this can include exact Steiner vertices
    /// appended during PSLG planarization.
    pub fn points(&self) -> &[ExactPoint] {
        &self.points
    }

    /// Caller constraints stored by the triangulation.
    pub fn constraints(&self) -> &[Constraint] {
        &self.constraints
    }

    /// Protected constraint subsegments present as triangulation edges.
    ///
    /// These edges index into [`Self::points`]. They are equal to
    /// [`Self::constraints`] for simple non-intersecting inputs, but differ when
    /// constraints are split at existing vertices or exact intersection
    /// vertices.
    pub fn constraint_edges(&self) -> &[Constraint] {
        &self.constraint_edges
    }

    /// Output triangles as input point indices.
    pub fn triangles(&self) -> &[Triangle] {
        &self.triangles
    }

    /// Return sites, original constraints and triangles, discarding the protected subsegment table.
    pub fn into_parts(self) -> (Vec<ExactPoint>, Vec<Constraint>, Vec<Triangle>) {
        (self.points, self.constraints, self.triangles)
    }

    /// Consume the triangulation into all raw buffers, including protected
    /// planarized constraint edges.
    pub fn into_parts_with_constraint_edges(
        self,
    ) -> (
        Vec<ExactPoint>,
        Vec<Constraint>,
        Vec<Constraint>,
        Vec<Triangle>,
    ) {
        (
            self.points,
            self.constraints,
            self.constraint_edges,
            self.triangles,
        )
    }

    /// Validate exact constrained triangulation topology.
    ///
    /// Checks distinct sites, consistent winding, shared-edge traversal, and that
    /// faces meet only at common vertices or whole edges. Every protected edge
    /// must occur in the mesh, and their union must realize the caller segments.
    /// Disconnected components and holes are allowed. Sites outside all faces
    /// may be unused. Verifying the intended filled domain requires a separate
    /// boundary specification. The audit can examine quadratically many pairs before
    /// checking constraint splits. Predicate failures propagate under `context`.
    pub fn validate(&self, context: &TriangulationContext) -> Result<TriangulationOutcome<()>> {
        let evaluator = PredicateEvaluator::new(context);
        crate::cdt_validate::validate_constrained_record(&evaluator, self, false)?;
        Ok(evaluator.finish(()))
    }

    /// Validate the exact local Delaunay condition on unconstrained interior
    /// edges.
    ///
    /// Runs the topology audit in [`Self::validate`], then applies the
    /// Constrained Delaunay Lemma. After
    /// protected PSLG edges are excluded, each interior edge must satisfy the
    /// empty-circle legality test against the two adjacent triangles.
    pub fn validate_unconstrained_edges_are_delaunay(
        &self,
        context: &TriangulationContext,
    ) -> Result<TriangulationOutcome<()>> {
        let evaluator = PredicateEvaluator::new(context);
        crate::cdt_validate::validate_constrained_record(&evaluator, self, true)?;
        Ok(evaluator.finish(()))
    }
}

/// Triangulate an exact point set with Delaunay edge selection.
///
/// The local edge choices use the empty-circumcircle rule from Delaunay
/// triangulation; the in-circle predicate is evaluated exactly through the
/// crate-local evaluator.
pub fn delaunay(
    context: &TriangulationContext,
    points: &[ExactPoint],
) -> Result<TriangulationOutcome<DelaunayTriangulation>> {
    let evaluator = PredicateEvaluator::new(context);
    let triangulation = delaunay_inner(&evaluator, points)?;
    Ok(evaluator.finish(triangulation))
}

fn delaunay_inner(
    evaluator: &PredicateEvaluator,
    points: &[ExactPoint],
) -> Result<DelaunayTriangulation> {
    validate_unique_points(evaluator, points)?;
    delaunay_from_validated(evaluator, points)
}

fn delaunay_from_validated(
    evaluator: &PredicateEvaluator,
    points: &[ExactPoint],
) -> Result<DelaunayTriangulation> {
    delaunay_from_validated_owned(evaluator, points.to_vec())
}

fn delaunay_from_validated_owned(
    evaluator: &PredicateEvaluator,
    points: Vec<ExactPoint>,
) -> Result<DelaunayTriangulation> {
    let triangles = delaunay_triangles(evaluator, &points)?;
    // Every construction branch admits only nondegenerate, positively
    // oriented triangles and makes each Delaunay choice with the exact
    // in-circle predicate. Re-running the public validator here would repeat
    // those predicates over the completed mesh; callers can still invoke
    // `validate` explicitly on records assembled or deserialized elsewhere.
    Ok(DelaunayTriangulation::from_parts(points, triangles))
}

/// Triangulate an exact point set using a deterministic BRIO-style batch order.
///
/// The input point buffer and every triangle index still refer to the caller's
/// original order. Only the internal Bowyer--Watson insertion schedule changes:
/// a deterministic randomized hierarchy supplies successively larger rounds,
/// and a median spatial traversal improves locality within each round. This is
/// useful for large batches whose caller order is unrelated to geometry.
///
/// For cocircular point sets, Delaunay triangulations are not unique, so this
/// function can choose different valid diagonals than [`delaunay`]. Callers
/// that require the historical insertion-order tie topology should use
/// [`delaunay`].
pub fn delaunay_spatial(
    context: &TriangulationContext,
    points: &[ExactPoint],
) -> Result<TriangulationOutcome<DelaunayTriangulation>> {
    let evaluator = PredicateEvaluator::new(context);
    let triangulation = delaunay_spatial_inner(&evaluator, points)?;
    Ok(evaluator.finish(triangulation))
}

fn delaunay_spatial_inner(
    evaluator: &PredicateEvaluator,
    points: &[ExactPoint],
) -> Result<DelaunayTriangulation> {
    validate_unique_points(evaluator, points)?;
    delaunay_spatial_from_validated(evaluator, points)
}

fn delaunay_spatial_from_validated(
    evaluator: &PredicateEvaluator,
    points: &[ExactPoint],
) -> Result<DelaunayTriangulation> {
    delaunay_spatial_from_validated_owned(evaluator, points.to_vec())
}

fn delaunay_spatial_from_validated_owned(
    evaluator: &PredicateEvaluator,
    points: Vec<ExactPoint>,
) -> Result<DelaunayTriangulation> {
    let triangles = delaunay_triangles_spatial(evaluator, &points)?;
    Ok(DelaunayTriangulation::from_parts(points, triangles))
}

/// Triangulate exact points with constraints.
///
/// The constrained path appends exact intersection vertices for proper
/// constraint crossings, normalizes constraints into internal PSLG
/// subsegments, and recovers those subsegments with exact edge flips or exact
/// cavity retriangulation.
///
/// Closed polygon-with-hole inputs are routed through the boundary-preserving
/// polygon path when `earcut` is enabled. Free sites inside the material join
/// the mesh. Free sites in a hole or outside the exterior retain their point
/// indices but belong to no triangle. Other planar straight-line graphs are
/// triangulated over their convex hull, with protected subsegments excluded
/// from local Delaunay flips. Local legality requires every unprotected
/// interior edge to satisfy the empty-circle test. The returned receipt includes
/// decisions made during site insertion and legalization. If the active policy
/// cannot decide a required predicate, the operation returns [`Error::PredicateUndecided`].
pub fn constrained_delaunay(
    context: &TriangulationContext,
    points: &[ExactPoint],
    constraints: &[Constraint],
) -> Result<TriangulationOutcome<ConstrainedTriangulation>> {
    let evaluator = PredicateEvaluator::new(context);
    let triangulation = constrained_delaunay_inner(&evaluator, points, constraints)?;
    Ok(evaluator.finish(triangulation))
}

/// Triangulate a planar straight-line graph over its complete convex hull.
///
/// Unlike [`constrained_delaunay`], this entry point does not interpret closed
/// constraint cycles as a polygon boundary with holes. Every bounded region on
/// either side of every protected cycle remains triangulated. This is the
/// appropriate domain for surface corefinement and other planar-complex work
/// where an interior ring separates cells instead of removing material.
/// Constraints must already form a PSLG: they may not cross, overlap, or contain
/// an input point that is not one of their endpoints. Invalid structure is
/// rejected rather than silently planarized; use [`constrained_delaunay`] when
/// authored constraints still require exact intersection insertion.
pub fn constrained_delaunay_convex_hull(
    context: &TriangulationContext,
    points: &[ExactPoint],
    constraints: &[Constraint],
) -> Result<TriangulationOutcome<ConstrainedTriangulation>> {
    let evaluator = PredicateEvaluator::new(context);
    let triangulation =
        constrained_delaunay_convex_hull_inner(&evaluator, points.into(), constraints)?;
    Ok(evaluator.finish(triangulation))
}

/// Validate a planar graph and recover its edges over the entire hull. A caller
/// that compacts explicitly closed rings can transfer its owned point buffer.
/// All geometric decisions contribute to the supplied evaluator’s receipt.
pub(crate) fn constrained_delaunay_convex_hull_inner(
    evaluator: &PredicateEvaluator,
    points: std::borrow::Cow<'_, [ExactPoint]>,
    constraints: &[Constraint],
) -> Result<ConstrainedTriangulation> {
    validate_constraints(points.len(), constraints)?;
    validate_unique_points(evaluator, &points)?;
    validate_constraint_geometry(evaluator, &points, constraints, true)?;
    constrained_delaunay_planar_inner(
        evaluator,
        points.into_owned(),
        constraints,
        constraints.to_vec(),
        false,
    )
}

/// Triangulate a planar straight-line graph over its complete convex hull
/// without imposing a Delaunay quality policy.
///
/// Every input point is inserted with exact orientation predicates, then every
/// protected PSLG edge is recovered through the same exact flip/cavity path as
/// [`constrained_delaunay_convex_hull`]. The result covers both sides of closed
/// interior cycles. Unlike the Delaunay entry point, unprotected diagonals are
/// not legalized with empty-circle predicates. This is the appropriate path
/// for topology-only consumers such as surface arrangements.
///
/// Constraints must already be planarized: they may not cross, overlap, or
/// contain an input point other than an endpoint. Every returned triangle is
/// strictly positively oriented in the caller's coordinate axes, and every
/// input constraint is present as a triangulation edge. Unprotected edges follow
/// greedy endpoint-pair order: each admitted diagonal avoids protected edges
/// and interior input vertices. Identical protected cells with the same point
/// set and relative vertex order therefore receive the same triangle sets,
/// independently of surrounding cells and constraint order. Because this checked
/// entry point never inserts Steiner points, the returned triangles index the
/// caller's point slice directly. The active policy and aggregate certainty
/// govern every predicate used to establish those postconditions.
pub fn constrained_triangulation_convex_hull(
    context: &TriangulationContext,
    points: &[ExactPoint],
    constraints: &[Constraint],
) -> Result<TriangulationOutcome<Vec<Triangle>>> {
    constrained_triangulation_convex_hull_with_evaluator(
        PredicateEvaluator::new(context),
        points,
        constraints,
    )
}

/// [`constrained_triangulation_convex_hull`] with point sets that the caller
/// has proved collinear.
///
/// Three points of one line in `collinear` have orientation zero without a
/// determinant, which an exact zero would otherwise need a proof for; their
/// positions along the line are still decided by exact comparisons. Every
/// other predicate, and the postconditions, are those of
/// [`constrained_triangulation_convex_hull`]. The facts' certainty joins the
/// outcome's when a fact is used, and facts that consumed the approximate
/// terminal are ignored under `STRICT`. A fact that names an absent point is
/// invalid input. Binding a nonempty fact set first reserves an operation-local
/// membership index under either policy. A failed reservation returns
/// [`Error::ReservationFailed`]; the caller may retry with the same facts.
pub fn constrained_triangulation_convex_hull_with_collinear_facts(
    context: &TriangulationContext,
    points: &[ExactPoint],
    constraints: &[Constraint],
    collinear: &CollinearPointFacts,
) -> Result<TriangulationOutcome<Vec<Triangle>>> {
    constrained_triangulation_convex_hull_with_evaluator(
        PredicateEvaluator::with_collinear_facts(context, points, collinear)?,
        points,
        constraints,
    )
}

fn constrained_triangulation_convex_hull_with_evaluator(
    evaluator: PredicateEvaluator,
    points: &[ExactPoint],
    constraints: &[Constraint],
) -> Result<TriangulationOutcome<Vec<Triangle>>> {
    validate_constraints(points.len(), constraints)?;
    validate_unique_points(&evaluator, points)?;
    validate_constraint_geometry(&evaluator, points, constraints, true)?;

    let topology::PointTriangulation {
        triangles,
        topology,
    } = topology::triangulate_point_set(&evaluator, points)?;
    let triangles = crate::cdt_insert::insert_constraints_topology(
        &evaluator,
        points,
        triangles,
        constraints,
        topology,
    )?;
    crate::cdt_validate::validate_constrained_convex_hull_topology(
        &evaluator,
        points,
        constraints,
        &triangles,
    )?;
    Ok(evaluator.finish(triangles))
}

pub(crate) fn constrained_delaunay_inner(
    evaluator: &PredicateEvaluator,
    points: &[ExactPoint],
    constraints: &[Constraint],
) -> Result<ConstrainedTriangulation> {
    constrained_delaunay_inner_with_polygon_dispatch(evaluator, points, constraints, true)
}

fn constrained_delaunay_inner_with_polygon_dispatch(
    evaluator: &PredicateEvaluator,
    points: &[ExactPoint],
    constraints: &[Constraint],
    dispatch_closed_polygon: bool,
) -> Result<ConstrainedTriangulation> {
    validate_constraints(points.len(), constraints)?;
    validate_unique_points(evaluator, points)?;

    if constraints.is_empty() {
        return constrained_delaunay_planar_inner(
            evaluator,
            points.to_vec(),
            constraints,
            Vec::new(),
            dispatch_closed_polygon,
        );
    }

    let planar = crate::cdt_insert::planarize_constraints(evaluator, points, constraints)?;
    let points = planar.points;
    let internal_constraints = planar.constraints;
    validate_constraint_geometry(evaluator, &points, &internal_constraints, false)?;

    constrained_delaunay_planar_inner(
        evaluator,
        points,
        constraints,
        internal_constraints,
        dispatch_closed_polygon,
    )
}

fn constrained_delaunay_planar_inner(
    evaluator: &PredicateEvaluator,
    points: Vec<ExactPoint>,
    public_constraints: &[Constraint],
    internal_constraints: Vec<Constraint>,
    dispatch_closed_polygon: bool,
) -> Result<ConstrainedTriangulation> {
    if internal_constraints.is_empty() {
        let triangulation = delaunay_from_validated_owned(evaluator, points)?;
        return Ok(ConstrainedTriangulation::from_parts_with_constraint_edges(
            triangulation.points,
            Vec::new(),
            Vec::new(),
            triangulation.triangles,
        ));
    }

    if dispatch_closed_polygon
        && let Some(polygon) = cdt_constraints::polygon_from_closed_constraints(
            evaluator,
            &points,
            &internal_constraints,
        )?
    {
        // Closed-constraint recognition has already proved ring topology.
        // Policy-independent structural facts can guide later scheduling;
        // winding, convexity, and other policy-derived decisions remain local
        // to this operation and use this same evaluator.
        #[cfg(feature = "earcut")]
        {
            let triangles = triangulate_constraint_polygon(evaluator, &points, &polygon)?;
            let triangulation = ConstrainedTriangulation::from_parts_with_constraint_edges(
                points,
                public_constraints.to_vec(),
                internal_constraints,
                triangles,
            );
            crate::cdt_validate::validate_constrained_topology(
                evaluator,
                &triangulation.points,
                &triangulation.constraint_edges,
                &triangulation.triangles,
            )?;
            return Ok(triangulation);
        }

        #[cfg(not(feature = "earcut"))]
        {
            // Without the boundary-preserving polygon module, a closed ring is
            // still a valid PSLG. Fall through to exact edge recovery over the
            // convex hull instead of rejecting the input. This keeps the
            // feature matrix faithful to the exact-computation contract: a
            // missing fast object-level algorithm must not force an approximate
            // or absent topology decision when the exact predicate path can
            // still decide it.
            let _ = polygon;
        }
    }

    let base = match constrained_edges_already_delaunay(
        evaluator,
        points,
        &internal_constraints,
        public_constraints,
    )? {
        Ok(triangulation) => return Ok(triangulation),
        Err(base) => base,
    };

    let (points, base_triangles) = base.into_parts();
    let triangles = crate::cdt_insert::insert_constraints(
        evaluator,
        &points,
        base_triangles,
        &internal_constraints,
    )?;
    let triangulation = ConstrainedTriangulation::from_parts_with_constraint_edges(
        points,
        public_constraints.to_vec(),
        internal_constraints,
        triangles,
    );
    crate::cdt_validate::validate_constrained_convex_hull_delaunay(
        evaluator,
        &triangulation.points,
        &triangulation.constraint_edges,
        &triangulation.triangles,
    )?;
    Ok(triangulation)
}

/// Seed the selected material with its ring triangulation, insert remaining material
/// sites in caller order, then restore local Delaunay legality on shared edges.
#[cfg(feature = "earcut")]
fn triangulate_constraint_polygon(
    evaluator: &PredicateEvaluator,
    points: &[ExactPoint],
    polygon: &cdt_constraints::ConstraintPolygon,
) -> Result<Vec<Triangle>> {
    let (flat_points, hole_indices, mut source_indices) = polygon.to_flat_polygon(points);
    let flat = crate::earcut::triangulate_inner(evaluator, &flat_points, &hole_indices)?;
    if !flat.len().is_multiple_of(3) {
        return Err(Error::InvalidInput {
            reason: "polygon triangulation index count is not a multiple of three",
        });
    }
    if flat.iter().any(|&index| index >= source_indices.len()) {
        return Err(Error::InvalidInput {
            reason: "polygon triangulation index is out of bounds",
        });
    }
    let mut triangles = flat
        .as_chunks::<3>()
        .0
        .iter()
        .map(|tri| {
            [
                source_indices[tri[0]],
                source_indices[tri[1]],
                source_indices[tri[2]],
            ]
        })
        .collect::<Vec<_>>();

    let mut topology = None;
    if source_indices.len() < points.len() {
        // The flat-to-source map has served its purpose. Reuse it to skip ring
        // sites, including sites inserted into constraint segments by planarization.
        source_indices.sort_unstable();
        for (index, point) in points.iter().enumerate() {
            if source_indices.binary_search(&index).is_err()
                && polygon.contains_free_site(evaluator, points, point)?
            {
                topology::insert_point(evaluator, points, &mut triangles, index, &mut topology)?;
            }
        }
    }
    if triangles.len() > 1 {
        let adjacency = match topology {
            Some(retained) => Some(*retained),
            None if triangles.len() >= RETAINED_ADJACENCY_THRESHOLD => Some(
                crate::cdt_insert::TriangleTopology::new(&triangles, points.len())?,
            ),
            None => None,
        };
        crate::cdt_insert::legalize_polygon_interior(evaluator, points, &mut triangles, adjacency)?;
    }
    Ok(triangles)
}

fn delaunay_triangles(evaluator: &PredicateEvaluator, points: &[Point2]) -> Result<Vec<Triangle>> {
    match points.len() {
        0..=2 => Ok(Vec::new()),
        3 => triangle_if_not_degenerate(evaluator, points, [0, 1, 2])
            .map(|triangle| triangle.into_iter().collect()),
        4 => delaunay_quad(evaluator, points),
        _ => incremental_delaunay(evaluator, points),
    }
}

fn delaunay_triangles_spatial(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
) -> Result<Vec<Triangle>> {
    match points.len() {
        0..=4 => delaunay_triangles(evaluator, points),
        _ => {
            let order = brio_insertion_order(evaluator, points)?;
            incremental_delaunay_in_order(evaluator, points, &order)
        }
    }
}

fn triangle_if_not_degenerate(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    triangle: Triangle,
) -> Result<Option<Triangle>> {
    let sign = predicates::orient2(
        evaluator,
        &points[triangle[0]],
        &points[triangle[1]],
        &points[triangle[2]],
    )?;
    Ok((sign != Sign::Zero).then_some(oriented_triangle(sign, triangle)))
}

fn delaunay_quad(evaluator: &PredicateEvaluator, points: &[Point2]) -> Result<Vec<Triangle>> {
    if let Some(triangles) = triangulate_interior_point(evaluator, points)? {
        return Ok(triangles);
    }

    // Preserve the point-zero candidates as the fast prefix, then try their
    // complements: the empty-circle condition can select either diagonal.
    for diagonal in [
        (0, 1, 2, 3),
        (0, 2, 1, 3),
        (0, 3, 1, 2),
        (2, 3, 0, 1),
        (1, 3, 0, 2),
        (1, 2, 0, 3),
    ] {
        let (a, b, c, d) = diagonal;
        let ac = predicates::orient2(evaluator, &points[a], &points[b], &points[c])?;
        let ad = predicates::orient2(evaluator, &points[a], &points[b], &points[d])?;
        if !opposite_sides(ac, ad) {
            continue;
        }

        if diagonal_is_delaunay(evaluator, points, a, b, c, d)? {
            return Ok(vec![
                oriented_triangle(ac, [a, b, c]),
                oriented_triangle(ad.reversed(), [a, d, b]),
            ]);
        }
    }

    Err(Error::InvalidInput {
        reason: "four-point set is degenerate",
    })
}

fn triangulate_interior_point(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
) -> Result<Option<Vec<Triangle>>> {
    for interior in 0..4 {
        let outer = (0..4)
            .filter(|&index| index != interior)
            .collect::<Vec<_>>();
        let location = evaluator.classify_point_triangle(
            &points[outer[0]],
            &points[outer[1]],
            &points[outer[2]],
            &points[interior],
        )?;
        match location {
            TriangleLocation::Inside => {
                return Ok(Some(vec![
                    make_oriented(evaluator, points, [interior, outer[0], outer[1]])?,
                    make_oriented(evaluator, points, [interior, outer[1], outer[2]])?,
                    make_oriented(evaluator, points, [interior, outer[2], outer[0]])?,
                ]));
            }
            TriangleLocation::OnEdge => {
                return triangulate_point_on_triangle_edge(
                    evaluator,
                    points,
                    interior,
                    [outer[0], outer[1], outer[2]],
                )
                .map(Some);
            }
            TriangleLocation::Degenerate
            | TriangleLocation::Outside
            | TriangleLocation::OnVertex => {}
        }
    }
    Ok(None)
}

fn triangulate_point_on_triangle_edge(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    point: usize,
    triangle: Triangle,
) -> Result<Vec<Triangle>> {
    for edge_index in 0..3 {
        let a = triangle[edge_index];
        let b = triangle[(edge_index + 1) % 3];
        let c = triangle[(edge_index + 2) % 3];
        if predicates::point_on_segment(evaluator, &points[a], &points[b], &points[point])? {
            return Ok(vec![
                make_oriented(evaluator, points, [a, point, c])?,
                make_oriented(evaluator, points, [point, b, c])?,
            ]);
        }
    }

    Err(Error::InvalidInput {
        reason: "edge point was not on a triangle edge",
    })
}

fn diagonal_is_delaunay(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    a: usize,
    b: usize,
    c: usize,
    d: usize,
) -> Result<bool> {
    let abc = predicates::orient2(evaluator, &points[a], &points[b], &points[c])?;
    let abd = predicates::orient2(evaluator, &points[a], &points[b], &points[d])?;
    let d_in_abc = incircle_inside(evaluator, points, [a, b, c], d, abc)?;
    let c_in_abd = incircle_inside(evaluator, points, [a, d, b], c, abd.reversed())?;
    Ok(!d_in_abc && !c_in_abd)
}

fn incircle_inside(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    triangle: Triangle,
    point: usize,
    orientation: Sign,
) -> Result<bool> {
    let sign = evaluator.incircle2(
        &points[triangle[0]],
        &points[triangle[1]],
        &points[triangle[2]],
        &points[point],
    )?;
    Ok(matches!(
        (orientation, sign),
        (Sign::Positive, Sign::Positive) | (Sign::Negative, Sign::Negative)
    ))
}

fn incircle_inside_or_on_positive(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    triangle: Triangle,
    point: usize,
) -> Result<bool> {
    // Incremental Bowyer-Watson insertion creates the seed and every cavity
    // replacement through `make_oriented`, so active triangles carry a
    // certified positive-orientation invariant. Reuse that object fact rather
    // than evaluating the orientation determinant again for every candidate
    // point/circumcircle pair.
    let sign = evaluator.incircle2(
        &points[triangle[0]],
        &points[triangle[1]],
        &points[triangle[2]],
        &points[point],
    )?;
    Ok(matches!(sign, Sign::Positive | Sign::Zero))
}

fn incremental_delaunay(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
) -> Result<Vec<Triangle>> {
    incremental_delaunay_in_order(evaluator, points, &(0..points.len()).collect::<Vec<_>>())
}

fn incremental_delaunay_in_order(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    insertion_order: &[usize],
) -> Result<Vec<Triangle>> {
    let two = PredicateEvaluator::from_i64(2);
    let mut super_scale = PredicateEvaluator::from_i64(64);
    loop {
        let triangles =
            incremental_delaunay_attempt(evaluator, points, insertion_order, &super_scale)?;
        if crate::cdt_validate::triangulates_convex_hull(evaluator, points, &triangles)? {
            return Ok(triangles);
        }
        super_scale = PredicateEvaluator::mul(&super_scale, &two);
    }
}

fn incremental_delaunay_attempt(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    insertion_order: &[usize],
    super_scale: &Real,
) -> Result<Vec<Triangle>> {
    let mut work_points = points.to_vec();
    let first_super = work_points.len();
    work_points.extend(super_triangle(evaluator, points, super_scale)?);

    // This is the Bowyer-Watson empty-circumcircle update: remove every
    // triangle whose circumcircle contains the inserted point, then stitch the
    // boundary cavity back to the point. The empty-circle test is evaluated by
    // the operation's predicate evaluator.
    let mut triangles = vec![make_oriented(
        evaluator,
        &work_points,
        [first_super, first_super + 1, first_super + 2],
    )?];

    for &point in insertion_order {
        let mut bad = vec![false; triangles.len()];
        if triangles.len() >= LOCATED_CAVITY_THRESHOLD {
            let neighbors = triangle_neighbors(&triangles)?;
            if let Some(seed) = locate_triangle(
                evaluator,
                &work_points,
                &triangles,
                &neighbors,
                point,
                triangles.len().saturating_sub(1),
            )? {
                let mut visited = vec![false; triangles.len()];
                let mut pending = vec![seed];
                while let Some(triangle_index) = pending.pop() {
                    if visited[triangle_index] {
                        continue;
                    }
                    visited[triangle_index] = true;
                    if incircle_inside_or_on_positive(
                        evaluator,
                        &work_points,
                        triangles[triangle_index],
                        point,
                    )? {
                        bad[triangle_index] = true;
                        pending.extend(neighbors[triangle_index].iter().flatten().copied());
                    }
                }
                if !bad.iter().any(|is_bad| *is_bad) {
                    mark_bad_triangles_exhaustive(
                        evaluator,
                        &work_points,
                        &triangles,
                        point,
                        &mut bad,
                    )?;
                }
            } else {
                mark_bad_triangles_exhaustive(
                    evaluator,
                    &work_points,
                    &triangles,
                    point,
                    &mut bad,
                )?;
            }
        } else {
            mark_bad_triangles_exhaustive(evaluator, &work_points, &triangles, point, &mut bad)?;
        }

        let mut cavity = Vec::new();
        for (&triangle, is_bad) in triangles.iter().zip(&bad) {
            if *is_bad {
                add_cavity_edge(&mut cavity, Edge::new(triangle[0], triangle[1]));
                add_cavity_edge(&mut cavity, Edge::new(triangle[1], triangle[2]));
                add_cavity_edge(&mut cavity, Edge::new(triangle[2], triangle[0]));
            }
        }
        triangles = triangles
            .into_iter()
            .zip(bad)
            .filter_map(|(triangle, is_bad)| (!is_bad).then_some(triangle))
            .collect();

        for edge in cavity {
            match make_oriented(evaluator, &work_points, [edge.from, edge.to, point]) {
                Ok(triangle) => triangles.push(triangle),
                Err(Error::InvalidInput {
                    reason: "degenerate triangle",
                }) => {}
                Err(error) => return Err(error),
            }
        }
    }

    triangles.retain(|triangle| !triangle.iter().any(|&index| index >= first_super));
    Ok(triangles)
}

fn brio_insertion_order(evaluator: &PredicateEvaluator, points: &[Point2]) -> Result<Vec<usize>> {
    // A minimum first-round population avoids spending exact spatial-sort
    // comparisons on many tiny buckets. Above that floor, splitmix-assigned
    // levels produce the geometrically growing rounds of a biased randomized
    // insertion order without adding an RNG or making results process-seeded.
    const MIN_FIRST_ROUND: usize = 16;
    let mut highest_level = 0_usize;
    while (points.len() >> (highest_level + 1)) >= MIN_FIRST_ROUND {
        highest_level += 1;
    }

    let mut rounds = vec![Vec::new(); highest_level + 1];
    for point in 0..points.len() {
        let level = (splitmix64(point as u64).trailing_zeros() as usize).min(highest_level);
        rounds[level].push(point);
    }

    let mut order = Vec::with_capacity(points.len());
    for round in rounds.iter_mut().rev() {
        spatial_median_order(evaluator, points, round, false)?;
        order.append(round);
    }
    Ok(order)
}

fn splitmix64(mut value: u64) -> u64 {
    value = value.wrapping_add(0x9e37_79b9_7f4a_7c15);
    value = (value ^ (value >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    value = (value ^ (value >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    value ^ (value >> 31)
}

fn spatial_median_order(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    indices: &mut [usize],
    split_y: bool,
) -> Result<()> {
    if indices.len() <= 1 {
        return Ok(());
    }

    let midpoint = indices.len() / 2;
    select_spatial_nth(evaluator, points, indices, midpoint, split_y)?;

    let (lower, upper) = indices.split_at_mut(midpoint);
    spatial_median_order(evaluator, points, lower, !split_y)?;
    spatial_median_order(evaluator, points, &mut upper[1..], !split_y)
}

fn select_spatial_nth(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    indices: &mut [usize],
    nth: usize,
    compare_y_first: bool,
) -> Result<()> {
    // `slice::select_nth_unstable_by` cannot propagate a fallible exact
    // comparison without making its comparator stateful and potentially
    // inconsistent after an error. This compact quickselect keeps comparison
    // failure explicit and leaves topology untouched if scheduling cannot be
    // decided.
    let mut lower = 0;
    let mut upper = indices.len();
    while upper - lower > 1 {
        let pivot_position = lower + (upper - lower) / 2;
        indices.swap(pivot_position, upper - 1);
        let pivot = indices[upper - 1];
        let mut split = lower;
        for candidate in lower..upper - 1 {
            if spatial_point_cmp(
                evaluator,
                points,
                indices[candidate],
                pivot,
                compare_y_first,
            )? == std::cmp::Ordering::Less
            {
                indices.swap(candidate, split);
                split += 1;
            }
        }
        indices.swap(split, upper - 1);
        match split.cmp(&nth) {
            std::cmp::Ordering::Less => lower = split + 1,
            std::cmp::Ordering::Greater => upper = split,
            std::cmp::Ordering::Equal => return Ok(()),
        }
    }
    Ok(())
}

fn spatial_point_cmp(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    left: usize,
    right: usize,
    compare_y_first: bool,
) -> Result<std::cmp::Ordering> {
    let (left_primary, left_secondary) = if compare_y_first {
        (&points[left].y, &points[left].x)
    } else {
        (&points[left].x, &points[left].y)
    };
    let (right_primary, right_secondary) = if compare_y_first {
        (&points[right].y, &points[right].x)
    } else {
        (&points[right].x, &points[right].y)
    };
    let primary = evaluator.cmp(left_primary, right_primary)?;
    if primary != std::cmp::Ordering::Equal {
        return Ok(primary);
    }
    Ok(evaluator
        .cmp(left_secondary, right_secondary)?
        .then(left.cmp(&right)))
}

fn mark_bad_triangles_exhaustive(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    triangles: &[Triangle],
    point: usize,
    bad: &mut [bool],
) -> Result<()> {
    for (triangle_index, &triangle) in triangles.iter().enumerate() {
        if incircle_inside_or_on_positive(evaluator, points, triangle, point)? {
            bad[triangle_index] = true;
        }
    }
    Ok(())
}

pub(crate) fn triangle_neighbors(triangles: &[Triangle]) -> Result<Vec<[Option<usize>; 3]>> {
    let mut neighbors = vec![[None; 3]; triangles.len()];
    if triangles.is_empty() {
        return Ok(neighbors);
    }
    let table_capacity = triangles
        .len()
        .checked_mul(2)
        .and_then(|edges| edges.checked_add(1))
        .and_then(usize::checked_next_power_of_two)
        .ok_or(Error::InvalidInput {
            reason: "triangle adjacency capacity overflow",
        })?
        .max(8);
    // A connected triangulated disk has at most `2T + 1` unique edges: the
    // upper bound is reached when every finite vertex lies on its boundary.
    // Keep the table sparse without paying to sort all three edge occurrences
    // after every insertion. The bounded probe below turns any violated
    // occupancy invariant into a typed error rather than an unbounded search.
    let mut table = vec![NeighborEdgeSlot::EMPTY; table_capacity];
    let mask = table_capacity - 1;

    for (triangle_index, triangle) in triangles.iter().enumerate() {
        let owner_base = triangle_index
            .checked_mul(3)
            .filter(|owner| *owner <= NeighborEdgeSlot::PAIRED - 3)
            .ok_or(Error::InvalidInput {
                reason: "triangle adjacency owner overflow",
            })?;
        for (edge_index, (from, to)) in [
            (triangle[0], triangle[1]),
            (triangle[1], triangle[2]),
            (triangle[2], triangle[0]),
        ]
        .into_iter()
        .enumerate()
        {
            let (from, to) = (from.min(to), from.max(to));
            let mut position = neighbor_edge_hash(from, to) & mask;
            let owner = owner_base + edge_index;
            let mut probes = 0;
            loop {
                let slot = &mut table[position];
                if slot.owner == usize::MAX {
                    *slot = NeighborEdgeSlot { from, to, owner };
                    break;
                }
                if slot.from == from && slot.to == to {
                    if slot.owner == NeighborEdgeSlot::PAIRED {
                        return Err(Error::InvalidInput {
                            reason: "Delaunay edge has more than two incident faces",
                        });
                    }
                    let first_triangle = slot.owner / 3;
                    let first_edge = slot.owner % 3;
                    neighbors[first_triangle][first_edge] = Some(triangle_index);
                    neighbors[triangle_index][edge_index] = Some(first_triangle);
                    slot.owner = NeighborEdgeSlot::PAIRED;
                    break;
                }
                probes += 1;
                if probes == table_capacity {
                    return Err(Error::InvalidInput {
                        reason: "triangle adjacency table occupancy invariant failed",
                    });
                }
                position = (position + 1) & mask;
            }
        }
    }
    Ok(neighbors)
}

#[derive(Clone, Copy)]
struct NeighborEdgeSlot {
    from: usize,
    to: usize,
    owner: usize,
}

impl NeighborEdgeSlot {
    const PAIRED: usize = usize::MAX - 1;
    const EMPTY: Self = Self {
        from: 0,
        to: 0,
        owner: usize::MAX,
    };
}

fn neighbor_edge_hash(from: usize, to: usize) -> usize {
    splitmix64((from as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15) ^ (to as u64).rotate_left(32))
        as usize
}

fn locate_triangle(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    triangles: &[Triangle],
    neighbors: &[[Option<usize>; 3]],
    point: usize,
    seed: usize,
) -> Result<Option<usize>> {
    if triangles.is_empty() {
        return Ok(None);
    }
    let mut current = seed.min(triangles.len() - 1);
    let mut visited = vec![false; triangles.len()];
    while !visited[current] {
        visited[current] = true;
        let triangle = triangles[current];
        let mut crossed_edge = false;
        for (edge_index, (from, to)) in [
            (triangle[0], triangle[1]),
            (triangle[1], triangle[2]),
            (triangle[2], triangle[0]),
        ]
        .into_iter()
        .enumerate()
        {
            if predicates::orient2(evaluator, &points[from], &points[to], &points[point])?
                == Sign::Negative
            {
                crossed_edge = true;
                let Some(neighbor) = neighbors[current][edge_index] else {
                    return Ok(None);
                };
                current = neighbor;
                break;
            }
        }
        if !crossed_edge {
            return Ok(Some(current));
        }
    }
    Ok(None)
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct Edge {
    from: usize,
    to: usize,
}

impl Edge {
    const fn new(from: usize, to: usize) -> Self {
        Self { from, to }
    }

    const fn same_undirected(self, other: Self) -> bool {
        (self.from == other.from && self.to == other.to)
            || (self.from == other.to && self.to == other.from)
    }
}

fn add_cavity_edge(edges: &mut Vec<Edge>, edge: Edge) {
    if let Some(position) = edges
        .iter()
        .position(|candidate| candidate.same_undirected(edge))
    {
        edges.remove(position);
    } else {
        edges.push(edge);
    }
}

fn super_triangle(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    scale: &Real,
) -> Result<[Point2; 3]> {
    let bounds = Bounds::from_points(evaluator, points)?;
    let dx = PredicateEvaluator::sub(&bounds.max_x, &bounds.min_x);
    let dy = PredicateEvaluator::sub(&bounds.max_y, &bounds.min_y);
    let span = if evaluator.cmp(&dx, &dy)? == std::cmp::Ordering::Less {
        dy
    } else {
        dx
    };
    let one = PredicateEvaluator::from_i64(1);
    let two = PredicateEvaluator::from_i64(2);
    let radius = PredicateEvaluator::add(&PredicateEvaluator::mul(&span, scale), &one);
    let double_radius = PredicateEvaluator::mul(&radius, &two);
    let mid_x =
        PredicateEvaluator::div(&PredicateEvaluator::add(&bounds.min_x, &bounds.max_x), &two)?;
    let mid_y =
        PredicateEvaluator::div(&PredicateEvaluator::add(&bounds.min_y, &bounds.max_y), &two)?;

    Ok([
        Point2::new(
            PredicateEvaluator::sub(&mid_x, &double_radius),
            PredicateEvaluator::sub(&mid_y, &radius),
        ),
        Point2::new(
            mid_x.clone(),
            PredicateEvaluator::add(&mid_y, &double_radius),
        ),
        Point2::new(
            PredicateEvaluator::add(&mid_x, &double_radius),
            PredicateEvaluator::sub(&mid_y, &radius),
        ),
    ])
}

#[derive(Clone, Debug)]
struct Bounds {
    min_x: Real,
    max_x: Real,
    min_y: Real,
    max_y: Real,
}

impl Bounds {
    fn from_points(evaluator: &PredicateEvaluator, points: &[Point2]) -> Result<Self> {
        let Some(first) = points.first() else {
            return Err(Error::InvalidInput {
                reason: "Delaunay point set must be non-empty",
            });
        };

        let mut bounds = Bounds {
            min_x: first.x.clone(),
            max_x: first.x.clone(),
            min_y: first.y.clone(),
            max_y: first.y.clone(),
        };

        for point in &points[1..] {
            if evaluator.cmp(&point.x, &bounds.min_x)? == std::cmp::Ordering::Less {
                bounds.min_x = point.x.clone();
            }
            if evaluator.cmp(&point.x, &bounds.max_x)? == std::cmp::Ordering::Greater {
                bounds.max_x = point.x.clone();
            }
            if evaluator.cmp(&point.y, &bounds.min_y)? == std::cmp::Ordering::Less {
                bounds.min_y = point.y.clone();
            }
            if evaluator.cmp(&point.y, &bounds.max_y)? == std::cmp::Ordering::Greater {
                bounds.max_y = point.y.clone();
            }
        }

        Ok(bounds)
    }
}

fn make_oriented(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    triangle: Triangle,
) -> Result<Triangle> {
    let sign = predicates::orient2(
        evaluator,
        &points[triangle[0]],
        &points[triangle[1]],
        &points[triangle[2]],
    )?;
    if sign == Sign::Zero {
        return Err(Error::InvalidInput {
            reason: "degenerate triangle",
        });
    }
    Ok(oriented_triangle(sign, triangle))
}

fn oriented_triangle(sign: Sign, mut triangle: Triangle) -> Triangle {
    if sign == Sign::Negative {
        triangle.swap(1, 2);
    }
    triangle
}

fn opposite_sides(first: Sign, second: Sign) -> bool {
    matches!(
        (first, second),
        (Sign::Negative, Sign::Positive) | (Sign::Positive, Sign::Negative)
    )
}

/// Require two different in-range source indices for each caller segment.
pub(super) fn validate_constraints(point_count: usize, constraints: &[Constraint]) -> Result<()> {
    for constraint in constraints {
        if constraint.from >= point_count || constraint.to >= point_count {
            return Err(Error::InvalidInput {
                reason: "constraint index out of bounds",
            });
        }
        if constraint.from == constraint.to {
            return Err(Error::InvalidInput {
                reason: "constraint endpoints must differ",
            });
        }
    }

    Ok(())
}

/// Check indexed segments for proper crossings and positive-length overlaps between nonincident edges.
/// When requested, also reject any nonendpoint site on a segment.
fn validate_constraint_geometry(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    constraints: &[Constraint],
    reject_unsplit_points: bool,
) -> Result<()> {
    let approximate_points = exact_points_f64(points);
    if let Some(intersection) = crossing_or_overlap(
        evaluator,
        points,
        constraints,
        approximate_points.as_deref(),
    )? {
        let reason = if intersection.is_proper_crossing() {
            "properly crossing constraints are not supported"
        } else {
            "overlapping constraints are not supported"
        };
        return Err(Error::InvalidInput { reason });
    }

    if !reject_unsplit_points {
        return Ok(());
    }
    for &constraint in constraints {
        for point in 0..points.len() {
            if point == constraint.from || point == constraint.to {
                continue;
            }
            if approximate_points.as_ref().is_some_and(|points| {
                !approximate_point_within_constraint_bounds(points, constraint, point)
            }) {
                continue;
            }
            if predicates::point_on_segment(
                evaluator,
                &points[constraint.from],
                &points[constraint.to],
                &points[point],
            )? {
                return Err(Error::InvalidInput {
                    reason: "constraint contains an unsplit point",
                });
            }
        }
    }

    Ok(())
}

/// Return the first proper crossing or positive-length overlap among indexed
/// segments. Repeated edges count as identical. Other pairs sharing an endpoint
/// are skipped; callers check nonincident sites separately to detect a segment
/// passing through a vertex. A finite rounded table may exclude disjoint boxes.
pub(super) fn crossing_or_overlap(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    constraints: &[Constraint],
    approximate_points: Option<&[[f64; 2]]>,
) -> Result<Option<predicates::SegmentIntersection>> {
    for first in 0..constraints.len() {
        for second in first + 1..constraints.len() {
            let a = constraints[first];
            let b = constraints[second];
            if (a.from == b.from && a.to == b.to) || (a.from == b.to && a.to == b.from) {
                return Ok(Some(predicates::SegmentIntersection::Identical));
            }
            if constraints_share_endpoint(a, b) {
                continue;
            }
            if approximate_points
                .is_some_and(|points| !approximate_constraint_bounds_overlap(points, a, b))
            {
                continue;
            }

            let intersection = predicates::segment_intersection(
                evaluator,
                &points[a.from],
                &points[a.to],
                &points[b.from],
                &points[b.to],
            )?;
            if intersection.is_proper_crossing() || intersection.has_positive_length_overlap() {
                return Ok(Some(intersection));
            }
        }
    }
    Ok(None)
}

fn constraints_share_endpoint(first: Constraint, second: Constraint) -> bool {
    first.from == second.from
        || first.from == second.to
        || first.to == second.from
        || first.to == second.to
}

fn constrained_edges_already_delaunay(
    evaluator: &PredicateEvaluator,
    points: Vec<ExactPoint>,
    constraints: &[Constraint],
    public_constraints: &[Constraint],
) -> Result<std::result::Result<ConstrainedTriangulation, DelaunayTriangulation>> {
    let triangulation = if points.len() >= 32 {
        delaunay_spatial_from_validated_owned(evaluator, points)?
    } else {
        delaunay_from_validated_owned(evaluator, points)?
    };

    // Exact fast path: if every requested constrained segment already exists
    // in the unconstrained Delaunay triangulation, no topology mutation or
    // legalization is required. The empty-circumcircle property is inherited
    // from the Delaunay triangulation itself.
    if constraints
        .iter()
        .all(|constraint| triangulation_has_edge(triangulation.triangles(), *constraint))
    {
        let (points, triangles) = triangulation.into_parts();
        let constrained = ConstrainedTriangulation::from_parts_with_constraint_edges(
            points,
            public_constraints.to_vec(),
            constraints.to_vec(),
            triangles,
        );
        return Ok(Ok(constrained));
    }

    Ok(Err(triangulation))
}

fn triangulation_has_edge(triangles: &[Triangle], constraint: Constraint) -> bool {
    triangles
        .iter()
        .any(|triangle| triangle_contains_edge(*triangle, constraint.from, constraint.to))
}

fn triangle_contains_edge(triangle: Triangle, first: usize, second: usize) -> bool {
    triangle.contains(&first) && triangle.contains(&second)
}

/// Reject coincident sites under the active policy, including different indices with equal coordinates.
pub(super) fn validate_unique_points(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
) -> Result<()> {
    let approximate_points = exact_points_f64(points);
    for i in 0..points.len() {
        for j in i + 1..points.len() {
            if approximate_points
                .as_ref()
                .is_some_and(|points| points[i] != points[j])
            {
                continue;
            }
            if predicates::points_equal(evaluator, &points[i], &points[j])? {
                return Err(Error::InvalidInput {
                    reason: "duplicate points are not supported",
                });
            }
        }
    }

    Ok(())
}

/// Round directly from each exact rational to nearest finite binary64. This
/// monotone projection can prove disjoint bounds from strict inequalities.
/// Equal rounded coordinates still require exact comparison. Decline the
/// entire filter if any coordinate lacks a rational or a finite rounded view.
pub(crate) fn exact_points_f64(points: &[Point2]) -> Option<Vec<[f64; 2]>> {
    points
        .iter()
        .map(|point| {
            Some([
                point.x.exact_rational_ref()?.to_f64_lossy()?,
                point.y.exact_rational_ref()?.to_f64_lossy()?,
            ])
        })
        .collect()
}

/// Compare closed boxes in the monotone rational projection; touching boxes are candidates.
pub(crate) fn approximate_constraint_bounds_overlap(
    points: &[[f64; 2]],
    first: Constraint,
    second: Constraint,
) -> bool {
    (0..2).all(|axis| {
        points[first.from][axis].max(points[first.to][axis])
            >= points[second.from][axis].min(points[second.to][axis])
            && points[second.from][axis].max(points[second.to][axis])
                >= points[first.from][axis].min(points[first.to][axis])
    })
}

/// Keep sites inside the projected closed segment box, including rounded ties at its extremes.
pub(crate) fn approximate_point_within_constraint_bounds(
    points: &[[f64; 2]],
    constraint: Constraint,
    point: usize,
) -> bool {
    (0..2).all(|axis| {
        points[point][axis] >= points[constraint.from][axis].min(points[constraint.to][axis])
            && points[point][axis] <= points[constraint.from][axis].max(points[constraint.to][axis])
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const APPROX: TriangulationContext =
        TriangulationContext::new(hyperlimit::PredicatePolicy::APPROXIMATE_512);

    fn evaluator() -> PredicateEvaluator {
        PredicateEvaluator::new(&APPROX)
    }

    fn approx_delaunay(points: &[ExactPoint]) -> Result<DelaunayTriangulation> {
        delaunay(&APPROX, points).map(TriangulationOutcome::into_value)
    }

    fn approx_delaunay_spatial(points: &[ExactPoint]) -> Result<DelaunayTriangulation> {
        delaunay_spatial(&APPROX, points).map(TriangulationOutcome::into_value)
    }

    fn approx_constrained_delaunay(
        points: &[ExactPoint],
        constraints: &[Constraint],
    ) -> Result<ConstrainedTriangulation> {
        constrained_delaunay(&APPROX, points, constraints).map(TriangulationOutcome::into_value)
    }

    fn p(x: i32, y: i32) -> ExactPoint {
        Point2::new(Real::from(x), Real::from(y))
    }

    #[test]
    fn sparse_triangle_adjacency_matches_shared_half_edges() {
        assert_eq!(
            triangle_neighbors(&[[0, 1, 2], [1, 0, 3]]).unwrap(),
            vec![[Some(1), None, None], [Some(0), None, None]]
        );
    }

    #[test]
    fn sparse_triangle_adjacency_rejects_non_manifold_edges() {
        assert_eq!(
            triangle_neighbors(&[[0, 1, 2], [1, 0, 3], [0, 1, 4]]),
            Err(Error::InvalidInput {
                reason: "Delaunay edge has more than two incident faces",
            })
        );
    }

    #[test]
    fn delaunay_returns_single_exact_triangle() {
        let points = vec![p(0, 0), p(2, 0), p(0, 2)];

        let triangulation = approx_delaunay(&points).unwrap();

        assert_eq!(triangulation.triangles(), &[[0, 1, 2]]);
    }

    #[test]
    fn delaunay_rejects_numeric_duplicates_with_distinct_representations() {
        let left = Real::pi() + Real::e();
        let right = Real::e() + Real::pi();
        assert_ne!(left, right);

        let points = vec![
            Point2::new(left, Real::zero()),
            Point2::new(right, Real::zero()),
            p(0, 1),
        ];
        assert!(matches!(
            approx_delaunay(&points),
            Err(Error::InvalidInput {
                reason: "duplicate points are not supported"
            })
        ));
    }

    #[test]
    fn delaunay_rejects_collinear_triangle() {
        let points = vec![p(0, 0), p(1, 1), p(2, 2)];

        let triangulation = approx_delaunay(&points).unwrap();

        assert!(triangulation.triangles().is_empty());
    }

    #[test]
    fn empty_constraint_set_accepts_collinear_points() {
        let points = vec![p(0, 0), p(1, 1), p(2, 2), p(3, 3), p(4, 4)];

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = TriangulationContext::new(policy);
            let outcome = constrained_delaunay(&context, &points, &[]).unwrap();

            assert_eq!(outcome.certainty, crate::TriangulationCertainty::Certified);
            assert!(outcome.value.triangles().is_empty());
            outcome.value.validate(&context).unwrap();
        }
    }

    #[test]
    fn delaunay_rejects_duplicate_points() {
        let points = vec![p(0, 0), p(1, 0), p(1, 0), p(0, 1)];

        let error = approx_delaunay(&points).unwrap_err();

        assert_eq!(
            error,
            Error::InvalidInput {
                reason: "duplicate points are not supported"
            }
        );
    }

    #[test]
    fn spatial_delaunay_preserves_indices_and_unique_topology() {
        let points = vec![
            p(0, 0),
            p(7, 1),
            p(2, 6),
            p(9, 8),
            p(4, 3),
            p(1, 9),
            p(8, 4),
            p(5, 10),
            p(11, 2),
        ];
        let ordinary = approx_delaunay(&points).unwrap();
        let spatial = approx_delaunay_spatial(&points).unwrap();

        ordinary.validate(&APPROX).unwrap();
        spatial.validate(&APPROX).unwrap();
        assert_eq!(spatial.points(), points.as_slice());

        let canonical = |triangulation: &DelaunayTriangulation| {
            let mut triangles = triangulation.triangles().to_vec();
            for triangle in &mut triangles {
                triangle.sort_unstable();
            }
            triangles.sort_unstable();
            triangles
        };
        assert_eq!(canonical(&ordinary), canonical(&spatial));
    }

    #[test]
    fn brio_order_is_deterministic_permutation() {
        let points = (0..80)
            .map(|index| p((index * 17) % 83, (index * 29) % 89))
            .collect::<Vec<_>>();
        let first = brio_insertion_order(&evaluator(), &points).unwrap();
        let second = brio_insertion_order(&evaluator(), &points).unwrap();
        let mut sorted = first.clone();
        sorted.sort_unstable();

        assert_eq!(first, second);
        assert_eq!(sorted, (0..points.len()).collect::<Vec<_>>());
    }

    #[test]
    fn delaunay_triangulates_convex_quad_with_one_diagonal() {
        let points = vec![p(0, 0), p(1, 0), p(1, 1), p(0, 1)];

        let triangulation = approx_delaunay(&points).unwrap();

        assert_eq!(triangulation.triangles().len(), 2);
        assert!(
            triangulation
                .triangles()
                .iter()
                .all(|triangle| triangle[0] != triangle[1]
                    && triangle[1] != triangle[2]
                    && triangle[0] != triangle[2])
        );
    }

    #[test]
    fn delaunay_triangulates_every_asymmetric_quad_permutation() {
        let base = [p(0, 0), p(5, 0), p(4, 3), p(0, 2)];
        let mut permutations = 0;

        for a in 0..4 {
            for b in 0..4 {
                for c in 0..4 {
                    for d in 0..4 {
                        if a == b || a == c || a == d || b == c || b == d || c == d {
                            continue;
                        }
                        let points = [
                            base[a].clone(),
                            base[b].clone(),
                            base[c].clone(),
                            base[d].clone(),
                        ];
                        let triangulation = approx_delaunay(&points).unwrap();

                        assert_eq!(triangulation.triangles().len(), 2);
                        triangulation.validate(&APPROX).unwrap();
                        permutations += 1;
                    }
                }
            }
        }

        assert_eq!(permutations, 24);
    }

    #[test]
    fn delaunay_triangulates_square_with_center_point() {
        let points = vec![p(0, 0), p(4, 0), p(4, 4), p(0, 4), p(2, 2)];

        let triangulation = approx_delaunay(&points).unwrap();

        assert_eq!(triangulation.triangles().len(), 4);
        assert!(
            triangulation
                .triangles()
                .iter()
                .all(|triangle| triangle.contains(&4))
        );
    }

    #[test]
    fn delaunay_triangulates_larger_non_cocircular_set() {
        let points = vec![p(0, 0), p(3, 0), p(5, 2), p(4, 5), p(1, 4), p(2, 2)];

        let triangulation = approx_delaunay(&points).unwrap();

        assert_eq!(triangulation.triangles().len(), 5);
        assert!(
            triangulation
                .triangles()
                .iter()
                .flatten()
                .all(|&index| index < points.len())
        );
    }

    #[test]
    fn located_cavity_triangulates_and_validates_large_exact_set() {
        let points = (0..400_i32)
            .map(|index| {
                p(
                    (index % 20) * 100 + (index * 17) % 31,
                    (index / 20) * 100 + (index * 29) % 37,
                )
            })
            .collect::<Vec<_>>();

        let triangulation = approx_delaunay(&points).unwrap();

        triangulation.validate(&APPROX).unwrap();
        for index in 0..points.len() {
            assert!(
                triangulation
                    .triangles()
                    .iter()
                    .any(|triangle| triangle.contains(&index))
            );
        }
    }

    #[test]
    fn nearly_collinear_hull_expands_super_triangle_until_complete() {
        let points = vec![
            p(-905, 756),
            p(-1490, 702),
            p(-1611, 691),
            p(-2273, -576),
            p(-385, -1400),
        ];
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = TriangulationContext::new(policy);
            let outcome = delaunay(&context, &points).unwrap();

            assert_eq!(outcome.certainty, crate::TriangulationCertainty::Certified);
            assert_eq!(outcome.value.triangles().len(), 4);
            assert!(triangulation_has_edge(
                outcome.value.triangles(),
                Constraint::new(0, 2)
            ));
            outcome.value.validate(&context).unwrap();

            let constrained =
                constrained_delaunay(&context, &points, &[Constraint::new(0, 2)]).unwrap();
            assert_eq!(
                constrained.certainty,
                crate::TriangulationCertainty::Certified
            );
            constrained.value.validate(&context).unwrap();
        }
    }

    #[test]
    fn general_constraint_recovers_across_nonconvex_flip_strip() {
        let points = vec![
            p(-2087, -1476),
            p(-2676, -124),
            p(-1936, -2394),
            p(-2561, -766),
            p(-1509, -832),
            p(-2582, -618),
        ];
        let constraint = Constraint::new(1, 2);

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = TriangulationContext::new(policy);
            let outcome = constrained_delaunay(&context, &points, &[constraint]).unwrap();

            assert_eq!(outcome.certainty, crate::TriangulationCertainty::Certified);
            assert!(triangulation_has_edge(
                outcome.value.triangles(),
                constraint
            ));
            outcome.value.validate(&context).unwrap();
            outcome
                .value
                .validate_unconstrained_edges_are_delaunay(&context)
                .unwrap();
        }
    }

    #[test]
    fn validation_rejects_locally_legal_incomplete_convex_hull() {
        let points = vec![
            p(-905, 756),
            p(-1490, 702),
            p(-1611, 691),
            p(-2273, -576),
            p(-385, -1400),
        ];
        let incomplete =
            DelaunayTriangulation::from_parts(points, vec![[0, 1, 3], [1, 2, 3], [0, 3, 4]]);

        assert_eq!(
            incomplete.validate(&APPROX).unwrap_err(),
            Error::InvalidInput {
                reason: "triangulation does not cover the convex hull"
            }
        );
    }

    #[cfg(feature = "earcut")]
    #[test]
    fn constrained_closed_ring_uses_exact_polygon_path() {
        let points = vec![p(0, 0), p(2, 0), p(2, 2), p(0, 2)];
        let constraints = vec![
            Constraint::new(0, 1),
            Constraint::new(1, 2),
            Constraint::new(2, 3),
            Constraint::new(3, 0),
        ];

        let triangulation = approx_constrained_delaunay(&points, &constraints).unwrap();

        assert_eq!(triangulation.constraints(), constraints.as_slice());
        assert_eq!(triangulation.triangles().len(), 2);
    }

    #[cfg(not(feature = "earcut"))]
    #[test]
    fn constrained_closed_ring_falls_back_to_general_cdt_without_earcut() {
        let points = vec![p(0, 0), p(2, 0), p(2, 2), p(0, 2)];
        let constraints = vec![
            Constraint::new(0, 1),
            Constraint::new(1, 2),
            Constraint::new(2, 3),
            Constraint::new(3, 0),
        ];

        let triangulation = approx_constrained_delaunay(&points, &constraints).unwrap();

        triangulation.validate(&APPROX).unwrap();
        triangulation
            .validate_unconstrained_edges_are_delaunay(&APPROX)
            .unwrap();
        assert_eq!(triangulation.constraints(), constraints.as_slice());
        assert!(
            constraints
                .iter()
                .all(|constraint| triangulation_has_edge(triangulation.triangles(), *constraint))
        );
    }

    #[cfg(feature = "earcut")]
    #[test]
    fn constrained_closed_rings_with_hole_use_exact_polygon_path() {
        let points = vec![
            p(0, 0),
            p(6, 0),
            p(6, 6),
            p(0, 6),
            p(2, 2),
            p(4, 2),
            p(4, 4),
            p(2, 4),
        ];
        let constraints = vec![
            Constraint::new(0, 1),
            Constraint::new(6, 5),
            Constraint::new(2, 3),
            Constraint::new(7, 4),
            Constraint::new(1, 2),
            Constraint::new(5, 4),
            Constraint::new(3, 0),
            Constraint::new(7, 6),
        ];

        let triangulation = approx_constrained_delaunay(&points, &constraints).unwrap();

        assert_eq!(triangulation.constraints(), constraints.as_slice());
        assert_eq!(triangulation.triangles().len(), 8);
        assert!(
            triangulation
                .triangles()
                .iter()
                .flatten()
                .all(|&index| index < points.len())
        );
    }

    #[test]
    fn convex_hull_pslg_keeps_both_sides_of_an_interior_ring() {
        let points = vec![
            p(0, 0),
            p(6, 0),
            p(6, 6),
            p(0, 6),
            p(2, 2),
            p(4, 2),
            p(4, 4),
            p(2, 4),
        ];
        let constraints = vec![
            Constraint::new(0, 1),
            Constraint::new(1, 2),
            Constraint::new(2, 3),
            Constraint::new(3, 0),
            Constraint::new(4, 5),
            Constraint::new(5, 6),
            Constraint::new(6, 7),
            Constraint::new(7, 4),
        ];

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = TriangulationContext::new(policy);
            let outcome = constrained_delaunay_convex_hull(&context, &points, &constraints)
                .expect("the bounded PSLG is exactly triangulable");

            assert_eq!(outcome.certainty, crate::TriangulationCertainty::Certified);
            assert_eq!(outcome.value.points(), points);
            assert_eq!(outcome.value.triangles().len(), 10);
            assert!(
                constraints.iter().all(|constraint| triangulation_has_edge(
                    outcome.value.triangles(),
                    *constraint
                ))
            );
            outcome.value.validate(&context).unwrap();
            outcome
                .value
                .validate_unconstrained_edges_are_delaunay(&context)
                .unwrap();
        }
    }

    #[test]
    fn topology_only_convex_hull_pslg_preserves_every_point_and_constraint() {
        let points = vec![
            p(0, 0),
            p(3, 0),
            p(6, 0),
            p(6, 6),
            p(0, 6),
            p(2, 2),
            p(4, 2),
            p(4, 4),
            p(2, 4),
            p(3, 3),
        ];
        let constraints = vec![
            Constraint::new(0, 1),
            Constraint::new(1, 2),
            Constraint::new(2, 3),
            Constraint::new(3, 4),
            Constraint::new(4, 0),
            Constraint::new(5, 6),
            Constraint::new(6, 7),
            Constraint::new(7, 8),
            Constraint::new(8, 5),
        ];

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = TriangulationContext::new(policy);
            let outcome = constrained_triangulation_convex_hull(&context, &points, &constraints)
                .expect("the topology-only PSLG must be exactly triangulable");

            assert_eq!(outcome.certainty, crate::TriangulationCertainty::Certified);
            assert_eq!(outcome.value.len(), 13);
            assert!(points.iter().enumerate().all(|(point, _)| {
                outcome
                    .value
                    .iter()
                    .any(|triangle| triangle.contains(&point))
            }));
            assert!(
                constraints
                    .iter()
                    .all(|constraint| triangulation_has_edge(&outcome.value, *constraint))
            );
        }
    }

    #[test]
    fn convex_hull_pslg_rejects_constraints_that_still_require_planarization() {
        let crossing_points = vec![p(0, 0), p(2, 0), p(2, 2), p(0, 2)];
        let crossing = [Constraint::new(0, 2), Constraint::new(1, 3)];
        assert_eq!(
            constrained_delaunay_convex_hull(&APPROX, &crossing_points, &crossing).unwrap_err(),
            Error::InvalidInput {
                reason: "properly crossing constraints are not supported"
            }
        );

        let unsplit_points = vec![p(0, 0), p(2, 0), p(1, 0), p(0, 2)];
        assert_eq!(
            constrained_delaunay_convex_hull(&APPROX, &unsplit_points, &[Constraint::new(0, 1)],)
                .unwrap_err(),
            Error::InvalidInput {
                reason: "constraint contains an unsplit point"
            }
        );

        let duplicate = [Constraint::new(0, 1), Constraint::new(1, 0)];
        assert_eq!(
            constrained_delaunay_convex_hull(&APPROX, &crossing_points, &duplicate).unwrap_err(),
            Error::InvalidInput {
                reason: "overlapping constraints are not supported"
            }
        );
    }

    #[test]
    fn separated_closed_rings_use_general_cdt_recovery() {
        let points = vec![
            p(0, 0),
            p(1, 0),
            p(1, 1),
            p(0, 1),
            p(3, 0),
            p(4, 0),
            p(4, 1),
            p(3, 1),
        ];
        let constraints = vec![
            Constraint::new(0, 1),
            Constraint::new(1, 2),
            Constraint::new(2, 3),
            Constraint::new(3, 0),
            Constraint::new(4, 5),
            Constraint::new(5, 6),
            Constraint::new(6, 7),
            Constraint::new(7, 4),
        ];

        let triangulation = approx_constrained_delaunay(&points, &constraints).unwrap();

        triangulation.validate(&APPROX).unwrap();
        triangulation
            .validate_unconstrained_edges_are_delaunay(&APPROX)
            .unwrap();
        assert_eq!(triangulation.constraints(), constraints.as_slice());
        assert!(
            constraints
                .iter()
                .all(|constraint| triangulation_has_edge(triangulation.triangles(), *constraint))
        );
    }

    #[test]
    fn constrained_edges_already_present_in_delaunay_are_accepted() {
        let points = vec![p(0, 0), p(3, 0), p(0, 2), p(1, 1)];
        let constraints = vec![Constraint::new(0, 1), Constraint::new(0, 3)];

        let triangulation = approx_constrained_delaunay(&points, &constraints).unwrap();

        assert_eq!(triangulation.constraints(), constraints.as_slice());
        assert!(
            constraints
                .iter()
                .all(|constraint| triangulation_has_edge(triangulation.triangles(), *constraint))
        );
    }

    #[test]
    fn constrained_non_delaunay_diagonal_is_recovered_by_edge_flips() {
        let points = vec![p(0, 0), p(2, 0), p(2, 2), p(0, 2)];
        let constraints = vec![Constraint::new(1, 3)];

        let triangulation = approx_constrained_delaunay(&points, &constraints).unwrap();

        assert_eq!(triangulation.constraints(), constraints.as_slice());
        assert_eq!(triangulation.triangles().len(), 2);
        assert!(triangulation_has_edge(
            triangulation.triangles(),
            constraints[0]
        ));
        assert!(!triangulation_has_edge(
            triangulation.triangles(),
            Constraint::new(0, 2)
        ));
    }

    #[test]
    fn constrained_segment_through_existing_vertex_is_split_and_recovered() {
        let points = vec![p(0, 0), p(2, 0), p(1, 0), p(0, 2)];
        let constraints = vec![Constraint::new(0, 1)];

        let triangulation = approx_constrained_delaunay(&points, &constraints).unwrap();

        assert_eq!(triangulation.constraints(), constraints.as_slice());
        assert_eq!(
            triangulation.constraint_edges(),
            &[Constraint::new(0, 2), Constraint::new(2, 1)]
        );
        assert_eq!(triangulation.triangles().len(), 2);
        assert!(triangulation_has_edge(
            triangulation.triangles(),
            Constraint::new(0, 2)
        ));
        assert!(triangulation_has_edge(
            triangulation.triangles(),
            Constraint::new(2, 1)
        ));
    }

    #[test]
    fn overlapping_collinear_constraints_are_split_to_shared_subsegments() {
        let points = vec![p(0, 0), p(1, 0), p(2, 0), p(3, 0), p(0, 2)];
        let constraints = vec![Constraint::new(0, 3), Constraint::new(1, 2)];

        let triangulation = approx_constrained_delaunay(&points, &constraints).unwrap();

        assert_eq!(triangulation.constraints(), constraints.as_slice());
        assert_eq!(
            triangulation.constraint_edges(),
            &[
                Constraint::new(0, 1),
                Constraint::new(1, 2),
                Constraint::new(2, 3)
            ]
        );
        for edge in [
            Constraint::new(0, 1),
            Constraint::new(1, 2),
            Constraint::new(2, 3),
        ] {
            assert!(triangulation_has_edge(triangulation.triangles(), edge));
        }
    }

    #[test]
    fn properly_crossing_constraints_insert_exact_intersection_vertex() {
        let points = vec![p(0, 0), p(2, 2), p(0, 2), p(2, 0)];
        let constraints = vec![Constraint::new(0, 1), Constraint::new(2, 3)];

        let triangulation = approx_constrained_delaunay(&points, &constraints).unwrap();

        assert_eq!(triangulation.constraints(), constraints.as_slice());
        assert_eq!(triangulation.points().len(), 5);
        assert_eq!(triangulation.points()[4], p(1, 1));
        assert_eq!(
            triangulation.constraint_edges(),
            &[
                Constraint::new(0, 4),
                Constraint::new(4, 1),
                Constraint::new(2, 4),
                Constraint::new(4, 3)
            ]
        );
        for edge in [
            Constraint::new(0, 4),
            Constraint::new(4, 1),
            Constraint::new(2, 4),
            Constraint::new(4, 3),
        ] {
            assert!(triangulation_has_edge(triangulation.triangles(), edge));
        }
    }

    #[test]
    fn validation_rejects_missing_constraint_edge() {
        let points = vec![p(0, 0), p(2, 0), p(2, 2), p(0, 2)];
        let triangulation = ConstrainedTriangulation::from_parts_with_constraint_edges(
            points,
            vec![Constraint::new(0, 2)],
            vec![Constraint::new(0, 2)],
            vec![[0, 1, 3], [1, 2, 3]],
        );

        let error = triangulation.validate(&APPROX).unwrap_err();

        assert_eq!(
            error,
            Error::InvalidInput {
                reason: "constraint edge missing from triangulation"
            }
        );
    }

    #[test]
    fn validation_rejects_illegal_unconstrained_interior_edge() {
        let points = vec![p(0, 0), p(4, 0), p(3, 2), p(0, 3)];
        let triangulation = DelaunayTriangulation::from_parts(points, vec![[0, 1, 3], [1, 2, 3]]);

        let error = triangulation.validate(&APPROX).unwrap_err();

        assert_eq!(
            error,
            Error::InvalidInput {
                reason: "unconstrained interior edge violates Delaunay legality"
            }
        );
    }

    #[test]
    fn validation_allows_constrained_interior_edge_to_be_non_delaunay() {
        let points = vec![p(0, 0), p(2, 0), p(2, 2), p(0, 2)];
        let constraints = vec![Constraint::new(1, 3)];

        let triangulation = approx_constrained_delaunay(&points, &constraints).unwrap();

        triangulation.validate(&APPROX).unwrap();
        triangulation
            .validate_unconstrained_edges_are_delaunay(&APPROX)
            .unwrap();
    }

    #[test]
    fn rejects_all_collinear_overlapping_constraints_without_area() {
        let points = vec![p(0, 0), p(3, 0), p(1, 0), p(4, 0)];
        let constraints = vec![Constraint::new(0, 1), Constraint::new(2, 3)];

        let error = approx_constrained_delaunay(&points, &constraints).unwrap_err();

        assert_eq!(
            error,
            Error::InvalidInput {
                reason: "four-point set is degenerate"
            }
        );
    }

    #[test]
    fn rejects_constraint_index_out_of_bounds() {
        let points = vec![p(0, 0), p(1, 0), p(0, 1)];

        let error = approx_constrained_delaunay(&points, &[Constraint::new(0, 3)]).unwrap_err();

        assert_eq!(
            error,
            Error::InvalidInput {
                reason: "constraint index out of bounds"
            }
        );
    }
}
