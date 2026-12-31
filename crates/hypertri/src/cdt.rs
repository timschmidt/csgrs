//! Constrained topology and Delaunay triangulation.
//!
//! Point-set builders retain caller indices. Constraint planarization can append
//! intersection sites before recovering protected edges and restoring local
//! Delaunay legality. Topology-only consumers can choose deterministic endpoint
//! order without empty-circle tests. Each operation reports its weakest consumed
//! predicate decision, including any authorized approximation.
//!
//! Strict separation along either axis can rule out contact, even if
//! another coordinate is symbolic. These exclusions use only finite,
//! monotonically rounded rational coordinates. Rounded ties and missing
//! bounds cannot prove separation, equality or incidence.
//!
//! The checked builders and mesh validators report refused site, projection,
//! face and adjacency tables as [`Error::ReservationFailed`] with the original
//! collection error. This includes orientation-only insertion, constraint
//! recovery and the queue of edges awaiting legalization. A failed edit
//! can follow earlier changes to a private working mesh. The builder
//! discards that mesh and returns no partial result.
//!
//! Nested scalar allocations and unchecked record construction remain
//! outside this guarantee. There is no cumulative work or memory cap.
//! On a reservation error the caller retains the original inputs and
//! can retry the entire operation.

use crate::cdt_constraints;
/// Caller-supplied line memberships for constrained triangulation of the indexed point slice.
///
pub use crate::collinear::CollinearPointFacts;
use crate::context::{TriangulationContext, TriangulationOutcome};
use crate::error::{Error, Result};
use crate::polygon::{copy_buffer, polygon_buffer};
use crate::predicate_evaluator::PredicateEvaluator;
use crate::predicates;
use crate::types::{Constraint, ExactPoint, Point2, Real, Triangle};
use crate::types::{Sign, TriangleLocation};
use std::borrow::Cow;
use std::ops::Index;

mod topology;
/// Reuse the point splitter when constraint recovery reinserts sites inside a cavity.
pub(crate) use topology::insert_point as insert_topology_point;

/// Minimum active face count for attempting an adjacency walk before scanning all faces.
const LOCATED_CAVITY_THRESHOLD: usize = 4;

/// Start retaining adjacency across topology splits at this many faces. The polygon path
/// also uses this threshold when preparing legalization.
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
    /// pairs. Predicate cost depends on the coordinates. Failure to reserve
    /// face, edge, hull or projection tables returns [`Error::ReservationFailed`]
    /// and leaves the record available for another audit.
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

    /// Stored protected subsegments. Use [`Self::validate`] to check their incidence.
    ///
    /// These edges index into [`Self::points`]. [`constrained_delaunay`]
    /// splits caller segments at existing sites and intersections, orders
    /// each chain by increasing x and keeps one copy
    /// of each undirected edge. Vertical lines use increasing y, as do
    /// segments with undecided endpoint x order and provably distinct y.
    /// Even an unsplit segment can change direction.
    /// [`constrained_delaunay_convex_hull`] uses the planarized pairs as
    /// supplied. Read [`Self::constraints`] for the original directions.
    pub fn constraint_edges(&self) -> &[Constraint] {
        &self.constraint_edges
    }

    /// Faces indexed into [`Self::points`], including any appended intersection sites.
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
    /// A refused embedding, incidence or protected edge table returns
    /// [`Error::ReservationFailed`] without changing the record.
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
/// Distinct collinear sites retain their indices and give no faces. For
/// more than four sites, insert in caller order and enlarge the temporary
/// enclosing triangle until hull coverage succeeds. Certified coordinate
/// intervals can enclose sites whose extrema cannot be ordered. If the
/// face walk cannot decide a turn, scan the circumdisks directly. There
/// is no fixed retry bound. A failed face, cavity or hull reservation returns
/// [`Error::ReservationFailed`] immediately, including during a hull retry.
/// Coincident sites and undecided required predicates return errors.
/// Check the outcome's certainty before using the result as certified
/// topology under a policy that permits approximation.
pub fn delaunay(
    context: &TriangulationContext,
    points: &[ExactPoint],
) -> Result<TriangulationOutcome<DelaunayTriangulation>> {
    delaunay_inner(context, points.into())
}

/// Keep an owned table, or copy a checked borrowed slice once for the
/// result. The outer reservation does not bound nested scalar clones.
fn retain_sites(points: Cow<'_, [ExactPoint]>) -> Result<Vec<ExactPoint>> {
    match points {
        Cow::Borrowed(sites) => copy_buffer(sites, "retain triangulation sites"),
        Cow::Owned(sites) => Ok(sites),
    }
}

/// Check uniqueness before taking ownership. The same evaluator records
/// validation and insertion decisions for both native and lifted sites.
pub(crate) fn delaunay_inner(
    context: &TriangulationContext,
    points: Cow<'_, [ExactPoint]>,
) -> Result<TriangulationOutcome<DelaunayTriangulation>> {
    let evaluator = PredicateEvaluator::new(context);
    validate_unique_points(&evaluator, &points)?;
    let mesh = delaunay_from_validated_owned(&evaluator, retain_sites(points)?)?;
    Ok(evaluator.finish(mesh))
}

/// Move distinct sites into the result after triangulating their indices. Propagate
/// construction failures without rerunning the public validator.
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
/// [`delaunay`]. The same collinear, duplicate, retry and certainty rules
/// apply. If a median comparison is undecided, that round uses
/// caller order. The schedule uses one index
/// per site. A refused permutation returns [`Error::ReservationFailed`].
pub fn delaunay_spatial(
    context: &TriangulationContext,
    points: &[ExactPoint],
) -> Result<TriangulationOutcome<DelaunayTriangulation>> {
    delaunay_spatial_inner(context, points.into())
}

/// Validate distinctness before spatial scheduling. Retain caller order
/// in the result and combine validation and insertion certainty.
pub(crate) fn delaunay_spatial_inner(
    context: &TriangulationContext,
    points: Cow<'_, [ExactPoint]>,
) -> Result<TriangulationOutcome<DelaunayTriangulation>> {
    let evaluator = PredicateEvaluator::new(context);
    validate_unique_points(&evaluator, &points)?;
    let mesh = delaunay_spatial_from_validated_owned(&evaluator, retain_sites(points)?)?;
    Ok(evaluator.finish(mesh))
}

/// Pair spatially scheduled faces with the unchanged owned site buffer. A failed schedule
/// or hull construction returns no mesh.
fn delaunay_spatial_from_validated_owned(
    evaluator: &PredicateEvaluator,
    points: Vec<ExactPoint>,
) -> Result<DelaunayTriangulation> {
    let triangles = delaunay_triangles_spatial(evaluator, &points)?;
    Ok(DelaunayTriangulation::from_parts(points, triangles))
}

/// Triangulate exact points with constraints.
///
/// Proper constraint crossings can append intersection vertices. The
/// resulting planar subsegments are recovered by flips or cavity
/// retriangulation when absent from the initial mesh. Empty constraints
/// select [`delaunay`]. Collinear sites alone cannot realize a protected
/// segment as a triangle edge.
///
/// Closed polygon-with-hole inputs are routed through the boundary-preserving
/// polygon path when `earcut` is enabled. Containment determines the roles
/// of the rings even if the preferred ordering among holes is undecided.
/// Free sites inside the material join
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
    validate_constraints(points.len(), constraints)?;
    constrained_delaunay_inner(context, points.into(), constraints)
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
    points: Cow<'_, [ExactPoint]>,
    constraints: &[Constraint],
) -> Result<ConstrainedTriangulation> {
    validate_constraints(points.len(), constraints)?;
    validate_unique_points(evaluator, &points)?;
    validate_constraint_geometry(evaluator, &points, constraints, true)?;
    constrained_delaunay_planar_inner(
        evaluator,
        retain_sites(points)?,
        constraints,
        copy_buffer(constraints, "retain planar constraints")?,
        false,
    )
}

/// Triangulate a planar straight-line graph over its complete convex hull
/// without imposing a Delaunay quality policy.
///
/// Use the first triangle as a seed if a strict check proves it contains
/// every other site. Otherwise find the hull by coordinate order and
/// orientation. Recover each protected edge with the same flips and
/// corridor reconstruction as
/// [`constrained_delaunay_convex_hull`]. Three or more collinear sites
/// with no off-line site are rejected even when no constraint is supplied.
/// The result covers both sides of closed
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
/// If a diagonal test is undecided, disjoint face components separated
/// by protected edges can still rule out the diagonal. Connectivity alone
/// cannot establish that a straight segment is admissible. A missing
/// required proof returns [`Error::PredicateUndecided`].
/// The endpoint search can visit quadratically many pairs. Checking
/// separation can sort three edge uses per face and requires temporary
/// storage linear in the face count. A refused hull, corridor, component
/// or edge table returns [`Error::ReservationFailed`].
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
/// positions along the line still require comparisons under the policy. Every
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

/// Check an already planar graph with the supplied evaluator, including any bound line
/// facts. Insert sites, recover protected edges, canonicalize the other diagonals and
/// validate hull coverage before publishing the receipt.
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

/// Both callers check constraint indices before entry. Validate distinct
/// sites and move their table into planarization, preserving the receipt
/// through crossing insertion, subsegment checks and triangulation.
pub(crate) fn constrained_delaunay_inner(
    context: &TriangulationContext,
    points: Cow<'_, [ExactPoint]>,
    constraints: &[Constraint],
) -> Result<TriangulationOutcome<ConstrainedTriangulation>> {
    let evaluator = PredicateEvaluator::new(context);
    validate_unique_points(&evaluator, &points)?;
    let points = retain_sites(points)?;
    let (points, edges) = if constraints.is_empty() {
        (points, Vec::new())
    } else {
        let planar = crate::cdt_insert::planarize_constraints(&evaluator, points, constraints)?;
        validate_constraint_geometry(&evaluator, &planar.points, &planar.constraints, false)?;
        (planar.points, planar.constraints)
    };
    let mesh = constrained_delaunay_planar_inner(&evaluator, points, constraints, edges, true)?;
    Ok(evaluator.finish(mesh))
}

/// Keep caller segments separate from the planarized edges. With polygon dispatch and
/// Earcut, a recognized ring system selects material. Otherwise recover edges over the
/// entire hull, reusing a legal unconstrained mesh when possible. With no protected edges
/// the point set alone determines the result.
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
                copy_buffer(public_constraints, "retain source constraints")?,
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

    // Use spatial scheduling from 32 sites. If the mesh already contains
    // every protected segment, transfer both tables without recovery.
    let triangulation = if points.len() >= 32 {
        delaunay_spatial_from_validated_owned(evaluator, points)?
    } else {
        delaunay_from_validated_owned(evaluator, points)?
    };

    // Preserve the four-site rejection for protected segments. An empty
    // point-set triangulation cannot realize a segment as a triangle edge.
    if triangulation.points.len() == 4 && triangulation.triangles.is_empty() {
        return Err(Error::InvalidInput {
            reason: "four-point set is degenerate",
        });
    }

    let (points, base_triangles) = triangulation.into_parts();
    if internal_constraints
        .iter()
        .all(|edge| triangulation_has_edge(&base_triangles, *edge))
    {
        // Keep spare capacity from planarization out of the published mesh.
        let internal_constraints = if internal_constraints.capacity() == internal_constraints.len()
        {
            internal_constraints
        } else {
            copy_buffer(&internal_constraints, "retain planar constraints")?
        };
        return Ok(ConstrainedTriangulation::from_parts_with_constraint_edges(
            points,
            copy_buffer(public_constraints, "retain source constraints")?,
            internal_constraints,
            base_triangles,
        ));
    }

    let triangles = crate::cdt_insert::insert_constraints(
        evaluator,
        &points,
        base_triangles,
        &internal_constraints,
    )?;
    let triangulation = ConstrainedTriangulation::from_parts_with_constraint_edges(
        points,
        copy_buffer(public_constraints, "retain source constraints")?,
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
    let (flat_points, hole_indices, mut source_indices) = polygon.to_flat_polygon(points)?;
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
    let mut triangles = crate::polygon::polygon_buffer(flat.len() / 3, "remap polygon faces")?;
    for &[a, b, c] in flat.as_chunks::<3>().0 {
        triangles.push([source_indices[a], source_indices[b], source_indices[c]]);
    }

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
            Some(retained) => Some(retained),
            None if triangles.len() >= RETAINED_ADJACENCY_THRESHOLD => Some(
                crate::cdt_insert::TriangleTopology::new(&triangles, points.len())?,
            ),
            None => None,
        };
        crate::cdt_insert::legalize_polygon_interior(evaluator, points, &mut triangles, adjacency)?;
    }
    Ok(triangles)
}

/// Return no faces below three distinct sites. Use direct orientation and diagonal cases
/// through four sites, then switch to incremental insertion.
fn delaunay_triangles(evaluator: &PredicateEvaluator, points: &[Point2]) -> Result<Vec<Triangle>> {
    match points.len() {
        0..=2 => Ok(Vec::new()),
        3 => {
            let face = triangle_if_not_degenerate(evaluator, points, [0, 1, 2])?;
            copy_buffer(face.as_slice(), "store direct Delaunay faces")
        }
        4 => delaunay_quad(evaluator, points),
        _ => incremental_delaunay(evaluator, points, None),
    }
}

/// Share the direct cases through four sites. Larger inputs require a complete spatial
/// permutation before insertion can begin.
fn delaunay_triangles_spatial(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
) -> Result<Vec<Triangle>> {
    match points.len() {
        0..=4 => delaunay_triangles(evaluator, points),
        _ => {
            let order = brio_insertion_order(evaluator, points)?;
            incremental_delaunay(evaluator, points, Some(&order))
        }
    }
}

/// Order a noncollinear triple counterclockwise. A zero turn yields no triangle and a
/// missing decision remains an error.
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

/// Resolve containment and lower-dimensional cases first. Otherwise try each separating
/// diagonal in fixed order, accepting the first legal one including an empty-circle tie.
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
            return copy_buffer(
                &[
                    oriented_triangle(ac, [a, b, c]),
                    oriented_triangle(ad.reversed(), [a, d, b]),
                ],
                "store direct Delaunay faces",
            );
        }
    }

    Err(Error::InvalidInput {
        reason: "four-point set is degenerate",
    })
}

/// Try each site against the other three. Return a fan for an interior site, two faces for
/// an edge site or an empty mesh when all four triples are degenerate. On `None` the
/// caller still needs to choose a diagonal.
fn triangulate_interior_point(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
) -> Result<Option<Vec<Triangle>>> {
    let mut all_degenerate = true;
    // Preserve the increasing order of the other three indices.
    for (interior, outer) in [[1, 2, 3], [0, 2, 3], [0, 1, 3], [0, 1, 2]]
        .into_iter()
        .enumerate()
    {
        let location = evaluator.classify_point_triangle(
            &points[outer[0]],
            &points[outer[1]],
            &points[outer[2]],
            &points[interior],
        )?;
        match location {
            TriangleLocation::Inside => {
                return copy_buffer(
                    &[
                        make_oriented(evaluator, points, [interior, outer[0], outer[1]])?,
                        make_oriented(evaluator, points, [interior, outer[1], outer[2]])?,
                        make_oriented(evaluator, points, [interior, outer[2], outer[0]])?,
                    ],
                    "store direct Delaunay faces",
                )
                .map(Some);
            }
            TriangleLocation::OnEdge => {
                return triangulate_point_on_triangle_edge(evaluator, points, interior, outer)
                    .map(Some);
            }
            TriangleLocation::Degenerate => {}
            TriangleLocation::Outside | TriangleLocation::OnVertex => all_degenerate = false,
        }
    }
    // Every three-site subset has now served as the outer triangle.
    // A zero turn for all four leaves no two-dimensional simplex.
    Ok(all_degenerate.then(Vec::new))
}

/// Split the first side containing the known edge site and orient both pieces. Refuse
/// inconsistent incidence or a degenerate replacement.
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
            return copy_buffer(
                &[
                    make_oriented(evaluator, points, [a, point, c])?,
                    make_oriented(evaluator, points, [point, b, c])?,
                ],
                "store direct Delaunay faces",
            );
        }
    }

    Err(Error::InvalidInput {
        reason: "edge point was not on a triangle edge",
    })
}

/// For opposite sites c and d on either side of ab, require each to lie outside or on the
/// other's circumcircle. Check both orientations under the active policy.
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

/// Interpret the in-circle determinant using the supplied winding. An on-circle point does
/// not count as strictly inside.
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

/// Select a positive-winding face for cavity removal on either an interior or a cocircular
/// insertion. Reuse its known orientation.
fn incircle_inside_or_on_positive(
    evaluator: &PredicateEvaluator,
    points: &EnclosedSites<'_>,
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

/// Borrow the caller's sites and keep the enclosing triangle separately.
/// Its three indices follow the input, so retries need no copy of the
/// coordinates and no temporary vertex can escape in the output table.
struct EnclosedSites<'a> {
    /// Distinct input sites addressed by caller indices.
    sites: &'a [Point2],
    /// Temporary sites at the current hull scale.
    seed: [Point2; 3],
}

impl Index<usize> for EnclosedSites<'_> {
    /// Both ranges contain exact points.
    type Output = Point2;

    /// Resolve an active face index in the two consecutive ranges.
    fn index(&self, index: usize) -> &Point2 {
        if index < self.sites.len() {
            &self.sites[index]
        } else {
            &self.seed[index - self.sites.len()]
        }
    }
}

/// Repeat the same permutation (caller order if absent) with doubled seed
/// scale until finite faces cover the convex hull. A failed reservation or
/// required predicate stops the operation. There is no attempt or total-work limit.
fn incremental_delaunay(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    insertion_order: Option<&[usize]>,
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

/// For five or more sites, remove the circumcircle cavity at each insertion and
/// reconnect its boundary. Fall back to a full scan if location fails or the search marks
/// no faces. Drop triangles touching a temporary site before returning the candidate for
/// hull validation.
fn incremental_delaunay_attempt(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    insertion_order: Option<&[usize]>,
    super_scale: &Real,
) -> Result<Vec<Triangle>> {
    let n = points.len();
    let work_points = EnclosedSites {
        sites: points,
        seed: super_triangle(evaluator, points, super_scale)?,
    };
    let seed = make_oriented(evaluator, &work_points, [n, n + 1, n + 2])?;
    // A triangulated disk with three exterior vertices and k interior
    // sites has 2k+1 faces. A point slice is wide enough that 2n+1 fits
    // usize. Keep growth fallible even if a qualified decision changes
    // the face count. Search only sees the first n-1 insertions.
    let mut triangles = polygon_buffer(2 * n + 1, "store incremental faces")?;
    triangles.push(seed);
    let mut bad = polygon_buffer(2 * n - 1, "mark cavity faces")?;
    let mut visited = polygon_buffer(2 * n - 1, "track face visits")?;
    let mut neighbors = polygon_buffer(2 * n - 1, "link triangle neighbors")?;
    let mut table = Vec::new();
    let mut pending = Vec::new();
    let mut cavity = Vec::new();

    for step in 0..n {
        let point = insertion_order.map_or(step, |order| order[step]);
        reset_buffer(&mut bad, triangles.len(), false, "mark cavity faces")?;
        if triangles.len() >= LOCATED_CAVITY_THRESHOLD {
            rebuild_neighbors(&triangles, &mut neighbors, &mut table)?;
            if let Some(seed) = locate_triangle(
                evaluator,
                &work_points,
                &triangles,
                &neighbors,
                point,
                &mut visited,
            )? {
                // The location walk and cavity flood have independent
                // visited sets. Mark on pop to preserve predicate order.
                visited.fill(false);
                try_push(&mut pending, seed, "schedule cavity visits")?;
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
                        for &neighbor in neighbors[triangle_index].iter().flatten() {
                            try_push(&mut pending, neighbor, "schedule cavity visits")?;
                        }
                    }
                }
            }
        }
        if !bad.iter().any(|&is_bad| is_bad) {
            mark_bad_triangles_exhaustive(evaluator, &work_points, &triangles, point, &mut bad)?;
        }

        // Compact survivors in the same pass. The write index never
        // overtakes the read index. Both face and edge order break ties.
        cavity.clear();
        let mut kept = 0;
        for (i, &remove) in bad.iter().enumerate() {
            let [a, b, c] = triangles[i];
            if remove {
                add_cavity_edge(&mut cavity, Edge::new(a, b))?;
                add_cavity_edge(&mut cavity, Edge::new(b, c))?;
                add_cavity_edge(&mut cavity, Edge::new(c, a))?;
            } else {
                triangles[kept] = [a, b, c];
                kept += 1;
            }
        }
        triangles.truncate(kept);
        for edge in &cavity {
            match make_oriented(evaluator, &work_points, [edge.from, edge.to, point]) {
                Ok(triangle) => try_push(&mut triangles, triangle, "store incremental faces")?,
                Err(Error::InvalidInput {
                    reason: "degenerate triangle",
                }) => {}
                Err(error) => return Err(error),
            }
        }
    }

    triangles.retain(|triangle| triangle.iter().all(|&index| index < n));
    Ok(if triangles.is_empty() {
        Vec::new()
    } else {
        triangles
    })
}

/// Group caller indices by the capped trailing-zero count of a deterministic hash.
/// Traverse the highest levels first and partition each round spatially.
/// Restore caller order within a round if a coordinate comparison is
/// undecided. The schedule never supplies a geometric ordering proof.
fn brio_insertion_order(evaluator: &PredicateEvaluator, points: &[Point2]) -> Result<Vec<usize>> {
    // A minimum first-round population avoids spending exact spatial-sort
    // comparisons on many tiny buckets. Above that floor, splitmix-assigned
    // levels produce the geometrically growing rounds of a biased randomized
    // insertion order without adding an RNG or making results process-seeded.
    /// Stop adding levels when another halving would leave fewer than this many sites in
    /// the nominal first round.
    const MIN_FIRST_ROUND: usize = 16;
    let mut highest_level = 0_usize;
    while (points.len() >> (highest_level + 1)) >= MIN_FIRST_ROUND {
        highest_level += 1;
    }

    // Stable counting sort preserves caller order within each level.
    // The level cap is below the bit width of a site count. Convert
    // counts to starting offsets, then advance them to round ends.
    let level =
        |point: usize| (splitmix64(point as u64).trailing_zeros() as usize).min(highest_level);
    let mut offsets = [0usize; usize::BITS as usize];
    let rounds = &mut offsets[..=highest_level];
    for point in 0..points.len() {
        rounds[level(point)] += 1;
    }
    let mut start = 0;
    for offset in rounds.iter_mut().rev() {
        let count = *offset;
        *offset = start;
        start += count;
    }
    let mut order = polygon_buffer(points.len(), "schedule spatial insertion")?;
    order.resize(points.len(), 0);
    for point in 0..points.len() {
        let next = &mut rounds[level(point)];
        order[*next] = point;
        *next += 1;
    }
    let mut start = 0;
    for &end in rounds.iter().rev() {
        let round = &mut order[start..end];
        if let Err(error) = spatial_median_order(evaluator, points, round, false) {
            if !error.is_deferrable_predicate() {
                return Err(error);
            }
            // Quickselect only swaps indices. Undo even a partial partition
            // without allocating another permutation or comparing coordinates.
            round.sort_unstable();
        }
        start = end;
    }
    Ok(order)
}

/// Mix an integer modulo 2⁶⁴ to assign repeatable insertion levels and initial adjacency
/// slots.
fn splitmix64(mut value: u64) -> u64 {
    value = value.wrapping_add(0x9e37_79b9_7f4a_7c15);
    value = (value ^ (value >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    value = (value ^ (value >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    value ^ (value >> 31)
}

/// Place the median by the chosen coordinate, then alternate axes in the two disjoint
/// partitions. Only the index buffer changes.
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

/// Partition around the requested zero-based rank by repeated pivot selection. Propagate
/// the first failed comparison even if the scratch permutation has changed. An unbalanced
/// sequence can take quadratic work.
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

/// Order by the selected coordinate, then the other coordinate, then original site index.
/// Only a tie reaches the next key.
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

/// Mark every positive face whose closed circumdisk contains the new site, leaving earlier
/// marks intact.
fn mark_bad_triangles_exhaustive(
    evaluator: &PredicateEvaluator,
    points: &EnclosedSites<'_>,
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

/// Reinitialize every active slot, including previously paired edges and
/// visited faces. Reuse capacity and propagate any growth failure before
/// consuming the table.
pub(super) fn reset_buffer<T: Copy>(
    buffer: &mut Vec<T>,
    len: usize,
    value: T,
    operation: &'static str,
) -> Result<()> {
    buffer.clear();
    buffer
        .try_reserve_exact(len)
        .map_err(|source| Error::ReservationFailed { operation, source })?;
    buffer.resize(len, value);
    Ok(())
}

/// Match unordered edge keys and return one neighbor per directed side, leaving boundary
/// slots empty. The sparse table assumes at most 2T + 1 distinct edges for T faces. Reject
/// capacity or owner overflow, a third owner or a full probe cycle.
pub(crate) fn triangle_neighbors(triangles: &[Triangle]) -> Result<Vec<[Option<usize>; 3]>> {
    let mut neighbors = Vec::new();
    rebuild_neighbors(triangles, &mut neighbors, &mut Vec::new())?;
    Ok(neighbors)
}

/// Recompute adjacency for the current face order. Clear both work
/// tables before indexing a nonempty mesh, even at unchanged size.
fn rebuild_neighbors(
    triangles: &[Triangle],
    neighbors: &mut Vec<[Option<usize>; 3]>,
    table: &mut Vec<NeighborEdgeSlot>,
) -> Result<()> {
    reset_buffer(
        neighbors,
        triangles.len(),
        [None; 3],
        "link triangle neighbors",
    )?;
    if triangles.is_empty() {
        return Ok(());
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
    reset_buffer(
        table,
        table_capacity,
        NeighborEdgeSlot::EMPTY,
        "index neighboring edges",
    )?;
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
    Ok(())
}

/// Open-addressed record for the first occurrence of an undirected mesh edge.
#[derive(Clone, Copy)]
struct NeighborEdgeSlot {
    /// Smaller endpoint index, meaningful only in an occupied slot.
    from: usize,
    /// Larger endpoint index of the canonical edge key.
    to: usize,
    /// Three times the first face index plus its local side, or a vacant or paired
    /// sentinel.
    owner: usize,
}

impl NeighborEdgeSlot {
    /// Both incident faces have been linked. Another occurrence violates manifold
    /// adjacency.
    const PAIRED: usize = usize::MAX - 1;
    /// Vacant slot identified by its owner, independent of the endpoint values.
    const EMPTY: Self = Self {
        from: 0,
        to: 0,
        owner: usize::MAX,
    };
}

/// Mix the ordered endpoint indices into a starting bucket. Probing still compares both
/// indices to resolve collisions.
fn neighbor_edge_hash(from: usize, to: usize) -> usize {
    splitmix64((from as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15) ^ (to as u64).rotate_left(32))
        as usize
}

/// Walk from the last face across the first negatively oriented side of each positive
/// face. Return a containing face including its boundary, or `None` on an empty mesh, hull
/// exit, revisit or undecided turn. Both callers can search exhaustively
/// without relying on this walk. Storage failures still propagate.
fn locate_triangle(
    evaluator: &PredicateEvaluator,
    points: &(impl Index<usize, Output = Point2> + ?Sized),
    triangles: &[Triangle],
    neighbors: &[[Option<usize>; 3]],
    point: usize,
    visited: &mut Vec<bool>,
) -> Result<Option<usize>> {
    if triangles.is_empty() {
        return Ok(None);
    }
    let mut current = triangles.len() - 1;
    reset_buffer(visited, triangles.len(), false, "track face visits")?;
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
            let side =
                match predicates::orient2(evaluator, &points[from], &points[to], &points[point]) {
                    Ok(side) => side,
                    Err(error) if error.is_deferrable_predicate() => return Ok(None),
                    Err(error) => return Err(error),
                };
            if side == Sign::Negative {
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

/// Directed triangle side kept until the opposite cavity traversal cancels it.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct Edge {
    /// First vertex in the contributing triangle's cyclic order.
    from: usize,
    /// Next vertex along the same triangle boundary.
    to: usize,
}

impl Edge {
    /// Preserve traversal direction when copying an indexed side into the cavity.
    const fn new(from: usize, to: usize) -> Self {
        Self { from, to }
    }

    /// Identify the same vertex pair under either traversal without comparing coordinates.
    const fn same_undirected(self, other: Self) -> bool {
        (self.from == other.from && self.to == other.to)
            || (self.from == other.to && self.to == other.from)
    }
}

/// Cancel the first matching side in either direction, preserving the order of survivors.
/// Otherwise append a new boundary candidate or report failed growth.
fn add_cavity_edge(edges: &mut Vec<Edge>, edge: Edge) -> Result<()> {
    if let Some(position) = edges
        .iter()
        .position(|candidate| candidate.same_undirected(edge))
    {
        edges.remove(position);
    } else {
        try_push(edges, edge, "trace cavity boundary")?;
    }
    Ok(())
}

/// Center a temporary triangle on the site bounds. For the insertion
/// scales (at least 64), either the longer span or the sum of both
/// nonnegative spans gives a sufficient size. If an extremum comparison
/// is undecided, enclose the sites without choosing extreme indices.
fn super_triangle(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    scale: &Real,
) -> Result<[Point2; 3]> {
    let bounds = match Bounds::from_points(evaluator, points) {
        Err(error) if error.is_deferrable_predicate() => Bounds::enclose(points).ok_or(error)?,
        result => result?,
    };
    let dx = PredicateEvaluator::sub(&bounds.max_x, &bounds.min_x);
    let dy = PredicateEvaluator::sub(&bounds.max_y, &bounds.min_y);
    let span = match evaluator.cmp(&dx, &dy) {
        Ok(std::cmp::Ordering::Less) => dy,
        Ok(_) => dx,
        Err(error) if error.is_deferrable_predicate() => PredicateEvaluator::add(&dx, &dy),
        Err(error) => return Err(error),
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

/// Coordinate bounds used only to position and size one enclosing triangle.
#[derive(Clone, Debug)]
struct Bounds {
    /// Lower horizontal bound.
    min_x: Real,
    /// Upper horizontal bound.
    max_x: Real,
    /// Lower vertical bound.
    min_y: Real,
    /// Upper vertical bound.
    max_y: Real,
}

impl Bounds {
    /// Union certified rational intervals in one pass. The precision
    /// exponent applies to each unscaled computable basis. Width affects
    /// only the seed size. No interval endpoint replaces an input site.
    /// An empty slice or missing enclosure leaves the original error live.
    fn enclose(points: &[Point2]) -> Option<Self> {
        /// A coarse enclosure suffices even for a much smaller site cloud.
        const PRECISION: i32 = -32;
        let (first, rest) = points.split_first()?;
        let [mut min_x, mut max_x] = first.x.certified_rational_interval(PRECISION)?;
        let [mut min_y, mut max_y] = first.y.certified_rational_interval(PRECISION)?;
        for point in rest {
            for (value, min, max) in [
                (&point.x, &mut min_x, &mut max_x),
                (&point.y, &mut min_y, &mut max_y),
            ] {
                let [lo, hi] = value.certified_rational_interval(PRECISION)?;
                if lo < *min {
                    *min = lo;
                }
                if hi > *max {
                    *max = hi;
                }
            }
        }
        Some(Self {
            min_x: min_x.into(),
            max_x: max_x.into(),
            min_y: min_y.into(),
            max_y: max_y.into(),
        })
    }

    /// Scan a nonempty slice in caller order. Ties keep the earlier coordinate. Abort on
    /// an empty slice or an undecided comparison.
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

/// Decide the turn and return positive winding. Reject a zero turn as a degenerate
/// triangle.
fn make_oriented(
    evaluator: &PredicateEvaluator,
    points: &(impl Index<usize, Output = Point2> + ?Sized),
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

/// Reverse the last two vertices for a negative turn. Callers decide separately whether to
/// admit a zero turn.
fn oriented_triangle(sign: Sign, mut triangle: Triangle) -> Triangle {
    if sign == Sign::Negative {
        triangle.swap(1, 2);
    }
    triangle
}

/// Require strictly opposite nonzero turns. A point on the line cannot certify separation.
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
    let approximate_points = rounded_sites(points)?;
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

/// Return the first proper crossing, collinear overlap or identical pair.
/// Repeated index pairs count as identical before any coordinate check.
/// Interpreting identity as a common interval requires noncollapsed edges,
/// established for input constraints by distinct indices and unique sites
/// and for triangle edges by nonzero turns. Other pairs sharing an endpoint
/// are skipped; callers check nonincident sites separately to detect a segment
/// passing through a vertex. One strictly separated projected axis excludes a pair.
pub(super) fn crossing_or_overlap(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
    constraints: &[Constraint],
    approximate_points: Option<&[RoundedSite]>,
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
            if intersection.is_proper_crossing() || intersection.is_collinear_overlap_or_identical()
            {
                return Ok(Some(intersection));
            }
        }
    }
    Ok(None)
}

/// Check index incidence to skip segment pairs meeting at a common endpoint after
/// duplicate detection.
fn constraints_share_endpoint(first: Constraint, second: Constraint) -> bool {
    first.from == second.from
        || first.from == second.to
        || first.to == second.from
        || first.to == second.to
}

/// Search the faces for both constraint endpoints on a common edge, regardless of
/// traversal.
fn triangulation_has_edge(triangles: &[Triangle], constraint: Constraint) -> bool {
    triangles
        .iter()
        .any(|triangle| triangle_contains_edge(*triangle, constraint.from, constraint.to))
}

/// For distinct endpoint indices, test whether the triangle contains their undirected
/// edge.
fn triangle_contains_edge(triangle: Triangle, first: usize, second: usize) -> bool {
    triangle.contains(&first) && triangle.contains(&second)
}

/// Reject coincident sites under the active policy, including different indices with equal coordinates.
pub(super) fn validate_unique_points(
    evaluator: &PredicateEvaluator,
    points: &[Point2],
) -> Result<()> {
    let approximate_points = rounded_sites(points)?;
    for i in 0..points.len() {
        for j in i + 1..points.len() {
            if approximate_points
                .as_ref()
                .is_some_and(|points| points[i].distinct_from(points[j]))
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

/// Monotone projections for rejection only. Keep missing axes unordered
/// without increasing the 16-byte site entry or exposing sentinel values
/// to callers. Only strict, ordered comparisons can exclude a candidate.
#[derive(Clone, Copy, Debug)]
pub(super) struct RoundedSite {
    /// Nearest finite binary64 for each rational coordinate, NaN otherwise.
    axes: [f64; 2],
}

impl RoundedSite {
    /// One ordered inequality proves distinctness. NaN compares unequal
    /// even to itself, so ordinary array inequality would be unsound.
    fn distinct_from(self, other: Self) -> bool {
        (0..2).any(|axis| {
            self.axes[axis]
                .partial_cmp(&other.axes[axis])
                .is_some_and(|order| !order.is_eq())
        })
    }

    /// Reuse each closed axis range across all foreign sites of a face.
    /// Widen to the whole line if any vertex lacks a projection. Floating
    /// min and max alone would silently drop a missing extreme.
    pub(super) fn triangle_bounds(sites: &[Self], face: Triangle) -> [(f64, f64); 2] {
        [0, 1].map(|axis| {
            let [a, b, c] = face.map(|i| sites[i].axes[axis]);
            if a.is_nan() || b.is_nan() || c.is_nan() {
                (f64::NEG_INFINITY, f64::INFINITY)
            } else {
                (a.min(b).min(c), a.max(b).max(c))
            }
        })
    }

    /// An unordered coordinate and a boundary tie both fail to prove a gap.
    pub(super) fn outside(self, bounds: [(f64, f64); 2]) -> bool {
        (0..2).any(|axis| self.axes[axis] < bounds[axis].0 || self.axes[axis] > bounds[axis].1)
    }
}

/// Project each axis independently from retained rationals without
/// evaluating symbolic coordinates. Preserve original indices, delaying
/// allocation until at least one coordinate projects. A wholly unavailable
/// table leaves every decision to the predicates. Refused growth propagates
/// separately. Reduced dyadics need no scalar scratch even for subnormals.
pub(super) fn rounded_sites(points: &[Point2]) -> Result<Option<Vec<RoundedSite>>> {
    let mut projected = Vec::new();
    for (index, point) in points.iter().enumerate() {
        let axes = [&point.x, &point.y].map(|coordinate| {
            coordinate
                .exact_rational_ref()
                .and_then(|r| r.to_f64_lossy())
                .unwrap_or(f64::NAN)
        });
        if projected.is_empty() && axes.iter().all(|v| v.is_nan()) {
            continue;
        }
        if projected.len() < index {
            reserve_more(&mut projected, index + 1, "project rational sites")?;
            projected.resize(
                index,
                RoundedSite {
                    axes: [f64::NAN; 2],
                },
            );
        }
        try_push(
            &mut projected,
            RoundedSite { axes },
            "project rational sites",
        )?;
    }
    Ok((!projected.is_empty()).then_some(projected))
}

/// Make room for a batch before editing a live table. Growth can change
/// the allocation, but leaves existing entries and length intact on error.
pub(super) fn reserve_more<T>(
    values: &mut Vec<T>,
    additional: usize,
    operation: &'static str,
) -> Result<()> {
    values
        .try_reserve(additional)
        .map_err(|source| Error::ReservationFailed { operation, source })
}

/// Grow a data-dependent table only when another element is needed.
/// Failed growth leaves the previous contents intact.
pub(super) fn try_push<T>(values: &mut Vec<T>, value: T, operation: &'static str) -> Result<()> {
    reserve_more(values, 1, operation)?;
    values.push(value);
    Ok(())
}

/// Keep touching boxes and pairs without a strictly separated axis.
pub(super) fn approximate_constraint_bounds_overlap(
    points: &[RoundedSite],
    first: Constraint,
    second: Constraint,
) -> bool {
    !(0..2).any(|axis| {
        let a = points[first.from].axes[axis];
        let b = points[first.to].axes[axis];
        let c = points[second.from].axes[axis];
        let d = points[second.to].axes[axis];
        // A gap requires every endpoint pair to be strictly ordered
        // in the same direction. A missing endpoint defeats both proofs.
        (a < c && b < c && a < d && b < d) || (a > c && b > c && a > d && b > d)
    })
}

/// Exclude a site only if it lies strictly beyond both endpoints on one
/// axis. Any missing coordinate on that axis prevents the proof.
pub(super) fn approximate_point_within_constraint_bounds(
    points: &[RoundedSite],
    constraint: Constraint,
    point: usize,
) -> bool {
    !(0..2).any(|axis| {
        let a = points[constraint.from].axes[axis];
        let b = points[constraint.to].axes[axis];
        let x = points[point].axes[axis];
        (x < a && x < b) || (x > a && x > b)
    })
}

/// Small configurations, insertion schedules, constrained domains and validation failures
/// for planar triangulation.
#[cfg(test)]
mod tests {
    use super::*;

    /// Exercise the permissive policy by default in the local topology fixtures.
    const APPROX: TriangulationContext =
        TriangulationContext::new(hyperlimit::PredicatePolicy::APPROXIMATE_512);

    /// Start a fresh predicate history for each direct test of the spatial schedule.
    fn evaluator() -> PredicateEvaluator {
        PredicateEvaluator::new(&APPROX)
    }

    /// Extract the point-set mesh for fixtures concerned only with topology.
    fn approx_delaunay(points: &[ExactPoint]) -> Result<DelaunayTriangulation> {
        delaunay(&APPROX, points).map(TriangulationOutcome::into_value)
    }

    /// Extract the spatially scheduled mesh while retaining original site indices.
    fn approx_delaunay_spatial(points: &[ExactPoint]) -> Result<DelaunayTriangulation> {
        delaunay_spatial(&APPROX, points).map(TriangulationOutcome::into_value)
    }

    /// Recover caller segments under the permissive policy for topology checks.
    fn approx_constrained_delaunay(
        points: &[ExactPoint],
        constraints: &[Constraint],
    ) -> Result<ConstrainedTriangulation> {
        constrained_delaunay(&APPROX, points, constraints).map(TriangulationOutcome::into_value)
    }

    /// Lift an integer coordinate pair exactly for deterministic predicates.
    fn p(x: i32, y: i32) -> ExactPoint {
        Point2::new(Real::from(x), Real::from(y))
    }

    /// Projecting retained dyadics needs only the site table, including
    /// exact subnormals and signed halfway cases. Refuse its reservation,
    /// then arm a second refusal to catch any scalar scratch allocation.
    #[test]
    fn subnormal_dyadic_sites_need_only_the_projection_table() {
        use crate::test_allocation::{refuse, try_refuse};
        let unit = hyperreal::Rational::try_from(f64::from_bits(1)).unwrap();
        let half = unit.checked_div(&hyperreal::Rational::new(2)).unwrap();
        let ((exact, bounds, query), refused) = try_refuse(None, 0, || {
            (
                unit.dyadic_to_f64_exact(),
                unit.to_f64_enclosure(),
                hyperreal::RationalPoint3Query::from_rationals([&unit, &half, &unit]),
            )
        });
        assert!(refused.is_none());
        assert_eq!(exact.map(f64::to_bits), Some(1));
        assert_eq!(bounds.unwrap().map(f64::to_bits), [1, 1]);
        assert_eq!(
            query.unwrap().certified_enclosure(0).map(f64::to_bits),
            [1, 1]
        );
        let points = [
            Point2::new(unit.clone().into(), (-unit).into()),
            Point2::new(
                (-half.clone()).into(),
                (half * hyperreal::Rational::new(3)).into(),
            ),
        ];
        let project = || rounded_sites(&points);
        let error = refuse(None, 0, project).unwrap_err();
        assert!(matches!(
            error,
            Error::ReservationFailed {
                operation: "project rational sites",
                ..
            }
        ));
        let (result, refused) = try_refuse(None, 1, project);
        assert!(refused.is_none());
        let table = result.unwrap().unwrap();
        assert_eq!(table[0].axes.map(f64::to_bits), [1, (1 << 63) | 1]);
        assert_eq!(table[1].axes.map(f64::to_bits), [1 << 63, 2]);
    }

    /// A missing endpoint cannot shorten a segment. Ties at unit scale
    /// and opposite signed zeros cannot separate even distinct sites.
    #[test]
    fn mixed_projection_requires_strict_order_on_one_complete_axis() {
        let tiny = Real::from(2).powi_i64(-1200).unwrap();
        let huge = Real::from(2).powi_i64(1024).unwrap();
        for end in [Real::from(2).sqrt().unwrap(), huge] {
            for swap in [false, true] {
                let points = [
                    p(0, 0),
                    Point2::new(end.clone(), Real::from(2)),
                    p(1, 0),
                    p(1, 2),
                    Point2::new(Real::one() + &tiny, Real::zero()),
                    Point2::new(-tiny.clone(), Real::zero()),
                    Point2::new(tiny.clone(), Real::zero()),
                    p(0, 3),
                ]
                .map(|p| if swap { Point2::new(p.y, p.x) } else { p });
                let sites = rounded_sites(&points).unwrap().unwrap();
                assert!(!sites[2].distinct_from(sites[4]));
                assert!(!sites[5].distinct_from(sites[6]));
                assert!(!sites[1].distinct_from(sites[3]));
                assert!(sites[1].distinct_from(sites[7]));
                for diagonal in [Constraint::new(0, 1), Constraint::new(1, 0)] {
                    for cross in [Constraint::new(2, 3), Constraint::new(3, 2)] {
                        assert!(approximate_constraint_bounds_overlap(
                            &sites, diagonal, cross
                        ));
                        assert!(approximate_constraint_bounds_overlap(
                            &sites, cross, diagonal
                        ));
                        assert!(approximate_point_within_constraint_bounds(&sites, cross, 4));
                    }
                    assert!(approximate_point_within_constraint_bounds(
                        &sites, diagonal, 2
                    ));
                    assert!(!approximate_point_within_constraint_bounds(
                        &sites, diagonal, 7
                    ));
                    assert!(!approximate_constraint_bounds_overlap(
                        &sites,
                        diagonal,
                        Constraint::new(7, 7)
                    ));
                }
            }
        }
    }

    /// Leading unprojectable sites retain their indices once a usable
    /// coordinate arrives. Refusing either table growth publishes no prefix.
    #[test]
    fn mixed_projection_reserves_only_after_a_usable_axis() {
        use crate::test_allocation::{refuse, try_refuse};
        let opaque = Point2::new(Real::pi(), Real::e());
        let points = [opaque.clone(), p(0, 0), p(1, 1), opaque, p(2, 2)];
        let (empty, refused) = try_refuse(None, 0, || rounded_sites(&points[..1]));
        assert!(empty.unwrap().is_none() && refused.is_none());
        for skip in 0..2 {
            assert!(matches!(
                refuse(None, skip, || rounded_sites(&points)),
                Err(Error::ReservationFailed {
                    operation: "project rational sites",
                    ..
                })
            ));
        }
        let (result, refused) = try_refuse(None, 2, || rounded_sites(&points));
        assert!(refused.is_none());
        let sites = result.unwrap().unwrap();
        assert_eq!(sites.len(), points.len());
        for i in [0, 3] {
            assert!(sites.iter().all(|site| !sites[i].distinct_from(*site)));
        }
        assert_eq!(sites[1].axes, [0.0; 2]);
        assert_eq!(sites[2].axes, [1.0; 2]);
        assert_eq!(sites[4].axes, [2.0; 2]);
    }

    /// Match the first edge of two oppositely traversed faces and leave the four hull
    /// sides unmatched.
    #[test]
    fn sparse_triangle_adjacency_matches_shared_half_edges() {
        assert_eq!(
            triangle_neighbors(&[[0, 1, 2], [1, 0, 3]]).unwrap(),
            vec![[Some(1), None, None], [Some(0), None, None]]
        );
    }

    /// Reject a third incident triangle even when it reverses one traversal of the shared
    /// edge.
    #[test]
    fn sparse_triangle_adjacency_rejects_non_manifold_edges() {
        assert_eq!(
            triangle_neighbors(&[[0, 1, 2], [1, 0, 3], [0, 1, 4]]),
            Err(Error::InvalidInput {
                reason: "Delaunay edge has more than two incident faces",
            })
        );
    }

    /// Preserve the input order of a positively oriented three-site face.
    #[test]
    fn delaunay_returns_single_exact_triangle() {
        let points = vec![p(0, 0), p(2, 0), p(0, 2)];

        let triangulation = approx_delaunay(&points).unwrap();

        assert_eq!(triangulation.triangles(), &[[0, 1, 2]]);
    }

    /// Reject coincident sites even when the two expressions for π + e have distinct
    /// structure.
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

    /// Keep the three diagonal sites without creating a zero-area face.
    #[test]
    fn delaunay_keeps_collinear_sites_without_faces() {
        let points = vec![p(0, 0), p(1, 1), p(2, 2)];

        for context in [
            TriangulationContext::new(hyperlimit::PredicatePolicy::STRICT),
            APPROX,
        ] {
            let result = delaunay(&context, &points).unwrap();
            assert_eq!(result.certainty, crate::TriangulationCertainty::Certified);
            assert_eq!(result.value.points(), points);
            assert!(result.value.triangles().is_empty());
            assert_eq!(
                result.value.validate(&context).unwrap().certainty,
                result.certainty
            );
        }
    }

    /// Five collinear sites require no protected edges. Check both construction certainty
    /// and subsequent validation.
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

    /// Reject a repeated rational site before entering the four-site dispatch.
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

    /// On this nine-site fixture both schedules produce the same unoriented faces and
    /// preserve the caller's point table.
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

    /// Require successive spatial schedules to give the same permutation of all 80
    /// indices.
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

    /// Compare the compact schedule to independent per-level buckets
    /// around each change of level. Include coordinate ties so quickselect
    /// must consult the secondary axis and the original index.
    #[test]
    fn spatial_rounds_preserve_bucket_order() {
        let points = (0..257).map(|i| p(i % 7, i % 9)).collect::<Vec<_>>();
        for (n, cap) in [
            (5, 0),
            (31, 0),
            (32, 1),
            (63, 1),
            (64, 2),
            (127, 2),
            (128, 3),
            (255, 3),
            (256, 4),
            (257, 4),
        ] {
            let points = &points[..n];
            let mut expected = Vec::new();
            for level in (0..=cap).rev() {
                let mut round = (0..n)
                    .filter(|&i| splitmix64(i as u64).trailing_zeros().min(cap) == level)
                    .collect::<Vec<_>>();
                spatial_median_order(&evaluator(), points, &mut round, false).unwrap();
                expected.extend(round);
            }
            assert_eq!(
                brio_insertion_order(&evaluator(), points).unwrap(),
                expected
            );
        }
    }

    /// A cocircular unit square yields two triangles with distinct vertices. Either
    /// diagonal is legal.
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

    /// Validate both faces for each of the 24 index permutations of a nonsymmetric convex
    /// quadrilateral.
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

    /// Each of the four square sides contributes one triangle incident to the center.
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

    /// Expect five triangles on a five-vertex hull with one interior site. Check every
    /// index against the input.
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

    /// Audit hull coverage and require every one of the 400 perturbed grid sites in the
    /// resulting faces.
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

    /// Keep hull edge 0–2 in a shallow configuration that needs a larger enclosing
    /// triangle. Validate both ordinary and protected results under both policies.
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

    /// Recover the edge from site 1 to site 2 across a nonconvex strip and audit both
    /// incidence and local legality.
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

    /// Reject three locally legal faces that leave the shallow hull incomplete.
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

    /// With Earcut enabled, retain the four boundary segments and produce two square
    /// faces.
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

    /// Without Earcut, recover all four square sides over the hull and validate the
    /// unprotected diagonal.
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

    /// Recognize the unordered outer and inner boundaries. Require eight valid index
    /// triples around the hole.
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

    /// Preserve the inner square as a protected interface. Its two interior faces bring
    /// the total to ten.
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

    /// Retain all ten sites and nine protected edges, including a collinear hull split and
    /// a free center, without imposing empty-circle legality.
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

    /// Reject zero-length input before testing pairwise overlap. Different
    /// indices do not guarantee different sites. A genuine common interval
    /// with four distinct endpoints must still fail the geometry check.
    #[test]
    fn constraint_collapse_precedes_overlap_classification() {
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let context = TriangulationContext::new(policy);
            let points = [p(0, 0), p(3, 0), p(1, 0), p(4, 0), p(0, 3)];
            let pairs = [Constraint::new(0, 1), Constraint::new(2, 3)];
            let invalid = |sites: &[ExactPoint], edges: &[Constraint]| {
                constrained_delaunay_convex_hull(&context, sites, edges).unwrap_err()
            };
            assert_eq!(
                invalid(&points, &[Constraint::new(0, 0)]),
                Error::InvalidInput {
                    reason: "constraint endpoints must differ"
                }
            );
            let mut duplicate = points.clone();
            duplicate[1] = duplicate[0].clone();
            assert_eq!(
                invalid(&duplicate, &pairs),
                Error::InvalidInput {
                    reason: "duplicate points are not supported"
                }
            );
            assert_eq!(
                invalid(&points, &pairs),
                Error::InvalidInput {
                    reason: "overlapping constraints are not supported"
                }
            );
        }
    }

    /// Reject a crossing, an unsplit on-edge site and two directions of the same segment
    /// with their distinct input diagnostics.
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

    /// Separated square rings cannot select an exterior and a hole. Validate the recovered
    /// mesh and all eight edges.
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

    /// Keep the original constraint table and verify both requested edges already
    /// available on this four-site mesh.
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

    /// Select the requested cocircular square diagonal and exclude its crossing
    /// alternative.
    #[test]
    fn constrained_square_recovers_other_cocircular_diagonal() {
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

    /// Split a segment at the third site and retain the original constraint separately
    /// from both protected pieces.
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

    /// Partition nested intervals into three consecutive protected segments, counting the
    /// common middle piece once.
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

    /// Intersect the square diagonals at the exact center and verify all four incident
    /// protected edges in caller segment order.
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

    /// Reject a record whose claimed protected diagonal is missing from both faces.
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

    /// Reject a convex quadrilateral split across the locally illegal free diagonal.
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

    /// Check topology and free-edge legality separately when the square's diagonal is
    /// protected.
    #[test]
    fn validation_accepts_protected_cocircular_diagonal() {
        let points = vec![p(0, 0), p(2, 0), p(2, 2), p(0, 2)];
        let constraints = vec![Constraint::new(1, 3)];

        let triangulation = approx_constrained_delaunay(&points, &constraints).unwrap();

        triangulation.validate(&APPROX).unwrap();
        triangulation
            .validate_unconstrained_edges_are_delaunay(&APPROX)
            .unwrap();
    }

    /// Site 2 lies strictly inside the circle through 0, 1 and 3. Its squared
    /// distance to (2, 3/2) is 5/4 and the squared radius is 25/4.
    /// Both builders must recover diagonal 1–3 in either direction. Removing
    /// protection from those same faces must fail only the legality audit.
    #[test]
    fn validation_allows_constrained_interior_edge_to_be_non_delaunay() {
        use crate::TriangulationCertainty::Certified;
        let points = [p(0, 0), p(4, 0), p(3, 2), p(0, 3)];
        for context in [
            TriangulationContext::new(hyperlimit::PredicatePolicy::STRICT),
            APPROX,
        ] {
            let free = delaunay(&context, &points).unwrap();
            assert_eq!(free.certainty, Certified);
            assert!(triangulation_has_edge(
                free.value.triangles(),
                Constraint::new(0, 2)
            ));
            for edge in [Constraint::new(1, 3), Constraint::new(3, 1)] {
                for build in [constrained_delaunay, constrained_delaunay_convex_hull] {
                    let result = build(&context, &points, &[edge]).unwrap();
                    assert_eq!(result.certainty, Certified);
                    let mesh = result.value;
                    assert_eq!(mesh.points(), points);
                    assert_eq!(mesh.constraints(), &[edge]);
                    assert_eq!(mesh.constraint_edges().len(), 1);
                    assert_eq!(mesh.validate(&context).unwrap().certainty, Certified);
                    assert_eq!(
                        mesh.validate_unconstrained_edges_are_delaunay(&context)
                            .unwrap()
                            .certainty,
                        Certified
                    );

                    let mut faces = mesh.triangles().to_vec();
                    for face in &mut faces {
                        let first = (0..3).min_by_key(|&i| face[i]).unwrap();
                        face.rotate_left(first);
                    }
                    faces.sort_unstable();
                    assert_eq!(faces, [[0, 1, 3], [1, 2, 3]]);

                    let bare = ConstrainedTriangulation::from_parts(
                        points.to_vec(),
                        vec![],
                        mesh.triangles().to_vec(),
                    );
                    assert_eq!(bare.validate(&context).unwrap().certainty, Certified);
                    assert_eq!(
                        bare.validate_unconstrained_edges_are_delaunay(&context)
                            .unwrap_err(),
                        Error::InvalidInput {
                            reason: "unconstrained interior edge violates Delaunay legality"
                        }
                    );
                }
            }
        }
    }

    /// Even after splitting the overlap, four collinear sites cannot realize a protected
    /// edge in a triangle.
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

    /// Reject endpoint index three for a three-site input before recovery.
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

    /// Regression cases for symbolic comparisons during incremental insertion.
    mod spatial;
}
