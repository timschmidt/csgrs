//! Exact-aware SDF queries.
//!
//! [`Sdf`] retains an expression and its structural facts so immediate queries
//! can report exact evidence instead of collapsing results to primitive floats.
//! The cell routines deliberately use stronger primitive predicates when
//! available, including the plane and point-to-box distance queries from
//! classical box culling.

use hyperlimit::{
    Aabb3Intersection, Certainty, Escalation, PlaneAabbRelation, Point3, PredicateOutcome,
    classify_aabb3_intersection, classify_plane_aabb3, classify_point_aabb3,
    compare_point_aabb3_distance_squared,
};
use std::cmp::Ordering;

use crate::dual_contour::{SdfDualContouringReport, dual_contouring_report_from_exact_sdf};
use crate::expr::SdfExpr;
use crate::facts::SdfFacts;
use crate::gradient::{
    SdfGradientReport, SdfNormalReport, gradient_expr_point, normal_from_gradient_report,
};
use crate::gradient_contour::{SdfGradientContourReport, gradient_contour_report_from_sdf_grid};
use crate::interval::{IntervalUse, SdfIntervalReport, interval_expr_cell};
use crate::lipschitz::{SdfLipschitzReport, lipschitz_expr_cell};
use crate::mesh::SdfMeshPreviewReport;
use crate::policy::{
    ConstructionEvidence, ConstructionResult, FINAL_PREDICATE_POLICY,
    compare_reals_for_final_decision as compare_reals,
};
use crate::primitive::SdfPrimitive;
use crate::primitive::{
    classify_scalar_value, farthest_squared_distance3_to_aabb, radius_squared_domain,
};
use crate::sampling::{
    SdfGridSamplingError, SdfGridSamplingReport, SdfPreviewGrid, SdfSamplingPrecision,
    SdfSamplingReport, sample_expr_grid_preview, sample_expr_points_preview,
};
use crate::shader::{SdfShaderExportReport, export_expr_glsl_preview};
use crate::solver::{SdfProjectionProposal, SdfProjectionReplayReport};
use crate::status::{
    SdfCellClassificationReport, SdfCellLocation, SdfEvidenceStatus, SdfMetricStatus,
    SdfPointClassificationReport, SdfPointLocation, merge_certainty, merge_outcome_provenance,
    merge_stage,
};
use crate::voxel::{SdfVoxelBatch, SdfVoxelCellGrid, SdfVoxelGridError};

/// Retained exact-aware signed-distance or implicit field.
#[derive(Clone, Debug, PartialEq)]
pub struct Sdf {
    /// Retained expression evaluated at query points or over closed cells.
    expr: SdfExpr,
    /// Structural qualifications computed when the expression is retained.
    facts: SdfFacts,
}

impl Sdf {
    /// Construct a field and retain its structural facts for immediate queries.
    pub fn new(expr: SdfExpr) -> Self {
        let facts = SdfFacts::from_expr(&expr);
        Self { expr, facts }
    }

    /// Return the retained expression.
    pub const fn expr(&self) -> &SdfExpr {
        &self.expr
    }

    /// Return cached structural facts for the retained expression.
    pub const fn facts(&self) -> &SdfFacts {
        &self.facts
    }

    /// Return the expression metric status.
    #[inline]
    pub fn metric_status(&self) -> SdfMetricStatus {
        self.facts.metric_status
    }

    /// Construct a retained scalar value with strict domain and branch checks.
    ///
    /// This preserves invalid-domain, undecided, and scalar arithmetic failures.
    /// Success certifies construction of this value, not its sign, metric fidelity,
    /// or the topology of a sampled or continuous field.
    pub fn evaluate_point(
        &self,
        point: &Point3,
    ) -> Result<hyperreal::Real, crate::SdfEvaluationError> {
        ConstructionEvidence::new().evaluate_expr(&self.expr, point)
    }

    /// Classify the point and retain its scalar when strict evaluation succeeds.
    /// A decided report includes the prerequisites of its sign and any scalar
    /// it publishes. A decisive CSG operand can establish location on its own.
    #[inline]
    pub fn classify_point(&self, point: &Point3) -> SdfPointClassificationReport {
        let (location, scalar) = classify_expr_point_with_scalar(&self.expr, point);
        let (outcome, scalar_value) = match scalar {
            PredicateOutcome::Decided {
                value,
                certainty,
                stage,
            } => (
                merge_outcome_provenance(location, certainty, stage),
                Some(value),
            ),
            PredicateOutcome::Unknown { .. } => (location, None),
        };
        SdfPointClassificationReport {
            point: point.clone(),
            location: outcome.value().unwrap_or(SdfPointLocation::Unknown),
            scalar_value,
            metric_status: self.metric_status(),
            evidence: SdfEvidenceStatus::from_outcome(&outcome),
        }
    }

    /// Classify many points through this retained field.
    ///
    /// This is a scheduling surface, not alternate topology semantics: every
    /// item is classified by [`Sdf::classify_point`], so scalar and
    /// batch results must match exactly. Later SIMD, trace, or parallel
    /// evaluators can specialize this method without changing the report
    /// contract.
    pub fn classify_points<'a, I>(&self, points: I) -> Vec<SdfPointClassificationReport>
    where
        I: IntoIterator<Item = &'a Point3>,
    {
        points
            .into_iter()
            .map(|point| self.classify_point(point))
            .collect()
    }

    /// Return an exact symbolic gradient at a point when the active expression
    /// branch is certified.
    ///
    /// For a child evaluated at `Bp + b`, the world gradient is the transpose
    /// of B applied to the child's gradient at that point. This uses the first
    /// three rows of the stored inverse. Sine and cosine accept every admitted
    /// argument. Tangent requires a defined scalar tangent and square root
    /// requires a positive radicand for its reciprocal derivative. All four
    /// rules require a child gradient. CSG ties, unsupported derivatives
    /// and unresolved branch choices carry unknown evidence.
    ///
    /// Boxes and cylinders differentiate the strictly active face or residual.
    /// Outside a rounded box core, and throughout a capsule, the gradient
    /// is twice the displacement from the closest core or segment point.
    /// A stationary point gives a certified zero vector when the required
    /// domain and branch proofs succeed. See [`Self::normal_point`] for direction evidence.
    ///
    /// ```
    /// use hyperlimit::Point3;
    /// use hyperlattice::Vector3;
    /// use hypersdf::{Sdf, SdfCoordinate::Z, SdfExpr, SdfNormalStatus};
    ///
    /// let capsule = Sdf::new(SdfExpr::capsule(Z, Point3::origin(), 1.into(), 2.into()));
    /// let join = Point3::new(1.into(), 0.into(), 2.into());
    /// assert_eq!(capsule.normal_point(&join).normal, Some(Vector3([2.into(), 0.into(), 0.into()])));
    /// let axis = capsule.normal_point(&Point3::origin());
    /// assert_eq!(axis.normal_status, SdfNormalStatus::ZeroGradient);
    /// assert!(axis.evidence.is_certified());
    /// ```
    pub fn gradient_point(&self, point: &Point3) -> SdfGradientReport {
        let outcome = gradient_expr_point(&self.expr, point);
        SdfGradientReport {
            point: point.clone(),
            gradient: outcome.clone().value(),
            gradient_status: self.facts.gradient_status,
            evidence: SdfEvidenceStatus::from_outcome(&outcome),
        }
    }

    /// Return exact symbolic gradients for many points through this field.
    pub fn gradient_points<'a, I>(&self, points: I) -> Vec<SdfGradientReport>
    where
        I: IntoIterator<Item = &'a Point3>,
    {
        points
            .into_iter()
            .map(|point| self.gradient_point(point))
            .collect()
    }

    /// Return an exact unnormalized normal direction when a certified nonzero
    /// gradient is available at the query point.
    ///
    /// The report never normalizes through a square root or tolerance. A
    /// certified zero gradient, CSG tie, nonsmooth branch, or unsupported
    /// derivative route is reported explicitly.
    pub fn normal_point(&self, point: &Point3) -> SdfNormalReport {
        normal_from_gradient_report(self.gradient_point(point))
    }

    /// Return exact normal-direction reports for many points.
    pub fn normal_points<'a, I>(&self, points: I) -> Vec<SdfNormalReport>
    where
        I: IntoIterator<Item = &'a Point3>,
    {
        points
            .into_iter()
            .map(|point| self.normal_point(point))
            .collect()
    }

    /// Classify a closed axis-aligned cell, retaining the supplied corners.
    ///
    /// Check the returned evidence before excluding a zero. Sphere queries
    /// compare the nearest squared distance with the squared radius and
    /// may need a farthest-corner check to prove strict inclusion. A
    /// terminal decision leaves the location approximate. An unresolved
    /// query retains its refinement need and stage.
    #[inline]
    pub fn classify_cell(&self, min: &Point3, max: &Point3) -> SdfCellClassificationReport {
        let outcome = classify_expr_cell(&self.expr, min, max);
        SdfCellClassificationReport {
            min: min.clone(),
            max: max.clone(),
            location: outcome.value().unwrap_or(SdfCellLocation::Unknown),
            metric_status: self.metric_status(),
            evidence: SdfEvidenceStatus::from_outcome(&outcome),
        }
    }

    /// Classify many closed AABB/cells through this retained field.
    ///
    /// Each pair is interpreted as `(min, max)` in the same inclusive sense as
    /// [`Sdf::classify_cell`]. Hyperlimit interval predicates normalize
    /// endpoint order where the underlying primitive classifier supports it.
    pub fn classify_cells<'a, I>(&self, cells: I) -> Vec<SdfCellClassificationReport>
    where
        I: IntoIterator<Item = (&'a Point3, &'a Point3)>,
    {
        cells
            .into_iter()
            .map(|(min, max)| self.classify_cell(min, max))
            .collect()
    }

    /// Compute a certified scalar interval over a closed AABB/cell when the
    /// retained expression has an exact interval route. Torus primitive endpoints
    /// are attained extrema of its sign-equivalent polynomial. Box shapes and query
    /// cells use opposite corners, which may be reversed independently on each axis. Arithmetic combinations
    /// can widen the enclosure when operands share coordinates.
    pub fn interval_cell(&self, min: &Point3, max: &Point3) -> SdfIntervalReport {
        let outcome = interval_expr_cell(&self.expr, min, max, IntervalUse::Report);
        SdfIntervalReport {
            min: min.clone(),
            max: max.clone(),
            interval: outcome.clone().value(),
            evidence: SdfEvidenceStatus::from_outcome(&outcome),
        }
    }

    /// Compute a conservative exact local Lipschitz bound over a closed AABB/cell.
    ///
    /// Missing bounds are reported as explicit unknown evidence. They are not
    /// replaced by sampled slopes or primitive-float finite differences.
    pub fn lipschitz_cell(&self, min: &Point3, max: &Point3) -> SdfLipschitzReport {
        let outcome = lipschitz_expr_cell(&self.expr, min, max);
        SdfLipschitzReport {
            min: min.clone(),
            max: max.clone(),
            bound: outcome.clone().value(),
            lipschitz_status: self.facts.lipschitz_status,
            evidence: SdfEvidenceStatus::from_outcome(&outcome),
        }
    }

    /// Lower exact scalar views at points into primitive floats for previews.
    ///
    /// The returned report always marks samples as preview-only. Callers that
    /// need topology must replay point/cell predicates or consume a downstream
    /// exact replay report; lossy samples are never promoted by this API.
    pub fn sample_points_preview<'a, I>(
        &self,
        points: I,
        precision: SdfSamplingPrecision,
    ) -> SdfSamplingReport
    where
        I: IntoIterator<Item = &'a Point3>,
    {
        sample_expr_points_preview(&self.expr, points, precision, self.metric_status())
    }

    /// Lower exact scalar views over a regular exact grid into primitive floats
    /// for previews.
    ///
    /// Grid points are constructed exactly from origin, per-axis step, and
    /// integer indices before scalar lowering. The returned samples remain
    /// preview-only and cannot certify topology.
    pub fn sample_grid_preview(
        &self,
        grid: SdfPreviewGrid,
        precision: SdfSamplingPrecision,
    ) -> Result<SdfGridSamplingReport, SdfGridSamplingError> {
        sample_expr_grid_preview(&self.expr, grid, precision, self.metric_status())
    }

    /// Build a preview-only mesh report from a sampled exact grid.
    ///
    /// The report records Surface Nets style crossing diagnostics and may emit
    /// primitive-float proposal vertices/triangles. The output is still
    /// preview-only; topology consumers must replay exact predicates before
    /// accepting mesh structure.
    pub fn mesh_preview_from_grid(
        &self,
        grid: SdfPreviewGrid,
        precision: SdfSamplingPrecision,
    ) -> Result<SdfMeshPreviewReport, SdfGridSamplingError> {
        self.sample_grid_preview(grid, precision)
            .map(SdfMeshPreviewReport::surface_nets_diagnostic)
    }

    /// Build a dual-contouring proposal report from a regular exact grid.
    ///
    /// Sampled values remain preview data. The field supplies endpoint signs,
    /// affine edge roots and symbolic normals where it can certify them.
    /// An active affine cell proposes the mean of its Hermite points.
    /// Mesh validation still has to establish topology.
    ///
    /// Each volume cell requires three nonzero exact grid steps. Negative
    /// steps reverse the corresponding traversal in world coordinates.
    /// A zero or undecided step blocks handoff and leaves the diagnostic
    /// rows available. Grid sampling errors propagate before report assembly.
    pub fn dual_contouring_report_from_grid(
        &self,
        grid: SdfPreviewGrid,
        precision: SdfSamplingPrecision,
    ) -> Result<SdfDualContouringReport, SdfGridSamplingError> {
        self.sample_grid_preview(grid, precision)
            .map(|samples| dual_contouring_report_from_exact_sdf(&self.expr, samples))
    }

    /// Build an approximated-gradient contouring proposal from a sampled grid.
    ///
    /// This route records finite-difference gradients, one-step projected
    /// surface candidates, primitive filters, and sampled face connectivity.
    /// The data is useful to downstream meshing algorithms, but it is not exact
    /// topology evidence. The report therefore keeps lossy-gradient and
    /// connectivity blockers visible so sampled views do not silently become
    /// accepted geometry.
    pub fn gradient_contouring_report_from_grid(
        &self,
        grid: SdfPreviewGrid,
        precision: SdfSamplingPrecision,
    ) -> Result<SdfGradientContourReport, SdfGridSamplingError> {
        self.sample_grid_preview(grid, precision)
            .map(gradient_contour_report_from_sdf_grid)
    }

    /// Export a preview-only GLSL scalar function.
    ///
    /// Choose an available function name in the target shader. The exporter checks
    /// its ASCII spelling. The shader compiler resolves reserved words and names
    /// already in scope. Precision selects the host projection of each constant.
    /// Both projections emit a GLSL `float` function whose arithmetic precision
    /// depends on the target. The report records failed projections and marks
    /// the result as preview-only.
    pub fn export_glsl_preview(
        &self,
        function_name: &str,
        precision: SdfSamplingPrecision,
    ) -> SdfShaderExportReport {
        export_expr_glsl_preview(&self.expr, function_name, precision, self.metric_status())
    }

    /// Replay an external projection/intersection/fitting candidate through
    /// exact SDF classification.
    ///
    /// This method does not run an iterative solver. It is the acceptance
    /// boundary for candidates produced by `hypersolve` or another named
    /// proposal adapter.
    pub fn replay_projection_proposal(
        &self,
        proposal: SdfProjectionProposal,
    ) -> SdfProjectionReplayReport {
        let candidate_report = self.classify_point(&proposal.candidate);
        SdfProjectionReplayReport::from_candidate_report(
            proposal,
            candidate_report,
            self.metric_status(),
        )
    }

    /// Classify an exact voxel-cell grid for a downstream `hypervoxel` owner.
    ///
    /// This method constructs exact cell AABBs from the requested frame and
    /// replays conservative SDF cell predicates for every cell. It does not
    /// allocate `hypervoxel` storage; it returns a report with frame readiness
    /// and occupancy labels that a grid owner can materialize or reject.
    pub fn classify_voxel_grid(
        &self,
        grid: SdfVoxelCellGrid,
    ) -> Result<SdfVoxelBatch, SdfVoxelGridError> {
        SdfVoxelBatch::classify(grid, |min, max| self.classify_cell(min, max))
    }
}

/// Classify at a point and retain its scalar when available. A decisive CSG child
/// can establish the sign even when the combined scalar is unavailable.
fn classify_expr_point_with_scalar(
    expr: &SdfExpr,
    point: &Point3,
) -> (
    PredicateOutcome<SdfPointLocation>,
    PredicateOutcome<hyperreal::Real>,
) {
    match expr {
        SdfExpr::Constant(_)
        | SdfExpr::Coordinate(_)
        | SdfExpr::Linear { .. }
        | SdfExpr::Add(_, _)
        | SdfExpr::Sub(_, _)
        | SdfExpr::Mul(_, _)
        | SdfExpr::Abs(_)
        | SdfExpr::Sqrt(_)
        | SdfExpr::Sin(_)
        | SdfExpr::Cos(_)
        | SdfExpr::Tan(_)
        | SdfExpr::Offset { .. }
        | SdfExpr::Primitive(_) => {
            let mut evidence = ConstructionEvidence::new();
            let scalar = evidence.evaluate_expr(expr, point);
            (
                evidence.qualify(classify_scalar_value(scalar.as_ref())),
                match scalar {
                    Ok(value) => evidence.finish(Ok(value)),
                    Err(error) => error.unknown_outcome(),
                },
            )
        }
        SdfExpr::Union(left, right) => {
            let (left_outcome, left_scalar) = classify_expr_point_with_scalar(left, point);
            let (right_outcome, right_scalar) = classify_expr_point_with_scalar(right, point);
            (
                combine_point_union(left_outcome, right_outcome),
                select_point_scalar(left_scalar, right_scalar, ConstructionEvidence::min_real),
            )
        }
        SdfExpr::Intersection(left, right) => {
            let (left_outcome, left_scalar) = classify_expr_point_with_scalar(left, point);
            let (right_outcome, right_scalar) = classify_expr_point_with_scalar(right, point);
            (
                combine_point_intersection(left_outcome, right_outcome),
                select_point_scalar(left_scalar, right_scalar, ConstructionEvidence::max_real),
            )
        }
        SdfExpr::Complement(inner) => {
            let (outcome, scalar) = classify_expr_point_with_scalar(inner, point);
            let mut evidence = ConstructionEvidence::new();
            let negated = evidence.consume(scalar).map(|value| -&value);
            (map_point_complement(outcome), evidence.finish(negated))
        }
        SdfExpr::Transform { child, transform } => {
            classify_expr_point_with_scalar(child, &transform.inverse_point(point))
        }
    }
}

/// A CSG scalar needs both child values and a strict order, even when its
/// location follows from a single child. Keep that receipt with the scalar.
fn select_point_scalar(
    left: PredicateOutcome<hyperreal::Real>,
    right: PredicateOutcome<hyperreal::Real>,
    select: impl FnOnce(
        &mut ConstructionEvidence,
        hyperreal::Real,
        hyperreal::Real,
    ) -> ConstructionResult<hyperreal::Real>,
) -> PredicateOutcome<hyperreal::Real> {
    let mut evidence = ConstructionEvidence::new();
    let result = evidence.consume(left).and_then(|left| {
        let right = evidence.consume(right)?;
        select(&mut evidence, left, right)
    });
    evidence.finish(result)
}

/// Dispatch a closed cell to its primitive predicate, interval bound or CSG rule.
/// Transforms require a supported inverse enclosure for the entire cell.
pub(crate) fn classify_expr_cell(
    expr: &SdfExpr,
    min: &Point3,
    max: &Point3,
) -> PredicateOutcome<SdfCellLocation> {
    match expr {
        SdfExpr::Constant(_)
        | SdfExpr::Coordinate(_)
        | SdfExpr::Linear { .. }
        | SdfExpr::Add(_, _)
        | SdfExpr::Sub(_, _)
        | SdfExpr::Mul(_, _)
        | SdfExpr::Abs(_)
        | SdfExpr::Sqrt(_)
        | SdfExpr::Sin(_)
        | SdfExpr::Cos(_)
        | SdfExpr::Tan(_) => classify_interval_cell(expr, min, max),
        SdfExpr::Primitive(primitive) => classify_primitive_cell(primitive, min, max),
        SdfExpr::Union(left, right) => combine_cell_union(
            classify_expr_cell(left, min, max),
            classify_expr_cell(right, min, max),
        ),
        SdfExpr::Intersection(left, right) => combine_cell_intersection(
            classify_expr_cell(left, min, max),
            classify_expr_cell(right, min, max),
        ),
        SdfExpr::Complement(inner) => map_cell_complement(classify_expr_cell(inner, min, max)),
        SdfExpr::Offset { .. } => classify_interval_cell(expr, min, max),
        SdfExpr::Transform { child, transform } => {
            transform.query_inverse_cell(min, max, |a, b| classify_expr_cell(child, a, b))
        }
    }
}

/// Classify from a field enclosure, forwarding unresolved bound construction.
fn classify_interval_cell(
    expr: &SdfExpr,
    min: &Point3,
    max: &Point3,
) -> PredicateOutcome<SdfCellLocation> {
    match interval_expr_cell(expr, min, max, IntervalUse::Bound) {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => interval_to_cell(value.lower, value.upper, certainty, stage),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// A negative upper bound certifies the whole cell inside. Otherwise pass the
/// upper comparison receipt to the lower-bound decision.
fn interval_to_cell(
    lower: hyperreal::Real,
    upper: hyperreal::Real,
    certainty: Certainty,
    stage: Escalation,
) -> PredicateOutcome<SdfCellLocation> {
    let zero = hyperreal::Real::zero();
    match compare_reals(&upper, &zero) {
        PredicateOutcome::Decided {
            value: Ordering::Less,
            certainty: comparison_certainty,
            stage: comparison_stage,
        } => PredicateOutcome::decided(
            SdfCellLocation::ConservativeInside,
            merge_certainty(certainty, comparison_certainty),
            merge_stage(stage, comparison_stage),
        ),
        PredicateOutcome::Decided {
            certainty: comparison_certainty,
            stage: comparison_stage,
            ..
        } => interval_lower_to_cell(
            lower,
            merge_certainty(certainty, comparison_certainty),
            merge_stage(stage, comparison_stage),
        ),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Once the upper bound admits zero or positive values, a positive lower bound
/// certifies outside. A range containing zero receives the boundary label.
fn interval_lower_to_cell(
    lower: hyperreal::Real,
    certainty: Certainty,
    stage: Escalation,
) -> PredicateOutcome<SdfCellLocation> {
    let zero = hyperreal::Real::zero();
    match compare_reals(&lower, &zero) {
        PredicateOutcome::Decided {
            value: Ordering::Greater,
            certainty: comparison_certainty,
            stage: comparison_stage,
        } => PredicateOutcome::decided(
            SdfCellLocation::ConservativeOutside,
            merge_certainty(certainty, comparison_certainty),
            merge_stage(stage, comparison_stage),
        ),
        PredicateOutcome::Decided {
            certainty: comparison_certainty,
            stage: comparison_stage,
            ..
        } => PredicateOutcome::decided(
            SdfCellLocation::Boundary,
            merge_certainty(certainty, comparison_certainty),
            merge_stage(stage, comparison_stage),
        ),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Use plane, sphere and box predicates directly, and field enclosures for the other primitives.
fn classify_primitive_cell(
    primitive: &SdfPrimitive,
    min: &Point3,
    max: &Point3,
) -> PredicateOutcome<SdfCellLocation> {
    match primitive {
        SdfPrimitive::Plane { plane } => map_plane_aabb(classify_plane_aabb3(
            plane,
            min,
            max,
            FINAL_PREDICATE_POLICY,
        )),
        SdfPrimitive::Sphere {
            center,
            radius_squared,
        } => crate::policy::in_valid_domain(radius_squared_domain(radius_squared), || {
            map_sphere_aabb(
                compare_point_aabb3_distance_squared(
                    center,
                    min,
                    max,
                    radius_squared,
                    FINAL_PREDICATE_POLICY,
                ),
                min,
                max,
                center,
                radius_squared,
            )
        }),
        SdfPrimitive::Aabb {
            min: shape_min,
            max: shape_max,
        } => map_aabb_aabb(
            classify_aabb3_intersection(shape_min, shape_max, min, max, FINAL_PREDICATE_POLICY),
            shape_min,
            shape_max,
            min,
            max,
        ),
        SdfPrimitive::RoundedAabb { .. } => {
            classify_interval_cell(&SdfExpr::Primitive(primitive.clone()), min, max)
        }
        SdfPrimitive::Cylinder { .. } => {
            classify_interval_cell(&SdfExpr::Primitive(primitive.clone()), min, max)
        }
        SdfPrimitive::Capsule { .. } => {
            classify_interval_cell(&SdfExpr::Primitive(primitive.clone()), min, max)
        }
        SdfPrimitive::Torus { .. } => {
            classify_interval_cell(&SdfExpr::Primitive(primitive.clone()), min, max)
        }
        SdfPrimitive::Slab { .. } => {
            classify_interval_cell(&SdfExpr::Primitive(primitive.clone()), min, max)
        }
    }
}

/// Map the oriented plane side to cell occupancy with the predicate receipt.
fn map_plane_aabb(
    outcome: PredicateOutcome<PlaneAabbRelation>,
) -> PredicateOutcome<SdfCellLocation> {
    match outcome {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => {
            let location = match value {
                PlaneAabbRelation::Below => SdfCellLocation::ConservativeInside,
                PlaneAabbRelation::Above => SdfCellLocation::ConservativeOutside,
                PlaneAabbRelation::Intersecting => SdfCellLocation::Boundary,
            };
            PredicateOutcome::decided(location, certainty, stage)
        }
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Compare the nearest box point with the validated squared radius.
/// Equality covers tangency and a zero-radius center anywhere in the box.
/// For a strict minimum below the threshold, check the farthest corner
/// before declaring the entire cell inside. Retain both decisions.
fn map_sphere_aabb(
    outcome: PredicateOutcome<Ordering>,
    min: &Point3,
    max: &Point3,
    center: &Point3,
    radius_squared: &hyperreal::Real,
) -> PredicateOutcome<SdfCellLocation> {
    match outcome {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => match value {
            Ordering::Greater => {
                PredicateOutcome::decided(SdfCellLocation::ConservativeOutside, certainty, stage)
            }
            Ordering::Equal => {
                PredicateOutcome::decided(SdfCellLocation::Boundary, certainty, stage)
            }
            Ordering::Less => {
                let (farthest, farthest_certainty, farthest_stage) =
                    match farthest_squared_distance3_to_aabb(center, min, max) {
                        PredicateOutcome::Decided {
                            value,
                            certainty,
                            stage,
                        } => (value, certainty, stage),
                        PredicateOutcome::Unknown { needed, stage } => {
                            return PredicateOutcome::unknown(needed, stage);
                        }
                    };
                match compare_reals(&farthest, radius_squared) {
                    PredicateOutcome::Decided {
                        value: Ordering::Less,
                        certainty: comparison_certainty,
                        stage: comparison_stage,
                    } => PredicateOutcome::decided(
                        SdfCellLocation::ConservativeInside,
                        merge_certainty(
                            certainty,
                            merge_certainty(farthest_certainty, comparison_certainty),
                        ),
                        merge_stage(stage, merge_stage(farthest_stage, comparison_stage)),
                    ),
                    PredicateOutcome::Decided {
                        certainty: comparison_certainty,
                        stage: comparison_stage,
                        ..
                    } => PredicateOutcome::decided(
                        SdfCellLocation::Boundary,
                        merge_certainty(
                            certainty,
                            merge_certainty(farthest_certainty, comparison_certainty),
                        ),
                        merge_stage(stage, merge_stage(farthest_stage, comparison_stage)),
                    ),
                    PredicateOutcome::Unknown { needed, stage } => {
                        PredicateOutcome::unknown(needed, stage)
                    }
                }
            }
        },
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// For overlapping boxes, strict inclusion of both opposite cell corners
/// certifies strict inclusion along all three axes.
fn map_aabb_aabb(
    outcome: PredicateOutcome<Aabb3Intersection>,
    shape_min: &Point3,
    shape_max: &Point3,
    cell_min: &Point3,
    cell_max: &Point3,
) -> PredicateOutcome<SdfCellLocation> {
    match outcome {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => match value {
            Aabb3Intersection::Disjoint => {
                PredicateOutcome::decided(SdfCellLocation::ConservativeOutside, certainty, stage)
            }
            Aabb3Intersection::Touching => {
                PredicateOutcome::decided(SdfCellLocation::Boundary, certainty, stage)
            }
            Aabb3Intersection::Overlapping => {
                // For an axis-aligned cell, the two opposite endpoint corners
                // collectively cover both endpoints of every coordinate. If
                // both are strictly inside the shape AABB, every mixed corner
                // and therefore the full cell is inside as well.
                let mut certainty = certainty;
                let mut stage = stage;
                for corner in [cell_min, cell_max] {
                    match classify_point_aabb3(shape_min, shape_max, corner, FINAL_PREDICATE_POLICY)
                    {
                        PredicateOutcome::Decided {
                            value,
                            certainty: corner_certainty,
                            stage: corner_stage,
                        } => {
                            certainty = merge_certainty(certainty, corner_certainty);
                            stage = merge_stage(stage, corner_stage);
                            if value != hyperlimit::Aabb3PointLocation::Inside {
                                return PredicateOutcome::decided(
                                    SdfCellLocation::Boundary,
                                    certainty,
                                    stage,
                                );
                            }
                        }
                        PredicateOutcome::Unknown { needed, stage } => {
                            return PredicateOutcome::unknown(needed, stage);
                        }
                    }
                }
                PredicateOutcome::decided(SdfCellLocation::ConservativeInside, certainty, stage)
            }
        },
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Combine locations for minimum-field union. Either inside operand suffices
/// when the other predicate is unresolved.
fn combine_point_union(
    left: PredicateOutcome<SdfPointLocation>,
    right: PredicateOutcome<SdfPointLocation>,
) -> PredicateOutcome<SdfPointLocation> {
    match (left, right) {
        (
            PredicateOutcome::Decided {
                value: SdfPointLocation::Inside,
                certainty,
                stage,
            },
            PredicateOutcome::Unknown { .. },
        )
        | (
            PredicateOutcome::Unknown { .. },
            PredicateOutcome::Decided {
                value: SdfPointLocation::Inside,
                certainty,
                stage,
            },
        ) => PredicateOutcome::decided(SdfPointLocation::Inside, certainty, stage),
        (left, right) => combine_point(left, right, |a, b| match (a, b) {
            (SdfPointLocation::Inside, _) | (_, SdfPointLocation::Inside) => {
                SdfPointLocation::Inside
            }
            (SdfPointLocation::Boundary, _) | (_, SdfPointLocation::Boundary) => {
                SdfPointLocation::Boundary
            }
            (SdfPointLocation::Outside, SdfPointLocation::Outside) => SdfPointLocation::Outside,
            _ => SdfPointLocation::Unknown,
        }),
    }
}

/// Combine locations for maximum-field intersection. Either outside operand
/// suffices when the other predicate is unresolved.
fn combine_point_intersection(
    left: PredicateOutcome<SdfPointLocation>,
    right: PredicateOutcome<SdfPointLocation>,
) -> PredicateOutcome<SdfPointLocation> {
    match (left, right) {
        (
            PredicateOutcome::Decided {
                value: SdfPointLocation::Outside,
                certainty,
                stage,
            },
            PredicateOutcome::Unknown { .. },
        )
        | (
            PredicateOutcome::Unknown { .. },
            PredicateOutcome::Decided {
                value: SdfPointLocation::Outside,
                certainty,
                stage,
            },
        ) => PredicateOutcome::decided(SdfPointLocation::Outside, certainty, stage),
        (left, right) => combine_point(left, right, |a, b| match (a, b) {
            (SdfPointLocation::Outside, _) | (_, SdfPointLocation::Outside) => {
                SdfPointLocation::Outside
            }
            (SdfPointLocation::Boundary, _) | (_, SdfPointLocation::Boundary) => {
                SdfPointLocation::Boundary
            }
            (SdfPointLocation::Inside, SdfPointLocation::Inside) => SdfPointLocation::Inside,
            _ => SdfPointLocation::Unknown,
        }),
    }
}

/// A single wholly inside operand suffices for union inclusion. Both operands
/// must exclude the cell to certify it outside.
fn combine_cell_union(
    left: PredicateOutcome<SdfCellLocation>,
    right: PredicateOutcome<SdfCellLocation>,
) -> PredicateOutcome<SdfCellLocation> {
    match (left, right) {
        (
            PredicateOutcome::Decided {
                value: SdfCellLocation::ConservativeInside,
                certainty,
                stage,
            },
            PredicateOutcome::Unknown { .. },
        )
        | (
            PredicateOutcome::Unknown { .. },
            PredicateOutcome::Decided {
                value: SdfCellLocation::ConservativeInside,
                certainty,
                stage,
            },
        ) => PredicateOutcome::decided(SdfCellLocation::ConservativeInside, certainty, stage),
        (left, right) => combine_cell(left, right, |a, b| match (a, b) {
            (SdfCellLocation::ConservativeInside, _) | (_, SdfCellLocation::ConservativeInside) => {
                SdfCellLocation::ConservativeInside
            }
            (SdfCellLocation::ConservativeOutside, SdfCellLocation::ConservativeOutside) => {
                SdfCellLocation::ConservativeOutside
            }
            (SdfCellLocation::Unknown, _) | (_, SdfCellLocation::Unknown) => {
                SdfCellLocation::Unknown
            }
            _ => SdfCellLocation::Boundary,
        }),
    }
}

/// A wholly outside operand suffices for intersection exclusion. Both operands
/// must contain the cell to certify it inside.
fn combine_cell_intersection(
    left: PredicateOutcome<SdfCellLocation>,
    right: PredicateOutcome<SdfCellLocation>,
) -> PredicateOutcome<SdfCellLocation> {
    match (left, right) {
        (
            PredicateOutcome::Decided {
                value: SdfCellLocation::ConservativeOutside,
                certainty,
                stage,
            },
            PredicateOutcome::Unknown { .. },
        )
        | (
            PredicateOutcome::Unknown { .. },
            PredicateOutcome::Decided {
                value: SdfCellLocation::ConservativeOutside,
                certainty,
                stage,
            },
        ) => PredicateOutcome::decided(SdfCellLocation::ConservativeOutside, certainty, stage),
        (left, right) => combine_cell(left, right, |a, b| match (a, b) {
            (SdfCellLocation::ConservativeOutside, _)
            | (_, SdfCellLocation::ConservativeOutside) => SdfCellLocation::ConservativeOutside,
            (SdfCellLocation::ConservativeInside, SdfCellLocation::ConservativeInside) => {
                SdfCellLocation::ConservativeInside
            }
            (SdfCellLocation::Unknown, _) | (_, SdfCellLocation::Unknown) => {
                SdfCellLocation::Unknown
            }
            _ => SdfCellLocation::Boundary,
        }),
    }
}

/// Apply a binary rule to two decided point locations, merging certainty and
/// escalation. Otherwise forward the first unresolved operand.
fn combine_point<F>(
    left: PredicateOutcome<SdfPointLocation>,
    right: PredicateOutcome<SdfPointLocation>,
    combine: F,
) -> PredicateOutcome<SdfPointLocation>
where
    F: FnOnce(SdfPointLocation, SdfPointLocation) -> SdfPointLocation,
{
    match (left, right) {
        (
            PredicateOutcome::Decided {
                value: a,
                certainty,
                stage,
            },
            PredicateOutcome::Decided {
                value: b,
                certainty: right_certainty,
                stage: right_stage,
            },
        ) => PredicateOutcome::decided(
            combine(a, b),
            merge_certainty(certainty, right_certainty),
            merge_stage(stage, right_stage),
        ),
        (PredicateOutcome::Unknown { needed, stage }, _)
        | (_, PredicateOutcome::Unknown { needed, stage }) => {
            PredicateOutcome::unknown(needed, stage)
        }
    }
}

/// Apply a binary rule to two decided cell locations, merging certainty and
/// escalation. Otherwise forward the first unresolved operand.
fn combine_cell<F>(
    left: PredicateOutcome<SdfCellLocation>,
    right: PredicateOutcome<SdfCellLocation>,
    combine: F,
) -> PredicateOutcome<SdfCellLocation>
where
    F: FnOnce(SdfCellLocation, SdfCellLocation) -> SdfCellLocation,
{
    match (left, right) {
        (
            PredicateOutcome::Decided {
                value: a,
                certainty,
                stage,
            },
            PredicateOutcome::Decided {
                value: b,
                certainty: right_certainty,
                stage: right_stage,
            },
        ) => PredicateOutcome::decided(
            combine(a, b),
            merge_certainty(certainty, right_certainty),
            merge_stage(stage, right_stage),
        ),
        (PredicateOutcome::Unknown { needed, stage }, _)
        | (_, PredicateOutcome::Unknown { needed, stage }) => {
            PredicateOutcome::unknown(needed, stage)
        }
    }
}

/// Exchange inside and outside for a point and retain its decision evidence.
fn map_point_complement(
    outcome: PredicateOutcome<SdfPointLocation>,
) -> PredicateOutcome<SdfPointLocation> {
    match outcome {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => PredicateOutcome::decided(value.complemented(), certainty, stage),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// Exchange conservative inclusion and exclusion, retaining boundary and unknown evidence.
fn map_cell_complement(
    outcome: PredicateOutcome<SdfCellLocation>,
) -> PredicateOutcome<SdfCellLocation> {
    match outcome {
        PredicateOutcome::Decided {
            value,
            certainty,
            stage,
        } => PredicateOutcome::decided(value.complemented(), certainty, stage),
        PredicateOutcome::Unknown { needed, stage } => PredicateOutcome::unknown(needed, stage),
    }
}

/// CSG receipt and decisive-child regression witnesses.
#[cfg(test)]
mod provenance_tests {
    use super::*;
    use hyperlimit::RefinementNeed;

    /// A composed result carries the weaker of two consumed decisions.
    #[test]
    fn csg_composition_preserves_approximate_certainty() {
        let approximate = PredicateOutcome::decided(
            SdfPointLocation::Outside,
            Certainty::Approximate,
            Escalation::Refined,
        );
        let exact = PredicateOutcome::decided(
            SdfPointLocation::Inside,
            Certainty::Exact,
            Escalation::Exact,
        );
        assert_eq!(
            combine_point_union(approximate, exact),
            PredicateOutcome::decided(
                SdfPointLocation::Inside,
                Certainty::Approximate,
                Escalation::Refined,
            )
        );
    }

    /// One proved interior point suffices for union membership.
    #[test]
    fn decisive_csg_child_can_dominate_an_unknown_child() {
        let inside = PredicateOutcome::decided(
            SdfPointLocation::Inside,
            Certainty::Exact,
            Escalation::Exact,
        );
        let unknown =
            PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided);
        assert_eq!(
            combine_point_union(inside, unknown),
            PredicateOutcome::decided(
                SdfPointLocation::Inside,
                Certainty::Exact,
                Escalation::Exact,
            )
        );
    }
}
