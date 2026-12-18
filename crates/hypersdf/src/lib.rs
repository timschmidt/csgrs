#![allow(clippy::large_enum_variant, clippy::result_large_err)]

//! Exact-aware signed-distance and implicit-field carriers.
//!
//! `hypersdf` owns continuous implicit geometry over the Hyper stack. It does
//! not turn primitive-float samples, ray marching, or preview meshes into
//! topology truth. Instead, retained field structure is classified through
//! `hyperlimit` predicates and reported with metric status, exact evidence, and
//! explicit unknowns. Exactness belongs to the geometric system and its
//! decisions, not only to individual scalar values.

mod dual_contour;
mod evaluation;
mod expr;
mod facts;
mod gradient;
mod gradient_contour;
#[cfg(feature = "hypervoxel-adapter")]
mod hypervoxel_adapter;
mod interval;
mod lipschitz;
mod mesh;
mod metaball;
mod policy;
mod primitive;
mod sampling;
mod sdf;
mod shader;
mod solver;
mod status;
mod transform;
mod voxel;

/// Collects local edge crossings, Hermite constraints, vertex proposal and blockers.
///
pub use dual_contour::SdfDualCellReport;
/// Qualifies cell activity, zero touches, ambiguous connectivity and unresolved interiors.
///
pub use dual_contour::SdfDualCellTopologyStatus;
/// Identifies why a dual contour proposal lacks evidence for validation.
///
pub use dual_contour::SdfDualContouringBlocker;
/// Collects grid signs, crossing evidence and cell proposals for downstream validation.
///
pub use dual_contour::SdfDualContouringReport;
/// Distinguishes retained field replay from input consisting only of signed samples.
///
pub use dual_contour::SdfDualContouringSource;
/// Distinguishes sign changes from one or two zero endpoints.
///
pub use dual_contour::SdfDualEdgeCrossingKind;
/// Relates the two endpoint samples to any root, position and normal evidence.
///
pub use dual_contour::SdfDualEdgeCrossingRecord;
/// Distinguishes proved roots and uniqueness from sample signs and unresolved edges.
///
pub use dual_contour::SdfDualEdgeRootEvidence;
/// Names the positive coordinate direction of a grid edge.
///
pub use dual_contour::SdfDualGridEdgeAxis;
/// Retains grid indices, location, available scalar values and the reported sign.
///
pub use dual_contour::SdfDualGridSampleRecord;
/// Identifies a symbolic normal direction or the absence of one.
///
pub use dual_contour::SdfDualNormalEvidence;
/// Associates an edge crossing with a point and normal for a quadratic error objective.
///
pub use dual_contour::SdfDualQefTerm;
/// Distinguishes affine candidates with zero residual from proposals and blocked cells.
///
pub use dual_contour::SdfDualVertexPlacementStatus;
/// Separates invalid field domains, unresolved decisions and scalar failures.
///
pub use evaluation::SdfEvaluationError;
/// Selects one Cartesian component of the query point.
///
pub use expr::SdfCoordinate;
/// Retains primitive fields, arithmetic, set operations and coordinate transforms as a tree.
///
pub use expr::SdfExpr;
/// Summarizes expression structure, parameter arithmetic and available field guarantees.
///
pub use facts::SdfFacts;
/// Pairs a query point with any certified symbolic derivative and its evidence.
///
pub use gradient::SdfGradientReport;
/// Returns an unnormalized gradient direction when its nonzero length is certified.
///
pub use gradient::SdfNormalReport;
/// Associates a sampled gradient with the finite difference stencils used on each axis.
///
pub use gradient_contour::SdfApproxGradientRecord;
/// Proposes an adjacency between two projections from sampled face crossings.
///
pub use gradient_contour::SdfContourConnectivityEdge;
/// Labels connectivity inferred from a sampled face as provisional.
///
pub use gradient_contour::SdfContourConnectivityStatus;
/// Reports whether a cell projection survived the gradient and containment checks.
///
pub use gradient_contour::SdfContourProjectionFilterStatus;
/// Names the central or one-sided difference used, or marks a missing derivative.
///
pub use gradient_contour::SdfFiniteDifferenceStencil;
/// Records a sampling, differentiation, projection or connectivity limitation.
///
pub use gradient_contour::SdfGradientContourBlocker;
/// Collects approximate gradients, filtered surface proposals and provisional connectivity.
///
pub use gradient_contour::SdfGradientContourReport;
/// Locates a sampled value and its sign in both grid and spatial coordinates.
///
pub use gradient_contour::SdfGradientContourSampleRecord;
/// Classifies a preview value by sign with an explicit unknown state.
///
pub use gradient_contour::SdfGradientContourSampleSign;
/// Identifies retained field sampling or an external signed grid as the proposal source.
///
pub use gradient_contour::SdfGradientContourSource;
/// Retains corner data and the outcome of projecting a cell center toward the surface.
///
pub use gradient_contour::SdfProjectedSurfacePointRecord;
/// Exposes the native Hypervoxel diagnostic for continuous field transport.
///
#[cfg(feature = "hypervoxel-adapter")]
pub use hypervoxel_adapter::SdfHypervoxelAdapterError;
/// Covers a Hypervoxel frame with source-bound ranges in x-fast order.
///
#[cfg(all(feature = "hypervoxel-adapter", feature = "enclosure-program"))]
pub use hypervoxel_adapter::SdfVoxelEnclosureBatch;
/// Associates a native voxel address with its continuous field enclosure.
///
#[cfg(all(feature = "hypervoxel-adapter", feature = "enclosure-program"))]
pub use hypervoxel_adapter::SdfVoxelEnclosureCell;
/// Retains native failures and distinguishes exhaustion of the voxel record limit.
///
#[cfg(all(feature = "hypervoxel-adapter", feature = "enclosure-program"))]
pub use hypervoxel_adapter::SdfVoxelEnclosureError;
/// Sets range precision and the maximum number of retained voxel records.
///
#[cfg(all(feature = "hypervoxel-adapter", feature = "enclosure-program"))]
pub use hypervoxel_adapter::SdfVoxelEnclosureOptions;
/// Check frame agreement and transport the supplied cell labels into Hypervoxel.
///
#[cfg(feature = "hypervoxel-adapter")]
pub use hypervoxel_adapter::continuous_field_batch_from_sdf;
/// Records lower and upper field bounds together with the source metric claim.
///
pub use interval::SdfInterval;
/// Associates a query cell with its optional field range and decision evidence.
///
pub use interval::SdfIntervalReport;
/// Retains the queried box and any bound on field variation with its evidence.
///
pub use lipschitz::SdfLipschitzReport;
/// Identifies the mesher used to produce display geometry from a sampled grid.
///
pub use mesh::SdfMeshPreviewBackend;
/// Carries preview geometry, sample provenance, topology limits and output counts.
///
pub use mesh::SdfMeshPreviewReport;
/// Distinguishes omitted normals from approximate finite difference normals.
///
pub use mesh::SdfPreviewNormalStatus;
/// Refers to three vertices by index in a preview mesh.
///
pub use mesh::SdfPreviewTriangle;
/// Stores a display position and associated preview normal data.
///
pub use mesh::SdfPreviewVertex;
/// Represents an inverse-square influence with a pole at the source center.
///
pub use metaball::Metaball;
/// Borrows validated sources for a continuous normalized field that preserves the level sign.
///
pub use metaball::MetaballField;
/// Describes a native implicit shape with family-specific domain checks and field formulas.
///
pub use primitive::SdfPrimitive;
/// Reports a sign from retained scalar evidence or a finite stored preview value.
///
pub use sampling::SdfGridSampleSign;
/// Identifies an empty grid axis or a point count that cannot be materialized.
///
pub use sampling::SdfGridSamplingError;
/// Associates a regular grid with its ordered preview samples and sign counts.
///
pub use sampling::SdfGridSamplingReport;
/// Describes exact sample coordinates by origin, per-axis step and point counts.
///
pub use sampling::SdfPreviewGrid;
/// Keeps the query point with its optional lossy field value.
///
pub use sampling::SdfPreviewSample;
/// Qualifies the use of samples as preview data or evidence for a replayed purpose.
///
pub use sampling::SdfSampleTopologyStatus;
/// Selects binary32 or binary64 conversion for preview values.
///
pub use sampling::SdfSamplingPrecision;
/// Counts unavailable projections separately from unresolved signs and retains the samples.
///
pub use sampling::SdfSamplingReport;
/// Couples a retained field expression to its structural facts and evidence-bearing queries.
///
pub use sdf::Sdf;
/// Records preview source, numeric precision and unsupported or nonfinite inputs.
///
pub use shader::SdfShaderExportReport;
/// Identifies the shading language targeted by preview export.
///
pub use shader::SdfShaderLanguage;
/// Pairs an external candidate with the query, proposal kind and source.
///
pub use solver::SdfProjectionProposal;
/// Names the task that produced a candidate for zero-level replay.
///
pub use solver::SdfProjectionProposalKind;
/// Reports candidate membership and squared displacement without asserting optimality.
///
pub use solver::SdfProjectionReplayReport;
/// Distinguishes certified boundary membership, rejection, inconsistency and uncertainty.
///
pub use solver::SdfProjectionReplayStatus;
/// Retains the query corners, conservative location, metric claim and decision evidence.
///
pub use status::SdfCellClassificationReport;
/// Distinguishes whole-cell sign conclusions from boundary cases and unresolved cells.
///
pub use status::SdfCellLocation;
/// Reports whether the checked field parameters meet their domain requirements.
///
pub use status::SdfDomainStatus;
/// Preserves decision certainty or unresolved refinement needs with the predicate stage.
///
pub use status::SdfEvidenceStatus;
/// Describes structural differentiation support before a query selects a branch.
///
pub use status::SdfGradientStatus;
/// Distinguishes global, local and unavailable bounds on field variation.
///
pub use status::SdfLipschitzStatus;
/// Separates Euclidean distance from sign equivalence, bounds and weaker field claims.
///
pub use status::SdfMetricStatus;
/// Distinguishes a certified direction from a zero gradient or unresolved normal.
///
pub use status::SdfNormalStatus;
/// Retains a point location, optional scalar, metric qualification and predicate evidence.
///
pub use status::SdfPointClassificationReport;
/// Classifies a query as inside, on the boundary, outside or unresolved.
///
pub use status::SdfPointLocation;
/// Maps queries into child coordinates using translation or a retained affine inverse.
///
pub use transform::SdfTransform;
/// Identifies a nonaffine matrix or inverse and preserves matrix inversion failures.
///
pub use transform::SdfTransformError;
/// Combines the source cell grid with its indexed occupancy records.
///
pub use voxel::SdfVoxelBatch;
/// Associates an integer cell address with a conservative occupancy classification.
///
pub use voxel::SdfVoxelCell;
/// Specifies cell counts, origin, pitches and length units for voxel classification.
///
pub use voxel::SdfVoxelCellGrid;
/// Identifies invalid dimensions, capacity problems or unproved positive cell pitches.
///
pub use voxel::SdfVoxelGridError;
/// Declares the length convention used for a voxel frame.
///
pub use voxel::SdfVoxelLengthUnit;
/// Separates filled and empty cells from boundary and unknown cases.
///
pub use voxel::SdfVoxelOccupancy;

/// Exercises exact field queries, retained evidence, and the explicitly lossy preview adapters.
#[cfg(test)]
mod tests {
    use super::*;
    use hyperlattice::{Matrix4, Vector3};
    use hyperlimit::{Plane3, Point3};
    use hyperreal::Real;

    /// Embeds a signed integer fixture exactly in the scalar field.
    fn r(value: i32) -> Real {
        Real::from(value)
    }

    /// Builds a point from three exact integer coordinates.
    fn p(x: i32, y: i32, z: i32) -> Point3 {
        Point3::new(r(x), r(y), r(z))
    }

    /// Checks the two open half-spaces and the zero plane on the oriented z axis.
    #[test]
    fn plane_point_classification_uses_oriented_halfspace() {
        let plane = Plane3::new(p(0, 0, 1), r(0));
        let sdf = Sdf::new(SdfExpr::plane(plane));

        assert_eq!(
            sdf.classify_point(&p(0, 0, -1)).location,
            SdfPointLocation::Inside
        );
        assert_eq!(
            sdf.classify_point(&p(0, 0, 0)).location,
            SdfPointLocation::Boundary
        );
        assert_eq!(
            sdf.classify_point(&p(0, 0, 1)).location,
            SdfPointLocation::Outside
        );
    }

    /// Checks the center, surface, and exterior of the sphere with squared radius four.
    #[test]
    fn sphere_point_classification_is_square_root_free() {
        let sdf = Sdf::new(SdfExpr::sphere(p(0, 0, 0), r(4)));

        assert_eq!(
            sdf.classify_point(&p(0, 0, 0)).location,
            SdfPointLocation::Inside
        );
        assert_eq!(
            sdf.classify_point(&p(2, 0, 0)).location,
            SdfPointLocation::Boundary
        );
        assert_eq!(
            sdf.classify_point(&p(3, 0, 0)).location,
            SdfPointLocation::Outside
        );
    }

    /// Keeps the face of the unit half-width box distinct from its interior and exterior.
    #[test]
    fn box_point_classification_preserves_boundary() {
        let sdf = Sdf::new(SdfExpr::aabb(p(-1, -1, -1), p(1, 1, 1)));

        assert_eq!(
            sdf.classify_point(&p(0, 0, 0)).location,
            SdfPointLocation::Inside
        );
        assert_eq!(
            sdf.classify_point(&p(1, 0, 0)).location,
            SdfPointLocation::Boundary
        );
        assert_eq!(
            sdf.classify_point(&p(2, 0, 0)).location,
            SdfPointLocation::Outside
        );
    }

    /// Checks the core face and the outer zero level two units beyond it, including singleton cells.
    #[test]
    fn rounded_box_point_and_cell_classification_is_square_root_free() {
        let rounded = Sdf::new(SdfExpr::rounded_aabb(p(-1, -1, -1), p(1, 1, 1), r(4)));

        assert_eq!(
            rounded.classify_point(&p(0, 0, 0)).location,
            SdfPointLocation::Inside
        );
        assert_eq!(
            rounded.classify_point(&p(1, 0, 0)).location,
            SdfPointLocation::Inside
        );
        assert_eq!(
            rounded.classify_point(&p(3, 0, 0)).location,
            SdfPointLocation::Boundary
        );
        assert_eq!(
            rounded.classify_point(&p(4, 0, 0)).location,
            SdfPointLocation::Outside
        );

        assert_eq!(
            rounded.classify_cell(&p(0, 0, 0), &p(0, 0, 0)).location,
            SdfCellLocation::ConservativeInside
        );
        assert_eq!(
            rounded.classify_cell(&p(3, 0, 0), &p(3, 0, 0)).location,
            SdfCellLocation::Boundary
        );

        let interval = rounded
            .interval_cell(&p(3, 0, 0), &p(3, 0, 0))
            .interval
            .expect("rounded box interval");
        assert_eq!(interval.upper, r(0));
    }

    /// Checks membership at and beyond the core face when the rounding radius vanishes.
    #[test]
    fn zero_radius_rounded_box_preserves_core_boundary() {
        let rounded = Sdf::new(SdfExpr::rounded_aabb(p(-1, -1, -1), p(1, 1, 1), r(0)));

        assert_eq!(
            rounded.classify_point(&p(1, 0, 0)).location,
            SdfPointLocation::Boundary
        );
        assert_eq!(
            rounded.classify_point(&p(2, 0, 0)).location,
            SdfPointLocation::Outside
        );
    }

    /// Checks point signs and the range of |z| − 2 on a cell crossing the midplane.
    #[test]
    fn slab_point_and_cell_classification_is_exact() {
        let slab = Sdf::new(SdfExpr::slab(Plane3::new(p(0, 0, 1), r(0)), r(2)));

        assert_eq!(
            slab.classify_point(&p(0, 0, 0)).location,
            SdfPointLocation::Inside
        );
        assert_eq!(
            slab.classify_point(&p(0, 0, 2)).location,
            SdfPointLocation::Boundary
        );
        assert_eq!(
            slab.classify_point(&p(0, 0, -3)).location,
            SdfPointLocation::Outside
        );

        assert_eq!(
            slab.classify_cell(&p(-1, -1, -1), &p(1, 1, 1)).location,
            SdfCellLocation::ConservativeInside
        );
        assert_eq!(
            slab.classify_cell(&p(-1, -1, 1), &p(1, 1, 3)).location,
            SdfCellLocation::Boundary
        );
        assert_eq!(
            slab.classify_cell(&p(-1, -1, 3), &p(1, 1, 4)).location,
            SdfCellLocation::ConservativeOutside
        );

        let interval = slab
            .interval_cell(&p(0, 0, -3), &p(0, 0, 1))
            .interval
            .expect("slab interval");
        assert_eq!(interval.lower, r(-2));
        assert_eq!(interval.upper, r(1));
    }

    /// Exercises the lateral surface, end cap, and cell bounds of a capped radius-five cylinder.
    #[test]
    fn cylinder_point_and_cell_classification_is_exact() {
        let cylinder = Sdf::new(SdfExpr::cylinder(SdfCoordinate::Z, p(0, 0, 0), r(25), r(3)));
        assert_eq!(
            cylinder.facts().lipschitz_status,
            SdfLipschitzStatus::LocalOnly
        );

        assert_eq!(
            cylinder.classify_point(&p(0, 0, 0)).location,
            SdfPointLocation::Inside
        );
        assert_eq!(
            cylinder.classify_point(&p(3, 4, 0)).location,
            SdfPointLocation::Boundary
        );
        assert_eq!(
            cylinder.classify_point(&p(0, 0, 3)).location,
            SdfPointLocation::Boundary
        );
        assert_eq!(
            cylinder.classify_point(&p(6, 0, 0)).location,
            SdfPointLocation::Outside
        );
        assert_eq!(
            cylinder.classify_point(&p(0, 0, 4)).location,
            SdfPointLocation::Outside
        );

        assert_eq!(
            cylinder.classify_cell(&p(-1, -1, -1), &p(1, 1, 1)).location,
            SdfCellLocation::ConservativeInside
        );
        assert_eq!(
            cylinder.classify_cell(&p(4, -1, -1), &p(6, 1, 1)).location,
            SdfCellLocation::Boundary
        );
        assert_eq!(
            cylinder.classify_cell(&p(6, 0, 0), &p(7, 1, 1)).location,
            SdfCellLocation::ConservativeOutside
        );

        let interval = cylinder
            .interval_cell(&p(-1, -1, -1), &p(1, 1, 1))
            .interval
            .expect("cylinder interval");
        assert_eq!(interval.lower, r(-3));
        assert_eq!(interval.upper, r(-2));
    }

    /// Checks the spherical cap at z = 8 and its squared field range from z = 7 to 8.
    #[test]
    fn capsule_point_and_cell_classification_is_exact() {
        let capsule = Sdf::new(SdfExpr::capsule(SdfCoordinate::Z, p(0, 0, 0), r(25), r(3)));
        assert_eq!(
            capsule.facts().lipschitz_status,
            SdfLipschitzStatus::LocalOnly
        );

        assert_eq!(
            capsule.classify_point(&p(0, 0, 4)).location,
            SdfPointLocation::Inside
        );
        assert_eq!(
            capsule.classify_point(&p(0, 0, 8)).location,
            SdfPointLocation::Boundary
        );
        assert_eq!(
            capsule.classify_point(&p(6, 0, 0)).location,
            SdfPointLocation::Outside
        );

        assert_eq!(
            capsule.classify_cell(&p(-1, -1, -1), &p(1, 1, 1)).location,
            SdfCellLocation::ConservativeInside
        );
        assert_eq!(
            capsule.classify_cell(&p(0, 0, 7), &p(0, 0, 9)).location,
            SdfCellLocation::Boundary
        );

        let interval = capsule
            .interval_cell(&p(0, 0, 7), &p(0, 0, 8))
            .interval
            .expect("capsule interval");
        assert_eq!(interval.lower, r(-9));
        assert_eq!(interval.upper, r(0));
    }

    /// Checks the torus hole, tube interior, and singleton zero enclosure at the outer equator.
    #[test]
    fn torus_point_and_cell_classification_is_exact() {
        let torus = Sdf::new(SdfExpr::torus(SdfCoordinate::Z, p(0, 0, 0), r(9), r(1)));
        assert_eq!(
            torus.facts().lipschitz_status,
            SdfLipschitzStatus::LocalOnly
        );

        assert_eq!(
            torus.classify_point(&p(3, 0, 0)).location,
            SdfPointLocation::Inside
        );
        assert_eq!(
            torus.classify_point(&p(4, 0, 0)).location,
            SdfPointLocation::Boundary
        );
        assert_eq!(
            torus.classify_point(&p(0, 0, 0)).location,
            SdfPointLocation::Outside
        );

        let interval = torus
            .interval_cell(&p(4, 0, 0), &p(4, 0, 0))
            .interval
            .expect("torus interval");
        assert_eq!(interval.lower, r(0));
        assert_eq!(interval.upper, r(0));
    }

    /// Requires unknown membership and an absent cell range for a zero major radius.
    #[test]
    fn invalid_torus_domain_is_unknown_not_outside() {
        let torus = Sdf::new(SdfExpr::torus(SdfCoordinate::Z, p(0, 0, 0), r(0), r(1)));

        assert_eq!(torus.facts().domain_status, SdfDomainStatus::Invalid);
        assert_eq!(
            torus.classify_point(&p(0, 0, 0)).location,
            SdfPointLocation::Unknown
        );
        assert!(
            torus
                .interval_cell(&p(0, 0, 0), &p(1, 1, 1))
                .interval
                .is_none()
        );
    }

    /// Requires unknown membership and an absent cell range for a negative segment half-length.
    #[test]
    fn invalid_capsule_domain_is_unknown_not_outside() {
        let capsule = Sdf::new(SdfExpr::capsule(SdfCoordinate::Z, p(0, 0, 0), r(25), r(-3)));

        assert_eq!(capsule.facts().domain_status, SdfDomainStatus::Invalid);
        assert_eq!(
            capsule.classify_point(&p(0, 0, 0)).location,
            SdfPointLocation::Unknown
        );
        assert!(
            capsule
                .interval_cell(&p(0, 0, 0), &p(1, 1, 1))
                .interval
                .is_none()
        );
    }

    /// Requires unknown membership and an absent cell range for a negative squared cylinder radius.
    #[test]
    fn invalid_cylinder_domain_is_unknown_not_outside() {
        let cylinder = Sdf::new(SdfExpr::cylinder(
            SdfCoordinate::Z,
            p(0, 0, 0),
            r(-25),
            r(3),
        ));

        assert_eq!(cylinder.facts().domain_status, SdfDomainStatus::Invalid);
        assert_eq!(
            cylinder.classify_point(&p(0, 0, 0)).location,
            SdfPointLocation::Unknown
        );
        assert!(
            cylinder
                .interval_cell(&p(0, 0, 0), &p(1, 1, 1))
                .interval
                .is_none()
        );
    }

    /// Requires unknown membership and an absent cell range for a negative squared rounding radius.
    #[test]
    fn invalid_rounded_box_domain_is_unknown_not_outside() {
        let rounded = Sdf::new(SdfExpr::rounded_aabb(p(-1, -1, -1), p(1, 1, 1), r(-4)));

        assert_eq!(rounded.facts().domain_status, SdfDomainStatus::Invalid);
        assert_eq!(
            rounded.classify_point(&p(0, 0, 0)).location,
            SdfPointLocation::Unknown
        );
        assert!(
            rounded
                .interval_cell(&p(0, 0, 0), &p(1, 1, 1))
                .interval
                .is_none()
        );
    }

    /// Requires unknown membership and an absent cell range for a negative slab half-width.
    #[test]
    fn invalid_slab_half_width_is_unknown_not_outside() {
        let slab = Sdf::new(SdfExpr::slab(Plane3::new(p(0, 0, 1), r(0)), r(-1)));

        assert_eq!(slab.facts().domain_status, SdfDomainStatus::Invalid);
        assert_eq!(
            slab.classify_point(&p(0, 0, 0)).location,
            SdfPointLocation::Unknown
        );
        assert!(
            slab.interval_cell(&p(0, 0, 0), &p(1, 1, 1))
                .interval
                .is_none()
        );
    }

    /// Distinguishes boxes inside, outside, and crossing the radius-ten sphere.
    #[test]
    fn primitive_cell_classification_is_conservative() {
        let sphere = Sdf::new(SdfExpr::sphere(p(0, 0, 0), r(100)));
        assert_eq!(
            sphere.classify_cell(&p(-1, -1, -1), &p(1, 1, 1)).location,
            SdfCellLocation::ConservativeInside
        );
        assert_eq!(
            sphere
                .classify_cell(&p(20, 20, 20), &p(21, 21, 21))
                .location,
            SdfCellLocation::ConservativeOutside
        );
        assert_eq!(
            sphere.classify_cell(&p(9, -1, -1), &p(11, 1, 1)).location,
            SdfCellLocation::Boundary
        );
    }

    /// Checks union, intersection at the tangency, and complement for two touching spheres.
    #[test]
    fn csg_union_intersection_and_complement_classify_points() {
        let left = SdfExpr::sphere(p(-2, 0, 0), r(4));
        let right = SdfExpr::sphere(p(2, 0, 0), r(4));
        let union = Sdf::new(left.clone().union(right.clone()));
        let intersection = Sdf::new(left.clone().intersection(right.clone()));
        let complement = Sdf::new(left.complement());

        assert_eq!(
            union.classify_point(&p(-2, 0, 0)).location,
            SdfPointLocation::Inside
        );
        assert_eq!(
            intersection.classify_point(&p(0, 0, 0)).location,
            SdfPointLocation::Boundary
        );
        assert_eq!(
            complement.classify_point(&p(-2, 0, 0)).location,
            SdfPointLocation::Outside
        );
    }

    /// Checks that batching preserves scalar reports and input order for box queries.
    #[test]
    fn batch_point_and_cell_classification_matches_scalar() {
        let sdf = Sdf::new(SdfExpr::aabb(p(-5, -5, -5), p(5, 5, 5)));
        let points = [p(0, 0, 0), p(5, 0, 0), p(10, 0, 0)];
        let point_batch = sdf.classify_points(points.iter());
        let point_scalar = points
            .iter()
            .map(|point| sdf.classify_point(point))
            .collect::<Vec<_>>();
        assert_eq!(point_batch, point_scalar);

        let cell_mins = [p(-1, -1, -1), p(4, 4, 4)];
        let cell_maxs = [p(1, 1, 1), p(6, 6, 6)];
        let cell_batch = sdf.classify_cells(cell_mins.iter().zip(cell_maxs.iter()));
        let cell_scalar = cell_mins
            .iter()
            .zip(cell_maxs.iter())
            .map(|(min, max)| sdf.classify_cell(min, max))
            .collect::<Vec<_>>();
        assert_eq!(cell_batch, cell_scalar);
    }

    /// Checks sphere membership and a contained world-space cell after moving the center to x = 10.
    #[test]
    fn translated_expression_replays_child_queries_exactly() {
        let moved = Sdf::new(SdfExpr::sphere(p(0, 0, 0), r(4)).translate(p(10, 0, 0)));

        assert_eq!(
            moved.classify_point(&p(10, 0, 0)).location,
            SdfPointLocation::Inside
        );
        assert_eq!(
            moved.classify_point(&p(12, 0, 0)).location,
            SdfPointLocation::Boundary
        );
        assert_eq!(
            moved.classify_cell(&p(9, -1, -1), &p(11, 1, 1)).location,
            SdfCellLocation::ConservativeInside
        );
    }

    /// Checks that swapping x and y carries the zero level of x − 3 to y = 3.
    #[test]
    fn affine_transform_replays_points_and_cells_exactly() {
        let swap_xy = Matrix4([
            [r(0), r(1), r(0), r(0)],
            [r(1), r(0), r(0), r(0)],
            [r(0), r(0), r(1), r(0)],
            [r(0), r(0), r(0), r(1)],
        ]);
        let sdf = Sdf::new(
            SdfExpr::x()
                .offset(r(3))
                .affine_transform(swap_xy)
                .expect("invertible affine transform"),
        );

        assert_eq!(
            sdf.classify_point(&p(100, 2, 0)).location,
            SdfPointLocation::Inside
        );
        assert_eq!(
            sdf.classify_point(&p(100, 3, 0)).location,
            SdfPointLocation::Boundary
        );
        assert_eq!(
            sdf.classify_point(&p(100, 4, 0)).location,
            SdfPointLocation::Outside
        );

        let interval = sdf
            .interval_cell(&p(-10, 2, 0), &p(10, 5, 0))
            .interval
            .expect("affine interval");
        assert_eq!(interval.lower, r(-1));
        assert_eq!(interval.upper, r(2));

        assert_eq!(
            sdf.facts().gradient_status,
            SdfGradientStatus::ExactSymbolic
        );
        assert_eq!(sdf.facts().lipschitz_status, SdfLipschitzStatus::LocalOnly);
    }

    /// Rejects a projective bottom row and a linear part with duplicate rows.
    #[test]
    fn affine_transform_rejects_non_affine_or_singular_matrices() {
        let non_affine = Matrix4([
            [r(1), r(0), r(0), r(0)],
            [r(0), r(1), r(0), r(0)],
            [r(0), r(0), r(1), r(0)],
            [r(0), r(0), r(1), r(1)],
        ]);
        assert!(SdfExpr::x().affine_transform(non_affine).is_err());

        let singular = Matrix4([
            [r(1), r(0), r(0), r(0)],
            [r(1), r(0), r(0), r(0)],
            [r(0), r(0), r(1), r(0)],
            [r(0), r(0), r(0), r(1)],
        ]);
        assert!(SdfExpr::x().affine_transform(singular).is_err());
    }

    /// Checks the field ranges [−2, 3] for the plane and [−16, −9] for the squared sphere field.
    #[test]
    fn interval_reports_cover_plane_and_sphere_cells() {
        let plane = Sdf::new(SdfExpr::plane(Plane3::new(p(0, 0, 1), r(0))));
        let plane_interval = plane.interval_cell(&p(-1, -1, -2), &p(1, 1, 3));
        let plane_bounds = plane_interval.interval.expect("plane interval");
        assert_eq!(plane_bounds.lower, r(-2));
        assert_eq!(plane_bounds.upper, r(3));

        let sphere = Sdf::new(SdfExpr::sphere(p(0, 0, 0), r(25)));
        let sphere_interval = sphere.interval_cell(&p(3, 0, 0), &p(4, 0, 0));
        let sphere_bounds = sphere_interval.interval.expect("sphere interval");
        assert_eq!(sphere_bounds.lower, r(-16));
        assert_eq!(sphere_bounds.upper, r(-9));
    }

    /// Checks box field values on a coordinate axis and the enclosure of an off-center cell.
    #[test]
    fn aabb_scalar_and_interval_use_exact_max_halfspace_field() {
        let sdf = Sdf::new(SdfExpr::aabb(p(-5, -5, -5), p(5, 5, 5)));
        let inside = sdf.classify_point(&p(0, 0, 0));
        let boundary = sdf.classify_point(&p(5, 0, 0));
        let outside = sdf.classify_point(&p(8, 0, 0));

        assert_eq!(inside.scalar_value, Some(r(-5)));
        assert_eq!(boundary.scalar_value, Some(r(0)));
        assert_eq!(outside.scalar_value, Some(r(3)));

        let interval = sdf
            .interval_cell(&p(-1, -2, -3), &p(2, 3, 4))
            .interval
            .expect("aabb interval");
        assert_eq!(interval.lower, r(-6));
        assert_eq!(interval.upper, r(-1));
    }

    /// Checks the shifted box field through its zero at x = 7 and the adjacent cell interval.
    #[test]
    fn offset_expression_classifies_through_exact_scalar_signs() {
        let sdf = Sdf::new(SdfExpr::aabb(p(-5, -5, -5), p(5, 5, 5)).offset(r(2)));

        assert_eq!(
            sdf.classify_point(&p(6, 0, 0)).location,
            SdfPointLocation::Inside
        );
        assert_eq!(
            sdf.classify_point(&p(7, 0, 0)).location,
            SdfPointLocation::Boundary
        );
        assert_eq!(
            sdf.classify_point(&p(8, 0, 0)).location,
            SdfPointLocation::Outside
        );
        assert_eq!(sdf.classify_point(&p(7, 0, 0)).scalar_value, Some(r(0)));

        assert_eq!(
            sdf.classify_cell(&p(-1, -1, -1), &p(1, 1, 1)).location,
            SdfCellLocation::ConservativeInside
        );
        assert_eq!(
            sdf.interval_cell(&p(7, 0, 0), &p(8, 0, 0))
                .interval
                .expect("offset interval")
                .lower,
            r(0)
        );
    }

    /// Checks point signs for constant fields and the x coordinate.
    #[test]
    fn constants_and_coordinate_variables_classify_exactly() {
        let constant = Sdf::new(SdfExpr::constant(r(-3)));
        let x = Sdf::new(SdfExpr::x());

        assert_eq!(
            constant.classify_point(&p(10, 0, 0)).location,
            SdfPointLocation::Inside
        );
        assert_eq!(
            x.classify_point(&p(0, 4, 5)).location,
            SdfPointLocation::Boundary
        );
        assert_eq!(
            x.classify_point(&p(2, 4, 5)).location,
            SdfPointLocation::Outside
        );
        assert_eq!(
            x.classify_point(&p(-2, 4, 5)).location,
            SdfPointLocation::Inside
        );
    }

    /// Checks that reversing the input corners still encloses the y-coordinate range.
    #[test]
    fn coordinate_interval_normalizes_reversed_cell_bounds() {
        let y = Sdf::new(SdfExpr::y());
        let interval = y
            .interval_cell(&p(0, 5, 0), &p(0, -2, 0))
            .interval
            .expect("coordinate interval");

        assert_eq!(interval.lower, r(-2));
        assert_eq!(interval.upper, r(5));
        assert_eq!(
            y.classify_cell(&p(0, -3, 0), &p(0, -1, 0)).location,
            SdfCellLocation::ConservativeInside
        );
    }

    /// Checks the range, retained coefficients, and dot-product preview of 2x − 3y + 5z − 7.
    #[test]
    fn linear_vector3_field_retains_exact_vector_coefficients() {
        let sdf = Sdf::new(SdfExpr::linear(Vector3([r(2), r(-3), r(5)]), r(-7)));

        assert_eq!(
            sdf.classify_point(&p(1, 0, 1)).location,
            SdfPointLocation::Boundary
        );
        assert_eq!(
            sdf.classify_point(&p(1, 1, 1)).location,
            SdfPointLocation::Inside
        );

        let interval = sdf
            .interval_cell(&p(0, 0, 0), &p(1, 1, 1))
            .interval
            .expect("linear interval");
        assert_eq!(interval.lower, r(-10));
        assert_eq!(interval.upper, r(0));

        assert_eq!(sdf.facts().parameter_exact.len, 4);
        assert_eq!(
            sdf.facts().gradient_status,
            SdfGradientStatus::ExactSymbolic
        );

        let shader = sdf.export_glsl_preview("linear_field", SdfSamplingPrecision::F32);
        assert!(shader.is_complete());
        assert!(shader.source.expect("shader").contains("dot(vec3"));
    }

    /// Checks the retained offset, gradient and Lipschitz metadata, and GLSL coordinate of z − 1.
    #[test]
    fn variable_facts_and_shader_export_are_available() {
        let expr = SdfExpr::z().offset(r(1));
        let sdf = Sdf::new(expr);

        assert_eq!(sdf.facts().node_count, 2);
        assert_eq!(sdf.facts().parameter_exact.len, 1);
        assert_eq!(
            sdf.facts().gradient_status,
            SdfGradientStatus::ExactSymbolic
        );
        assert_eq!(
            sdf.facts().lipschitz_status,
            SdfLipschitzStatus::GlobalExact
        );

        let shader = sdf.export_glsl_preview("z_field", SdfSamplingPrecision::F32);
        assert!(shader.is_complete());
        assert!(shader.source.expect("shader").contains("p.z"));
    }

    /// Compares plane, squared-sphere, and xy + z² gradients with independent exact vectors.
    #[test]
    fn gradient_reports_exact_symbolic_vectors_where_certified() {
        let plane = Sdf::new(SdfExpr::plane(Plane3::new(p(2, -3, 5), r(7))));
        assert_eq!(
            plane.gradient_point(&p(10, 20, 30)).gradient,
            Some(Vector3([r(2), r(-3), r(5)]))
        );

        let sphere = Sdf::new(SdfExpr::sphere(p(1, 2, 3), r(25)));
        assert_eq!(
            sphere.gradient_point(&p(4, 6, 8)).gradient,
            Some(Vector3([r(6), r(8), r(10)]))
        );

        let arithmetic = Sdf::new(
            SdfExpr::x()
                .mul_expr(SdfExpr::y())
                .add_expr(SdfExpr::z().mul_expr(SdfExpr::z())),
        );
        assert_eq!(
            arithmetic.gradient_point(&p(2, 3, 4)).gradient,
            Some(Vector3([r(3), r(2), r(8)]))
        );
    }

    /// Checks that a tied union and a box center carry no certified gradient vector.
    #[test]
    fn gradient_reports_unknown_at_csg_ties_and_piecewise_branches() {
        let tied = Sdf::new(SdfExpr::x().union(SdfExpr::y()));
        let report = tied.gradient_point(&p(0, 0, 0));
        assert!(!report.is_certified());
        assert!(report.gradient.is_none());

        let box_field = Sdf::new(SdfExpr::aabb(p(-1, -1, -1), p(1, 1, 1)));
        assert!(box_field.gradient_point(&p(0, 0, 0)).gradient.is_none());
    }

    /// Distinguishes an unnormalized exact normal from zero-gradient and undecided cases.
    #[test]
    fn normal_reports_require_certified_nonzero_gradients() {
        let plane = Sdf::new(SdfExpr::plane(Plane3::new(p(2, 0, 0), r(0))));
        let normal = plane.normal_point(&p(3, 0, 0));
        assert!(normal.is_certified_direction());
        assert_eq!(normal.normal_status, SdfNormalStatus::ExactDirection);
        assert_eq!(normal.normal, Some(Vector3([r(2), r(0), r(0)])));

        let constant = Sdf::new(SdfExpr::constant(r(7)));
        let zero = constant.normal_point(&p(0, 0, 0));
        assert!(!zero.is_certified_direction());
        assert_eq!(zero.normal_status, SdfNormalStatus::ZeroGradient);
        assert!(zero.normal.is_none());

        let tied = Sdf::new(SdfExpr::x().union(SdfExpr::y()));
        let unknown = tied.normal_point(&p(0, 0, 0));
        assert_eq!(unknown.normal_status, SdfNormalStatus::Unknown);
        assert!(unknown.normal.is_none());
    }

    /// Checks local bounds for a linear field, sphere, and product, and the unsupported tangent case.
    #[test]
    fn local_lipschitz_reports_certified_exact_bounds_where_supported() {
        let linear = Sdf::new(SdfExpr::linear(Vector3([r(3), r(4), r(0)]), r(0)));
        let linear_bound = linear
            .lipschitz_cell(&p(-10, -10, -10), &p(10, 10, 10))
            .bound;
        assert_eq!(linear_bound, Some(r(5)));

        let sphere = Sdf::new(SdfExpr::sphere(p(0, 0, 0), r(1)));
        let sphere_bound = sphere.lipschitz_cell(&p(0, 0, 0), &p(3, 4, 0)).bound;
        assert_eq!(sphere_bound, Some(r(10)));

        let product = Sdf::new(SdfExpr::x().mul_expr(SdfExpr::y()));
        let product_report = product.lipschitz_cell(&p(0, 0, 0), &p(2, 3, 0));
        assert!(product_report.is_certified());
        assert_eq!(product_report.bound, Some(r(5)));

        let unsupported = Sdf::new(SdfExpr::x().tan()).lipschitz_cell(&p(0, 0, 0), &p(1, 0, 0));
        assert!(!unsupported.is_certified());
        assert!(unsupported.bound.is_none());
    }

    /// Checks the zero factor and the cell product range [1, 9] for (x + 2)(y − 1).
    #[test]
    fn arithmetic_nodes_classify_and_interval_exactly() {
        let expr = SdfExpr::x()
            .add_expr(SdfExpr::constant(r(2)))
            .mul_expr(SdfExpr::y().sub_expr(SdfExpr::constant(r(1))));
        let sdf = Sdf::new(expr);

        assert_eq!(
            sdf.classify_point(&p(-2, 5, 0)).location,
            SdfPointLocation::Boundary
        );
        assert_eq!(sdf.classify_point(&p(0, 3, 0)).scalar_value, Some(r(4)));

        let interval = sdf
            .interval_cell(&p(-1, 2, 0), &p(1, 4, 0))
            .interval
            .expect("arithmetic interval");
        assert_eq!(interval.lower, r(1));
        assert_eq!(interval.upper, r(9));
    }

    /// Checks that a cell spanning x = 0 attains the minimum of |x| − 2.
    #[test]
    fn abs_node_uses_exact_interval_sign_splits() {
        let sdf = Sdf::new(SdfExpr::x().abs().offset(r(2)));

        assert_eq!(
            sdf.classify_point(&p(0, 0, 0)).location,
            SdfPointLocation::Inside
        );
        assert_eq!(
            sdf.classify_point(&p(2, 0, 0)).location,
            SdfPointLocation::Boundary
        );
        let interval = sdf
            .interval_cell(&p(-3, 0, 0), &p(1, 0, 0))
            .interval
            .expect("abs interval");
        assert_eq!(interval.lower, r(-2));
        assert_eq!(interval.upper, r(1));
    }

    /// Checks the arithmetic operators and coordinate in the GLSL preview of (x + y)|z|.
    #[test]
    fn arithmetic_nodes_export_to_shader_preview() {
        let sdf = Sdf::new(
            SdfExpr::x()
                .add_expr(SdfExpr::y())
                .mul_expr(SdfExpr::z().abs()),
        );
        let report = sdf.export_glsl_preview("arith", SdfSamplingPrecision::F32);

        assert!(report.is_complete());
        let source = report.source.expect("shader");
        assert!(source.contains("+"));
        assert!(source.contains("*"));
        assert!(source.contains("abs(p.z)"));
    }

    /// Checks signs and cell enclosures for √(x + 4) − 2, including an invalid radicand.
    #[test]
    fn sqrt_node_preserves_domain_and_exact_signs() {
        let sdf = Sdf::new(
            SdfExpr::x()
                .add_expr(SdfExpr::constant(r(4)))
                .sqrt()
                .sub_expr(SdfExpr::constant(r(2))),
        );

        assert_eq!(
            sdf.classify_point(&p(-3, 0, 0)).location,
            SdfPointLocation::Inside
        );
        assert_eq!(
            sdf.classify_point(&p(0, 0, 0)).location,
            SdfPointLocation::Boundary
        );
        assert_eq!(
            sdf.classify_point(&p(5, 0, 0)).location,
            SdfPointLocation::Outside
        );
        assert_eq!(
            sdf.classify_point(&p(-5, 0, 0)).location,
            SdfPointLocation::Unknown
        );

        let interval = sdf
            .interval_cell(&p(0, 0, 0), &p(5, 0, 0))
            .interval
            .expect("sqrt interval");
        assert_eq!(interval.lower, r(0));
        assert_eq!(interval.upper, r(1));

        assert!(
            sdf.interval_cell(&p(-5, 0, 0), &p(0, 0, 0))
                .interval
                .is_none()
        );
    }

    /// Checks that GLSL preview preserves the nesting of square root and absolute value.
    #[test]
    fn sqrt_node_exports_to_shader_preview() {
        let sdf = Sdf::new(SdfExpr::x().abs().sqrt());
        let report = sdf.export_glsl_preview("field", SdfSamplingPrecision::F32);

        assert!(report.is_complete());
        assert!(report.source.expect("shader").contains("sqrt(abs(p.x))"));
    }

    /// Checks symbolic trigonometric zeros, an undefined tangent, and the legacy varying-sine cell result.
    #[test]
    fn trig_nodes_use_hyperreal_exact_point_signs_and_unknown_cell_ranges() {
        let pi = Real::pi();
        let half_pi = (pi.clone() / r(2)).expect("nonzero denominator");
        let quarter_pi = (pi.clone() / r(4)).expect("nonzero denominator");

        let sin_pi = Sdf::new(SdfExpr::constant(pi.clone()).sin());
        assert_eq!(
            sin_pi.classify_point(&p(0, 0, 0)).location,
            SdfPointLocation::Boundary
        );

        let cos_pi_plus_one = Sdf::new(
            SdfExpr::constant(pi.clone())
                .cos()
                .add_expr(SdfExpr::constant(r(1))),
        );
        assert_eq!(
            cos_pi_plus_one.classify_point(&p(0, 0, 0)).location,
            SdfPointLocation::Boundary
        );

        let tan_quarter_pi_minus_one = Sdf::new(
            SdfExpr::constant(quarter_pi)
                .tan()
                .sub_expr(SdfExpr::constant(r(1))),
        );
        assert_eq!(
            tan_quarter_pi_minus_one
                .classify_point(&p(0, 0, 0))
                .location,
            SdfPointLocation::Boundary
        );

        let tan_pole = Sdf::new(SdfExpr::constant(half_pi).tan());
        assert_eq!(
            tan_pole.classify_point(&p(0, 0, 0)).location,
            SdfPointLocation::Unknown
        );

        let varying_sine = Sdf::new(SdfExpr::x().sin());
        assert_eq!(
            varying_sine
                .classify_cell(&p(-1, 0, 0), &p(1, 0, 0))
                .location,
            SdfCellLocation::Unknown
        );
    }

    /// Checks consistency of sampling, meshing, projection replay, and differential reports.
    #[test]
    fn reports_self_validate_summary_fields() {
        let sdf = Sdf::new(SdfExpr::sphere(p(0, 0, 0), r(4)));
        let points = [p(0, 0, 0), p(2, 0, 0), p(3, 0, 0)];
        let samples = sdf.sample_points_preview(points.iter(), SdfSamplingPrecision::F32);
        assert!(samples.is_self_consistent());

        let grid = SdfPreviewGrid::new(p(-2, -2, -2), p(2, 2, 2), [2, 2, 2]);
        let grid_report = sdf
            .sample_grid_preview(grid.clone(), SdfSamplingPrecision::F32)
            .expect("grid report");
        assert!(grid_report.is_self_consistent());
        assert!(
            sdf.mesh_preview_from_grid(grid, SdfSamplingPrecision::F32)
                .expect("mesh preview")
                .is_self_consistent()
        );

        let proposal = SdfProjectionProposal::new(
            "self-validation-fixture",
            SdfProjectionProposalKind::ClosestPoint,
            p(3, 0, 0),
            p(2, 0, 0),
        );
        assert!(
            sdf.replay_projection_proposal(proposal)
                .is_self_consistent()
        );

        assert!(sdf.gradient_point(&p(2, 0, 0)).is_self_consistent());
        assert!(sdf.normal_point(&p(2, 0, 0)).is_self_consistent());
        assert!(
            sdf.lipschitz_cell(&p(-1, -1, -1), &p(1, 1, 1))
                .is_self_consistent()
        );
    }

    /// Checks that shifting a box field adds one exact parameter and preserves its global bound status.
    #[test]
    fn offset_amount_is_counted_as_retained_parameter() {
        let base = Sdf::new(SdfExpr::aabb(p(-1, -1, -1), p(1, 1, 1)));
        let offset = Sdf::new(SdfExpr::aabb(p(-1, -1, -1), p(1, 1, 1)).offset(r(3)));

        assert_eq!(
            offset.facts().parameter_exact.len,
            base.facts().parameter_exact.len + 1
        );
        assert_eq!(
            offset.facts().lipschitz_status,
            SdfLipschitzStatus::GlobalExact
        );
    }

    /// Coordinate leaves carry no scalar parameters. Unequal dyadic
    /// denominators permit dyadic scheduling without a common-denominator row.
    #[test]
    fn parameter_schedules_distinguish_empty_dyadic_and_equal_denominators() {
        let half = SdfExpr::constant((r(1) / r(2)).unwrap());
        let quarter = SdfExpr::constant((r(1) / r(4)).unwrap());
        for (expression, len, dyadic, shared) in [
            (SdfExpr::x(), 0, false, false),
            (half.clone().add_expr(quarter), 2, true, false),
            (half.clone().add_expr(half), 2, true, true),
            (SdfExpr::constant((r(1) / r(3)).unwrap()), 1, false, true),
        ] {
            let facts = SdfFacts::from_expr(&expression);
            assert_eq!(facts.parameter_exact.len, len);
            assert_eq!(facts.all_parameters_exact, len != 0);
            assert_eq!(facts.has_dyadic_schedule, dyadic);
            assert_eq!(facts.has_shared_denominator_schedule, shared);
        }
    }

    /// Checks structural counts and differential metadata for a complemented translated sphere.
    #[test]
    fn structural_facts_count_nodes_and_transform_parameters() {
        let sdf = Sdf::new(
            SdfExpr::sphere(p(0, 0, 0), r(4))
                .translate(p(1, 2, 3))
                .complement(),
        );

        assert_eq!(sdf.facts().node_count, 3);
        assert_eq!(sdf.facts().primitive_count, 1);
        assert_eq!(sdf.facts().transform_count, 1);
        assert!(sdf.facts().all_parameters_exact);
        assert_eq!(sdf.facts().domain_status, SdfDomainStatus::Valid);
        assert_eq!(
            sdf.facts().gradient_status,
            SdfGradientStatus::ExactSymbolic
        );
        assert_eq!(sdf.facts().lipschitz_status, SdfLipschitzStatus::LocalOnly);
    }

    /// Checks the signs and lowered f32 values of three sphere samples and their preview status.
    #[test]
    fn preview_sampling_reports_lossy_non_topological_boundary() {
        let sdf = Sdf::new(SdfExpr::sphere(p(0, 0, 0), r(25)));
        let points = [p(0, 0, 0), p(3, 4, 0), p(6, 0, 0)];
        let report = sdf.sample_points_preview(points.iter(), SdfSamplingPrecision::F32);

        assert_eq!(report.sample_count, 3);
        assert_eq!(report.non_finite_count, 0);
        assert_eq!(report.negative_count, 1);
        assert_eq!(report.zero_count, 1);
        assert_eq!(report.positive_count, 1);
        assert_eq!(report.unknown_sign_count, 0);
        assert_eq!(report.topology_status, SdfSampleTopologyStatus::PreviewOnly);
        assert_eq!(report.samples[0].value, Some(-25.0));
        assert_eq!(report.samples[1].value, Some(0.0));
        assert_eq!(report.samples[2].value, Some(11.0));
        assert!(report.is_self_consistent());
    }

    /// Checks traversal order and f64 values in a six-point grid straddling a plane.
    #[test]
    fn grid_preview_sampling_constructs_exact_points_then_lowers() {
        let sdf = Sdf::new(SdfExpr::plane(Plane3::new(p(0, 0, 1), r(0))));
        let grid = SdfPreviewGrid::new(p(0, 0, -1), p(1, 1, 1), [2, 1, 3]);
        let report = sdf
            .sample_grid_preview(grid.clone(), SdfSamplingPrecision::F64)
            .expect("valid grid");

        assert_eq!(report.grid, grid);
        assert_eq!(report.samples.sample_count, 6);
        assert_eq!(report.samples.non_finite_count, 0);
        assert_eq!(report.samples.negative_count, 2);
        assert_eq!(report.samples.zero_count, 2);
        assert_eq!(report.samples.positive_count, 2);
        assert_eq!(report.samples.unknown_sign_count, 0);
        assert_eq!(
            report.samples.topology_status,
            SdfSampleTopologyStatus::PreviewOnly
        );
        assert_eq!(report.samples.samples[0].value, Some(-1.0));
        assert_eq!(report.samples.samples[2].value, Some(0.0));
        assert_eq!(report.samples.samples[4].value, Some(1.0));
    }

    /// Requires an empty-dimension error before producing grid preview samples.
    #[test]
    fn grid_preview_sampling_rejects_empty_dimensions() {
        let sdf = Sdf::new(SdfExpr::sphere(p(0, 0, 0), r(1)));
        let grid = SdfPreviewGrid::new(p(0, 0, 0), p(1, 1, 1), [1, 0, 1]);

        assert_eq!(
            sdf.sample_grid_preview(grid, SdfSamplingPrecision::F32)
                .expect_err("empty grid"),
            SdfGridSamplingError::EmptyDimension
        );
    }

    /// Checks edge crossings and empty mesh buffers for a one-dimensional sampling grid.
    #[test]
    fn mesh_preview_report_counts_crossings_without_topology_on_degenerate_grid() {
        let sdf = Sdf::new(SdfExpr::plane(Plane3::new(p(1, 0, 0), r(0))));
        let grid = SdfPreviewGrid::new(p(-1, 0, 0), p(1, 1, 1), [3, 1, 1]);
        let report = sdf
            .mesh_preview_from_grid(grid, SdfSamplingPrecision::F32)
            .expect("valid preview grid");

        assert_eq!(report.backend, SdfMeshPreviewBackend::SurfaceNets);
        assert_eq!(report.topology_status, SdfSampleTopologyStatus::PreviewOnly);
        assert_eq!(report.normal_status, SdfPreviewNormalStatus::NotGenerated);
        assert_eq!(report.crossing_edge_count, 2);
        assert_eq!(report.vertex_count, 0);
        assert_eq!(report.triangle_count, 0);
    }

    /// Checks finite Surface Nets vertices and normals and triangle counts on a sampled plane.
    #[test]
    fn mesh_preview_runs_fast_surface_nets_as_preview_only_adapter() {
        let sdf = Sdf::new(SdfExpr::plane(Plane3::new(p(1, 0, 0), r(0))));
        let grid = SdfPreviewGrid::new(p(-1, -1, -1), p(1, 1, 1), [3, 3, 3]);
        let report = sdf
            .mesh_preview_from_grid(grid, SdfSamplingPrecision::F32)
            .expect("valid preview grid");

        assert_eq!(report.backend, SdfMeshPreviewBackend::SurfaceNets);
        assert_eq!(report.topology_status, SdfSampleTopologyStatus::PreviewOnly);
        assert_eq!(
            report.normal_status,
            SdfPreviewNormalStatus::PreviewFiniteDifference
        );
        assert!(report.crossing_edge_count > 0);
        assert!(report.vertex_count > 0);
        assert!(report.triangle_count > 0);
        assert_eq!(report.vertex_count, report.vertices.len());
        assert_eq!(report.triangle_count, report.triangles.len());
        assert_eq!(report.non_finite_output_count, 0);
        assert!(report.is_self_consistent());
        assert!(report.vertices.iter().all(|vertex| {
            vertex.position.iter().all(|value| value.is_finite())
                && vertex
                    .normal
                    .is_some_and(|normal| normal.iter().all(|value| value.is_finite()))
        }));
    }

    /// Checks the preview qualification and GLSL field operations of an offset translated sphere.
    #[test]
    fn shader_export_reports_preview_only_glsl_source() {
        let sdf = Sdf::new(
            SdfExpr::sphere(p(0, 0, 0), r(25))
                .translate(p(1, 0, 0))
                .offset(r(2)),
        );
        let report = sdf.export_glsl_preview("field", SdfSamplingPrecision::F32);

        assert!(report.is_complete());
        assert_eq!(report.language, SdfShaderLanguage::Glsl);
        assert_eq!(report.topology_status, SdfSampleTopologyStatus::PreviewOnly);
        let source = report.source.expect("shader source");
        assert!(source.contains("float field(vec3 p)"));
        assert!(source.contains("dot("));
        assert!(source.contains("- 2.0"));
    }

    /// Requires an invalid shader identifier to produce a diagnostic and no source.
    #[test]
    fn shader_export_rejects_invalid_function_names() {
        let sdf = Sdf::new(SdfExpr::aabb(p(-1, -1, -1), p(1, 1, 1)));
        let report = sdf.export_glsl_preview("123-field", SdfSamplingPrecision::F64);

        assert!(report.source.is_none());
        assert_eq!(report.unsupported_nodes.len(), 1);
        assert!(report.unsupported_nodes[0].contains("invalid GLSL"));
    }

    /// Checks a sphere boundary proposal and its squared displacement, and rejects an interior proposal.
    #[test]
    fn projection_replay_accepts_only_boundary_candidates() {
        let sdf = Sdf::new(SdfExpr::sphere(p(0, 0, 0), r(25)));
        let accepted = sdf.replay_projection_proposal(SdfProjectionProposal::new(
            "fixture",
            SdfProjectionProposalKind::ClosestPoint,
            p(10, 0, 0),
            p(5, 0, 0),
        ));
        let rejected = sdf.replay_projection_proposal(SdfProjectionProposal::new(
            "fixture",
            SdfProjectionProposalKind::ClosestPoint,
            p(10, 0, 0),
            p(4, 0, 0),
        ));

        assert_eq!(
            accepted.status,
            SdfProjectionReplayStatus::BoundaryCertified
        );
        assert_eq!(accepted.displacement_squared, r(25));
        assert_eq!(
            rejected.status,
            SdfProjectionReplayStatus::RejectedByClassification
        );
    }

    /// Checks ordered whole-cell classifications for the interior, surface, and exterior of a sphere.
    #[test]
    fn batch_cells_preserve_conservative_classification() {
        let sdf = Sdf::new(SdfExpr::sphere(p(0, 0, 0), r(100)));
        let mins = [p(-1, -1, -1), p(9, -1, -1), p(20, 20, 20)];
        let maxs = [p(1, 1, 1), p(11, 1, 1), p(21, 21, 21)];

        let cells = sdf.classify_cells(mins.iter().zip(maxs.iter()));
        assert_eq!(cells.len(), 3);
        assert_eq!(cells[0].location, SdfCellLocation::ConservativeInside);
        assert_eq!(cells[1].location, SdfCellLocation::Boundary);
        assert_eq!(cells[2].location, SdfCellLocation::ConservativeOutside);
    }

    /// Checks eight filled cells and the retained millimeter frame in an exact box grid.
    #[test]
    fn voxel_batch_classifies_exact_cell_grid() {
        let sdf = Sdf::new(SdfExpr::aabb(p(-1, -1, -1), p(3, 3, 3)));
        let grid = SdfVoxelCellGrid::new(p(0, 0, 0), p(1, 1, 1), [2, 2, 2])
            .with_units(SdfVoxelLengthUnit::Millimeter);
        let batch = sdf
            .classify_voxel_grid(grid.clone())
            .expect("valid exact voxel grid");
        assert_eq!(batch.grid, grid);
        assert_eq!(batch.cells.len(), 8);
        assert!(batch.is_complete());
        assert!(!batch.has_unknown());
        assert!(
            batch
                .cells
                .iter()
                .all(|cell| cell.occupancy == SdfVoxelOccupancy::Filled)
        );
    }

    /// Checks all twelve cells of a rectangular grid and the absence of a corresponding octree depth.
    #[test]
    fn voxel_batch_accepts_non_octree_dimensions_without_claiming_depth() {
        let sdf = Sdf::new(SdfExpr::x());
        let grid = SdfVoxelCellGrid::new(p(0, 0, 0), p(1, 1, 1), [3, 2, 2]);
        let batch = sdf
            .classify_voxel_grid(grid.clone())
            .expect("positive non-octree grid still classifies");
        assert_eq!(batch.cells.len(), 12);
        assert!(batch.is_complete());
        assert_eq!(grid.hypervoxel_depth(), None);
    }

    /// Checks distinct errors for an empty dimension and zero pitch along the y axis.
    #[test]
    fn voxel_batch_rejects_empty_or_nonpositive_frames_before_classification() {
        let sdf = Sdf::new(SdfExpr::x());

        assert_eq!(
            sdf.classify_voxel_grid(SdfVoxelCellGrid::new(p(0, 0, 0), p(1, 1, 1), [1, 0, 1]))
                .unwrap_err(),
            SdfVoxelGridError::EmptyDimension
        );
        assert_eq!(
            sdf.classify_voxel_grid(SdfVoxelCellGrid::new(p(0, 0, 0), p(1, 0, 1), [1, 1, 1]))
                .unwrap_err(),
            SdfVoxelGridError::NonPositiveStep { axis: 1 }
        );
    }

    /// Checks that an invalid squared sphere radius propagates through point, cell, and preview queries.
    #[test]
    fn negative_squared_radius_is_invalid_domain_not_outside() {
        let sdf = Sdf::new(SdfExpr::sphere(p(0, 0, 0), r(-1)));

        assert_eq!(sdf.facts().domain_status, SdfDomainStatus::Invalid);
        assert_eq!(
            sdf.classify_point(&p(0, 0, 0)).location,
            SdfPointLocation::Unknown
        );
        assert_eq!(
            sdf.classify_cell(&p(0, 0, 0), &p(1, 1, 1)).location,
            SdfCellLocation::Unknown
        );
        assert!(
            sdf.interval_cell(&p(0, 0, 0), &p(1, 1, 1))
                .interval
                .is_none()
        );
        assert_eq!(
            sdf.sample_points_preview([p(0, 0, 0)].iter(), SdfSamplingPrecision::F64)
                .non_finite_count,
            1
        );
    }
}

/// Native source-bound whole-cell and Taylor enclosures.
#[cfg(feature = "enclosure-program")]
pub mod enclosure;
/// Retains the compiled source, query box, range and optional Taylor model.
///
#[cfg(feature = "enclosure-program")]
pub use enclosure::SdfCellEnclosure;
/// Compiles supported field expressions into a shared native proof program.
///
#[cfg(feature = "enclosure-program")]
pub use enclosure::SdfProgram;
/// Reports unsupported structure, proof failures and exhaustion of subdivision capacity.
///
#[cfg(feature = "enclosure-program")]
pub use enclosure::SdfProgramError;
/// Retains a complete closed cover whose terminal cells may still have unresolved signs.
///
#[cfg(feature = "enclosure-program")]
pub use enclosure::SdfSubdivision;
/// Holds a visited range proof with its split or terminal status.
///
#[cfg(feature = "enclosure-program")]
pub use enclosure::SdfSubdivisionCell;
/// Sets enclosure precision, depth and retained cell limits for adaptive subdivision.
///
#[cfg(feature = "enclosure-program")]
pub use enclosure::SdfSubdivisionOptions;
/// Identifies a depth limit or singleton that stopped sign refinement.
///
#[cfg(feature = "enclosure-program")]
pub use enclosure::SdfUnresolvedCell;
