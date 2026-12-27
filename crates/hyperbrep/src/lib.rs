//! Hyper-native exact boundary representation.
//!
//! HyperBREP owns immutable retained 3D geometry and typed-arena topology.
//! [`hyperreal::Real`] is the only authoritative scalar. Mathematical
//! decisions are delegated to certified Hyperlimit predicates; an unresolved
//! predicate is an error, never an implicit tolerance decision.
//!
//! Construction is a validation boundary: [`ModelBuilder`] rejects invalid
//! local relationships as they are staged, and [`ModelBuilder::finish`]
//! publishes an immutable [`Model`] only after global ownership checks pass.

// Retained spatial points add another geometry layer to rustdoc auto-trait traversal.
#![recursion_limit = "256"]
#![warn(missing_docs)]

mod cache;
mod context;
mod error;
mod geometry;
#[cfg(feature = "interval-ranges")]
/// Enclose surface parameter boxes using the optional interval arithmetic implementation.
pub use geometry::interval_ranges;
mod parameter;
mod persistence;
mod reservation;
#[cfg(test)]
#[path = "../../hypermesh/src/test_allocation.rs"]
mod test_allocation;
mod topology;

mod boolean_kernel;
mod construction;
#[cfg(feature = "tessellation")]
mod meshing;

/// Predicate policy used by HyperBREP's strictly certified source-topology
/// operations.
///
/// HyperBREP does not reinterpret an unresolved predicate as equality. Derived
/// approximate products such as chordal tessellations remain outside the
/// authoritative BREP topology.
///
/// Two different expression trees can represent the same real number.
/// Inspect the predicate's certainty before using the result. For a pair
/// of represented [`Parameter`] values, [`Parameter::compare`] propagates
/// an undecided order as [`GeometryError::PredicateUnresolved`].
///
/// ```
/// use hyperbrep::{Parameter, Real, STRICT_PREDICATES};
/// use hyperlimit::{Certainty, PredicateOutcome, compare_reals};
/// use std::cmp::Ordering;
///
/// let left = Real::pi() + Real::e();
/// let right = Real::e() + Real::pi();
/// assert_ne!(left, right); // Different stored representations.
/// assert!(matches!(
///     compare_reals(&left, &right, STRICT_PREDICATES),
///     PredicateOutcome::Decided {
///         value: Ordering::Equal,
///         certainty: Certainty::Exact,
///         ..
///     }
/// ));
/// let a = Parameter::from(left);
/// let b = Parameter::from(right);
/// assert_eq!(a.compare(&b)?, Ordering::Equal);
/// # Ok::<(), hyperbrep::GeometryError>(())
/// ```
pub const STRICT_PREDICATES: hyperlimit::PredicatePolicy = hyperlimit::PredicatePolicy::STRICT;

/// Exercise the predicates in scope at a test call site. The angle
/// addition identity gives a mathematical zero that currently needs a
/// terminal approximation. Neither that receipt nor the warmed expression
/// may authorize a later strict equality. The parameter API must also
/// propagate the unresolved comparison with its original diagnosis.
#[cfg(test)]
#[track_caller]
fn check_test_predicate_policies(
    compare: fn(
        &Real,
        &Real,
        hyperlimit::PredicatePolicy,
    ) -> hyperlimit::PredicateOutcome<std::cmp::Ordering>,
    equal: fn(&Point3, &Point3, hyperlimit::PredicatePolicy) -> hyperlimit::PredicateOutcome<bool>,
) {
    use hyperlimit::{Certainty, PredicateOutcome};
    let zero = (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin();
    let point = Point3::new(zero.clone(), Real::zero(), Real::zero());
    let origin = Point3::origin();
    let strict = || {
        let PredicateOutcome::Unknown { needed, stage } =
            compare(&zero, &Real::zero(), STRICT_PREDICATES)
        else {
            panic!("strict scalar comparison unexpectedly decided the angle identity");
        };
        assert_eq!(
            Parameter::from(zero.clone()).compare(&Parameter::from(Real::zero())),
            Err(GeometryError::PredicateUnresolved { needed, stage })
        );
        assert!(matches!(
            equal(&point, &origin, STRICT_PREDICATES),
            PredicateOutcome::Unknown { .. }
        ));
    };
    let approximate = hyperlimit::PredicatePolicy::APPROXIMATE_512;
    strict();
    assert!(matches!(
        compare(&zero, &Real::zero(), approximate),
        PredicateOutcome::Decided {
            value: std::cmp::Ordering::Equal,
            certainty: Certainty::Approximate,
            ..
        }
    ));
    assert!(matches!(
        equal(&point, &origin, approximate),
        PredicateOutcome::Decided {
            value: true,
            certainty: Certainty::Approximate,
            ..
        }
    ));
    strict();
}

/// Carry zero, one or several selected solids into the model-bound result.
pub(crate) use boolean_kernel::ArenaBooleanResult;
/// Bind a fragment index to its witness and Boolean action.
pub(crate) use boolean_kernel::ArenaClassifiedFace;
/// Keep the original carrier relation alongside its trim evidence.
pub(crate) use boolean_kernel::ArenaFacePairIntersection;
/// Transfer a partitioned solid and its per-face classifications together.
pub(crate) use boolean_kernel::ArenaFaceSelection;
/// Retain both source revisions while partitioning face pairs.
pub(crate) use boolean_kernel::ArenaSolidIntersectionGraph;
/// Inspect profile, shell and geometry failures from high-level builders.
///
pub use construction::ConstructionError;
/// Supply corresponding polygon vertices at one loft station.
///
pub use construction::LoftSection;
/// Specify section origins and axes with a shared rational weight law.
///
pub use construction::RationalBezierSweepFrame;
/// Choose the exact patch family for shell construction.
///
pub use construction::TensorPatch;
/// Share a strict solver allowance across a synchronous operation.
///
pub use context::OperationContext;
/// Distinguish invalid geometry from unavailable or undecided operations.
///
pub use error::GeometryError;
/// Propagate geometry failures without losing their typed causes.
///
pub use error::GeometryResult;
/// Identify why a line cannot generate the requested right circular cone.
///
pub use error::NonConicalGeneratorReason;
// Grouping these exports repeats the inlined documentation of nested types in Rustdoc.
/// Inspect a retained transform with [`Curve3::affine_geometry`].
///
pub use geometry::AffineCurveGeometry;
/// Use with [`GeometricPoint3::compare_coordinate`] or [`GeometricVector3::coordinate_sign`].
///
pub use geometry::Axis;
/// Available through [`Curve3::circular_geometry`] on native circular arcs.
///
pub use geometry::CircularArcGeometry;
/// Choose the side of the apex using [`ConicalRevolution::branch_at`].
///
pub use geometry::ConeBranch;
/// Inspect a native cone with [`Surface::conical_geometry`].
///
pub use geometry::ConeGeometry;
/// Use [`ConicalRevolution::from_line`] to check the generator against the revolution axis.
///
pub use geometry::ConicalRevolution;
/// Construct one branch with [`ConicalRevolution::chart`].
///
pub use geometry::ConicalRevolutionChart;
/// Evaluate with [`Curve3::point_at`] to preserve a selected source parameter.
///
pub use geometry::Curve3;
/// Use [`Curve3::kind`] to select an available native inspection view.
///
pub use geometry::Curve3Kind;
/// Returned by [`Curve3::intersect_curve`] on a complete intersection.
///
pub use geometry::CurveCurveIntersection;
/// Use [`CurveCurveOverlap::second_parameter`] to locate a matching split on the other curve.
///
pub use geometry::CurveCurveOverlap;
/// Each visit in [`CurveCurveIntersection::Points`] refers to both input charts.
///
pub use geometry::CurveCurvePoint;
/// Use [`Curve3::parameters_of`] to recover all visits to a given point.
///
pub use geometry::CurveParameterLocation;
/// Access isolated contacts and coincident ranges separately on the finite curve.
///
pub use geometry::CurveSurfaceComponents;
/// Inspect a root’s first-order behavior without assuming an exact multiplicity.
///
pub use geometry::CurveSurfaceContactKind;
/// Use [`Surface::intersect_curve`] to locate finite curve contacts on a surface carrier.
///
pub use geometry::CurveSurfaceIntersection;
/// Read the parameter and contact kind at a single isolated incidence.
///
pub use geometry::CurveSurfacePoint;
/// Inspect a native cylinder with [`Surface::cylindrical_geometry`].
///
pub use geometry::CylinderGeometry;
/// Returned by [`Curve3::point_at`] and [`Surface::point_at`].
///
pub use geometry::GeometricPoint3;
/// Choose [`Curve3::derivative_at`] for a specified order or
/// [`Curve3::tangent_direction_at`] for direction alone.
///
pub use geometry::GeometricVector3;
/// Use [`MaterializedSurfacePcurve::spatial_parameter_at`] to return to the intersection chart.
///
pub use geometry::MaterializedSurfacePcurve;
/// Inspect the authored spline through [`Curve3::nurbs_geometry`].
///
pub use geometry::NurbsCurveGeometry;
/// Use [`ParameterRange`] for trims whose endpoints lack scalar views.
///
pub use geometry::ParameterDomain;
/// Use [`Pcurve::point_at`] to query an edge use in the face’s own chart.
///
pub use geometry::Pcurve;
/// Inspect the lift with [`Curve3::planar_geometry`].
///
pub use geometry::PlanarCurveGeometry;
/// Available through [`Curve3::rational_bezier_geometry`] on a native rational span.
///
pub use geometry::RationalBezierCurveGeometry;
/// Inspect an orbit through [`Curve3::rotation_geometry`].
///
pub use geometry::RotationCurveGeometry;
/// Use [`Surface::domain`] for carrier limits. A face can further trim that domain.
///
pub use geometry::Surface;
/// Distinguish a finite enclosure from an unbounded carrier with [`Surface::bounds`].
///
pub use geometry::SurfaceBounds;
/// Inspect each parameter axis separately, including periodicity.
///
pub use geometry::SurfaceDomain;
/// Read the individual spatial and chart records of a mixed surface intersection.
///
pub use geometry::SurfaceIntersectionComponents;
/// Check each operand’s chart availability before using a finite branch for trimming.
///
pub use geometry::SurfaceIntersectionCurve;
/// The direction spans the entire real parameter axis.
///
pub use geometry::SurfaceIntersectionLine;
/// Select which input chart to query on an intersection branch.
///
pub use geometry::SurfaceIntersectionOperand;
/// Evaluate one operand’s affine chart at the shared spatial ray parameter.
///
pub use geometry::SurfaceIntersectionParameterRay;
/// Use [`SurfaceIntersectionPcurve::materialize`] when the consumer needs an explicit UV curve.
///
pub use geometry::SurfaceIntersectionPcurve;
/// Respect the inclusive lower bound even if the stored anchor is outside the ray.
///
pub use geometry::SurfaceIntersectionRay;
/// Choose the varying coordinate in [`Surface::iso_curve`].
///
pub use geometry::SurfaceIsoAxis;
/// Identify the retained carrier through [`Surface::kind`].
///
pub use geometry::SurfaceKind;
/// Read the bounds or periodic chart of one coordinate of [`SurfaceDomain`].
///
pub use geometry::SurfaceParameterDomain;
/// Use the two parameter derivatives to examine the local tangent plane at a regular point.
///
pub use geometry::SurfacePartials;
/// Check [`SurfacePcurveCorrespondence::affine_coefficients`] before assuming an affine parameter change.
///
pub use geometry::SurfacePcurveCorrespondence;
/// Use [`Surface::intersect_surface`] for the full carrier relation before applying face trims.
///
pub use geometry::SurfaceSurfaceIntersection;
/// Inspect a surface lift through [`Curve3::tensor_geometry`].
///
pub use geometry::TensorCurveGeometry;
/// Inspect the two radii through [`Surface::toroidal_geometry`].
///
pub use geometry::TorusGeometry;
/// Inspect a retained straight sweep with [`Curve3::translation_geometry`].
///
pub use geometry::TranslationCurveGeometry;
/// Use coordinate bounds for conservative spatial rejection.
///
pub use hyperlattice::Aabb;
/// Supply exact transform coefficients to model operations.
///
pub use hyperlattice::Matrix4;
/// Specify a profile vertex or a pair of surface parameters.
///
pub use hyperlattice::Point2;
/// Specify represented spatial coordinates, including construction vertices.
///
pub use hyperlattice::Point3;
/// Use the authoritative scalar for represented coordinates and parameters.
///
pub use hyperlattice::Real;
/// Express displacements in a planar frame.
///
pub use hyperlattice::Vector2;
/// Define spatial directions, including surface axes and extrusion vectors.
///
pub use hyperlattice::Vector3;
/// Inspect the refused work request and its limit.
///
pub use hypersolve::work_budget::BudgetExceeded;
/// Read both the outcome and charged work of a budgeted operation.
///
pub use hypersolve::work_budget::BudgetOutcome;
/// Limit solver refinements and promotions independently of total memory.
///
pub use hypersolve::work_budget::WorkBudget;
/// Identify the resource associated with a refusal.
///
pub use hypersolve::work_budget::WorkKind;
/// Read admitted solver work including nested calls.
///
pub use hypersolve::work_budget::WorkUsage;
/// Use [`Parameter::compare`] to order represented and selected values in the same chart.
///
pub use parameter::Parameter;
/// Use [`ParameterRange::contains`] for inclusive membership in an exact trim.
///
pub use parameter::ParameterRange;
/// Read the reported admission limit from [`PersistenceError::ResourceLimit`].
///
pub use persistence::ArchiveLimitExceeded;
/// Pass explicit input allowances to [`RawModel::from_json`].
///
pub use persistence::ArchiveLimits;
/// Identify the unit of a reported archive limit and its observed value.
///
pub use persistence::ArchiveResource;
/// Hold untrusted native records until full model validation.
pub(crate) use persistence::ImportedModel;
/// Inspect the cause of a failed native encoding, admission or validation.
///
pub use persistence::PersistenceError;
/// Inspect a failed topology or geometry invariant during model admission.
///
pub use topology::BuildError;
/// Relate a wire traversal to its stored edge.
///
pub use topology::Direction;
/// Handle failure of a staged model revision.
///
pub use topology::EditError;
/// Locate a mismatch at the start or end of a trim.
///
pub use topology::Endpoint;
/// Interpret the arena family named by a diagnostic.
///
pub use topology::EntityKind;
/// Detect an entity borrowed from an incompatible revision or builder.
///
pub use topology::GeometryReferenceError;
/// Inspect arena sizes without exposing mutable storage.
///
pub use topology::ModelCounts;
/// Relate a face to its support when interpreting material sides.
///
pub use topology::Orientation;
/// Map a pcurve parameter to the spatial edge during construction and replay.
///
pub use topology::ParameterCorrespondence;
/// Inspect failed classifications and unsupported measurements.
///
pub use topology::QueryError;
/// Distinguish boundary membership from strict interior and exterior.
///
pub use topology::SolidPointLocation;
/// Handle a failed split or partition without publishing a partial edit.
///
pub use topology::TopologyEditError;
/// Inspect the blockers collected before a model could be published.
///
pub use topology::ValidationReport;
// Arena positions are diagnostic labels only; public operations take bound references.
/// Track an individual bridge trace within a boundary cycle.
pub(crate) use topology::ArenaBoundaryBridgeCurveSplit;
/// Keep the descendant wires of a split across boundary components.
pub(crate) use topology::ArenaBoundaryBridgeFaceSplit;
/// Retain the topology created by a closed cut on a surface.
pub(crate) use topology::ArenaClosedSurfaceCurveFaceSplit;
/// Associate a planar curve cut with its resulting face split.
pub(crate) use topology::ArenaCurveFaceSplit;
/// Record both parts of a subdivided edge in the edited arena.
pub(crate) use topology::ArenaEdgeSplit;
/// Stage replacements until the candidate revision validates.
pub(crate) use topology::ArenaEdit;
/// Associate a source face with deterministic trace edits and descendants.
pub(crate) use topology::ArenaFacePartition;
/// Track descendants of a planar cut before binding them to a model.
pub(crate) use topology::ArenaFaceSplit;
/// Connect one input trace to its arranged segments and edit snapshots.
pub(crate) use topology::ArenaFaceTracePartition;
/// Retain immutable topology behind the public revision handle.
pub(crate) use topology::ArenaModel;
/// Validate staged records before creating the immutable arena.
pub(crate) use topology::ArenaModelBuilder;
/// Track the edges of an open chain applied as one split.
pub(crate) use topology::ArenaSurfaceCurveChainFaceSplit;
/// Distinguish the supported topology edits induced by surface traces.
pub(crate) use topology::ArenaSurfaceCurveFaceSplit;
/// Track the closed chain applied as one loop split.
pub(crate) use topology::ArenaSurfaceCurveLoopFaceSplit;
/// Read a revision-local spatial-curve position in diagnostics.
///
pub use topology::Curve3Id;
/// Connect two vertices through a restricted spatial curve.
pub(crate) use topology::Edge;
/// Read a revision-local edge position in diagnostics.
///
pub use topology::EdgeId;
/// Attach an oriented edge to a wire with its surface correspondence.
pub(crate) use topology::EdgeUse;
/// Read a revision-local edge-use position in diagnostics.
///
pub use topology::EdgeUseId;
/// Store a surface orientation and whole or trimmed boundary.
pub(crate) use topology::Face;
/// Read a revision-local face position in diagnostics.
///
pub use topology::FaceId;
/// Read a revision-local pcurve position in diagnostics.
///
pub use topology::PcurveId;
/// Read a revision-local shell position in diagnostics.
///
pub use topology::ShellId;
/// Associate a material shell with its cavity shells.
pub(crate) use topology::Solid;
/// Read a revision-local solid position in diagnostics.
///
pub use topology::SolidId;
/// Read a revision-local surface position in diagnostics.
///
pub use topology::SurfaceId;
/// Read a revision-local vertex position in diagnostics.
///
pub use topology::VertexId;
/// Read a revision-local wire position in diagnostics.
///
pub use topology::WireId;

mod ownership;
/// Use selected solids as a regularized union, including the empty selection.
///
pub use ownership::BodySet;
/// Trace one cut through the cycle that connects distinct face boundaries.
///
pub use ownership::BoundaryBridgeCurveSplitRef;
/// Inspect both faces produced by a cycle of cuts between boundary components.
///
pub use ownership::BoundaryBridgeFaceSplitRef;
/// Recover how boundary edges cover a selected surface intersection.
///
pub use ownership::BoundarySurfaceTraceRef;
/// Pair one interval of a boundary edge with its interval on the trace.
///
pub use ownership::BoundaryTraceOverlapRef;
/// Inspect the seam and two halves of a closed cut with the faces they separate.
///
pub use ownership::ClosedSurfaceCurveFaceSplitRef;
/// Select the spatial curve to restrict for an edge.
///
pub use ownership::Curve3Key;
/// Borrow a spatial curve from the revision containing its edges.
///
pub use ownership::Curve3Ref;
/// Retain the model after attaching an open spatial line to a planar face.
///
pub use ownership::CurveFaceSplit;
/// Locate the endpoint attachments and face split for an open planar cut.
///
pub use ownership::CurveFaceSplitRef;
/// Refer to a staged edge independently of the direction of any use.
///
pub use ownership::EdgeKey;
/// Follow the canonical endpoints, restricted curve and occurrences of an edge.
///
pub use ownership::EdgeRef;
/// Keep the revision produced by subdividing an edge and all its uses.
///
pub use ownership::EdgeSplit;
/// Find the new vertex and the successor edges in a subdivision.
///
pub use ownership::EdgeSplitRef;
/// Place an oriented occurrence of an edge in a staged wire.
///
pub use ownership::EdgeUseKey;
/// Relate a directed edge occurrence to its wire, pcurve and parameter correspondence.
///
pub use ownership::EdgeUseRef;
/// Stage replacements against the source revision and validate their combined effect on
/// commit.
///
pub use ownership::Edit;
/// Reference a staged face when assembling a shell.
///
pub use ownership::FaceKey;
/// Retain the partitioned model together with the history of its cutting traces.
///
pub use ownership::FacePartition;
/// Follow one source face to the final faces of a partition.
///
pub use ownership::FacePartitionRef;
/// Inspect a face’s oriented surface and its whole or trimmed domain.
///
pub use ownership::FaceRef;
/// Keep the model resulting from a chord cut across a trimmed planar face.
///
pub use ownership::FaceSplit;
/// Inspect the two opposite uses of the chord shared by the resulting faces.
///
pub use ownership::FaceSplitRef;
/// Relate an input trace to its arranged pieces and the edits or overlaps they induced.
///
pub use ownership::FaceTracePartitionRef;
/// Query validated topology and its exact geometry in one immutable revision.
///
pub use ownership::Model;
/// Stage geometry and incidence under one key scope and validate them together at publication.
///
pub use ownership::ModelBuilder;
/// Select a curve in surface coordinates for a staged edge use.
///
pub use ownership::PcurveKey;
/// Borrow a curve in the parameter chart of a surface.
///
pub use ownership::PcurveRef;
/// Decode an archive under input limits and validate it separately before modeling.
///
pub use ownership::RawModel;
/// Select surface faces without requiring them to enclose a volume.
///
pub use ownership::SheetSet;
/// Distinguish the staged shells bounding a solid and its voids.
///
pub use ownership::ShellKey;
/// Iterate over the faces of a shell and look up its solid when present.
///
pub use ownership::ShellRef;
/// Resolve a staged solid in the revision published by its builder.
///
pub use ownership::SolidKey;
/// Inspect outer and cavity shells, query volume or classify a point against one solid.
///
pub use ownership::SolidRef;
/// Retain the model cut by an open chain of intersection curves.
///
pub use ownership::SurfaceCurveChainFaceSplit;
/// Follow a cut made with a spatial intersection and its pcurve on the selected surface.
///
pub use ownership::SurfaceCurveFaceSplit;
/// Inspect one trace edit on its own or as part of a grouped surface cut.
///
pub use ownership::SurfaceCurveFaceSplitRef;
/// Retain the revision produced by cutting a face along a closed chain of surface curves.
///
pub use ownership::SurfaceCurveLoopFaceSplit;
/// Identify the carrier surface when staging a face.
///
pub use ownership::SurfaceKey;
/// Access a surface in its owning model independently of any face trim.
///
pub use ownership::SurfaceRef;
/// Identify a staged vertex when constructing incident edges.
///
pub use ownership::VertexKey;
/// Read a vertex point and iterate over its distinct incident edges.
///
pub use ownership::VertexRef;
/// Select a staged boundary cycle for a face.
///
pub use ownership::WireKey;
/// Traverse the ordered edge uses of a face boundary.
///
pub use ownership::WireRef;
/// Combine validated selections or inspect the intermediate face graph.
pub use ownership::boolean;
/// Read one classified fragment and its witness in the edited model.
///
pub use ownership::boolean::ClassifiedFaceRef;
/// Retain two source faces and the evidence from an individual query.
///
pub use ownership::boolean::FacePairIntersection;
/// Borrow one candidate relation while inspecting a solid graph.
///
pub use ownership::boolean::FacePairIntersectionRef;
/// Inspect partition history and fragment actions for one operand.
///
pub use ownership::boolean::FaceSelection;
/// Access the original and edited revisions of a partition.
///
pub use ownership::boolean::PartitionedModel;
/// Inspect candidate counts and retained relations before stitching.
///
pub use ownership::boolean::SolidIntersectionGraph;
/// Transfer a supported coplanar boundary to a contained face.
///
pub use ownership::boolean::partition_contained_face_by_plane_region;
/// Construct validated geometry from exact profiles, primitives and patches.
pub use ownership::builder;
#[cfg(feature = "tessellation")]
/// Derive display geometry while retaining the exact model separately.
pub use ownership::tessellation;

/// Handle a failed Boolean operation or intermediate graph edit.
///
pub use boolean_kernel::BooleanError;
/// Choose the material rule for graph selection and stitching.
///
pub use boolean_kernel::BooleanOperation;
/// Inspect carrier intersection evidence before finite face clipping.
///
pub use boolean_kernel::FacePairRelation;
/// Distinguish retained contacts, unavailable charts and unresolved trims.
///
pub use boolean_kernel::FacePairTrim;
/// Read how a classified face contributes to the result shell.
///
pub use boolean_kernel::FaceSelectionAction;
