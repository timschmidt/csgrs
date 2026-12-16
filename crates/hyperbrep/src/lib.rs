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
pub const STRICT_PREDICATES: hyperlimit::PredicatePolicy = hyperlimit::PredicatePolicy::STRICT;

/// Explicit finite-refinement policy for test oracles that compare independently
/// constructed representations of the same mathematical value.
#[cfg(test)]
pub(crate) const TEST_ORACLE_PREDICATES: hyperlimit::PredicatePolicy =
    hyperlimit::PredicatePolicy::APPROXIMATE_512;

pub(crate) use boolean_kernel::{
    ArenaBooleanResult, ArenaClassifiedFace, ArenaFacePairIntersection, ArenaFaceSelection,
    ArenaSolidIntersectionGraph,
};
pub use construction::{ConstructionError, LoftSection, RationalBezierSweepFrame, TensorPatch};
pub use context::OperationContext;
pub use error::{GeometryError, GeometryResult, NonConicalGeneratorReason};
// Grouping these exports repeats the inlined documentation of nested types in Rustdoc.
/// Inspect a retained transform with [`Curve3::affine_geometry`].
pub use geometry::AffineCurveGeometry;
/// Use with [`GeometricPoint3::compare_coordinate`] or [`GeometricVector3::coordinate_sign`].
pub use geometry::Axis;
/// Available through [`Curve3::circular_geometry`] on native circular arcs.
pub use geometry::CircularArcGeometry;
/// Choose the side of the apex using [`ConicalRevolution::branch_at`].
pub use geometry::ConeBranch;
/// Inspect a native cone with [`Surface::conical_geometry`].
pub use geometry::ConeGeometry;
/// Use [`ConicalRevolution::from_line`] to check the generator against the revolution axis.
pub use geometry::ConicalRevolution;
/// Construct one branch with [`ConicalRevolution::chart`].
pub use geometry::ConicalRevolutionChart;
/// Evaluate with [`Curve3::point_at`] to preserve a selected source parameter.
pub use geometry::Curve3;
/// Use [`Curve3::kind`] to select an available native inspection view.
pub use geometry::Curve3Kind;
/// Returned by [`Curve3::intersect_curve`] on a complete intersection.
pub use geometry::CurveCurveIntersection;
/// Use [`CurveCurveOverlap::second_parameter`] to locate a matching split on the other curve.
pub use geometry::CurveCurveOverlap;
/// Each visit in [`CurveCurveIntersection::Points`] refers to both input charts.
pub use geometry::CurveCurvePoint;
/// Use [`Curve3::parameters_of`] to recover all visits to a given point.
pub use geometry::CurveParameterLocation;
/// Access isolated contacts and coincident ranges separately on the finite curve.
pub use geometry::CurveSurfaceComponents;
/// Inspect a root’s first-order behavior without assuming an exact multiplicity.
pub use geometry::CurveSurfaceContactKind;
/// Use [`Surface::intersect_curve`] to locate finite curve contacts on a surface carrier.
pub use geometry::CurveSurfaceIntersection;
/// Read the parameter and contact kind at a single isolated incidence.
pub use geometry::CurveSurfacePoint;
/// Inspect a native cylinder with [`Surface::cylindrical_geometry`].
pub use geometry::CylinderGeometry;
/// Returned by [`Curve3::point_at`] and [`Surface::point_at`].
pub use geometry::GeometricPoint3;
/// Choose [`Curve3::derivative_at`] for a specified order or
/// [`Curve3::tangent_direction_at`] for direction alone.
pub use geometry::GeometricVector3;
/// Use [`MaterializedSurfacePcurve::spatial_parameter_at`] to return to the intersection chart.
pub use geometry::MaterializedSurfacePcurve;
/// Inspect the authored spline through [`Curve3::nurbs_geometry`].
pub use geometry::NurbsCurveGeometry;
/// Use [`ParameterRange`] for trims whose endpoints lack scalar views.
pub use geometry::ParameterDomain;
/// Use [`Pcurve::point_at`] to query an edge use in the face’s own chart.
pub use geometry::Pcurve;
/// Inspect the lift with [`Curve3::planar_geometry`].
pub use geometry::PlanarCurveGeometry;
/// Available through [`Curve3::rational_bezier_geometry`] on a native rational span.
pub use geometry::RationalBezierCurveGeometry;
/// Inspect an orbit through [`Curve3::rotation_geometry`].
pub use geometry::RotationCurveGeometry;
/// Use [`Surface::domain`] for carrier limits. A face can further trim that domain.
pub use geometry::Surface;
/// Distinguish a finite enclosure from an unbounded carrier with [`Surface::bounds`].
pub use geometry::SurfaceBounds;
/// Inspect each parameter axis separately, including periodicity.
pub use geometry::SurfaceDomain;
/// Read the individual spatial and chart records of a mixed surface intersection.
pub use geometry::SurfaceIntersectionComponents;
/// Check each operand’s chart availability before using a finite branch for trimming.
pub use geometry::SurfaceIntersectionCurve;
/// The direction spans the entire real parameter axis.
pub use geometry::SurfaceIntersectionLine;
/// Select which input chart to query on an intersection branch.
pub use geometry::SurfaceIntersectionOperand;
/// Evaluate one operand’s affine chart at the shared spatial ray parameter.
pub use geometry::SurfaceIntersectionParameterRay;
/// Use [`SurfaceIntersectionPcurve::materialize`] when the consumer needs an explicit UV curve.
pub use geometry::SurfaceIntersectionPcurve;
/// Respect the inclusive lower bound even if the stored anchor is outside the ray.
pub use geometry::SurfaceIntersectionRay;
/// Choose the varying coordinate in [`Surface::iso_curve`].
pub use geometry::SurfaceIsoAxis;
/// Identify the retained carrier through [`Surface::kind`].
pub use geometry::SurfaceKind;
/// Read the bounds or periodic chart of one coordinate of [`SurfaceDomain`].
pub use geometry::SurfaceParameterDomain;
/// Use the two parameter derivatives to examine the local tangent plane at a regular point.
pub use geometry::SurfacePartials;
/// Check [`SurfacePcurveCorrespondence::affine_coefficients`] before assuming an affine parameter change.
pub use geometry::SurfacePcurveCorrespondence;
/// Use [`Surface::intersect_surface`] for the full carrier relation before applying face trims.
pub use geometry::SurfaceSurfaceIntersection;
/// Inspect a surface lift through [`Curve3::tensor_geometry`].
pub use geometry::TensorCurveGeometry;
/// Inspect the two radii through [`Surface::toroidal_geometry`].
pub use geometry::TorusGeometry;
/// Inspect a retained straight sweep with [`Curve3::translation_geometry`].
pub use geometry::TranslationCurveGeometry;
pub use hyperlattice::{Aabb, Matrix4, Point2, Point3, Real, Vector2, Vector3};
pub use hypersolve::work_budget::{BudgetExceeded, BudgetOutcome, WorkBudget, WorkKind, WorkUsage};
/// Use [`Parameter::compare`] to order represented and selected values in the same chart.
pub use parameter::Parameter;
/// Use [`ParameterRange::contains`] for inclusive membership in an exact trim.
pub use parameter::ParameterRange;
/// Read the reported admission limit from [`PersistenceError::ResourceLimit`].
pub use persistence::ArchiveLimitExceeded;
/// Pass explicit input allowances to [`RawModel::from_json`].
pub use persistence::ArchiveLimits;
/// Identify the unit of a reported archive limit and its observed value.
pub use persistence::ArchiveResource;
/// Hold untrusted native records until full model validation.
pub(crate) use persistence::ImportedModel;
/// Inspect the cause of a failed native encoding, admission or validation.
pub use persistence::PersistenceError;
pub use topology::{
    BuildError, Direction, EditError, Endpoint, EntityKind, GeometryReferenceError, ModelCounts,
    Orientation, ParameterCorrespondence, QueryError, SolidPointLocation, TopologyEditError,
    ValidationReport,
};
// Arena positions are diagnostic labels only; public operations take bound references.
pub(crate) use topology::{
    ArenaBoundaryBridgeCurveSplit, ArenaBoundaryBridgeFaceSplit, ArenaClosedSurfaceCurveFaceSplit,
    ArenaCurveFaceSplit, ArenaEdgeSplit, ArenaEdit, ArenaFacePartition, ArenaFaceSplit,
    ArenaFaceTracePartition, ArenaModel, ArenaModelBuilder, ArenaSurfaceCurveChainFaceSplit,
    ArenaSurfaceCurveFaceSplit, ArenaSurfaceCurveLoopFaceSplit, Edge, EdgeUse, Face, Solid,
};
pub use topology::{
    Curve3Id, EdgeId, EdgeUseId, FaceId, PcurveId, ShellId, SolidId, SurfaceId, VertexId, WireId,
};

mod ownership;
pub use ownership::boolean::{
    ClassifiedFaceRef, FacePairIntersection, FacePairIntersectionRef, FaceSelection,
    PartitionedModel, SolidIntersectionGraph, partition_contained_face_by_plane_region,
};
#[cfg(feature = "tessellation")]
pub use ownership::tessellation;
pub use ownership::*;
pub use ownership::{boolean, builder};

pub use boolean_kernel::{
    BooleanError, BooleanOperation, FacePairRelation, FacePairTrim, FaceSelectionAction,
};
