//! Exact-aware physical carriers for the Hyper ecosystem.
//!
//! `hyperphysics` owns physical interpretation: materials, bodies, fixtures,
//! and mass-property reports. Geometry and scalar truth remain in the lower
//! crates. This crate therefore uses [`hyperreal::Real`] and
//! [`hyperlattice::Vector3`] directly and keeps primitive floats out of the
//! core API.
//!
//! Runtime engines may use lossy proposal data, but physical properties derived
//! from authored geometry retain exact object facts and return explicit
//! uncertainty or errors instead of silently accepting tolerance-based topology.

pub mod body;
pub mod contact;
#[cfg(feature = "certified-flow")]
pub mod dynamics;
pub mod em;
pub mod error;
pub mod fluid;
pub mod gjk;
pub mod integration;
pub mod mass;
pub mod material;
pub mod optics;
mod parameter;
pub mod photochemistry;
pub mod property;
pub mod residual;
pub mod shape;
pub mod thermal;

/// Preserves a nonempty identifier for a physical body.
///
pub use body::BodyId;
/// Distinguishes static, kinematic and dynamic bodies.
///
pub use body::BodyKind;
/// Groups fixtures under a body identity and motion category.
///
pub use body::ExactBody3;
/// Associates a shape and uniform material with one fixture ID.
///
pub use body::ExactFixture3;
/// Retains a nonempty name for a shape and material attachment.
///
pub use body::FixtureId;
/// Classifies closed boxes and reports opposing face translations when they meet.
///
pub use contact::AabbContactReport3;
/// Distinguishes separation, touching, intersection and unresolved contact.
///
pub use contact::ContactClassification;
/// Associates a source with friction and restitution coefficients.
///
pub use contact::ContactMaterial;
/// Selects an electromagnetic boundary rule, including custom rules.
///
pub use em::BoundaryConditionKind;
/// Records a named boundary condition, optional value and normal, and evidence status.
///
pub use em::ElectromagneticBoundaryCondition3;
/// Groups a bounded material region with a solver regime and boundary conditions.
///
pub use em::ElectromagneticFieldRegion3;
/// Holds isotropic permittivity, permeability and conductivity with their qualification.
///
pub use em::ElectromagneticMaterial;
/// Identifies the field model or solver family requested for a region.
///
pub use em::ElectromagneticRegime;
/// Qualifies field data or a material response by certainty and loss.
///
pub use em::ElectromagneticReportStatus;
/// Classifies the role of a region in an electromagnetic model.
///
pub use em::FieldRegionKind;
/// Records displacement and conduction current density with the material qualification.
///
pub use em::LinearIsotropicElectricReport3;
/// Preserves domain failures, unresolved predicates and underlying calculation errors.
///
pub use error::PhysicsError;
/// Returns a physics value or the diagnostic that prevented its construction.
///
pub use error::PhysicsResult;
/// Associates a bounded flow boundary with optional normal and velocity data.
///
pub use fluid::FluidBoundary3;
/// Names the wall, flow or free-surface condition assigned to a boundary.
///
pub use fluid::FluidBoundaryKind;
/// Totals mass and momentum for a single particle snapshot.
///
#[expect(deprecated, reason = "preserve the legacy root alias during migration")]
pub use fluid::FluidConservationReport3;
/// Collects a material, solver choice, particles and boundaries for a fluid setup.
///
pub use fluid::FluidFixture3;
/// Records rest density and viscosity with source and evidence status.
///
pub use fluid::FluidMaterial;
/// Stores position, velocity, mass and smoothing length for one named particle.
///
pub use fluid::FluidParticle3;
/// Sums mass and momentum over the records of a single particle fixture.
///
pub use fluid::FluidParticleTotals3;
/// Names a particle method or adapter for a proposed fluid computation.
///
pub use fluid::FluidPolicy;
/// Qualifies the supplied fluid data or a calculation on those data.
///
pub use fluid::FluidReportStatus;
/// Requires a point attaining the directional maximum on a convex set or a typed failure.
///
pub use gjk::ExactSupportMap3;
/// Distinguishes contact or intersection from separation and unresolved convex queries.
///
pub use gjk::GjkClassification3;
/// Limits simplex projections and sets the binary refinement floor for GJK decisions.
///
pub use gjk::GjkConfig3;
/// Retains termination evidence and any certified closest points and separation.
///
pub use gjk::GjkQueryReport3;
/// Pairs extremal points on two convex sets with their Minkowski difference.
///
pub use gjk::GjkSupportPoint3;
/// Identifies a geometric proof, undecided predicate or solver, or iteration limit.
///
pub use gjk::GjkTermination3;
/// Query convex contact and distance with a default limit of 32 simplex projections.
///
pub use gjk::gjk_query_3d;
/// Query convex support maps with explicit limits and retain evidence on unresolved exits.
///
pub use gjk::gjk_query_3d_with_config;
/// Three exact Cartesian components shared by geometry and physical quantities.
///
pub use hyperlattice::Vector3;
/// Scalar used for physical quantities and certified comparisons.
///
pub use hyperreal::Real;
/// Names a physical interaction to include in a coupled integration proposal.
///
pub use integration::CouplingPolicy;
/// Qualifies a diagnostic as exact, certified, bounded but unresolved, or lossy.
///
pub use integration::DiagnosticStatus;
/// Keeps force contributions in insertion order and sums their vectors on request.
///
pub use integration::ForceAccumulator3;
/// Associates a force vector with its source label.
///
pub use integration::ForceContribution3;
/// Identifies the proposed stepping scheme or adapter, including the historical Euler label.
///
pub use integration::IntegrationPolicy;
/// Records a velocity-first Euler update with initial state, force and proposed diagnostics.
///
pub use integration::StepReplayReport3;
/// Carries momentum and kinetic energy with the status of their computation.
///
pub use integration::SystemDiagnostics3;
/// Preserves construction evidence, facet count and the original volume orientation.
///
pub use mass::MassPropertyCertificate3;
/// Reports volume, mass, centroid and both inertia tensors at uniform density.
///
pub use mass::MassPropertyReport3;
/// Stores the six independent inertia entries with signed off-diagonal products.
///
pub use mass::SymmetricInertia3;
/// Integrate a native triangle mesh at positive density assuming closure and coherent winding.
///
pub use mass::triangle_mesh_uniform_density_mass_properties;
/// Couples an identity and display name to a proved positive uniform density.
///
pub use material::ExactMaterial;
/// Identifies a material by its nonempty source spelling.
///
pub use material::MaterialId;
/// Retains optical depth and evaluates exponential transmittance on request.
///
pub use optics::BeerLambertSlabReport;
/// Reports squared reflectance amplitude and complementary transmission at normal incidence.
///
pub use optics::FresnelNormalReport;
/// Defines an oriented plane between two media for ray classification.
///
pub use optics::OpticalInterface3;
/// Stores the source, refractive index and absorption coefficient of a medium.
///
pub use optics::OpticalMedium;
/// Supplies an origin and direction for a planar interface query.
///
pub use optics::OpticalRay3;
/// Records the qualification of an optical calculation.
///
pub use optics::OpticalReportStatus;
/// Distinguishes an interface origin, approach, recession and parallel travel.
///
pub use optics::RayInterfaceClassification;
/// Records the refractive index ratio and zero sine invariant at normal incidence.
///
pub use optics::SnellNormalReport;
/// Reports layer clearance and retains the margin when its sign was decided.
///
pub use photochemistry::CureDecision;
/// Distinguishes reaching the layer thickness from falling short or unresolved order.
///
pub use photochemistry::CureStatus;
/// Records four diffusion numbers for one time step and grid spacing without advancing state.
///
pub use photochemistry::DiffusiveCourantReport;
/// Identifies the exposure process carried as metadata in working curve replay.
///
pub use photochemistry::ExposureMode;
/// Groups the absorber, initiator, oxygen and inhibitor concentrations.
///
pub use photochemistry::PhotochemicalConcentrations;
/// Identifies working curve replay or an external photochemistry calculation.
///
pub use photochemistry::PhotochemicalPolicy;
/// Records species levels, conversion, radical concentration and other reaction state.
///
pub use photochemistry::ReactionDiffusionState;
/// Supplies four diffusion coefficients for the species in a reaction model.
///
pub use photochemistry::ReactionDiffusionTransport;
/// Supplies exposure, threshold and length scales for the Jacobs depth calculation.
///
pub use photochemistry::VatPhotopolymerWorkingCurve;
/// Retains the setup, exposure ratio, predicted cure depth and layer decision.
///
pub use photochemistry::WorkingCurveReport;
/// Reports isotropic shear modulus with the measurement scope, sources and assumed law.
///
pub use property::ElasticDerivationReport;
/// Marks a proposed external value as temporary, scheduled for replacement or lossy.
///
pub use property::ExternalReplacementStatus;
/// Attaches a property claim to a measurement scope and source.
///
pub use property::MaterialAssertion;
/// Resolves claims by property kind and derives shear modulus from compatible exact scalars.
///
pub use property::MaterialPropertyGraph;
/// Identifies the physical quantity being queried across material assertions.
///
pub use property::MaterialPropertyKind;
/// Measurement unit, state and condition attached to a resolved material value.
///
pub use property::MaterialPropertyScope;
/// Distinguishes phases, cure states and source-defined conditions of a material.
///
pub use property::MaterialState;
/// Names a connection point and the physical domain that owns it.
///
pub use property::PhysicalPort;
/// Carries a stated certification status and supporting evidence as text.
///
pub use property::PhysicsCertificationReport;
/// Distinguishes resolved values, incompatible scopes, conflicts, proposals and missing proof.
///
pub use property::PropertyResolutionStatus;
/// Associates three rows of property components with a unit and source.
///
pub use property::PropertyTensor;
/// Represents a scalar, closed interval, explicit unknown or external proposal.
///
pub use property::PropertyValue;
/// Retains the resolution status, any value and scope, and all matching sources.
///
pub use property::ResolvedPropertyReport;
/// Identifies the authority and locator for a claim with an optional freshness label.
///
pub use property::SourceSpec;
/// Evaluates active constraints at current values and reports structural sign availability.
///
pub use residual::HypersolveResidualReplayReport;
/// Keeps one normalized exact residual separate from optional dense solver estimates.
///
pub use residual::HypersolveResidualRow;
/// Uses inclusive Cartesian bounds that queries recheck before classifying or supporting.
///
pub use shape::AxisAlignedBox3;
/// Describes interior, boundary, exterior or unknown membership in a closed box.
///
pub use shape::BoxPointClassification;
/// Stores a nonempty triangle list whose closure and orientation the caller supplies.
///
pub use shape::ClosedTriangleMesh3;
/// Selects a facet mesh or an axis-aligned box for a physics fixture.
///
pub use shape::PhysicsShape3;
/// Defines an oriented plane through a point using a normal that queries require to be nonzero.
///
pub use shape::Plane3;
/// Records the sign of a point relative to an oriented plane.
///
pub use shape::PlanePointClassification;
/// Reports the side and signed plane numerator without normalizing the normal.
///
pub use shape::PlanePointReport3;
/// Supplies the origin and direction used to parameterize a half-line.
///
pub use shape::Ray3;
/// Distinguishes an on-plane origin, forward or backward crossing, and parallelism.
///
pub use shape::RayPlaneClassification;
/// Reports the plane numerators, classification and any signed intersection parameter.
///
pub use shape::RayPlaneReport3;
/// Stores two ordered endpoints, allowing a segment to collapse to one point.
///
pub use shape::Segment3;
/// Locates a segment by its endpoint sides, including contact and coplanarity.
///
pub use shape::SegmentPlaneClassification;
/// Retains both signed plane numerators with the certified segment relation.
///
pub use shape::SegmentPlaneReport3;
/// Summarizes shape family capabilities used to dispatch geometry queries.
///
pub use shape::ShapeClassificationReport3;
/// Associates a direction and maximizer with an explicit zero-direction flag.
///
pub use shape::SupportMapReport3;
/// Preserves ordered vertices for oriented point tests and facet integration.
///
pub use shape::Triangle3;
/// Distinguishes in-plane location, noncoplanarity and degenerate support.
///
pub use shape::TrianglePointClassification;
/// Returns the signed plane numerator and any certified edge signs in vertex order.
///
pub use shape::TrianglePointReport3;
/// Associates supplied heat flux with an optional normal and evidence status.
///
pub use thermal::HeatFluxBoundary3;
/// Carries a power contribution with its source and qualification.
///
pub use thermal::HeatSource3;
/// Replays one explicit Euler step with ambient conduction and an applied heat source.
///
pub use thermal::LumpedRcThermalStepReport;
/// Associates a temperature and heat capacity with one node.
///
pub use thermal::LumpedThermalNode;
/// Reports steady heat rate and total thermal resistance across a slab and contact.
///
pub use thermal::SteadySlabConductionReport;
/// Associates a temperature value with a source and evidence status.
///
pub use thermal::TemperatureField3;
/// Describes two contacting handles, their area and thermal resistance.
///
pub use thermal::ThermalContactPair3;
/// Retains a conductivity and its source for conduction calculations.
///
pub use thermal::ThermalMaterial;
/// Names a heat transfer model, update rule or external adapter.
///
pub use thermal::ThermalPolicy;
/// Connects a domain handle to a temperature record and optional heat source.
///
pub use thermal::ThermalPort3;
/// Distinguishes exact, certified, bounded unknown and lossy thermal data.
///
pub use thermal::ThermalReportStatus;
/// Updates a node temperature from its heat capacity, net heat rate and time step.
///
pub use thermal::TransientThermalStepReport;

/// Decision policy for physics paths requiring certified signs and orderings.
pub(crate) const STRICT_PREDICATE_POLICY: hyperlimit::PredicatePolicy =
    hyperlimit::PredicatePolicy::STRICT;
/// Native mesh validation and query context using the same certified-only policy.
pub(crate) const STRICT_MESH_CONTEXT: hypermesh::MeshContext =
    hypermesh::MeshContext::new(STRICT_PREDICATE_POLICY);

/// Compare under the strict policy, projecting an undecided predicate to `None`.
/// Consumers needing the stopping stage and refinement need must keep the native outcome.
pub(crate) fn strict_real_cmp(
    left: &hyperreal::Real,
    right: &hyperreal::Real,
) -> Option<std::cmp::Ordering> {
    hyperlimit::compare_reals(left, right, STRICT_PREDICATE_POLICY).value()
}
