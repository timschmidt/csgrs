//! Source-attributed part knowledge graph carriers.
//!
//! `hyperparts` owns cross-domain part knowledge: families, variants,
//! revisions, subparts, terminals, interfaces, compatibility relations,
//! tool/process capabilities, import reports, and query evidence. It does not
//! own downstream geometry, physics, circuit solving, routing, or fabrication
//! kernels; it indexes and hands off to those crates.
//!
//! Source data is retained as attributed facts, exact values, or explicit
//! unknowns. Missing catalog, EDA, or manufacturing fields are not guessed into
//! primitive floats or silent defaults.

pub mod assertion;
pub mod compatibility;
pub mod eda_intake;
pub mod electronics;
pub mod error;
pub mod geometry;
pub mod graph;
pub mod identity;
pub mod interface;
pub mod physics;
mod predicate;
pub mod process;
pub mod query;

/// Retains the source for a supplied value or an explicit unknown.
///
pub use assertion::Assertion;
/// Pairs a condition label with the value under which a claim applies.
///
pub use assertion::AssertionCondition;
/// Describes the origin, review or conflict status of a general claim.
///
pub use assertion::AssertionConfidence;
/// Distinguishes a recorded value from a source that left it unknown.
///
pub use assertion::AssertionStatus;
/// Carries an exact scalar or interval, text, a lossy description or an unknown.
///
pub use assertion::AssertionValue;
/// Associates a scheme and claimed value with a source and optional revision.
///
pub use assertion::ComplianceClaim;
/// Preserves a keyed fact with units, conditions, confidence and source history.
///
pub use assertion::GeneralPartAssertion;
/// Attaches a domain reference, lifecycle label or general claim to a variant.
///
pub use assertion::PartAssertion;
/// Separates supporting evidence, gaps and conflicting claims for review.
///
pub use assertion::PartKnowledgeReport;
/// Records product availability or a source-specific lifecycle designation.
///
pub use assertion::PartLifecycle;
/// Ties quantity and unit price claims to a supplier stock code and source.
///
pub use assertion::ProcurementOffer;
/// Identifies the authority and locator for an attributed record.
///
pub use assertion::SourceRef;
/// Stores a revision label and optional date text without parsing the date.
///
pub use assertion::SourceRevision;
/// Records the declared strength of a compatibility claim or a need for review.
///
pub use compatibility::CompatibilityClass;
/// Names the mapping, mating or process claim between two families.
///
pub use compatibility::CompatibilityKind;
/// Connects two family IDs with a compatibility claim and supporting facts.
///
pub use compatibility::CompatibilityRelation;
/// Classifies a terminal pair from recorded roles, polarity and applicable voltage limits.
///
pub use compatibility::ConnectionDecision;
/// Identifies the physical or process domain of a relationship.
///
pub use compatibility::InteractionKind;
/// Associates two handles with an interaction, compatibility assessment and evidence.
///
pub use compatibility::Relationship;
/// Names how one part or aspect relates to another, including custom relations.
///
pub use compatibility::RelationshipKind;
/// Supplies a net, optional geometry reference and optional grid text for route intake.
///
pub use eda_intake::AutorouterOutputRecord;
/// Groups a circuit item with its net names and numeric source fields.
///
pub use eda_intake::CircuitJsonSourceRecord;
/// Passes model identity, nets and parsed parameters to the circuit owner for evaluation.
///
pub use eda_intake::CircuitResidualFactHandoff;
/// Retains an accepted field path, exact value and optional unit label.
///
pub use eda_intake::CircuitResidualParameter;
/// Carries source readiness and unresolved evidence to the fabrication rule checker.
///
pub use eda_intake::DrcFabricationHandoff;
/// Collects the circuit, package, model and production records attributed to one variant.
///
pub use eda_intake::EdaAuthoringBundle;
/// Returns the graph, field audit and separate downstream records for readiness checks.
///
pub use eda_intake::EdaAuthoringImportResult;
/// Preserves the supplied numeric spelling and unit, including an omitted value.
///
pub use eda_intake::EdaExactField;
/// Records the source assessment of a fabrication output before downstream checks.
///
pub use eda_intake::EdaFabricationReadiness;
/// Pairs a footprint handle with its original parameter expression.
///
pub use eda_intake::EdaFootprintString;
/// Qualifies a downstream record independently of overall import status.
///
pub use eda_intake::EdaHandoffStatus;
/// Summarizes parsed facts, missing information and defects across the bundle.
///
pub use eda_intake::EdaIntakeStatus;
/// Declares how much geometric authority a referenced model carries.
///
pub use eda_intake::EdaModelStatus;
/// Describes a package handle, optional terminal count and list of pin declarations.
///
pub use eda_intake::EdaPackageMetadata;
/// Supplies the terminal key, role and optional voltage endpoint text for one pin.
///
pub use eda_intake::EdaPackagePin;
/// Describes the claimed fidelity or absence of a routed geometry reference.
///
pub use eda_intake::EdaRouteStatus;
/// Identifies a process artifact and carries its readiness claim and source notes.
///
pub use eda_intake::FabricationOutputRecord;
/// Identifies the model owner, format, declared fidelity and optional location and units.
///
pub use eda_intake::GeneratedModelReference;
/// Reports path geometry, any accepted positive grid spacing and remaining blockers.
///
pub use eda_intake::RouteGeometryHandoff;
/// Build a single-family graph and retain import defects alongside downstream handoffs.
///
pub use eda_intake::import_eda_authoring_bundle;
/// Records a limiting electrical value with units, conditions and evidence status.
///
pub use electronics::AbsoluteMaximumRating;
/// Associates a current claim with its operating conditions and qualification.
///
pub use electronics::CurrentLimit;
/// Groups internal port handles under a named connection and evidence status.
///
pub use electronics::DieNet;
/// Associates a die interface handle with its electrical function and qualification.
///
pub use electronics::DiePort;
/// Collects package, die, pin and operating claims with evidence and unresolved details.
///
pub use electronics::ElectricalCompatibilityReport;
/// Distinguishes exact, certified, conditional, unknown and conflicting electrical claims.
///
pub use electronics::ElectricalFactStatus;
/// Associates a package name and handle with its optional terminal count.
///
pub use electronics::ElectronicPackage;
/// Classifies the component family, allowing a source-defined category.
///
pub use electronics::ElectronicPart;
/// Names the terminals assigned to one electrical reference.
///
pub use electronics::GroundReference;
/// Preserves the declared connection role, including no-connect and differential labels.
///
pub use electronics::PinFunction;
/// Links a package terminal to an internal assertion with a stated evidence status.
///
pub use electronics::PinMap;
/// Describes one named terminal with its role and optional voltage and current limits.
///
pub use electronics::Pinout;
/// Groups supply rails and ground references with a shared qualification.
///
pub use electronics::PowerDomain;
/// Collects domain declarations and additional power requirements.
///
pub use electronics::PowerIntent;
/// Records a recommended operating value and the conditions attached to it.
///
pub use electronics::RecommendedOperatingCondition;
/// Associates two terminal IDs with a decision, supporting facts and unresolved details.
///
pub use electronics::SafeConnectionReport;
/// Associates a named voltage range with its supply terminals and status.
///
pub use electronics::SupplyRail;
/// Carries closed rail or rating bounds with strict order and overlap checks.
///
pub use electronics::VoltageRange;
/// Distinguishes missing records, empty identifiers, reversed bounds and undecided order.
///
pub use error::PartsError;
/// Returns a part graph value or a typed construction or lookup error.
///
pub use error::PartsResult;
/// Refers to a curve profile by its external handle.
///
pub use geometry::CurveProfileHandle;
/// Selects a named footprint in a particular library.
///
pub use geometry::FootprintHandle;
/// Names the owning geometry system and object, with optional unit metadata.
///
pub use geometry::GeometryHandle;
/// Relates a family to its shape source, optional geometry reference, fidelity and evidence.
///
pub use geometry::GeometryHandoffReport;
/// Separates exact and certified sources from lossy, display-only or missing geometry.
///
pub use geometry::GeometryStatus;
/// Associates a feature handle with the grid used to describe it.
///
pub use geometry::GridFeature;
/// Retains a grid name and the supplied spacing text.
///
pub use geometry::GridSystem;
/// Identifies an external model by handle and format.
///
pub use geometry::ModelArtifact;
/// Groups grid features under one pattern handle.
///
pub use geometry::MountingPattern;
/// Refers to the package body in the system that owns its geometry.
///
pub use geometry::PackageBodyHandle;
/// Identifies the construction or artifact family supplying a shape.
///
pub use geometry::ShapeSource;
/// Locates one import observation and retains its category and explanatory detail.
///
pub use graph::ImportIssue;
/// Classifies field outcomes and preserves scalar or voltage diagnostics when available.
///
pub use graph::ImportIssueKind;
/// Separates parsed claims, defects, losses and review requests by import source.
///
pub use graph::ImportReport;
/// Identifies the external library, catalog or artifact family under review.
///
pub use graph::ImportTargetKind;
/// Indexes variants by ID under one searchable family name.
///
pub use graph::PartFamily;
/// Indexes families and records relationships, capabilities, routes and import evidence.
///
pub use graph::PartGraph;
/// Retains consulted sources and the facts used by a query or relationship.
///
pub use graph::PartQueryEvidence;
/// Pairs a single decision or payload with the evidence behind it.
///
pub use graph::PartQueryResult;
/// Combines revision metadata with assertions, terminals, interfaces and process claims.
///
pub use graph::PartVariant;
/// Represents exact quantities in part assertions, voltage enclosures and circuit parameters.
///
pub use hyperreal::Real;
/// Identifies an entry in the consuming organization’s catalog by its original spelling.
///
pub use identity::InternalPartNumber;
/// Preserves a manufacturer’s nonempty part code on an offer.
///
pub use identity::ManufacturerPartNumber;
/// Selects a family by a nonempty, case-sensitive graph key.
///
pub use identity::PartId;
/// Identifies the source revision attached to a variant.
///
pub use identity::RevisionId;
/// Preserves the supplier’s nonempty stock code for a procurement offer.
///
pub use identity::SupplierSku;
/// Selects a terminal within a variant by its original spelling.
///
pub use identity::TerminalId;
/// Identifies a variant within its family without normalizing case or whitespace.
///
pub use identity::VariantId;
/// Classifies a part view such as its package, body, symbol or electrical model.
///
pub use interface::AspectKind;
/// Groups terminals for connection checks, with an explicit unknown class.
///
pub use interface::ElectricalPolarity;
/// Associates an opening with the supplied description of its geometry.
///
pub use interface::Hole;
/// Groups terminal IDs under a name and kind, preserving order and duplicates.
///
pub use interface::Interface;
/// Classifies the connection medium of a terminal group.
///
pub use interface::InterfaceKind;
/// Associates a wire or lead description with a terminal ID.
///
pub use interface::Lead;
/// Associates a region handle with a material label.
///
pub use interface::MaterialRegion;
/// Attaches a source description to an identified mounting feature.
///
pub use interface::MountingFeature;
/// Associates a footprint pad name or number with a terminal ID.
///
pub use interface::Pad;
/// Identifies one view of a variant by handle and kind.
///
pub use interface::PartAspect;
/// Associates a package pin name or number with a terminal ID.
///
pub use interface::Pin;
/// Names a set of exposed terminal references by handle.
///
pub use interface::Port;
/// Classifies a component by its designator prefix or a custom convention.
///
pub use interface::ReferenceDesignatorClass;
/// Retains an authored polarity or imported pin role and source, plus optional voltage bounds.
///
pub use interface::Terminal;
/// Distinguishes physical terminal roles such as pins, pads and thermal contacts.
///
pub use interface::TerminalRole;
/// Supplies closed terminal voltage limits for strict power connection checks.
///
pub use interface::VoltageEnvelope;
/// Qualifies temperature, humidity and pressure claims under stated conditions.
///
pub use physics::EnvironmentalEnvelope;
/// Names requested outputs and an optional material reference for a target.
///
pub use physics::MassPropertyNeed;
/// Describes a required property value, units, conditions and qualification.
///
pub use physics::MaterialRequirement;
/// Carries a directed load claim between two handles.
///
pub use physics::MechanicalLoadPath;
/// Qualifies physical metadata by evidence strength, loss or uncertainty.
///
pub use physics::PhysicalFactStatus;
/// References a property by owner and object with optional units and evidence status.
///
pub use physics::PhysicalPropertyHandle;
/// Collects physical claims and checks supplied metadata for readiness before analysis.
///
pub use physics::PhysicsHandoffReport;
/// Records a thermal link with its value, optional property reference and status.
///
pub use physics::ThermalPath;
/// Associates a reported calibration value with a label and review status.
///
pub use process::CalibrationState;
/// Links a tool and process to input and output claims, operating limits and evidence.
///
pub use process::Capability;
/// States applicable materials, operating conditions and safety limits.
///
pub use process::CapabilityEnvelope;
/// Names a required input by role and handle with a quantity claim.
///
pub use process::CapabilityInput;
/// Names a produced output by role and handle with a quantity claim.
///
pub use process::CapabilityOutput;
/// Distinguishes certified, conditional, conflicting, unreviewed and unknown declarations.
///
pub use process::CapabilityStatus;
/// Specifies a supply, quantity, optional units and qualification for a capability.
///
pub use process::ConsumableRequirement;
/// Identifies required tooling and records the setup claim and its status.
///
pub use process::FixtureRequirement;
/// Collects operations, supporting capabilities and unresolved needs for a target.
///
pub use process::ManufacturingRoute;
/// Associates an operation handle with a process and its target.
///
pub use process::Operation;
/// Identifies a named manufacturing or inspection activity by handle and kind.
///
pub use process::Process;
/// Retains a textual capability statement under its process category.
///
pub use process::ProcessCapability;
/// Classifies the manufacturing or inspection method, including custom methods.
///
pub use process::ProcessKind;
/// Records a target tolerance with optional units, conditions and status.
///
pub use process::ToleranceEnvelope;
/// Associates a tool name with a textual process claim.
///
pub use process::ToolCapability;
/// Identifies a tool by name and handle with an optional family reference.
///
pub use process::ToolPart;
/// Requests a capability lookup by optional tool and target handles.
///
pub use query::CapabilityQuery;
/// Specifies two part or aspect handles for a compatibility lookup.
///
pub use query::CompatibilityQuery;
/// Requests electrical metadata for a family and optional key.
///
pub use query::ElectricalQuery;
/// Requests a shape reference for a target and optional geometry owner.
///
pub use query::GeometryQuery;
/// Describes a lookup by optional family and interface name or kind.
///
pub use query::InterfaceQuery;
/// Specifies a family metadata test, a graph-wide capability test or an adapter request.
///
pub use query::PartConstraint;
/// Orders the constraints that each returned family must satisfy.
///
pub use query::PartQuery;
/// Requests physical metadata for a family and optional property key.
///
pub use query::PhysicsQuery;
/// Requests purchasing information for a target and optional sourcing key.
///
pub use query::ProcurementQuery;
/// Associates a payload with a rank and evidence explaining the match.
///
pub use query::QueryCandidate;
/// Combines a match assessment with supporting sources, facts and notes.
///
pub use query::QueryEvidence;
/// Qualifies matches and records limitations such as conflicts or missing models.
///
pub use query::QueryMatchStatus;
/// Returns ranked candidates alongside unresolved fields and reported conflicts.
///
pub use query::QueryResult;
/// Identifies a field or constraint and explains why it remains unresolved.
///
pub use query::QueryUnknown;
/// Describes a lookup by optional family, terminal ID and function or polarity.
///
pub use query::TerminalQuery;
