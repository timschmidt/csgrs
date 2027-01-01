//! Preflight checks, lowering diagnostics and exact point replay for a retained sketch.
//!
//! A successful report covers the attached obligations at the current parameter values.
//! Endpoint contact can certify just the selected end of an arc. A relation requiring a
//! sweep or both endpoint incidences supplies those obligations separately. The certificate
//! records metadata for every retained object, including ones that contribute no equation.

use crate::certification::{CandidateCertificationReport, certify_candidate};
use crate::eval::context_from_problem;
use crate::sketch::{
    SketchConstraintHandle, SketchEntityHandle, SketchLoweringReport, SketchParameterHandle,
    SketchRoundTripMetadata, SketchSolveProblem,
};
use crate::sketch_degeneracy::{SketchDegeneracyReport, preflight_sketch_degeneracies};
use crate::sketch_domains::{SketchParameterDomainReport, preflight_sketch_parameter_domains};
use crate::sketch_entity_domains::{SketchEntityDomainReport, preflight_sketch_entity_domains};

/// Overall proof status for a sketch construction certificate.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SketchConstructionCertificateStatus {
    /// Every retained preflight, lowering, and exact residual replay check
    /// succeeded.
    Certified,
    /// Preflight proved a violation or found a missing or incompatible reference.
    InvalidPreflight,
    /// References and resolved preconditions passed, but a retained precondition still lacks a proof.
    UnresolvedPreflight,
    /// Lowering left at least one non-reference source row ungenerated.
    LoweringIncomplete,
    /// Replay lacked a nonempty set of active rows all proved satisfied. Inspect the attached rows for causes.
    ReplayRejected,
}

/// Round-trip/provenance row for one retained sketch object.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchConstructionProvenance {
    /// Parameter handle, when this row describes a parameter.
    pub parameter: Option<SketchParameterHandle>,
    /// Entity handle, when this row describes an entity.
    pub entity: Option<SketchEntityHandle>,
    /// Constraint handle, when this row describes a constraint.
    pub constraint: Option<SketchConstraintHandle>,
    /// Source name copied from the retained sketch object.
    pub name: String,
    /// Retained metadata for UI/import/export round-tripping.
    pub metadata: SketchRoundTripMetadata,
}

/// Summary counts for proposal-only and future certificate surfaces.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct SketchConstructionTraceCounts {
    /// Number of retained objects that name a lossy proposal adapter.
    pub lossy_adapter_metadata_rows: usize,
    /// Number of exact replay rows that explicitly carry lossy-adapter-only
    /// non-certificates.
    pub lossy_adapter_only_replay_rows: usize,
    /// Reserved for separate predicate replay records. The construction builder sets this count to zero.
    pub predicate_replay_rows: usize,
    /// Reserved for interval uniqueness reports. The construction builder attaches none.
    pub interval_uniqueness_reports: usize,
    /// Reserved for algebraic-root references. The construction builder attaches none.
    pub algebraic_root_references: usize,
}

/// Read-only snapshot of one construction at its retained parameter values.
///
/// The status belongs to the attached reports. Inspect them by shared
/// reference or clone a report to edit it independently. Run
/// [`certify_sketch_construction`] again after changing the sketch.
/// The snapshot does not certify later candidates or uniqueness.
///
/// A caller cannot overwrite the stored verdict.
///
/// ```compile_fail,E0616
/// use hypersolve::{SketchConstructionCertificateStatus, SketchSolveProblem, certify_sketch_construction};
///
/// let mut snapshot = certify_sketch_construction(&SketchSolveProblem::new());
/// snapshot.status = SketchConstructionCertificateStatus::Certified;
/// ```
///
/// An active replay row cannot be removed while retaining the verdict.
///
/// ```compile_fail,E0596
/// use hypersolve::{SketchSolveProblem, certify_sketch_construction};
///
/// let mut sketch = SketchSolveProblem::new();
/// let p = sketch.add_point2d("p", 0.into(), 0.into());
/// sketch.add_points_coincident("same", p, p);
/// let mut certificate = certify_sketch_construction(&sketch);
/// assert!(certificate.is_certified());
/// certificate.residual_replay().rows.pop();
/// ```
#[derive(Clone, Debug)]
pub struct SketchConstructionCertificate {
    /// Overall status computed from the attached proof reports.
    status: SketchConstructionCertificateStatus,
    /// Semantic sketch lowering report and source-row provenance.
    lowering: SketchLoweringReport,
    /// Exact scalar parameter-domain preflight.
    parameter_domains: SketchParameterDomainReport,
    /// Exact retained-entity degeneracy preflight.
    degeneracies: SketchDegeneracyReport,
    /// Exact retained-entity domain preflight.
    entity_domains: SketchEntityDomainReport,
    /// Exact residual replay for the lowered initial candidate.
    residual_replay: CandidateCertificationReport,
    /// Round-trip/provenance manifest for retained sketch objects.
    provenance: Vec<SketchConstructionProvenance>,
    /// Proposal-only and future-proof-surface summary counts.
    traces: SketchConstructionTraceCounts,
}

impl SketchConstructionCertificate {
    /// Read the verdict for the retained preflight, lowering and replay.
    pub fn status(&self) -> SketchConstructionCertificateStatus {
        self.status
    }

    /// Whether preflight and lowering succeeded with a nonempty, fully
    /// satisfied active replay. This reads the verdict in constant time.
    pub fn is_certified(&self) -> bool {
        self.status == SketchConstructionCertificateStatus::Certified
    }

    /// Inspect generated residuals, reference rows and lowering diagnostics.
    pub fn lowering(&self) -> &SketchLoweringReport {
        &self.lowering
    }

    /// Inspect the declared scalar obligations at the original bindings.
    pub fn parameter_domains(&self) -> &SketchParameterDomainReport {
        &self.parameter_domains
    }

    /// Inspect entity degeneracy witnesses and unresolved references.
    pub fn degeneracies(&self) -> &SketchDegeneracyReport {
        &self.degeneracies
    }

    /// Inspect the domain checks explicitly attached to retained entities.
    pub fn entity_domains(&self) -> &SketchEntityDomainReport {
        &self.entity_domains
    }

    /// Inspect the replay at the initial values, including failures even
    /// when a preflight error took precedence in the overall verdict.
    pub fn residual_replay(&self) -> &CandidateCertificationReport {
        &self.residual_replay
    }

    /// Borrow object metadata in parameter, entity and constraint order.
    pub fn provenance(&self) -> &[SketchConstructionProvenance] {
        &self.provenance
    }

    /// Copy the counts of proposal labels and attached evidence.
    pub fn traces(&self) -> SketchConstructionTraceCounts {
        self.traces
    }
}

/// Build a construction certificate for a retained sketch's current exact
/// parameter values.
///
/// The lowered [`crate::Problem`] initial values are treated as the candidate.
/// Proposal engines can later attach their own candidate contexts, but this
/// manifest already records whether the retained construction is internally
/// certifiable without relying on primitive-float coordinates.
///
/// An invalid precondition takes precedence over an unresolved one, then
/// lowering failures precede replay rejection. Unit labels and declared
/// tolerances are retained as metadata. Audit them separately with
/// [`crate::audit_sketch_unit_tolerances`]. The reports own their rows
/// and copied names. Allocation and total work have no configured cap.
pub fn certify_sketch_construction(sketch: &SketchSolveProblem) -> SketchConstructionCertificate {
    let parameter_domains = preflight_sketch_parameter_domains(sketch);
    let degeneracies = preflight_sketch_degeneracies(sketch);
    let entity_domains = preflight_sketch_entity_domains(sketch);
    let lowering = sketch.lower_to_problem();
    let context = context_from_problem(&lowering.problem);
    let analysis = lowering.problem.analyze();
    let residual_replay = certify_candidate(&analysis, &context);
    let provenance = collect_provenance(sketch);
    let traces = SketchConstructionTraceCounts {
        lossy_adapter_metadata_rows: provenance
            .iter()
            .filter(|row| row.metadata.lossy_adapter_label.is_some())
            .count(),
        lossy_adapter_only_replay_rows: residual_replay.lossy_adapter_only_rows,
        predicate_replay_rows: 0,
        interval_uniqueness_reports: 0,
        algebraic_root_references: 0,
    };
    let status = classify_certificate_status(
        &parameter_domains,
        &degeneracies,
        &entity_domains,
        &lowering,
        &residual_replay,
    );

    SketchConstructionCertificate {
        status,
        lowering,
        parameter_domains,
        degeneracies,
        entity_domains,
        residual_replay,
        provenance,
        traces,
    }
}

/// Report invalid inputs before undecided preconditions. A complete lowering permits
/// reference rows and still requires a nonempty, fully satisfied active replay.
fn classify_certificate_status(
    parameter_domains: &SketchParameterDomainReport,
    degeneracies: &SketchDegeneracyReport,
    entity_domains: &SketchEntityDomainReport,
    lowering: &SketchLoweringReport,
    residual_replay: &CandidateCertificationReport,
) -> SketchConstructionCertificateStatus {
    if parameter_domains.has_certified_invalid_domain()
        || degeneracies.certified_degenerate_checks > 0
        || degeneracies.invalid_reference_checks > 0
        || entity_domains.has_certified_invalid_domain()
        || entity_domains.invalid_reference_checks > 0
    {
        return SketchConstructionCertificateStatus::InvalidPreflight;
    }
    if parameter_domains.unknown_checks > 0
        || degeneracies.unknown_checks > 0
        || entity_domains.unknown_checks > 0
    {
        return SketchConstructionCertificateStatus::UnresolvedPreflight;
    }
    if lowering
        .rows
        .iter()
        .any(|row| row.status.is_lowering_failure())
    {
        return SketchConstructionCertificateStatus::LoweringIncomplete;
    }
    if !residual_replay.all_satisfied() {
        return SketchConstructionCertificateStatus::ReplayRejected;
    }
    SketchConstructionCertificateStatus::Certified
}

/// Copy retained handles, names and metadata in parameter, entity and constraint order.
fn collect_provenance(sketch: &SketchSolveProblem) -> Vec<SketchConstructionProvenance> {
    let mut provenance = Vec::new();
    provenance.extend(
        sketch
            .parameters()
            .iter()
            .map(|parameter| SketchConstructionProvenance {
                parameter: Some(parameter.handle),
                entity: None,
                constraint: None,
                name: parameter.name.clone(),
                metadata: parameter.metadata.clone(),
            }),
    );
    provenance.extend(
        sketch
            .entities()
            .iter()
            .map(|entity| SketchConstructionProvenance {
                parameter: None,
                entity: Some(entity.handle),
                constraint: None,
                name: entity.name.clone(),
                metadata: entity.metadata.clone(),
            }),
    );
    provenance.extend(
        sketch
            .constraints()
            .iter()
            .map(|constraint| SketchConstructionProvenance {
                parameter: None,
                entity: None,
                constraint: Some(constraint.handle),
                name: constraint.name.clone(),
                metadata: constraint.metadata.clone(),
            }),
    );
    provenance
}
