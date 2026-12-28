//! Cohesive release reporting from one checked declarative design.
//!
//! This module composes the authoritative retained containers and their existing
//! adapters. It deliberately introduces no alternate circuit or PCB IR.

use std::borrow::Borrow;
use std::fmt::{Display, Formatter};

use hyperdrc::Severity;

#[cfg(feature = "interchange")]
use crate::SemanticDocument;
use crate::{
    AssemblyOutputs, AssemblyRoundTripReport, CheckedDesign, CheckedProject, Circuit,
    DesignForTestIntent, DesignIntent, DrcReadinessPolicy, ErcReport,
    FabricationCamRoundTripReport, FabricationExportOptions, FabricationIntegrityIssue,
    FabricationPackage, FabricationPackageError, GeometryMaterializationError, HyperDrcHandoff,
    HyperDrcReadinessReport, MaterializationContext, MaterializationOptions, PcbLayout,
    PcbMaterialPropertyLibrary, PcbMaterializationReport, PlacementResolutionReport,
};

/// Policies used to turn one checked design into review and release evidence.
#[derive(Clone, Debug, PartialEq)]
pub struct ReleaseOptions {
    /// Predicate policy selected for every topology decision in materialization.
    pub materialization_context: MaterializationContext,
    /// Geometry projection and production-process defaults.
    pub materialization: MaterializationOptions,
    /// Native HyperDRC readiness thresholds. Profile admission and encoding
    /// failures stop the workflow with [`ReleaseError::Readiness`].
    pub drc: DrcReadinessPolicy,
    /// Source-attributed HyperPhysics material data used by PCB electrical checks.
    pub pcb_materials: PcbMaterialPropertyLibrary,
    /// Fabrication source-unit policy.
    pub fabrication: FabricationExportOptions,
}

impl Default for ReleaseOptions {
    /// Use strict geometry, aggregate layer images, default readiness and material
    /// policies, and millimetre-authored fabrication coordinates.
    fn default() -> Self {
        Self {
            materialization_context: MaterializationContext::STRICT,
            materialization: MaterializationOptions::default(),
            drc: DrcReadinessPolicy::default(),
            pcb_materials: PcbMaterialPropertyLibrary::default(),
            fabrication: FabricationExportOptions::default(),
        }
    }
}

/// A release gate that remains open after all evidence was produced.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ReleaseBlocker {
    /// Electrical rule checking reported this many issues.
    ElectricalRules(
        /// Number of electrical-rule issues.
        usize,
    ),
    /// Retained intent could not be represented completely in HyperDRC.
    DrcHandoffOmissions(
        /// Number of omissions in the native handoff.
        usize,
    ),
    /// HyperDRC reported this many release-blocking errors.
    DrcErrors(
        /// Number of findings with error severity.
        usize,
    ),
    /// HyperDRC could not certify this many required checks.
    DrcCoverage(
        /// Number of uncertain checks plus skipped checks lacking a reason.
        usize,
    ),
    /// The native report lacks consistent evidence for the default release plan.
    DrcEvidence(
        /// First mismatched selection, policy binding or finding partition.
        String,
    ),
    /// Fabrication files or their manifest failed integrity checks.
    FabricationIntegrity(
        /// Number of file or manifest integrity issues.
        usize,
    ),
    /// Production geometry still has details requiring review.
    FabricationProductionOmissions(
        /// Number of recorded production omissions.
        usize,
    ),
    /// IPC-D-356 could not represent all retained connectivity.
    FabricationConnectivityOmissions(
        /// Number of connectivity omissions in the fabrication manifest.
        usize,
    ),
    /// Count every CAM re-import issue, including integrity findings.
    /// Multiple issues can refer to one file. Inspect
    /// [`ReleaseReport::cam_round_trip`] for individual diagnostics.
    CamRoundTrip(
        /// Number of issues reported by the CAM audit.
        usize,
    ),
    /// Some fitted circuit instances have no placement output.
    UnplacedInstances(
        /// Number of unplaced fitted instances.
        usize,
    ),
    /// Independent assembly CSV re-import reported this many issues.
    AssemblyRoundTrip(
        /// Number of assembly CSV reconciliation issues.
        usize,
    ),
}

/// Reviewable evidence produced from the exact retained layout used for release.
#[derive(Debug)]
pub struct ReleaseReport {
    /// Placement solution used by every later stage.
    pub placement: PlacementResolutionReport,
    /// Clone of the authoritative layout with resolved placements applied.
    pub resolved_layout: PcbLayout,
    /// Flat electrical findings, or local findings if semantic elaboration
    /// failed. Root-only PCB assembly additionally flags unexpanded children.
    pub erc: ErcReport,
    /// Semantic supply and role checks for native documents, including
    /// any intent or hierarchy failure that prevented checking the flat circuit.
    pub semantic_erc: Vec<crate::CopperTraceErcIssue>,
    /// Source-addressable csgrs geometry projection.
    pub materialization: PcbMaterializationReport,
    /// Typed retained-intent handoff into HyperDRC.
    pub drc_handoff: HyperDrcHandoff,
    /// Native HyperDRC findings.
    pub drc: HyperDrcReadinessReport,
    /// Gerber, Excellon, IPC-D-356, and manifest package.
    pub fabrication: FabricationPackage,
    /// Package byte and manifest integrity findings.
    pub fabrication_integrity: Vec<FabricationIntegrityIssue>,
    /// Independent CAM parse and semantic-reconciliation evidence.
    pub cam_round_trip: FabricationCamRoundTripReport,
    /// BOM, pick-and-place, and DNP outputs.
    pub assembly: AssemblyOutputs,
    /// Independent assembly CSV reconciliation evidence.
    pub assembly_round_trip: AssemblyRoundTripReport,
}

/// Require a named, revisioned profile and its canonical digest before
/// trusting any coverage or finding claims. Neither a report nor a bundle
/// contains the original profile bytes needed to prove the digest itself.
pub(crate) fn release_finding_context(
    id: &str,
    revision: &str,
    digest: &str,
) -> Result<hyperdrc::EvidenceContext, String> {
    if id.trim().is_empty() || revision.trim().is_empty() {
        return Err("HyperDRC profile identity is blank".into());
    }
    if !digest.strip_prefix("sha256:").is_some_and(|value| {
        crate::PackageDigest {
            algorithm: "sha256".into(),
            value: value.into(),
        }
        .validate()
        .is_ok()
    }) {
        return Err("HyperDRC profile digest is not canonical SHA-256".into());
    }
    Ok(crate::drc::finding_context(digest))
}

/// Match the native release plan and each selection's contiguous findings.
/// The native workflow runs the entire registry once, without waiver filtering
/// or deferred checks. A profiling subset cannot establish release coverage.
/// Consume profile-checked findings in emission order and count errors.
/// The live report borrows its findings. Replay can drop each decoded
/// finding immediately after checking it.
///
/// This replays recorded decisions. Matching counts cannot prove that a
/// geometric query ran or that its result was correct.
pub(crate) fn validate_release_coverage<T: Borrow<hyperdrc::Violation>>(
    coverage: &hyperdrc::CheckCoverage,
    policy_digest: &str,
    mut findings: impl ExactSizeIterator<Item = Result<T, String>>,
) -> Result<usize, String> {
    use hyperdrc::CheckExecutionStatus::{Failed, NotApplicable, Passed, Skipped, Uncertain};
    use hyperdrc::readiness::{CHECK_IMPLEMENTATION_VERSION, CHECK_REGISTRY_VERSION};

    if coverage.registry_version != CHECK_REGISTRY_VERSION {
        return Err(format!(
            "unexpected HyperDRC registry version {}",
            coverage.registry_version
        ));
    }
    let plan = hyperdrc::default_checks();
    if coverage.checks.len() != plan.len() {
        return Err(format!(
            "HyperDRC release requires {} checks, found {}",
            plan.len(),
            coverage.checks.len()
        ));
    }
    let mut errors = 0;
    for (expected, record) in plan.iter().zip(&coverage.checks) {
        let name = expected.slug();
        if record.check != name || record.check_version != CHECK_IMPLEMENTATION_VERSION {
            return Err(format!(
                "expected HyperDRC {name} version {CHECK_IMPLEMENTATION_VERSION}, found {} version {}",
                record.check, record.check_version
            ));
        }
        if record.policy_digest.as_deref() != Some(policy_digest) {
            return Err(format!(
                "HyperDRC coverage record {name} has the wrong policy digest"
            ));
        }
        let count = record.finding_count;
        let consistent = match record.status {
            Passed | NotApplicable | Skipped => count == 0,
            Failed => count > 0,
            // Unavailable inputs can leave a selection unresolved even
            // after another layer emitted ordinary findings.
            Uncertain => true,
        };
        if !consistent || count > findings.len() {
            return Err(format!("inconsistent HyperDRC finding count for {name}"));
        }
        for finding in findings.by_ref().take(count) {
            let finding = finding.map_err(|error| format!("HyperDRC {name}: {error}"))?;
            let finding = finding.borrow();
            let severity = finding.severity();
            errors += usize::from(severity == Severity::Error);
            if finding.check().trim().is_empty() {
                return Err(format!("HyperDRC {name} has an unnamed finding"));
            }
            if finding.check() == "geometry-uncertainty"
                && (record.status != Uncertain || severity != Severity::Error)
            {
                return Err(format!(
                    "HyperDRC geometry uncertainty for {name} must block coverage and retain error severity"
                ));
            }
        }
    }
    if findings.len() != 0 {
        return Err("HyperDRC evidence contains findings outside the check plan".into());
    }
    Ok(errors)
}

impl ReleaseReport {
    /// Recompute each digest before admitting the mutable report as release
    /// evidence. Error totals remain visible even if the evidence is invalid.
    fn validate_drc_evidence(&self) -> Result<(), String> {
        let context = release_finding_context(
            &self.drc.capability_profile_id,
            &self.drc.capability_profile_revision,
            &self.drc.capability_profile_digest,
        )?;
        validate_release_coverage(
            &self.drc.coverage,
            &self.drc.capability_profile_digest,
            self.drc.violations.iter().map(|row| {
                if row.matches_evidence_context(&context) {
                    Ok(row)
                } else {
                    Err(format!("invalid finding evidence for {}", row.check()))
                }
            }),
        )
        .map(|_| ())
    }

    /// Returns every remaining release gate in deterministic workflow order.
    pub fn release_blockers(&self) -> Vec<ReleaseBlocker> {
        let mut blockers = Vec::new();
        let electrical = self.erc.issues.len() + self.semantic_erc.len();
        if electrical != 0 {
            blockers.push(ReleaseBlocker::ElectricalRules(electrical));
        }
        if !self.drc_handoff.omissions.is_empty() {
            blockers.push(ReleaseBlocker::DrcHandoffOmissions(
                self.drc_handoff.omissions.len(),
            ));
        }
        let drc_errors = self
            .drc
            .violations
            .iter()
            .filter(|violation| violation.severity() == Severity::Error)
            .count();
        if drc_errors != 0 {
            blockers.push(ReleaseBlocker::DrcErrors(drc_errors));
        }
        let drc_coverage = self.drc.coverage.blocking_count();
        if drc_coverage != 0 {
            blockers.push(ReleaseBlocker::DrcCoverage(drc_coverage));
        }
        if let Err(reason) = self.validate_drc_evidence() {
            blockers.push(ReleaseBlocker::DrcEvidence(reason));
        }
        if !self.fabrication_integrity.is_empty() {
            blockers.push(ReleaseBlocker::FabricationIntegrity(
                self.fabrication_integrity.len(),
            ));
        }
        if !self.fabrication.production_omissions.is_empty() {
            blockers.push(ReleaseBlocker::FabricationProductionOmissions(
                self.fabrication.production_omissions.len(),
            ));
        }
        if !self.fabrication.manifest.connectivity_omissions.is_empty() {
            blockers.push(ReleaseBlocker::FabricationConnectivityOmissions(
                self.fabrication.manifest.connectivity_omissions.len(),
            ));
        }
        if !self.cam_round_trip.issues.is_empty() {
            blockers.push(ReleaseBlocker::CamRoundTrip(
                self.cam_round_trip.issues.len(),
            ));
        }
        if !self.assembly.unplaced_instances.is_empty() {
            blockers.push(ReleaseBlocker::UnplacedInstances(
                self.assembly.unplaced_instances.len(),
            ));
        }
        if !self.assembly_round_trip.issues.is_empty() {
            blockers.push(ReleaseBlocker::AssemblyRoundTrip(
                self.assembly_round_trip.issues.len(),
            ));
        }
        blockers
    }

    /// True when none of the gates enumerated by [`Self::release_blockers`] reports a blocker.
    pub fn is_release_clean(&self) -> bool {
        self.release_blockers().is_empty()
    }
}

/// Failure that prevents complete release evidence from being constructed.
#[derive(Debug)]
pub enum ReleaseError {
    /// The retained semantic document has no PCB intent to release.
    MissingPcb,
    /// Final assembly validation failed after fabrication.
    Assembly(
        /// Original circuit or resolved-layout diagnostics.
        crate::AssemblyInputIssue,
    ),
    /// Placement constraints cannot establish one intended physical layout.
    UnsatisfiedPlacement(
        /// Resolution report retaining the placement issues.
        PlacementResolutionReport,
    ),
    /// Lowering the retained PCB intent failed under the selected geometry policy.
    Materialization(
        /// Failure raised while lowering the resolved layout.
        GeometryMaterializationError,
    ),
    /// The manufacturing capability profile could not support a readiness run.
    Readiness(
        /// Original profile admission or encoding failure.
        crate::DrcReadinessError,
    ),
    /// Export of the materialized geometry failed under the selected fabrication policy.
    Fabrication(
        /// Failure raised by the fabrication exporter.
        FabricationPackageError,
    ),
}

impl Display for ReleaseError {
    /// Identify the failed release stage and include its reported cause or placement issue count.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Assembly(error) => error.fmt(formatter),
            Self::MissingPcb => formatter.write_str("semantic document has no PCB layout"),
            Self::UnsatisfiedPlacement(report) => write!(
                formatter,
                "placement constraints are unsatisfied ({} issues)",
                report.issues.len()
            ),
            Self::Readiness(error) => error.fmt(formatter),
            Self::Materialization(error) => write!(formatter, "materialization failed: {error}"),
            Self::Fabrication(error) => write!(formatter, "fabrication failed: {error}"),
        }
    }
}

impl std::error::Error for ReleaseError {
    /// Expose the original materialization, readiness, fabrication or assembly failure to error-chain consumers.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Readiness(error) => Some(error),
            Self::Materialization(error) => Some(error),
            Self::Fabrication(error) => Some(error),
            Self::Assembly(error) => Some(error),
            Self::MissingPcb | Self::UnsatisfiedPlacement(_) => None,
        }
    }
}

impl From<GeometryMaterializationError> for ReleaseError {
    /// Preserve the materializer diagnostic when release reporting stops.
    fn from(error: GeometryMaterializationError) -> Self {
        Self::Materialization(error)
    }
}

impl From<FabricationPackageError> for ReleaseError {
    /// Preserve the exporter diagnostic when package construction stops.
    fn from(error: FabricationPackageError) -> Self {
        Self::Fabrication(error)
    }
}

impl CheckedDesign {
    /// Resolves placement and produces cohesive verification and release evidence.
    ///
    /// Rule findings are returned in [`ReleaseReport`], even when
    /// they block release. Errors are reserved for stages whose evidence could
    /// not be constructed.
    pub fn release_report(&self, options: ReleaseOptions) -> Result<ReleaseReport, ReleaseError> {
        release_report(&self.circuit, &self.layout, None, None, None, options)
    }
}

impl CheckedProject {
    /// Produces release evidence from the validated path-qualified flat view.
    ///
    /// Reusable definitions, scope maps, schematics, and source maps remain
    /// available on this project while the existing composed
    /// [`crate::Circuit`] and [`crate::PcbLayout`] drive release reporting.
    pub fn release_report(&self, options: ReleaseOptions) -> Result<ReleaseReport, ReleaseError> {
        release_report(
            &self.composed.circuit,
            &self.composed.layout,
            None,
            None,
            None,
            options,
        )
    }
}

#[cfg(feature = "interchange")]
impl SemanticDocument {
    /// Produces release evidence directly from this validated retained document.
    ///
    /// This is the project-file entry point used by command-line and editor
    /// workflows. It consumes the same authoritative [`Circuit`] and
    /// [`PcbLayout`] as the checked authoring APIs. Logical ERC elaborates
    /// the full hierarchy. PCB outputs use the root layout, so unexpanded
    /// child instances remain release blockers. Use the composed view of a
    /// [`CheckedProject`] for physical module placement.
    pub fn release_report(&self, options: ReleaseOptions) -> Result<ReleaseReport, ReleaseError> {
        let layout = self.pcb.as_ref().ok_or(ReleaseError::MissingPcb)?;
        release_report(
            &self.circuit,
            layout,
            Some(&self.design_intent),
            Some(&self.test_intent),
            Some(self.circuit_library().coppertrace_erc(&self.design_intent)),
            options,
        )
    }
}

/// Resolve placement once, materialize the resulting layout, and use it for DRC,
/// fabrication, CAM and assembly replay. Keep completed checks with findings in
/// the report. Placement, materialization, profile or fabrication failure stops the chain.
fn release_report(
    circuit: &Circuit,
    layout: &PcbLayout,
    design_intent: Option<&DesignIntent>,
    test_intent: Option<&DesignForTestIntent>,
    semantic: Option<crate::CopperTraceErcReport>,
    options: ReleaseOptions,
) -> Result<ReleaseReport, ReleaseError> {
    let placement = layout.resolve_placement_constraints(circuit);
    if !placement.is_satisfied() {
        return Err(ReleaseError::UnsatisfiedPlacement(placement));
    }

    let mut resolved_layout = layout.clone();
    resolved_layout.placements.clone_from(&placement.placements);
    let (erc, semantic_erc) = match semantic {
        Some(report) => {
            let erc = if let Some(mut structural) = report.structural {
                // Board assembly consumes the root. A successful logical
                // expansion cannot certify that child parts were placed.
                structural.issues.extend(circuit.unexpanded_issues());
                structural
            } else {
                circuit.electrical_rule_check()
            };
            (erc, report.issues)
        }
        None => (circuit.electrical_rule_check(), Vec::new()),
    };
    let materialization = resolved_layout.materialize(
        circuit,
        &options.materialization_context,
        options.materialization,
    )?;
    let drc_handoff = HyperDrcHandoff::project_board(
        &resolved_layout,
        &materialization,
        circuit,
        &options.pcb_materials,
        design_intent,
        test_intent,
        options.fabrication.source_length_unit,
    );
    let drc = drc_handoff
        .run_readiness(&options.drc)
        .map_err(ReleaseError::Readiness)?;
    let fabrication = FabricationPackage::from_materialization_with_options(
        &resolved_layout,
        &materialization,
        options.fabrication,
    )?;
    let fabrication_integrity = fabrication.verify_integrity();
    let cam_round_trip = fabrication.audit_cam_round_trip();
    let assembly =
        AssemblyOutputs::try_from((circuit, &resolved_layout)).map_err(ReleaseError::Assembly)?;
    let assembly_round_trip = assembly.audit_csv_round_trip();

    Ok(ReleaseReport {
        placement,
        resolved_layout,
        erc,
        semantic_erc,
        materialization,
        drc_handoff,
        drc,
        fabrication,
        fabrication_integrity,
        cam_round_trip,
        assembly,
        assembly_round_trip,
    })
}
