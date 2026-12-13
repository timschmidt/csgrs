//! EDA authoring and interchange intake reports.
//!
//! This module is the source boundary for tscircuit-like authoring bundles:
//! Circuit JSON records, footprint strings, generated model references, package
//! metadata, and autorouter/fabrication artifacts enter as attributed records
//! and leave as explicit handoff reports. Exact strings are parsed into
//! symbolic [`Real`] values, while missing, lossy, or unresolved fields remain
//! report entries instead of being guessed into primitive floats.

use std::{collections::BTreeMap, sync::Arc};

use hyperreal::Real;

use crate::{
    Assertion, AssertionConfidence, AssertionValue, ElectricalFactStatus, ElectronicPackage,
    GeneralPartAssertion, GeometryHandle, GeometryHandoffReport, GeometryStatus, ImportIssue,
    ImportIssueKind, ImportReport, ImportTargetKind, Interface, InterfaceKind, PartAspect,
    PartAssertion, PartFamily, PartGraph, PartId, PartQueryEvidence, PartVariant, PartsError,
    PinFunction, ProcessKind, SourceRef, Terminal, TerminalId, VariantId, VoltageEnvelope,
};

/// Overall status for an EDA authoring intake.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum EdaIntakeStatus {
    /// Every imported source fact was exact or certified.
    Accepted,
    /// Import succeeded with explicit unknowns that downstream crates must keep visible.
    AcceptedWithUnknowns,
    /// Import succeeded but rejected, lossy, conflicting, or review-only fields are present.
    NeedsReview,
    /// No authoritative part, circuit, package, route, model, or fabrication fact was importable.
    Rejected,
}

/// Status for a downstream handoff record.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum EdaHandoffStatus {
    /// Handoff contains exact symbolic source facts.
    Exact,
    /// Handoff contains certified imported facts.
    Certified,
    /// Handoff exists, but humans or domain-specific validators must review it.
    NeedsReview,
    /// Source was inspected but did not provide enough information.
    Unknown,
    /// Source field was present but unusable for the target owner.
    Rejected,
}

/// Geometry certainty carried by generated model references.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum EdaModelStatus {
    /// Native exact model or exact construction handle.
    Exact,
    /// Reviewed model artifact that can be treated as certified input.
    Certified,
    /// Mesh or preview artifact with known lossy conversion.
    LossyPreview,
    /// Browser/viewer-only artifact that must not feed exact kernels.
    DisplayOnly,
    /// Source referenced a model but did not provide a usable handle.
    Missing,
}

/// Route geometry certainty carried by autorouter output.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum EdaRouteStatus {
    /// Route geometry is exact symbolic geometry.
    Exact,
    /// Route geometry has been reviewed or certified by the source boundary.
    Certified,
    /// Route geometry is a lossy preview or sampled polyline.
    Lossy,
    /// Route geometry was referenced but not available.
    Missing,
}

/// Fabrication/readiness status carried toward `hyperdrc`.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum EdaFabricationReadiness {
    /// Fabrication evidence says the artifact is ready for rule checking or release.
    Ready,
    /// Fabrication evidence exists but requires review.
    NeedsReview,
    /// Fabrication evidence reports a failed or blocked output.
    Failed,
    /// Source was inspected but readiness is unknown.
    Unknown,
}

/// Exact source field represented as text, never as a primitive float.
///
/// Numeric strings are parsed into [`Real`] by the intake pass.
/// JavaScript/JSON decimal spelling is retained as source text and converted to
/// exact arithmetic only after validation.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct EdaExactField {
    /// Field path relative to the source record.
    pub field: String,
    /// Source numeric text. `None` means the source was inspected and omitted it.
    pub value: Option<String>,
    /// Unit label retained with the exact value.
    pub unit: Option<String>,
}

/// Circuit JSON-like source record.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CircuitJsonSourceRecord {
    /// Source record id.
    pub id: String,
    /// Source record kind, such as `resistor`, `capacitor`, `trace`, or `chip`.
    pub kind: String,
    /// Optional reference designator.
    pub reference: Option<String>,
    /// Source nets connected to this record.
    pub nets: Vec<String>,
    /// Exact numeric fields such as resistance, capacitance, width, or clearance.
    pub exact_fields: Vec<EdaExactField>,
}

/// Footprint expression generated or referenced by an EDA authoring source.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct EdaFootprintString {
    /// Stable footprint handle.
    pub handle: String,
    /// Source expression, for example `soic:pins=8,pitch=1.27mm`.
    pub expression: String,
}

/// Generated model or preview reference.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct GeneratedModelReference {
    /// Stable source model handle.
    pub handle: String,
    /// Owning generator, package, or artifact family.
    pub owner: String,
    /// Artifact format such as `step`, `wrl`, `stl`, or `preview`.
    pub format: String,
    /// Optional source locator copied into model handoff evidence when present.
    pub uri: Option<String>,
    /// Units associated with geometry, when known.
    pub units: Option<String>,
    /// Declared model certainty.
    pub status: EdaModelStatus,
}

/// Package pin metadata.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct EdaPackagePin {
    /// Case-sensitive terminal ID. Duplicate IDs in the same package make every matching row ambiguous.
    pub terminal: String,
    /// Display pin/pad name.
    pub name: String,
    /// Source role retained on the imported terminal, including custom and differential labels.
    pub function: PinFunction,
    /// Optional exact minimum voltage text.
    pub voltage_min: Option<String>,
    /// Optional exact maximum voltage text.
    pub voltage_max: Option<String>,
}

/// Package metadata imported from the authoring bundle.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct EdaPackageMetadata {
    /// Package display name.
    pub name: String,
    /// Package/footprint aspect handle.
    pub handle: String,
    /// Declared terminal count.
    pub terminal_count: Option<usize>,
    /// Source pin entries.
    pub pins: Vec<EdaPackagePin>,
}

/// Autorouter output record carried toward `hyperpath`.
///
/// The route handoff cites Lee, "An Algorithm for Path Connections and Its
/// Applications," *IRE Transactions on Electronic Computers*, 1961, because
/// EDA autorouter output must be retained as route facts for a routing/path
/// owner, not reinterpreted as certified part geometry by this catalog crate.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct AutorouterOutputRecord {
    /// Stable route id.
    pub route_id: String,
    /// Net name routed by this output.
    pub net: String,
    /// Geometry handle supplied by the router or source.
    pub geometry_handle: Option<String>,
    /// Optional source unit label shared by the geometry and routing grid.
    pub units: Option<String>,
    /// Optional grid spacing in the route units. A supplied step must be strictly positive.
    pub exact_grid: Option<String>,
    /// Declared route geometry status.
    pub status: EdaRouteStatus,
}

/// Fabrication artifact or readiness output carried toward `hyperdrc`.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct FabricationOutputRecord {
    /// Stable fabrication artifact id.
    pub artifact_id: String,
    /// Artifact format such as `gerber`, `excellon`, `ipc2581`, or `bom`.
    pub format: String,
    /// Process family represented by the artifact.
    pub process: ProcessKind,
    /// Declared readiness status.
    pub readiness: EdaFabricationReadiness,
    /// Source notes retained as evidence.
    pub notes: Vec<String>,
}

/// Complete tscircuit-like authoring bundle accepted by this intake pass.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct EdaAuthoringBundle {
    /// Source evidence for all records in this bundle.
    pub source: SourceRef,
    /// Target part family.
    pub part: PartId,
    /// Target part variant.
    pub variant: VariantId,
    /// Human-readable family name.
    pub display_name: String,
    /// Circuit JSON-like records.
    pub circuit_records: Vec<CircuitJsonSourceRecord>,
    /// Optional generated or referenced footprint expression.
    pub footprint: Option<EdaFootprintString>,
    /// Generated model or preview references.
    pub model_references: Vec<GeneratedModelReference>,
    /// Package metadata.
    pub package: Option<EdaPackageMetadata>,
    /// Autorouter outputs.
    pub routes: Vec<AutorouterOutputRecord>,
    /// Fabrication/readiness outputs.
    pub fabrication: Vec<FabricationOutputRecord>,
}

/// Exact circuit parameter passed to `hypercircuit`.
#[derive(Clone, Debug, PartialEq)]
pub struct CircuitResidualParameter {
    /// Source field path.
    pub field: String,
    /// Exact value.
    pub value: Real,
    /// Unit label.
    pub unit: Option<String>,
}

/// Circuit residual-fact handoff to `hypercircuit`.
///
/// Topology/model records and exact parameter facts remain separate from
/// numerical solution. `hyperparts` records the source evidence and leaves
/// stamping and residual semantics to `hypercircuit`.
#[derive(Clone, Debug, PartialEq)]
pub struct CircuitResidualFactHandoff {
    /// Downstream owner.
    pub owner: String,
    /// Model/residual handle for the downstream owner.
    pub model_handle: String,
    /// Source record id.
    pub source_record_id: String,
    /// Source record kind.
    pub record_kind: String,
    /// Source nets.
    pub nets: Vec<String>,
    /// Exact numeric parameters accepted for residual construction.
    pub exact_parameters: Vec<CircuitResidualParameter>,
    /// Handoff status.
    pub status: EdaHandoffStatus,
    /// Evidence used to create the handoff.
    pub evidence: PartQueryEvidence,
    /// Explicit unknowns that block a certified residual handoff.
    pub unknowns: Vec<String>,
}

/// Route geometry handoff to `hyperpath`.
#[derive(Clone, Debug, PartialEq)]
pub struct RouteGeometryHandoff {
    /// Downstream owner.
    pub owner: String,
    /// Route id.
    pub route_id: String,
    /// Net name.
    pub net: String,
    /// Geometry handle owned by the route/path layer.
    pub geometry: Option<GeometryHandle>,
    /// Strictly positive routing step when successfully imported, in the geometry units.
    pub exact_grid: Option<Real>,
    /// Handoff status.
    pub status: EdaHandoffStatus,
    /// Evidence used to create the handoff.
    pub evidence: PartQueryEvidence,
    /// Explicit unknowns that block exact route consumption.
    pub unknowns: Vec<String>,
}

/// Fabrication/readiness handoff to `hyperdrc`.
#[derive(Clone, Debug, PartialEq)]
pub struct DrcFabricationHandoff {
    /// Downstream owner.
    pub owner: String,
    /// Fabrication artifact id.
    pub artifact_id: String,
    /// Artifact format.
    pub format: String,
    /// Process family represented by the artifact.
    pub process: ProcessKind,
    /// Declared readiness.
    pub readiness: EdaFabricationReadiness,
    /// Handoff status.
    pub status: EdaHandoffStatus,
    /// Evidence used to create the handoff.
    pub evidence: PartQueryEvidence,
    /// Explicit unknowns that block release/certification.
    pub unknowns: Vec<String>,
}

/// Full result of an EDA authoring intake.
#[derive(Clone, Debug, PartialEq)]
pub struct EdaAuthoringImportResult {
    /// Populated part graph containing exact part assertions and import report.
    pub graph: PartGraph,
    /// Structured import audit report.
    pub import_report: ImportReport,
    /// Overall intake status.
    pub status: EdaIntakeStatus,
    /// Geometry/model handoffs retained for downstream geometry owners.
    pub geometry_handoffs: Vec<GeometryHandoffReport>,
    /// Circuit residual facts destined for `hypercircuit`.
    pub circuit_handoffs: Vec<CircuitResidualFactHandoff>,
    /// Route geometry destined for `hyperpath`.
    pub route_handoffs: Vec<RouteGeometryHandoff>,
    /// Fabrication/readiness evidence destined for `hyperdrc`.
    pub drc_handoffs: Vec<DrcFabricationHandoff>,
}

impl CircuitResidualFactHandoff {
    /// Check the current residual record for identifiable inputs, parameters, nets and evidence.
    fn is_exact_ready(&self) -> bool {
        self.status == EdaHandoffStatus::Exact
            && self.unknowns.is_empty()
            && self.owner == "hypercircuit"
            && !self.model_handle.trim().is_empty()
            && !self.source_record_id.trim().is_empty()
            && !self.record_kind.trim().is_empty()
            && !self.nets.is_empty()
            && self.nets.iter().all(|net| !net.trim().is_empty())
            && !self.exact_parameters.is_empty()
            && self
                .exact_parameters
                .iter()
                .all(|parameter| !parameter.field.trim().is_empty())
            && !self.evidence.sources.is_empty()
    }
}

impl RouteGeometryHandoff {
    /// Require a path-owned geometry reference and strict proof that the current grid is positive.
    fn is_exact_ready(&self) -> bool {
        self.status == EdaHandoffStatus::Exact
            && self.unknowns.is_empty()
            && self.owner == "hyperpath"
            && !self.route_id.trim().is_empty()
            && !self.net.trim().is_empty()
            && self
                .geometry
                .as_ref()
                .is_some_and(|g| g.owner == self.owner && !g.handle.trim().is_empty())
            && !self.evidence.sources.is_empty()
            && self
                .exact_grid
                .as_ref()
                .is_some_and(|grid| grid_sign(grid) == Some(std::cmp::Ordering::Greater))
    }
}

impl DrcFabricationHandoff {
    /// Check the current artifact identity, source readiness and unresolved qualifications.
    fn is_certified_ready(&self) -> bool {
        self.status == EdaHandoffStatus::Certified
            && self.readiness == EdaFabricationReadiness::Ready
            && self.unknowns.is_empty()
            && self.owner == "hyperdrc"
            && !self.artifact_id.trim().is_empty()
            && !self.format.trim().is_empty()
            && !self.evidence.sources.is_empty()
    }
}

/// Compare a route spacing to zero under the part graph's strict scalar policy.
fn grid_sign(value: &Real) -> Option<std::cmp::Ordering> {
    crate::predicate::compare(value, &Real::zero()).value()
}

impl EdaAuthoringImportResult {
    /// Check the current audit report and the required metadata of every supplied handoff.
    /// Model references require an owner and handle. Exact circuit records require named
    /// nets and parameters. Exact routes require a path-owned handle and a provably positive
    /// grid. Certified fabrication records require a ready artifact. Each handoff needs
    /// a source and any explicit unknown blocks readiness. Empty handoff lists are allowed.
    ///
    /// This checks metadata consistency. The receiving owners validate the referenced
    /// artifacts, electrical behavior and fabrication conditions.
    pub fn is_exact_ready(&self) -> bool {
        let report = &self.import_report;
        self.status == EdaIntakeStatus::Accepted
            && !report.parsed_assertions.is_empty()
            && report.unknown_field_count == 0
            && report.rejected_fields.is_empty()
            && report.lossy_conversions.is_empty()
            && report.stale_sources.is_empty()
            && report.unresolved_references.is_empty()
            && report.review_requirements.is_empty()
            && self.geometry_handoffs.iter().all(|handoff| {
                matches!(
                    handoff.status,
                    GeometryStatus::Exact | GeometryStatus::Certified
                ) && !handoff.evidence.sources.is_empty()
                    && handoff
                        .geometry
                        .as_ref()
                        .is_some_and(|g| !g.owner.trim().is_empty() && !g.handle.trim().is_empty())
            })
            && self
                .circuit_handoffs
                .iter()
                .all(CircuitResidualFactHandoff::is_exact_ready)
            && self
                .route_handoffs
                .iter()
                .all(RouteGeometryHandoff::is_exact_ready)
            && self
                .drc_handoffs
                .iter()
                .all(DrcFabricationHandoff::is_certified_ready)
    }
}

/// Imports a tscircuit-like EDA authoring bundle into exact part assertions and
/// downstream handoff reports.
///
/// This function is intentionally report-bearing rather than fallible for most
/// source defects: a malformed footprint parameter, lossy preview model, or
/// missing voltage range is retained in [`ImportReport`] so callers can show the
/// exact blocker instead of losing provenance at the API boundary.
pub fn import_eda_authoring_bundle(bundle: EdaAuthoringBundle) -> EdaAuthoringImportResult {
    let expected_issue_count = bundle
        .circuit_records
        .iter()
        .map(|record| 1 + record.exact_fields.len())
        .sum::<usize>()
        + bundle.model_references.len()
        + bundle
            .package
            .as_ref()
            .map_or(0, |package| 2 + package.pins.len())
        + 2 * bundle.routes.len()
        + bundle.fabrication.len()
        + usize::from(bundle.footprint.is_some());
    let mut issues = ImportIssueBuilder::new(bundle.source.clone(), expected_issue_count);
    let mut variant = PartVariant::new(bundle.variant.clone(), None);
    let mut geometry_handoffs = Vec::with_capacity(bundle.model_references.len());
    let mut circuit_handoffs = Vec::with_capacity(bundle.circuit_records.len());
    let mut route_handoffs = Vec::with_capacity(bundle.routes.len());
    let mut drc_handoffs = Vec::with_capacity(bundle.fabrication.len());

    import_circuit_records(&bundle, &mut variant, &mut circuit_handoffs, &mut issues);
    import_footprint(&bundle, &mut variant, &mut issues);
    import_models(&bundle, &mut variant, &mut geometry_handoffs, &mut issues);
    import_package(&bundle, &mut variant, &mut issues);
    import_routes(&bundle, &mut route_handoffs, &mut issues);
    import_fabrication(&bundle, &mut drc_handoffs, &mut issues);

    let mut graph = PartGraph::default();
    let name = if bundle.display_name.trim().is_empty() {
        issues.review(
            "display_name",
            "bundle display name was empty; part id used as family name",
        );
        bundle.part.as_str().to_owned()
    } else {
        bundle.display_name.clone()
    };
    let mut family = PartFamily::new(bundle.part.clone(), name);
    family.insert_variant(variant);
    graph.insert_family(family);

    let imported_any = !circuit_handoffs.is_empty()
        || !geometry_handoffs.is_empty()
        || !route_handoffs.is_empty()
        || !drc_handoffs.is_empty()
        || bundle.package.is_some()
        || bundle.footprint.is_some();
    let status = issues.status(imported_any);
    let import_report = issues.finish(1, 1);
    graph.add_import_report(import_report.clone());

    EdaAuthoringImportResult {
        graph,
        import_report,
        status,
        geometry_handoffs,
        circuit_handoffs,
        route_handoffs,
        drc_handoffs,
    }
}

/// Emit source-attributed residual parameters and per-record qualifications. Invalid identifiers or kinds skip a record.
fn import_circuit_records(
    bundle: &EdaAuthoringBundle,
    variant: &mut PartVariant,
    handoffs: &mut Vec<CircuitResidualFactHandoff>,
    issues: &mut ImportIssueBuilder,
) {
    for record in &bundle.circuit_records {
        let record_path = format!("circuit/{}", record.id);
        if record.id.trim().is_empty() {
            issues.reject("circuit/<empty>/id", "circuit source record id is empty");
            continue;
        }
        if record.kind.trim().is_empty() {
            issues.reject(
                format!("{record_path}/kind"),
                "circuit source record kind is empty",
            );
            continue;
        }

        let model_handle = format!(
            "hypercircuit:{}:{}:{}",
            bundle.part.as_str(),
            bundle.variant.as_str(),
            record.id
        );
        variant.add_assertion(PartAssertion::CircuitModel(Assertion::known(
            model_handle.clone(),
            bundle.source.clone(),
        )));

        let rejected_before = issues.rejected_fields.len();
        let mut exact_parameters = Vec::with_capacity(record.exact_fields.len());
        let mut unknowns = Vec::with_capacity(record.exact_fields.len() + 1);
        for field in &record.exact_fields {
            let field_path = format!("{record_path}/{}", field.field);
            if field.field.trim().is_empty() {
                issues.reject(&field_path, "circuit parameter name is empty");
                continue;
            }
            match parse_exact_field(&field_path, field, issues) {
                ParsedExactField::Exact(value) => {
                    variant.add_assertion(general_assertion(
                        format!("eda.circuit.{}.{}", record.id, field.field),
                        AssertionValue::exact_scalar(value.clone()),
                        field.unit.clone(),
                        bundle.source.clone(),
                    ));
                    exact_parameters.push(CircuitResidualParameter {
                        field: field.field.clone(),
                        value,
                        unit: field.unit.clone(),
                    });
                }
                ParsedExactField::Unknown => {
                    let unknown = format!("{field_path} omitted");
                    unknowns.push(unknown.clone());
                    variant.add_assertion(general_assertion(
                        format!("eda.circuit.{}.{}", record.id, field.field),
                        AssertionValue::Unknown,
                        field.unit.clone(),
                        bundle.source.clone(),
                    ));
                }
                ParsedExactField::Rejected => {}
            }
        }

        if record.nets.is_empty() {
            let unknown = format!("{record_path}/nets omitted");
            issues.unknown(&unknown, "circuit record has no connected nets");
            unknowns.push(unknown);
        }
        for (index, net) in record.nets.iter().enumerate() {
            if net.trim().is_empty() {
                let net_path = format!("{record_path}/nets[{index}]");
                issues.unknown(&net_path, "circuit record contains a blank net name");
                unknowns.push(format!("{net_path} omitted"));
            }
        }

        issues.parsed(
            &record_path,
            "circuit record accepted as hypercircuit residual-fact handoff",
        );
        let rejected_fields = &issues.rejected_fields[rejected_before..];
        let status = if !unknowns.is_empty() {
            EdaHandoffStatus::Unknown
        } else if exact_parameters.is_empty() || !rejected_fields.is_empty() {
            EdaHandoffStatus::NeedsReview
        } else {
            EdaHandoffStatus::Exact
        };
        let mut evidence = PartQueryEvidence::from_fact(
            bundle.source.clone(),
            format!("circuit record {} imported", record.id),
        );
        evidence.facts.extend(
            rejected_fields
                .iter()
                .map(|issue| format!("rejected {}: {}", issue.field, issue.detail)),
        );
        handoffs.push(CircuitResidualFactHandoff {
            owner: "hypercircuit".into(),
            model_handle,
            source_record_id: record.id.clone(),
            record_kind: record.kind.clone(),
            nets: record.nets.clone(),
            exact_parameters,
            status,
            evidence,
            unknowns,
        });
    }
}

/// Attach footprint assertions only after the entire expression parses. Preserve diagnostics for a failed expression.
fn import_footprint(
    bundle: &EdaAuthoringBundle,
    variant: &mut PartVariant,
    issues: &mut ImportIssueBuilder,
) {
    let Some(footprint) = &bundle.footprint else {
        return;
    };
    if footprint.handle.trim().is_empty() {
        issues.reject("footprint/handle", "footprint handle is empty");
        return;
    }
    if footprint.expression.trim().is_empty() {
        issues.reject("footprint/expression", "footprint expression is empty");
        return;
    }

    let Some((family, parameters)) = parse_footprint_expression(&footprint.expression, issues)
    else {
        return;
    };

    variant.add_aspect(PartAspect::new(
        &footprint.handle,
        crate::AspectKind::Package,
    ));
    variant.add_assertion(PartAssertion::ShapeHandle(Assertion::known(
        footprint.handle.clone(),
        bundle.source.clone(),
    )));
    variant.add_assertion(general_assertion(
        format!("eda.footprint.{}.family", footprint.handle),
        AssertionValue::Text(family),
        None,
        bundle.source.clone(),
    ));

    for parameter in parameters {
        variant.add_assertion(general_assertion(
            format!("eda.footprint.{}.{}", footprint.handle, parameter.key),
            parameter.value,
            parameter.unit,
            bundle.source.clone(),
        ));
    }
    issues.parsed(
        "footprint/expression",
        "footprint string accepted as exact package aspect assertion",
    );
}

/// Retain the source classification and evidence even when a missing owner prevents
/// forming an addressable handle. Only addressable exact or certified models enter
/// the variant's shape assertions.
fn import_models(
    bundle: &EdaAuthoringBundle,
    variant: &mut PartVariant,
    handoffs: &mut Vec<GeometryHandoffReport>,
    issues: &mut ImportIssueBuilder,
) {
    for model in &bundle.model_references {
        let path = format!("models/{}", model.handle);
        if model.handle.trim().is_empty() {
            issues.reject("models/<empty>/handle", "model handle is empty");
            continue;
        }
        if model.format.trim().is_empty() {
            issues.reject(format!("{path}/format"), "model format is empty");
            continue;
        }
        let geometry_status = match model.status {
            EdaModelStatus::Exact => GeometryStatus::Exact,
            EdaModelStatus::Certified => GeometryStatus::Certified,
            EdaModelStatus::LossyPreview => {
                issues.lossy(&path, "generated model is a lossy preview artifact");
                GeometryStatus::LossyMesh
            }
            EdaModelStatus::DisplayOnly => {
                issues.lossy(&path, "generated model is display-only preview geometry");
                GeometryStatus::DisplayOnly
            }
            EdaModelStatus::Missing => {
                issues.unresolved(&path, "source referenced a model without a usable handle");
                GeometryStatus::Missing
            }
        };

        let has_owner = !model.owner.trim().is_empty();
        if !has_owner {
            issues.unresolved(format!("{path}/owner"), "model reference omitted its owner");
        }
        if has_owner
            && matches!(
                model.status,
                EdaModelStatus::Exact | EdaModelStatus::Certified
            )
        {
            variant.add_assertion(PartAssertion::ShapeHandle(Assertion::known(
                model.handle.clone(),
                bundle.source.clone(),
            )));
        }

        let geometry = if !has_owner || geometry_status == GeometryStatus::Missing {
            None
        } else {
            Some(GeometryHandle {
                owner: model.owner.clone(),
                handle: model.handle.clone(),
                units: model.units.clone(),
            })
        };
        let mut evidence = PartQueryEvidence::from_fact(
            bundle.source.clone(),
            format!("model {} imported as {}", model.handle, model.format),
        );
        if !has_owner {
            evidence.facts.push(format!("{path}/owner omitted"));
        }
        if let Some(uri) = &model.uri {
            evidence.facts.push(format!("source URI: {uri}"));
        }
        handoffs.push(GeometryHandoffReport {
            part: bundle.part.clone(),
            source: crate::ShapeSource::ModelArtifact,
            geometry,
            status: geometry_status,
            evidence,
        });
        issues.parsed(
            &path,
            "generated model reference retained as geometry handoff",
        );
    }
}

/// Import uniquely identified pins in source order. Reject each row sharing an ID and
/// record its source index. The package summary reflects qualifications raised by this
/// package, including discrepancies between declared and imported pin counts.
fn import_package(
    bundle: &EdaAuthoringBundle,
    variant: &mut PartVariant,
    issues: &mut ImportIssueBuilder,
) {
    let Some(package) = &bundle.package else {
        return;
    };
    let rejected_before = issues.rejected_fields.len();
    let reviews_before = issues.review_requirements.len();
    if package.name.trim().is_empty() {
        issues.reject("package/name", "package name is empty");
    } else {
        variant.add_assertion(general_assertion(
            "eda.package.name",
            AssertionValue::Text(package.name.clone()),
            None,
            bundle.source.clone(),
        ));
    }
    if package.handle.trim().is_empty() {
        issues.reject("package/handle", "package handle is empty");
    } else {
        variant.add_aspect(PartAspect::new(&package.handle, crate::AspectKind::Package));
    }
    if let Some(count) = package.terminal_count {
        variant.add_assertion(general_assertion(
            "eda.package.terminal_count",
            AssertionValue::exact_scalar(Real::from(count as u128)),
            None,
            bundle.source.clone(),
        ));
        if count != package.pins.len() {
            issues.review(
                "package/terminal_count",
                format!(
                    "declared terminal count {count} does not match {} pin records",
                    package.pins.len()
                ),
            );
        }
    } else {
        issues.unknown("package/terminal_count", "package omitted terminal count");
    }

    let terminals = import_package_pins(&package.pins, &bundle.source, variant, issues);
    let imported_pin_count = terminals.len();
    if !terminals.is_empty() {
        variant.add_interface(Interface::new(
            format!("{}:electrical", package.handle),
            InterfaceKind::Electrical,
            terminals,
        ));
    }

    let electrical_package = ElectronicPackage {
        name: package.name.clone(),
        handle: package.handle.clone(),
        terminal_count: package.terminal_count,
        status: if package.terminal_count == Some(imported_pin_count)
            && issues.rejected_fields.len() == rejected_before
            && issues.review_requirements.len() == reviews_before
        {
            ElectricalFactStatus::Certified
        } else {
            ElectricalFactStatus::Unknown
        },
    };
    variant.add_assertion(general_assertion(
        "eda.package.electrical_report",
        AssertionValue::Text(format!(
            "{}:{}:{:?}",
            electrical_package.name, electrical_package.handle, electrical_package.status
        )),
        None,
        bundle.source.clone(),
    ));
    issues.parsed(
        "package",
        "package metadata retained as hyperparts terminals",
    );
}

/// Count IDs before inserting terminals so no row wins an ambiguous ID. Preserve
/// field diagnostics for duplicate rows and keep unique IDs in source order.
fn import_package_pins(
    pins: &[EdaPackagePin],
    source: &SourceRef,
    variant: &mut PartVariant,
    issues: &mut ImportIssueBuilder,
) -> Vec<TerminalId> {
    let mut terminals = Vec::with_capacity(pins.len());
    let source = Arc::new(source.clone());
    let mut counts = BTreeMap::new();
    for pin in pins {
        *counts.entry(pin.terminal.as_str()).or_insert(0usize) += 1;
    }
    for (row, pin) in pins.iter().enumerate() {
        let duplicate = counts[pin.terminal.as_str()] > 1;
        let pin_path = if duplicate {
            format!("package/pins[{row}]")
        } else if pin.terminal.trim().is_empty() {
            "package/pins/<empty>".into()
        } else {
            format!("package/pins/{}", pin.terminal)
        };
        if pin.terminal.trim().is_empty() {
            issues.reject(&pin_path, "pin terminal id is empty");
            continue;
        }
        let Ok(terminal) = TerminalId::new(pin.terminal.clone()) else {
            issues.reject(&pin_path, "pin terminal id is invalid");
            continue;
        };
        let voltage = parse_pin_voltage(&pin_path, pin, issues);
        if pin.function == PinFunction::Unknown {
            issues.unknown(
                format!("{pin_path}/function"),
                "source omitted the pin function",
            );
        }
        if duplicate {
            issues.reject(
                &pin_path,
                format!(
                    "duplicate terminal ID {:?} cannot identify one package pin",
                    pin.terminal
                ),
            );
            continue;
        }
        variant.add_terminal(Terminal::from_package_pin(
            terminal.clone(),
            if pin.name.trim().is_empty() {
                pin.terminal.clone()
            } else {
                pin.name.clone()
            },
            pin.function.clone(),
            Arc::clone(&source),
            voltage,
        ));
        terminals.push(terminal);
        issues.parsed(&pin_path, "package pin retained as terminal metadata");
    }
    terminals
}

/// Build path-owner handoffs from identified routes. Exact status requires available
/// geometry and positive spacing. A certified geometry reference can carry an omitted
/// grid as an unknown. A rejected grid qualifies the affected handoff for review.
fn import_routes(
    bundle: &EdaAuthoringBundle,
    handoffs: &mut Vec<RouteGeometryHandoff>,
    issues: &mut ImportIssueBuilder,
) {
    for route in &bundle.routes {
        let path = format!("routes/{}", route.route_id);
        if route.route_id.trim().is_empty() {
            issues.reject("routes/<empty>/route_id", "route id is empty");
            continue;
        }
        if route.net.trim().is_empty() {
            issues.reject(format!("{path}/net"), "route net is empty");
            continue;
        }
        let mut unknowns = Vec::new();
        let mut evidence = PartQueryEvidence::from_fact(
            bundle.source.clone(),
            format!("route {} imported", route.route_id),
        );
        let geometry = match route
            .geometry_handle
            .as_deref()
            .filter(|h| !h.trim().is_empty())
        {
            Some(handle) if route.status == EdaRouteStatus::Missing => {
                issues.unresolved(&path, "source reports that route geometry is unavailable");
                unknowns.push(format!("{path}/geometry_handle unavailable"));
                evidence
                    .facts
                    .push(format!("unavailable geometry reference {handle}"));
                None
            }
            Some(handle) => Some(GeometryHandle {
                owner: "hyperpath".into(),
                handle: handle.into(),
                units: route.units.clone(),
            }),
            None => {
                issues.unresolved(&path, "autorouter output omitted route geometry handle");
                unknowns.push(format!("{path}/geometry_handle omitted"));
                None
            }
        };

        let grid_path = format!("{path}/exact_grid");
        let rejected_before = issues.rejected_fields.len();
        let parsed_grid = match &route.exact_grid {
            Some(text) => parse_exact_value(&grid_path, text, NumericDomain::PositiveGrid, issues),
            None => {
                issues.unknown(&grid_path, "autorouter output omitted exact routing grid");
                ParsedExactField::Unknown
            }
        };
        let (exact_grid, needs_review) = match parsed_grid {
            ParsedExactField::Exact(value) => (Some(value), false),
            ParsedExactField::Unknown => {
                let supplied = route
                    .exact_grid
                    .as_deref()
                    .is_some_and(|s| !s.trim().is_empty());
                let reason = if supplied {
                    "positivity is undecided"
                } else {
                    "omitted"
                };
                unknowns.push(format!("{grid_path} {reason}"));
                (None, supplied)
            }
            ParsedExactField::Rejected => {
                for issue in &issues.rejected_fields[rejected_before..] {
                    evidence
                        .facts
                        .push(format!("rejected {}: {}", issue.field, issue.detail));
                }
                (None, true)
            }
        };

        let status = match route.status {
            EdaRouteStatus::Lossy => {
                issues.lossy(&path, "autorouter output is a lossy sampled route");
                EdaHandoffStatus::NeedsReview
            }
            EdaRouteStatus::Missing => EdaHandoffStatus::Unknown,
            _ if needs_review => EdaHandoffStatus::NeedsReview,
            EdaRouteStatus::Exact if geometry.is_some() && exact_grid.is_some() => {
                EdaHandoffStatus::Exact
            }
            EdaRouteStatus::Certified if geometry.is_some() => EdaHandoffStatus::Certified,
            _ => EdaHandoffStatus::Unknown,
        };
        issues.parsed(
            &path,
            "autorouter output retained as hyperpath route handoff",
        );
        handoffs.push(RouteGeometryHandoff {
            owner: "hyperpath".into(),
            route_id: route.route_id.clone(),
            net: route.net.clone(),
            geometry,
            exact_grid,
            status,
            evidence,
            unknowns,
        });
    }
}

/// Map declared fabrication readiness to a DRC handoff with the source notes and any review requirements.
fn import_fabrication(
    bundle: &EdaAuthoringBundle,
    handoffs: &mut Vec<DrcFabricationHandoff>,
    issues: &mut ImportIssueBuilder,
) {
    for artifact in &bundle.fabrication {
        let path = format!("fabrication/{}", artifact.artifact_id);
        if artifact.artifact_id.trim().is_empty() {
            issues.reject(
                "fabrication/<empty>/artifact_id",
                "fabrication artifact id is empty",
            );
            continue;
        }
        if artifact.format.trim().is_empty() {
            issues.reject(
                format!("{path}/format"),
                "fabrication artifact format is empty",
            );
            continue;
        }
        let (status, unknowns) = match artifact.readiness {
            EdaFabricationReadiness::Ready => (EdaHandoffStatus::Certified, Vec::new()),
            EdaFabricationReadiness::NeedsReview => {
                issues.review(&path, "fabrication output requires review before release");
                (EdaHandoffStatus::NeedsReview, Vec::new())
            }
            EdaFabricationReadiness::Failed => {
                issues.reject(&path, "fabrication output reports failed readiness");
                (EdaHandoffStatus::Rejected, Vec::new())
            }
            EdaFabricationReadiness::Unknown => {
                issues.unknown(&path, "fabrication output readiness is unknown");
                (
                    EdaHandoffStatus::Unknown,
                    vec![format!("{path}/readiness unknown")],
                )
            }
        };
        issues.parsed(&path, "fabrication artifact retained as hyperdrc handoff");
        let mut evidence = PartQueryEvidence::from_fact(
            bundle.source.clone(),
            format!("fabrication artifact {} imported", artifact.artifact_id),
        );
        evidence.facts.extend(artifact.notes.iter().cloned());
        handoffs.push(DrcFabricationHandoff {
            owner: "hyperdrc".into(),
            artifact_id: artifact.artifact_id.clone(),
            format: artifact.format.clone(),
            process: artifact.process.clone(),
            readiness: artifact.readiness,
            status,
            evidence,
            unknowns,
        });
    }
}

/// Local classification of a single numeric source field.
#[derive(Clone, Debug, PartialEq)]
enum ParsedExactField {
    /// A numeric token accepted by Hyperreal.
    Exact(
        /// The decoded exact scalar before applying source unit metadata.
        Real,
    ),
    /// Source omitted the value, supplied blank text or its required domain was undecided.
    Unknown,
    /// A present token failed numeric parsing or a required domain check.
    Rejected,
}

/// Mathematical domain required by the consumer of a parsed source number.
#[derive(Clone, Copy, PartialEq, Eq)]
enum NumericDomain {
    /// Any exact scalar accepted by the source-number parser.
    Scalar,
    /// A route spacing whose strict order relative to zero must be positive.
    PositiveGrid,
}

/// Classify an optional numeric source field and update the import audit.
fn parse_exact_field(
    field_path: &str,
    field: &EdaExactField,
    issues: &mut ImportIssueBuilder,
) -> ParsedExactField {
    let Some(value) = field.value.as_ref() else {
        issues.unknown(field_path, "exact field omitted by source");
        return ParsedExactField::Unknown;
    };
    parse_exact_value(field_path, value, NumericDomain::Scalar, issues)
}

/// Attribute an empty field, a source-format rejection or a Hyperreal parse failure
/// to its field path. Preserve the scalar cause when exact parsing fails. A
/// scientific literal that Hyperreal retains as a lazy exact power is admissible.
fn parse_exact_value(
    field_path: &str,
    value: &str,
    domain: NumericDomain,
    issues: &mut ImportIssueBuilder,
) -> ParsedExactField {
    let trimmed = value.trim();
    if trimmed.is_empty() {
        issues.unknown(field_path, "exact field was present but empty");
        return ParsedExactField::Unknown;
    }
    if trimmed.eq_ignore_ascii_case("nan")
        || trimmed.eq_ignore_ascii_case("inf")
        || trimmed.eq_ignore_ascii_case("infinity")
        || trimmed.contains('_')
    {
        issues.reject(
            field_path,
            "numeric field is not an exact decimal/rational token",
        );
        return ParsedExactField::Rejected;
    }
    match trimmed.parse::<Real>() {
        Ok(value) => {
            if domain == NumericDomain::PositiveGrid {
                match grid_sign(&value) {
                    Some(std::cmp::Ordering::Greater) => {}
                    Some(_) => {
                        issues.reject(field_path, "routing grid spacing must be strictly positive");
                        return ParsedExactField::Rejected;
                    }
                    None => {
                        issues.review(field_path, "routing grid positivity is undecided");
                        return ParsedExactField::Unknown;
                    }
                }
            }
            issues.parsed(field_path, "numeric field parsed as exact Real");
            ParsedExactField::Exact(value)
        }
        Err(problem) => {
            issues.rejected_fields.push(ImportIssue {
                field: field_path.into(),
                kind: ImportIssueKind::Numeric(problem),
                detail: format!("exact scalar parser returned {problem}"),
            });
            ParsedExactField::Rejected
        }
    }
}

/// One successfully parsed component of a footprint expression.
#[derive(Clone, Debug, PartialEq)]
struct FootprintParameter {
    /// Trimmed key from the source token.
    key: String,
    /// Exact scalar or literal source text.
    value: AssertionValue,
    /// Optional suffix on a numeric parameter.
    unit: Option<String>,
}

/// Parse a family followed by comma-separated key=value parameters. A failed parameter prevents publication of the footprint.
fn parse_footprint_expression(
    expression: &str,
    issues: &mut ImportIssueBuilder,
) -> Option<(String, Vec<FootprintParameter>)> {
    let trimmed = expression.trim();
    let (family, rest) = trimmed.split_once(':').unwrap_or((trimmed, ""));
    let family = family.trim();
    if family.is_empty() {
        issues.reject("footprint/family", "footprint family is empty");
        return None;
    }

    let mut parameters = Vec::new();
    for token in rest.split(',').filter(|token| !token.trim().is_empty()) {
        let Some((key, value)) = token.split_once('=') else {
            issues.reject(
                format!("footprint/{token}"),
                "footprint parameter must be key=value",
            );
            return None;
        };
        let key = key.trim();
        let value = value.trim();
        if key.is_empty() || value.is_empty() {
            issues.reject(
                format!("footprint/{token}"),
                "footprint parameter key and value must be non-empty",
            );
            return None;
        }

        if starts_like_number(value) {
            let (number, unit) = split_number_and_unit(value);
            let field_path = format!("footprint/{key}");
            match parse_exact_value(&field_path, number, NumericDomain::Scalar, issues) {
                ParsedExactField::Exact(value) => parameters.push(FootprintParameter {
                    key: key.into(),
                    value: AssertionValue::exact_scalar(value),
                    unit,
                }),
                ParsedExactField::Unknown | ParsedExactField::Rejected => return None,
            }
        } else {
            parameters.push(FootprintParameter {
                key: key.into(),
                value: AssertionValue::Text(value.into()),
                unit: None,
            });
            issues.parsed(
                format!("footprint/{key}"),
                "text footprint parameter retained verbatim",
            );
        }
    }
    Some((family.into(), parameters))
}

/// Audit both supplied bounds and return their ordered closed envelope when certified. A lone bound requires review.
fn parse_pin_voltage(
    path: &str,
    pin: &EdaPackagePin,
    issues: &mut ImportIssueBuilder,
) -> Option<VoltageEnvelope> {
    let mut parse_bound = |token, label| {
        parse_exact_value(
            &format!("{path}/{label}"),
            token,
            NumericDomain::Scalar,
            issues,
        )
    };
    let min = pin
        .voltage_min
        .as_deref()
        .map(|s| (s, parse_bound(s, "voltage_min")));
    let max = pin
        .voltage_max
        .as_deref()
        .map(|s| (s, parse_bound(s, "voltage_max")));
    match (min, max) {
        (
            Some((min_token, ParsedExactField::Exact(min))),
            Some((max_token, ParsedExactField::Exact(max))),
        ) => match VoltageEnvelope::new(min, max) {
            Ok(voltage) => Some(voltage),
            Err(error) => {
                let destination = if matches!(error, PartsError::UndecidedIntervalOrder { .. }) {
                    &mut issues.review_requirements
                } else {
                    &mut issues.rejected_fields
                };
                destination.push(ImportIssue {
                    field: path.into(),
                    detail: format!("pin voltage interval construction returned {error:?}"),
                    kind: ImportIssueKind::VoltageInterval {
                        endpoints: Box::new([min_token.to_owned(), max_token.to_owned()]),
                        error,
                    },
                });
                None
            }
        },
        (Some(_), None) | (None, Some(_)) => {
            issues.review(path, "pin supplied only one voltage bound");
            None
        }
        _ => None,
    }
}

/// Recognize a leading ASCII digit, sign or decimal point to select numeric footprint parsing.
fn starts_like_number(value: &str) -> bool {
    value
        .chars()
        .next()
        .is_some_and(|ch| ch.is_ascii_digit() || matches!(ch, '+' | '-' | '.'))
}

/// Split an attached unit from its ASCII numeric prefix. An adjacent `e` or `E`
/// followed by a digit or sign belongs to the number and is validated by Hyperreal.
/// Thus `1e-3mm` has unit `mm`, `3eV` has unit `eV`, and whitespace forces a unit
/// boundary. Malformed numeric continuations stay in the token for rejection.
fn split_number_and_unit(value: &str) -> (&str, Option<String>) {
    let bytes = value.as_bytes();
    let numeric_end = value
        .bytes()
        .enumerate()
        .take_while(|(index, byte)| {
            byte.is_ascii_digit()
                || matches!(byte, b'+' | b'-' | b'.' | b'/')
                || (matches!(byte, b'e' | b'E')
                    && bytes
                        .get(index + 1)
                        .is_some_and(|b| b.is_ascii_digit() || matches!(b, b'+' | b'-')))
        })
        .count();
    let (number, unit) = value.split_at(numeric_end);
    let unit = unit.trim();
    if unit.is_empty() {
        (number, None)
    } else {
        (number, Some(unit.into()))
    }
}

/// Attach an imported assertion value and optional unit to its source with an empty condition list.
fn general_assertion(
    key: impl Into<String>,
    value: AssertionValue,
    unit: Option<String>,
    source: SourceRef,
) -> PartAssertion {
    PartAssertion::General(Box::new(GeneralPartAssertion {
        key: key.into(),
        value,
        unit,
        conditions: Vec::new(),
        confidence: AssertionConfidence::Imported,
        source,
        revision: None,
    }))
}

/// Accumulate field-level evidence and qualifications for one attributed bundle.
#[derive(Clone, Debug)]
struct ImportIssueBuilder {
    /// Origin attached to the completed report.
    source: SourceRef,
    /// Count of unknown fields, each with one entry in the review list.
    unknown_field_count: usize,
    /// Accepted source fields and imported records.
    parsed_assertions: Vec<ImportIssue>,
    /// Unusable fields with their original record paths.
    rejected_fields: Vec<ImportIssue>,
    /// Source operations or artifacts that reduce fidelity.
    lossy_conversions: Vec<ImportIssue>,
    /// References whose targets could not be supplied.
    unresolved_references: Vec<ImportIssue>,
    /// All unknown-field and independent review reasons.
    review_requirements: Vec<ImportIssue>,
    /// Human-readable intake notes retained in the final report.
    warnings: Vec<String>,
}

/// Record diagnostics, classify the bundle and transfer the report to its consumer.
impl ImportIssueBuilder {
    /// Reserve the estimated parsed-entry count and start empty qualification lists.
    fn new(source: SourceRef, expected_issue_count: usize) -> Self {
        Self {
            source,
            unknown_field_count: 0,
            parsed_assertions: Vec::with_capacity(expected_issue_count),
            rejected_fields: Vec::new(),
            lossy_conversions: Vec::new(),
            unresolved_references: Vec::new(),
            review_requirements: Vec::new(),
            warnings: vec![
                "EDA authoring intake records parsed facts, reported unknowns and downstream owners".into(),
            ],
        }
    }

    /// Record an accepted field or source record.
    fn parsed(&mut self, field: impl Into<String>, detail: impl Into<String>) {
        self.parsed_assertions.push(ImportIssue {
            field: field.into(),
            kind: ImportIssueKind::Parsed,
            detail: detail.into(),
        });
    }

    /// Record a field that could not be admitted.
    fn reject(&mut self, field: impl Into<String>, detail: impl Into<String>) {
        self.rejected_fields.push(ImportIssue {
            field: field.into(),
            kind: ImportIssueKind::Rejected,
            detail: detail.into(),
        });
    }

    /// Record a loss of source fidelity.
    fn lossy(&mut self, field: impl Into<String>, detail: impl Into<String>) {
        self.lossy_conversions.push(ImportIssue {
            field: field.into(),
            kind: ImportIssueKind::LossyConversion,
            detail: detail.into(),
        });
    }

    /// Record a missing reference or handle.
    fn unresolved(&mut self, field: impl Into<String>, detail: impl Into<String>) {
        self.unresolved_references.push(ImportIssue {
            field: field.into(),
            kind: ImportIssueKind::UnresolvedReference,
            detail: detail.into(),
        });
    }

    /// Attach a reason requiring independent review.
    fn review(&mut self, field: impl Into<String>, detail: impl Into<String>) {
        self.review_requirements.push(ImportIssue {
            field: field.into(),
            kind: ImportIssueKind::ReviewRequired,
            detail: detail.into(),
        });
    }

    /// Count an omitted or blank field and retain its reason in the review list.
    fn unknown(&mut self, field: impl Into<String>, detail: impl Into<String>) {
        self.unknown_field_count += 1;
        self.review(field, detail);
    }

    /// Reject empty intake. Classify missing facts alone separately from additional review, rejection, loss or unresolved references.
    fn status(&self, imported_any: bool) -> EdaIntakeStatus {
        if !imported_any || self.parsed_assertions.is_empty() {
            return EdaIntakeStatus::Rejected;
        }
        if !self.rejected_fields.is_empty()
            || !self.lossy_conversions.is_empty()
            || !self.unresolved_references.is_empty()
            || !self.review_requirements.is_empty()
        {
            if self.unknown_field_count > 0
                && self.review_requirements.len() == self.unknown_field_count
                && self.rejected_fields.is_empty()
                && self.lossy_conversions.is_empty()
                && self.unresolved_references.is_empty()
            {
                EdaIntakeStatus::AcceptedWithUnknowns
            } else {
                EdaIntakeStatus::NeedsReview
            }
        } else {
            EdaIntakeStatus::Accepted
        }
    }

    /// Move the evidence lists and supplied object counts into the attributed import report.
    fn finish(self, imported_family_count: usize, imported_variant_count: usize) -> ImportReport {
        ImportReport {
            source: self.source,
            target: ImportTargetKind::Custom("tscircuit-authoring".into()),
            imported_family_count,
            imported_variant_count,
            unknown_field_count: self.unknown_field_count,
            parsed_assertions: self.parsed_assertions,
            rejected_fields: self.rejected_fields,
            lossy_conversions: self.lossy_conversions,
            stale_sources: Vec::new(),
            unresolved_references: self.unresolved_references,
            license_notes: Vec::new(),
            review_requirements: self.review_requirements,
            warnings: self.warnings,
        }
    }
}
