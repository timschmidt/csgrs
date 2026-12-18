//! Part family, variant, import, and query graph.

use std::collections::BTreeMap;

use crate::{
    Capability, CompatibilityRelation, ConnectionDecision, ElectricalPolarity, Interface,
    ManufacturingRoute, PartAspect, PartAssertion, PartConstraint, PartId, PartQuery, PartsError,
    PartsResult, PinFunction, ProcessCapability, QueryCandidate, QueryEvidence, QueryMatchStatus,
    QueryResult, QueryUnknown, Relationship, RevisionId, SourceRef, Terminal, TerminalId,
    ToolCapability, VariantId,
};

/// Evidence attached to query results and compatibility edges.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PartQueryEvidence {
    /// Sources consulted.
    pub sources: Vec<SourceRef>,
    /// Fact strings supplied by sources or recorded by the query that used them.
    pub facts: Vec<String>,
}

/// Query result with explicit evidence.
#[derive(Clone, Debug, PartialEq)]
pub struct PartQueryResult<T> {
    /// Query decision or payload.
    pub value: T,
    /// Evidence used to produce the value.
    pub evidence: PartQueryEvidence,
}

/// External corpus/import family.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ImportTargetKind {
    /// KiCad symbols, footprints, boards, or database-library rows.
    KiCad,
    /// LibrePCB symbol/component/package/device elements.
    LibrePcb,
    /// Altium database-library style rows.
    Altium,
    /// NopSCADlib vitamin/assembly/module data.
    NopScadLib,
    /// Replimat parts, techniques, tools, or progress pages.
    Replimat,
    /// Distributor or component-search snapshot.
    Distributor,
    /// BSDL package/pin/boundary-scan data.
    Bsdl,
    /// LEF/DEF/OpenDB/GDS-derived IC metadata.
    IcLayout,
    /// STEP/WRL/SCAD/STL model artifact.
    ModelArtifact,
    /// Source-specific target.
    Custom(
        /// Source-specific import target label.
        String,
    ),
}

/// Kind of import issue retained in an audit report.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ImportIssueKind {
    /// Parsed and accepted field.
    Parsed,
    /// Field rejected by a source-format or metadata rule.
    Rejected,
    /// The exact scalar parser could not produce a value for this field.
    /// Inspect the cause to distinguish malformed syntax, a zero denominator
    /// and a resource refusal.
    Numeric(
        /// Original failure returned by Hyperreal for the supplied token.
        hyperreal::Problem,
    ),
    /// Both pin voltage endpoints parsed. A proved reversal rejects the interval
    /// and an unresolved comparison places it in the review list.
    VoltageInterval {
        /// Original lower and upper tokens, respectively, for inspection or retry.
        endpoints: Box<[String; 2]>,
        /// Construction diagnostic for this pin's voltage interval.
        error: PartsError,
    },
    /// Lossy conversion.
    LossyConversion,
    /// Stale source or cache.
    StaleSource,
    /// Unresolved reference.
    UnresolvedReference,
    /// License/provenance note.
    LicenseNote,
    /// Human review requirement.
    ReviewRequired,
}

/// Field-level importer issue.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ImportIssue {
    /// Source field or object path.
    pub field: String,
    /// Issue kind.
    pub kind: ImportIssueKind,
    /// Human-readable detail.
    pub detail: String,
}

/// Import audit summary for external part libraries.
#[derive(Clone, Debug, PartialEq)]
pub struct ImportReport {
    /// Import source.
    pub source: SourceRef,
    /// Import target family.
    pub target: ImportTargetKind,
    /// Number of part families imported.
    pub imported_family_count: usize,
    /// Number of variants imported.
    pub imported_variant_count: usize,
    /// Number of fields deliberately retained as explicit unknowns.
    pub unknown_field_count: usize,
    /// Parsed source fields.
    pub parsed_assertions: Vec<ImportIssue>,
    /// Fields excluded from the import, including scalar parse failures.
    /// A numeric resource refusal qualifies the attempt to read the field.
    pub rejected_fields: Vec<ImportIssue>,
    /// Lossy conversions kept explicit.
    pub lossy_conversions: Vec<ImportIssue>,
    /// Stale or freshness-sensitive sources.
    pub stale_sources: Vec<ImportIssue>,
    /// Unresolved references.
    pub unresolved_references: Vec<ImportIssue>,
    /// License/provenance notes.
    pub license_notes: Vec<ImportIssue>,
    /// Human review requirements.
    pub review_requirements: Vec<ImportIssue>,
    /// Human-readable warnings.
    pub warnings: Vec<String>,
}

/// A part family such as a resistor, connector series, package family, or BOM item.
#[derive(Clone, Debug, PartialEq)]
pub struct PartFamily {
    /// Stable key used in the graph’s ordered family index.
    id: PartId,
    /// Display label searched verbatim by [`PartConstraint::FamilyNameContains`].
    name: String,
    /// Variants ordered by their stable identities.
    variants: BTreeMap<VariantId, PartVariant>,
}

/// A concrete or semi-concrete part variant.
#[derive(Clone, Debug, PartialEq)]
pub struct PartVariant {
    /// Stable key within the containing family.
    id: VariantId,
    /// Optional source revision for this specific variant.
    revision: Option<RevisionId>,
    /// Attributed facts in insertion order, including explicitly unknown values.
    assertions: Vec<PartAssertion>,
    /// Declared source aspects in insertion order.
    aspects: Vec<PartAspect>,
    /// Terminal records keyed by ID for safe-connection lookup.
    terminals: BTreeMap<TerminalId, Terminal>,
    /// Named groups of terminal references.
    interfaces: Vec<Interface>,
    /// Referenced family IDs in insertion order.
    subparts: Vec<PartId>,
    /// Process capabilities associated with this variant.
    processes: Vec<ProcessCapability>,
}

/// Queryable source-attributed part graph.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PartGraph {
    /// Part families indexed by stable ID.
    families: BTreeMap<PartId, PartFamily>,
    /// Recorded compatibility facts in insertion order.
    compatibility: Vec<CompatibilityRelation>,
    /// General part-to-part relationships in insertion order.
    relationships: Vec<Relationship>,
    /// Typed capabilities searched by tool and by input/output handle.
    capabilities: Vec<Capability>,
    /// Recorded manufacturing routes in insertion order.
    routes: Vec<ManufacturingRoute>,
    /// Tool capability records supplied to the graph.
    tools: Vec<ToolCapability>,
    /// Attributed audit reports for imported source data.
    imports: Vec<ImportReport>,
}

impl PartQueryEvidence {
    /// Creates evidence from one source and one fact.
    pub fn from_fact(source: SourceRef, fact: impl Into<String>) -> Self {
        Self {
            sources: vec![source],
            facts: vec![fact.into()],
        }
    }
}

impl PartFamily {
    /// Creates an empty part family.
    pub fn new(id: PartId, name: impl Into<String>) -> Self {
        Self {
            id,
            name: name.into(),
            variants: BTreeMap::new(),
        }
    }

    /// Returns the family id.
    pub const fn id(&self) -> &PartId {
        &self.id
    }

    /// Returns the display name.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Inserts or replaces a variant.
    pub fn insert_variant(&mut self, variant: PartVariant) {
        self.variants.insert(variant.id.clone(), variant);
    }

    /// Returns a variant by id.
    pub fn variant(&self, id: &VariantId) -> Option<&PartVariant> {
        self.variants.get(id)
    }

    /// Borrow every variant in ascending variant-ID order.
    pub fn variants(&self) -> impl Iterator<Item = &PartVariant> {
        self.variants.values()
    }
}

impl PartVariant {
    /// Creates a variant with optional revision.
    pub fn new(id: VariantId, revision: Option<RevisionId>) -> Self {
        Self {
            id,
            revision,
            assertions: Vec::new(),
            aspects: Vec::new(),
            terminals: BTreeMap::new(),
            interfaces: Vec::new(),
            subparts: Vec::new(),
            processes: Vec::new(),
        }
    }

    /// Returns the variant id.
    pub const fn id(&self) -> &VariantId {
        &self.id
    }

    /// Returns the optional revision id.
    pub const fn revision(&self) -> Option<&RevisionId> {
        self.revision.as_ref()
    }

    /// Adds a source-attributed assertion.
    pub fn add_assertion(&mut self, assertion: PartAssertion) {
        self.assertions.push(assertion);
    }

    /// Adds a part aspect.
    pub fn add_aspect(&mut self, aspect: PartAspect) {
        self.aspects.push(aspect);
    }

    /// Insert the terminal by its ID, replacing any earlier record with that ID.
    pub fn add_terminal(&mut self, terminal: Terminal) {
        self.terminals.insert(terminal.id().clone(), terminal);
    }

    /// Adds an interface.
    pub fn add_interface(&mut self, interface: Interface) {
        self.interfaces.push(interface);
    }

    /// Adds a subpart family reference.
    pub fn add_subpart(&mut self, part: PartId) {
        self.subparts.push(part);
    }

    /// Append a process statement to this variant. Graph-wide target lookup uses
    /// the separate records inserted by [`PartGraph::add_capability`].
    pub fn add_process(&mut self, process: ProcessCapability) {
        self.processes.push(process);
    }

    /// Borrow this variant's process statements in the order supplied to [`Self::add_process`].
    pub fn processes(&self) -> &[ProcessCapability] {
        &self.processes
    }

    /// Returns a terminal by id.
    pub fn terminal(&self, id: &TerminalId) -> Option<&Terminal> {
        self.terminals.get(id)
    }

    /// Returns assertions.
    pub fn assertions(&self) -> &[PartAssertion] {
        &self.assertions
    }

    /// Returns aspects.
    pub fn aspects(&self) -> &[PartAspect] {
        &self.aspects
    }

    /// Returns interfaces.
    pub fn interfaces(&self) -> &[Interface] {
        &self.interfaces
    }

    /// Returns subpart ids.
    pub fn subparts(&self) -> &[PartId] {
        &self.subparts
    }
}

impl PartGraph {
    /// Inserts or replaces a family.
    pub fn insert_family(&mut self, family: PartFamily) {
        self.families.insert(family.id.clone(), family);
    }

    /// Returns a family by id.
    pub fn family(&self, id: &PartId) -> Option<&PartFamily> {
        self.families.get(id)
    }

    /// Records a compatibility relation.
    pub fn add_compatibility(&mut self, relation: CompatibilityRelation) {
        self.compatibility.push(relation);
    }

    /// Records a general relationship.
    pub fn add_relationship(&mut self, relationship: Relationship) {
        self.relationships.push(relationship);
    }

    /// Records a typed process capability.
    pub fn add_capability(&mut self, capability: Capability) {
        self.capabilities.push(capability);
    }

    /// Records a manufacturing route.
    pub fn add_manufacturing_route(&mut self, route: ManufacturingRoute) {
        self.routes.push(route);
    }

    /// Records a tool capability.
    pub fn add_tool(&mut self, tool: ToolCapability) {
        self.tools.push(tool);
    }

    /// Records an import report.
    pub fn add_import_report(&mut self, report: ImportReport) {
        self.imports.push(report);
    }

    /// Returns import reports.
    pub fn import_reports(&self) -> &[ImportReport] {
        &self.imports
    }

    /// Returns compatibility relations.
    pub fn compatibility(&self) -> &[CompatibilityRelation] {
        &self.compatibility
    }

    /// Returns general relationships.
    pub fn relationships(&self) -> &[Relationship] {
        &self.relationships
    }

    /// Returns typed process capabilities.
    pub fn capabilities(&self) -> &[Capability] {
        &self.capabilities
    }

    /// Returns manufacturing routes.
    pub fn manufacturing_routes(&self) -> &[ManufacturingRoute] {
        &self.routes
    }

    /// Finds typed capabilities by tool handle.
    pub fn capabilities_for_tool(&self, tool: &str) -> Vec<&Capability> {
        self.capabilities
            .iter()
            .filter(|capability| capability.tool.handle == tool)
            .collect()
    }

    /// Collect every declaration with this exact input or output handle in insertion order.
    /// Each record retains its operating envelope, review status and evidence.
    pub fn capabilities_for_target(&self, target: &str) -> Vec<&Capability> {
        self.matching_capabilities(target).collect()
    }

    /// Visit each matching declaration once, even if several roles reference the handle.
    fn matching_capabilities<'a>(&'a self, target: &str) -> impl Iterator<Item = &'a Capability> {
        self.capabilities.iter().filter(move |capability| {
            capability.inputs.iter().any(|input| input.handle == target)
                || capability
                    .outputs
                    .iter()
                    .any(|output| output.handle == target)
        })
    }

    /// Test for a declaration of this input or output handle, stopping at the first match
    /// without allocating a collection.
    pub fn has_capability_target(&self, target: &str) -> bool {
        self.matching_capabilities(target).next().is_some()
    }

    /// Select families satisfying every constraint, stopping at the first failure per family.
    /// Name and ID substrings are case-sensitive and score ten points each. Interface and
    /// geometry presence score five each and may be witnessed by different variants.
    /// A geometry match retains the first known nonblank handle and its source.
    ///
    /// Each graph-wide capability target scores three points. Its first declaration in
    /// insertion order supplies the candidate's sources and facts, with the tool, process
    /// and review status recorded in the notes. An exact match establishes the presence
    /// of the requested metadata. Use [`Self::capabilities_for_target`] to inspect all
    /// applicable declarations and their conditions.
    ///
    /// Repeated constraints score separately. All matches for one query therefore
    /// tie and appear in ascending family ID order. An empty query selects every
    /// family at zero. Unsupported constraints and unusable shape assertions
    /// can yield unknowns alongside matches. An empty result with no specific unknown
    /// gets a general no-match reason.
    pub fn query_parts(&self, query: &PartQuery) -> QueryResult<PartId> {
        let mut unknowns = Vec::new();
        let mut candidates = Vec::new();
        // Capability targets describe graph-global manufacturing facts. Compile
        // those constraints once before visiting candidate families instead of
        // rescanning (and allocating a match vector from) the capability graph
        // for every family.
        let capability_matches: Vec<_> = query
            .constraints
            .iter()
            .filter_map(|constraint| match constraint {
                PartConstraint::HasCapabilityTarget(target) => {
                    Some(self.matching_capabilities(target).next())
                }
                _ => None,
            })
            .collect();
        for family in self.families.values() {
            // A Vec occupies at most isize::MAX bytes. Each constraint occupies
            // at least as many bytes as the largest score increment (ten).
            let mut rank = 0;
            let mut notes = Vec::new();
            let mut evidence = PartQueryEvidence::default();
            let mut matched = true;
            let mut capability_matches = capability_matches.iter();
            for constraint in &query.constraints {
                match constraint {
                    PartConstraint::FamilyNameContains(needle) => {
                        if family.name.contains(needle) {
                            rank += 10;
                            notes.push(format!("family name contains {needle}"));
                        } else {
                            matched = false;
                        }
                    }
                    PartConstraint::PartIdContains(needle) => {
                        if family.id.as_str().contains(needle) {
                            rank += 10;
                            notes.push(format!("part id contains {needle}"));
                        } else {
                            matched = false;
                        }
                    }
                    PartConstraint::HasInterface => {
                        if family
                            .variants()
                            .any(|variant| !variant.interfaces().is_empty())
                        {
                            rank += 5;
                            notes.push("variant exposes interface".into());
                        } else {
                            matched = false;
                        }
                    }
                    PartConstraint::HasGeometry => {
                        let mut has_shape_assertion = false;
                        let handle = family
                            .variants()
                            .flat_map(PartVariant::assertions)
                            .find_map(|assertion| {
                                let PartAssertion::ShapeHandle(shape) = assertion else {
                                    return None;
                                };
                                has_shape_assertion = true;
                                shape
                                    .value()
                                    .filter(|handle| !handle.trim().is_empty())
                                    .map(|handle| (shape.source(), handle))
                            });
                        if let Some((source, handle)) = handle {
                            rank += 5;
                            notes.push("variant has geometry assertion".into());
                            evidence.sources.push(source.clone());
                            evidence.facts.push(format!("geometry handle {handle}"));
                        } else {
                            if has_shape_assertion {
                                unknowns.push(QueryUnknown {
                                    field: format!("{}/geometry", family.id.as_str()),
                                    reason: "shape assertion supplied no usable handle".into(),
                                });
                            }
                            matched = false;
                        }
                    }
                    PartConstraint::HasCapabilityTarget(target) => {
                        if let Some(claim) = capability_matches
                            .next()
                            .expect("each capability constraint is precompiled")
                        {
                            rank += 3;
                            notes.push(format!("capability target {target} exists"));
                            notes.push(format!(
                                "{target} declared by {} using {} ({:?})",
                                claim.tool.handle, claim.process.handle, claim.status
                            ));
                            evidence.sources.extend_from_slice(&claim.evidence.sources);
                            evidence.facts.extend_from_slice(&claim.evidence.facts);
                        } else {
                            matched = false;
                        }
                    }
                    PartConstraint::Custom(field) => {
                        unknowns.push(QueryUnknown {
                            field: field.clone(),
                            reason: "custom query constraint requires an adapter".into(),
                        });
                        matched = false;
                    }
                }
                if !matched {
                    break;
                }
            }
            if matched {
                candidates.push(QueryCandidate {
                    value: family.id.clone(),
                    rank,
                    evidence: QueryEvidence {
                        evidence,
                        status: QueryMatchStatus::ExactMatch,
                        notes,
                    },
                });
            }
        }
        candidates.sort_by(|left, right| {
            right
                .rank
                .cmp(&left.rank)
                .then_with(|| left.value.as_str().cmp(right.value.as_str()))
        });
        if candidates.is_empty() && unknowns.is_empty() {
            unknowns.push(QueryUnknown {
                field: "part-query".into(),
                reason: "no part family satisfied all constraints".into(),
            });
        }
        QueryResult {
            candidates,
            unknowns,
            conflicts: Vec::new(),
        }
    }

    /// Returns recorded tool capabilities.
    pub fn tools(&self) -> &[ToolCapability] {
        &self.tools
    }

    /// Look up two variant terminals and classify their connection, retaining the
    /// two polarities as evidence. A missing family, variant or terminal returns
    /// the corresponding lookup error. This decision covers the recorded polarity
    /// and, for power pairs, voltage intersection. When both power terminals supply
    /// bounds, a proved reversal returns [`PartsError::InvalidVoltageEnvelope`].
    ///
    /// A package no-connect declaration rules out the connection. Shield, thermal,
    /// differential and source-specific roles require additional wiring information.
    /// The evidence retains each imported role and its source.
    /// Ground pairs and ordinary signal/passive pairs are safe. Power-to-ground is unsafe.
    /// Two power terminals use closed voltage envelopes. Overlap, including
    /// contact, is safe and disjointness is unsafe. Missing bounds, unresolved
    /// overlap and unhandled polarity combinations yield [`ConnectionDecision::Unknown`].
    ///
    /// ```
    /// use hyperparts::{ConnectionDecision, PartGraph, PartId, PartQueryResult, PartsError, PartsResult, TerminalId, VariantId};
    /// let graph = PartGraph::default();
    /// let part = PartId::new("board")?;
    /// let variant = VariantId::new("A")?;
    /// let terminal = TerminalId::new("vcc")?;
    /// let pin = (&part, &variant, &terminal);
    /// let result: PartsResult<PartQueryResult<ConnectionDecision>> = graph.safe_connection(pin, pin);
    /// assert_eq!(result, Err(PartsError::MissingPart));
    /// # Ok::<(), PartsError>(())
    /// ```
    pub fn safe_connection(
        &self,
        left: (&PartId, &VariantId, &TerminalId),
        right: (&PartId, &VariantId, &TerminalId),
    ) -> PartsResult<PartQueryResult<ConnectionDecision>> {
        let left_terminal = self.lookup_terminal(left)?;
        let right_terminal = self.lookup_terminal(right)?;
        let mut evidence = PartQueryEvidence::default();
        let polarities = (left_terminal.polarity(), right_terminal.polarity());
        evidence.facts.push(format!(
            "left polarity={:?}, right polarity={:?}",
            polarities.0, polarities.1
        ));

        let mut no_connect = false;
        let mut differential = false;
        for (side, terminal) in [("left", left_terminal), ("right", right_terminal)] {
            if let Some((role, source)) = terminal.pin_function() {
                evidence.sources.push(source.clone());
                evidence.facts.push(format!(
                    "{side} terminal {} function={role:?}",
                    terminal.id().as_str()
                ));
                no_connect |= *role == PinFunction::NoConnect;
                differential |= matches!(role, PinFunction::Differential(_));
            }
        }

        let value = match polarities {
            _ if no_connect => ConnectionDecision::Unsafe,
            _ if differential => ConnectionDecision::Unknown,
            (ElectricalPolarity::Ground, ElectricalPolarity::Ground) => ConnectionDecision::Safe,
            (ElectricalPolarity::Power, ElectricalPolarity::Ground)
            | (ElectricalPolarity::Ground, ElectricalPolarity::Power) => ConnectionDecision::Unsafe,
            (ElectricalPolarity::Power, ElectricalPolarity::Power) => {
                match (left_terminal.voltage(), right_terminal.voltage()) {
                    (Some(left_voltage), Some(right_voltage)) => {
                        match crate::predicate::closed_intervals_overlap(
                            &left_voltage.min,
                            &left_voltage.max,
                            &right_voltage.min,
                            &right_voltage.max,
                        )? {
                            Some(true) => ConnectionDecision::Safe,
                            Some(false) => ConnectionDecision::Unsafe,
                            None => ConnectionDecision::Unknown,
                        }
                    }
                    _ => ConnectionDecision::Unknown,
                }
            }
            (ElectricalPolarity::Signal, ElectricalPolarity::Signal)
            | (ElectricalPolarity::Passive, ElectricalPolarity::Passive)
            | (ElectricalPolarity::Signal, ElectricalPolarity::Passive)
            | (ElectricalPolarity::Passive, ElectricalPolarity::Signal) => ConnectionDecision::Safe,
            _ => ConnectionDecision::Unknown,
        };

        Ok(PartQueryResult { value, evidence })
    }

    /// Resolve family, variant and terminal in order. Return the first missing level.
    fn lookup_terminal(&self, key: (&PartId, &VariantId, &TerminalId)) -> PartsResult<&Terminal> {
        let family = self.families.get(key.0).ok_or(PartsError::MissingPart)?;
        let variant = family.variant(key.1).ok_or(PartsError::MissingVariant)?;
        variant.terminal(key.2).ok_or(PartsError::MissingTerminal)
    }
}
