//! Select retained Specctra minima without modifying the input route.
//! Width checks use trace and arc metadata. Pairwise spacing additionally
//! requires exact straight segments and two effective clearance bounds.
//! Neither audit consumes a terminal approximation.

use std::cmp::Ordering;

use hyperlimit::{
    Escalation, PredicateOutcome, PredicatePolicy, RefinementNeed, Sign, classify_real_sign,
    compare_reals,
};
use hyperreal::Real;

use crate::pcb::{ClearanceStatus, NetId, TraceClearanceReport, TraceLayer, check_trace_clearance};
use crate::specctra::{
    SpecctraArcWireRecord, SpecctraImportError, SpecctraRouteRuleRecord, SpecctraRuleField,
    SpecctraTraceRecord, import_specctra_trace_record,
};
use crate::swept::{DimensionError, dimension_is_zero};

/// Kind of route item audited against retained Specctra route rules.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SpecctraRouteRuleItemKind {
    /// A straight wire/trace record.
    Trace,
    /// A retained circular-arc route record.
    Arc,
}

/// Discrete scope class used when selecting a retained route rule.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SpecctraRouteRuleScopeClass {
    /// Rule applies to every route item.
    Global,
    /// Rule applies to one layer.
    Layer,
    /// Rule applies to one net.
    Net,
    /// Rule applies to one net on one layer.
    NetLayer,
}

impl SpecctraRouteRuleScopeClass {
    /// Rank matching rules, giving net restrictions precedence over layer-only rules.
    fn specificity(self) -> u8 {
        match self {
            Self::Global => 0,
            Self::Layer => 1,
            Self::Net => 2,
            Self::NetLayer => 3,
        }
    }
}

/// Exact width certification status for one route item.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SpecctraRouteRuleWidthStatus {
    /// No retained route rule matched the item.
    NoApplicableRule,
    /// The route width was certified to satisfy the selected minimum width.
    Certified,
    /// The route width was certified below the selected minimum width.
    Violation,
    /// The effective minimum is known, but the wire may be narrower.
    Unknown {
        /// Proof needed to compare the admitted diameter with the minimum.
        needed: RefinementNeed,
        /// Last stage reached by that comparison.
        stage: Escalation,
    },
}

/// Exact pairwise clearance audit status for straight trace records.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SpecctraRouteRuleTraceClearanceStatus {
    /// At least one trace had no applicable retained route rule.
    NoApplicableRule,
    /// The pair was not applicable, for example same-net traces.
    NotApplicable,
    /// The traces overlap or touch before spacing can be considered.
    NoShortViolation,
    /// Exact trace clearance satisfied the retained effective clearance.
    CertifiedClear,
    /// Exact trace clearance violated the retained effective clearance.
    ClearanceViolation,
    /// Exact clearance comparison could not decide.
    Unknown,
}

impl From<ClearanceStatus> for SpecctraRouteRuleTraceClearanceStatus {
    /// Preserve the geometric outcome in the pair audit alongside its selected rule.
    fn from(status: ClearanceStatus) -> Self {
        match status {
            ClearanceStatus::NotApplicable => Self::NotApplicable,
            ClearanceStatus::CertifiedClear => Self::CertifiedClear,
            ClearanceStatus::ClearanceViolation => Self::ClearanceViolation,
            ClearanceStatus::NoShortViolation => Self::NoShortViolation,
            ClearanceStatus::Unknown => Self::Unknown,
        }
    }
}

/// Audit result for one route item against retained route rules.
#[derive(Clone, Debug, PartialEq)]
pub struct SpecctraRouteRuleItemAudit {
    /// Route item kind.
    pub item_kind: SpecctraRouteRuleItemKind,
    /// Zero-based index within the corresponding input slice.
    pub item_index: usize,
    /// Route item net.
    pub net: NetId,
    /// Route item layer.
    pub layer: TraceLayer,
    /// Exact route item width.
    pub width: Real,
    /// Selected highest-specificity rule scope, if any rule applied.
    pub selected_scope: Option<SpecctraRouteRuleScopeClass>,
    /// Indices of all retained rules in the selected highest-specificity scope.
    pub selected_rule_indices: Vec<usize>,
    /// Strongest exact clearance among selected rules.
    pub effective_clearance: Option<Real>,
    /// Strongest exact minimum width among selected rules.
    pub effective_width: Option<Real>,
    /// Exact width certification status.
    pub width_status: SpecctraRouteRuleWidthStatus,
}

/// Complete width audit in source order. The aggregate verdict refers to
/// the original input, including any unruled or unresolved items. Borrow
/// the rows with [`Self::items`]. Reaudit after changing a wire or a rule.
///
/// ```compile_fail,E0616
/// use hyperpath::SpecctraRouteRuleAudit;
/// fn remove_findings(mut audit: SpecctraRouteRuleAudit) {
///     audit.items.clear();
/// }
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct SpecctraRouteRuleAudit {
    /// Per-item audit records in trace order followed by arc order.
    items: Vec<SpecctraRouteRuleItemAudit>,
}

/// Pairwise exact clearance audit for two straight Specctra trace records.
#[derive(Clone, Debug, PartialEq)]
pub struct SpecctraRouteRuleTraceClearancePairAudit {
    /// First trace index.
    pub first_index: usize,
    /// Second trace index.
    pub second_index: usize,
    /// Exact retained clearance selected from the two effective route rules.
    pub required_clearance: Option<Real>,
    /// Exact PCB clearance report when both traces were ruled.
    pub clearance_report: Option<TraceClearanceReport>,
    /// Retained pairwise clearance status.
    pub status: SpecctraRouteRuleTraceClearanceStatus,
}

/// Complete straight-trace report. Inspect [`Self::widths`] separately
/// from [`Self::pairs`]. The aggregate decisions refer to the same input
/// snapshot, so changing the traces or rules requires a new audit.
///
/// ```compile_fail,E0616
/// use hyperpath::SpecctraRouteRuleTraceClearanceAudit;
/// fn remove_findings(mut audit: SpecctraRouteRuleTraceClearanceAudit) {
///     audit.pairs.clear();
/// }
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct SpecctraRouteRuleTraceClearanceAudit {
    /// Per-trace retained width/rule-selection audits.
    widths: SpecctraRouteRuleAudit,
    /// Pairwise trace clearance audits in lexicographic index order.
    pairs: Vec<SpecctraRouteRuleTraceClearancePairAudit>,
}

impl SpecctraRouteRuleTraceClearanceAudit {
    /// Borrow the width findings and selected minima used to check spacing.
    /// This includes a lone trace even when there are no pairs.
    pub fn widths(&self) -> &SpecctraRouteRuleAudit {
        &self.widths
    }

    /// Borrow every unordered trace pair in lexicographic index order,
    /// including exempt pairs and pairs with no applicable rule.
    pub fn pairs(&self) -> &[SpecctraRouteRuleTraceClearancePairAudit] {
        &self.pairs
    }

    /// Check only pair spacing. A missing rule on a pair yields false.
    /// With fewer than two traces this is true even for an unruled wire.
    pub fn all_clearances_certified(&self) -> bool {
        self.pairs.iter().all(|pair| {
            matches!(
                pair.status,
                SpecctraRouteRuleTraceClearanceStatus::CertifiedClear
                    | SpecctraRouteRuleTraceClearanceStatus::NotApplicable
            )
        })
    }

    /// Return the first pair with a reported clearance violation or no-short violation.
    pub fn first_clearance_violation(&self) -> Option<&SpecctraRouteRuleTraceClearancePairAudit> {
        self.pairs.iter().find(|pair| {
            matches!(
                pair.status,
                SpecctraRouteRuleTraceClearanceStatus::ClearanceViolation
                    | SpecctraRouteRuleTraceClearanceStatus::NoShortViolation
            )
        })
    }

    /// Return true when at least one pair could not select a retained clearance rule.
    pub fn has_unruled_pair(&self) -> bool {
        self.pairs
            .iter()
            .any(|pair| pair.status == SpecctraRouteRuleTraceClearanceStatus::NoApplicableRule)
    }
}

impl SpecctraRouteRuleAudit {
    /// Borrow every width result, traces first and then arcs. Each index
    /// is relative to its own source slice.
    pub fn items(&self) -> &[SpecctraRouteRuleItemAudit] {
        &self.items
    }

    /// Check all width thresholds. An empty report passes vacuously.
    /// This does not check spacing or centerline validity.
    pub fn all_widths_certified(&self) -> bool {
        self.items
            .iter()
            .all(|item| item.width_status == SpecctraRouteRuleWidthStatus::Certified)
    }

    /// Return the first route item whose width was rejected.
    pub fn first_width_violation(&self) -> Option<&SpecctraRouteRuleItemAudit> {
        self.items
            .iter()
            .find(|item| item.width_status == SpecctraRouteRuleWidthStatus::Violation)
    }

    /// Return true when at least one item has no applicable retained rule.
    pub fn has_unruled_item(&self) -> bool {
        self.items
            .iter()
            .any(|item| item.width_status == SpecctraRouteRuleWidthStatus::NoApplicableRule)
    }
}

/// A failed precondition or missing selection proof prevents publication
/// of the audit. All indices refer to the original zero-based input slices.
/// A width below a known minimum is a finding in the report.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SpecctraRouteRuleAuditError {
    /// An entry count or its array layout exceeds the host's addressable range.
    ReportTooLarge,
    /// An audit buffer could not reserve space for all required entries.
    StorageUnavailable {
        /// Minimum entry count including already stored entries.
        elements: usize,
        /// Bytes per entry, excluding nested allocations.
        element_bytes: usize,
    },
    /// The wire diameter could not be admitted, even in the absence of rules.
    RouteWidth {
        /// Selects the trace or arc slice.
        item_kind: SpecctraRouteRuleItemKind,
        /// Position within the selected slice.
        item_index: usize,
        /// Negative diameter or outstanding sign proof.
        error: DimensionError,
    },
    /// A negative minimum invalidates the rule set even if the rule matches no wire.
    NegativeRuleValue {
        /// First rule with a proved negative minimum.
        rule_index: usize,
        /// Rejected minimum, checking width before clearance.
        field: SpecctraRuleField,
    },
    /// A minimum still needs a sign proof and no minimum was proved negative.
    RuleSignUnresolved {
        /// First rule with an unresolved sign.
        rule_index: usize,
        /// First unresolved minimum within the rule.
        field: SpecctraRuleField,
        /// Capability required to establish nonnegativity.
        needed: RefinementNeed,
        /// Last stage reached by the sign predicate.
        stage: Escalation,
    },
    /// No proof that one selected rule covers another at the same scope.
    RuleOrderUnresolved {
        /// Dimension for which the maximum remains open.
        field: SpecctraRuleField,
        /// Source of the strongest bound proved so far.
        leader: usize,
        /// Source still requiring comparison with the leader.
        candidate: usize,
        /// Capability required to compare these bounds.
        needed: RefinementNeed,
        /// Last stage reached comparing the selected rules.
        stage: Escalation,
    },
    /// Both traces have effective minima, but their maximum is undecided.
    PairOrderUnresolved {
        /// First trace supplying a clearance.
        first_index: usize,
        /// Second trace supplying a clearance.
        second_index: usize,
        /// Capability required to select the pair clearance.
        needed: RefinementNeed,
        /// Last stage reached comparing the two clearances.
        stage: Escalation,
    },
    /// A trace record could not be lowered to a straight PCB trace.
    InvalidTrace {
        /// Position in the trace slice before pairing.
        index: usize,
        /// Failure to admit the endpoints or width.
        error: SpecctraImportError,
    },
}

/// Reserve the full array for a known count. Index lists start with
/// one entry and grow geometrically when further matches or unresolved
/// comparisons appear. Check layout separately on allocation failure.
fn reserve_entries<T>(
    rows: &mut Vec<T>,
    additional: usize,
) -> Result<(), SpecctraRouteRuleAuditError> {
    let result = if rows.is_empty() {
        rows.try_reserve_exact(additional)
    } else {
        rows.try_reserve(additional)
    };
    result.map_err(|_| match rows.len().checked_add(additional) {
        Some(elements) if std::alloc::Layout::array::<T>(elements).is_ok() => {
            SpecctraRouteRuleAuditError::StorageUnavailable {
                elements,
                element_bytes: size_of::<T>(),
            }
        }
        _ => SpecctraRouteRuleAuditError::ReportTooLarge,
    })
}

/// Count unordered pairs without overflowing the doubled count. Divide
/// the even factor first, including the empty and singleton cases.
fn pair_count(n: usize) -> Result<usize, SpecctraRouteRuleAuditError> {
    let previous = n.saturating_sub(1);
    let count = if n.is_multiple_of(2) {
        (n / 2).checked_mul(previous)
    } else {
        n.checked_mul(previous / 2)
    };
    count.ok_or(SpecctraRouteRuleAuditError::ReportTooLarge)
}

/// Audit exact route widths against retained Specctra route-rule records.
///
/// Rule scope selection is deterministic and source-retaining. A rule matches
/// an item when every specified scope coordinate agrees with the item. The
/// highest available specificity wins: net+layer rules override net-only,
/// net-only rules override layer-only rules, and layer-only rules override
/// global rules. If several selected rules share the same scope class, the
/// effective width and clearance are the exact maxima of those selected
/// values. An undecided comparison between two weaker rules is harmless
/// when a later bound provably dominates both. An unproved maximum yields
/// [`SpecctraRouteRuleAuditError::RuleOrderUnresolved`]. An undecided
/// comparison with a known minimum stays in [`SpecctraRouteRuleWidthStatus::Unknown`].
///
/// Validate every rule before inspecting any wire. A negative minimum
/// disproves validity even if another sign is unresolved. Then check
/// traces followed by arcs, without constructing segments or testing
/// connectivity. Selection scans the rules per item and retains all
/// matching indices at the winning scope.
///
/// If a rule sign, selected maximum or wire sign is unresolved, check the
/// remaining diameters for a proved negative. Otherwise keep the first
/// missing proof. A missing comparison against a known minimum remains
/// a width finding. Report and rule-index storage can grow with the
/// product of wire and rule counts. A refused reservation returns
/// [`SpecctraRouteRuleAuditError::StorageUnavailable`] without a partial audit.
pub fn audit_specctra_route_rule_widths(
    traces: &[SpecctraTraceRecord],
    arcs: &[SpecctraArcWireRecord],
    rules: &[SpecctraRouteRuleRecord],
    policy: PredicatePolicy,
) -> Result<SpecctraRouteRuleAudit, SpecctraRouteRuleAuditError> {
    let policy = policy.certified_only();
    let mut pending = match validate_rules(rules, policy) {
        Ok(()) => None,
        Err(error @ SpecctraRouteRuleAuditError::RuleSignUnresolved { .. }) => Some(error),
        Err(error) => return Err(error),
    };
    let mut items = Vec::new();
    if pending.is_none() {
        let count = traces
            .len()
            .checked_add(arcs.len())
            .ok_or(SpecctraRouteRuleAuditError::ReportTooLarge)?;
        reserve_entries(&mut items, count)?;
    }
    let wires = traces
        .iter()
        .enumerate()
        .map(|(index, trace)| {
            (
                SpecctraRouteRuleItemKind::Trace,
                index,
                trace.net,
                trace.layer,
                &trace.width,
            )
        })
        .chain(arcs.iter().enumerate().map(|(index, arc)| {
            (
                SpecctraRouteRuleItemKind::Arc,
                index,
                arc.net,
                arc.layer,
                &arc.width,
            )
        }));
    for (item_kind, item_index, net, layer, width) in wires {
        if let Err(error) = dimension_is_zero(width, policy) {
            let failure = SpecctraRouteRuleAuditError::RouteWidth {
                item_kind,
                item_index,
                error,
            };
            if error == DimensionError::Negative {
                return Err(failure);
            }
            pending.get_or_insert(failure);
        }
        if pending.is_some() {
            continue;
        }
        match audit_item(
            item_kind,
            item_index,
            net,
            layer,
            width.clone(),
            rules,
            policy,
        ) {
            Ok(item) => items.push(item),
            Err(error @ SpecctraRouteRuleAuditError::RuleOrderUnresolved { .. }) => {
                pending = Some(error)
            }
            Err(error) => return Err(error),
        }
    }
    if let Some(error) = pending {
        return Err(error);
    }
    Ok(SpecctraRouteRuleAudit { items })
}

/// Audit pairwise straight-trace clearance using retained Specctra route rules.
///
/// Audit widths first, then lower every trace, including a singleton.
/// For each pair require both effective minima before testing exemptions.
/// A missing rule gives [`SpecctraRouteRuleTraceClearanceStatus::NoApplicableRule`].
/// Otherwise certify the larger clearance, even for same-net or different-layer
/// pairs, and retain the geometric report from [`check_trace_clearance`].
/// Width findings do not suppress spacing checks. A successful report
/// stores one entry per unordered pair, quadratic in the trace count.
/// After lowering, reserve the full pair array before computing any
/// distances. An unaddressable count or layout gives `ReportTooLarge`.
/// Refused audit buffers give `StorageUnavailable` without publishing
/// a prefix. These checks exclude allocations within scalar arithmetic.
pub fn audit_specctra_trace_rule_clearances(
    traces: &[SpecctraTraceRecord],
    rules: &[SpecctraRouteRuleRecord],
    policy: PredicatePolicy,
) -> Result<SpecctraRouteRuleTraceClearanceAudit, SpecctraRouteRuleAuditError> {
    let policy = policy.certified_only();
    let item_report = audit_specctra_route_rule_widths(traces, &[], rules, policy)?;
    let mut lowered_traces = Vec::new();
    reserve_entries(&mut lowered_traces, traces.len())?;
    for (index, record) in traces.iter().enumerate() {
        lowered_traces.push(
            import_specctra_trace_record(record, policy)
                .map_err(|error| SpecctraRouteRuleAuditError::InvalidTrace { index, error })?,
        );
    }

    let mut pairs = Vec::new();
    reserve_entries(&mut pairs, pair_count(traces.len())?)?;
    for first_index in 0..traces.len() {
        for second_index in (first_index + 1)..traces.len() {
            let first = &item_report.items[first_index];
            let second = &item_report.items[second_index];
            let Some(first_clearance) = first.effective_clearance.as_ref() else {
                pairs.push(unruled_pair(first_index, second_index));
                continue;
            };
            let Some(second_clearance) = second.effective_clearance.as_ref() else {
                pairs.push(unruled_pair(first_index, second_index));
                continue;
            };
            let required_clearance = match compare_reals(first_clearance, second_clearance, policy)
            {
                PredicateOutcome::Decided {
                    value: Ordering::Less,
                    ..
                } => second_clearance,
                PredicateOutcome::Decided { .. } => first_clearance,
                PredicateOutcome::Unknown { needed, stage } => {
                    return Err(SpecctraRouteRuleAuditError::PairOrderUnresolved {
                        first_index,
                        second_index,
                        needed,
                        stage,
                    });
                }
            };
            let clearance_report = check_trace_clearance(
                &lowered_traces[first_index],
                &lowered_traces[second_index],
                required_clearance,
                policy,
            );
            let status = clearance_report.status.clone().into();
            pairs.push(SpecctraRouteRuleTraceClearancePairAudit {
                first_index,
                second_index,
                required_clearance: Some(required_clearance.clone()),
                clearance_report: Some(clearance_report),
                status,
            });
        }
    }

    Ok(SpecctraRouteRuleTraceClearanceAudit {
        widths: item_report,
        pairs,
    })
}

/// Require certified nonnegative width and clearance for every rule, including rules that match no route.
fn validate_rules(
    rules: &[SpecctraRouteRuleRecord],
    policy: PredicatePolicy,
) -> Result<(), SpecctraRouteRuleAuditError> {
    let mut pending = None;
    for (rule_index, rule) in rules.iter().enumerate() {
        for field in [SpecctraRuleField::Width, SpecctraRuleField::Clearance] {
            match classify_real_sign(field.value(rule), policy) {
                PredicateOutcome::Decided {
                    value: Sign::Negative,
                    ..
                } => {
                    return Err(SpecctraRouteRuleAuditError::NegativeRuleValue {
                        rule_index,
                        field,
                    });
                }
                PredicateOutcome::Decided { .. } => {}
                PredicateOutcome::Unknown { needed, stage } => {
                    pending.get_or_insert(SpecctraRouteRuleAuditError::RuleSignUnresolved {
                        rule_index,
                        field,
                        needed,
                        stage,
                    });
                }
            }
        }
    }
    pending.map_or(Ok(()), Err)
}

impl SpecctraRuleField {
    /// Borrow the exact bound for the same dimension across all selected rules.
    fn value(self, rule: &SpecctraRouteRuleRecord) -> &Real {
        match self {
            Self::Width => &rule.width,
            Self::Clearance => &rule.clearance,
        }
    }
}

/// For an admitted diameter, retain the highest-specificity rule indices
/// and test the strongest minimum. Both maxima need certified comparisons.
fn audit_item(
    item_kind: SpecctraRouteRuleItemKind,
    item_index: usize,
    net: NetId,
    layer: TraceLayer,
    width: Real,
    rules: &[SpecctraRouteRuleRecord],
    policy: PredicatePolicy,
) -> Result<SpecctraRouteRuleItemAudit, SpecctraRouteRuleAuditError> {
    let Some(selected_scope) = rules
        .iter()
        .filter_map(|rule| matching_scope(rule, net, layer))
        .max_by_key(|scope| scope.specificity())
    else {
        return Ok(SpecctraRouteRuleItemAudit {
            item_kind,
            item_index,
            net,
            layer,
            width,
            selected_scope: None,
            selected_rule_indices: Vec::new(),
            effective_clearance: None,
            effective_width: None,
            width_status: SpecctraRouteRuleWidthStatus::NoApplicableRule,
        });
    };

    let mut selected = rules
        .iter()
        .enumerate()
        .filter(|(_, rule)| matching_scope(rule, net, layer) == Some(selected_scope));
    let (index, _) = selected
        .next()
        .expect("selected scope implies at least one rule");
    let mut selected_rule_indices = Vec::new();
    reserve_entries(&mut selected_rule_indices, 1)?;
    selected_rule_indices.push(index);
    let mut clearance = RuleMaximum::new(rules, SpecctraRuleField::Clearance, index);
    let mut minimum_width = RuleMaximum::new(rules, SpecctraRuleField::Width, index);
    for (rule_index, _) in selected {
        reserve_entries(&mut selected_rule_indices, 1)?;
        selected_rule_indices.push(rule_index);
        clearance.include(rule_index, policy)?;
        minimum_width.include(rule_index, policy)?;
    }
    let effective_clearance = Some(clearance.finish(policy)?);
    let effective_width = minimum_width.finish(policy)?;
    let width_status = match compare_reals(&width, &effective_width, policy) {
        PredicateOutcome::Decided {
            value: Ordering::Less,
            ..
        } => SpecctraRouteRuleWidthStatus::Violation,
        PredicateOutcome::Decided { .. } => SpecctraRouteRuleWidthStatus::Certified,
        PredicateOutcome::Unknown { needed, stage } => {
            SpecctraRouteRuleWidthStatus::Unknown { needed, stage }
        }
    };

    Ok(SpecctraRouteRuleItemAudit {
        item_kind,
        item_index,
        net,
        layer,
        width,
        selected_scope: Some(selected_scope),
        selected_rule_indices,
        effective_clearance,
        effective_width: Some(effective_width),
        width_status,
    })
}

/// Discard a rule if either named coordinate disagrees, otherwise classify its scope from the supplied coordinates.
fn matching_scope(
    rule: &SpecctraRouteRuleRecord,
    net: NetId,
    layer: TraceLayer,
) -> Option<SpecctraRouteRuleScopeClass> {
    if rule.net.is_some_and(|rule_net| rule_net != net)
        || rule.layer.is_some_and(|rule_layer| rule_layer != layer)
    {
        return None;
    }
    match (rule.net, rule.layer) {
        (Some(_), Some(_)) => Some(SpecctraRouteRuleScopeClass::NetLayer),
        (Some(_), None) => Some(SpecctraRouteRuleScopeClass::Net),
        (None, Some(_)) => Some(SpecctraRouteRuleScopeClass::Layer),
        (None, None) => Some(SpecctraRouteRuleScopeClass::Global),
    }
}

/// A tentative lower bound dominates all processed rules except those
/// explicitly deferred. Replacing it with a greater value preserves that invariant.
struct RuleMaximum<'a> {
    /// Unfiltered source slice so failures refer to caller indices.
    rules: &'a [SpecctraRouteRuleRecord],
    /// One of the two independent minima.
    field: SpecctraRuleField,
    /// Index of the current maximum among the comparable candidates.
    leader: usize,
    /// Rule indices still requiring a proof against the final leader.
    deferred: Vec<usize>,
}

impl<'a> RuleMaximum<'a> {
    /// The first selected rule needs no comparison or scratch allocation.
    fn new(rules: &'a [SpecctraRouteRuleRecord], field: SpecctraRuleField, leader: usize) -> Self {
        Self {
            rules,
            field,
            leader,
            deferred: Vec::new(),
        }
    }

    /// Compare bounds in leader-first order, retaining a refusal on the last pass.
    fn compare(&self, candidate: usize, policy: PredicatePolicy) -> PredicateOutcome<Ordering> {
        compare_reals(
            self.field.value(&self.rules[self.leader]),
            self.field.value(&self.rules[candidate]),
            policy,
        )
    }

    /// Preserve source order on equality. A stronger rule can settle the
    /// maximum without ordering two weaker ones.
    fn include(
        &mut self,
        candidate: usize,
        policy: PredicatePolicy,
    ) -> Result<(), SpecctraRouteRuleAuditError> {
        match self.compare(candidate, policy) {
            PredicateOutcome::Decided {
                value: Ordering::Less,
                ..
            } => self.leader = candidate,
            PredicateOutcome::Decided { .. } => {}
            PredicateOutcome::Unknown { .. } => {
                reserve_entries(&mut self.deferred, 1)?;
                self.deferred.push(candidate);
            }
        }
        Ok(())
    }

    /// Publish only after covering all deferred bounds. Each candidate
    /// needs at most two comparisons per dimension. A retry that proves
    /// the candidate larger also proves it covers the old leader's bounds.
    fn finish(mut self, policy: PredicatePolicy) -> Result<Real, SpecctraRouteRuleAuditError> {
        for &candidate in &self.deferred {
            match self.compare(candidate, policy) {
                PredicateOutcome::Decided {
                    value: Ordering::Less,
                    ..
                } => self.leader = candidate,
                PredicateOutcome::Decided { .. } => {}
                PredicateOutcome::Unknown { needed, stage } => {
                    return Err(SpecctraRouteRuleAuditError::RuleOrderUnresolved {
                        field: self.field,
                        leader: self.leader,
                        candidate,
                        needed,
                        stage,
                    });
                }
            }
        }
        Ok(self.field.value(&self.rules[self.leader]).clone())
    }
}

/// Record the input indices of a pair for which either trace lacks an applicable rule.
fn unruled_pair(
    first_index: usize,
    second_index: usize,
) -> SpecctraRouteRuleTraceClearancePairAudit {
    SpecctraRouteRuleTraceClearancePairAudit {
        first_index,
        second_index,
        required_clearance: None,
        clearance_report: None,
        status: SpecctraRouteRuleTraceClearanceStatus::NoApplicableRule,
    }
}

/// Exercise count and layout limits without constructing a quadratic report.
#[cfg(test)]
#[test]
fn audit_array_boundaries() {
    use SpecctraRouteRuleAuditError::ReportTooLarge;
    for (n, pairs) in [(0, 0), (1, 0), (4, 6), (5, 10)] {
        assert_eq!(pair_count(n), Ok(pairs));
    }
    let n = 1usize << (usize::BITS / 2);
    assert_eq!(pair_count(n + 1), Ok((n / 2) * (n + 1)));
    assert_eq!(pair_count(usize::MAX), Err(ReportTooLarge));
    assert_eq!(
        reserve_entries::<usize>(&mut Vec::new(), usize::MAX),
        Err(ReportTooLarge)
    );
}
