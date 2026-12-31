//! Exact retained route-rule auditing for Specctra route objects.
//!
//! Specctra DSN/SES rule declarations are source constraints, not edits to
//! route geometry. This module keeps that boundary explicit: it selects the
//! applicable retained rule scope for each trace/arc, computes the strongest
//! exact width and clearance values within that scope, certifies route width,
//! and replays straight-trace pairwise clearance from the retained rule
//! evidence. Exact source objects, predicates, and predicate reports remain
//! separate. The design also mirrors
//! Lee/Hightower-style autorouting, where graph/path proposals and rule
//! acceptance are distinct phases.

use std::cmp::Ordering;

use hyperlimit::{PredicatePolicy, Sign, classify_real_sign, compare_reals};
use hyperreal::Real;

use crate::pcb::{ClearanceStatus, NetId, TraceClearanceReport, TraceLayer, check_trace_clearance};
use crate::specctra::{
    SpecctraArcWireRecord, SpecctraImportError, SpecctraRouteRuleRecord, SpecctraTraceRecord,
    import_specctra_trace_record,
};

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
    /// Exact comparison could not decide the route-width predicate.
    Unknown,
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

/// Retained audit report for route rules applied to exact route objects.
#[derive(Clone, Debug, PartialEq)]
pub struct SpecctraRouteRuleAudit {
    /// Per-item audit records in trace order followed by arc order.
    pub items: Vec<SpecctraRouteRuleItemAudit>,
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

/// Exact retained rule audit for straight Specctra trace clearance.
#[derive(Clone, Debug, PartialEq)]
pub struct SpecctraRouteRuleTraceClearanceAudit {
    /// Per-trace retained width/rule-selection audits.
    pub item_audits: Vec<SpecctraRouteRuleItemAudit>,
    /// Pairwise trace clearance audits in lexicographic index order.
    pub pairs: Vec<SpecctraRouteRuleTraceClearancePairAudit>,
}

impl SpecctraRouteRuleTraceClearanceAudit {
    /// Return true when every pair passed or was exempt. A missing rule yields false.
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
    /// Return true when every audited route item has a certified width.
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

/// Errors while auditing retained route rules.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SpecctraRouteRuleAuditError {
    /// A route item width was certified negative.
    NegativeRouteWidth,
    /// A rule width or clearance was certified negative.
    NegativeRuleValue,
    /// A required input sign or ordering between candidate rule values was undecided.
    UnknownRuleOrdering,
    /// A trace record could not be lowered into exact PCB trace geometry.
    InvalidTrace(
        /// Lowering failure for the retained segment endpoints or width.
        SpecctraImportError,
    ),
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
/// [`SpecctraRouteRuleAuditError::UnknownRuleOrdering`]. The report retains
/// the effective clearance for subsequent pairwise checks.
pub fn audit_specctra_route_rule_widths(
    traces: &[SpecctraTraceRecord],
    arcs: &[SpecctraArcWireRecord],
    rules: &[SpecctraRouteRuleRecord],
    policy: PredicatePolicy,
) -> Result<SpecctraRouteRuleAudit, SpecctraRouteRuleAuditError> {
    let policy = policy.certified_only();
    validate_rules(rules, policy)?;
    let mut items = Vec::with_capacity(traces.len() + arcs.len());
    for (index, trace) in traces.iter().enumerate() {
        items.push(audit_item(
            SpecctraRouteRuleItemKind::Trace,
            index,
            trace.net,
            trace.layer,
            trace.width.clone(),
            rules,
            policy,
        )?);
    }
    for (index, arc) in arcs.iter().enumerate() {
        items.push(audit_item(
            SpecctraRouteRuleItemKind::Arc,
            index,
            arc.net,
            arc.layer,
            arc.width.clone(),
            rules,
            policy,
        )?);
    }
    Ok(SpecctraRouteRuleAudit { items })
}

/// Audit pairwise straight-trace clearance using retained Specctra route rules.
///
/// The effective clearance for a pair is the exact maximum of the two selected
/// item clearances. This mirrors common DRC behavior while preserving the
/// exact-computation boundary advocated by Yap, "Towards Exact Geometric
/// Computation," *Computational Geometry* 7.1-2 (1997): rule selection is
/// retained as source evidence, trace lowering is exact, and the PCB swept-line
/// predicate certifies the pair. Arcs are intentionally not accepted here;
/// curved route clearance needs its own exact swept-arc predicate instead of
/// being flattened into chords.
pub fn audit_specctra_trace_rule_clearances(
    traces: &[SpecctraTraceRecord],
    rules: &[SpecctraRouteRuleRecord],
    policy: PredicatePolicy,
) -> Result<SpecctraRouteRuleTraceClearanceAudit, SpecctraRouteRuleAuditError> {
    let policy = policy.certified_only();
    let item_report = audit_specctra_route_rule_widths(traces, &[], rules, policy)?;
    let lowered_traces = traces
        .iter()
        .map(|record| import_specctra_trace_record(record, policy))
        .collect::<Result<Vec<_>, _>>()
        .map_err(SpecctraRouteRuleAuditError::InvalidTrace)?;

    let mut pairs = Vec::new();
    for first_index in 0..traces.len() {
        for second_index in (first_index + 1)..traces.len() {
            let first = &item_report.items[first_index];
            let second = &item_report.items[second_index];
            let Some(first_clearance) = first.effective_clearance.clone() else {
                pairs.push(unruled_pair(first_index, second_index));
                continue;
            };
            let Some(second_clearance) = second.effective_clearance.clone() else {
                pairs.push(unruled_pair(first_index, second_index));
                continue;
            };
            let required_clearance = pair_maximum(first_clearance, second_clearance, policy)?;
            let clearance_report = check_trace_clearance(
                &lowered_traces[first_index],
                &lowered_traces[second_index],
                &required_clearance,
                policy,
            );
            let status = clearance_report.status.clone().into();
            pairs.push(SpecctraRouteRuleTraceClearancePairAudit {
                first_index,
                second_index,
                required_clearance: Some(required_clearance),
                clearance_report: Some(clearance_report),
                status,
            });
        }
    }

    Ok(SpecctraRouteRuleTraceClearanceAudit {
        item_audits: item_report.items,
        pairs,
    })
}

/// Require certified nonnegative width and clearance for every rule, including rules that match no route.
fn validate_rules(
    rules: &[SpecctraRouteRuleRecord],
    policy: PredicatePolicy,
) -> Result<(), SpecctraRouteRuleAuditError> {
    for rule in rules {
        for value in [&rule.width, &rule.clearance] {
            match classify_real_sign(value, policy).value() {
                Some(Sign::Negative) => {
                    return Err(SpecctraRouteRuleAuditError::NegativeRuleValue);
                }
                Some(Sign::Zero | Sign::Positive) => {}
                None => return Err(SpecctraRouteRuleAuditError::UnknownRuleOrdering),
            }
        }
    }
    Ok(())
}

/// Validate the width, retain every rule index of highest specificity, then check the strongest minimum.
fn audit_item(
    item_kind: SpecctraRouteRuleItemKind,
    item_index: usize,
    net: NetId,
    layer: TraceLayer,
    width: Real,
    rules: &[SpecctraRouteRuleRecord],
    policy: PredicatePolicy,
) -> Result<SpecctraRouteRuleItemAudit, SpecctraRouteRuleAuditError> {
    match classify_real_sign(&width, policy).value() {
        Some(Sign::Negative) => return Err(SpecctraRouteRuleAuditError::NegativeRouteWidth),
        Some(Sign::Zero | Sign::Positive) => {}
        None => return Err(SpecctraRouteRuleAuditError::UnknownRuleOrdering),
    }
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
    let (index, first) = selected
        .next()
        .expect("selected scope implies at least one rule");
    let mut selected_rule_indices = vec![index];
    let mut clearance = RuleMaximum::new(&first.clearance);
    let mut minimum_width = RuleMaximum::new(&first.width);
    for (rule_index, rule) in selected {
        selected_rule_indices.push(rule_index);
        clearance.include(&rule.clearance, policy);
        minimum_width.include(&rule.width, policy);
    }
    let effective_clearance = Some(clearance.finish(policy)?);
    let effective_width = minimum_width.finish(policy)?;
    let width_status = match compare_reals(&width, &effective_width, policy).value() {
        Some(Ordering::Less) => SpecctraRouteRuleWidthStatus::Violation,
        Some(Ordering::Equal | Ordering::Greater) => SpecctraRouteRuleWidthStatus::Certified,
        None => SpecctraRouteRuleWidthStatus::Unknown,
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
    /// First strongest bound among the comparable candidates.
    leader: &'a Real,
    /// Bounds still requiring a proof against the final leader.
    deferred: Vec<&'a Real>,
}

impl<'a> RuleMaximum<'a> {
    /// The first matching source needs no comparison or scratch allocation.
    fn new(leader: &'a Real) -> Self {
        Self {
            leader,
            deferred: Vec::new(),
        }
    }

    /// Preserve source order on equality. Defer only unordered comparisons
    /// so a stronger rule can settle the maximum without ordering weaker ones.
    fn include(&mut self, value: &'a Real, policy: PredicatePolicy) {
        match compare_reals(self.leader, value, policy).value() {
            Some(Ordering::Less) => self.leader = value,
            Some(Ordering::Greater | Ordering::Equal) => {}
            None => self.deferred.push(value),
        }
    }

    /// Publish the bound only after proving it covers every deferred value.
    /// Each source needs at most two comparisons per dimension.
    fn finish(self, policy: PredicatePolicy) -> Result<Real, SpecctraRouteRuleAuditError> {
        for value in self.deferred {
            if !matches!(
                compare_reals(self.leader, value, policy).value(),
                Some(Ordering::Greater | Ordering::Equal)
            ) {
                return Err(SpecctraRouteRuleAuditError::UnknownRuleOrdering);
            }
        }
        Ok(self.leader.clone())
    }
}

/// A pair has no further candidates to resolve a tie, so require a certified order immediately.
fn pair_maximum(
    current: Real,
    candidate: Real,
    policy: PredicatePolicy,
) -> Result<Real, SpecctraRouteRuleAuditError> {
    match compare_reals(&current, &candidate, policy)
        .value()
        .ok_or(SpecctraRouteRuleAuditError::UnknownRuleOrdering)?
    {
        Ordering::Less => Ok(candidate),
        Ordering::Equal | Ordering::Greater => Ok(current),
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
