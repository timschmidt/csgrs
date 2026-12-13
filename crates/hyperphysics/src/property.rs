//! Source-attributed material and property-resolution graph.
//!
//! This module is the crate-model layer before solvers. Material properties are
//! represented as exact scalars, exact intervals, explicit unknowns, or
//! temporary external proposals with replacement status. Resolution reports keep
//! provenance and conflicts visible so downstream physics consumes certified
//! facts or explicit uncertainty, not hidden defaults.
//!
//! The first exact relationship is isotropic elasticity. For an isotropic
//! linear elastic material, shear modulus is `G = E / (2(1 + nu))` when Young's
//! modulus `E` and Poisson ratio `nu` are the stated assumptions. The derivation
//! function records the isotropic Hooke-law assumption and source values
//! instead of silently inventing a missing property.

use std::cmp::Ordering;

use hyperlattice::Vector3;
use hyperreal::Real;

use crate::error::scalar_result;
use crate::parameter::{decided_parameter, require_positive};
use crate::{PhysicsError, PhysicsResult};

/// Source/provenance reference for property data.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SourceSpec {
    /// Source authority, such as a datasheet, database, fixture, or calibration.
    pub authority: String,
    /// Locator within the authority.
    pub locator: String,
    /// Optional revision label carried into reports. Resolution gives it no priority.
    pub freshness: Option<String>,
}

/// Material state or process condition.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum MaterialState {
    /// Solid material.
    Solid,
    /// Liquid material.
    Liquid,
    /// Gas material.
    Gas,
    /// Cured polymer or resin.
    Cured,
    /// Uncured or partially cured resin.
    Uncured,
    /// Custom source-specific state.
    Custom(
        /// Source-defined identifier, compared verbatim.
        String,
    ),
}

/// Material property kind.
#[derive(Clone, Debug, Eq, Hash, PartialEq)]
pub enum MaterialPropertyKind {
    /// Density.
    Density,
    /// Thermal conductivity.
    ThermalConductivity,
    /// Electrical conductivity.
    ElectricalConductivity,
    /// Refractive index.
    RefractiveIndex,
    /// Dynamic viscosity.
    Viscosity,
    /// Young's modulus.
    YoungModulus,
    /// Poisson ratio.
    PoissonRatio,
    /// Shear modulus.
    ShearModulus,
    /// Cure conversion.
    CureConversion,
    /// Custom source-specific property.
    Custom(
        /// Source-defined identifier, compared verbatim.
        String,
    ),
}

/// Replacement status for an external proposal value.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ExternalReplacementStatus {
    /// Temporary compatibility value.
    Temporary,
    /// Being replaced by a Hyper-native exact/certified path.
    ReplacementPlanned,
    /// Accepted only as a lossy display or adapter value.
    LossyAdapterOnly,
}

/// Property value with exact uncertainty semantics.
#[derive(Clone, Debug, PartialEq)]
pub enum PropertyValue {
    /// Exact scalar value.
    ExactScalar(
        /// Authoritative scalar in the assertion's declared unit.
        Box<Real>,
    ),
    /// Closed enclosure in the declared unit. Resolution checks public bounds even
    /// when this variant was constructed directly.
    Interval {
        /// Included lower endpoint.
        lower: Box<Real>,
        /// Included upper endpoint.
        upper: Box<Real>,
    },
    /// Source was inspected but did not provide a value.
    Unknown,
    /// Temporary external proposal.
    ExternalProposal {
        /// Proposed scalar value.
        value: Box<Real>,
        /// Replacement status.
        status: ExternalReplacementStatus,
    },
}

/// Source-attributed matrix in row order. The scalar assertion graph accepts
/// no tensor entries and performs no symmetry or basis checks on this carrier.
#[derive(Clone, Debug, PartialEq)]
pub struct PropertyTensor {
    /// Tensor rows in 3x3 order.
    pub rows: [Vector3; 3],
    /// Unit label.
    pub unit: String,
    /// Provenance shared by all nine components.
    pub source: SourceSpec,
}

/// Source-attributed property assertion.
#[derive(Clone, Debug, PartialEq)]
pub struct MaterialAssertion {
    /// Property kind.
    pub kind: MaterialPropertyKind,
    /// Numeric claim, absence of data, or qualified fallback for this source row.
    pub value: PropertyValue,
    /// Unit of the numeric claim. Resolution compares trimmed labels without conversion.
    pub unit: String,
    /// Material state under which this assertion applies.
    pub state: MaterialState,
    /// Optional condition, such as temperature or wavelength. Numeric assertions
    /// are comparable only when this label, including its absence, agrees.
    pub condition: Option<String>,
    /// Source provenance.
    pub source: SourceSpec,
}

/// Unit and measurement conditions under which a reported property value applies.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct MaterialPropertyScope {
    /// Source unit with surrounding whitespace removed. The value retains its authored scale.
    pub unit: String,
    /// Material state shared by the selected numeric assertions or declared by the proposal.
    pub state: MaterialState,
    /// Source condition compared verbatim. Absence is distinct from any specified condition.
    pub condition: Option<String>,
}

impl From<&MaterialAssertion> for MaterialPropertyScope {
    /// Copy the measurement labels without interpreting dimensions or converting the scalar.
    fn from(row: &MaterialAssertion) -> Self {
        Self {
            unit: row.unit.trim().to_owned(),
            state: row.state.clone(),
            condition: row.condition.clone(),
        }
    }
}

/// Query port for material/circuit/thermal/optical handoff.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PhysicalPort {
    /// Port handle.
    pub handle: String,
    /// Domain name.
    pub domain: String,
}

/// High-level certification report.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PhysicsCertificationReport {
    /// Report status.
    pub status: String,
    /// Evidence labels.
    pub evidence: Vec<String>,
}

/// Resolution status for a property query.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PropertyResolutionStatus {
    /// Every numeric assertion admits the same asserted exact scalar.
    ExactKnown,
    /// The intersection of the asserted closed intervals, possibly a singleton.
    Interval,
    /// An authored enclosure has a certified lower bound above its upper bound.
    InvalidInterval,
    /// Numeric assertions have different unit labels, states, or conditions.
    IncompatibleScope,
    /// A required strict scalar comparison stopped without an ordering.
    Undecided {
        /// Refinement requested by Hyperlimit.
        needed: hyperlimit::RefinementNeed,
        /// Last predicate stage reached.
        stage: hyperlimit::Escalation,
    },
    /// Comparable numeric assertions have disjoint closed enclosures.
    Conflict,
    /// Only external proposal values are available.
    ExternalProposal,
    /// Only unknown or no assertions are available.
    Unknown,
}

/// Property-resolution report.
#[derive(Clone, Debug, PartialEq)]
pub struct ResolvedPropertyReport {
    /// Property kind.
    pub kind: MaterialPropertyKind,
    /// Resolution status.
    pub status: PropertyResolutionStatus,
    /// Resolved value, if any.
    pub value: Option<PropertyValue>,
    /// Scope of the published value, including a selected external proposal.
    /// Absent when the query yields no value.
    pub scope: Option<MaterialPropertyScope>,
    /// Every matching source in insertion order, including proposals and unknowns.
    pub sources: Vec<SourceSpec>,
    /// Human-readable evidence and conflict notes.
    pub evidence: Vec<String>,
}

/// Exact elastic derivation report.
#[derive(Clone, Debug, PartialEq)]
pub struct ElasticDerivationReport {
    /// Derived property kind.
    pub kind: MaterialPropertyKind,
    /// Derived exact value.
    pub value: Real,
    /// Young's modulus unit and the shared measurement state and condition.
    pub scope: MaterialPropertyScope,
    /// Sources considered by the two input queries, Young's modulus first.
    pub sources: Vec<SourceSpec>,
    /// Constitutive law assumed when combining the two exact input values.
    pub assumption: String,
}

/// Source-attributed material property graph.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MaterialPropertyGraph {
    /// Source rows in insertion order, including unknowns and proposals.
    assertions: Vec<MaterialAssertion>,
}

impl SourceSpec {
    /// Record the supplied authority and locator verbatim, with no revision label.
    pub fn new(authority: impl Into<String>, locator: impl Into<String>) -> Self {
        Self {
            authority: authority.into(),
            locator: locator.into(),
            freshness: None,
        }
    }
}

impl PropertyValue {
    /// Creates an exact scalar property value.
    pub fn exact_scalar(value: Real) -> Self {
        Self::ExactScalar(Box::new(value))
    }

    /// Accepts a closed interval, including a singleton. Reversed bounds are invalid.
    /// Unresolved order retains the strict predicate's stage and refinement request.
    pub fn interval(lower: Real, upper: Real) -> PhysicsResult<Self> {
        if decided_parameter(
            "property_interval_bounds",
            hyperlimit::compare_reals(&lower, &upper, crate::STRICT_PREDICATE_POLICY),
        )? == Ordering::Greater
        {
            return Err(PhysicsError::InvalidPropertyInterval);
        }
        Ok(Self::Interval {
            lower: Box::new(lower),
            upper: Box::new(upper),
        })
    }

    /// Creates an external proposal property value with visible replacement status.
    pub fn external_proposal(value: Real, status: ExternalReplacementStatus) -> Self {
        Self::ExternalProposal {
            value: Box::new(value),
            status,
        }
    }
}

impl MaterialPropertyGraph {
    /// Append a source row for later resolution. Duplicate sources are retained.
    pub fn push(&mut self, assertion: MaterialAssertion) {
        self.assertions.push(assertion);
    }

    /// Borrow all rows in insertion order, including other property kinds.
    pub fn assertions(&self) -> &[MaterialAssertion] {
        &self.assertions
    }

    /// Intersects numeric assertions of this kind using strict comparisons. Their units
    /// (ignoring surrounding whitespace), material states and conditions must match.
    /// A scalar has to satisfy every enclosure. With only intervals, touching bounds
    /// yield a singleton interval. Without numeric assertions, the first proposal wins.
    /// All matching sources are reported in insertion order, including explicit unknowns.
    /// The ordinary scan uses linear storage and comparison count. After an
    /// unresolved ordering, finding an independent contradiction can take quadratic
    /// comparisons. This query exposes no aggregate work or cancellation limit.
    pub fn resolve(&self, kind: &MaterialPropertyKind) -> ResolvedPropertyReport {
        use PropertyResolutionStatus as Status;
        let mut sources = Vec::new();
        let mut numeric = Vec::new();
        let mut proposal = None;
        for row in self.assertions.iter().filter(|row| &row.kind == kind) {
            sources.push(row.source.clone());
            match &row.value {
                PropertyValue::ExactScalar(_) | PropertyValue::Interval { .. } => numeric.push(row),
                PropertyValue::ExternalProposal { .. } => {
                    proposal.get_or_insert(row);
                }
                PropertyValue::Unknown => {}
            }
        }
        let (status, value, note) = if let Some(first) = numeric.first() {
            if numeric.iter().any(|row| {
                row.unit.trim() != first.unit.trim()
                    || row.state != first.state
                    || row.condition != first.condition
            }) {
                (
                    Status::IncompatibleScope,
                    None,
                    "numeric assertions differ in unit, state or condition",
                )
            } else {
                match intersect_numeric(&numeric) {
                    Ok(value @ PropertyValue::ExactScalar(_)) => (
                        Status::ExactKnown,
                        Some(value),
                        "all numeric assertions admit the exact value",
                    ),
                    Ok(value) => (
                        Status::Interval,
                        Some(value),
                        "intersection of closed property intervals",
                    ),
                    Err(Status::InvalidInterval) => {
                        (Status::InvalidInterval, None, "reversed property interval")
                    }
                    Err(status @ Status::Undecided { .. }) if !has_disjoint_pair(&numeric) => (
                        status,
                        None,
                        "property assertion agreement could not be certified",
                    ),
                    Err(_) => (
                        Status::Conflict,
                        None,
                        "certified conflicting numeric assertions",
                    ),
                }
            }
        } else if let Some(row) = proposal {
            (
                Status::ExternalProposal,
                Some(row.value.clone()),
                "external proposal only",
            )
        } else if sources.is_empty() {
            (Status::Unknown, None, "no assertions")
        } else {
            (Status::Unknown, None, "only explicit unknown assertions")
        };
        let scope = value.as_ref().map(|_| {
            MaterialPropertyScope::from(
                numeric
                    .first()
                    .copied()
                    .or(proposal)
                    .expect("a published property comes from a numeric assertion or proposal"),
            )
        });
        ResolvedPropertyReport {
            kind: kind.clone(),
            status,
            value,
            scope,
            sources,
            evidence: vec![note.into()],
        }
    }

    /// Derives isotropic shear modulus `G = E / (2(1 + nu))` when both property
    /// queries yield exact scalars at the same state and condition. Poisson ratio
    /// must use the dimensionless unit label `1`. Young's modulus supplies the
    /// result unit. Its pressure dimension and the isotropic law are source assumptions.
    /// Positive Young's modulus and a positive denominator are required.
    ///
    /// Missing or explicitly unknown data gives `Ok(None)` when the other input
    /// is exact or unknown. Every other non-exact combination reports both
    /// resolution statuses. Incompatible measurements retain their scopes in
    /// the error. Strict sign refusals and scalar division errors propagate.
    pub fn derive_isotropic_shear_modulus(&self) -> PhysicsResult<Option<ElasticDerivationReport>> {
        use PropertyResolutionStatus as Status;
        let young = self.resolve(&MaterialPropertyKind::YoungModulus);
        let poisson = self.resolve(&MaterialPropertyKind::PoissonRatio);
        let (
            Some(PropertyValue::ExactScalar(young_value)),
            Some(PropertyValue::ExactScalar(poisson_value)),
        ) = (young.value, poisson.value)
        else {
            return match (young.status, poisson.status) {
                (Status::Unknown, Status::Unknown | Status::ExactKnown)
                | (Status::ExactKnown, Status::Unknown) => Ok(None),
                (young_modulus, poisson_ratio) => Err(PhysicsError::UnresolvedElasticInputs {
                    young_modulus,
                    poisson_ratio,
                }),
            };
        };
        let young_scope = young.scope.expect("an exact value has a measurement scope");
        let poisson_scope = poisson
            .scope
            .expect("an exact value has a measurement scope");
        if poisson_scope.unit != "1"
            || young_scope.state != poisson_scope.state
            || young_scope.condition != poisson_scope.condition
        {
            return Err(PhysicsError::IncompatibleElasticScope {
                young_modulus: Box::new(young_scope),
                poisson_ratio: Box::new(poisson_scope),
            });
        }
        require_positive(
            "young_modulus",
            young_value.as_ref(),
            PhysicsError::InvalidElasticConstant,
        )?;
        let denominator = Real::from(2) * (Real::one() + poisson_value.as_ref().clone());
        require_positive(
            "elastic_denominator",
            &denominator,
            PhysicsError::InvalidElasticConstant,
        )?;
        let value = scalar_result(
            "isotropic shear modulus",
            young_value.as_ref() / &denominator,
        )?;
        Ok(Some(ElasticDerivationReport {
            kind: MaterialPropertyKind::ShearModulus,
            value,
            scope: young_scope,
            sources: young.sources.into_iter().chain(poisson.sources).collect(),
            assumption: "isotropic linear elasticity: G = E / (2(1 + nu))".into(),
        }))
    }
}

/// Project a strict comparison into the query's diagnostic vocabulary.
fn property_order(a: &Real, b: &Real) -> Result<Ordering, PropertyResolutionStatus> {
    match hyperlimit::compare_reals(a, b, crate::STRICT_PREDICATE_POLICY) {
        hyperlimit::PredicateOutcome::Decided { value, .. } => Ok(value),
        hyperlimit::PredicateOutcome::Unknown { needed, stage } => {
            Err(PropertyResolutionStatus::Undecided { needed, stage })
        }
    }
}

/// Select one endpoint of an intersection. After an unresolved comparison,
/// a later, tighter bound can still dominate every input.
fn tight_bound<'a>(
    mut bounds: impl Iterator<Item = &'a Real> + Clone,
    tighter: Ordering,
) -> Result<&'a Real, PropertyResolutionStatus> {
    let mut candidate = bounds.next().expect("intersection has numeric inputs");
    let remaining = bounds.clone();
    let initial = candidate;
    let mut uncertain = false;
    for bound in bounds {
        match property_order(bound, candidate) {
            Ok(order) if order == tighter => candidate = bound,
            Ok(_) => {}
            Err(_) => uncertain = true,
        }
    }
    if uncertain {
        for bound in std::iter::once(initial).chain(remaining) {
            if property_order(bound, candidate)? == tighter {
                candidate = bound;
            }
        }
    }
    Ok(candidate)
}

/// Intersect a nonempty collection of comparable numeric rows. A malformed
/// individual interval takes precedence over disagreements between sources.
fn intersect_numeric(
    rows: &[&MaterialAssertion],
) -> Result<PropertyValue, PropertyResolutionStatus> {
    use PropertyResolutionStatus as Status;
    let mut undecided = None;
    let mut exact = None;
    for row in rows {
        match &row.value {
            PropertyValue::Interval { lower, upper } => match property_order(lower, upper) {
                Ok(Ordering::Greater) => return Err(Status::InvalidInterval),
                Err(status) => {
                    undecided.get_or_insert(status);
                }
                Ok(_) => {}
            },
            PropertyValue::ExactScalar(value) => {
                exact.get_or_insert(value.as_ref());
            }
            _ => unreachable!("only numeric assertions enter the intersection"),
        }
    }
    if let Some(status) = undecided {
        return Err(status);
    }
    if let Some(value) = exact {
        for row in rows {
            match &row.value {
                PropertyValue::ExactScalar(other)
                    if !std::ptr::eq(value, other.as_ref())
                        && property_order(value, other)? != Ordering::Equal =>
                {
                    return Err(Status::Conflict);
                }
                PropertyValue::Interval { lower, upper }
                    if property_order(value, lower)? == Ordering::Less
                        || property_order(value, upper)? == Ordering::Greater =>
                {
                    return Err(Status::Conflict);
                }
                _ => {}
            }
        }
        return Ok(PropertyValue::exact_scalar(value.clone()));
    }
    let intervals = rows.iter().copied().map(numeric_bounds);
    let lower = tight_bound(intervals.clone().map(|(lo, _)| lo), Ordering::Greater)?;
    let upper = tight_bound(intervals.map(|(_, hi)| hi), Ordering::Less)?;
    if property_order(lower, upper)? == Ordering::Greater {
        return Err(Status::Conflict);
    }
    Ok(PropertyValue::Interval {
        lower: Box::new(lower.clone()),
        upper: Box::new(upper.clone()),
    })
}

/// An unresolved ordering can hide an independent contradiction. Only this
/// fallback compares every lower bound to every upper bound in the worst case.
fn has_disjoint_pair(rows: &[&MaterialAssertion]) -> bool {
    let bounds = rows.iter().copied().map(numeric_bounds);
    bounds.clone().any(|(lo, _)| {
        bounds
            .clone()
            .any(|(_, hi)| crate::strict_real_cmp(lo, hi) == Some(Ordering::Greater))
    })
}

/// View an exact scalar as a singleton or borrow the two authored endpoints.
fn numeric_bounds(row: &MaterialAssertion) -> (&Real, &Real) {
    match &row.value {
        PropertyValue::ExactScalar(value) => (value, value),
        PropertyValue::Interval { lower, upper } => (lower, upper),
        _ => unreachable!("only numeric assertions enter the intersection"),
    }
}
