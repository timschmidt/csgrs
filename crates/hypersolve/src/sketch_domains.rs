//! Check each declared parameter domain against the retained sketch, in declaration order
//! within each parameter. A periodic declaration tests the period itself. Angular bounds
//! compare the stored value directly, even when the same parameter also declares a period.
//!
//! ```
//! use hypersolve::{SketchParameterDomain, SketchParameterDomainStatus, SketchSolveProblem,
//!     preflight_sketch_parameter_domains};
//!
//! let mut sketch = SketchSolveProblem::new();
//! let phase = sketch.add_parameter("phase", (-1).into());
//! assert!(sketch.add_parameter_domain(phase, SketchParameterDomain::Periodic { period: 4.into() }));
//! assert!(sketch.add_parameter_domain(phase, SketchParameterDomain::AngularRange {
//!     lower: 0.into(), upper: 4.into(),
//! }));
//! let report = preflight_sketch_parameter_domains(&sketch);
//! let [period, range] = report.checks.as_slice() else { panic!("expected both declarations") };
//! assert_eq!(period.status, SketchParameterDomainStatus::CertifiedValid);
//! assert_eq!(range.status, SketchParameterDomainStatus::CertifiedInvalid);
//! assert_eq!(range.value, hyperreal::Real::from(-1));
//! ```

use std::cmp::Ordering;

use hyperlimit::{PredicatePolicy, compare_reals};
use hyperreal::Real;

use crate::sketch::{SketchParameterDomain, SketchParameterHandle, SketchSolveProblem};

/// Stable family name for a sketch parameter-domain check.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SketchParameterDomainKind {
    /// Exact lock value.
    Locked,
    /// Closed lower/upper bounds.
    Bounded,
    /// Nonnegative scalar.
    Nonnegative,
    /// Strictly positive scalar.
    Positive,
    /// Nonzero scalar.
    Nonzero,
    /// Closed angular range.
    AngularRange,
    /// Strictly positive period.
    Periodic,
}

/// Proof status for one sketch parameter-domain check.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SketchParameterDomainStatus {
    /// The domain condition was proved exactly under the supplied policy.
    CertifiedValid,
    /// The domain condition was proved false.
    CertifiedInvalid,
    /// Exact comparison was not decided under the supplied policy.
    Unknown,
}

impl SketchParameterDomainStatus {
    /// Returns whether this status proves the domain condition.
    pub const fn is_certified_valid(&self) -> bool {
        matches!(self, Self::CertifiedValid)
    }

    /// Returns whether this status proves a domain violation.
    pub const fn is_certified_invalid(&self) -> bool {
        matches!(self, Self::CertifiedInvalid)
    }
}

/// One exact preflight check for a retained sketch parameter.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchParameterDomainCheck {
    /// Source parameter handle.
    pub parameter: SketchParameterHandle,
    /// Source parameter name.
    pub parameter_name: String,
    /// Domain ordinal in the retained parameter's domain list.
    pub domain_index: usize,
    /// Checked domain payload.
    pub domain: SketchParameterDomain,
    /// Compact domain family.
    pub kind: SketchParameterDomainKind,
    /// Authored value at preflight, also retained for a period-only check.
    pub value: Real,
    /// Proof status.
    pub status: SketchParameterDomainStatus,
}

/// Report for sketch parameter-domain preflight.
///
/// Counters summarize the original preflight. Queries inspect the current
/// statuses in linear time at worst. They cannot validate changed operands
/// or reconstruct omitted obligations. Rerun preflight after editing the source.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchParameterDomainReport {
    /// Per-domain proof rows.
    pub checks: Vec<SketchParameterDomainCheck>,
    /// Count of all retained parameters, including those without declared domains.
    pub parameter_count: usize,
    /// Number of domain checks proved valid.
    pub certified_valid_checks: usize,
    /// Number of domain checks proved invalid.
    pub certified_invalid_checks: usize,
    /// Number of domain checks left unresolved.
    pub unknown_checks: usize,
}

impl SketchParameterDomainReport {
    /// A violation requires a current row with a certified invalid status.
    pub fn has_certified_invalid_domain(&self) -> bool {
        self.checks
            .iter()
            .any(|check| check.status.is_certified_invalid())
    }

    /// Require a validity proof in each row and agreement with the preflight
    /// counts. An empty set of declared obligations passes.
    pub fn all_certified_valid(&self) -> bool {
        self.certified_valid_checks == self.checks.len()
            && self.certified_invalid_checks == 0
            && self.unknown_checks == 0
            && self
                .checks
                .iter()
                .all(|check| check.status.is_certified_valid())
    }
}

/// Certify retained sketch parameter-domain obligations with the default
/// predicate policy. Only its certified stages can supply a verdict.
pub fn preflight_sketch_parameter_domains(
    sketch: &SketchSolveProblem,
) -> SketchParameterDomainReport {
    preflight_sketch_parameter_domains_with_policy(sketch, PredicatePolicy::APPROXIMATE_512)
}

/// Certify retained sketch parameter-domain obligations with an explicit
/// predicate policy.
///
/// The checked value is the exact retained parameter value. Solver iteration
/// domains for later candidate values should be represented as residual/domain
/// certificates as those candidates are produced.
///
/// A validity or violation requires certified comparison evidence. An unresolved comparison leaves the domain unknown.
pub fn preflight_sketch_parameter_domains_with_policy(
    sketch: &SketchSolveProblem,
    policy: PredicatePolicy,
) -> SketchParameterDomainReport {
    let policy = policy.certified_only();
    let mut checks = Vec::new();
    for parameter in sketch.parameters() {
        for (domain_index, domain) in parameter.domains.iter().cloned().enumerate() {
            let status = classify_domain(&parameter.value, &domain, policy);
            checks.push(SketchParameterDomainCheck {
                parameter: parameter.handle,
                parameter_name: parameter.name.clone(),
                domain_index,
                kind: domain_kind(&domain),
                domain,
                value: parameter.value.clone(),
                status,
            });
        }
    }

    let certified_valid_checks = checks
        .iter()
        .filter(|check| check.status.is_certified_valid())
        .count();
    let certified_invalid_checks = checks
        .iter()
        .filter(|check| check.status.is_certified_invalid())
        .count();
    let unknown_checks = checks
        .iter()
        .filter(|check| check.status == SketchParameterDomainStatus::Unknown)
        .count();

    SketchParameterDomainReport {
        checks,
        parameter_count: sketch.parameters().len(),
        certified_valid_checks,
        certified_invalid_checks,
        unknown_checks,
    }
}

/// Identify the declared domain family while the report keeps its exact bounds or period separately.
fn domain_kind(domain: &SketchParameterDomain) -> SketchParameterDomainKind {
    match domain {
        SketchParameterDomain::Locked { .. } => SketchParameterDomainKind::Locked,
        SketchParameterDomain::Bounded { .. } => SketchParameterDomainKind::Bounded,
        SketchParameterDomain::Nonnegative => SketchParameterDomainKind::Nonnegative,
        SketchParameterDomain::Positive => SketchParameterDomainKind::Positive,
        SketchParameterDomain::Nonzero => SketchParameterDomainKind::Nonzero,
        SketchParameterDomain::AngularRange { .. } => SketchParameterDomainKind::AngularRange,
        SketchParameterDomain::Periodic { .. } => SketchParameterDomainKind::Periodic,
    }
}

/// Check the retained scalar against one obligation. A periodic declaration checks positivity of the period alone.
fn classify_domain(
    value: &Real,
    domain: &SketchParameterDomain,
    policy: PredicatePolicy,
) -> SketchParameterDomainStatus {
    match domain {
        SketchParameterDomain::Locked { value: locked } => {
            match compare_reals(value, locked, policy).value() {
                Some(Ordering::Equal) => SketchParameterDomainStatus::CertifiedValid,
                Some(Ordering::Less | Ordering::Greater) => {
                    SketchParameterDomainStatus::CertifiedInvalid
                }
                None => SketchParameterDomainStatus::Unknown,
            }
        }
        SketchParameterDomain::Bounded { lower, upper } => {
            classify_closed_bounds(value, lower.as_ref(), upper.as_ref(), policy)
        }
        SketchParameterDomain::Nonnegative => match compare_zero(value, policy) {
            Some(Ordering::Equal | Ordering::Greater) => {
                SketchParameterDomainStatus::CertifiedValid
            }
            Some(Ordering::Less) => SketchParameterDomainStatus::CertifiedInvalid,
            None => SketchParameterDomainStatus::Unknown,
        },
        SketchParameterDomain::Positive => match compare_zero(value, policy) {
            Some(Ordering::Greater) => SketchParameterDomainStatus::CertifiedValid,
            Some(Ordering::Less | Ordering::Equal) => SketchParameterDomainStatus::CertifiedInvalid,
            None => SketchParameterDomainStatus::Unknown,
        },
        SketchParameterDomain::Nonzero => match compare_zero(value, policy) {
            Some(Ordering::Less | Ordering::Greater) => SketchParameterDomainStatus::CertifiedValid,
            Some(Ordering::Equal) => SketchParameterDomainStatus::CertifiedInvalid,
            None => SketchParameterDomainStatus::Unknown,
        },
        SketchParameterDomain::AngularRange { lower, upper } => {
            classify_closed_bounds(value, Some(lower), Some(upper), policy)
        }
        SketchParameterDomain::Periodic { period } => match compare_zero(period, policy) {
            Some(Ordering::Greater) => SketchParameterDomainStatus::CertifiedValid,
            Some(Ordering::Less | Ordering::Equal) => SketchParameterDomainStatus::CertifiedInvalid,
            None => SketchParameterDomainStatus::Unknown,
        },
    }
}

/// Check endpoint order when both exist, then test inclusive membership. A proved bound violation suffices even if membership at the other bound is undecided.
fn classify_closed_bounds(
    value: &Real,
    lower: Option<&Real>,
    upper: Option<&Real>,
    policy: PredicatePolicy,
) -> SketchParameterDomainStatus {
    if let (Some(lower), Some(upper)) = (lower, upper)
        && compare_reals(lower, upper, policy).value() == Some(Ordering::Greater)
    {
        return SketchParameterDomainStatus::CertifiedInvalid;
    }

    let lower_ok = match lower {
        Some(lower) => match compare_reals(value, lower, policy).value() {
            Some(Ordering::Greater | Ordering::Equal) => Some(true),
            Some(Ordering::Less) => Some(false),
            None => None,
        },
        None => Some(true),
    };
    let upper_ok = match upper {
        Some(upper) => match compare_reals(value, upper, policy).value() {
            Some(Ordering::Less | Ordering::Equal) => Some(true),
            Some(Ordering::Greater) => Some(false),
            None => None,
        },
        None => Some(true),
    };

    match (lower_ok, upper_ok) {
        (Some(true), Some(true)) => SketchParameterDomainStatus::CertifiedValid,
        (Some(false), _) | (_, Some(false)) => SketchParameterDomainStatus::CertifiedInvalid,
        _ => SketchParameterDomainStatus::Unknown,
    }
}

/// Compare the scalar to exact zero with the proof policy selected by preflight.
fn compare_zero(value: &Real, policy: PredicatePolicy) -> Option<Ordering> {
    compare_reals(value, &Real::zero(), policy).value()
}
