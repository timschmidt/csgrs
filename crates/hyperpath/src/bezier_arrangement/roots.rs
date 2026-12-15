//! Select and compare parameters of line contacts and axial inverse boundaries.
//! A point must satisfy the original equation on its own branch. Ordering two
//! selections can succeed even when neither has a native point witness.

use std::cmp::Ordering;

use hyperlimit::{PredicatePolicy, compare_reals};
use hyperreal::{Rational, Real};
use hypersolve::{
    AlgebraicRootRefinementComparisonConfig, AlgebraicRootRepresentation, ProblemAnalysis,
    RootIsolationConfig, compare_algebraic_root_representations_by_difference,
    refine_isolated_univariate_polynomial_interval, represent_univariate_algebraic_roots,
    validate_algebraic_root_representation,
};

/// Isolate the single equation supplied by a line predicate. Try to
/// recover rational parameters before transforming or clipping their
/// images, so a contact exactly at a segment endpoint can be decided.
/// An empty iterator alone cannot distinguish failed isolation from
/// an equation with no real roots.
pub(super) fn contact_roots(
    analysis: &ProblemAnalysis<'_>,
    policy: PredicatePolicy,
) -> impl Iterator<Item = AlgebraicRootRepresentation> + use<> {
    represent_univariate_algebraic_roots(
        analysis,
        RootIsolationConfig {
            policy,
            max_interval_width: Some((Real::one() / Real::from(1024)).expect("nonzero width")),
            max_refinement_steps: 64,
        },
    )
    .into_iter()
    .flat_map(|report| report.roots)
    .map(move |root| with_rational_witness(root, policy))
}

/// Keep the source equation, symbol, constraint and root index. Replace
/// the isolator by a singleton only after checking ownership and replaying
/// the polynomial. A failed attempt leaves the original evidence intact.
fn with_rational_witness(
    root: AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> AlgebraicRootRepresentation {
    if root.exact_point_witness().is_some() || hypersolve::work_budget::exhaustion().is_some() {
        return root;
    }
    let Some(value) = rational_parameter(&root, policy) else {
        return root;
    };
    let mut selected = root.clone();
    selected.interval.lower = value.clone();
    selected.interval.upper = value.clone();
    selected.interval.exact_root = Some(value);
    selected.validation = validate_algebraic_root_representation(&selected, policy);
    if selected.is_valid() { selected } else { root }
}

/// For a primitive integer polynomial with leading magnitude q, every
/// rational root r has integer qr. A bracket (a,b] of width at most 1/q
/// contains at most one candidate, floor(qb)/q. Look only on the unit
/// parameter domain and never accept the excluded lower endpoint.
/// The caller still verifies the equation. The cap of 256 additional
/// bisections bounds refinement, leaving coefficient size and total work
/// dependent on the input.
fn rational_parameter(root: &AlgebraicRootRepresentation, policy: PredicatePolicy) -> Option<Real> {
    let lower = root.interval.lower.exact_rational_ref()?;
    let upper = root.interval.upper.exact_rational_ref()?;
    if upper.is_negative() || lower >= &Rational::one() {
        return None;
    }
    let lead = match root.polynomial_coefficients.as_slice() {
        [c, b, a] => Rational::primitive_integer_ratio([
            c.exact_rational_ref()?,
            b.exact_rational_ref()?,
            a.exact_rational_ref()?,
        ])
        .into_iter()
        .last()?,
        [d, c, b, a] => Rational::primitive_integer_ratio([
            d.exact_rational_ref()?,
            c.exact_rational_ref()?,
            b.exact_rational_ref()?,
            a.exact_rational_ref()?,
        ])
        .into_iter()
        .last()?,
        _ => return None,
    };
    let q = if lead.is_negative() { -lead } else { lead };
    let width = Rational::one().checked_div(&q).ok()?;
    let refined;
    let (lower, upper) = if upper - lower > width {
        // Preserve small rational visits even when the primitive lead
        // would require more than the remaining bisections.
        if (q.numerator().bits() > 256 || upper - lower > Rational::one())
            && let Some(value) = small_rational_visit(root, lower, upper)
        {
            return Some(value);
        }
        refined = refine_isolated_univariate_polynomial_interval(
            &root.polynomial_coefficients,
            &root.interval,
            RootIsolationConfig {
                policy,
                max_interval_width: Some(Real::new(width)),
                max_refinement_steps: 256,
            },
        )
        .refined_interval?;
        if let Some(witness) = refined.exact_root {
            return Some(witness);
        }
        (
            refined.lower.exact_rational_ref()?,
            refined.upper.exact_rational_ref()?,
        )
    } else {
        (lower, upper)
    };
    if upper.is_negative() {
        return None;
    }
    let candidate = (upper * &q).trunc().checked_div(&q).ok()?;
    (&candidate > lower && &candidate <= upper && candidate <= Rational::one())
        .then(|| Real::new(candidate))
}

/// Try denominators up to 64 when the primitive grid is exceptionally
/// fine. Walk each grid down from its last unit-domain candidate in
/// (lower, upper]. Stop on exact polynomial zero or cancellation.
fn small_rational_visit(
    root: &AlgebraicRootRepresentation,
    lower: &Rational,
    upper: &Rational,
) -> Option<Real> {
    let one = Rational::one();
    let end = if upper < &one { upper } else { &one };
    for denominator in 1..=64 {
        if hypersolve::work_budget::exhaustion().is_some() {
            return None;
        }
        let d = Rational::new(denominator);
        let mut k = (end * &d).trunc();
        while !k.is_negative() {
            let value = k.checked_div(&d).ok()?;
            if &value <= lower {
                break;
            }
            let candidate = Real::new(value);
            if Real::eval_poly(&root.polynomial_coefficients, &candidate).definitely_zero() {
                return Some(candidate);
            }
            k = k - &one;
        }
    }
    None
}

/// Keep the direct witness and separated-bound comparisons cheap.
/// For touching or overlapping isolators ask Hypersolve to replay the
/// selections, check for a common root and refine before signing their
/// difference. An unavailable proof leaves the pair unordered.
pub(crate) fn compare_contact_roots(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Option<Ordering> {
    if let (Some(a), Some(b)) = (left.exact_point_witness(), right.exact_point_witness()) {
        return compare_reals(a, b, policy).value();
    }
    if compare_reals(&left.interval.upper, &right.interval.lower, policy).value()
        == Some(Ordering::Less)
    {
        return Some(Ordering::Less);
    }
    if compare_reals(&right.interval.upper, &left.interval.lower, policy).value()
        == Some(Ordering::Less)
    {
        return Some(Ordering::Greater);
    }
    compare_algebraic_root_representations_by_difference(
        left,
        right,
        AlgebraicRootRefinementComparisonConfig {
            policy,
            ..AlgebraicRootRefinementComparisonConfig::default()
        },
    )
    .comparison
    .ordering
}
