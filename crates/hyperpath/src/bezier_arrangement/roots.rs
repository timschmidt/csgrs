//! Select and compare parameters of line contacts and axial inverse boundaries.
//! A point must satisfy the original equation on its own branch. Ordering two
//! selections can succeed even when neither has a native point witness.

use std::cmp::Ordering;

use hyperlimit::{PredicatePolicy, compare_reals};
use hyperreal::{Rational, Real};
use hypersolve::{
    AlgebraicRootComparisonStatus, AlgebraicRootRefinementComparisonConfig,
    AlgebraicRootRepresentation, AlgebraicRootRepresentationReport,
    AlgebraicRootRepresentationStatus, IsolatedRootRefinementStatus, Problem, ProblemAnalysis,
    RootIsolationConfig, compare_algebraic_root_representations_by_difference,
    refine_isolated_univariate_polynomial_interval, represent_univariate_algebraic_roots,
    validate_algebraic_root_representation,
};

use super::BezierContactFailure;

/// Check for a denied subdivision or cancellation even when the solver
/// can only report an undecided predicate. The enclosing scope owns the
/// first denial receipt.
fn check_work() -> Result<(), BezierContactFailure> {
    if hypersolve::work_budget::exhaustion().is_some() {
        Err(BezierContactFailure::WorkDenied)
    } else {
        Ok(())
    }
}

/// Solve the single active equality for a support or inverse boundary.
/// Request isolators of width at most 1/1024 with up to 64 refinement
/// steps. Neither a point witness nor the requested width is guaranteed.
/// Keep the equation outcome distinct from the clipped visits.
pub(super) fn contact_roots<T>(
    problem: &Problem,
    policy: PredicatePolicy,
    visit: impl FnMut(AlgebraicRootRepresentation) -> Result<T, BezierContactFailure>,
) -> Result<(AlgebraicRootRepresentationStatus, Vec<T>), BezierContactFailure> {
    let analysis =
        ProblemAnalysis::try_from(problem).map_err(|_| BezierContactFailure::StorageUnavailable)?;
    let reports = represent_univariate_algebraic_roots(
        &analysis,
        RootIsolationConfig {
            policy,
            max_interval_width: Some((Real::one() / Real::from(1024)).expect("nonzero width")),
            max_refinement_steps: 64,
        },
    );
    map_contact_roots(reports, policy, visit)
}

/// Admit only a complete row from the immediately preceding isolation.
/// Hypersolve can retain diagnostic roots when validation failed. Even
/// a valid sibling or an exact witness then lacks a complete census.
/// Reject the row before constructing images, assigning domains or
/// promoting cuts. Keep the original order of admitted roots. A denied
/// reservation or work request interrupts the contact.
fn map_contact_roots<T>(
    reports: Vec<AlgebraicRootRepresentationReport>,
    policy: PredicatePolicy,
    mut visit: impl FnMut(AlgebraicRootRepresentation) -> Result<T, BezierContactFailure>,
) -> Result<(AlgebraicRootRepresentationStatus, Vec<T>), BezierContactFailure> {
    use AlgebraicRootRepresentationStatus as Status;
    let Ok([report]) = <[_; 1]>::try_from(reports) else {
        return Ok((Status::InvalidEvidence, Vec::new()));
    };
    match report.status {
        Status::BudgetExhausted => return Err(BezierContactFailure::WorkDenied),
        Status::StorageUnavailable => return Err(BezierContactFailure::StorageUnavailable),
        _ => check_work()?,
    }
    if report.status != Status::Represented {
        return Ok((report.status, Vec::new()));
    }
    if report.roots.is_empty() || report.roots.iter().any(|root| !root.is_valid()) {
        return Ok((Status::InvalidEvidence, Vec::new()));
    }
    let mut visits = Vec::new();
    visits
        .try_reserve_exact(report.roots.len())
        .map_err(|_| BezierContactFailure::StorageUnavailable)?;
    for root in report.roots {
        visits.push(visit(with_rational_witness(root, policy)?)?);
    }
    Ok((Status::Represented, visits))
}

/// Keep the source equation, symbol, constraint and root index. Replace
/// the isolator by a singleton only after checking ownership and replaying
/// the polynomial. Preserve the original evidence when no witness is
/// found. Leave work already denied by a previous coordinate image
/// recorded on that image.
fn with_rational_witness(
    root: AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Result<AlgebraicRootRepresentation, BezierContactFailure> {
    if root.exact_point_witness().is_some() || hypersolve::work_budget::exhaustion().is_some() {
        return Ok(root);
    }
    let candidate = rational_parameter(&root, policy).transpose()?;
    check_work()?;
    let Some(value) = candidate else {
        return Ok(root);
    };
    let mut selected = root.clone();
    selected.interval.lower = value.clone();
    selected.interval.upper = value.clone();
    selected.interval.exact_root = Some(value);
    selected.validation = validate_algebraic_root_representation(&selected, policy);
    Ok(if selected.is_valid() { selected } else { root })
}

/// For a primitive integer polynomial with leading magnitude q, every
/// rational root r has integer qr. A bracket (a,b] of width at most 1/q
/// contains at most one candidate, floor(qb)/q. Look only on the unit
/// parameter domain and never accept the excluded lower endpoint.
/// The caller still verifies the equation. The cap of 256 additional
/// bisections bounds refinement, leaving coefficient size and total work
/// dependent on the input. Propagate both storage refusal and work
/// denial before interpreting the absence of a candidate.
fn rational_parameter(
    root: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Option<Result<Real, BezierContactFailure>> {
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
            return Some(Ok(value));
        }
        let report = refine_isolated_univariate_polynomial_interval(
            &root.polynomial_coefficients,
            &root.interval,
            RootIsolationConfig {
                policy,
                max_interval_width: Some(Real::new(width)),
                max_refinement_steps: 256,
            },
        );
        if report.status == IsolatedRootRefinementStatus::BudgetExhausted {
            return Some(Err(BezierContactFailure::WorkDenied));
        }
        if report.status == IsolatedRootRefinementStatus::StorageUnavailable {
            return Some(Err(BezierContactFailure::StorageUnavailable));
        }
        refined = report.refined_interval?;
        if let Some(witness) = refined.exact_root {
            return Some(Ok(witness));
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
        .then(|| Ok(Real::new(candidate)))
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

/// Test a coordinate or normalized projection against a closed extent.
/// Accept an enclosed isolator or reject a separated one immediately.
/// If a bound cuts through the bracket, compare the selected value with
/// that bound. The original isolator remains available for replay.
pub(crate) fn image_in_closed_interval(
    root: &AlgebraicRootRepresentation,
    min: &Real,
    max: &Real,
    policy: PredicatePolicy,
) -> Result<Option<bool>, BezierContactFailure> {
    let lower = compare_reals(&root.interval.lower, min, policy).value();
    let upper = compare_reals(&root.interval.upper, max, policy).value();
    if matches!(lower, Some(Ordering::Equal | Ordering::Greater))
        && matches!(upper, Some(Ordering::Equal | Ordering::Less))
    {
        return Ok(Some(true));
    }
    let before = compare_reals(&root.interval.upper, min, policy).value();
    let after = compare_reals(&root.interval.lower, max, policy).value();
    if before == Some(Ordering::Less) || after == Some(Ordering::Greater) {
        return Ok(Some(false));
    }
    selected_in_bounds(root, min, max, lower, upper, policy)
}

/// Test a selected source parameter on the closed unit domain. Prefer a
/// native witness. Otherwise preserve all four source bound comparisons
/// before requesting an exact order at a straddled endpoint.
pub(super) fn source_in_unit_interval(
    root: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Result<Option<bool>, BezierContactFailure> {
    if let Some(exact) = root.exact_point_witness() {
        return Ok(super::parameter_in_unit_interval(exact, policy));
    }
    let min = Real::zero();
    let lower = compare_reals(&root.interval.lower, &min, policy).value();
    let max = Real::one();
    let upper = compare_reals(&root.interval.upper, &max, policy).value();
    let before = compare_reals(&root.interval.upper, &Real::zero(), policy).value();
    let after = compare_reals(&root.interval.lower, &Real::one(), policy).value();
    if before == Some(Ordering::Less) || after == Some(Ordering::Greater) {
        return Ok(Some(false));
    }
    selected_in_bounds(root, &min, &max, lower, upper, policy)
}

/// Finish membership using the lower and upper enclosure comparisons
/// already made by the caller. Either strict exclusion suffices even if
/// the other side is undecided. A refused proof interrupts the schedule.
fn selected_in_bounds(
    root: &AlgebraicRootRepresentation,
    min: &Real,
    max: &Real,
    lower: Option<Ordering>,
    upper: Option<Ordering>,
    policy: PredicatePolicy,
) -> Result<Option<bool>, BezierContactFailure> {
    let lower = match lower {
        Some(Ordering::Equal | Ordering::Greater) => Some(true),
        _ => compare_contact_roots(
            root,
            &AlgebraicRootRepresentation::from_exact_value(min)
                .map_err(|_| BezierContactFailure::StorageUnavailable)?,
            policy,
        )?
        .map(|order| order != Ordering::Less),
    };
    if lower == Some(false) {
        return Ok(Some(false));
    }
    let upper = match upper {
        Some(Ordering::Equal | Ordering::Less) => Some(true),
        _ => compare_contact_roots(
            root,
            &AlgebraicRootRepresentation::from_exact_value(max)
                .map_err(|_| BezierContactFailure::StorageUnavailable)?,
            policy,
        )?
        .map(|order| order != Ordering::Greater),
    };
    Ok(match (lower, upper) {
        (_, Some(false)) => Some(false),
        (Some(true), Some(true)) => Some(true),
        _ => None,
    })
}

/// Keep the direct witness and separated-bound comparisons cheap.
/// For touching or overlapping isolators ask Hypersolve to replay the
/// selections, check for a common root and refine before signing their
/// difference. An undecided comparison leaves the pair unordered.
/// Denial stops the schedule before even a direct witness lookup.
/// A refused proof row and an exhausted work scope remain distinct.
pub(crate) fn compare_contact_roots(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Result<Option<Ordering>, BezierContactFailure> {
    check_work()?;
    if let (Some(a), Some(b)) = (left.exact_point_witness(), right.exact_point_witness()) {
        return Ok(compare_reals(a, b, policy).value());
    }
    if compare_reals(&left.interval.upper, &right.interval.lower, policy).value()
        == Some(Ordering::Less)
    {
        return Ok(Some(Ordering::Less));
    }
    if compare_reals(&right.interval.upper, &left.interval.lower, policy).value()
        == Some(Ordering::Less)
    {
        return Ok(Some(Ordering::Greater));
    }
    let comparison = compare_algebraic_root_representations_by_difference(
        left,
        right,
        AlgebraicRootRefinementComparisonConfig {
            policy,
            ..AlgebraicRootRefinementComparisonConfig::default()
        },
    )
    .comparison;
    match comparison.status {
        AlgebraicRootComparisonStatus::StorageUnavailable => {
            return Err(BezierContactFailure::StorageUnavailable);
        }
        AlgebraicRootComparisonStatus::BudgetExhausted => {
            return Err(BezierContactFailure::WorkDenied);
        }
        _ => {}
    }
    check_work()?;
    Ok(comparison.ordering)
}

/// A prior denial or cancellation must block direct contact order.
/// Comparing √2 in (1,2] with 3/2 needs a refinement, while two
/// witnesses or disjoint bounds can complete with no charged work.
#[test]
fn root_comparison_contact_order_and_retry() {
    use hypersolve::work_budget::{
        CancellationToken, WorkBudget, WorkKind, with_budget, with_cancellable_budget,
    };
    let point = |value: Real| AlgebraicRootRepresentation::from_exact_value(&value).unwrap();
    let one = point(Real::one());
    let three = point(Real::from(3));
    let middle = point((Real::from(3) / Real::from(2)).unwrap());
    let mut interval = point(Real::from(2).sqrt().unwrap());
    interval.interval.exact_root = None;
    interval.interval.lower = Real::one();
    interval.interval.upper = Real::from(2);
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let direct = || compare_contact_roots(&one, &three, policy);
        let disjoint = || compare_contact_roots(&three, &interval, policy);
        let overlapping = || compare_contact_roots(&interval, &middle, policy);
        let check = || {
            assert_eq!(direct(), Err(BezierContactFailure::WorkDenied));
            assert_eq!(disjoint(), Err(BezierContactFailure::WorkDenied));
        };
        let denied = with_budget(WorkBudget::ZERO, || {
            assert_eq!(overlapping(), Err(BezierContactFailure::WorkDenied));
            check();
        });
        assert_eq!(denied.result.unwrap_err().kind(), WorkKind::RootRefinement);
        let token = CancellationToken::new();
        let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            token.cancel();
            check();
        });
        assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
        with_budget(WorkBudget::ZERO, || {
            assert_eq!(direct(), Ok(Some(Ordering::Less)));
            assert_eq!(disjoint(), Ok(Some(Ordering::Greater)));
        })
        .result
        .unwrap();
        assert_eq!(overlapping(), Ok(Some(Ordering::Less)));
    }
}

/// The unit interval selects 1/3 from (3t−1)(t+1). Two halvings
/// suffice to isolate the candidate on the denominator-three grid.
/// A denied second split must interrupt the visit before replay.
#[test]
fn root_isolation_rational_contact_retry() {
    use hypersolve::work_budget::{WorkBudget, WorkKind, with_budget};
    let third = (Real::one() / Real::from(3)).unwrap();
    let mut root = AlgebraicRootRepresentation::from_exact_value(&third).unwrap();
    root.polynomial_coefficients = vec![Real::from(-1), Real::from(2), Real::from(3)];
    root.interval.lower = Real::zero();
    root.interval.upper = Real::one();
    root.interval.exact_root = None;
    root.validation = validate_algebraic_root_representation(&root, PredicatePolicy::STRICT);
    assert!(root.is_valid());
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let run = || rational_parameter(&root, policy);
        let short = with_budget(
            WorkBudget {
                refinements: 1,
                promotions: 0,
            },
            || {
                assert_eq!(run(), Some(Err(BezierContactFailure::WorkDenied)));
            },
        );
        assert_eq!(short.result.unwrap_err().kind(), WorkKind::RootRefinement);
        assert_eq!(short.usage.refinements, 1);
        let retry = with_budget(
            WorkBudget {
                refinements: 2,
                promotions: 0,
            },
            || with_rational_witness(root.clone(), policy),
        );
        assert_eq!(retry.usage.refinements, 2);
        let selected = retry.result.unwrap().unwrap();
        assert_eq!(selected.exact_point_witness(), Some(&third));
        assert_eq!(
            selected.polynomial_coefficients,
            root.polynomial_coefficients
        );
    }
}

/// A failed unit count invalidates the whole row. Neither the valid
/// sibling nor the bad selection may reach an image constructor. An
/// independent retry keeps both roots of t²−1 in increasing order.
#[test]
fn failed_selection_prevents_every_contact_visit() {
    use AlgebraicRootRepresentationStatus as Status;
    use hypersolve::{Constraint, Expr};
    let mut problem = super::contact_problem().unwrap();
    let variable = problem.add_variable("t", Real::zero());
    let t = Expr::symbol(variable.into(), "t");
    problem.add_constraint(Constraint::equality(
        "two visits",
        t.powi(2) - Expr::real(Real::one()),
    ));
    let analysis = ProblemAnalysis::try_from(&problem).unwrap();
    for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
        let original = represent_univariate_algebraic_roots(
            &analysis,
            RootIsolationConfig {
                policy,
                ..Default::default()
            },
        );
        assert_eq!(original.len(), 1);
        assert_eq!(original[0].status, Status::Represented);
        assert_eq!(original[0].roots.len(), 2);
        let reject =
            |reports| map_contact_roots::<()>(reports, policy, |_| panic!("rejected root visited"));
        let invalid = Ok((Status::InvalidEvidence, Vec::new()));
        assert_eq!(reject(Vec::new()), invalid);
        assert_eq!(reject(vec![original[0].clone(); 2]), invalid);
        let mut bad = original.clone();
        let root = &mut bad[0].roots[1];
        root.interval.distinct_root_count = 2;
        root.validation = validate_algebraic_root_representation(root, policy);
        assert!(!root.is_valid());
        assert_eq!(reject(bad.clone()), invalid);
        bad[0].status = Status::InvalidEvidence;
        assert_eq!(reject(bad), invalid);
        let mut row = original[0].clone();
        row.roots.clear();
        assert_eq!(reject(vec![row.clone()]), invalid);
        for status in [
            Status::NoRealRoots,
            Status::IdenticallyZero,
            Status::UnsupportedIsolationStatus,
            Status::MissingSymbol,
            Status::MissingPolynomial,
        ] {
            row.status = status.clone();
            assert_eq!(reject(vec![row.clone()]), Ok((status, Vec::new())));
        }
        row.status = Status::BudgetExhausted;
        assert_eq!(
            reject(vec![row.clone()]),
            Err(BezierContactFailure::WorkDenied)
        );
        row.status = Status::StorageUnavailable;
        assert_eq!(
            reject(vec![row]),
            Err(BezierContactFailure::StorageUnavailable)
        );
        let (status, values) = map_contact_roots(original, policy, |root| {
            Ok(root.exact_point_witness().unwrap().clone())
        })
        .unwrap();
        assert_eq!(status, Status::Represented);
        assert_eq!(values, [Real::from(-1), Real::one()]);
    }
}
