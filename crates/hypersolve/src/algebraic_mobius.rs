//! Linear-fractional construction for represented algebraic roots.
//!
//! An invertible map sends the selected source root to an exact point or
//! to a root of the denominator-cleared inverse substitution. Positive-width
//! isolators own `(lower, upper]`. A decreasing map can exchange an excluded
//! endpoint with an included one, so a root on either boundary needs separate
//! ownership refinement. The source isolation supplies the distinct-root count.

use std::cmp::Ordering;

use hyperlimit::{PredicatePolicy, compare_reals};

use crate::algebraic::sort_reals_with_policy;
use hyperreal::{Rational, Real};

use crate::PolynomialProofError;
use crate::algebraic::trim_polynomial;
use crate::algebraic::{
    AlgebraicRootRepresentation, AlgebraicRootValidationReport, AlgebraicRootValidationStatus,
    canonical_linear_value_representation, refine_reversed_algebraic_root_ownership,
    reversing_interval_requires_refinement, transform_input_failure,
    validate_algebraic_root_representation, validate_transported_root_image,
};
use crate::algebraic_rational_image::polynomial_mul;
use crate::integer_interpolation::{array_row, reserved_row};
use crate::root_isolation::{
    IsolatedRootInterval, IsolatedRootRefinementStatus, RootIsolationConfig, SturmError,
    polynomial_vanishes_at_owned_root, refine_isolated_univariate_polynomial_interval,
};
use crate::work_budget::check_work;

/// Status for constructing a linear-fractional image of an algebraic root.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AlgebraicRootMobiusTransformStatus {
    /// A point witness or an isolating interval selects the exact image.
    Transformed,
    /// The input represented root failed structural validation.
    InvalidEvidence,
    /// The determinant vanishes. This also covers an identically zero
    /// denominator, for which the fraction has no finite domain.
    NonInvertible,
    /// The denominator vanishes at the selected root of an invertible map.
    CertifiedZeroDenominator,
    /// The available proofs did not separate the selected root from a possible
    /// pole, or refinement did not produce a pole-free source interval.
    DenominatorMayVanish,
    /// Local validation refuted the transformed polynomial or its isolator.
    InvalidTransformedEvidence,
    /// Exact comparisons or scalar divisions did not decide.
    Undecided,
    /// The enclosing work scope denied a proof step or stopped publication.
    BudgetExhausted,
    /// Refinement, homogeneous substitution or image selection could not reserve a row.
    StorageUnavailable,
}

/// Report for `beta = (a * alpha + b) / (c * alpha + d)`.
///
/// Coefficients are exact [`Real`] values and are named by their algebraic
/// role. An explicit point can supply a linear equation for its image. For
/// an interval image of a source root of `P(x)` with degree `n`, the polynomial
/// is
///
/// `Q(y) = (a - c*y)^n * P((d*y - b) / (a - c*y))`.
///
/// This is the standard exact inverse-substitution construction for a Mobius
/// transform. A possibly refined source interval is mapped by exact endpoint
/// evaluation after proving the denominator does not cross zero on that branch.
/// No midpoint sampling or primitive tolerance participates in the proof.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicRootMobiusTransformReport {
    /// Final transform status.
    pub status: AlgebraicRootMobiusTransformStatus,
    /// Numerator scale `a`.
    pub numerator_scale: Real,
    /// Numerator offset `b`.
    pub numerator_offset: Real,
    /// Denominator scale `c`.
    pub denominator_scale: Real,
    /// Denominator offset `d`.
    pub denominator_offset: Real,
    /// Selected image on success. An undecided or refuted final validation
    /// can retain the candidate and its diagnostic. Budget exhaustion clears it.
    pub representation: Option<AlgebraicRootRepresentation>,
    /// Compact diagnostic reason.
    pub message: Option<String>,
}

/// Construct the exact linear-fractional image of a represented root.
///
/// The transform is accepted only when the source evidence is valid,
/// `a*d - b*c != 0`, and `c*x + d` is certified nonzero at the selected root.
/// Separate a foreign pole by refining the source. After eight batches
/// of eight bisections, double the cumulative depth for stored rational
/// sources and linear denominators. Each bisection consumes a refinement
/// unit in an active work scope. Pole exclusion and
/// endpoint reversal each reserve a private selector when needed.
/// A refused reservation leaves the source available for retry.
/// The source must carry a valid isolation
/// count. Strict local payload validation checks its stored claim and any
/// point witness. An unwitnessed interval requires a count from the isolator.
/// With a negative determinant, a point maps directly and a proper interval
/// may require refinement before exchanging endpoint ownership.
/// Decisions use the certified part of `policy`, including on a warm cache.
/// If validation cannot decide the mapped bounds, one additional
/// root-refinement unit admits a strict isolation attempt on a closed
/// dyadic enclosure. A second root in that enclosure precludes this proof.
/// A proved pole, an unresolved pole and a stopped work scope have separate
/// statuses. The scope counts instrumented work and observes cancellation at
/// publication. Its unit limits do not bound scalar expression size.
pub fn transform_algebraic_root_mobius(
    root: &AlgebraicRootRepresentation,
    numerator_scale: Real,
    numerator_offset: Real,
    denominator_scale: Real,
    denominator_offset: Real,
    policy: PredicatePolicy,
) -> AlgebraicRootMobiusTransformReport {
    // The report carries no approximation receipt. A terminal sign cannot
    // establish invertibility, exclude a pole or validate an exact image.
    let policy = policy.certified_only();
    if let Some(status) = transform_input_failure(
        &[root],
        AlgebraicRootMobiusTransformStatus::InvalidEvidence,
        AlgebraicRootMobiusTransformStatus::Undecided,
    ) {
        return mobius_report(
            status,
            numerator_scale,
            numerator_offset,
            denominator_scale,
            denominator_offset,
            None,
            Some("algebraic root representation must be valid before transformation".to_owned()),
        );
    }
    let Some(determinant_order) = mobius_determinant_order(
        &numerator_scale,
        &numerator_offset,
        &denominator_scale,
        &denominator_offset,
        policy,
    ) else {
        return mobius_report(
            AlgebraicRootMobiusTransformStatus::Undecided,
            numerator_scale,
            numerator_offset,
            denominator_scale,
            denominator_offset,
            None,
            Some("could not certify linear-fractional determinant".to_owned()),
        );
    };
    if determinant_order == Ordering::Equal {
        return mobius_report(
            AlgebraicRootMobiusTransformStatus::NonInvertible,
            numerator_scale,
            numerator_offset,
            denominator_scale,
            denominator_offset,
            None,
            Some("linear-fractional construction requires nonzero a*d - b*c".to_owned()),
        );
    }

    if root.exact_point_witness().is_some() {
        return transform_exact_point_mobius(
            root,
            numerator_scale,
            numerator_offset,
            denominator_scale,
            denominator_offset,
            policy,
        );
    }

    let denominator_status = denominator_interval_status(
        &root.interval,
        &denominator_scale,
        &denominator_offset,
        policy,
    );
    if denominator_status == DenominatorIntervalStatus::Undecided {
        return mobius_report(
            AlgebraicRootMobiusTransformStatus::Undecided,
            numerator_scale,
            numerator_offset,
            denominator_scale,
            denominator_offset,
            None,
            Some("could not evaluate denominator interval exactly".to_owned()),
        );
    }
    if denominator_status == DenominatorIntervalStatus::MayContainZero {
        return transform_mobius_after_denominator_refinement(
            root,
            numerator_scale,
            numerator_offset,
            denominator_scale,
            denominator_offset,
            policy,
        );
    }

    if determinant_order == Ordering::Less {
        match reversing_interval_requires_refinement(root, policy) {
            Some(true) => {
                return transform_mobius_after_ownership_refinement(
                    root,
                    numerator_scale,
                    numerator_offset,
                    denominator_scale,
                    denominator_offset,
                    policy,
                );
            }
            Some(false) => {}
            None => {
                return mobius_report(
                    AlgebraicRootMobiusTransformStatus::Undecided,
                    numerator_scale,
                    numerator_offset,
                    denominator_scale,
                    denominator_offset,
                    None,
                    Some(
                        "could not decide source endpoint ownership for decreasing Mobius transform"
                            .to_owned(),
                    ),
                );
            }
        }
    }

    let polynomial_coefficients = match mobius_transformed_polynomial(
        &root.polynomial_coefficients,
        &numerator_scale,
        &numerator_offset,
        &denominator_scale,
        &denominator_offset,
        policy,
    ) {
        Ok(Some(row)) => row,
        Ok(None) => {
            return mobius_report(
                AlgebraicRootMobiusTransformStatus::Undecided,
                numerator_scale,
                numerator_offset,
                denominator_scale,
                denominator_offset,
                None,
                Some("could not construct transformed polynomial exactly".to_owned()),
            );
        }
        Err(error) => {
            let status = match error {
                PolynomialProofError::StorageUnavailable => {
                    AlgebraicRootMobiusTransformStatus::StorageUnavailable
                }
                PolynomialProofError::BudgetExceeded(_) => {
                    AlgebraicRootMobiusTransformStatus::BudgetExhausted
                }
            };
            return mobius_report(
                status,
                numerator_scale,
                numerator_offset,
                denominator_scale,
                denominator_offset,
                None,
                None,
            );
        }
    };
    let Some(interval) = mobius_transformed_interval(
        &root.interval,
        &numerator_scale,
        &numerator_offset,
        &denominator_scale,
        &denominator_offset,
        determinant_order,
        policy,
    ) else {
        return mobius_report(
            AlgebraicRootMobiusTransformStatus::Undecided,
            numerator_scale,
            numerator_offset,
            denominator_scale,
            denominator_offset,
            None,
            Some("could not construct transformed interval exactly".to_owned()),
        );
    };
    let mut representation = AlgebraicRootRepresentation {
        constraint_index: root.constraint_index,
        symbol: root.symbol,
        interval_index: root.interval_index,
        polynomial_coefficients,
        interval,
        validation: AlgebraicRootValidationReport {
            status: AlgebraicRootValidationStatus::Valid,
            message: None,
        },
    };
    if let Err(reason) = validate_transported_root_image(&mut representation, policy) {
        return mobius_report(
            if reason == crate::classification::UncertaintyReason::StorageUnavailable {
                AlgebraicRootMobiusTransformStatus::StorageUnavailable
            } else {
                AlgebraicRootMobiusTransformStatus::BudgetExhausted
            },
            numerator_scale,
            numerator_offset,
            denominator_scale,
            denominator_offset,
            None,
            None,
        );
    }
    if !representation.is_valid() {
        return mobius_report(
            if representation.validation.status == AlgebraicRootValidationStatus::Undecided {
                AlgebraicRootMobiusTransformStatus::Undecided
            } else {
                AlgebraicRootMobiusTransformStatus::InvalidTransformedEvidence
            },
            numerator_scale,
            numerator_offset,
            denominator_scale,
            denominator_offset,
            Some(representation),
            Some("transformed algebraic-root evidence did not validate".to_owned()),
        );
    }

    mobius_report(
        AlgebraicRootMobiusTransformStatus::Transformed,
        numerator_scale,
        numerator_offset,
        denominator_scale,
        denominator_offset,
        Some(representation),
        None,
    )
}

/// Test whether the linear denominator vanishes at the owned root. If only a
/// foreign pole remains possible on the interval, refine and retry the map.
#[allow(clippy::too_many_arguments)]
#[cold]
fn transform_mobius_after_denominator_refinement(
    root: &AlgebraicRootRepresentation,
    numerator_scale: Real,
    numerator_offset: Real,
    denominator_scale: Real,
    denominator_offset: Real,
    policy: PredicatePolicy,
) -> AlgebraicRootMobiusTransformReport {
    let denominator_polynomial = [denominator_offset.clone(), denominator_scale.clone()];
    match polynomial_vanishes_at_owned_root(
        &root.polynomial_coefficients,
        &denominator_polynomial,
        &root.interval,
        policy,
    ) {
        Ok(true) => mobius_report(
            AlgebraicRootMobiusTransformStatus::CertifiedZeroDenominator,
            numerator_scale,
            numerator_offset,
            denominator_scale,
            denominator_offset,
            None,
            Some("denominator vanishes at the selected algebraic root".to_owned()),
        ),
        Ok(false) => {
            let refined = match refine_away_from_linear_pole(
                root,
                &denominator_scale,
                &denominator_offset,
                policy,
            ) {
                Ok(root) => root,
                Err(IsolatedRootRefinementStatus::StorageUnavailable) => {
                    return mobius_report(
                        AlgebraicRootMobiusTransformStatus::StorageUnavailable,
                        numerator_scale,
                        numerator_offset,
                        denominator_scale,
                        denominator_offset,
                        None,
                        None,
                    );
                }
                Err(_) => return mobius_report(
                    AlgebraicRootMobiusTransformStatus::DenominatorMayVanish,
                    numerator_scale,
                    numerator_offset,
                    denominator_scale,
                    denominator_offset,
                    None,
                    Some(
                        "could not produce a pole-free source interval within the refinement bound"
                            .to_owned(),
                    ),
                ),
            };
            transform_algebraic_root_mobius(
                &refined[0],
                numerator_scale,
                numerator_offset,
                denominator_scale,
                denominator_offset,
                policy,
            )
        }
        Err(SturmError::StorageUnavailable) => mobius_report(
            AlgebraicRootMobiusTransformStatus::StorageUnavailable,
            numerator_scale,
            numerator_offset,
            denominator_scale,
            denominator_offset,
            None,
            None,
        ),
        Err(_) => mobius_report(
            AlgebraicRootMobiusTransformStatus::DenominatorMayVanish,
            numerator_scale,
            numerator_offset,
            denominator_scale,
            denominator_offset,
            None,
            Some(
                "denominator may vanish at the selected root or on its source interval".to_owned(),
            ),
        ),
    }
}

/// Refine a boundary-root isolator before a decreasing map reverses endpoint
/// ownership. Inconclusive refinement returns undecided, and a stopped
/// work scope takes precedence when publishing the report.
#[allow(clippy::too_many_arguments)]
#[cold]
fn transform_mobius_after_ownership_refinement(
    root: &AlgebraicRootRepresentation,
    numerator_scale: Real,
    numerator_offset: Real,
    denominator_scale: Real,
    denominator_offset: Real,
    policy: PredicatePolicy,
) -> AlgebraicRootMobiusTransformReport {
    let refined =
        match refine_reversed_algebraic_root_ownership(root, policy) {
            Ok(refined) => refined,
            Err(IsolatedRootRefinementStatus::StorageUnavailable) => {
                return mobius_report(
                    AlgebraicRootMobiusTransformStatus::StorageUnavailable,
                    numerator_scale,
                    numerator_offset,
                    denominator_scale,
                    denominator_offset,
                    None,
                    None,
                );
            }
            Err(_) => return mobius_report(
                AlgebraicRootMobiusTransformStatus::Undecided,
                numerator_scale,
                numerator_offset,
                denominator_scale,
                denominator_offset,
                None,
                Some(
                    "could not refine source endpoint ownership for decreasing Mobius transform"
                        .to_owned(),
                ),
            ),
        };
    transform_algebraic_root_mobius(
        &refined[0],
        numerator_scale,
        numerator_offset,
        denominator_scale,
        denominator_offset,
        policy,
    )
}

/// Evaluate the fraction at the stored point witness. Rational inputs admit
/// direct division. Other coefficients require a decided denominator sign.
#[allow(clippy::too_many_arguments)]
fn transform_exact_point_mobius(
    root: &AlgebraicRootRepresentation,
    numerator_scale: Real,
    numerator_offset: Real,
    denominator_scale: Real,
    denominator_offset: Real,
    policy: PredicatePolicy,
) -> AlgebraicRootMobiusTransformReport {
    let witness = root
        .exact_point_witness()
        .expect("exact-point Mobius path requires a point witness");
    if let (Some(witness), Some(a), Some(b), Some(c), Some(d)) = (
        witness.exact_rational_ref(),
        numerator_scale.exact_rational_ref(),
        numerator_offset.exact_rational_ref(),
        denominator_scale.exact_rational_ref(),
        denominator_offset.exact_rational_ref(),
    ) {
        let Some(value) = eval_rational_mobius_values(witness, a, b, c, d) else {
            return mobius_report(
                AlgebraicRootMobiusTransformStatus::CertifiedZeroDenominator,
                numerator_scale,
                numerator_offset,
                denominator_scale,
                denominator_offset,
                None,
                Some("denominator vanishes at the exact source point".to_owned()),
            );
        };
        return exact_mobius_image(
            root,
            numerator_scale,
            numerator_offset,
            denominator_scale,
            denominator_offset,
            value,
        );
    }
    let denominator = denominator_scale.clone() * witness.clone() + denominator_offset.clone();
    match compare_reals(&denominator, &Real::zero(), policy).value() {
        Some(Ordering::Equal) => {
            return mobius_report(
                AlgebraicRootMobiusTransformStatus::CertifiedZeroDenominator,
                numerator_scale,
                numerator_offset,
                denominator_scale,
                denominator_offset,
                None,
                Some("denominator vanishes at the exact source point".to_owned()),
            );
        }
        Some(Ordering::Less | Ordering::Greater) => {}
        None => {
            return mobius_report(
                AlgebraicRootMobiusTransformStatus::Undecided,
                numerator_scale,
                numerator_offset,
                denominator_scale,
                denominator_offset,
                None,
                Some("could not certify the denominator at the exact source point".to_owned()),
            );
        }
    }
    let Some(value) = eval_mobius(
        witness,
        &numerator_scale,
        &numerator_offset,
        &denominator_scale,
        &denominator_offset,
        policy,
    ) else {
        return mobius_report(
            AlgebraicRootMobiusTransformStatus::Undecided,
            numerator_scale,
            numerator_offset,
            denominator_scale,
            denominator_offset,
            None,
            Some("could not evaluate the Mobius transform at the exact source point".to_owned()),
        );
    };
    exact_mobius_image(
        root,
        numerator_scale,
        numerator_offset,
        denominator_scale,
        denominator_offset,
        value,
    )
}

/// Narrow and revalidate the source until the closed denominator range excludes
/// zero. Both independent division and Möbius substitution need this
/// proof before inverting the endpoints. The caller must exclude a
/// selected pole before adaptive refinement. The remaining pole then
/// has positive distance from the selected root. Preserve failures.
/// Stagnation, failed revalidation or the end of the schedule leave the proof
/// undecided. Reserve a private copy so a failed attempt can be retried.
pub(crate) fn refine_away_from_linear_pole(
    root: &AlgebraicRootRepresentation,
    denominator_scale: &Real,
    denominator_offset: &Real,
    policy: PredicatePolicy,
) -> Result<Box<[AlgebraicRootRepresentation; 1]>, IsolatedRootRefinementStatus> {
    let mut owner = crate::algebraic::copy_boxed_selector(root)
        .map_err(|_| IsolatedRootRefinementStatus::StorageUnavailable)?;
    let refined_root = &mut owner[0];
    for steps in crate::algebraic::image_refinement_batches(|| {
        denominator_scale.exact_rational_ref().is_some()
            && denominator_offset.exact_rational_ref().is_some()
            && crate::algebraic::rational_image_source(
                &root.interval,
                &root.polynomial_coefficients,
            )
    }) {
        let refinement = refine_isolated_univariate_polynomial_interval(
            &refined_root.polynomial_coefficients,
            &refined_root.interval,
            RootIsolationConfig {
                policy,
                max_interval_width: None,
                max_refinement_steps: steps,
            },
        );
        if !matches!(
            refinement.status,
            IsolatedRootRefinementStatus::Refined | IsolatedRootRefinementStatus::ExactRoot
        ) {
            return Err(refinement.status);
        }
        let interval = refinement
            .refined_interval
            .ok_or(IsolatedRootRefinementStatus::Undecided)?;
        if interval == refined_root.interval {
            return Err(IsolatedRootRefinementStatus::Undecided);
        }
        refined_root.interval = interval;
        refined_root.validation = validate_algebraic_root_representation(refined_root, policy);
        if !refined_root.is_valid() {
            return Err(IsolatedRootRefinementStatus::Undecided);
        }
        match denominator_interval_status(
            &refined_root.interval,
            denominator_scale,
            denominator_offset,
            policy,
        ) {
            DenominatorIntervalStatus::ExcludesZero => return Ok(owner),
            DenominatorIntervalStatus::MayContainZero => {}
            DenominatorIntervalStatus::Undecided => {
                return Err(IsolatedRootRefinementStatus::Undecided);
            }
        }
    }
    Err(IsolatedRootRefinementStatus::Undecided)
}

/// Decide the sign of ad − bc, using rational factor signs when one product
/// vanishes. Other scalar coefficients use the supplied comparison policy.
fn mobius_determinant_order(
    numerator_scale: &Real,
    numerator_offset: &Real,
    denominator_scale: &Real,
    denominator_offset: &Real,
    policy: PredicatePolicy,
) -> Option<Ordering> {
    if let (Some(a), Some(b), Some(c), Some(d)) = (
        numerator_scale.exact_rational_ref(),
        numerator_offset.exact_rational_ref(),
        denominator_scale.exact_rational_ref(),
        denominator_offset.exact_rational_ref(),
    ) {
        if b.is_zero() || c.is_zero() {
            return Some(rational_product_order(a, d));
        }
        if a.is_zero() || d.is_zero() {
            return Some(rational_product_order(b, c).reverse());
        }
        return Some(rational_order(&(a * d - b * c)));
    }
    let determinant = numerator_scale.clone() * denominator_offset.clone()
        - numerator_offset.clone() * denominator_scale.clone();
    compare_reals(&determinant, &Real::zero(), policy).value()
}

/// Publish the known image value as a linear polynomial with a point witness
/// and the original source identifiers.
#[inline(always)]
fn exact_mobius_image(
    root: &AlgebraicRootRepresentation,
    numerator_scale: Real,
    numerator_offset: Real,
    denominator_scale: Real,
    denominator_offset: Real,
    value: Real,
) -> AlgebraicRootMobiusTransformReport {
    let (status, representation) = match canonical_linear_value_representation(root, value) {
        Ok(point) => (AlgebraicRootMobiusTransformStatus::Transformed, Some(point)),
        Err(_) => (AlgebraicRootMobiusTransformStatus::StorageUnavailable, None),
    };
    mobius_report(
        status,
        numerator_scale,
        numerator_offset,
        denominator_scale,
        denominator_offset,
        representation,
        None,
    )
}

/// Composes a univariate polynomial with a linear-fractional parameter map.
///
/// For ascending power-basis coefficients of `P`, let `n = polynomial.len() - 1`.
/// This supplied homogeneous degree includes trailing zeros. The result is the trimmed
/// power-basis coefficients of
///
/// `(c*x + d)^n * P((a*x + b) / (c*x + d))`.
///
/// Each trailing zero in the input contributes a factor of `c*x + d`.
/// Callers using the result for root finding must retain the original
/// denominator guard. This formal substitution also accepts singular maps.
/// Empty input or an undecided coefficient trim returns `Ok(None)`. A
/// nonempty zero polynomial yields one zero coefficient. Only certified
/// signs may determine the degree, even under the approximate policy.
///
/// A refused row or stopped work scope returns [`PolynomialProofError`]
/// without an alternative expansion or partial output. Work checks poll
/// between steps without charging refinement units. Scalar arithmetic
/// and its integer storage have no separate bound here.
pub fn compose_univariate_polynomial_linear_fractional(
    polynomial: &[Real],
    numerator_scale: &Real,
    numerator_offset: &Real,
    denominator_scale: &Real,
    denominator_offset: &Real,
    policy: PredicatePolicy,
) -> Result<Option<Vec<Real>>, PolynomialProofError> {
    // `mobius_transformed_polynomial` accepts the forward root map
    // `y = (a*x+b)/(c*x+d)` and performs its inverse substitution. Supplying
    // the inverse map here makes that same authority perform the requested
    // direct composition without duplicating homogeneous Horner machinery.
    let inverse_numerator_scale = denominator_offset.clone();
    let inverse_numerator_offset = -numerator_offset.clone();
    let inverse_denominator_scale = -denominator_scale.clone();
    let inverse_denominator_offset = numerator_scale.clone();
    mobius_transformed_polynomial(
        polynomial,
        &inverse_numerator_scale,
        &inverse_numerator_offset,
        &inverse_denominator_scale,
        &inverse_denominator_offset,
        policy.certified_only(),
    )
}

/// Substitute the inverse root map homogeneously. All-rational input uses
/// rational Horner arithmetic. Otherwise try symbolic Horner and then the
/// expanded sum if trimming could not establish the result.
#[inline(never)]
fn mobius_transformed_polynomial(
    polynomial: &[Real],
    numerator_scale: &Real,
    numerator_offset: &Real,
    denominator_scale: &Real,
    denominator_offset: &Real,
    policy: PredicatePolicy,
) -> Result<Option<Vec<Real>>, PolynomialProofError> {
    check_work()?;
    if polynomial.is_empty() {
        return Ok(None);
    }
    let row = if polynomial
        .iter()
        .chain([
            numerator_scale,
            numerator_offset,
            denominator_scale,
            denominator_offset,
        ])
        .all(|coefficient| coefficient.exact_rational_ref().is_some())
    {
        Some(mobius_transformed_polynomial_horner(
            polynomial,
            numerator_scale,
            numerator_offset,
            denominator_scale,
            denominator_offset,
        )?)
    } else if let Some(transformed) = mobius_transformed_polynomial_real_horner(
        polynomial,
        numerator_scale,
        numerator_offset,
        denominator_scale,
        denominator_offset,
        policy,
    )? {
        Some(transformed)
    } else {
        check_work()?;
        mobius_transformed_polynomial_power_sum(
            polynomial,
            numerator_scale,
            numerator_offset,
            denominator_scale,
            denominator_offset,
            policy,
        )?
    };
    check_work()?;
    Ok(row)
}

/// Accumulate the inverse numerator and denominator powers by homogeneous
/// Horner evaluation on exact scalars. Trim the result under the given policy.
fn mobius_transformed_polynomial_real_horner(
    polynomial: &[Real],
    numerator_scale: &Real,
    numerator_offset: &Real,
    denominator_scale: &Real,
    denominator_offset: &Real,
    policy: PredicatePolicy,
) -> Result<Option<Vec<Real>>, PolynomialProofError> {
    let inverse_numerator = (-numerator_offset.clone(), denominator_offset);
    let inverse_denominator = (numerator_scale, -denominator_scale.clone());
    let mut transformed = reserved_row(polynomial.len())?;
    transformed.push(polynomial.last().expect("nonempty substitution").clone());
    let mut denominator_power = reserved_row(polynomial.len())?;
    denominator_power.push(Real::one());
    for coefficient in polynomial[..polynomial.len() - 1].iter().rev() {
        check_work()?;
        real_polynomial_mul_linear_in_place(
            &mut transformed,
            &inverse_numerator.0,
            inverse_numerator.1,
        );
        real_polynomial_mul_linear_in_place(
            &mut denominator_power,
            inverse_denominator.0,
            &inverse_denominator.1,
        );
        for (target, basis) in transformed.iter_mut().zip(&denominator_power) {
            *target = target.clone() + coefficient.clone() * basis.clone();
        }
    }
    Ok(trim_polynomial(transformed, policy))
}

/// Multiply nonempty ascending coefficients by constant + linear·x. The caller
/// preallocates one spare slot. Descending writes preserve the old coefficients.
fn real_polynomial_mul_linear_in_place(polynomial: &mut Vec<Real>, constant: &Real, linear: &Real) {
    let old_len = polynomial.len();
    debug_assert!(old_len < polynomial.capacity());
    polynomial.push(polynomial[old_len - 1].clone() * linear.clone());
    for index in (1..old_len).rev() {
        polynomial[index] = polynomial[index].clone() * constant.clone()
            + polynomial[index - 1].clone() * linear.clone();
    }
    polynomial[0] = polynomial[0].clone() * constant.clone();
}

/// Expand each coefficient against complementary powers of the inverse numerator
/// and denominator, sum by power, and trim under policy.
fn mobius_transformed_polynomial_power_sum(
    polynomial: &[Real],
    numerator_scale: &Real,
    numerator_offset: &Real,
    denominator_scale: &Real,
    denominator_offset: &Real,
    policy: PredicatePolicy,
) -> Result<Option<Vec<Real>>, PolynomialProofError> {
    let degree = polynomial.len() - 1;
    let inverse_numerator = [-numerator_offset.clone(), denominator_offset.clone()];
    let inverse_denominator = [numerator_scale.clone(), -denominator_scale.clone()];
    let mut transformed = reserved_row(polynomial.len())?;
    transformed.resize(polynomial.len(), Real::zero());
    for (power, coefficient) in polynomial.iter().enumerate() {
        check_work()?;
        let left = polynomial_pow(&inverse_numerator, power)?;
        let right = polynomial_pow(&inverse_denominator, degree - power)?;
        let mut term = polynomial_mul(&left, &right)?;
        for value in &mut term {
            *value = value.clone() * coefficient.clone();
        }
        // Complementary exponents give exactly degree + 1 slots.
        debug_assert_eq!(term.len(), transformed.len());
        for (sum, value) in transformed.iter_mut().zip(term) {
            *sum = sum.clone() + value;
        }
    }
    Ok(trim_polynomial(transformed, policy))
}

/// Perform homogeneous Horner evaluation on rational inputs. A constant inverse
/// denominator uses a scalar power. The caller verified a nonempty
/// rational input and map. Both work rows and the output are fallible.
fn mobius_transformed_polynomial_horner(
    polynomial: &[Real],
    numerator_scale: &Real,
    numerator_offset: &Real,
    denominator_scale: &Real,
    denominator_offset: &Real,
) -> Result<Vec<Real>, PolynomialProofError> {
    let inverse_numerator = (
        -numerator_offset
            .exact_rational_ref()
            .expect("verified rational input"),
        denominator_offset
            .exact_rational_ref()
            .expect("verified rational input"),
    );
    let inverse_denominator = (
        numerator_scale
            .exact_rational_ref()
            .expect("verified rational input"),
        -denominator_scale
            .exact_rational_ref()
            .expect("verified rational input"),
    );
    let mut transformed = reserved_row(polynomial.len())?;
    transformed.push(
        polynomial
            .last()
            .expect("nonempty substitution")
            .exact_rational_ref()
            .expect("verified rational row")
            .clone(),
    );
    if inverse_denominator.1.is_zero() {
        let mut denominator_power = Rational::one();
        for coefficient in polynomial[..polynomial.len() - 1].iter().rev() {
            check_work()?;
            rational_polynomial_mul_linear_in_place(
                &mut transformed,
                &inverse_numerator.0,
                inverse_numerator.1,
            );
            denominator_power = &denominator_power * inverse_denominator.0;
            transformed[0] = &transformed[0]
                + coefficient
                    .exact_rational_ref()
                    .expect("verified rational input")
                    * &denominator_power;
        }
        return trim_rational_polynomial_into_reals(transformed);
    }
    let mut denominator_power = reserved_row(polynomial.len())?;
    denominator_power.push(Rational::one());
    for coefficient in polynomial[..polynomial.len() - 1].iter().rev() {
        check_work()?;
        rational_polynomial_mul_linear_in_place(
            &mut transformed,
            &inverse_numerator.0,
            inverse_numerator.1,
        );
        rational_polynomial_mul_linear_in_place(
            &mut denominator_power,
            inverse_denominator.0,
            &inverse_denominator.1,
        );
        let coefficient = coefficient
            .exact_rational_ref()
            .expect("verified rational input");
        for (target, basis) in transformed.iter_mut().zip(&denominator_power) {
            *target = &*target + coefficient * basis;
        }
    }
    trim_rational_polynomial_into_reals(transformed)
}

/// Remove high zero coefficients, retaining one for a nonempty zero polynomial,
/// then embed the remaining rationals as exact scalars.
fn trim_rational_polynomial_into_reals(
    mut polynomial: Vec<Rational>,
) -> Result<Vec<Real>, PolynomialProofError> {
    while polynomial.len() > 1 && polynomial.last().is_some_and(Rational::is_zero) {
        polynomial.pop();
    }
    check_work()?;
    let mut row = reserved_row(polynomial.len())?;
    row.extend(polynomial.into_iter().map(Real::from));
    Ok(row)
}

/// Multiply nonempty rational coefficients by a linear factor in descending
/// index order. The Horner caller reserves one slot for the new leading term.
fn rational_polynomial_mul_linear_in_place(
    polynomial: &mut Vec<Rational>,
    constant: &Rational,
    linear: &Rational,
) {
    let old_len = polynomial.len();
    debug_assert!(old_len < polynomial.capacity());
    polynomial.push(&polynomial[old_len - 1] * linear);
    for index in (1..old_len).rev() {
        polynomial[index] = &polynomial[index] * constant + &polynomial[index - 1] * linear;
    }
    polynomial[0] = &polynomial[0] * constant;
}

/// Map both bounds of a pole-free isolator and order them by determinant sign.
/// Transport the count and any rational point image. Evaluation can fail.
fn mobius_transformed_interval(
    interval: &IsolatedRootInterval,
    numerator_scale: &Real,
    numerator_offset: &Real,
    denominator_scale: &Real,
    denominator_offset: &Real,
    determinant_order: Ordering,
    policy: PredicatePolicy,
) -> Option<IsolatedRootInterval> {
    let first = eval_mobius(
        &interval.lower,
        numerator_scale,
        numerator_offset,
        denominator_scale,
        denominator_offset,
        policy,
    )?;
    let second = eval_mobius(
        &interval.upper,
        numerator_scale,
        numerator_offset,
        denominator_scale,
        denominator_offset,
        policy,
    )?;
    let (lower, upper) = match determinant_order {
        Ordering::Less => (second, first),
        Ordering::Greater => (first, second),
        Ordering::Equal => return None,
    };
    let exact_root = match &interval.exact_root {
        Some(root) => {
            let value = eval_mobius(
                root,
                numerator_scale,
                numerator_offset,
                denominator_scale,
                denominator_offset,
                policy,
            )?;
            value.exact_rational_ref().is_some().then_some(value)
        }
        None => None,
    };
    Some(IsolatedRootInterval {
        lower,
        upper,
        exact_root,
        distinct_root_count: interval.distinct_root_count,
    })
}

/// Result of checking the denominator across both isolator bounds.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum DenominatorIntervalStatus {
    /// The closed denominator range stays strictly on one side of zero.
    ExcludesZero,
    /// Zero occurs in the range or its exclusion could not be established.
    MayContainZero,
    /// Neither ordering the endpoint values nor testing their signs decided the range.
    Undecided,
}

/// Check the affine denominator on the closed source interval. A rational
/// linear function excludes zero exactly when both endpoint signs agree and
/// are strict. Symbolic zero containment can remain possible.
fn denominator_interval_status(
    interval: &IsolatedRootInterval,
    scale: &Real,
    offset: &Real,
    policy: PredicatePolicy,
) -> DenominatorIntervalStatus {
    if let (Some(lower), Some(upper), Some(scale), Some(offset)) = (
        interval.lower.exact_rational_ref(),
        interval.upper.exact_rational_ref(),
        scale.exact_rational_ref(),
        offset.exact_rational_ref(),
    ) {
        if scale.is_zero() {
            return if matches!(rational_order(offset), Ordering::Less | Ordering::Greater) {
                DenominatorIntervalStatus::ExcludesZero
            } else {
                DenominatorIntervalStatus::MayContainZero
            };
        }
        let is_point = lower == upper;
        let lower = scale * lower + offset;
        let lower = rational_order(&lower);
        if is_point {
            return if matches!(lower, Ordering::Less | Ordering::Greater) {
                DenominatorIntervalStatus::ExcludesZero
            } else {
                DenominatorIntervalStatus::MayContainZero
            };
        }
        let upper = scale * upper + offset;
        let upper = rational_order(&upper);
        return if matches!(
            (lower, upper),
            (Ordering::Less, Ordering::Less) | (Ordering::Greater, Ordering::Greater)
        ) {
            DenominatorIntervalStatus::ExcludesZero
        } else {
            DenominatorIntervalStatus::MayContainZero
        };
    }
    let mut endpoints = [
        scale * &interval.lower + offset,
        scale * &interval.upper + offset,
    ];
    let ordered = sort_reals_with_policy(&mut endpoints, policy).is_some();
    let zero = Real::zero();
    let first = compare_reals(&endpoints[0], &zero, policy).value();
    if ordered && first.is_none() {
        return DenominatorIntervalStatus::MayContainZero;
    }
    let second = compare_reals(&endpoints[1], &zero, policy).value();
    // An affine denominator takes every value between its endpoint values.
    // Two strict signs on the same side exclude a pole in either order.
    match (first, second) {
        (Some(Ordering::Less), Some(Ordering::Less))
        | (Some(Ordering::Greater), Some(Ordering::Greater)) => {
            DenominatorIntervalStatus::ExcludesZero
        }
        (Some(_), Some(_)) | (Some(Ordering::Equal), _) | (_, Some(Ordering::Equal)) => {
            DenominatorIntervalStatus::MayContainZero
        }
        _ if ordered => DenominatorIntervalStatus::MayContainZero,
        _ => DenominatorIntervalStatus::Undecided,
    }
}

/// Evaluate the fraction at one scalar using rational arithmetic when available.
/// If symbolic division fails, try an inverse guarded by a policy sign decision.
fn eval_mobius(
    value: &Real,
    numerator_scale: &Real,
    numerator_offset: &Real,
    denominator_scale: &Real,
    denominator_offset: &Real,
    policy: PredicatePolicy,
) -> Option<Real> {
    if let (Some(value), Some(a), Some(b), Some(c), Some(d)) = (
        value.exact_rational_ref(),
        numerator_scale.exact_rational_ref(),
        numerator_offset.exact_rational_ref(),
        denominator_scale.exact_rational_ref(),
        denominator_offset.exact_rational_ref(),
    ) {
        return eval_rational_mobius_values(value, a, b, c, d);
    }
    let numerator = numerator_scale.clone() * value.clone() + numerator_offset.clone();
    let denominator = denominator_scale.clone() * value.clone() + denominator_offset.clone();
    match numerator / denominator {
        Ok(quotient) => Some(quotient),
        Err(_) => eval_mobius_policy_fallback(
            value,
            numerator_scale,
            numerator_offset,
            denominator_scale,
            denominator_offset,
            policy,
        ),
    }
}

/// Return the exact rational image at one rational argument, or None at a pole.
fn eval_rational_mobius_values(
    value: &Rational,
    numerator_scale: &Rational,
    numerator_offset: &Rational,
    denominator_scale: &Rational,
    denominator_offset: &Rational,
) -> Option<Real> {
    let numerator = numerator_scale * value + numerator_offset;
    let denominator = denominator_scale * value + denominator_offset;
    (!denominator.is_zero()).then(|| Real::from(numerator / denominator))
}

/// Retry a failed scalar division only after a strict denominator sign has
/// been decided under policy. The guarded inverse itself may fail.
#[allow(clippy::too_many_arguments)]
#[cold]
fn eval_mobius_policy_fallback(
    value: &Real,
    numerator_scale: &Real,
    numerator_offset: &Real,
    denominator_scale: &Real,
    denominator_offset: &Real,
    policy: PredicatePolicy,
) -> Option<Real> {
    let denominator = denominator_scale.clone() * value.clone() + denominator_offset.clone();
    if !matches!(
        compare_reals(&denominator, &Real::zero(), policy).value(),
        Some(Ordering::Less | Ordering::Greater)
    ) {
        return None;
    }
    let numerator = numerator_scale.clone() * value.clone() + numerator_offset.clone();
    Some(numerator * denominator.inverse_ref_assuming_nonzero().ok()?)
}

/// Order an exact rational relative to zero using its stored sign.
fn rational_order(value: &Rational) -> Ordering {
    if value.is_negative() {
        Ordering::Less
    } else if value.is_zero() {
        Ordering::Equal
    } else {
        Ordering::Greater
    }
}

/// Determine the sign of a rational product from its factor signs, without
/// constructing the product.
fn rational_product_order(left: &Rational, right: &Rational) -> Ordering {
    match (rational_order(left), rational_order(right)) {
        (Ordering::Equal, _) | (_, Ordering::Equal) => Ordering::Equal,
        (Ordering::Less, Ordering::Greater) | (Ordering::Greater, Ordering::Less) => Ordering::Less,
        (Ordering::Less, Ordering::Less) | (Ordering::Greater, Ordering::Greater) => {
            Ordering::Greater
        }
    }
}

/// Raise a nonempty coefficient vector to an integer power by repeated
/// convolution. Exponent zero yields the constant polynomial one.
fn polynomial_pow(base: &[Real], exponent: usize) -> Result<Vec<Real>, PolynomialProofError> {
    let mut result = array_row([Real::one()])?;
    for _ in 0..exponent {
        check_work()?;
        result = polynomial_mul(&result, base)?;
    }
    Ok(result)
}

/// Retain all four supplied map coefficients with the terminal status, optional
/// image evidence and diagnostic. A stopped work scope clears the candidate
/// and supplies the recorded resource failure.
fn mobius_report(
    mut status: AlgebraicRootMobiusTransformStatus,
    numerator_scale: Real,
    numerator_offset: Real,
    denominator_scale: Real,
    denominator_offset: Real,
    mut representation: Option<AlgebraicRootRepresentation>,
    mut message: Option<String>,
) -> AlgebraicRootMobiusTransformReport {
    if let Some(error) = crate::work_budget::exhaustion() {
        status = AlgebraicRootMobiusTransformStatus::BudgetExhausted;
        representation = None;
        message = Some(error.to_string());
    }
    AlgebraicRootMobiusTransformReport {
        status,
        numerator_scale,
        numerator_offset,
        denominator_scale,
        denominator_offset,
        representation,
        message,
    }
}

/// Exact point, interval ownership, pole and polynomial substitution witnesses.
#[cfg(test)]
mod tests {
    use proptest::prelude::*;

    use super::*;
    use crate::root_isolation::{
        IsolatedRootRefinementStatus, RootIsolationConfig,
        refine_isolated_univariate_polynomial_interval,
    };

    /// Embed fixture integers exactly as scalar coefficients or interval bounds.
    fn real(value: i64) -> Real {
        Real::from(value)
    }

    /// Select the positive root of x² − 2 in (1, 2] without materializing a point.
    fn sqrt_two() -> AlgebraicRootRepresentation {
        AlgebraicRootRepresentation {
            constraint_index: 0,
            symbol: crate::SymbolId(0),
            interval_index: 0,
            polynomial_coefficients: vec![real(-2), Real::zero(), Real::one()],
            interval: IsolatedRootInterval {
                lower: real(1),
                upper: real(2),
                exact_root: None,
                distinct_root_count: 1,
            },
            validation: AlgebraicRootValidationReport {
                status: AlgebraicRootValidationStatus::Valid,
                message: None,
            },
        }
    }

    /// Scale √2 by one half and check the transformed quadratic and its isolator.
    #[test]
    fn mobius_transform_constructs_inverse_of_sqrt_two() {
        let report = transform_algebraic_root_mobius(
            &sqrt_two(),
            Real::one(),
            Real::zero(),
            Real::zero(),
            real(2),
            PredicatePolicy::APPROXIMATE_512,
        );

        assert_eq!(
            report.status,
            AlgebraicRootMobiusTransformStatus::Transformed
        );
        let root = report.representation.as_ref().unwrap();
        assert_eq!(
            root.polynomial_coefficients,
            vec![real(-2), Real::zero(), real(4)]
        );
        assert_eq!(root.interval.lower, (real(1) / real(2)).unwrap());
        assert_eq!(root.interval.upper, Real::one());
        assert!(root.is_valid());
    }

    /// Map the point 2 to 2√2 + π and check the linear defining equation and point witness.
    #[test]
    fn mobius_transform_retains_an_arbitrary_exact_point_witness() {
        let source = AlgebraicRootRepresentation {
            constraint_index: 0,
            symbol: crate::SymbolId(0),
            interval_index: 0,
            polynomial_coefficients: vec![real(-2), Real::one()],
            interval: IsolatedRootInterval {
                lower: real(2),
                upper: real(2),
                exact_root: Some(real(2)),
                distinct_root_count: 1,
            },
            validation: AlgebraicRootValidationReport {
                status: AlgebraicRootValidationStatus::Valid,
                message: None,
            },
        };
        let scale = real(2).sqrt().unwrap();
        let offset = Real::pi();
        let expected = real(2) * scale.clone() + offset.clone();
        let report = transform_algebraic_root_mobius(
            &source,
            scale,
            offset,
            Real::zero(),
            Real::one(),
            PredicatePolicy::STRICT,
        );

        assert_eq!(
            report.status,
            AlgebraicRootMobiusTransformStatus::Transformed
        );
        let transformed = report.representation.expect("exact-Real point image");
        assert_eq!(transformed.exact_point_witness(), Some(&expected));
        assert_eq!(transformed.interval.lower, expected);
        assert_eq!(
            validate_algebraic_root_representation(&transformed, PredicatePolicy::STRICT).status,
            AlgebraicRootValidationStatus::Valid
        );
    }

    /// Scale both numerator and denominator by the same positive symbolic scalar and recover the original bounds.
    #[test]
    fn mobius_interval_reuses_policy_nonzero_denominator() {
        let scale = crate::test_support::exact_normal_positive();
        let report = transform_algebraic_root_mobius(
            &sqrt_two(),
            scale.clone(),
            Real::zero(),
            Real::zero(),
            scale,
            PredicatePolicy::STRICT,
        );
        assert_eq!(
            report.status,
            AlgebraicRootMobiusTransformStatus::Transformed
        );
        let transformed = report.representation.expect("identity Mobius image");
        assert_eq!(
            compare_reals(
                &transformed.interval.lower,
                &Real::one(),
                PredicatePolicy::STRICT,
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            compare_reals(
                &transformed.interval.upper,
                &real(2),
                PredicatePolicy::STRICT,
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert!(transformed.is_valid());

        assert!(
            eval_mobius(
                &Real::one(),
                &Real::one(),
                &Real::zero(),
                &Real::zero(),
                &crate::test_support::terminal_zero(),
                PredicatePolicy::STRICT,
            )
            .is_none()
        );
    }

    /// Check the defining coefficients and both endpoint images of (x + 1)/(x + 3).
    #[test]
    fn mobius_transform_constructs_shifted_reciprocal() {
        let report = transform_algebraic_root_mobius(
            &sqrt_two(),
            Real::one(),
            real(1),
            Real::one(),
            real(3),
            PredicatePolicy::APPROXIMATE_512,
        );

        assert_eq!(
            report.status,
            AlgebraicRootMobiusTransformStatus::Transformed
        );
        let root = report.representation.as_ref().unwrap();
        assert_eq!(
            root.polynomial_coefficients,
            vec![real(-1), real(-2), real(7)]
        );
        assert_eq!(root.interval.lower, (real(1) / real(2)).unwrap());
        assert_eq!(root.interval.upper, (real(3) / real(5)).unwrap());
        assert!(root.is_valid());
    }

    /// Reflect an interval with an excluded endpoint root and another with an owned
    /// endpoint root, then verify both selected images.
    #[test]
    fn decreasing_mobius_transform_excludes_a_foreign_source_endpoint_root() {
        let source = AlgebraicRootRepresentation {
            polynomial_coefficients: vec![real(2), real(-2), real(-1), Real::one()],
            ..sqrt_two()
        };

        let report = transform_algebraic_root_mobius(
            &source,
            real(-1),
            Real::zero(),
            Real::zero(),
            Real::one(),
            PredicatePolicy::STRICT,
        );

        assert_eq!(
            report.status,
            AlgebraicRootMobiusTransformStatus::Transformed
        );
        let transformed = report.representation.expect("refined reflected root");
        assert!(crate::test_support::real_order(&transformed.interval.upper, &real(-1)).is_lt());
        assert!(matches!(
            refine_isolated_univariate_polynomial_interval(
                &transformed.polynomial_coefficients,
                &transformed.interval,
                RootIsolationConfig {
                    policy: PredicatePolicy::STRICT,
                    max_interval_width: None,
                    max_refinement_steps: 0,
                },
            )
            .status,
            IsolatedRootRefinementStatus::Refined | IsolatedRootRefinementStatus::ExactRoot
        ));

        let selected_upper_endpoint = AlgebraicRootRepresentation {
            polynomial_coefficients: vec![real(-2), Real::one()],
            ..sqrt_two()
        };
        let endpoint_report = transform_algebraic_root_mobius(
            &selected_upper_endpoint,
            real(-1),
            Real::zero(),
            Real::zero(),
            Real::one(),
            PredicatePolicy::STRICT,
        );
        assert_eq!(
            endpoint_report.status,
            AlgebraicRootMobiusTransformStatus::Transformed
        );
        let endpoint_image = endpoint_report
            .representation
            .expect("owned endpoint must survive reversal");
        assert_eq!(endpoint_image.interval.lower, real(-2));
        assert_eq!(endpoint_image.interval.upper, real(-2));
        assert_eq!(endpoint_image.interval.exact_root, Some(real(-2)));
    }

    /// Separate the source root from a pole at the excluded lower bound before taking its reciprocal shift.
    #[test]
    fn mobius_transform_refines_away_from_an_excluded_endpoint_pole() {
        let report = transform_algebraic_root_mobius(
            &sqrt_two(),
            Real::zero(),
            Real::one(),
            Real::one(),
            real(-1),
            PredicatePolicy::STRICT,
        );

        assert_eq!(
            report.status,
            AlgebraicRootMobiusTransformStatus::Transformed
        );
        let transformed = report.representation.expect("pole-free reciprocal image");
        assert!(matches!(
            refine_isolated_univariate_polynomial_interval(
                &transformed.polynomial_coefficients,
                &transformed.interval,
                RootIsolationConfig {
                    policy: PredicatePolicy::STRICT,
                    max_interval_width: None,
                    max_refinement_steps: 0,
                },
            )
            .status,
            IsolatedRootRefinementStatus::Refined | IsolatedRootRefinementStatus::ExactRoot
        ));
    }

    /// Separate an interior pole from √2 and check that the resulting isolator admits further refinement.
    #[test]
    fn mobius_transform_refines_away_from_an_interior_foreign_pole() {
        let report = transform_algebraic_root_mobius(
            &sqrt_two(),
            Real::zero(),
            Real::one(),
            Real::one(),
            (real(-3) / real(2)).unwrap(),
            PredicatePolicy::STRICT,
        );

        assert_eq!(
            report.status,
            AlgebraicRootMobiusTransformStatus::Transformed
        );
        let transformed = report.representation.expect("separated reciprocal image");
        assert!(matches!(
            refine_isolated_univariate_polynomial_interval(
                &transformed.polynomial_coefficients,
                &transformed.interval,
                RootIsolationConfig {
                    policy: PredicatePolicy::STRICT,
                    max_interval_width: None,
                    max_refinement_steps: 0,
                },
            )
            .status,
            IsolatedRootRefinementStatus::Refined | IsolatedRootRefinementStatus::ExactRoot
        ));
    }

    /// Require the denominator blocker and absent image when x − 2 vanishes at the selected upper endpoint.
    #[test]
    fn mobius_transform_rejects_a_pole_at_the_owned_root() {
        let source = AlgebraicRootRepresentation {
            polynomial_coefficients: vec![real(-2), Real::one()],
            interval: IsolatedRootInterval {
                lower: real(1),
                upper: real(2),
                exact_root: None,
                distinct_root_count: 1,
            },
            ..sqrt_two()
        };
        let report = transform_algebraic_root_mobius(
            &source,
            Real::zero(),
            Real::one(),
            Real::one(),
            real(-2),
            PredicatePolicy::STRICT,
        );

        assert_eq!(
            report.status,
            AlgebraicRootMobiusTransformStatus::CertifiedZeroDenominator
        );
        assert!(report.representation.is_none());
    }

    /// At witnessed x = 2, evaluate 1/(x−1) despite the pole on the wider enclosure.
    #[test]
    fn mobius_exact_point_ignores_foreign_poles_in_its_outer_interval() {
        let source = AlgebraicRootRepresentation {
            polynomial_coefficients: vec![real(-2), Real::one()],
            interval: IsolatedRootInterval {
                lower: real(1),
                upper: real(3),
                exact_root: Some(real(2)),
                distinct_root_count: 1,
            },
            ..sqrt_two()
        };
        let report = transform_algebraic_root_mobius(
            &source,
            Real::zero(),
            Real::one(),
            Real::one(),
            real(-1),
            PredicatePolicy::STRICT,
        );

        assert_eq!(
            report.status,
            AlgebraicRootMobiusTransformStatus::Transformed
        );
        let transformed = report.representation.expect("exact point image");
        assert_eq!(transformed.interval.exact_root, Some(Real::one()));
        assert_eq!(transformed.interval.lower, Real::one());
        assert_eq!(transformed.interval.upper, Real::one());
    }

    /// Check that a removable interval obstruction and a zero determinant give distinct outcomes.
    #[test]
    fn mobius_transform_refines_foreign_poles_and_rejects_constant_maps() {
        let foreign_pole = transform_algebraic_root_mobius(
            &sqrt_two(),
            Real::one(),
            Real::zero(),
            Real::one(),
            real(-1),
            PredicatePolicy::APPROXIMATE_512,
        );
        assert_eq!(
            foreign_pole.status,
            AlgebraicRootMobiusTransformStatus::Transformed
        );
        assert!(foreign_pole.representation.is_some());

        let constant = transform_algebraic_root_mobius(
            &sqrt_two(),
            real(2),
            real(4),
            Real::one(),
            real(2),
            PredicatePolicy::APPROXIMATE_512,
        );
        assert_eq!(
            constant.status,
            AlgebraicRootMobiusTransformStatus::NonInvertible
        );
    }

    /// Verify the exact rational image 7/4 as a singleton and a linear root.
    #[test]
    fn mobius_transform_preserves_exact_rational_witnesses() {
        let rational = AlgebraicRootRepresentation {
            polynomial_coefficients: vec![real(-3), Real::one()],
            interval: IsolatedRootInterval {
                lower: real(3),
                upper: real(3),
                exact_root: Some(real(3)),
                distinct_root_count: 1,
            },
            ..sqrt_two()
        };

        let report = transform_algebraic_root_mobius(
            &rational,
            real(2),
            real(1),
            Real::one(),
            real(1),
            PredicatePolicy::APPROXIMATE_512,
        );

        assert_eq!(
            report.status,
            AlgebraicRootMobiusTransformStatus::Transformed
        );
        let root = report.representation.as_ref().unwrap();
        assert_eq!(
            root.exact_point_witness(),
            Some(&(real(7) / real(4)).unwrap())
        );
        assert_eq!(root.interval.lower, (real(7) / real(4)).unwrap());
        assert_eq!(root.interval.upper, (real(7) / real(4)).unwrap());
        assert_eq!(
            root.polynomial_coefficients,
            vec![-(real(7) / real(4)).unwrap(), Real::one()]
        );
        assert!(root.is_valid());
    }

    /// Reverse the bounds on a cached-valid source and require invalid evidence before transformation.
    #[test]
    fn mobius_transform_replays_cached_source_validation_strictly() {
        let mut stale = sqrt_two();
        stale.interval.lower = real(3);
        stale.interval.upper = real(2);
        assert!(stale.is_valid());

        let report = transform_algebraic_root_mobius(
            &stale,
            Real::one(),
            Real::zero(),
            Real::zero(),
            Real::one(),
            PredicatePolicy::APPROXIMATE_512,
        );

        assert_eq!(
            report.status,
            AlgebraicRootMobiusTransformStatus::InvalidEvidence
        );
        assert!(report.representation.is_none());
    }

    /// Transport the linear equation for √2 and compare both transformed coefficients under strict policy.
    #[test]
    fn mobius_transform_preserves_exact_real_source_coefficients() {
        let sqrt_two_value = real(2).sqrt().expect("positive exact square root");
        let source = AlgebraicRootRepresentation {
            polynomial_coefficients: vec![-sqrt_two_value.clone(), Real::one()],
            ..sqrt_two()
        };
        assert_eq!(
            validate_algebraic_root_representation(&source, PredicatePolicy::STRICT).status,
            AlgebraicRootValidationStatus::Valid
        );

        let report = transform_algebraic_root_mobius(
            &source,
            Real::one(),
            Real::one(),
            Real::one(),
            real(3),
            PredicatePolicy::STRICT,
        );

        assert_eq!(
            report.status,
            AlgebraicRootMobiusTransformStatus::Transformed
        );
        let transformed = report.representation.expect("exact-Real Mobius image");
        assert_eq!(transformed.polynomial_coefficients.len(), 2);
        assert_eq!(
            compare_reals(
                &transformed.polynomial_coefficients[0],
                &(-Real::one() - sqrt_two_value.clone()),
                PredicatePolicy::STRICT,
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(
            compare_reals(
                &transformed.polynomial_coefficients[1],
                &(real(3) + sqrt_two_value),
                PredicatePolicy::STRICT,
            )
            .value(),
            Some(Ordering::Equal)
        );
        assert_eq!(transformed.interval.lower, (real(1) / real(2)).unwrap());
        assert_eq!(transformed.interval.upper, (real(3) / real(5)).unwrap());
        assert!(transformed.is_valid());
    }

    /// Compare rational homogeneous Horner coefficients with explicit expansion of the same substitution.
    #[test]
    fn rational_homogeneous_horner_matches_retained_power_sum() {
        let polynomial = [real(-7), real(3), Real::zero(), real(-2), real(5), real(1)];
        let numerator_scale = real(2);
        let numerator_offset = real(-1);
        let denominator_scale = real(1);
        let denominator_offset = real(3);

        let horner = mobius_transformed_polynomial_horner(
            &polynomial,
            &numerator_scale,
            &numerator_offset,
            &denominator_scale,
            &denominator_offset,
        )
        .unwrap();
        let power_sum = mobius_transformed_polynomial_power_sum(
            &polynomial,
            &numerator_scale,
            &numerator_offset,
            &denominator_scale,
            &denominator_offset,
            PredicatePolicy::APPROXIMATE_512,
        )
        .unwrap()
        .unwrap();

        assert_eq!(horner, power_sum);
    }

    /// Compare exact-scalar Horner and expanded coefficients by strict scalar ordering.
    #[test]
    fn exact_real_homogeneous_horner_matches_retained_power_sum() {
        let sqrt_two = real(2).sqrt().expect("positive exact square root");
        let polynomial = [
            -sqrt_two.clone(),
            Real::pi(),
            Real::zero(),
            sqrt_two,
            Real::one(),
        ];
        let numerator_scale = real(2);
        let numerator_offset = real(-1);
        let denominator_scale = real(1);
        let denominator_offset = real(3);

        let horner = mobius_transformed_polynomial_real_horner(
            &polynomial,
            &numerator_scale,
            &numerator_offset,
            &denominator_scale,
            &denominator_offset,
            PredicatePolicy::STRICT,
        )
        .unwrap()
        .unwrap();
        let power_sum = mobius_transformed_polynomial_power_sum(
            &polynomial,
            &numerator_scale,
            &numerator_offset,
            &denominator_scale,
            &denominator_offset,
            PredicatePolicy::STRICT,
        )
        .unwrap()
        .unwrap();

        assert_eq!(horner.len(), power_sum.len());
        for (horner, power_sum) in horner.iter().zip(&power_sum) {
            assert_eq!(
                compare_reals(horner, power_sum, PredicatePolicy::STRICT).value(),
                Some(Ordering::Equal)
            );
        }
    }

    /// Check the three coefficients of the cleared substitution of 1/(1−u) into t² − 2.
    #[test]
    fn linear_fractional_composition_clears_the_authored_denominator() {
        // P(t) = t^2 - 2 under t = 1 / (1-u) becomes
        // (1-u)^2 P(1/(1-u)) = -1 + 4u - 2u^2.
        let transformed = compose_univariate_polynomial_linear_fractional(
            &[real(-2), Real::zero(), Real::one()],
            &Real::zero(),
            &Real::one(),
            &real(-1),
            &Real::one(),
            PredicatePolicy::STRICT,
        )
        .unwrap()
        .unwrap();

        assert_eq!(transformed, vec![real(-1), real(4), real(-2)]);
    }

    /// A terminal sign cannot certify a singular map. A future proof of the
    /// tiny positive determinant may instead complete the map.
    #[test]
    fn terminal_zero_cannot_certify_a_singular_map() {
        let tiny = crate::test_support::positive_below_terminal_precision();
        let policy = PredicatePolicy::APPROXIMATE_512;
        let _warm = compare_reals(&tiny, &real(0), policy);
        let image =
            transform_algebraic_root_mobius(&sqrt_two(), tiny, real(0), real(0), real(1), policy);
        match image.status {
            AlgebraicRootMobiusTransformStatus::Undecided => {
                assert!(image.representation.is_none())
            }
            AlgebraicRootMobiusTransformStatus::Transformed => {
                let image = image.representation.unwrap();
                assert!(image.is_valid());
                assert_eq!(
                    compare_reals(&image.interval.lower, &real(0), PredicatePolicy::STRICT).value(),
                    Some(Ordering::Greater)
                );
            }
            other => panic!("positive determinant misclassified as {other:?}"),
        }
    }

    /// The identity substitution must preserve a positive leading term or
    /// report that its degree could not be established.
    #[test]
    fn terminal_zero_cannot_erase_a_polynomial_coefficient() {
        let tiny = crate::test_support::positive_below_terminal_precision();
        let polynomial = [real(1), tiny];
        let policy = PredicatePolicy::APPROXIMATE_512;
        let _warm = compare_reals(&polynomial[1], &real(0), policy);
        if let Some(coefficients) = compose_univariate_polynomial_linear_fractional(
            &polynomial,
            &real(1),
            &real(0),
            &real(0),
            &real(1),
            policy,
        )
        .unwrap()
        {
            assert_eq!(coefficients.len(), 2);
            for (actual, expected) in coefficients.iter().zip(&polynomial) {
                assert_eq!(
                    compare_reals(actual, expected, PredicatePolicy::STRICT).value(),
                    Some(Ordering::Equal)
                );
            }
        }
    }

    /// Padding the constant 2 to homogeneous degree two gives 2(1−u)² for
    /// t = 1/(1−u). Its zero at u = 1 belongs to the cleared denominator.
    #[test]
    fn composition_preserves_supplied_homogeneous_degree() {
        for (source, expected) in [
            (vec![real(2)], vec![real(2)]),
            (
                vec![real(2), real(0), real(0)],
                vec![real(2), real(-4), real(2)],
            ),
        ] {
            let result = compose_univariate_polynomial_linear_fractional(
                &source,
                &real(0),
                &real(1),
                &real(-1),
                &real(1),
                PredicatePolicy::STRICT,
            )
            .unwrap();
            assert_eq!(result, Some(expected));
        }
    }

    /// For the minimized (3, 4] fixture the negative reciprocal selects the
    /// negative root of 1 − 10y². The old source x² − 2 has no root there.
    #[test]
    fn negative_reciprocal_transports_the_owned_root_in_three_to_four() {
        let root = AlgebraicRootRepresentation {
            polynomial_coefficients: vec![real(-10), real(0), real(1)],
            interval: IsolatedRootInterval {
                lower: real(3),
                upper: real(4),
                exact_root: None,
                distinct_root_count: 1,
            },
            ..sqrt_two()
        };
        let report = transform_algebraic_root_mobius(
            &root,
            real(0),
            real(-1),
            real(1),
            real(0),
            PredicatePolicy::STRICT,
        );
        assert_eq!(
            report.status,
            AlgebraicRootMobiusTransformStatus::Transformed
        );
        let image = report.representation.unwrap();
        assert_eq!(
            image.polynomial_coefficients,
            vec![real(1), real(0), real(-10)]
        );
        assert_eq!(image.interval.lower, (real(-1) / real(3)).unwrap());
        assert_eq!(image.interval.upper, (real(-1) / real(4)).unwrap());
    }

    proptest! {
        #![proptest_config(ProptestConfig::with_cases(64))]

        /// Compare the two substitution algorithms coefficient by coefficient on polynomials over √2.
        #[test]
        fn generated_exact_real_homogeneous_horner_matches_retained_power_sum(
            coefficient_pairs in prop::collection::vec((-3_i8..=3, -3_i8..=3), 1..6),
        ) {
            let sqrt_two = real(2).sqrt().expect("positive exact square root");
            let polynomial = coefficient_pairs
                .into_iter()
                .map(|(rational, radical)| {
                    real(i64::from(rational)) + real(i64::from(radical)) * sqrt_two.clone()
                })
                .collect::<Vec<_>>();
            let numerator_scale = real(2);
            let numerator_offset = real(-1);
            let denominator_scale = real(1);
            let denominator_offset = real(3);

            let horner = mobius_transformed_polynomial_real_horner(
                &polynomial,
                &numerator_scale,
                &numerator_offset,
                &denominator_scale,
                &denominator_offset,
                PredicatePolicy::STRICT,
            ).unwrap();
            let power_sum = mobius_transformed_polynomial_power_sum(
                &polynomial,
                &numerator_scale,
                &numerator_offset,
                &denominator_scale,
                &denominator_offset,
                PredicatePolicy::STRICT,
            ).unwrap();

            prop_assert!(horner.is_some());
            prop_assert!(power_sum.is_some());
            let horner = horner.unwrap();
            let power_sum = power_sum.unwrap();
            prop_assert_eq!(horner.len(), power_sum.len());
            for (horner, power_sum) in horner.iter().zip(&power_sum) {
                prop_assert_eq!(
                    compare_reals(horner, power_sum, PredicatePolicy::STRICT).value(),
                    Some(Ordering::Equal)
                );
            }
        }
    }

    proptest! {
        /// Vary integer coefficients and map entries and compare rational Horner with explicit expansion.
        #[test]
        fn generated_rational_homogeneous_horner_matches_retained_power_sum(
            coefficients in prop::collection::vec(-8_i16..=8, 1..7),
            numerator_scale in -5_i16..=5,
            numerator_offset in -5_i16..=5,
            denominator_scale in -5_i16..=5,
            denominator_offset in -5_i16..=5,
        ) {
            let polynomial: Vec<Real> =
                coefficients.into_iter().map(|coefficient| real(i64::from(coefficient))).collect();
            let numerator_scale = real(i64::from(numerator_scale));
            let numerator_offset = real(i64::from(numerator_offset));
            let denominator_scale = real(i64::from(denominator_scale));
            let denominator_offset = real(i64::from(denominator_offset));

            let horner = mobius_transformed_polynomial_horner(
                &polynomial,
                &numerator_scale,
                &numerator_offset,
                &denominator_scale,
                &denominator_offset,
            );
            let power_sum = mobius_transformed_polynomial_power_sum(
                &polynomial,
                &numerator_scale,
                &numerator_offset,
                &denominator_scale,
                &denominator_offset,
                PredicatePolicy::APPROXIMATE_512,
            ).unwrap();

            prop_assert_eq!(Some(horner.unwrap()), power_sum);
        }

        /// Check invertible, pole-free integer-root images against direct division and their canonical linear equations.
        #[test]
        fn generated_rational_witness_mobius_matches_exact_fraction(
            root in -24_i16..=24,
            numerator_scale in -8_i16..=8,
            numerator_offset in -8_i16..=8,
            denominator_scale in -8_i16..=8,
            denominator_offset in -8_i16..=8,
        ) {
            let root = i64::from(root);
            let a = i64::from(numerator_scale);
            let b = i64::from(numerator_offset);
            let c = i64::from(denominator_scale);
            let d = i64::from(denominator_offset);
            prop_assume!(a * d - b * c != 0);
            prop_assume!(c * root + d != 0);
            let represented = AlgebraicRootRepresentation {
                polynomial_coefficients: vec![real(-root), Real::one()],
                interval: IsolatedRootInterval {
                    lower: real(root),
                    upper: real(root),
                    exact_root: Some(real(root)),
                    distinct_root_count: 1,
                },
                ..sqrt_two()
            };

            let report = transform_algebraic_root_mobius(
                &represented,
                real(a),
                real(b),
                real(c),
                real(d),
                PredicatePolicy::APPROXIMATE_512,
            );

            prop_assert_eq!(report.status, AlgebraicRootMobiusTransformStatus::Transformed);
            let expected = (real(a * root + b) / real(c * root + d)).unwrap();
            let transformed = report.representation.as_ref().unwrap();
            prop_assert_eq!(transformed.exact_point_witness(), Some(&expected));
            prop_assert_eq!(
                &transformed.polynomial_coefficients,
                &vec![-expected.clone(), Real::one()]
            );
            prop_assert_eq!(&transformed.interval.lower, &expected);
            prop_assert_eq!(&transformed.interval.upper, &expected);
            prop_assert!(transformed.is_valid());
        }

        /// Recount the selected root before and after each pole-free map, and check the image interval against both endpoint fractions.
        #[test]
        fn generated_interval_mobius_keeps_endpoint_order_away_from_a_pole(
            lower in 1_i16..=12,
            width in 1_i16..=8,
            numerator_scale in -4_i16..=4,
            numerator_offset in -4_i16..=4,
            denominator_scale in -4_i16..=4,
            denominator_offset in -8_i16..=8,
        ) {
            let lower = i64::from(lower);
            let upper = lower + i64::from(width);
            let a = i64::from(numerator_scale);
            let b = i64::from(numerator_offset);
            let c = i64::from(denominator_scale);
            let d = i64::from(denominator_offset);
            prop_assume!(a * d - b * c != 0);
            let denominator_at_lower = c * lower + d;
            let denominator_at_upper = c * upper + d;
            prop_assume!(
                (denominator_at_lower < 0 && denominator_at_upper < 0)
                    || (denominator_at_lower > 0 && denominator_at_upper > 0)
            );
            let root = AlgebraicRootRepresentation {
                // lower < sqrt(lower² + 1) < lower + 1 for positive integer lower.
                polynomial_coefficients: vec![real(-(lower * lower + 1)), Real::zero(), Real::one()],
                interval: IsolatedRootInterval {
                    lower: real(lower),
                    upper: real(upper),
                    exact_root: None,
                    distinct_root_count: 1,
                },
                ..sqrt_two()
            };

            let sturm = crate::UnivariateSturmSequence::from_coefficients(
                &root.polynomial_coefficients, PredicatePolicy::STRICT
            ).unwrap();
            prop_assert_eq!(sturm.root_count(
                &root.interval.lower, &root.interval.upper, PredicatePolicy::STRICT
            ).unwrap(), 1);

            let report = transform_algebraic_root_mobius(
                &root,
                real(a),
                real(b),
                real(c),
                real(d),
                PredicatePolicy::APPROXIMATE_512,
            );

            prop_assert_eq!(report.status, AlgebraicRootMobiusTransformStatus::Transformed);
            let transformed = report.representation.as_ref().unwrap();
            let left = (real(a * lower + b) / real(c * lower + d)).unwrap();
            let right = (real(a * upper + b) / real(c * upper + d)).unwrap();
            let expected_lower = if crate::test_support::real_order(&left, &right).is_lt() {
                left.clone()
            } else {
                right.clone()
            };
            let expected_upper = if crate::test_support::real_order(&left, &right).is_lt() {
                right
            } else {
                left
            };
            prop_assert_eq!(&transformed.interval.lower, &expected_lower);
            prop_assert_eq!(&transformed.interval.upper, &expected_upper);
            let image_sturm = crate::UnivariateSturmSequence::from_coefficients(
                &transformed.polynomial_coefficients, PredicatePolicy::STRICT
            ).unwrap();
            prop_assert_eq!(image_sturm.root_count(
                &transformed.interval.lower, &transformed.interval.upper, PredicatePolicy::STRICT
            ).unwrap(), 1);
            prop_assert!(transformed.is_valid());
        }
    }
}
