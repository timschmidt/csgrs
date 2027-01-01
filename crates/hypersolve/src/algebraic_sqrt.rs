//! Exact signed square-root images of represented real algebraic roots.
//!
//! For a positive root α of P, both signed images satisfy P(y²) = 0.
//! The mapped source interval selects one sign. Reflection reverses
//! endpoint ownership, so first separate any roots on its boundary.
//! A stored point α allows the smaller equation y² − α, or a linear
//! equation when the signed image itself is recognized as rational.

use std::cmp::Ordering;

use hyperlimit::{PredicatePolicy, compare_reals};
use hyperreal::Real;

use crate::algebraic::{
    AlgebraicRootRepresentation, AlgebraicRootValidationReport, AlgebraicRootValidationStatus,
    canonical_linear_value_representation, refine_reversed_algebraic_root_ownership,
    represented_root_sign_admitted, reversing_interval_requires_refinement,
    transform_input_failure, validate_algebraic_root_representation,
};
use crate::integer_interpolation::reserved_row;
use crate::represented_root::copy_represented_root;
use crate::root_isolation::{IsolatedRootInterval, SturmError, UnivariateSturmSequence};

/// Dyadic enclosure exponent and padding scale for a positive nonrational square root of an exact point.
const SQRT_WITNESS_INTERVAL_PRECISION: i32 = -128;

/// Status for constructing one signed square-root algebraic image.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AlgebraicRootSquareRootStatus {
    /// The signed square root has exact polynomial and isolating evidence.
    Transformed,
    /// The source representation was invalid.
    InvalidEvidence,
    /// The requested branch was outside `-1..=1`.
    InvalidBranch,
    /// The represented radicand was certified negative.
    NegativeRadicand,
    /// Branch zero was requested for a certified nonzero radicand.
    NonzeroZeroBranch,
    /// The radicand sign, endpoint ownership or signed image bounds could
    /// not be certified. When present, the message identifies the failed step.
    UndecidedSign,
    /// A sign split, source copy, endpoint proof or image equation
    /// could not be sized or reserved. No image is published.
    StorageUnavailable,
    /// Work was denied or cancelled before the signed image could be
    /// published. Retry with the same source in a fresh work scope.
    BudgetExhausted,
    /// The constructed representation failed exact validation.
    InvalidTransformedEvidence,
    /// Strict replay could not establish the live source payload before branch selection.
    UndecidedEvidence,
}

/// Exact construction report for `branch*sqrt(alpha)`.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicRootSquareRootReport {
    /// Requested branch, preserved even for an invalid index.
    pub branch: i8,
    /// Final construction status.
    pub status: AlgebraicRootSquareRootStatus,
    /// Resulting represented root when construction succeeded or retained
    /// failed evidence is useful to inspect.
    pub representation: Option<AlgebraicRootRepresentation>,
    /// Diagnostic text when available. Failure to reserve the message
    /// preserves the original status.
    pub message: Option<String>,
}

/// Constructs the exact represented value `branch*sqrt(alpha)`.
///
/// Requires a saved admission and strict replay of the current payload.
/// For an interval without a point witness the caller supplies the
/// [isolation proof](AlgebraicRootRepresentation::has_valid_local_evidence).
/// A positive-width source owns `(lower, upper]`. A strict Sturm count
/// can select a half when the interval straddles zero.
///
/// The permitted branches are `-1`, `0` and `1`. A zero radicand maps to
/// the canonical zero point for all three. A negative radicand has no
/// real image. A positive radicand requires branch `-1` or `1`. Only
/// certified predicates under `STRICT` select a branch. A successful
/// image keeps the source constraint, symbol and interval identifiers.
/// For a negative branch, coincident source bounds map to one point. A
/// positive-width interval may need refinement to exclude a foreign endpoint.
///
/// A refused Sturm, selector or image row returns
/// [`AlgebraicRootSquareRootStatus::StorageUnavailable`] and leaves the source
/// available for retry. This covers explicit reservations, with separate
/// storage costs for scalar arithmetic and caches.
/// A denied ownership split or observed cancellation returns
/// [`AlgebraicRootSquareRootStatus::BudgetExhausted`] without an image.
/// The same check protects exact point and zero branches.
pub fn square_root_algebraic_root_representation(
    root: &AlgebraicRootRepresentation,
    branch: i8,
) -> AlgebraicRootSquareRootReport {
    if crate::work_budget::check_work().is_ok() {
        let image = construct_signed_square_root(root, branch);
        if image.status == AlgebraicRootSquareRootStatus::BudgetExhausted
            || crate::work_budget::check_work().is_ok()
        {
            return image;
        }
    }
    report(
        branch,
        AlgebraicRootSquareRootStatus::BudgetExhausted,
        "work denied during signed square-root construction",
    )
}

/// Select the sheet under strict policy, clearing an excluded lower root
/// before reversing the interval on the negative sheet.
fn construct_signed_square_root(
    root: &AlgebraicRootRepresentation,
    branch: i8,
) -> AlgebraicRootSquareRootReport {
    if let Some(status) = transform_input_failure(
        &[root],
        AlgebraicRootSquareRootStatus::InvalidEvidence,
        AlgebraicRootSquareRootStatus::UndecidedEvidence,
    ) {
        return report(
            branch,
            status,
            "square-root construction requires valid represented evidence",
        );
    }
    if !(-1..=1).contains(&branch) {
        return report(
            branch,
            AlgebraicRootSquareRootStatus::InvalidBranch,
            "a signed algebraic square-root branch must be -1, 0, or 1",
        );
    }
    let Some(sign) = represented_root_sign_admitted(root, PredicatePolicy::STRICT) else {
        let zero = Real::zero();
        let positive = match owns_positive_half(root, &zero) {
            Ok(positive) => positive,
            Err(SturmError::StorageUnavailable) => return storage_failure(branch),
            Err(_) => {
                return report(
                    branch,
                    AlgebraicRootSquareRootStatus::UndecidedSign,
                    "the represented radicand sign was not certified",
                );
            }
        };
        let Ok(mut split) = copy_represented_root(root) else {
            return storage_failure(branch);
        };
        // Zero is now an endpoint, so a second split cannot occur.
        if positive {
            split.interval.lower = zero;
        } else {
            split.interval.upper = zero;
        }
        return square_root_algebraic_root_representation(&split, branch);
    };
    match sign {
        Ordering::Less => {
            return report(
                branch,
                AlgebraicRootSquareRootStatus::NegativeRadicand,
                "a real algebraic square root requires a nonnegative radicand",
            );
        }
        Ordering::Equal => {
            return transformed_zero(root, branch);
        }
        Ordering::Greater if branch == 0 => {
            return report(
                branch,
                AlgebraicRootSquareRootStatus::NonzeroZeroBranch,
                "branch zero is valid only for an exactly zero radicand",
            );
        }
        Ordering::Greater => {}
    }

    // Isolators own (lower, upper]. A decreasing map may exchange a selected
    // upper endpoint root with an excluded lower endpoint root. Resolve that
    // ownership in the source before transporting its singleton certificate.
    if branch < 0 && root.exact_point_witness().is_none() {
        match reversing_interval_requires_refinement(root, PredicatePolicy::STRICT) {
            Some(false) => {}
            Some(true) => {
                match refine_reversed_algebraic_root_ownership(root, PredicatePolicy::STRICT) {
                    Ok(refined) => {
                        return square_root_algebraic_root_representation(&refined[0], branch);
                    }
                    Err(crate::IsolatedRootRefinementStatus::BudgetExhausted) => {
                        return report(
                            branch,
                            AlgebraicRootSquareRootStatus::BudgetExhausted,
                            "work denied while clearing the source boundary",
                        );
                    }
                    Err(crate::IsolatedRootRefinementStatus::StorageUnavailable) => {
                        return report(
                            branch,
                            AlgebraicRootSquareRootStatus::StorageUnavailable,
                            "could not reserve proof storage for source endpoint ownership",
                        );
                    }
                    Err(_) => {}
                }
                return report(
                    branch,
                    AlgebraicRootSquareRootStatus::UndecidedSign,
                    "could not refine source endpoint ownership for the negative square root",
                );
            }
            None => {
                return report(
                    branch,
                    AlgebraicRootSquareRootStatus::UndecidedSign,
                    "could not decide source endpoint ownership for the negative square root",
                );
            }
        }
    }
    let Some(interval) = signed_sqrt_interval_for_positive_source(&root.interval, branch) else {
        return report(
            branch,
            AlgebraicRootSquareRootStatus::UndecidedSign,
            "could not construct exact bounds for the square-root image",
        );
    };
    if let Some(image_root) = &interval.exact_root {
        return transformed_exact_root(root, branch, image_root.clone());
    }
    let polynomial_coefficients = if let Some(source_root) = root.exact_point_witness() {
        let Ok(mut row) = reserved_row(3) else {
            return storage_failure(branch);
        };
        row.push(-source_root.clone());
        row.push(Real::zero());
        row.push(Real::one());
        row
    } else {
        match compose_polynomial_at_square(root.polynomial_coefficients.iter()) {
            Ok(polynomial) => polynomial,
            Err(status) => {
                return report(
                    branch,
                    status,
                    "could not form the square-root image coefficient array",
                );
            }
        }
    };
    // Square root is injective on the positive half-axis. Exact mapped bounds
    // preserve the source singleton, so P(y²) needs no new Sturm chain. An
    // exact source witness instead gives y²-r, which has one root per signed
    // half-axis for every positive exact Real r.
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
    representation.validation =
        validate_algebraic_root_representation(&representation, PredicatePolicy::STRICT);
    if !representation.is_valid() {
        return AlgebraicRootSquareRootReport {
            representation: Some(representation),
            ..report(
                branch,
                AlgebraicRootSquareRootStatus::InvalidTransformedEvidence,
                "square-root image evidence did not validate",
            )
        };
    }
    AlgebraicRootSquareRootReport {
        branch,
        status: AlgebraicRootSquareRootStatus::Transformed,
        representation: Some(representation),
        message: None,
    }
}

/// Decide which half of a caller-owned singleton (a,b] crossing zero
/// contains its root. The count on (0,b] includes repeated roots at b
/// and excludes zero. Reject an inapplicable split as undecided and
/// propagate refusal of chain or Taylor storage.
fn owns_positive_half(
    source: &AlgebraicRootRepresentation,
    zero: &Real,
) -> Result<bool, SturmError> {
    let policy = PredicatePolicy::STRICT;
    if source.exact_point_witness().is_some()
        || compare_reals(&source.interval.lower, zero, policy).value() != Some(Ordering::Less)
        || compare_reals(&source.interval.upper, zero, policy).value() != Some(Ordering::Greater)
    {
        return Err(SturmError::Undecided);
    }
    let sturm =
        UnivariateSturmSequence::from_coefficients(&source.polynomial_coefficients, policy)?;
    match sturm.root_count(zero, &source.interval.upper, policy)? {
        0 => Ok(false),
        1 => Ok(true),
        _ => Err(SturmError::Undecided),
    }
}

/// Substitute x = y² by interleaving exact zeros. Check the coefficient count and
/// reserve the result before consuming the source in ascending power order.
fn compose_polynomial_at_square<'a>(
    polynomial: impl ExactSizeIterator<Item = &'a Real>,
) -> Result<Vec<Real>, AlgebraicRootSquareRootStatus> {
    use AlgebraicRootSquareRootStatus::{InvalidEvidence, StorageUnavailable};
    let length = polynomial.len();
    let degree = length.checked_sub(1).ok_or(InvalidEvidence)?;
    let output_len = length.checked_add(degree).ok_or(StorageUnavailable)?;
    let mut composed = reserved_row(output_len).map_err(|_| StorageUnavailable)?;
    for (power, coefficient) in polynomial.enumerate() {
        if power != 0 {
            composed.push(Real::zero());
        }
        composed.push(coefficient.clone());
    }
    Ok(composed)
}

/// Map a positive source to the requested signed sheet. A stored witness
/// gives either an exact rational square root or a padded dyadic enclosure.
/// An interval-only input needs nonnegative source bounds and, for reflection,
/// resolved endpoint ownership. Scalar construction can fail.
fn signed_sqrt_interval_for_positive_source(
    source: &IsolatedRootInterval,
    branch: i8,
) -> Option<IsolatedRootInterval> {
    if let Some(source_root) = &source.exact_root {
        let positive = source_root.clone().sqrt().ok()?;
        if let Some(rational) = positive.exact_rational_normal_form() {
            let positive = Real::new(rational);
            let root = if branch < 0 { -positive } else { positive };
            return Some(IsolatedRootInterval {
                lower: root.clone(),
                upper: root.clone(),
                exact_root: Some(root),
                distinct_root_count: 1,
            });
        }
        let [lower, upper] =
            positive.certified_rational_interval(SQRT_WITNESS_INTERVAL_PRECISION)?;
        // Keep the root strictly inside the dyadic bracket even when a Real
        // witness has a rational value that its normal form did not expose.
        let padding = hyperreal::Rational::from(2_i8)
            .powi(SQRT_WITNESS_INTERVAL_PRECISION.into())
            .ok()?;
        return Some(signed_sqrt_interval_from_positive_bounds(
            nonnegative_dyadic_bound(lower - padding.clone()),
            Real::new(upper + padding),
            branch,
        ));
    }
    // For a source without an exact witness, the admitted positive sign proves
    // this lower endpoint is nonnegative, including the zero-touching case.
    Some(signed_sqrt_interval_from_positive_bounds(
        source.lower.clone().sqrt().ok()?,
        source.upper.clone().sqrt().ok()?,
        branch,
    ))
}

/// Intersect a padded lower bound with the known nonnegative half-axis.
fn nonnegative_dyadic_bound(bound: hyperreal::Rational) -> Real {
    if bound.is_negative() {
        Real::zero()
    } else {
        Real::new(bound)
    }
}

/// Reflect and exchange the two bounds for the negative sheet. The caller has already established endpoint ownership.
fn signed_sqrt_interval_from_positive_bounds(
    positive_lower: Real,
    positive_upper: Real,
    branch: i8,
) -> IsolatedRootInterval {
    let (lower, upper) = if branch < 0 {
        (-positive_upper, -positive_lower)
    } else {
        (positive_lower, positive_upper)
    };
    IsolatedRootInterval {
        lower,
        upper,
        exact_root: None,
        distinct_root_count: 1,
    }
}

/// Select the same canonical linear zero for every admitted branch at radicand zero.
fn transformed_zero(
    source: &AlgebraicRootRepresentation,
    branch: i8,
) -> AlgebraicRootSquareRootReport {
    transformed_exact_root(source, branch, Real::zero())
}

/// Retain the source identifiers and encode the known image as the unique root of y minus its exact value.
fn transformed_exact_root(
    source: &AlgebraicRootRepresentation,
    branch: i8,
    root: Real,
) -> AlgebraicRootSquareRootReport {
    let Ok(representation) = canonical_linear_value_representation(source, root) else {
        return storage_failure(branch);
    };
    debug_assert_eq!(
        validate_algebraic_root_representation(&representation, PredicatePolicy::STRICT).status,
        AlgebraicRootValidationStatus::Valid,
        "canonical exact square-root output must validate",
    );
    AlgebraicRootSquareRootReport {
        branch,
        status: AlgebraicRootSquareRootStatus::Transformed,
        representation: Some(representation),
        message: None,
    }
}

/// Report a refused reservation without allocating a second diagnostic buffer.
fn storage_failure(branch: i8) -> AlgebraicRootSquareRootReport {
    AlgebraicRootSquareRootReport {
        branch,
        status: AlgebraicRootSquareRootStatus::StorageUnavailable,
        representation: None,
        message: None,
    }
}

/// Keep a proved failure even when its optional diagnostic cannot be stored.
fn report(
    branch: i8,
    status: AlgebraicRootSquareRootStatus,
    message: &str,
) -> AlgebraicRootSquareRootReport {
    let mut diagnostic = String::new();
    let message = diagnostic.try_reserve_exact(message.len()).ok().map(|()| {
        diagnostic.push_str(message);
        diagnostic
    });
    AlgebraicRootSquareRootReport {
        branch,
        status,
        representation: None,
        message,
    }
}

/// Check signed branches, half-open neighbor ownership, polynomial substitution and replay of the produced image.
#[cfg(test)]
mod tests {
    use hyperreal::Rational;
    use num::bigint::{BigInt, BigUint};
    use proptest::prelude::*;

    use super::*;
    use crate::algebraic::represented_root_sign;
    use crate::root_isolation::{
        IsolatedRootRefinementStatus, RootIsolationConfig,
        refine_isolated_univariate_polynomial_interval,
    };
    use crate::symbolic::SymbolId;

    /// Embed a signed integer as an exact coefficient.
    fn real(value: i64) -> Real {
        Real::from(value)
    }

    /// Build an exact nonnegative ratio with a positive denominator for close-root fixtures.
    fn ratio_big(numerator: BigUint, denominator: &BigUint) -> Real {
        Real::new(
            Rational::from_bigint_fraction(BigInt::from(numerator), denominator.clone()).unwrap(),
        )
    }

    /// Construct 2 raised to the negative exponent without a floating-point conversion.
    fn dyadic(exponent: usize) -> Real {
        ratio_big(BigUint::from(1_u8), &(BigUint::from(1_u8) << exponent))
    }

    /// Select the positive root of x² − 2 in (1,2] without a stored point witness.
    fn positive_sqrt_two() -> AlgebraicRootRepresentation {
        AlgebraicRootRepresentation {
            constraint_index: 0,
            symbol: SymbolId(0),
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

    /// Use x minus an integer and supply that integer as a point witness.
    fn exact_witness(value: i64) -> AlgebraicRootRepresentation {
        let value = real(value);
        AlgebraicRootRepresentation {
            constraint_index: 0,
            symbol: SymbolId(0),
            interval_index: 0,
            polynomial_coefficients: vec![-value.clone(), Real::one()],
            interval: IsolatedRootInterval {
                lower: value.clone(),
                upper: value.clone(),
                exact_root: Some(value),
                distinct_root_count: 1,
            },
            validation: AlgebraicRootValidationReport {
                status: AlgebraicRootValidationStatus::Valid,
                message: None,
            },
        }
    }

    /// Select 2 + 2⁻ᵏ while excluding the distinct root 2 − 2⁻ᵏ with a lower bound of two.
    fn source_above_a_close_neighbor(separation_exponent: usize) -> AlgebraicRootRepresentation {
        let unit = dyadic(separation_exponent);
        let first = real(2) - unit.clone();
        let selected = real(2) + unit;
        let mut source = positive_sqrt_two();
        source.polynomial_coefficients = vec![
            first.clone() * selected.clone(),
            -(first + selected),
            Real::one(),
        ];
        source.interval = IsolatedRootInterval {
            lower: real(2),
            upper: (real(5) / real(2)).unwrap(),
            exact_root: None,
            distinct_root_count: 1,
        };
        source
    }

    /// Both signed fourth roots of two retain the quartic relation and opposite certified signs.
    #[test]
    fn signed_square_root_images_keep_exact_branch_isolators() {
        for branch in [-1, 1] {
            let report = square_root_algebraic_root_representation(&positive_sqrt_two(), branch);
            assert_eq!(report.status, AlgebraicRootSquareRootStatus::Transformed);
            let image = report.representation.unwrap();
            assert_eq!(
                image.polynomial_coefficients,
                vec![
                    real(-2),
                    Real::zero(),
                    Real::zero(),
                    Real::zero(),
                    Real::one()
                ],
            );
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                assert_eq!(
                    represented_root_sign(&image, policy),
                    Some(if branch < 0 {
                        Ordering::Less
                    } else {
                        Ordering::Greater
                    }),
                );
            }
        }
    }

    /// Distinguish a negative source, a zero branch on a positive source and an invalid branch index.
    #[test]
    fn square_root_rejects_negative_and_nonzero_zero_branches() {
        let mut negative = positive_sqrt_two();
        negative.interval = IsolatedRootInterval {
            lower: real(-2),
            upper: real(-1),
            exact_root: None,
            distinct_root_count: 1,
        };
        assert_eq!(
            square_root_algebraic_root_representation(&negative, 1).status,
            AlgebraicRootSquareRootStatus::NegativeRadicand,
        );
        assert_eq!(
            square_root_algebraic_root_representation(&positive_sqrt_two(), 0).status,
            AlgebraicRootSquareRootStatus::NonzeroZeroBranch,
        );
        assert_eq!(
            square_root_algebraic_root_representation(&positive_sqrt_two(), 2).status,
            AlgebraicRootSquareRootStatus::InvalidBranch,
        );
    }

    /// A singleton crossing zero may still select a nonzero root. The repeated factor
    /// (x−2)² supplies the positive radicand and the other root, −3, lies outside.
    #[test]
    fn square_root_splits_a_straddling_singleton_at_zero() {
        for (sign, lower, upper) in [(1, -1, 3), (-1, -3, 1)] {
            let mut source = positive_sqrt_two();
            // Substitute sign*x into x³ − x² − 8x + 12.
            source.polynomial_coefficients = vec![real(12), real(-8 * sign), real(-1), real(sign)];
            source.interval.lower = real(lower);
            source.interval.upper = real(upper);
            for branch in [-1, 0, 1] {
                let result = square_root_algebraic_root_representation(&source, branch);
                if sign < 0 {
                    assert_eq!(
                        result.status,
                        AlgebraicRootSquareRootStatus::NegativeRadicand
                    );
                } else if branch == 0 {
                    assert_eq!(
                        result.status,
                        AlgebraicRootSquareRootStatus::NonzeroZeroBranch
                    );
                } else {
                    assert_eq!(result.status, AlgebraicRootSquareRootStatus::Transformed);
                    let image = result.representation.unwrap();
                    let expected = real(i64::from(branch)) * real(2).sqrt().unwrap();
                    assert_eq!(
                        represented_root_sign(&image, PredicatePolicy::STRICT),
                        Some(branch.cmp(&0))
                    );
                    assert_eq!(
                        compare_reals(
                            &Real::eval_poly(&image.polynomial_coefficients, &expected),
                            &Real::zero(),
                            PredicatePolicy::STRICT
                        )
                        .value(),
                        Some(Ordering::Equal)
                    );
                    assert_eq!(
                        compare_reals(&image.interval.lower, &expected, PredicatePolicy::STRICT)
                            .value(),
                        Some(Ordering::Less)
                    );
                    assert_eq!(
                        compare_reals(&expected, &image.interval.upper, PredicatePolicy::STRICT)
                            .value(),
                        Some(Ordering::Less)
                    );
                }
            }
        }
    }

    /// Reversed bounds invalidate a previously admitted source even with a retained validation receipt.
    #[test]
    fn square_root_replays_cached_source_validation_strictly() {
        let mut stale = positive_sqrt_two();
        stale.interval.lower = real(2);
        stale.interval.upper = real(1);
        assert!(stale.is_valid());

        let report = square_root_algebraic_root_representation(&stale, 1);
        assert_eq!(
            report.status,
            AlgebraicRootSquareRootStatus::InvalidEvidence
        );
        assert!(report.representation.is_none());
    }

    /// Both signed images remain constructible when a nearby conjugate requires a narrow source bracket.
    #[test]
    fn square_root_transports_the_selected_source_isolator() {
        let source = source_above_a_close_neighbor(200);
        assert!(
            refine_isolated_univariate_polynomial_interval(
                &source.polynomial_coefficients,
                &source.interval,
                RootIsolationConfig {
                    policy: PredicatePolicy::STRICT,
                    max_interval_width: None,
                    max_refinement_steps: 0,
                },
            )
            .refined_interval
            .is_some()
        );
        for branch in [-1, 1] {
            let report = square_root_algebraic_root_representation(&source, branch);
            assert_eq!(report.status, AlgebraicRootSquareRootStatus::Transformed);
            assert!(report.representation.is_some());
        }
    }

    /// Square each transported endpoint back to its exact boundary at 4,200-bit separation.
    #[test]
    fn square_root_exact_bounds_do_not_absorb_arbitrarily_close_foreign_roots() {
        let source = source_above_a_close_neighbor(4200);
        for branch in [-1, 1] {
            let report = square_root_algebraic_root_representation(&source, branch);
            assert_eq!(report.status, AlgebraicRootSquareRootStatus::Transformed);
            let image = report.representation.unwrap();
            // Squaring the mapped bounds recovers the original separating
            // boundary exactly; outward rounding would absorb the root below 2.
            let (lower, upper) = if branch < 0 {
                (&image.interval.upper, &image.interval.lower)
            } else {
                (&image.interval.lower, &image.interval.upper)
            };
            assert_eq!(
                compare_reals(
                    &(lower * lower),
                    &source.interval.lower,
                    PredicatePolicy::STRICT
                )
                .value(),
                Some(Ordering::Equal),
            );
            assert_eq!(
                compare_reals(
                    &(upper * upper),
                    &source.interval.upper,
                    PredicatePolicy::STRICT
                )
                .value(),
                Some(Ordering::Equal),
            );
        }
    }

    /// The decreasing branch retains an owned endpoint root and excludes a foreign lower source root.
    #[test]
    fn negative_square_root_preserves_excluded_and_selected_endpoint_ownership() {
        // (x-1)(x-4), selecting the owned upper endpoint 4 and excluding 1.
        let mut source = positive_sqrt_two();
        source.polynomial_coefficients = vec![real(4), real(-5), Real::one()];
        source.interval.upper = real(4);
        let image = square_root_algebraic_root_representation(&source, -1);
        assert_eq!(image.status, AlgebraicRootSquareRootStatus::Transformed);
        assert_eq!(
            image.representation.unwrap().exact_point_witness(),
            Some(&real(-2))
        );

        // (x-1)(x²-2), with an excluded lower root and a nonendpoint root.
        source.polynomial_coefficients = vec![real(2), real(-2), real(-1), Real::one()];
        source.interval.upper = real(2);
        let image = square_root_algebraic_root_representation(&source, -1);
        assert_eq!(image.status, AlgebraicRootSquareRootStatus::Transformed);
        let image = image.representation.unwrap();
        assert_eq!(
            compare_reals(&image.interval.upper, &real(-1), PredicatePolicy::STRICT).value(),
            Some(Ordering::Less),
            "the excluded source root must not become an owned image endpoint",
        );
        assert!(
            refine_isolated_univariate_polynomial_interval(
                &image.polynomial_coefficients,
                &image.interval,
                RootIsolationConfig {
                    policy: PredicatePolicy::STRICT,
                    max_interval_width: None,
                    max_refinement_steps: 0,
                },
            )
            .refined_interval
            .is_some()
        );
    }

    /// Substitute an irrational exact source value into the defining quadratic of either branch.
    #[test]
    fn square_root_of_an_arbitrary_exact_witness_keeps_its_quadratic_relation() {
        let value = real(2).sqrt().unwrap();
        let source =
            canonical_linear_value_representation(&positive_sqrt_two(), value.clone()).unwrap();
        for branch in [-1, 1] {
            let image = square_root_algebraic_root_representation(&source, branch);
            assert_eq!(image.status, AlgebraicRootSquareRootStatus::Transformed);
            let image = image.representation.unwrap();
            assert_eq!(
                image.polynomial_coefficients,
                vec![-value.clone(), Real::zero(), Real::one()]
            );
            assert!(
                refine_isolated_univariate_polynomial_interval(
                    &image.polynomial_coefficients,
                    &image.interval,
                    RootIsolationConfig {
                        policy: PredicatePolicy::STRICT,
                        max_interval_width: None,
                        max_refinement_steps: 0,
                    },
                )
                .refined_interval
                .is_some()
            );
        }
    }

    /// A rational square yields a linear carrier for each signed point witness.
    #[test]
    fn nonzero_exact_witness_keeps_an_exact_square_root_witness() {
        let source = exact_witness(4);
        for branch in [-1, 1] {
            let report = square_root_algebraic_root_representation(&source, branch);
            assert_eq!(report.status, AlgebraicRootSquareRootStatus::Transformed);
            assert_eq!(
                report
                    .representation
                    .as_ref()
                    .unwrap()
                    .exact_point_witness(),
                Some(&real(2 * i64::from(branch))),
            );
            assert_eq!(
                report.representation.unwrap().polynomial_coefficients,
                vec![real(-2 * i64::from(branch)), Real::one()],
            );
        }
    }

    /// Select either root of the quadratic image of two even when its source equation has a repeated factor.
    #[test]
    fn irrational_square_root_of_an_exact_witness_uses_an_isolator() {
        let mut source = exact_witness(2);
        source.polynomial_coefficients = vec![
            real(64),
            real(-192),
            real(240),
            real(-160),
            real(60),
            real(-12),
            Real::one(),
        ];
        for branch in [-1, 1] {
            let report = square_root_algebraic_root_representation(&source, branch);
            assert_eq!(report.status, AlgebraicRootSquareRootStatus::Transformed);
            let image = report.representation.unwrap();
            assert!(image.exact_point_witness().is_none());
            assert_eq!(
                image.polynomial_coefficients,
                vec![real(-2), Real::zero(), Real::one()],
            );
            assert_eq!(
                represented_root_sign(&image, PredicatePolicy::STRICT),
                Some(if branch < 0 {
                    Ordering::Less
                } else {
                    Ordering::Greater
                }),
            );
        }
    }

    /// Every permitted branch at zero yields a validated zero point.
    #[test]
    fn every_zero_square_root_branch_canonicalizes_exactly() {
        let mut zero = positive_sqrt_two();
        zero.polynomial_coefficients = vec![Real::zero(), Real::one()];
        zero.interval = IsolatedRootInterval {
            lower: Real::zero(),
            upper: Real::zero(),
            exact_root: Some(Real::zero()),
            distinct_root_count: 1,
        };
        for branch in -1..=1 {
            let report = square_root_algebraic_root_representation(&zero, branch);
            assert_eq!(report.status, AlgebraicRootSquareRootStatus::Transformed);
            let representation = report.representation.unwrap();
            assert_eq!(representation.exact_point_witness(), Some(&Real::zero()),);
            assert_eq!(
                validate_algebraic_root_representation(&representation, PredicatePolicy::STRICT,)
                    .status,
                AlgebraicRootValidationStatus::Valid,
            );
        }
    }

    /// A repeated constant supplies a valid lazy input of known length without allocating it.
    /// Exercise both coefficient-count overflow and a representable count whose byte size is too large.
    #[test]
    fn square_image_rejects_unavailable_storage_before_reading_coefficients() {
        let one = Real::one();
        for length in [usize::MAX, usize::MAX / 2] {
            let coefficients = std::iter::repeat_n(&one, length);
            assert_eq!(
                compose_polynomial_at_square(coefficients),
                Err(AlgebraicRootSquareRootStatus::StorageUnavailable)
            );
        }
        assert_eq!(
            compose_polynomial_at_square(std::iter::empty()),
            Err(AlgebraicRootSquareRootStatus::InvalidEvidence)
        );
    }

    proptest! {
        /// Generated power polynomials preserve each even coefficient under square substitution and have zero odd coefficients.
        #[test]
        fn square_composition_places_every_source_coefficient_exactly(
            coefficients in prop::collection::vec(-32_i64..33, 2..20),
        ) {
            let polynomial = coefficients.iter().copied().map(real).collect::<Vec<_>>();
            let composed = compose_polynomial_at_square(polynomial.iter()).unwrap();
            prop_assert_eq!(composed.len(), polynomial.len() * 2 - 1);
            for (power, coefficient) in composed.iter().enumerate() {
                if power % 2 == 0 {
                    prop_assert_eq!(coefficient, &polynomial[power / 2]);
                } else {
                    prop_assert_eq!(coefficient, &Real::zero());
                }
            }
        }

        /// Generated positive ratios preserve the source identifiers. Certify
        /// both endpoint orders and replay the selected image as a unit isolator.
        #[test]
        fn exact_rational_source_shortcut_retains_an_independent_unit_isolator(
            numerator in 1_i64..64,
            denominator in 1_i64..32,
        ) {
            let source_root = (real(numerator) / real(denominator)).unwrap();
            let source = AlgebraicRootRepresentation {
                constraint_index: 7,
                symbol: SymbolId(3),
                interval_index: 2,
                polynomial_coefficients: vec![-source_root.clone(), Real::one()],
                interval: IsolatedRootInterval {
                    lower: source_root.clone(),
                    upper: source_root.clone(),
                    exact_root: Some(source_root.clone()),
                    distinct_root_count: 1,
                },
                validation: AlgebraicRootValidationReport {
                    status: AlgebraicRootValidationStatus::Valid,
                    message: None,
                },
            };
            let positive = source_root.sqrt().unwrap();

            for branch in [-1, 1] {
                let report = square_root_algebraic_root_representation(&source, branch);
                prop_assert_eq!(report.status, AlgebraicRootSquareRootStatus::Transformed);
                let image = report.representation.unwrap();
                prop_assert_eq!(image.constraint_index, source.constraint_index);
                prop_assert_eq!(image.symbol, source.symbol);
                prop_assert_eq!(image.interval_index, source.interval_index);
                let expected = if branch < 0 {
                    -positive.clone()
                } else {
                    positive.clone()
                };
                let value = image
                    .polynomial_coefficients
                    .iter()
                    .rev()
                    .fold(Real::zero(), |value, coefficient| {
                        value * expected.clone() + coefficient.clone()
                    });
                prop_assert_eq!(
                    compare_reals(&value, &Real::zero(), PredicatePolicy::STRICT).value(),
                    Some(Ordering::Equal),
                );
                // An exact point meets both bounds. The padded enclosure
                // must strictly contain the selected value on either sheet.
                let (lower, upper) = if image.interval.exact_root.is_some() {
                    (Ordering::Equal, Ordering::Equal)
                } else {
                    (Ordering::Less, Ordering::Greater)
                };
                prop_assert_eq!(
                    compare_reals(&image.interval.lower, &expected, PredicatePolicy::STRICT)
                        .value(),
                    Some(lower),
                );
                prop_assert_eq!(
                    compare_reals(&image.interval.upper, &expected, PredicatePolicy::STRICT)
                        .value(),
                    Some(upper),
                );
                prop_assert_eq!(
                    validate_algebraic_root_representation(&image, PredicatePolicy::STRICT).status,
                    AlgebraicRootValidationStatus::Valid,
                );
                let replay = refine_isolated_univariate_polynomial_interval(
                    &image.polynomial_coefficients,
                    &image.interval,
                    RootIsolationConfig {
                        policy: PredicatePolicy::STRICT,
                        max_interval_width: None,
                        max_refinement_steps: 0,
                    },
                );
                prop_assert!(replay.refined_interval.is_some());
                prop_assert!(matches!(
                    replay.status,
                    IsolatedRootRefinementStatus::Refined
                        | IsolatedRootRefinementStatus::ExactRoot
                ));
            }
        }
    }
}
