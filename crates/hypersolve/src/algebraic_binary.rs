//! Binary arithmetic on independently selected real algebraic roots.
//!
//! The Sylvester resultant lists candidates from all pairs of conjugates.
//! The source isolators bound the selected image. Sturm counting separates
//! the candidates, with a source incidence check when a lower endpoint
//! competes with another root. If several candidates remain, tighten
//! the two source isolators and reuse the same resultant.
//! Equal polynomials can share elimination work while selecting
//! different real roots.

use std::borrow::Cow;
use std::cmp::Ordering;

use hyperlimit::{PredicatePolicy, compare_reals};

use crate::RealInterval;

use crate::algebraic::sort_reals_with_policy;
use hyperreal::Real;

use crate::algebraic::{
    AlgebraicRootArithmeticOp, AlgebraicRootRepresentation, AlgebraicRootValidationReport,
    AlgebraicRootValidationStatus, transform_input_failure, validate_algebraic_root_representation,
};
use crate::integer_interpolation::{
    array_row, interpolate_integer_samples_up_to_scale, reserved_row, sturm_primitive_row,
};
use crate::resultant::resultant_exact_rational_polynomials_value;
use crate::root_isolation::{
    IntervalOwnership, IsolatedRootInterval, IsolatedRootRefinementReport,
    IsolatedRootRefinementStatus, RootIsolationConfig, SturmError, refine_interval_with_ownership,
    refine_interval_with_selection, refine_isolated_univariate_polynomial_interval, sign_at,
    square_free_part,
};

/// Maximum degree product used for the bounded interpolation of an independent binary image.
const MAX_BINARY_RESULTANT_DEGREE: usize = 9;

/// Maximum bisections after the resultant count has isolated the selected root.
const BINARY_IMAGE_STEPS: usize = 2;

/// Status for constructing a binary arithmetic image of two algebraic roots.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AlgebraicRootBinaryTransformStatus {
    /// The arithmetic image has exact polynomial and isolating-interval
    /// evidence.
    Transformed,
    /// A stored validation failed or strict replay rejected local source evidence.
    InvalidEvidence,
    /// Unary negation was passed to the binary constructor.
    UnsupportedOperation,
    /// Even after any refinement the closed bounds meet zero, or their signs
    /// are unresolved. This does not establish a pole at the selected root.
    DenominatorMayContainZero,
    /// At least one source coefficient lacks a stored rational value.
    UnsupportedCoefficient,
    /// The reduced degree product is zero, overflows or exceeds nine.
    UnsupportedDegree,
    /// A source recount failed to isolate a single root or the last
    /// image bounds still failed to separate the selected resultant root.
    NonIsolatingImageInterval,
    /// The resultant polynomial or certified interval failed representation
    /// validation.
    InvalidTransformedEvidence,
    /// Exact comparisons, resultant construction, or interpolation did not
    /// decide.
    Undecided,
    /// The enclosing work scope denied work or observed cancellation.
    /// No representation is published, even if construction finished.
    BudgetExhausted,
    /// A source, elimination, interpolation or selected interval proof row was refused.
    StorageUnavailable,
}

/// Outcome of a single binary construction. Equality compares stored reports.
/// Distinct polynomials or isolators can represent the same real number.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicRootBinaryTransformReport {
    /// Requested operation, including on input rejection.
    pub operation: AlgebraicRootArithmeticOp,
    /// Only `Transformed` authorizes consumption of the returned root.
    pub status: AlgebraicRootBinaryTransformStatus,
    /// The image inherits the left constraint, symbol and interval indices.
    /// A failed final validation may retain the rejected root for inspection.
    pub representation: Option<AlgebraicRootRepresentation>,
    /// Optional diagnostic text. Branch on the typed status.
    pub message: Option<String>,
}

/// Construct `alpha (+|-|*|/) beta` as a represented algebraic root.
///
/// Each source must already isolate a single root. Strict local replay
/// checks the recorded evidence, including any witness, and relies on
/// upstream isolation for the unit count. Coefficients must carry exact
/// rationals. Both policies use only certified decisions. Division requires
/// a closed divisor interval away from zero. Exclude a selected zero
/// and, if needed, narrow the divisor before elimination.
/// An excluded endpoint at zero need not block a quotient.
///
/// For source equations `P` and `Q`, the candidate equations in `y` are
///
/// - `alpha + beta`: `Res_x(P(x), Q(y - x))`
/// - `alpha - beta`: `Res_x(P(x), Q(x - y))`
/// - `alpha * beta`: `Res_x(P(x), x^m Q(y / x))`, where `m = deg(Q)`
/// - `alpha / beta`: `Res_x(P(x), y^m Q(x / y))`, after proving `beta != 0`
///
/// Interpolate at consecutive integers starting at zero. If the degree
/// product exceeds nine, first remove repeated factors under `STRICT`.
/// Division can then strip unused powers of `x` from the divisor equation,
/// preserving the primitive sign of a previously nonzero resultant. The
/// resulting degree product must be in `1..=9`.
///
/// A positive-width unwitnessed source owns `(lower, upper]`. The image
/// starts with **closed** bounds because reversing order can make an
/// included upper root the new minimum. If the lower bound is a root
/// alongside other candidates, prove whether the selected inputs attain
/// it. An attained minimum gives a point witness. Otherwise exclude it
/// and count the remaining roots. An inconclusive proof gives
/// [`AlgebraicRootBinaryTransformStatus::Undecided`].
///
/// If the count still fails to isolate one root, contract the source
/// intervals and try the closed image bounds again. The first contraction
/// replays the source root counts or uses an already validated witness.
/// A non-unit source count stops selection. Original inputs are unchanged.
///
/// Elimination charges one promotion. Pole exclusion and subsequent
/// image separation each start with eight batches of eight bisections
/// per active source. For stored rational bounds and witnesses, double
/// the cumulative depth after that until separation, a failed proof or
/// a work or machine limit. A separated image allows two more
/// bisections. Every bisection consumes a root refinement in an active
/// work scope. These limits do not bound coefficient growth, allocation
/// or total work. A refused proof row or observed exhaustion leaves no
/// consumable image.
///
/// # Example
///
/// The roots of `x(x - 1)` are 0 and 1. The partition `(0, 1]` selects 1,
/// so subtraction from zero must select the lower image endpoint −1.
///
/// ```
/// use hyperreal::Real;
/// use hypersolve::{AlgebraicRootArithmeticOp, AlgebraicRootBinaryTransformStatus,
///     AlgebraicRootRepresentation, PredicatePolicy, transform_algebraic_roots_binary,
///     validate_algebraic_root_representation};
///
/// let zero = AlgebraicRootRepresentation::from_exact_value(&Real::zero()).unwrap();
/// let mut one = zero.clone();
/// one.polynomial_coefficients = vec![Real::zero(), Real::from(-1), Real::one()];
/// one.interval.upper = Real::one();
/// one.interval.exact_root = None;
/// let policy = PredicatePolicy::STRICT;
/// one.validation = validate_algebraic_root_representation(&one, policy);
/// let result = transform_algebraic_roots_binary(
///     &zero, &one, AlgebraicRootArithmeticOp::Subtract, policy,
/// );
/// assert_eq!(result.status, AlgebraicRootBinaryTransformStatus::Transformed);
/// assert_eq!(result.representation.unwrap().exact_point_witness(), Some(&Real::from(-1)));
/// ```
pub fn transform_algebraic_roots_binary(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
    operation: AlgebraicRootArithmeticOp,
    policy: PredicatePolicy,
) -> AlgebraicRootBinaryTransformReport {
    let policy = policy.certified_only();
    if let Some(error) = crate::work_budget::exhaustion() {
        return binary_report(
            operation,
            AlgebraicRootBinaryTransformStatus::BudgetExhausted,
            None,
            Some(error.to_string()),
        );
    }
    if let Some(status) = transform_input_failure(
        &[left, right],
        AlgebraicRootBinaryTransformStatus::InvalidEvidence,
        AlgebraicRootBinaryTransformStatus::Undecided,
    ) {
        return binary_report(
            operation,
            status,
            None,
            Some("binary algebraic construction requires valid represented roots".to_owned()),
        );
    }
    if !matches!(
        operation,
        AlgebraicRootArithmeticOp::Add
            | AlgebraicRootArithmeticOp::Subtract
            | AlgebraicRootArithmeticOp::Multiply
            | AlgebraicRootArithmeticOp::Divide
    ) {
        return binary_report(
            operation,
            AlgebraicRootBinaryTransformStatus::UnsupportedOperation,
            None,
            Some(
                "bounded independent-root construction supports add/subtract/multiply/divide"
                    .to_owned(),
            ),
        );
    }
    let refined_divisor;
    let right = if operation == AlgebraicRootArithmeticOp::Divide
        && interval_contains_zero(&right.interval, policy).unwrap_or(true)
    {
        let unproved = || {
            binary_report(
                operation,
                AlgebraicRootBinaryTransformStatus::DenominatorMayContainZero,
                None,
                Some(
                    "independent division requires divisor interval evidence away from zero"
                        .to_owned(),
                ),
            )
        };
        // If zero solves the equation and lies in the owned interval,
        // it is the selected root. Bisection need never hit it exactly.
        if !has_exact_coefficients(&right.polynomial_coefficients)
            || (right.polynomial_coefficients[0]
                .exact_rational_ref()
                .is_some_and(|q| q.is_zero())
                && crate::algebraic::represented_root_sign_admitted(right, policy)
                    == Some(Ordering::Equal))
        {
            return unproved();
        }
        refined_divisor = match crate::algebraic_mobius::refine_away_from_linear_pole(
            right,
            &Real::one(),
            &Real::zero(),
            policy,
        ) {
            Ok(root) => root,
            Err(IsolatedRootRefinementStatus::StorageUnavailable) => {
                return binary_report(
                    operation,
                    AlgebraicRootBinaryTransformStatus::StorageUnavailable,
                    None,
                    None,
                );
            }
            Err(_) => return unproved(),
        };
        &refined_divisor[0]
    } else {
        right
    };
    if !has_exact_coefficients(&left.polynomial_coefficients)
        || !has_exact_coefficients(&right.polynomial_coefficients)
    {
        return binary_report(
            operation,
            AlgebraicRootBinaryTransformStatus::UnsupportedCoefficient,
            None,
            Some("binary algebraic construction requires exact-rational coefficients".to_owned()),
        );
    }

    let mut left_polynomial: Cow<'_, [Real]> = Cow::Borrowed(&left.polynomial_coefficients);
    let mut right_polynomial: Cow<'_, [Real]> = Cow::Borrowed(&right.polynomial_coefficients);
    let left_degree = left_polynomial.len() - 1;
    let right_degree = right_polynomial.len() - 1;
    if left_degree
        .checked_mul(right_degree)
        .is_none_or(|degree| degree > MAX_BINARY_RESULTANT_DEGREE)
    {
        let reduce = |coefficients: &[Real]| {
            let row = crate::root_isolation::copy_row(coefficients)?;
            square_free_part(row, PredicatePolicy::STRICT)
        };
        let failed = |error| {
            let (status, message) = match error {
                crate::root_isolation::SturmError::StorageUnavailable => (
                    AlgebraicRootBinaryTransformStatus::StorageUnavailable,
                    "could not reserve an oversized binary source row",
                ),
                _ => (
                    AlgebraicRootBinaryTransformStatus::Undecided,
                    "could not square-free oversized binary source carriers",
                ),
            };
            binary_report(operation, status, None, Some(message.to_owned()))
        };
        let shared = left.polynomial_coefficients == right.polynomial_coefficients;
        let reduced_left = reduce(&left_polynomial);
        if let Err(error @ crate::root_isolation::SturmError::StorageUnavailable) = reduced_left {
            return failed(error);
        }
        // An ordinary decline still permits the independent second proof.
        // Equal carriers share one reduction, even for distinct isolators.
        let reduced_right = if shared {
            None
        } else {
            match reduce(&right_polynomial) {
                Ok(row) => Some(row),
                Err(error) => return failed(error),
            }
        };
        left_polynomial = match reduced_left {
            Ok(row) => Cow::Owned(row),
            Err(error) => return failed(error),
        };
        right_polynomial = match reduced_right {
            Some(row) => Cow::Owned(row),
            None => Cow::Borrowed(&left_polynomial),
        };
    }
    let removed_zero_factors = if operation == AlgebraicRootArithmeticOp::Divide {
        remove_certified_divisor_zero_factors(&mut right_polynomial, &right.interval)
    } else {
        0
    };
    let Some(resultant_degree) =
        (left_polynomial.len() - 1).checked_mul(right_polynomial.len() - 1)
    else {
        return binary_report(
            operation,
            AlgebraicRootBinaryTransformStatus::UnsupportedDegree,
            None,
            Some("binary algebraic resultant degree overflowed the bounded package".to_owned()),
        );
    };
    if resultant_degree == 0 || resultant_degree > MAX_BINARY_RESULTANT_DEGREE {
        return binary_report(
            operation,
            AlgebraicRootBinaryTransformStatus::UnsupportedDegree,
            None,
            Some("binary algebraic resultant degree is outside the bounded package".to_owned()),
        );
    }

    if let Err(error) =
        crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1)
    {
        return binary_report(
            operation,
            AlgebraicRootBinaryTransformStatus::BudgetExhausted,
            None,
            Some(error.to_string()),
        );
    }
    let mut polynomial_coefficients = match resultant_polynomial_for_binary_image(
        &left_polynomial,
        &right_polynomial,
        operation,
        resultant_degree,
    ) {
        Ok(row) => row,
        Err(SturmError::StorageUnavailable) => {
            return binary_report(
                operation,
                AlgebraicRootBinaryTransformStatus::StorageUnavailable,
                None,
                Some("could not reserve binary image workspace".to_owned()),
            );
        }
        Err(_) => {
            return binary_report(
                operation,
                AlgebraicRootBinaryTransformStatus::Undecided,
                None,
                Some("could not construct binary resultant polynomial exactly".to_owned()),
            );
        }
    };
    // Res(P, x^k S) = ((-1)^deg(P) P(0))^k Res(P, S). Positive content
    // normalization removes the magnitude, not this sign. If P(0) = 0 the
    // old resultant vanished identically and had no orientation to preserve.
    if removed_zero_factors % 2 == 1
        && let Some(constant) = left_polynomial[0].exact_rational_ref()
        && !constant.is_zero()
        && (constant.is_negative() != ((left_polynomial.len() - 1) % 2 == 1))
    {
        for coefficient in &mut polynomial_coefficients {
            *coefficient = -coefficient.clone();
        }
    }
    let Some(mut image_interval) =
        binary_image_interval(&left.interval, &right.interval, operation, policy)
    else {
        return binary_report(
            operation,
            AlgebraicRootBinaryTransformStatus::Undecided,
            None,
            Some("could not construct exact binary image interval".to_owned()),
        );
    };
    let refine = |interval: &IsolatedRootInterval| {
        refine_interval_with_selection(
            &polynomial_coefficients,
            interval,
            RootIsolationConfig {
                policy,
                max_interval_width: None,
                max_refinement_steps: BINARY_IMAGE_STEPS,
            },
            IntervalOwnership::Closed,
            Some(&|| {
                selects_binary_minimum(
                    (left, &left_polynomial),
                    (right, &right_polynomial),
                    operation,
                    &interval.lower,
                    policy,
                )
            }),
        )
    };
    let refinement = refine(&image_interval);
    // Ordinary/nonpoint refinement needs no extra strict endpoint probe. A
    // collapsed image is rejected as InvalidInterval when its witness is
    // missing; recover only after that typed gate, without matching a message.
    let refinement = if refinement.status == IsolatedRootRefinementStatus::InvalidInterval
        && let Some(witness) = certified_binary_point_witness(
            &left.interval,
            &right.interval,
            &image_interval,
            operation,
            policy,
        ) {
        image_interval.exact_root = Some(witness);
        // Do not retain the rejected report while replaying all the original
        // containment, polynomial-vanishing and uniqueness obligations.
        drop(refinement);
        refine(&image_interval)
    } else {
        refinement
    };
    let refinement = if refinement.status == IsolatedRootRefinementStatus::NonUnitIsolation {
        drop(refinement);
        let Some(report) = separate_binary_image(
            (&left.interval, &left_polynomial),
            (&right.interval, &right_polynomial),
            &polynomial_coefficients,
            operation,
            policy,
        ) else {
            return binary_report(
                operation,
                AlgebraicRootBinaryTransformStatus::Undecided,
                None,
                Some("could not enclose the refined binary image".to_owned()),
            );
        };
        report
    } else {
        refinement
    };
    let Some(interval) = refinement.refined_interval else {
        return binary_report(
            operation,
            match refinement.status {
                IsolatedRootRefinementStatus::BudgetExhausted => {
                    AlgebraicRootBinaryTransformStatus::BudgetExhausted
                }
                IsolatedRootRefinementStatus::StorageUnavailable => {
                    AlgebraicRootBinaryTransformStatus::StorageUnavailable
                }
                IsolatedRootRefinementStatus::NonUnitIsolation => {
                    AlgebraicRootBinaryTransformStatus::NonIsolatingImageInterval
                }
                IsolatedRootRefinementStatus::InvalidPolynomial
                | IsolatedRootRefinementStatus::InvalidInterval => {
                    AlgebraicRootBinaryTransformStatus::InvalidTransformedEvidence
                }
                IsolatedRootRefinementStatus::Undecided
                | IsolatedRootRefinementStatus::Refined
                | IsolatedRootRefinementStatus::ExactRoot => {
                    AlgebraicRootBinaryTransformStatus::Undecided
                }
            },
            None,
            refinement.message,
        );
    };

    let mut representation = AlgebraicRootRepresentation {
        constraint_index: left.constraint_index,
        symbol: left.symbol,
        interval_index: left.interval_index,
        polynomial_coefficients,
        interval,
        validation: AlgebraicRootValidationReport {
            status: AlgebraicRootValidationStatus::Valid,
            message: None,
        },
    };
    representation.validation = validate_algebraic_root_representation(&representation, policy);
    if !representation.is_valid() {
        return binary_report(
            operation,
            AlgebraicRootBinaryTransformStatus::InvalidTransformedEvidence,
            Some(representation),
            Some("binary algebraic result evidence did not validate".to_owned()),
        );
    }

    binary_report(
        operation,
        AlgebraicRootBinaryTransformStatus::Transformed,
        Some(representation),
        None,
    )
}

/// Separate conjugates by narrowing the selected sources, never by
/// choosing an arbitrary child of a multi-root image. The source
/// equations here have only lost repeated factors and excluded poles.
/// A contracted endpoint need not coincide with the original corner,
/// so count both ends of every new image. Only a certified singleton
/// may bypass that count. A missing enclosure leaves the result open.
fn separate_binary_image(
    (left, p): (&IsolatedRootInterval, &[Real]),
    (right, q): (&IsolatedRootInterval, &[Real]),
    resultant: &[Real],
    operation: AlgebraicRootArithmeticOp,
    policy: PredicatePolicy,
) -> Option<IsolatedRootRefinementReport> {
    let mut sources = [left.clone(), right.clone()];
    // Each operation is continuous on these boxes after pole exclusion.
    // Their widths tend to zero and a nonconstant resultant has finitely
    // many distinct roots, even if some roots have multiplicity.
    let mut batches = crate::algebraic::image_refinement_batches(|| {
        crate::algebraic::rational_image_source(left, p)
            && crate::algebraic::rational_image_source(right, q)
    });
    let mut first = true;
    let mut steps = batches.next()?;
    loop {
        for (source, equation) in sources.iter_mut().zip([p, q]) {
            if let Some(point) = &source.exact_root {
                // A replayed witness determines the value even inside
                // a wider interval. Later rounds already hold a singleton.
                if first {
                    source.lower = point.clone();
                    source.upper = point.clone();
                }
                continue;
            }
            // A bare singleton needs an explicit candidate for the
            // refiner to check against the equation before using it.
            if first
                && compare_reals(&source.lower, &source.upper, policy).value()? == Ordering::Equal
            {
                source.exact_root = Some(source.lower.clone());
            }
            let refined = refine_isolated_univariate_polynomial_interval(
                equation,
                source,
                RootIsolationConfig {
                    policy,
                    max_interval_width: None,
                    max_refinement_steps: steps,
                },
            );
            let Some(next) = refined.refined_interval else {
                return Some(refined);
            };
            *source = next;
        }
        first = false;
        let [a, b] = &sources;
        let mut image = binary_image_interval(a, b, operation, policy)?;
        image.exact_root = certified_binary_point_witness(a, b, &image, operation, policy);
        let refined = refine_interval_with_ownership(
            resultant,
            &image,
            RootIsolationConfig {
                policy,
                max_interval_width: None,
                max_refinement_steps: BINARY_IMAGE_STEPS,
            },
            IntervalOwnership::Closed,
        );
        if refined.status != IsolatedRootRefinementStatus::NonUnitIsolation
            || (a.exact_root.is_some() && b.exact_root.is_some())
        {
            return Some(refined);
        }
        let Some(next) = batches.next() else {
            return Some(refined);
        };
        steps = next;
    }
}

/// Interpolate the eliminant from exact integer samples of the operation-specific resultant and discard a constant carrier.
/// Refused relation, Sylvester or interpolation rows stop the proof
/// before root selection. Equal source polynomials share one cleared row.
fn resultant_polynomial_for_binary_image(
    left_polynomial: &[Real],
    right_polynomial: &[Real],
    operation: AlgebraicRootArithmeticOp,
    resultant_degree: usize,
) -> Result<Vec<Real>, SturmError> {
    let shared_polynomial = left_polynomial == right_polynomial;
    let left_polynomial = sturm_primitive_row(left_polynomial)?.ok_or(SturmError::Undecided)?;
    let right_polynomial: Cow<'_, [Real]> = if shared_polynomial {
        Cow::Borrowed(&left_polynomial)
    } else {
        Cow::Owned(sturm_primitive_row(right_polynomial)?.ok_or(SturmError::Undecided)?)
    };
    let mut samples = reserved_row(resultant_degree + 1)?;
    for sample in 0..=resultant_degree {
        let y = Real::from(sample as i64);
        let right_in_x = match operation {
            AlgebraicRootArithmeticOp::Add => {
                compose_with_signed_unit_linear(&right_polynomial, y, true)
            }
            AlgebraicRootArithmeticOp::Subtract => {
                compose_with_signed_unit_linear(&right_polynomial, -y, false)
            }
            AlgebraicRootArithmeticOp::Multiply => {
                reciprocal_product_polynomial(&right_polynomial, &y)
            }
            AlgebraicRootArithmeticOp::Divide => quotient_product_polynomial(&right_polynomial, &y),
            AlgebraicRootArithmeticOp::Negate => return Err(SturmError::Undecided),
        }?;
        let resultant =
            resultant_exact_rational_polynomials_value(&left_polynomial, &right_in_x, -64)
                .map_err(crate::UnivariateResultantError::image_error)?;
        samples.push(resultant);
    }
    let polynomial =
        interpolate_integer_samples_up_to_scale(&samples)?.ok_or(SturmError::Undecided)?;
    trim_exact_rational_polynomial(polynomial).ok_or(SturmError::Undecided)
}

/// Enclose the binary operation on two operand boxes, using the supplied policy to select product or quotient extrema.
fn binary_image_interval(
    left: &IsolatedRootInterval,
    right: &IsolatedRootInterval,
    operation: AlgebraicRootArithmeticOp,
    policy: PredicatePolicy,
) -> Option<IsolatedRootInterval> {
    let value = match operation {
        AlgebraicRootArithmeticOp::Add => RealInterval {
            lower: left.lower.clone() + right.lower.clone(),
            upper: left.upper.clone() + right.upper.clone(),
        },
        AlgebraicRootArithmeticOp::Subtract => RealInterval {
            lower: left.lower.clone() - right.upper.clone(),
            upper: left.upper.clone() - right.lower.clone(),
        },
        AlgebraicRootArithmeticOp::Multiply => interval_mul(
            &RealInterval {
                lower: left.lower.clone(),
                upper: left.upper.clone(),
            },
            &RealInterval {
                lower: right.lower.clone(),
                upper: right.upper.clone(),
            },
            policy,
        )?,
        AlgebraicRootArithmeticOp::Divide => interval_div(
            &RealInterval {
                lower: left.lower.clone(),
                upper: left.upper.clone(),
            },
            &RealInterval {
                lower: right.lower.clone(),
                upper: right.upper.clone(),
            },
            policy,
        )?,
        AlgebraicRootArithmeticOp::Negate => return None,
    };
    Some(IsolatedRootInterval {
        lower: value.lower,
        upper: value.upper,
        exact_root: None,
        distinct_root_count: 1,
    })
}

/// Decide whether the selected inputs attain a competing lower resultant
/// root. A nonzero product or quotient is strictly monotone in each input
/// with the other fixed. Sums and differences are always strictly monotone.
/// Thus each input must be at a boundary. In an unwitnessed partition the
/// only possible boundary is the included upper endpoint. A witnessed
/// input can be used directly, even in a wider enclosure.
///
/// Zero is exceptional because it can annihilate an interior operand.
/// Division has already certified the entire divisor interval nonzero.
/// Replay upper incidence against the reduced rows used for elimination.
/// Their removed factors cannot change incidence in the owned domains.
fn selects_binary_minimum(
    (left, p): (&AlgebraicRootRepresentation, &[Real]),
    (right, q): (&AlgebraicRootRepresentation, &[Real]),
    operation: AlgebraicRootArithmeticOp,
    minimum: &Real,
    policy: PredicatePolicy,
) -> Option<bool> {
    use AlgebraicRootArithmeticOp::{Add, Divide, Multiply, Negate, Subtract};

    if matches!(operation, Multiply | Divide)
        && compare_reals(minimum, &Real::zero(), policy).value()? == Ordering::Equal
    {
        let zero = |root| {
            crate::algebraic::represented_root_sign_admitted(root, policy)
                .map(|sign| sign == Ordering::Equal)
        };
        let a = zero(left);
        if operation == Divide || a == Some(true) {
            return a;
        }
        return match (a, zero(right)) {
            (_, Some(true)) => Some(true),
            (Some(false), Some(false)) => Some(false),
            _ => None,
        };
    }

    let x = left.exact_point_witness().unwrap_or(&left.interval.upper);
    let y = right.exact_point_witness().unwrap_or(&right.interval.upper);
    let comparison = match operation {
        Add => compare_reals(&(x + y), minimum, policy),
        Subtract => compare_reals(&(x - y), minimum, policy),
        Multiply => compare_reals(&(x * y), minimum, policy),
        Divide => compare_reals(x, &(minimum * y), policy),
        Negate => return None,
    };
    if comparison.value()? != Ordering::Equal {
        return Some(false);
    }
    for (source, coefficients, candidate) in [(left, p, x), (right, q, y)] {
        if source.exact_point_witness().is_none()
            && sign_at(coefficients, candidate, policy)? != Ordering::Equal
        {
            return Some(false);
        }
    }
    Some(true)
}

/// Promote a singleton range to a point only after strict equality and, when needed, replay of the extrema.
fn certified_binary_point_witness(
    left: &IsolatedRootInterval,
    right: &IsolatedRootInterval,
    image: &IsolatedRootInterval,
    operation: AlgebraicRootArithmeticOp,
    policy: PredicatePolicy,
) -> Option<Real> {
    // An approximate endpoint equality is never sufficient for a witness.
    if compare_reals(&image.lower, &image.upper, PredicatePolicy::STRICT).value()
        != Some(Ordering::Equal)
    {
        return None;
    }
    // Approximate multiplication/division may have selected extrema without
    // certifying the entire image. Replay their construction under STRICT.
    if policy != PredicatePolicy::STRICT
        && matches!(
            operation,
            AlgebraicRootArithmeticOp::Multiply | AlgebraicRootArithmeticOp::Divide
        )
    {
        let strict = binary_image_interval(left, right, operation, PredicatePolicy::STRICT)?;
        (compare_reals(&strict.lower, &strict.upper, PredicatePolicy::STRICT).value()
            == Some(Ordering::Equal))
        .then_some(strict.lower)
    } else {
        Some(image.lower.clone())
    }
}

/// Write xⁿQ(y/x) as ascending coefficients in x for a sampled product image y.
fn reciprocal_product_polynomial(
    right_polynomial: &[Real],
    y: &Real,
) -> Result<Vec<Real>, std::collections::TryReserveError> {
    reversed_ascending_power_products(right_polynomial.iter(), y)
}

/// Write the cross-multiplied relation for x/y as an ascending polynomial in x, up to the common y scale.
fn quotient_product_polynomial(
    right_polynomial: &[Real],
    y: &Real,
) -> Result<Vec<Real>, std::collections::TryReserveError> {
    reversed_ascending_power_products(right_polynomial.iter().rev(), y)
}

/// Multiply successive coefficients by ascending powers of y, then reverse into elimination-variable order.
fn reversed_ascending_power_products<'a>(
    coefficients: impl ExactSizeIterator<Item = &'a Real>,
    y: &Real,
) -> Result<Vec<Real>, std::collections::TryReserveError> {
    let mut result = reserved_row(coefficients.len())?;
    let mut y_power = Real::one();
    for (power, coefficient) in coefficients.enumerate() {
        if power == 0 {
            result.push(coefficient.clone());
        } else {
            y_power *= y.clone();
            result.push(coefficient.clone() * y_power.clone());
        }
    }
    result.reverse();
    Ok(result)
}

/// Substitute c+x or c−x by Horner composition with the indicated linear sign.
fn compose_with_signed_unit_linear(
    polynomial: &[Real],
    constant: Real,
    negative_linear: bool,
) -> Result<Vec<Real>, std::collections::TryReserveError> {
    let Some((leading, lower_coefficients)) = polynomial.split_last() else {
        return Ok(Vec::new());
    };
    let mut result = array_row([leading.clone()])?;
    for coefficient in lower_coefficients.iter().rev() {
        result = multiply_by_signed_unit_linear_factor(&result, constant.clone(), negative_linear)?;
        result[0] = result[0].clone() + coefficient.clone();
    }
    Ok(result)
}

/// Convolve one coefficient row with c+x or c−x for the next Horner step.
fn multiply_by_signed_unit_linear_factor(
    polynomial: &[Real],
    constant: Real,
    negative_linear: bool,
) -> Result<Vec<Real>, std::collections::TryReserveError> {
    let Some((first, coefficients)) = polynomial.split_first() else {
        return Ok(Vec::new());
    };
    let mut result = reserved_row(polynomial.len() + 1)?;
    result.push(first.clone() * constant.clone());
    let mut previous = first;
    for coefficient in coefficients {
        let signed_previous = if negative_linear {
            -previous.clone()
        } else {
            previous.clone()
        };
        result.push(signed_previous + coefficient.clone() * constant.clone());
        previous = coefficient;
    }
    result.push(if negative_linear {
        -previous.clone()
    } else {
        previous.clone()
    });
    Ok(result)
}

/// Order the four exact endpoint products under the caller’s policy to bound all products.
fn interval_mul(
    left: &RealInterval,
    right: &RealInterval,
    policy: PredicatePolicy,
) -> Option<RealInterval> {
    let mut products = [
        left.lower.clone() * right.lower.clone(),
        left.lower.clone() * right.upper.clone(),
        left.upper.clone() * right.lower.clone(),
        left.upper.clone() * right.upper.clone(),
    ];
    sort_reals_with_policy(&mut products, policy)?;
    Some(RealInterval {
        lower: products[0].clone(),
        upper: products[3].clone(),
    })
}

/// Require a divisor enclosure strictly on one side of zero, invert its endpoints and enclose the product.
fn interval_div(
    left: &RealInterval,
    right: &RealInterval,
    policy: PredicatePolicy,
) -> Option<RealInterval> {
    let lower_order = compare_reals(&right.lower, &Real::zero(), policy).value()?;
    let upper_order = compare_reals(&right.upper, &Real::zero(), policy).value()?;
    if lower_order != Ordering::Greater && upper_order != Ordering::Less {
        return None;
    }
    let lower_reciprocal =
        crate::policy_division::reciprocal_after_certified_nonzero(&right.lower).ok()?;
    let upper_reciprocal =
        crate::policy_division::reciprocal_after_certified_nonzero(&right.upper).ok()?;
    let mut reciprocal = [lower_reciprocal, upper_reciprocal];
    sort_reals_with_policy(&mut reciprocal, policy)?;
    interval_mul(
        left,
        &RealInterval {
            lower: reciprocal[0].clone(),
            upper: reciprocal[1].clone(),
        },
        policy,
    )
}

/// Remove powers of the variable from a divisor carrier only when its selected interval excludes zero.
fn remove_certified_divisor_zero_factors(
    polynomial: &mut Cow<'_, [Real]>,
    interval: &IsolatedRootInterval,
) -> usize {
    let count = polynomial
        .iter()
        .take_while(|coefficient| {
            coefficient
                .exact_rational_ref()
                .is_some_and(|q| q.is_zero())
        })
        .count();
    if count == 0
        || count + 1 >= polynomial.len()
        || interval_contains_zero(interval, PredicatePolicy::STRICT) != Some(false)
    {
        return 0;
    }
    // Borrow a suffix for the ordinary path; reuse square-free storage on the
    // oversized path. Original source evidence and interval stay untouched.
    match polynomial {
        Cow::Borrowed(coefficients) => *coefficients = &coefficients[count..],
        Cow::Owned(coefficients) => {
            coefficients.drain(..count);
        }
    }
    count
}

/// Test whether zero lies within both closed interval bounds. An unresolved comparison declines the test.
fn interval_contains_zero(
    interval: &IsolatedRootInterval,
    policy: PredicatePolicy,
) -> Option<bool> {
    let lower = compare_reals(&interval.lower, &Real::zero(), policy).value()?;
    let upper = compare_reals(&interval.upper, &Real::zero(), policy).value()?;
    Some(lower != Ordering::Greater && upper != Ordering::Less)
}

/// Remove high rational zeros and require a nonconstant survivor for the resultant carrier.
fn trim_exact_rational_polynomial(mut polynomial: Vec<Real>) -> Option<Vec<Real>> {
    while polynomial.len() > 1 {
        if polynomial.last()?.exact_rational_ref()?.is_zero() {
            polynomial.pop();
        } else {
            break;
        }
    }
    (polynomial.len() > 1).then_some(polynomial)
}

/// Require at least two power coefficients with rational payloads before independent elimination.
fn has_exact_coefficients(polynomial: &[Real]) -> bool {
    polynomial.len() > 1
        && polynomial
            .iter()
            .all(|coefficient| coefficient.exact_rational_ref().is_some())
}

/// Retain the operation and selected output unless the enclosing work scope stopped publication.
fn binary_report(
    operation: AlgebraicRootArithmeticOp,
    mut status: AlgebraicRootBinaryTransformStatus,
    mut representation: Option<AlgebraicRootRepresentation>,
    mut message: Option<String>,
) -> AlgebraicRootBinaryTransformReport {
    if let Some(error) = crate::work_budget::exhaustion() {
        status = AlgebraicRootBinaryTransformStatus::BudgetExhausted;
        representation = None;
        message = Some(error.to_string());
    }
    AlgebraicRootBinaryTransformReport {
        operation,
        status,
        representation,
        message,
    }
}

#[cfg(test)]
#[path = "algebraic_binary/zero_factor_tests.rs"]
mod zero_factor_tests;

#[cfg(test)]
mod tests;
