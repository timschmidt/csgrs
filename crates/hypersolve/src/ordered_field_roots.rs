//! Division-free polynomial replay over an exact ordered coefficient field.
//!
//! The coefficient field remains owned by the caller. Root isolation uses
//! addition, exact real scaling and sign predicates. Deflation and
//! remainder chains also multiply in the field. Selected algebraic or
//! radical towers can retain their original relations.
//!
//! Direct quotient, remainder, gcd, count and sign queries check the
//! shared work scope on entry and before returning a result. A denial
//! uses [the field error](OrderedFieldPolynomialContext::work_error).
//! Isolation reports its own stops with the subdivision count and no
//! partial roots. An error raised by a field operation propagates as
//! received. These checks do not bound a single arithmetic operation,
//! the cost of a remainder sequence or total storage.

mod complete;
/// Uses Sturm counts to separate distinct roots on a closed interval of positive width.
///
pub use complete::isolate_ordered_field_polynomial_roots_complete;
/// Applies a local subdivision limit to both root separation and refinement.
///
pub use complete::isolate_ordered_field_polynomial_roots_complete_with_config;

use std::cmp::Ordering;

use hyperreal::Real;

use crate::integer_interpolation::{array_row, reserved_row};
use crate::root_isolation::IsolatedRootInterval;

/// Arithmetic and sign authority for one exact ordered coefficient field.
///
/// `sign_if_separated` is a speculative fast predicate.  Returning `None`
/// never asserts equality; it asks the Bernstein isolator to subdivide or to
/// decline to the caller's complete fallback.
pub trait OrderedFieldPolynomialContext<C> {
    /// Caller-owned arithmetic or predicate error.
    type Error;

    /// Map a refused solver reservation to the field’s storage failure.
    ///
    /// Preserve this failure through the enclosing operation. It cannot
    /// justify a sign, a partial result or a retry on a fallback route.
    /// This conversion must not allocate or charge a field operation.
    /// It covers the solver's own rows and stacks. Allocations within
    /// coefficient retention and arithmetic remain the field's responsibility.
    fn storage_error(error: std::collections::TryReserveError) -> Self::Error;

    /// Translate a shared work denial, including cancellation, into the field error.
    ///
    /// Direct polynomial queries poll before starting and before returning
    /// an answer or decline, even when no coefficient operation is needed.
    /// Preserve exhaustion as a resource failure. The active scope retains
    /// the full receipt. Do not allocate or invoke coefficient arithmetic.
    fn work_error(denial: crate::work_budget::BudgetExceeded) -> Self::Error;

    /// Retain one coefficient with its exact selection, scale and denominator guards.
    ///
    /// Root isolation, signed remainder chains and elimination may need a
    /// second owner. Share immutable handles or reserve each owned buffer
    /// fallibly and propagate refusal through the field error. This step
    /// performs no validation, sign decision or charged arithmetic.
    fn copy_coefficient(&mut self, value: &C) -> Result<C, Self::Error>;

    /// Embeds a represented exact real in this coefficient field.
    fn constant(&mut self, value: &Real) -> Result<C, Self::Error>;

    /// Exact field addition.
    fn add(&mut self, left: &C, right: &C) -> Result<C, Self::Error>;

    /// Exact field multiplication.
    fn multiply(&mut self, left: &C, right: &C) -> Result<C, Self::Error>;

    /// Exact multiplication by a represented real scalar.
    fn scale(&mut self, value: &C, scale: &Real) -> Result<C, Self::Error>;

    /// Removes an available common positive scale from a coefficient tuple.
    ///
    /// Every coefficient must receive the same strictly positive field factor;
    /// length, signs, zero sets and coefficient-field identity are preserved.
    /// Actual polynomial values may change, so callers use this only for
    /// projective, root or sign semantics. If normalization is unavailable,
    /// leave the entire tuple unchanged and return `Ok(())`. A failed workspace
    /// reservation must leave the tuple intact and return the field error.
    /// Callers propagate that error without consuming an unnormalized result.
    /// No approximate decision is permitted.
    fn normalize_positive_scale(&mut self, coefficients: &mut [C]) -> Result<(), Self::Error>;

    /// Authoritative exact sign.
    fn sign(&mut self, value: &C) -> Result<Ordering, Self::Error>;

    /// Cheap sign when exact interval separation is already available.
    fn sign_if_separated(&mut self, value: &C) -> Result<Option<Ordering>, Self::Error>;

    /// Maximum leading-term eliminations a selected-root replay may spend
    /// across its pseudo-remainder sequence before declining, or `None` for a
    /// complete replay.
    ///
    /// Each division-free elimination multiplies every coefficient by the
    /// divisor's leading coefficient, so coefficient size compounds per
    /// elimination; over an extension field one more can cost more than all
    /// earlier ones. A bounded caller sets this so a replay that would not
    /// finish cheaply declines to its complete route instead of running
    /// unbounded.
    fn remainder_elimination_budget(&self) -> Option<usize> {
        None
    }
}

/// Guard a direct polynomial query, including shortcuts that never call
/// the field. Propagate operation errors unchanged. Poll again before
/// publishing any successful answer or decline. Isolation has its own
/// report boundary so that a stop can retain its subdivision count.
#[inline]
pub(crate) fn checked_field_query<C, F: OrderedFieldPolynomialContext<C>, T>(
    field: &mut F,
    query: impl FnOnce(&mut F) -> Result<T, F::Error>,
) -> Result<T, F::Error> {
    crate::work_budget::check_work().map_err(F::work_error)?;
    let result = query(field)?;
    crate::work_budget::check_work().map_err(F::work_error)?;
    Ok(result)
}

/// Dyadic subdivision and refinement controls for ordered-field root isolation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct OrderedFieldRootIsolationConfig {
    /// Maximum dyadic subdivision depth for a bounded attempt. Bernstein
    /// requests its complete caller fallback; configured Sturm reports
    /// `BudgetExhausted` when this limit prevents a required subdivision.
    pub max_subdivision_depth: usize,
    /// Requested extra splits after a singleton is found. Bernstein can
    /// stop early on an unresolved interior sign. Either route may need
    /// additional splits to move away from a separately reported root.
    pub refinement_steps: usize,
}

impl Default for OrderedFieldRootIsolationConfig {
    /// Allows 128 levels of subdivision and requests eight singleton refinements.
    fn default() -> Self {
        Self {
            max_subdivision_depth: 128,
            refinement_steps: 8,
        }
    }
}

/// Terminal state of the division-free isolation attempt.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum OrderedFieldRootIsolationStatus {
    /// Every distinct root in the requested closed interval was isolated.
    Isolated,
    /// Every exact coefficient vanished.
    IdenticallyZero,
    /// The current route could not certify separation, range order or a required sign.
    CompleteFallbackRequired,
    /// The lower bound is not strictly below the upper bound.
    InvalidInterval,
    /// A shared resource limit, cancellation or the configured Sturm depth stopped isolation.
    /// The report contains no partial roots.
    BudgetExhausted,
}

/// Exact result of one division-free ordered-field isolation attempt.
#[derive(Clone, Debug, PartialEq)]
pub struct OrderedFieldRootIsolationReport {
    /// Terminal status.
    pub status: OrderedFieldRootIsolationStatus,
    /// Certified singleton intervals when `status == Isolated`. Nonpoint
    /// intervals exclude every separately reported exact root, including at
    /// their endpoints, so the original polynomial remains their authority.
    pub intervals: Vec<IsolatedRootInterval>,
    /// Number of dyadic subdivision steps performed.
    pub subdivision_steps: usize,
}

/// A range endpoint or discovered root, retained in subdivision order across deflation.
pub(crate) struct Boundary {
    /// Exact parameter in the original closed search range.
    pub(crate) value: Real,
    /// Whether to emit this boundary as a singleton for the original polynomial.
    pub(crate) exact_root: bool,
}

/// Builds the point selector for one distinct represented root, regardless of multiplicity.
pub(crate) fn exact_interval(root: &Real) -> IsolatedRootInterval {
    IsolatedRootInterval {
        lower: root.clone(),
        upper: root.clone(),
        exact_root: Some(root.clone()),
        distinct_root_count: 1,
    }
}

/// Publishes a terminal result only after checking for exhaustion during field callbacks.
fn report(
    status: OrderedFieldRootIsolationStatus,
    intervals: Vec<IsolatedRootInterval>,
    subdivision_steps: usize,
) -> OrderedFieldRootIsolationReport {
    if crate::work_budget::exhaustion().is_some() {
        return OrderedFieldRootIsolationReport {
            status: OrderedFieldRootIsolationStatus::BudgetExhausted,
            intervals: Vec::new(),
            subdivision_steps,
        };
    }
    OrderedFieldRootIsolationReport {
        status,
        intervals,
        subdivision_steps,
    }
}

/// Bisects represented endpoints using exact real arithmetic.
fn midpoint(lower: &Real, upper: &Real) -> Option<Real> {
    ((lower + upper) / Real::from(2_u8)).ok()
}

/// Retain an ascending row, including any trailing zeros, before mutating it.
/// A field refusal drops the partial row and leaves the source untouched.
pub(crate) fn copy_field_row<C, F: OrderedFieldPolynomialContext<C>>(
    values: &[C],
    field: &mut F,
) -> Result<Vec<C>, F::Error> {
    let mut row = reserved_row(values.len()).map_err(F::storage_error)?;
    for value in values {
        row.push(field.copy_coefficient(value)?);
    }
    Ok(row)
}

/// Discards certified leading zeros while retaining the last coefficient of a nonempty input.
pub(crate) fn trim_polynomial<C, F: OrderedFieldPolynomialContext<C>>(
    polynomial: &mut Vec<C>,
    field: &mut F,
) -> Result<(), F::Error> {
    while polynomial.len() > 1
        && field.sign(
            polynomial
                .last()
                .expect("a nonempty polynomial retains a leading coefficient"),
        )? == Ordering::Equal
    {
        polynomial.pop();
    }
    Ok(())
}

/// Evaluates by Horner substitution, retaining the field value for sign tests.
fn polynomial_value_at<C, F: OrderedFieldPolynomialContext<C>>(
    polynomial: &[C],
    parameter: &Real,
    field: &mut F,
) -> Result<C, F::Error> {
    let Some((leading, remaining)) = polynomial.split_last() else {
        return field.constant(&Real::zero());
    };
    let mut value = field.copy_coefficient(leading)?;
    for coefficient in remaining.iter().rev() {
        let scaled = field.scale(&value, parameter)?;
        value = field.add(&scaled, coefficient)?;
    }
    Ok(value)
}

/// Returns the Euclidean quotient by `x - root` in the caller's exact field.
///
/// Coefficients are in ascending power order. The remainder is deliberately
/// not constructed or signed. A caller using the quotient as a deflation must
/// already own a root certificate, which may come from geometric incidence
/// rather than another evaluation of the polynomial. No division is required.
/// The root belongs to the same field as the coefficients; no separate real
/// representation, normalization or root reconstruction is needed.
///
/// A shared work denial returns the field's [work error](OrderedFieldPolynomialContext::work_error).
pub fn ordered_field_polynomial_linear_quotient<C, F: OrderedFieldPolynomialContext<C>>(
    polynomial: &[C],
    root: &C,
    field: &mut F,
) -> Result<Vec<C>, F::Error> {
    checked_field_query(field, |field| linear_quotient(polynomial, root, field))
}

/// Synthetic division for an admitted query or a deflation inside isolation.
fn linear_quotient<C, F: OrderedFieldPolynomialContext<C>>(
    polynomial: &[C],
    root: &C,
    field: &mut F,
) -> Result<Vec<C>, F::Error> {
    let degree = polynomial.len().saturating_sub(1);
    if degree == 0 {
        return Ok(Vec::new());
    }
    let mut quotient = reserved_row(degree).map_err(F::storage_error)?;
    quotient.push(field.copy_coefficient(&polynomial[degree])?);
    for coefficient in polynomial[1..degree].iter().rev() {
        let product = field.multiply(
            quotient.last().expect("the quotient has a leading term"),
            root,
        )?;
        quotient.push(field.add(&product, coefficient)?);
    }
    quotient.reverse();
    Ok(quotient)
}

/// Reduces a polynomial while preserving its sign at every root of `modulus`.
///
/// Coefficients are in ascending power order. The result has degree less than
/// the exact degree of `modulus`. Each elimination multiplies the current
/// value by the strictly positive absolute leading coefficient, so signs at
/// the selected root are preserved even for a negative or nonmonic modulus.
/// No field division or independent representation of that root is needed.
///
/// Only the modulus degree and leading sign require predicates. Leading
/// cancellation is algebraic; intermediate coefficients need no zero tests.
/// An empty result represents zero. `None` means the modulus is identically
/// zero and supplies no relation. The caller retains root selection and domain
/// evidence; this reduction does not select or isolate a root.
///
/// A shared work denial returns the field's [work error](OrderedFieldPolynomialContext::work_error).
pub fn ordered_field_polynomial_sign_remainder<C, F: OrderedFieldPolynomialContext<C>>(
    polynomial: &[C],
    modulus: &[C],
    field: &mut F,
) -> Result<Option<Vec<C>>, F::Error> {
    checked_field_query(field, |field| sign_remainder(polynomial, modulus, field))
}

/// Choose the positive-scale reduction schedule inside an admitted query or Sturm chain.
pub(crate) fn sign_remainder<C, F: OrderedFieldPolynomialContext<C>>(
    polynomial: &[C],
    modulus: &[C],
    field: &mut F,
) -> Result<Option<Vec<C>>, F::Error> {
    let mut degree = modulus.len();
    let leading_sign = loop {
        let Some(index) = degree.checked_sub(1) else {
            return Ok(None);
        };
        degree = index;
        let sign = field.sign(&modulus[index])?;
        if sign != Ordering::Equal {
            break sign;
        }
    };
    let negative_one = Real::from(-1_i8);
    let negated;
    let positive_leading = if leading_sign == Ordering::Less {
        negated = field.scale(&modulus[degree], &negative_one)?;
        &negated
    } else {
        &modulus[degree]
    };
    let schedule =
        if degree > 0 && polynomial.len().saturating_sub(degree) >= HORNER_REMAINDER_ELIMINATIONS {
            horner_sign_remainder
        } else {
            eliminating_sign_remainder
        };
    schedule(
        polynomial,
        &modulus[..degree],
        positive_leading,
        leading_sign,
        field,
    )
    .map(Some)
}

/// The sign-preserving pseudo-remainder of `polynomial` by `modulus`,
/// eliminating the dividend's leading term at each step.
///
/// `lower_modulus` holds the modulus coefficients below its leading one, and
/// `positive_leading` is the absolute leading coefficient. `leading_sign` is
/// the sign before taking that absolute value. Each elimination multiplies every remaining coefficient by
/// `positive_leading`.
fn eliminating_sign_remainder<C, F: OrderedFieldPolynomialContext<C>>(
    polynomial: &[C],
    lower_modulus: &[C],
    positive_leading: &C,
    leading_sign: Ordering,
    field: &mut F,
) -> Result<Vec<C>, F::Error> {
    let degree = lower_modulus.len();
    let negative_one = Real::from(-1_i8);
    let mut remainder = copy_field_row(polynomial, field)?;
    while remainder.len() > degree {
        let leading = remainder.pop().expect("an elimination has a leading term");
        let shift = remainder.len() - degree;
        let subtract_leading = if leading_sign == Ordering::Greater {
            field.scale(&leading, &negative_one)?
        } else {
            leading
        };
        for (power, coefficient) in remainder.iter_mut().enumerate() {
            let scaled = field.multiply(coefficient, positive_leading)?;
            *coefficient = if power >= shift {
                let term = field.multiply(&subtract_leading, &lower_modulus[power - shift])?;
                field.add(&scaled, &term)?
            } else {
                scaled
            };
        }
    }
    Ok(remainder)
}

/// Eliminations from which [`ordered_field_polynomial_sign_remainder`]
/// reduces the dividend's Horner sequence instead of scaling the whole
/// dividend. With `k` eliminations by a modulus of degree `n`, scaling the
/// dividend costs `2kn + k(k-1)/2` field products and the Horner schedule
/// `k(2n+1) - 1`; the difference `(k-1)(k-2)/2` is a single product at
/// `k = 3`.
const HORNER_REMAINDER_ELIMINATIONS: usize = 4;

/// The sign-preserving pseudo-remainder of `polynomial` by `modulus`,
/// computed along the dividend's Horner sequence.
///
/// `lower_modulus` holds the modulus coefficients below its leading one, and
/// `positive_leading` is the absolute leading coefficient. Elimination by
/// scaling the whole dividend multiplies every lower coefficient by
/// `positive_leading` at each of its `k` steps. Here only `degree` running
/// coefficients and one shared power `positive_leading^e` are kept: each
/// step multiplies the running remainder by `x`, cancels its new leading
/// term against the modulus, and adds the next dividend coefficient times
/// the current power.
///
/// Both schedules are the same polynomial expression in the coefficients:
/// in the generic coefficient ring, an integral domain, each equals the
/// unique remainder of `positive_leading^k * polynomial` modulo the sign-
/// adjusted modulus, so they agree after any specialization. A coefficient
/// context whose ring operations return canonical normal forms therefore
/// receives an identical remainder; any other context receives an equal one.
fn horner_sign_remainder<C, F: OrderedFieldPolynomialContext<C>>(
    polynomial: &[C],
    lower_modulus: &[C],
    positive_leading: &C,
    leading_sign: Ordering,
    field: &mut F,
) -> Result<Vec<C>, F::Error> {
    let degree = lower_modulus.len();
    let negative_one = Real::from(-1_i8);
    let reduced = polynomial.len() - degree;
    let mut remainder = copy_field_row(&polynomial[reduced..], field)?;
    let mut power: Option<C> = None;
    for coefficient in polynomial[..reduced].iter().rev() {
        let leading = remainder
            .last()
            .expect("the running remainder has the modulus degree");
        let subtract_leading = if leading_sign == Ordering::Greater {
            field.scale(leading, &negative_one)?
        } else {
            field.copy_coefficient(leading)?
        };
        for index in (1..degree).rev() {
            let scaled = field.multiply(&remainder[index - 1], positive_leading)?;
            let term = field.multiply(&subtract_leading, &lower_modulus[index])?;
            remainder[index] = field.add(&scaled, &term)?;
        }
        remainder[0] = field.multiply(&subtract_leading, &lower_modulus[0])?;
        let power = match power.as_mut() {
            Some(power) => {
                *power = field.multiply(power, positive_leading)?;
                power
            }
            None => power.insert(field.copy_coefficient(positive_leading)?),
        };
        let term = field.multiply(coefficient, power)?;
        remainder[0] = field.add(&remainder[0], &term)?;
    }
    Ok(remainder)
}

/// Returns a greatest common divisor in the caller's exact coefficient field.
///
/// Coefficients are in ascending power order. The result is defined up to a
/// nonzero field factor; it is not made monic. An empty vector denotes the
/// zero polynomial (both inputs vanished), and a unit denotes relatively
/// prime inputs. Exact degree decisions and the shared division-free remainder
/// preserve common roots and multiplicities without reconstructing field
/// elements as independent real scalars.
///
/// A shared work denial returns the field's [work error](OrderedFieldPolynomialContext::work_error).
pub fn ordered_field_polynomial_gcd<C, F: OrderedFieldPolynomialContext<C>>(
    left: &[C],
    right: &[C],
    field: &mut F,
) -> Result<Vec<C>, F::Error> {
    checked_field_query(field, |field| {
        let trim = |polynomial: &mut Vec<C>, field: &mut F| -> Result<(), F::Error> {
            trim_polynomial(polynomial, field)?;
            if polynomial.len() == 1 && field.sign(&polynomial[0])? == Ordering::Equal {
                polynomial.clear();
            }
            field.normalize_positive_scale(polynomial)?;
            Ok(())
        };
        let mut left = copy_field_row(left, field)?;
        let mut right = copy_field_row(right, field)?;
        trim(&mut left, field)?;
        trim(&mut right, field)?;
        while !right.is_empty() {
            if right.len() == 1 {
                return array_row([field.constant(&Real::one())?]).map_err(F::storage_error);
            }
            let mut remainder = sign_remainder(&left, &right, field)?
                .expect("the divisor has a certified nonzero leading coefficient");
            trim(&mut remainder, field)?;
            left = right;
            right = remainder;
        }
        if left.len() == 1 {
            left[0] = field.constant(&Real::one())?;
        }
        Ok(left)
    })
}

/// Removes every certified occurrence of a represented root. An undecided sign
/// retains the residual boundary value for a second check before publication.
fn deflate_at_represented_root<C, F: OrderedFieldPolynomialContext<C>>(
    polynomial: &mut Vec<C>,
    root: &Real,
    pending: &mut Vec<C>,
    field: &mut F,
) -> Result<bool, F::Error> {
    let mut had_root = false;
    let mut embedded_root = None;
    while polynomial.len() > 1 {
        let value = polynomial_value_at(polynomial, root, field)?;
        match field.sign_if_separated(&value)? {
            Some(Ordering::Equal) => {}
            Some(_) => break,
            None => {
                pending.try_reserve(1).map_err(F::storage_error)?;
                pending.push(value);
                break;
            }
        }
        let root = match &embedded_root {
            Some(root) => root,
            None => embedded_root.insert(field.constant(root)?),
        };
        *polynomial = linear_quotient(polynomial, root, field)?;
        trim_polynomial(polynomial, field)?;
        had_root = true;
    }
    Ok(had_root)
}

/// Converts ascending power coefficients to Bernstein controls on the affine image of `[0, 1]`.
/// Empty input or an unavailable exact binomial ratio yields `None`.
pub(crate) fn power_to_bernstein_on_interval<C, F: OrderedFieldPolynomialContext<C>>(
    polynomial: &[C],
    lower: &Real,
    upper: &Real,
    field: &mut F,
) -> Result<Option<Vec<C>>, F::Error> {
    let Some(leading) = polynomial.last() else {
        return Ok(None);
    };
    let degree = polynomial.len().saturating_sub(1);
    let width = upper - lower;
    // Compose by `lower + width*x` using Horner form. Periodic recomposition
    // bounds expression depth even when field operations retain lazy nodes.
    let mut shifted_power = reserved_row(polynomial.len()).map_err(F::storage_error)?;
    shifted_power.push(field.copy_coefficient(leading)?);
    for coefficient in polynomial[..degree].iter().rev() {
        let old_len = shifted_power.len();
        let highest_power = field.scale(&shifted_power[old_len - 1], &width)?;
        shifted_power.push(highest_power);
        for power in (1..old_len).rev() {
            let same_power = field.scale(&shifted_power[power], lower)?;
            let prior_power = field.scale(&shifted_power[power - 1], &width)?;
            shifted_power[power] = field.add(&same_power, &prior_power)?;
        }
        let constant = field.scale(&shifted_power[0], lower)?;
        shifted_power[0] = field.add(&constant, coefficient)?;
    }

    // x^j = sum_{i=j}^n C(i,j)/C(n,j) B_i^n(x).
    let mut controls = reserved_row(polynomial.len()).map_err(F::storage_error)?;
    for index in 0..=degree {
        let mut control = field.copy_coefficient(&shifted_power[0])?;
        let mut ratio = Real::one();
        if index != 0 {
            let (Ok(numerator), Ok(denominator)) = (u64::try_from(index), u64::try_from(degree))
            else {
                return Ok(None);
            };
            let Ok(next) = (ratio * Real::from(numerator)) / Real::from(denominator) else {
                return Ok(None);
            };
            ratio = next;
        }
        for (power, coefficient) in shifted_power.iter().enumerate().take(index + 1).skip(1) {
            let term = field.scale(coefficient, &ratio)?;
            control = field.add(&control, &term)?;
            if power != index {
                let (Ok(numerator), Ok(denominator)) =
                    (u64::try_from(index - power), u64::try_from(degree - power))
                else {
                    return Ok(None);
                };
                let Ok(next) = (ratio * Real::from(numerator)) / Real::from(denominator) else {
                    return Ok(None);
                };
                ratio = next;
            }
        }
        controls.push(control);
    }
    Ok(Some(controls))
}

/// Splits nonempty controls by de Casteljau, scaling only the emitted edges of its tableau.
pub(crate) fn midpoint_subdivide<C, F: OrderedFieldPolynomialContext<C>>(
    mut work: Vec<C>,
    field: &mut F,
) -> Result<(Vec<C>, Vec<C>), F::Error> {
    let degree = work.len() - 1;
    let half = (Real::one() / Real::from(2_u8)).expect("two is nonzero");
    let mut left = reserved_row(work.len()).map_err(F::storage_error)?;
    let mut right = reserved_row(work.len()).map_err(F::storage_error)?;
    left.push(field.copy_coefficient(&work[0])?);
    right.push(field.copy_coefficient(&work[degree])?);
    let mut scale = Real::one();
    for level in 1..=degree {
        // Unhalved sums are 2^level times the de Casteljau row. Scale
        // only its two emitted boundaries, sharing the final midpoint.
        // This preserves the actual coefficients with 2*degree-1 field
        // scalings instead of degree*(degree+1)/2, and shortens lazy sums.
        for index in 0..=degree - level {
            work[index] = field.add(&work[index], &work[index + 1])?;
        }
        scale = &scale * &half;
        let first = field.scale(&work[0], &scale)?;
        let last = if level == degree {
            field.copy_coefficient(&first)?
        } else {
            field.scale(&work[degree - level], &scale)?
        };
        left.push(first);
        right.push(last);
    }
    right.reverse();
    Ok((left, right))
}

/// The common strict sign of Bernstein control coefficients, read only from
/// already separated signs. A polynomial whose controls on an interval share
/// one strict sign is that sign throughout the interval.
pub(crate) fn bernstein_common_strict_sign<C, F: OrderedFieldPolynomialContext<C>>(
    controls: &[C],
    field: &mut F,
) -> Result<Option<Ordering>, F::Error> {
    let mut common = None;
    for control in controls {
        match field.sign_if_separated(control)? {
            Some(sign @ (Ordering::Less | Ordering::Greater))
                if common.is_none_or(|common| common == sign) =>
            {
                common = Some(sign);
            }
            _ => return Ok(None),
        }
    }
    Ok(common)
}

/// Counts sign changes only when every assignment of the unresolved controls gives the same count.
fn bernstein_sign_variations<C, F: OrderedFieldPolynomialContext<C>>(
    controls: &[C],
    field: &mut F,
) -> Result<Option<usize>, F::Error> {
    common_variation_count(
        controls
            .iter()
            .map(|control| field.sign_if_separated(control)),
    )
}

/// Count changes after deleting known zeros, allowing each unresolved
/// sign to be negative, zero or positive. One unknown between opposite
/// signs always contributes exactly one change. Between equal signs it
/// can add two. Two unknowns can add two even between opposite signs.
/// An open end with an unknown is ambiguous unless the entire row has
/// just one possible nonzero entry. Keep consuming signs after ambiguity
/// so later field errors and the order of predicate calls are preserved.
fn common_variation_count<E>(
    signs: impl Iterator<Item = Result<Option<Ordering>, E>>,
) -> Result<Option<usize>, E> {
    let mut last = None;
    let mut gap = 0;
    let mut changes = 0;
    let mut ambiguous = false;
    for sign in signs {
        match sign? {
            Some(Ordering::Equal) => {}
            None => gap += 1,
            Some(current) => {
                let change = last.is_some_and(|previous| previous != current);
                ambiguous |= gap > usize::from(change);
                changes += usize::from(change);
                gap = 0;
                last = Some(current);
            }
        }
    }
    ambiguous |= gap > usize::from(last.is_none());
    Ok((!ambiguous).then_some(changes))
}

/// Attempts to isolate every distinct root of `polynomial` in a closed represented range.
///
/// Both endpoints and each shared subdivision boundary require a decided sign
/// before open-interior variation counts can certify the closed result. An
/// unresolved boundary or range order requests complete isolation without partial results.
/// Selectors follow left-to-right subdivision order across deflation restarts.
/// A represented endpoint or midpoint can be removed with its full multiplicity,
/// including at an irrational parameter. A repeated root strictly inside every
/// tested segment cannot acquire a variation-one certificate. The bounded route
/// then requests complete isolation. Pending cuts retain one field value per
/// undecided sign until the partition is discarded or its result checked.
/// Subdivision depth does not bound total field work or retained memory.
/// A refused solver buffer propagates through [`OrderedFieldPolynomialContext::storage_error`]
/// without requesting the complete fallback or publishing earlier selectors.
/// Check shared work on entry, after determining the degree, at each
/// subdivision and before reporting. A stop yields `BudgetExhausted`
/// with no intervals. Coefficient errors still propagate directly.
pub fn isolate_ordered_field_polynomial_roots<C, F>(
    mut polynomial: Vec<C>,
    lower: &Real,
    upper: &Real,
    config: OrderedFieldRootIsolationConfig,
    field: &mut F,
) -> Result<OrderedFieldRootIsolationReport, F::Error>
where
    F: OrderedFieldPolynomialContext<C>,
{
    if crate::work_budget::exhaustion().is_some() {
        return Ok(report(
            OrderedFieldRootIsolationStatus::BudgetExhausted,
            Vec::new(),
            0,
        ));
    }
    match lower
        .certified_cmp_until(upper, Real::DEFAULT_COMPARISON_FLOOR)
        .ordering()
    {
        Some(Ordering::Less) => {}
        Some(_) => {
            return Ok(report(
                OrderedFieldRootIsolationStatus::InvalidInterval,
                Vec::new(),
                0,
            ));
        }
        None => {
            return Ok(report(
                OrderedFieldRootIsolationStatus::CompleteFallbackRequired,
                Vec::new(),
                0,
            ));
        }
    }
    if polynomial.is_empty() {
        polynomial.try_reserve(1).map_err(F::storage_error)?;
        polynomial.push(field.constant(&Real::zero())?);
    }
    trim_polynomial(&mut polynomial, field)?;
    if crate::work_budget::exhaustion().is_some() {
        return Ok(report(
            OrderedFieldRootIsolationStatus::BudgetExhausted,
            Vec::new(),
            0,
        ));
    }
    if polynomial.len() == 1 {
        let status = if field.sign(&polynomial[0])? == Ordering::Equal {
            OrderedFieldRootIsolationStatus::IdenticallyZero
        } else {
            OrderedFieldRootIsolationStatus::Isolated
        };
        return Ok(report(status, Vec::new(), 0));
    }

    let mut boundaries = reserved_row(2).map_err(F::storage_error)?;
    let mut pending = Vec::new();
    for endpoint in [lower, upper] {
        let had_root = deflate_at_represented_root(&mut polynomial, endpoint, &mut pending, field)?;
        boundaries.push(Boundary {
            value: endpoint.clone(),
            exact_root: had_root,
        });
    }

    /// Pending Bernstein subinterval of a segment between retained boundaries.
    struct Node<C> {
        /// Index of the segment's left boundary across the current deflation pass.
        segment: usize,
        /// Left endpoint of the current subinterval.
        lower: Real,
        /// Right endpoint of the current subinterval.
        upper: Real,
        /// Bernstein coefficients on this subinterval, in increasing basis index.
        controls: Vec<C>,
        /// Dyadic subdivision depth within the segment.
        depth: usize,
    }

    let mut subdivision_steps = 0_usize;
    loop {
        if polynomial.len() == 1 {
            let mut intervals = reserved_row(boundaries.iter().filter(|b| b.exact_root).count())
                .map_err(F::storage_error)?;
            intervals.extend(
                boundaries
                    .iter()
                    .filter(|b| b.exact_root)
                    .map(|b| exact_interval(&b.value)),
            );
            return Ok(report(
                OrderedFieldRootIsolationStatus::Isolated,
                intervals,
                subdivision_steps,
            ));
        }

        let mut stack = reserved_row(boundaries.len()).map_err(F::storage_error)?;
        for (index, segment) in boundaries.windows(2).enumerate().rev() {
            let Some(controls) = power_to_bernstein_on_interval(
                &polynomial,
                &segment[0].value,
                &segment[1].value,
                field,
            )?
            else {
                return Ok(report(
                    OrderedFieldRootIsolationStatus::CompleteFallbackRequired,
                    Vec::new(),
                    subdivision_steps,
                ));
            };
            stack.push(Node {
                segment: index,
                lower: segment[0].value.clone(),
                upper: segment[1].value.clone(),
                controls,
                depth: 0,
            });
        }

        let mut isolated = Vec::new();
        let mut split_root = None;
        // Later coefficient queries can tighten the same retained field enclosure.
        let retained_pending = pending.len();
        let mut next_boundary = 0;
        while let Some(mut node) = stack.pop() {
            let lower_boundary = &boundaries[node.segment];
            let upper_boundary = &boundaries[node.segment + 1];
            // Left-first traversal visits each segment contiguously. Its left
            // boundary precedes every singleton emitted for that segment.
            if node.segment == next_boundary {
                if lower_boundary.exact_root {
                    isolated.try_reserve(1).map_err(F::storage_error)?;
                    isolated.push(exact_interval(&lower_boundary.value));
                }
                next_boundary += 1;
            }
            // Share the midpoint tableau between both children, but restart
            // from the authored polynomial every eight levels. Thus lazy
            // coefficient expressions cannot grow with subdivision depth.
            if node.depth != 0 && node.depth.is_multiple_of(8) {
                let Some(controls) =
                    power_to_bernstein_on_interval(&polynomial, &node.lower, &node.upper, field)?
                else {
                    return Ok(report(
                        OrderedFieldRootIsolationStatus::CompleteFallbackRequired,
                        Vec::new(),
                        subdivision_steps,
                    ));
                };
                node.controls = controls;
            }
            let variations = bernstein_sign_variations(&node.controls, field)?;
            if variations == Some(0) {
                continue;
            }
            if variations == Some(1) {
                let lower_sign = node
                    .controls
                    .first()
                    .map(|value| field.sign_if_separated(value))
                    .transpose()?
                    .flatten();
                let touches_exact_root = |lower: &Real, upper: &Real| {
                    (lower_boundary.exact_root && lower == &lower_boundary.value)
                        || (upper_boundary.exact_root && upper == &upper_boundary.value)
                };
                let mut refinements = 0;
                // Deflation proves this interval for a smaller polynomial.
                // Move away from removed roots before publishing it for the
                // original polynomial, even when no extra accuracy is asked
                // for. Otherwise a later endpoint sign can select a different
                // exact root that was already emitted separately.
                while refinements < config.refinement_steps
                    || touches_exact_root(&node.lower, &node.upper)
                {
                    let Some(lower_sign) = lower_sign else {
                        break;
                    };
                    if lower_sign == Ordering::Equal {
                        break;
                    }
                    if node.depth >= config.max_subdivision_depth {
                        return Ok(report(
                            OrderedFieldRootIsolationStatus::CompleteFallbackRequired,
                            Vec::new(),
                            subdivision_steps,
                        ));
                    }
                    if crate::work_budget::consume(crate::work_budget::WorkKind::RootRefinement, 1)
                        .is_err()
                    {
                        return Ok(report(
                            OrderedFieldRootIsolationStatus::BudgetExhausted,
                            Vec::new(),
                            subdivision_steps,
                        ));
                    }
                    let Some(midpoint) = midpoint(&node.lower, &node.upper) else {
                        return Ok(report(
                            OrderedFieldRootIsolationStatus::CompleteFallbackRequired,
                            Vec::new(),
                            subdivision_steps,
                        ));
                    };
                    subdivision_steps = subdivision_steps.saturating_add(1);
                    let value = polynomial_value_at(&polynomial, &midpoint, field)?;
                    let Some(midpoint_sign) = field.sign_if_separated(&value)? else {
                        break;
                    };
                    if midpoint_sign == Ordering::Equal {
                        split_root = Some((node.segment + 1, midpoint));
                        break;
                    }
                    if midpoint_sign == lower_sign {
                        node.lower = midpoint;
                    } else {
                        node.upper = midpoint;
                    }
                    node.depth += 1;
                    refinements += 1;
                }
                if split_root.is_some() {
                    break;
                }
                if touches_exact_root(&node.lower, &node.upper) {
                    return Ok(report(
                        OrderedFieldRootIsolationStatus::CompleteFallbackRequired,
                        Vec::new(),
                        subdivision_steps,
                    ));
                }
                isolated.try_reserve(1).map_err(F::storage_error)?;
                isolated.push(IsolatedRootInterval {
                    lower: node.lower,
                    upper: node.upper,
                    exact_root: None,
                    distinct_root_count: 1,
                });
                continue;
            }
            if node.depth >= config.max_subdivision_depth {
                return Ok(report(
                    OrderedFieldRootIsolationStatus::CompleteFallbackRequired,
                    Vec::new(),
                    subdivision_steps,
                ));
            }
            if crate::work_budget::consume(crate::work_budget::WorkKind::RootRefinement, 1).is_err()
            {
                return Ok(report(
                    OrderedFieldRootIsolationStatus::BudgetExhausted,
                    Vec::new(),
                    subdivision_steps,
                ));
            }
            let Some(midpoint) = midpoint(&node.lower, &node.upper) else {
                return Ok(report(
                    OrderedFieldRootIsolationStatus::CompleteFallbackRequired,
                    Vec::new(),
                    subdivision_steps,
                ));
            };
            let (left, right) = midpoint_subdivide(node.controls, field)?;
            subdivision_steps = subdivision_steps.saturating_add(1);
            // Variation counts see only open interiors. An undecided shared
            // boundary remains an obligation even if both children are pruned.
            let split = left.last().expect("nonempty Bernstein controls");
            match field.sign_if_separated(split)? {
                Some(Ordering::Equal) => {
                    split_root = Some((node.segment + 1, midpoint));
                    break;
                }
                Some(_) => {}
                None => {
                    pending.try_reserve(1).map_err(F::storage_error)?;
                    pending.push(field.copy_coefficient(split)?);
                }
            }
            let left_variations = bernstein_sign_variations(&left, field)?;
            let right_variations = bernstein_sign_variations(&right, field)?;
            let next_depth = node.depth + 1;
            // Popping the parent freed one slot. Only a pair can grow the stack.
            if right_variations != Some(0) && left_variations != Some(0) {
                stack.try_reserve(2).map_err(F::storage_error)?;
            }
            if right_variations != Some(0) {
                stack.push(Node {
                    segment: node.segment,
                    lower: midpoint.clone(),
                    upper: node.upper,
                    controls: right,
                    depth: next_depth,
                });
            }
            if left_variations != Some(0) {
                stack.push(Node {
                    segment: node.segment,
                    lower: node.lower,
                    upper: midpoint,
                    controls: left,
                    depth: next_depth,
                });
            }
        }

        if let Some((index, root)) = split_root {
            // The child partition is discarded on restart. Endpoint checks
            // for segments retained across deflation still apply.
            pending.truncate(retained_pending);
            if !deflate_at_represented_root(&mut polynomial, &root, &mut pending, field)? {
                return Ok(report(
                    OrderedFieldRootIsolationStatus::CompleteFallbackRequired,
                    Vec::new(),
                    subdivision_steps,
                ));
            }
            boundaries.try_reserve(1).map_err(F::storage_error)?;
            boundaries.insert(
                index,
                Boundary {
                    value: root,
                    exact_root: true,
                },
            );
            continue;
        }

        for boundary_value in &pending {
            if !matches!(
                field.sign_if_separated(boundary_value)?,
                Some(Ordering::Less | Ordering::Greater)
            ) {
                return Ok(report(
                    OrderedFieldRootIsolationStatus::CompleteFallbackRequired,
                    Vec::new(),
                    subdivision_steps,
                ));
            }
        }
        let last = boundaries
            .last()
            .expect("both range endpoints are retained");
        if last.exact_root {
            isolated.try_reserve(1).map_err(F::storage_error)?;
            isolated.push(exact_interval(&last.value));
        }
        return Ok(report(
            OrderedFieldRootIsolationStatus::Isolated,
            isolated,
            subdivision_steps,
        ));
    }
}

#[cfg(test)]
/// Exact-field witnesses for quotients, signed remainders and closed-range isolation.
mod tests {
    use super::*;

    /// Compare every row of up to seven controls with the set of
    /// variation counts obtained by substituting every concrete sign
    /// for each unknown. Known zeros disappear before adjacent comparisons.
    #[test]
    fn variation_gaps_match_all_assignments() {
        use Ordering::{Equal, Greater, Less};
        for len in 0..=7 {
            for mut code in 0..4_usize.pow(len) {
                let mut missing = 0;
                let row: Vec<_> = (0..len)
                    .map(|_| {
                        let sign = [None, Some(Equal), Some(Less), Some(Greater)][code % 4];
                        code /= 4;
                        missing += u32::from(sign.is_none());
                        sign
                    })
                    .collect();
                let mut counts = 0_u32;
                for mut assignment in 0..3_usize.pow(missing) {
                    let signs: Vec<_> = row
                        .iter()
                        .map(|entry| {
                            entry.unwrap_or_else(|| {
                                let sign = [Less, Equal, Greater][assignment % 3];
                                assignment /= 3;
                                sign
                            })
                        })
                        .filter(|sign| *sign != Equal)
                        .collect();
                    let changes = signs.windows(2).filter(|pair| pair[0] != pair[1]).count();
                    counts |= 1 << changes;
                }
                let expected = counts
                    .is_power_of_two()
                    .then_some(counts.trailing_zeros() as usize);
                assert_eq!(
                    common_variation_count(row.iter().copied().map(Ok::<_, ()>)),
                    Ok(expected),
                    "{row:?}"
                );
            }
        }
        // Two unknowns are already ambiguous. Still visit each callback
        // through the first error and leave the rest of the stream alone.
        let mut signs = [Ok(None), Ok(None), Err(1), Err(2)].into_iter();
        assert_eq!(common_variation_count(&mut signs), Err(1));
        assert_eq!(signs.next(), Some(Err(2)));
    }

    /// Uses exact real arithmetic and removes common rational content when available.
    struct RealContext;

    impl OrderedFieldPolynomialContext<Real> for RealContext {
        /// Represents an unavailable scalar decision.
        type Error = ();
        /// The fixture has a single failure outcome for uncompleted arithmetic.
        fn storage_error(_: std::collections::TryReserveError) -> Self::Error {}
        /// Use the same refusal as an unavailable field operation.
        fn work_error(_: crate::work_budget::BudgetExceeded) -> Self::Error {}
        /// Retain the represented coefficient without invoking field arithmetic.
        fn copy_coefficient(&mut self, value: &Real) -> Result<Real, Self::Error> {
            Ok(value.clone())
        }

        /// Copies a represented real as a field element.
        fn constant(&mut self, value: &Real) -> Result<Real, Self::Error> {
            Ok(value.clone())
        }

        /// Adds the two exact field elements.
        fn add(&mut self, left: &Real, right: &Real) -> Result<Real, Self::Error> {
            Ok(left + right)
        }

        /// Forms the exact product of the two elements.
        fn multiply(&mut self, left: &Real, right: &Real) -> Result<Real, Self::Error> {
            Ok(left * right)
        }

        /// Scales a field element by the represented real.
        fn scale(&mut self, value: &Real, scale: &Real) -> Result<Real, Self::Error> {
            Ok(value * scale)
        }

        /// Uses primitive integer coefficients when the entire tuple admits this positive rescaling.
        fn normalize_positive_scale(
            &mut self,
            coefficients: &mut [Real],
        ) -> Result<(), Self::Error> {
            if let Some(normalized) =
                crate::integer_interpolation::primitive_integer_polynomial(coefficients)
            {
                coefficients.clone_from_slice(&normalized);
            }
            Ok(())
        }

        /// Compares the exact field value with zero.
        fn sign(&mut self, value: &Real) -> Result<Ordering, Self::Error> {
            value
                .certified_cmp_until(&Real::zero(), Real::DEFAULT_COMPARISON_FLOOR)
                .ordering()
                .ok_or(())
        }

        /// Delegates to the exact sign available for these fixtures.
        fn sign_if_separated(&mut self, value: &Real) -> Result<Option<Ordering>, Self::Error> {
            self.sign(value).map(Some)
        }
    }

    /// Builds a represented rational from signed test integers with nonzero denominator.
    fn fraction(numerator: i64, denominator: i64) -> Real {
        (Real::from(numerator) / Real::from(denominator)).expect("nonzero integer denominator")
    }

    /// Checks the zero polynomial, trimmed inputs and the unit gcd against known factors.
    #[test]
    fn gcd_keeps_zero_and_coprime_equations_distinct() {
        let polynomial = [-2, 1, 1, 0, 0].map(Real::from);
        for zero in [vec![], vec![Real::zero()], vec![Real::zero(); 4]] {
            assert!(
                ordered_field_polynomial_gcd(&zero, &zero, &mut RealContext)
                    .unwrap()
                    .is_empty()
            );
            for (left, right) in [(&polynomial[..], &zero[..]), (&zero[..], &polynomial[..])] {
                let gcd = ordered_field_polynomial_gcd(left, right, &mut RealContext).unwrap();
                assert_eq!(gcd, polynomial[..3]);
            }
        }
        for other in [[7, 0], [0, 1]] {
            assert_eq!(
                ordered_field_polynomial_gcd(&polynomial, &other.map(Real::from), &mut RealContext)
                    .unwrap(),
                vec![Real::one()],
            );
        }
    }

    /// Recovers the double quadratic-field factor with both branch signs and nonmonic scales.
    #[test]
    fn gcd_preserves_repeated_roots_in_the_selected_coefficient_field() {
        // a+b*theta, theta>0 and theta^2=2. No standalone Real theta exists.
        /// One element written as a + bθ with θ² = 2.
        #[derive(Clone)]
        struct Quadratic(
            /// Constant coefficient followed by the generator coefficient.
            [Real; 2],
        );
        /// Computes in the ordered quadratic extension with positive generator squaring to two.
        struct Field;
        impl OrderedFieldPolynomialContext<Quadratic> for Field {
            /// Represents an unavailable scalar decision.
            type Error = ();
            /// The fixture has a single failure outcome for uncompleted arithmetic.
            fn storage_error(_: std::collections::TryReserveError) -> Self::Error {}
            /// Use the same refusal as an unavailable field operation.
            fn work_error(_: crate::work_budget::BudgetExceeded) -> Self::Error {}
            /// Retain the represented coefficient without invoking field arithmetic.
            fn copy_coefficient(&mut self, value: &Quadratic) -> Result<Quadratic, Self::Error> {
                Ok(value.clone())
            }
            /// Embeds the scalar with zero generator coefficient.
            fn constant(&mut self, value: &Real) -> Result<Quadratic, ()> {
                Ok(Quadratic([value.clone(), Real::zero()]))
            }
            /// Adds the two exact field elements.
            fn add(&mut self, a: &Quadratic, b: &Quadratic) -> Result<Quadratic, ()> {
                Ok(Quadratic([&a.0[0] + &b.0[0], &a.0[1] + &b.0[1]]))
            }
            /// Reduces the generator square to two after multiplication.
            fn multiply(&mut self, a: &Quadratic, b: &Quadratic) -> Result<Quadratic, ()> {
                Ok(Quadratic([
                    &a.0[0] * &b.0[0] + Real::from(2) * &a.0[1] * &b.0[1],
                    &a.0[0] * &b.0[1] + &a.0[1] * &b.0[0],
                ]))
            }
            /// Scales a field element by the represented real.
            fn scale(&mut self, value: &Quadratic, scale: &Real) -> Result<Quadratic, ()> {
                Ok(Quadratic([&value.0[0] * scale, &value.0[1] * scale]))
            }
            /// Keeps the authored coefficient scale.
            fn normalize_positive_scale(&mut self, _: &mut [Quadratic]) -> Result<(), Self::Error> {
                Ok(())
            }
            /// Uses coefficient signs and the quadratic norm when the two terms oppose.
            fn sign(&mut self, value: &Quadratic) -> Result<Ordering, ()> {
                let a = value.0[0]
                    .certified_cmp_until(&Real::zero(), Real::DEFAULT_COMPARISON_FLOOR)
                    .ordering()
                    .ok_or(())?;
                let b = value.0[1]
                    .certified_cmp_until(&Real::zero(), Real::DEFAULT_COMPARISON_FLOOR)
                    .ordering()
                    .ok_or(())?;
                if b == Ordering::Equal {
                    return Ok(a);
                }
                if a == Ordering::Equal || a == b {
                    return Ok(b);
                }
                let norm = &value.0[0] * &value.0[0] - Real::from(2) * &value.0[1] * &value.0[1];
                let sign = norm
                    .certified_cmp_until(&Real::zero(), Real::DEFAULT_COMPARISON_FLOOR)
                    .ordering()
                    .ok_or(())?;
                Ok(if a == Ordering::Less {
                    sign.reverse()
                } else {
                    sign
                })
            }
            /// Delegates to the exact sign available for these fixtures.
            fn sign_if_separated(&mut self, value: &Quadratic) -> Result<Option<Ordering>, ()> {
                self.sign(value).map(Some)
            }
        }
        for branch in [-1, 1] {
            // Independently expanded (x-branch*theta)^2*(x+1) and
            // (x-branch*theta)^2*(x-3), with distinct nonmonic gauges.
            let first = [[2, 0], [2, -2 * branch], [1, -2 * branch], [1, 0]];
            let second = [[-6, 0], [2, 6 * branch], [-3, -2 * branch], [1, 0]];
            let expected = [[2, 0], [0, -2 * branch], [1, 0]];
            for gauge in [-3, 2] {
                let first = first.map(|pair| Quadratic(pair.map(|x| Real::from(x * gauge))));
                let second = second.map(|pair| Quadratic(pair.map(Real::from)));
                let gcd = ordered_field_polynomial_gcd(&first, &second, &mut Field).unwrap();
                assert_eq!(gcd.len(), 3);
                for (actual, expected) in gcd.iter().zip(expected) {
                    let scaled = Field
                        .multiply(&Quadratic(expected.map(Real::from)), &gcd[2])
                        .unwrap();
                    assert_eq!(
                        Field.sign(
                            &Field
                                .add(actual, &Field.scale(&scaled, &Real::from(-1)).unwrap())
                                .unwrap()
                        ),
                        Ok(Ordering::Equal)
                    );
                }
            }
        }
    }

    /// Exact rationals with a small deterministic spread of signs, sizes and
    /// denominators.
    fn sample(index: usize, salt: usize) -> Real {
        let numerator = ((index * 7 + salt * 13 + 3) % 23) as i64 - 11;
        fraction(numerator, (index % 3 + 1) as i64)
    }

    /// Appends a known nonzero leading coefficient of the requested sign to a deterministic rational sample.
    fn sample_modulus(degree: usize, gauge: i64) -> Vec<Real> {
        let mut modulus: Vec<_> = (0..degree).map(|index| sample(index, 5)).collect();
        modulus.push(fraction(gauge * (degree as i64 + 2), 3));
        modulus
    }

    /// Requires canonical rational coefficients for coefficientwise comparison of both schedules.
    fn exact(values: &[Real]) -> Vec<hyperreal::Rational> {
        values
            .iter()
            .map(|value| {
                value
                    .exact_rational_normal_form()
                    .expect("rational arithmetic stays rational")
            })
            .collect()
    }

    /// Checks both reduction schedules against each other for signed moduli, degree variations and padding.
    #[test]
    fn sign_remainder_schedules_return_the_same_coefficients() {
        // Both schedules equal positive_leading^k * polynomial modulo the
        // sign-adjusted modulus as polynomial expressions, so exact rational
        // coefficients, whose forms are canonical, agree coefficientwise.
        for degree in 1..=6 {
            for gauge in [1, -1] {
                let modulus = sample_modulus(degree, gauge);
                let leading_sign = if gauge > 0 {
                    Ordering::Greater
                } else {
                    Ordering::Less
                };
                let positive_leading = &modulus[degree] * Real::from(gauge);
                for length in degree + 1..=degree + 16 {
                    let mut polynomial: Vec<_> =
                        (0..length).map(|index| sample(index, length)).collect();
                    for trailing_zeros in [0, 2] {
                        polynomial.extend((0..trailing_zeros).map(|_| Real::zero()));
                        let arguments = (&modulus[..degree], &positive_leading, leading_sign);
                        let horner = horner_sign_remainder(
                            &polynomial,
                            arguments.0,
                            arguments.1,
                            arguments.2,
                            &mut RealContext,
                        )
                        .unwrap();
                        let eliminating = eliminating_sign_remainder(
                            &polynomial,
                            arguments.0,
                            arguments.1,
                            arguments.2,
                            &mut RealContext,
                        )
                        .unwrap();
                        assert_eq!(horner.len(), degree);
                        assert_eq!(exact(&horner), exact(&eliminating));
                        let dispatched = ordered_field_polynomial_sign_remainder(
                            &polynomial,
                            &modulus,
                            &mut RealContext,
                        )
                        .unwrap()
                        .unwrap();
                        assert_eq!(exact(&dispatched), exact(&eliminating));
                    }
                }
            }
        }
    }

    /// Checks divisibility of an authored product and the signs of unit perturbations.
    #[test]
    fn horner_sign_remainder_proves_divisibility_of_a_long_dividend() {
        // modulus * cofactor, with a nonmonic modulus of either sign, has the
        // zero remainder; a unit residual keeps the remainder's sign at every
        // root of the modulus, so its constant term has the residual's sign.
        for gauge in [1, -1] {
            let modulus = sample_modulus(3, gauge);
            let cofactor: Vec<_> = (0..12).map(|index| sample(index, 2)).collect();
            let mut product = vec![Real::zero(); modulus.len() + cofactor.len() - 1];
            for (left_power, left) in modulus.iter().enumerate() {
                for (right_power, right) in cofactor.iter().enumerate() {
                    product[left_power + right_power] += left * right;
                }
            }
            let remainder =
                ordered_field_polynomial_sign_remainder(&product, &modulus, &mut RealContext)
                    .unwrap()
                    .unwrap();
            assert_eq!(remainder.len(), 3);
            assert!(exact(&remainder).iter().all(|value| value.is_zero()));
            for residual in [1_i8, -1] {
                let mut shifted = product.clone();
                shifted[0] += Real::from(residual);
                let remainder =
                    ordered_field_polynomial_sign_remainder(&shifted, &modulus, &mut RealContext)
                        .unwrap()
                        .unwrap();
                assert!(remainder[1..].iter().all(|value| value.definitely_zero()));
                assert_eq!(
                    remainder[0]
                        .certified_cmp_until(&Real::zero(), Real::DEFAULT_COMPARISON_FLOOR)
                        .ordering(),
                    Real::from(residual)
                        .certified_cmp_until(&Real::zero(), Real::DEFAULT_COMPARISON_FLOOR)
                        .ordering()
                );
            }
        }
    }

    /// Counts the field products for a degree-192 dividend and verifies the remainder coefficientwise.
    #[test]
    fn long_dividend_sign_remainder_keeps_only_the_modulus_degree_running() {
        // The degree-192 rational dividend and degree-6 modulus of the
        // chamfered bevel stroke's endpoint equality: k = 187 eliminations.
        // Scaling the whole dividend at each one costs 2kn + k(k-1)/2 =
        // 19,635 field products; the Horner schedule costs k(2n+1) - 1.
        /// Counts field-by-field products in the two pseudo-remainder schedules.
        #[derive(Default)]
        struct CountingContext {
            /// Field multiplications counted since construction.
            products: usize,
        }
        impl OrderedFieldPolynomialContext<Real> for CountingContext {
            /// Represents an unavailable scalar decision.
            type Error = ();
            /// The fixture has a single failure outcome for uncompleted arithmetic.
            fn storage_error(_: std::collections::TryReserveError) -> Self::Error {}
            /// Use the same refusal as an unavailable field operation.
            fn work_error(_: crate::work_budget::BudgetExceeded) -> Self::Error {}
            /// Retain the represented coefficient without invoking field arithmetic.
            fn copy_coefficient(&mut self, value: &Real) -> Result<Real, Self::Error> {
                Ok(value.clone())
            }
            /// Copies a represented real as a field element.
            fn constant(&mut self, value: &Real) -> Result<Real, ()> {
                Ok(value.clone())
            }
            /// Adds the two exact field elements.
            fn add(&mut self, left: &Real, right: &Real) -> Result<Real, ()> {
                Ok(left + right)
            }
            /// Counts the field product before computing its exact value.
            fn multiply(&mut self, left: &Real, right: &Real) -> Result<Real, ()> {
                self.products += 1;
                Ok(left * right)
            }
            /// Scales a field element by the represented real.
            fn scale(&mut self, value: &Real, scale: &Real) -> Result<Real, ()> {
                Ok(value * scale)
            }
            /// Keeps the authored coefficient scale.
            fn normalize_positive_scale(&mut self, _: &mut [Real]) -> Result<(), Self::Error> {
                Ok(())
            }
            /// Compares the exact field value with zero.
            fn sign(&mut self, value: &Real) -> Result<Ordering, ()> {
                value
                    .certified_cmp_until(&Real::zero(), Real::DEFAULT_COMPARISON_FLOOR)
                    .ordering()
                    .ok_or(())
            }
            /// Delegates to the exact sign available for these fixtures.
            fn sign_if_separated(&mut self, value: &Real) -> Result<Option<Ordering>, ()> {
                self.sign(value).map(Some)
            }
        }
        let modulus = sample_modulus(6, -1);
        let polynomial: Vec<_> = (0..=192).map(|index| sample(index, 1)).collect();
        let mut counting = CountingContext::default();
        let remainder =
            ordered_field_polynomial_sign_remainder(&polynomial, &modulus, &mut counting)
                .unwrap()
                .unwrap();
        assert_eq!(remainder.len(), 6);
        assert_eq!(counting.products, 187 * 13 - 1);
        let mut eliminating = CountingContext::default();
        let expected = eliminating_sign_remainder(
            &polynomial,
            &modulus[..6],
            &(&modulus[6] * Real::from(-1)),
            Ordering::Less,
            &mut eliminating,
        )
        .unwrap();
        assert_eq!(eliminating.products, 2 * 187 * 6 + 187 * 186 / 2);
        assert_eq!(exact(&remainder), exact(&expected));
    }

    /// Checks signed tiny residuals against rational and symbolic gauges of a cubic relation.
    #[test]
    fn sign_remainder_preserves_nonmonic_relations_without_division() {
        let radical = Real::from(2_i8).sqrt().unwrap();
        let tiny = Real::from(2_i8).powi_i64(-600).unwrap();
        for gauge in [Real::from(3_i8), Real::from(-3_i8), Real::pi(), -Real::pi()] {
            // The retained relation is gauge*(x^3-sqrt(2)). Independently
            // author (x^3-sqrt(2))*(x^2+2x+1) plus a signed small residual.
            let modulus = [
                -&gauge * &radical,
                Real::zero(),
                Real::zero(),
                gauge.clone(),
            ];
            for residual in [Real::zero(), tiny.clone(), -tiny.clone()] {
                let polynomial = [
                    &residual - &radical,
                    Real::from(-2_i8) * &radical,
                    -&radical,
                    Real::one(),
                    Real::from(2_i8),
                    Real::one(),
                ];
                let remainder = ordered_field_polynomial_sign_remainder(
                    &polynomial,
                    &modulus,
                    &mut RealContext,
                )
                .unwrap()
                .unwrap();
                assert_eq!(remainder.len(), 3);
                assert_eq!(
                    remainder[0]
                        .certified_cmp_until(&Real::zero(), Real::DEFAULT_COMPARISON_FLOOR)
                        .ordering(),
                    residual
                        .certified_cmp_until(&Real::zero(), Real::DEFAULT_COMPARISON_FLOOR)
                        .ordering(),
                );
                assert!(
                    remainder[1..]
                        .iter()
                        .all(|value| value.zero_status() == hyperreal::ZeroKnowledge::Zero)
                );
                // A trailing zero does not falsely raise the modulus degree.
                let mut padded = modulus.to_vec();
                padded.push(Real::zero());
                assert_eq!(
                    ordered_field_polynomial_sign_remainder(&polynomial, &padded, &mut RealContext)
                        .unwrap(),
                    Some(remainder),
                );
            }
        }
    }

    /// Checks charged subdivisions, refusal without partial roots and repeatable larger-budget isolation.
    #[test]
    fn operation_budget_bounds_both_isolation_and_singleton_refinement() {
        use crate::work_budget::{WorkBudget, WorkKind, with_budget};

        for (coefficients, lower, upper, roots) in
            [(vec![-2, 0, 1], 1, 2, 1), (vec![2, -4, 1], 0, 4, 2)]
        {
            let polynomial: Vec<_> = coefficients.into_iter().map(Real::from).collect();
            let isolate = || {
                isolate_ordered_field_polynomial_roots(
                    polynomial.clone(),
                    &Real::from(lower),
                    &Real::from(upper),
                    OrderedFieldRootIsolationConfig {
                        max_subdivision_depth: 32,
                        refinement_steps: 4,
                    },
                    &mut RealContext,
                )
                .unwrap()
            };
            let expected = isolate();
            assert_eq!(expected.status, OrderedFieldRootIsolationStatus::Isolated);
            assert_eq!(expected.intervals.len(), roots);
            for limit in [0, 1] {
                let limited = with_budget(
                    WorkBudget {
                        refinements: limit,
                        promotions: 0,
                    },
                    || {
                        let report = isolate();
                        assert_eq!(
                            report.status,
                            OrderedFieldRootIsolationStatus::BudgetExhausted
                        );
                        assert!(report.intervals.is_empty());
                        assert_eq!(report.subdivision_steps, limit);
                        report
                    },
                );
                assert_eq!(limited.result.unwrap_err().kind(), WorkKind::RootRefinement);
                assert_eq!(limited.usage.refinements, limit);
            }
            let retry = with_budget(
                WorkBudget {
                    refinements: 64,
                    promotions: 0,
                },
                isolate,
            );
            assert_eq!(retry.usage.refinements, expected.subdivision_steps);
            assert_eq!(retry.result.unwrap(), expected);
        }
    }

    /// Checks the residual of x modulo x³−x and distinguishes zero and constant moduli.
    #[test]
    fn sign_remainder_keeps_distinct_roots_and_degenerate_relations_separate() {
        // A remainder of x has different signs at the three selected roots
        // of x^3-x. Reduction preserves the query; it does not pick a root.
        let query = [Real::zero(), Real::one()];
        let modulus = [Real::zero(), Real::from(-1_i8), Real::zero(), Real::one()];
        assert_eq!(
            ordered_field_polynomial_sign_remainder(&query, &modulus, &mut RealContext).unwrap(),
            Some(query.to_vec()),
        );
        for zero in [vec![], vec![Real::zero()], vec![Real::zero(); 4]] {
            assert!(
                ordered_field_polynomial_sign_remainder(&query, &zero, &mut RealContext)
                    .unwrap()
                    .is_none()
            );
        }
        for polynomial in [vec![], query.to_vec(), modulus.to_vec()] {
            assert_eq!(
                ordered_field_polynomial_sign_remainder(
                    &polynomial,
                    &[Real::from(-2_i8)],
                    &mut RealContext
                )
                .unwrap(),
                Some(Vec::new()),
            );
        }
        assert_eq!(
            ordered_field_polynomial_sign_remainder(&[], &modulus, &mut RealContext).unwrap(),
            Some(Vec::new()),
        );
    }

    /// Divides exact linear factors with only field addition and multiplication, including nonzero remainders.
    #[test]
    fn linear_quotient_reuses_certified_nonrational_roots_without_predicates() {
        /// Accepts just the two arithmetic operations needed by synthetic division.
        struct ArithmeticOnly;
        impl OrderedFieldPolynomialContext<Real> for ArithmeticOnly {
            /// Unit placeholder for this arithmetic-only fixture.
            type Error = ();
            /// The fixture has a single failure outcome for uncompleted arithmetic.
            fn storage_error(_: std::collections::TryReserveError) -> Self::Error {}
            /// Use the same refusal as an unavailable field operation.
            fn work_error(_: crate::work_budget::BudgetExceeded) -> Self::Error {}
            /// Retain the represented coefficient without invoking field arithmetic.
            fn copy_coefficient(&mut self, value: &Real) -> Result<Real, Self::Error> {
                Ok(value.clone())
            }
            /// Panics if the quotient requests reconstruction from a scalar.
            fn constant(&mut self, _: &Real) -> Result<Real, ()> {
                panic!("synthetic division does not reconstruct the zero remainder")
            }
            /// Adds the two exact field elements.
            fn add(&mut self, left: &Real, right: &Real) -> Result<Real, ()> {
                Ok(left + right)
            }
            /// Forms the exact product of the two elements.
            fn multiply(&mut self, left: &Real, right: &Real) -> Result<Real, ()> {
                Ok(left * right)
            }
            /// Panics if synthetic division tries to scale by a represented root.
            fn scale(&mut self, _: &Real, _: &Real) -> Result<Real, ()> {
                panic!("the root is already represented in the coefficient field")
            }
            /// Panics if the quotient tries to discard coefficient magnitudes.
            fn normalize_positive_scale(&mut self, _: &mut [Real]) -> Result<(), Self::Error> {
                panic!("linear division must preserve actual coefficient values")
            }
            /// Panics on an attempt to re-prove root incidence.
            fn sign(&mut self, _: &Real) -> Result<Ordering, ()> {
                panic!("the caller already owns the incidence proof")
            }
            /// Panics on a speculative predicate during synthetic division.
            fn sign_if_separated(&mut self, _: &Real) -> Result<Option<Ordering>, ()> {
                panic!("the quotient needs no speculative predicate")
            }
        }
        for root in [
            Real::zero(),
            Real::one(),
            Real::from(2).sqrt().unwrap(),
            Real::pi(),
        ] {
            // (x-root)(x^2+3x+7), with a freely chosen remainder. The
            // quotient remains the same even when root is not a zero.
            for remainder in [Real::zero(), Real::from(11)] {
                let polynomial = [
                    -Real::from(7) * &root + remainder,
                    Real::from(7) - Real::from(3) * &root,
                    Real::from(3) - &root,
                    Real::one(),
                ];
                let quotient = ordered_field_polynomial_linear_quotient(
                    &polynomial,
                    &root,
                    &mut ArithmeticOnly,
                )
                .unwrap();
                assert_eq!(
                    quotient
                        .iter()
                        .map(Real::exact_rational_normal_form)
                        .collect::<Vec<_>>(),
                    [7, 3, 1].map(|value| Real::from(value).exact_rational())
                );
            }
        }
        for polynomial in [vec![], vec![Real::from(7)]] {
            assert!(
                ordered_field_polynomial_linear_quotient(
                    &polynomial,
                    &Real::pi(),
                    &mut ArithmeticOnly,
                )
                .unwrap()
                .is_empty()
            );
        }
    }

    /// Checks both signs of the quadratic generator using independently expanded dividend coefficients.
    #[test]
    fn linear_quotient_retains_a_root_in_its_coefficient_field() {
        // a + b*theta with theta^2 = 2. Neither branch of theta is ever
        // materialized as a Real; the quotient must use the retained field.
        /// One element written as a + bθ with θ² = 2.
        #[derive(Clone)]
        struct Quadratic(
            /// Constant coefficient followed by the generator coefficient.
            [Real; 2],
        );
        /// Multiplies using the quadratic relation without choosing a scalar representation of the generator.
        struct QuadraticField;
        impl OrderedFieldPolynomialContext<Quadratic> for QuadraticField {
            /// Unit placeholder for this arithmetic-only fixture.
            type Error = ();
            /// The fixture has a single failure outcome for uncompleted arithmetic.
            fn storage_error(_: std::collections::TryReserveError) -> Self::Error {}
            /// Use the same refusal as an unavailable field operation.
            fn work_error(_: crate::work_budget::BudgetExceeded) -> Self::Error {}
            /// Retain the represented coefficient without invoking field arithmetic.
            fn copy_coefficient(&mut self, value: &Quadratic) -> Result<Quadratic, Self::Error> {
                Ok(value.clone())
            }

            /// Panics if the quotient requests reconstruction from a scalar.
            fn constant(&mut self, _: &Real) -> Result<Quadratic, ()> {
                panic!("the root already belongs to the coefficient field")
            }
            /// Adds the two exact field elements.
            fn add(&mut self, left: &Quadratic, right: &Quadratic) -> Result<Quadratic, ()> {
                Ok(Quadratic([
                    &left.0[0] + &right.0[0],
                    &left.0[1] + &right.0[1],
                ]))
            }
            /// Reduces the product using θ² = 2.
            fn multiply(&mut self, left: &Quadratic, right: &Quadratic) -> Result<Quadratic, ()> {
                Ok(Quadratic([
                    &left.0[0] * &right.0[0] + Real::from(2) * &left.0[1] * &right.0[1],
                    &left.0[0] * &right.0[1] + &left.0[1] * &right.0[0],
                ]))
            }
            /// Panics if synthetic division tries to scale by a represented root.
            fn scale(&mut self, _: &Quadratic, _: &Real) -> Result<Quadratic, ()> {
                panic!("no scalar representation of theta is available")
            }
            /// Panics if the quotient tries to discard coefficient magnitudes.
            fn normalize_positive_scale(&mut self, _: &mut [Quadratic]) -> Result<(), Self::Error> {
                panic!("division preserves coefficient values, not just their signs")
            }
            /// Panics on an attempt to re-prove root incidence.
            fn sign(&mut self, _: &Quadratic) -> Result<Ordering, ()> {
                panic!("the quotient does not re-prove incidence")
            }
            /// Panics on a speculative predicate during synthetic division.
            fn sign_if_separated(&mut self, _: &Quadratic) -> Result<Option<Ordering>, ()> {
                panic!("the quotient does not re-prove incidence")
            }
        }
        for branch in [-1, 1] {
            for remainder in [0, 11] {
                // Independently authored (x-branch*theta)*Q(x)+remainder,
                // where Q=(1+theta)+(-2+theta)x+(3-theta)x^2.
                let polynomial = [
                    [remainder - 2 * branch, -branch],
                    [1 - 2 * branch, 1 + 2 * branch],
                    [-2 + 2 * branch, 1 - 3 * branch],
                    [3, -1],
                ]
                .map(|pair| Quadratic(pair.map(Real::from)));
                let root = Quadratic([Real::zero(), Real::from(branch)]);
                let quotient = ordered_field_polynomial_linear_quotient(
                    &polynomial,
                    &root,
                    &mut QuadraticField,
                )
                .unwrap();
                assert_eq!(quotient.len(), 3);
                for (actual, expected) in quotient.iter().zip([[1, 1], [-2, 1], [3, -1]]) {
                    assert_eq!(actual.0, expected.map(Real::from));
                }
            }
        }
    }

    /// Compares each child with direct conversion of the source on the corresponding half interval.
    #[test]
    fn midpoint_tableau_matches_authored_polynomial_on_both_children() {
        for degree in 0..=9 {
            let polynomial: Vec<_> = (0..=degree)
                .map(|power| fraction((-1_i64).pow(power as u32) * (power + 2), power + 3))
                .collect();
            for (lower, upper) in [
                (fraction(-5, 3), fraction(-2, 3)),
                (Real::zero(), Real::one()),
                (fraction(7, 9), fraction(11, 6)),
            ] {
                let controls =
                    power_to_bernstein_on_interval(&polynomial, &lower, &upper, &mut RealContext)
                        .unwrap()
                        .unwrap();
                let (left, right) = midpoint_subdivide(controls, &mut RealContext).unwrap();
                let midpoint = midpoint(&lower, &upper).unwrap();
                for (actual, lower, upper) in
                    [(&left, &lower, &midpoint), (&right, &midpoint, &upper)]
                {
                    let expected =
                        power_to_bernstein_on_interval(&polynomial, lower, upper, &mut RealContext)
                            .unwrap()
                            .unwrap();
                    assert_eq!(actual, &expected, "degree {degree} on [{lower}, {upper}]");
                }
                assert_eq!(left.last(), right.first());
            }
        }
    }

    /// Retains the represented coefficient alongside its longest arithmetic dependency path.
    #[derive(Clone)]
    struct DepthTracked {
        /// Exact coefficient used for all sign and equality checks.
        value: Real,
        /// Maximum number of arithmetic edges from any input to this coefficient.
        depth: usize,
    }

    /// Records expression depth and scalar multiplication counts during Bernstein operations.
    #[derive(Default)]
    struct DepthTrackingContext {
        /// Largest dependency depth observed in a field operation.
        max_depth: usize,
        /// Number of multiplications by represented real scalars.
        scale_calls: usize,
    }

    impl OrderedFieldPolynomialContext<DepthTracked> for DepthTrackingContext {
        /// Represents an unavailable scalar decision.
        type Error = ();
        /// The fixture has a single failure outcome for uncompleted arithmetic.
        fn storage_error(_: std::collections::TryReserveError) -> Self::Error {}
        /// Use the same refusal as an unavailable field operation.
        fn work_error(_: crate::work_budget::BudgetExceeded) -> Self::Error {}
        /// Retain the represented coefficient without invoking field arithmetic.
        fn copy_coefficient(&mut self, value: &DepthTracked) -> Result<DepthTracked, Self::Error> {
            Ok(value.clone())
        }

        /// Embeds a represented scalar at depth zero.
        fn constant(&mut self, value: &Real) -> Result<DepthTracked, Self::Error> {
            Ok(DepthTracked {
                value: value.clone(),
                depth: 0,
            })
        }

        /// Records one level above the deeper summand.
        fn add(
            &mut self,
            left: &DepthTracked,
            right: &DepthTracked,
        ) -> Result<DepthTracked, Self::Error> {
            let depth = left.depth.max(right.depth) + 1;
            self.max_depth = self.max_depth.max(depth);
            Ok(DepthTracked {
                value: &left.value + &right.value,
                depth,
            })
        }

        /// Records one level above the deeper factor.
        fn multiply(
            &mut self,
            left: &DepthTracked,
            right: &DepthTracked,
        ) -> Result<DepthTracked, Self::Error> {
            let depth = left.depth.max(right.depth) + 1;
            self.max_depth = self.max_depth.max(depth);
            Ok(DepthTracked {
                value: &left.value * &right.value,
                depth,
            })
        }

        /// Counts the scalar product and records its new depth.
        fn scale(
            &mut self,
            value: &DepthTracked,
            scale: &Real,
        ) -> Result<DepthTracked, Self::Error> {
            self.scale_calls += 1;
            let depth = value.depth + 1;
            self.max_depth = self.max_depth.max(depth);
            Ok(DepthTracked {
                value: &value.value * scale,
                depth,
            })
        }

        /// Compares the exact field value with zero.
        fn sign(&mut self, value: &DepthTracked) -> Result<Ordering, Self::Error> {
            value
                .value
                .certified_cmp_until(&Real::zero(), Real::DEFAULT_COMPARISON_FLOOR)
                .ordering()
                .ok_or(())
        }

        /// Normalizes underlying values through the rational context while retaining their recorded depths.
        fn normalize_positive_scale(
            &mut self,
            coefficients: &mut [DepthTracked],
        ) -> Result<(), Self::Error> {
            let mut values: Vec<_> = coefficients
                .iter()
                .map(|value| value.value.clone())
                .collect();
            RealContext.normalize_positive_scale(&mut values)?;
            for (coefficient, value) in coefficients.iter_mut().zip(values) {
                coefficient.value = value;
            }
            Ok(())
        }

        /// Delegates to the exact sign available for these fixtures.
        fn sign_if_separated(
            &mut self,
            value: &DepthTracked,
        ) -> Result<Option<Ordering>, Self::Error> {
            self.sign(value).map(Some)
        }
    }

    /// Checks exact child coefficients, the number of scalar products and the longest arithmetic path.
    #[test]
    fn midpoint_subdivision_preserves_coefficients_with_linear_field_scaling() {
        for degree in [0_usize, 1, 2, 7, 16] {
            let polynomial = (0..=degree)
                .map(|power| Real::from((power % 5) as i8 - 2))
                .collect::<Vec<_>>();
            // An independent affine power-to-Bernstein conversion gives
            // the exact child coefficients, including their magnitudes.
            let parent = power_to_bernstein_on_interval(
                &polynomial,
                &Real::from(-2_i8),
                &Real::from(4_i8),
                &mut RealContext,
            )
            .unwrap()
            .unwrap();
            let controls = parent
                .into_iter()
                .map(|value| DepthTracked { value, depth: 0 })
                .collect();
            let mut field = DepthTrackingContext::default();
            let (left, right) = midpoint_subdivide(controls, &mut field).unwrap();
            assert_eq!(field.scale_calls, (2 * degree).saturating_sub(1));
            assert!(field.max_depth <= degree + 1);
            for (child, lower, upper) in [(left, -2_i8, 1_i8), (right, 1, 4)] {
                let expected = power_to_bernstein_on_interval(
                    &polynomial,
                    &Real::from(lower),
                    &Real::from(upper),
                    &mut RealContext,
                )
                .unwrap()
                .unwrap();
                assert_eq!(
                    child
                        .into_iter()
                        .map(|value| value.value)
                        .collect::<Vec<_>>(),
                    expected
                );
            }
        }
    }

    /// Checks that extending the fallback depth for a repeated irrational root preserves the expression-depth bound.
    #[test]
    fn repeated_root_subdivision_keeps_coefficient_expression_depth_bounded() {
        let mut depths = Vec::new();
        for max_subdivision_depth in [16, 96] {
            let polynomial = [4, 0, -4, 0, 1].map(|value| DepthTracked {
                value: Real::from(value),
                depth: 0,
            });
            let mut field = DepthTrackingContext::default();
            let report = isolate_ordered_field_polynomial_roots(
                polynomial.to_vec(),
                &Real::one(),
                &Real::from(2),
                OrderedFieldRootIsolationConfig {
                    max_subdivision_depth,
                    refinement_steps: 0,
                },
                &mut field,
            )
            .unwrap();
            assert_eq!(
                report.status,
                OrderedFieldRootIsolationStatus::CompleteFallbackRequired
            );
            assert!(report.intervals.is_empty());
            assert!(report.subdivision_steps >= max_subdivision_depth);
            assert!(field.max_depth <= 81, "depth {}", field.max_depth);
            depths.push(field.max_depth);
        }
        assert_eq!(depths[0], depths[1]);
    }

    /// Separates two nearby rational roots and checks both selectors after repeated basis conversion.
    #[test]
    fn clustered_simple_roots_survive_periodic_coefficient_recomposition() {
        let center = fraction(1, 5);
        let radius = fraction(1, 1 << 20);
        let polynomial = vec![
            &center * &center - &radius * &radius,
            Real::from(-2) * &center,
            Real::one(),
        ];
        let report = isolate_ordered_field_polynomial_roots(
            polynomial,
            &Real::zero(),
            &Real::one(),
            OrderedFieldRootIsolationConfig {
                max_subdivision_depth: 64,
                refinement_steps: 8,
            },
            &mut RealContext,
        )
        .unwrap();
        assert_eq!(report.status, OrderedFieldRootIsolationStatus::Isolated);
        assert_eq!(report.intervals.len(), 2);
        assert!(report.subdivision_steps > 16);
        assert!(
            crate::test_support::real_order(&report.intervals[0].upper, &report.intervals[1].lower)
                .is_lt()
        );
        for (interval, root) in report
            .intervals
            .iter()
            .zip([&center - &radius, &center + &radius])
        {
            assert_eq!(interval.distinct_root_count, 1);
            assert!(interval.exact_root.is_none());
            assert!(
                crate::test_support::real_order(&interval.lower, &root).is_lt()
                    && crate::test_support::real_order(&root, &interval.upper).is_lt()
            );
            assert!(
                crate::test_support::real_order(&(&interval.upper - &interval.lower), &radius)
                    .is_lt()
            );
        }
    }

    /// Checks ordered point selectors at both endpoints and at the double midpoint root.
    #[test]
    fn rational_endpoint_and_midpoint_roots_deflate_to_distinct_witnesses() {
        // x(x-1)(x-1/2)^2 has three distinct represented roots. This fixes
        // both endpoint ownership and descending synthetic-division storage.
        let polynomial = vec![
            Real::zero(),
            fraction(-1, 4),
            fraction(5, 4),
            Real::from(-2),
            Real::one(),
        ];
        let report = isolate_ordered_field_polynomial_roots(
            polynomial,
            &Real::zero(),
            &Real::one(),
            OrderedFieldRootIsolationConfig {
                max_subdivision_depth: 16,
                refinement_steps: 2,
            },
            &mut RealContext,
        )
        .expect("rational field operations are total");

        assert_eq!(report.status, OrderedFieldRootIsolationStatus::Isolated);
        assert_eq!(report.intervals.len(), 3);
        assert_eq!(report.intervals[0].exact_root, Some(Real::zero()));
        assert_eq!(report.intervals[1].exact_root, Some(fraction(1, 2)));
        assert_eq!(report.intervals[2].exact_root, Some(Real::one()));
        assert!(
            report
                .intervals
                .iter()
                .all(|interval| interval.distinct_root_count == 1)
        );
    }

    /// Checks that a nearby non-dyadic root can be selected with the original polynomial after deflation.
    #[test]
    fn retained_intervals_exclude_previously_deflated_endpoint_and_interior_roots() {
        let delta = Real::from(2_i8).powi_i64(-29).unwrap();
        for (center, direction) in [
            (Real::zero(), 1_i8),
            (Real::one(), -1_i8),
            (fraction(1, 2), 1_i8),
            (fraction(1, 2), -1_i8),
        ] {
            // (t-center)^2 * ((t-center)^3-direction*delta): one exact
            // double root and one nearby simple non-dyadic root. Deflation
            // must not leave the removed root on the latter's boundary.
            let mut polynomial = vec![Real::one()];
            for _ in 0..3 {
                let mut product = vec![Real::zero(); polynomial.len() + 1];
                for (power, coefficient) in polynomial.iter().enumerate() {
                    product[power] -= coefficient * &center;
                    product[power + 1] += coefficient;
                }
                polynomial = product;
            }
            polynomial[0] -= Real::from(direction) * &delta;
            for _ in 0..2 {
                let mut product = vec![Real::zero(); polynomial.len() + 1];
                for (power, coefficient) in polynomial.iter().enumerate() {
                    product[power] -= coefficient * &center;
                    product[power + 1] += coefficient;
                }
                polynomial = product;
            }
            for refinement_steps in [0, 8] {
                let report = isolate_ordered_field_polynomial_roots(
                    polynomial.clone(),
                    &Real::zero(),
                    &Real::one(),
                    OrderedFieldRootIsolationConfig {
                        max_subdivision_depth: 64,
                        refinement_steps,
                    },
                    &mut RealContext,
                )
                .unwrap();
                assert_eq!(report.status, OrderedFieldRootIsolationStatus::Isolated);
                assert_eq!(report.intervals.len(), 2);
                assert!(
                    report
                        .intervals
                        .iter()
                        .any(|root| root.exact_root.as_ref() == Some(&center))
                );
                let interval = report
                    .intervals
                    .iter()
                    .find(|root| root.exact_root.is_none())
                    .unwrap();
                if direction > 0 {
                    assert!(
                        crate::test_support::real_order(&interval.lower, &center).is_gt(),
                        "the removed root must be outside the closed isolator"
                    );
                } else {
                    assert!(
                        crate::test_support::real_order(&interval.upper, &center).is_lt(),
                        "the removed root must be outside the closed isolator"
                    );
                }
                let lower_sign = Real::eval_poly(&polynomial, &interval.lower)
                    .certified_cmp_until(&Real::zero(), Real::DEFAULT_COMPARISON_FLOOR)
                    .ordering()
                    .unwrap();
                let upper_sign = Real::eval_poly(&polynomial, &interval.upper)
                    .certified_cmp_until(&Real::zero(), Real::DEFAULT_COMPARISON_FLOOR)
                    .ordering()
                    .unwrap();
                assert!(matches!(
                    (lower_sign, upper_sign),
                    (Ordering::Less, Ordering::Greater) | (Ordering::Greater, Ordering::Less)
                ));
            }
            let limited = isolate_ordered_field_polynomial_roots(
                polynomial,
                &Real::zero(),
                &Real::one(),
                OrderedFieldRootIsolationConfig {
                    max_subdivision_depth: 0,
                    refinement_steps: 0,
                },
                &mut RealContext,
            )
            .unwrap();
            assert_eq!(
                limited.status,
                OrderedFieldRootIsolationStatus::CompleteFallbackRequired
            );
            assert!(limited.intervals.is_empty());
        }
    }

    /// Checks point ownership when moving off zero reveals a second dyadic root.
    #[test]
    fn excluding_a_deflated_boundary_can_find_another_exact_root() {
        let near = fraction(1, 1024);
        let report = isolate_ordered_field_polynomial_roots(
            vec![Real::zero(), -near.clone(), Real::one()],
            &Real::zero(),
            &Real::one(),
            OrderedFieldRootIsolationConfig {
                max_subdivision_depth: 64,
                refinement_steps: 0,
            },
            &mut RealContext,
        )
        .unwrap();
        assert_eq!(report.status, OrderedFieldRootIsolationStatus::Isolated);
        assert_eq!(report.intervals.len(), 2);
        assert_eq!(report.intervals[0].exact_root, Some(Real::zero()));
        assert_eq!(report.intervals[1].exact_root, Some(near));
    }

    /// Bounds the search for a double irrational root and requires an empty fallback report.
    #[test]
    fn repeated_irrational_root_requests_the_complete_fallback() {
        // (x^2-2)^2 has one repeated irrational root in (1,2); bounded
        // division-free variation must not claim it is a simple isolator.
        let report = isolate_ordered_field_polynomial_roots(
            vec![
                Real::from(4),
                Real::zero(),
                Real::from(-4),
                Real::zero(),
                Real::one(),
            ],
            &Real::one(),
            &Real::from(2),
            OrderedFieldRootIsolationConfig {
                max_subdivision_depth: 4,
                refinement_steps: 0,
            },
            &mut RealContext,
        )
        .expect("rational field operations are total");

        assert_eq!(
            report.status,
            OrderedFieldRootIsolationStatus::CompleteFallbackRequired
        );
        assert!(report.intervals.is_empty());
    }
}
