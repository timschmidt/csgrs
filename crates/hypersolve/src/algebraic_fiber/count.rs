//! Distinct roots on one selected algebraic sheet.
//!
//! Specialize before deciding degree. Open intervals report roots on either
//! boundary separately. Closed intervals own both endpoints. Each query
//! uses certified predicates even when its caller permits approximation.

use std::borrow::Cow;

use super::*;

/// Outcome on the selected sheet. Only [`Self::Counted`] supplies a number.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AlgebraicFiberRootCountStatus {
    /// The number of distinct roots under the requested endpoint convention was certified.
    Counted,
    /// Every specialized fiber coefficient vanishes at the retained root.
    IdenticallyZeroFiber,
    /// A fiber root lies exactly on an interval endpoint, where this bounded
    /// open-interval contract intentionally does not choose ownership.
    EndpointRoot,
    /// The retained algebraic-root representation is invalid.
    InvalidEvidence,
    /// The bounds are reversed, or an open interval has equal bounds.
    InvalidInterval,
    /// A coefficient could not be represented by the exact `Real` local-field
    /// package.
    UnsupportedCoefficient,
    /// Exact arithmetic or a predicate did not complete.
    Undecided,
    /// An enclosing resource limit or cancellation prevented completion.
    BudgetExhausted,
    /// A coefficient row, proof table or inverse or transport cache entry could not be reserved.
    StorageUnavailable,
}

/// Exact report for counting roots of a bivariate polynomial fiber.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct AlgebraicFiberRootCountReport {
    /// Whether the query certified a count, found a special locus or stopped early.
    pub status: AlgebraicFiberRootCountStatus,
    /// Certified number of distinct roots when `status == Counted`.
    pub distinct_root_count: Option<usize>,
    /// Rows used for the count or prepared for a batched boundary check.
    /// Zero for direct singleton evaluation or no chain reported. One also
    /// covers a constant after deflation or a modular proof of coprimality.
    pub sturm_sequence_length: usize,
    /// Exact bisection steps used to refine the retained root while signing
    /// local-field coefficients. In a batch this total includes earlier intervals.
    pub retained_refinement_steps: usize,
    /// Weakest predicate certainty consumed by decisions visible to this
    /// package.
    pub certainty: Certainty,
    /// Compact diagnostic reason for a non-counted result.
    pub message: Option<&'static str>,
}

/// Count distinct roots of one exact bivariate fiber over a represented root.
///
/// `retained_parameter` selects the parameter represented by `retained_root`;
/// the opposite parameter is counted in `(fiber_lower, fiber_upper)`. All
/// polynomial and endpoint values are exact [`Real`] scalars. Coefficients of the
/// specialized fiber are represented as fractions in the local field at the
/// selected root, reduced modulo its defining polynomial after every
/// operation. Sturm's theorem then counts distinct roots, so an isolated root
/// of even multiplicity is retained instead of being missed by an endpoint
/// sign-change test. A refused derivative or specialized subresultant row
/// leaves the count absent with status `StorageUnavailable`. An endpoint
/// root gives `EndpointRoot` even if other roots lie in the interior.
/// Cancellation before publication gives `BudgetExhausted`.
pub fn count_bivariate_fiber_roots_at_algebraic_parameter(
    polynomial: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    retained_root: &AlgebraicRootRepresentation,
    fiber_lower: &Real,
    fiber_upper: &Real,
    policy: PredicatePolicy,
) -> AlgebraicFiberRootCountReport {
    count_bivariate_fiber_system_roots(
        &[polynomial],
        retained_parameter,
        retained_root,
        fiber_lower,
        fiber_upper,
        FiberIntervalEndpoints::RejectRoots,
        policy,
    )
}

/// Count distinct roots in several open intervals of one algebraic fiber.
///
/// This is the amortized counterpart to
/// [`count_bivariate_fiber_roots_at_algebraic_parameter`]. The bivariate
/// polynomial is specialized once. A nonconstant specialization shares one
/// Sturm sequence, including cached boundary roots and variation counts.
/// Shared preparation precedes interval validation. Reports follow input
/// order and carry cumulative refinement and certainty. Cancellation
/// preserves finished reports and leaves the interrupted interval and the
/// remaining suffix uncounted with `BudgetExhausted`.
///
/// The intervals need not be disjoint or sorted. An empty batch
/// yields an empty vector without constructing the local field.
///
/// # Errors
///
/// Failure to reserve the reports or the initial Sturm cache returns
/// [`TryReserveError`]. Once counting starts, check each report. Failure
/// to store another distinct endpoint leaves its interval uncounted
/// with [`AlgebraicFiberRootCountStatus::StorageUnavailable`]. Earlier
/// reports remain valid. These checks cover table slots, not scalar payloads.
pub fn count_bivariate_fiber_roots_at_algebraic_parameter_intervals(
    polynomial: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    retained_root: &AlgebraicRootRepresentation,
    fiber_intervals: &[(&Real, &Real)],
    policy: PredicatePolicy,
) -> Result<Vec<AlgebraicFiberRootCountReport>, TryReserveError> {
    let mut reports = reserved_row(fiber_intervals.len())?;
    if fiber_intervals.is_empty() {
        return Ok(reports);
    }
    let mut field = match LocalAlgebraicField::new(retained_root, policy) {
        Ok(field) => field,
        Err(error) => {
            reports.resize(
                fiber_intervals.len(),
                fiber_root_count_error_report(error, 0, 0, Certainty::Exact),
            );
            return Ok(reports);
        }
    };
    let kernel = match local_fiber_polynomial(polynomial, retained_parameter, &mut field)
        .and_then(|first| prepare_local_open_interval_root_count(first, &mut field))
    {
        Ok(kernel) => kernel,
        Err(error) => {
            reports.resize(
                fiber_intervals.len(),
                fiber_root_count_error_report(error, 0, field.refinement_steps, field.certainty),
            );
            return Ok(reports);
        }
    };
    // Adjacent cells use n+1 boundaries. Disjoint intervals can
    // demand up to 2n, so check each new entry even after reserving.
    let mut sturm_boundary_cache = match &kernel {
        LocalOpenIntervalRootCount::Sturm(_) => reserved_row(fiber_intervals.len() + 1)?,
        _ => Vec::new(),
    };

    let counts = fiber_intervals.iter().map(|(fiber_lower, fiber_upper)| {
        if let Err(denial) = check_work() {
            return fiber_root_count_outcome_report(Err(denial.into()), &field);
        }
        match field.compare(fiber_lower, fiber_upper) {
            Ok(Ordering::Less) => {}
            Ok(Ordering::Equal | Ordering::Greater) => {
                return fiber_root_count_error_report(
                    LocalFieldError::InvalidInterval,
                    kernel.sequence_length(),
                    field.refinement_steps,
                    field.certainty,
                );
            }
            Err(error) => {
                return fiber_root_count_error_report(
                    error,
                    kernel.sequence_length(),
                    field.refinement_steps,
                    field.certainty,
                );
            }
        }
        let outcome = match &kernel {
            LocalOpenIntervalRootCount::IdenticallyZeroFiber => {
                Ok(LocalRootCountOutcome::IdenticallyZeroFiber)
            }
            LocalOpenIntervalRootCount::Constant => Ok(LocalRootCountOutcome::Counted {
                count: 0,
                sequence_length: 1,
            }),
            LocalOpenIntervalRootCount::Sturm(sequence) => {
                // Match the single-interval endpoint/error order. Once the
                // lower boundary decides the report, evaluating the upper
                // boundary can only add irrelevant work and refinement.
                let lower = match cached_local_sturm_boundary_variations(
                    &mut sturm_boundary_cache,
                    sequence,
                    fiber_lower,
                    &mut field,
                ) {
                    Ok(Some(lower)) => lower,
                    Ok(None) => {
                        return fiber_root_count_outcome_report(
                            Ok(LocalRootCountOutcome::EndpointRoot {
                                sequence_length: sequence.len(),
                            }),
                            &field,
                        );
                    }
                    Err(error) => {
                        return fiber_root_count_outcome_report(Err(error), &field);
                    }
                };
                match cached_local_sturm_boundary_variations(
                    &mut sturm_boundary_cache,
                    sequence,
                    fiber_upper,
                    &mut field,
                ) {
                    Ok(Some(upper)) => lower
                        .checked_sub(upper)
                        .map(|count| LocalRootCountOutcome::Counted {
                            count,
                            sequence_length: sequence.len(),
                        })
                        .ok_or(LocalFieldError::Undecided),
                    Ok(None) => Ok(LocalRootCountOutcome::EndpointRoot {
                        sequence_length: sequence.len(),
                    }),
                    Err(error) => Err(error),
                }
            }
        };
        fiber_root_count_outcome_report(outcome, &field)
    });
    for report in counts {
        if report.status == AlgebraicFiberRootCountStatus::BudgetExhausted {
            reports.resize(fiber_intervals.len(), report);
            break;
        }
        reports.push(report);
    }
    Ok(reports)
}

/// Count distinct roots in one closed exact bivariate fiber interval.
///
/// This is the endpoint-owning counterpart to
/// [`count_bivariate_fiber_roots_at_algebraic_parameter`]. Roots at
/// either bound are deflated exactly in the local algebraic field and counted
/// once regardless of multiplicity. It is intended for callers that already
/// own both interval endpoints and therefore do not need a half-open topology
/// convention. Equal bounds select one point. A nonzero fiber contributes
/// either zero or one distinct root there. A vanishing fiber retains its
/// separate identity status even on that point. A denied work request or
/// cancellation leaves the count absent with `BudgetExhausted`.
pub fn count_bivariate_fiber_roots_at_algebraic_parameter_closed(
    polynomial: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    retained_root: &AlgebraicRootRepresentation,
    fiber_lower: &Real,
    fiber_upper: &Real,
    policy: PredicatePolicy,
) -> AlgebraicFiberRootCountReport {
    count_bivariate_fiber_system_roots(
        &[polynomial],
        retained_parameter,
        retained_root,
        fiber_lower,
        fiber_upper,
        FiberIntervalEndpoints::IncludeRoots,
        policy,
    )
}

/// Count distinct common roots of two exact bivariate fibers over a represented root.
///
/// Both original equations are specialized before their actual fiber degrees
/// are inspected. A nonzero constant or a modular coprimality proof can
/// exclude all common roots. Otherwise count the roots of the specialized
/// GCD, or of the remaining equation if just one vanishes identically.
/// A common root at a bound of the open interval gives
/// `EndpointRoot`. Both fibers vanishing identically gives
/// `IdenticallyZeroFiber`. A refused modular image, interpolation table
/// or integer subresultant row gives `StorageUnavailable` without a
/// count. Integer magnitudes and scalar operations allocate separately.
/// Cancellation leaves the count absent with `BudgetExhausted`.
pub fn count_bivariate_common_fiber_roots_at_algebraic_parameter(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    retained_root: &AlgebraicRootRepresentation,
    fiber_lower: &Real,
    fiber_upper: &Real,
    policy: PredicatePolicy,
) -> AlgebraicFiberRootCountReport {
    count_bivariate_fiber_system_roots(
        &[first, second],
        retained_parameter,
        retained_root,
        fiber_lower,
        fiber_upper,
        FiberIntervalEndpoints::RejectRoots,
        policy,
    )
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
/// Select the counting rule after checking the order of the query bounds.
pub(super) enum FiberIntervalEndpoints {
    /// A root at either boundary prevents an open-interval count.
    RejectRoots,
    /// Include distinct roots at both ends of a closed interval.
    IncludeRoots,
    /// The two closed bounds were proved equal. Evaluate this one point.
    Singleton,
}

/// Replay one retained base, check the bounds, then count the roots of one equation or the common roots of a pair.
fn count_bivariate_fiber_system_roots(
    polynomials: &[&BivariatePolynomial],
    retained_parameter: CurveResultantParameter,
    retained_root: &AlgebraicRootRepresentation,
    fiber_lower: &Real,
    fiber_upper: &Real,
    endpoints: FiberIntervalEndpoints,
    policy: PredicatePolicy,
) -> AlgebraicFiberRootCountReport {
    let mut field = match LocalAlgebraicField::new(retained_root, policy) {
        Ok(field) => field,
        Err(error) => {
            return fiber_root_count_error_report(error, 0, 0, Certainty::Exact);
        }
    };
    let endpoints = match field.compare(fiber_lower, fiber_upper) {
        Ok(Ordering::Less) => endpoints,
        Ok(Ordering::Equal) if endpoints == FiberIntervalEndpoints::IncludeRoots => {
            FiberIntervalEndpoints::Singleton
        }
        Ok(Ordering::Equal | Ordering::Greater) => {
            return fiber_root_count_error_report(
                LocalFieldError::InvalidInterval,
                0,
                field.refinement_steps,
                field.certainty,
            );
        }
        Err(error) => {
            return fiber_root_count_error_report(
                error,
                0,
                field.refinement_steps,
                field.certainty,
            );
        }
    };
    let outcome = match polynomials {
        [polynomial] => count_fiber_roots(
            polynomial,
            retained_parameter,
            fiber_lower,
            fiber_upper,
            endpoints,
            &mut field,
        ),
        [first, second] => count_common_fiber_roots(
            first,
            second,
            retained_parameter,
            fiber_lower,
            fiber_upper,
            endpoints,
            &mut field,
        ),
        _ => Err(LocalFieldError::Undecided),
    };
    fiber_root_count_outcome_report(outcome, &field)
}

/// Attach the shared field’s refinement and certainty evidence to a count, locus or failure.
fn fiber_root_count_outcome_report(
    outcome: Result<LocalRootCountOutcome, LocalFieldError>,
    field: &LocalAlgebraicField,
) -> AlgebraicFiberRootCountReport {
    // A modular exclusion or cached endpoint can finish without another
    // charged predicate. Poll before publishing any successful classification.
    match outcome.and_then(|value| {
        check_work()?;
        Ok(value)
    }) {
        Ok(LocalRootCountOutcome::Counted {
            count,
            sequence_length,
        }) => fiber_root_count_report(
            AlgebraicFiberRootCountStatus::Counted,
            Some(count),
            sequence_length,
            field.refinement_steps,
            field.certainty,
            None,
        ),
        Ok(LocalRootCountOutcome::IdenticallyZeroFiber) => fiber_root_count_report(
            AlgebraicFiberRootCountStatus::IdenticallyZeroFiber,
            None,
            0,
            field.refinement_steps,
            field.certainty,
            Some("every specialized fiber coefficient vanishes at the retained root"),
        ),
        Ok(LocalRootCountOutcome::EndpointRoot { sequence_length }) => fiber_root_count_report(
            AlgebraicFiberRootCountStatus::EndpointRoot,
            None,
            sequence_length,
            field.refinement_steps,
            field.certainty,
            Some("the specialized fiber has a root on an interval endpoint"),
        ),
        Err(error) => {
            fiber_root_count_error_report(error, 0, field.refinement_steps, field.certainty)
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
/// Outcome of counting on one specialized fiber before adding its field receipt.
pub(super) enum LocalRootCountOutcome {
    /// A finite count for the requested interval.
    Counted {
        /// Distinct roots, with multiplicity ignored.
        count: usize,
        /// Number of Sturm rows, or the direct path’s reported length.
        sequence_length: usize,
    },
    /// Every coefficient specializes to zero on this sheet.
    IdenticallyZeroFiber,
    /// A zero at either bound prevents an open-interval count.
    EndpointRoot {
        /// Number of Sturm rows prepared for this query.
        sequence_length: usize,
    },
}

/// Prepared counting authority shared across a batch of open intervals.
enum LocalOpenIntervalRootCount {
    /// Every point satisfies the specialized equation.
    IdenticallyZeroFiber,
    /// The specialized constant is nonzero and excludes all roots.
    Constant,
    /// Nonconstant fiber followed by its signed Sturm rows.
    Sturm(
        /// Outer vectors are rows. Inner coefficients ascend in fiber degree.
        Vec<Vec<LocalFieldElement>>,
    ),
}

impl LocalOpenIntervalRootCount {
    /// Report zero for a vanishing equation, one for a nonzero constant, or the prepared chain length.
    fn sequence_length(&self) -> usize {
        match self {
            Self::IdenticallyZeroFiber => 0,
            Self::Constant => 1,
            Self::Sturm(sequence) => sequence.len(),
        }
    }
}

/// Specialize one equation at the retained parameter and apply the requested endpoint ownership.
fn count_fiber_roots(
    polynomial: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    fiber_lower: &Real,
    fiber_upper: &Real,
    endpoints: FiberIntervalEndpoints,
    field: &mut LocalAlgebraicField,
) -> Result<LocalRootCountOutcome, LocalFieldError> {
    let first = local_fiber_polynomial(polynomial, retained_parameter, field)?;
    count_local_polynomial_roots(first, fiber_lower, fiber_upper, endpoints, field)
}

/// Keep a nonzero scalar equation factor out of a selected-field GCD when
/// the original arithmetic did not decide. Every coefficient ratio must have
/// an exact rational proof; a declined projection leaves the original outcome.
/// Missing normalization storage stops the local count before retry.
fn rational_projective_fiber_equation(
    polynomial: &BivariatePolynomial,
) -> Result<Option<Cow<'_, BivariatePolynomial>>, LocalFieldError> {
    if polynomial
        .coefficients
        .iter()
        .flatten()
        .all(|coefficient| coefficient.exact_rational_ref().is_some())
    {
        return Ok(Some(Cow::Borrowed(polynomial)));
    }
    let Some((mut normalized, _)) =
        crate::curve_resultant::normalize_bivariate_projective_scale(polynomial)?
    else {
        return Ok(None);
    };
    for coefficient in normalized.coefficients.iter_mut().flatten() {
        let Some(value) = coefficient.exact_rational_normal_form() else {
            return Ok(None);
        };
        *coefficient = value.into();
    }
    Ok(Some(Cow::Owned(normalized)))
}

/// Count on the selected sheet first. Retry an undecided GCD only when exact constant-scale
/// normalization yields a different rational equation pair with the same fiber roots.
fn count_common_fiber_roots(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    fiber_lower: &Real,
    fiber_upper: &Real,
    endpoints: FiberIntervalEndpoints,
    field: &mut LocalAlgebraicField,
) -> Result<LocalRootCountOutcome, LocalFieldError> {
    let outcome = count_common_fiber_roots_once(
        first,
        second,
        retained_parameter,
        fiber_lower,
        fiber_upper,
        endpoints,
        field,
    );
    if !matches!(outcome, Err(LocalFieldError::Undecided)) {
        return outcome;
    }
    check_work()?;
    let (Some(first), Some(second)) = (
        rational_projective_fiber_equation(first)?,
        rational_projective_fiber_equation(second)?,
    ) else {
        return outcome;
    };
    if matches!(&first, Cow::Borrowed(_)) && matches!(&second, Cow::Borrowed(_)) {
        return outcome;
    }
    // Projective normalization proves its scalar divisor nonzero under STRICT.
    // It is independent of both parameters, so it preserves common roots and
    // multiplicities on this same selected sheet, including degree drops.
    count_common_fiber_roots_once(
        &first,
        &second,
        retained_parameter,
        fiber_lower,
        fiber_upper,
        endpoints,
        field,
    )
}

/// Specialize both equations, handle vanishing fibers and count the roots of their common divisor with the supplied endpoint rule.
fn count_common_fiber_roots_once(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    fiber_lower: &Real,
    fiber_upper: &Real,
    endpoints: FiberIntervalEndpoints,
    field: &mut LocalAlgebraicField,
) -> Result<LocalRootCountOutcome, LocalFieldError> {
    let first = local_fiber_polynomial(first, retained_parameter, field)?;
    let second = local_fiber_polynomial(second, retained_parameter, field)?;
    let first_is_zero = local_polynomial_is_zero(&first, field)?;
    let second_is_zero = local_polynomial_is_zero(&second, field)?;
    match (first_is_zero, second_is_zero) {
        (true, true) => return Ok(LocalRootCountOutcome::IdenticallyZeroFiber),
        (true, false) => {
            return count_local_polynomial_roots(
                second,
                fiber_lower,
                fiber_upper,
                endpoints,
                field,
            );
        }
        (false, true) => {
            return count_local_polynomial_roots(first, fiber_lower, fiber_upper, endpoints, field);
        }
        (false, false) => {}
    }
    if first.len() == 1 || second.len() == 1 {
        return Ok(LocalRootCountOutcome::Counted {
            count: 0,
            sequence_length: 1,
        });
    }
    // A constant modular GCD of the resultant and the entire defining
    // polynomial excludes a common root on every conjugate sheet.
    if first.iter().chain(&second).all(|c| c.denominator.is_none())
        && crate::modular_gcd::algebraic_extension_polynomials_certainly_coprime(
            first.iter().map(|c| c.numerator.as_slice()),
            second.iter().map(|c| c.numerator.as_slice()),
            &field.root.polynomial_coefficients,
        )?
    {
        return Ok(LocalRootCountOutcome::Counted {
            count: 0,
            sequence_length: 1,
        });
    }
    check_work()?;
    let gcd = local_polynomial_greatest_common_divisor(first, second, field)?;
    count_local_polynomial_roots(gcd, fiber_lower, fiber_upper, endpoints, field)
}

/// Count distinct roots of the specialized polynomial. Evaluate a closed point directly and deflate owned endpoint roots before counting the interior.
pub(super) fn count_local_polynomial_roots(
    mut first: Vec<LocalFieldElement>,
    fiber_lower: &Real,
    fiber_upper: &Real,
    endpoints: FiberIntervalEndpoints,
    field: &mut LocalAlgebraicField,
) -> Result<LocalRootCountOutcome, LocalFieldError> {
    if local_polynomial_is_zero(&first, field)? {
        return Ok(LocalRootCountOutcome::IdenticallyZeroFiber);
    }
    if endpoints == FiberIntervalEndpoints::Singleton {
        let sign = local_polynomial_sign_at(&first, fiber_lower, field)?;
        return Ok(LocalRootCountOutcome::Counted {
            count: usize::from(sign == Ordering::Equal),
            sequence_length: 0,
        });
    }
    if first.len() == 1 {
        return Ok(LocalRootCountOutcome::Counted {
            count: 0,
            sequence_length: 1,
        });
    }

    let mut endpoint_root_count = 0_usize;
    if endpoints == FiberIntervalEndpoints::IncludeRoots {
        let (deflated, had_root) = deflate_local_polynomial_at_point(first, fiber_lower, field)?;
        first = deflated;
        endpoint_root_count += usize::from(had_root);
        let (deflated, had_root) = deflate_local_polynomial_at_point(first, fiber_upper, field)?;
        first = deflated;
        endpoint_root_count += usize::from(had_root);
        if first.len() == 1 {
            return Ok(LocalRootCountOutcome::Counted {
                count: endpoint_root_count,
                sequence_length: 1,
            });
        }
    }

    let sequence = local_sturm_sequence(first, field)?;
    if endpoints == FiberIntervalEndpoints::RejectRoots {
        return count_local_sturm_sequence_roots(&sequence, fiber_lower, fiber_upper, field);
    }
    let sequence_length = sequence.len();
    let lower_variations = local_sign_variations(&sequence, fiber_lower, field)?;
    let upper_variations = local_sign_variations(&sequence, fiber_upper, field)?;
    let count = lower_variations
        .checked_sub(upper_variations)
        .and_then(|count| count.checked_add(endpoint_root_count))
        .ok_or(LocalFieldError::Undecided)?;
    Ok(LocalRootCountOutcome::Counted {
        count,
        sequence_length,
    })
}

/// Classify constant fibers once, or prepare a shared Sturm chain for independent open-interval queries.
fn prepare_local_open_interval_root_count(
    first: Vec<LocalFieldElement>,
    field: &mut LocalAlgebraicField,
) -> Result<LocalOpenIntervalRootCount, LocalFieldError> {
    if local_polynomial_is_zero(&first, field)? {
        return Ok(LocalOpenIntervalRootCount::IdenticallyZeroFiber);
    }
    if first.len() == 1 {
        return Ok(LocalOpenIntervalRootCount::Constant);
    }
    Ok(LocalOpenIntervalRootCount::Sturm(local_sturm_sequence(
        first, field,
    )?))
}

/// Subtract endpoint variations, declining a count if either endpoint is a root.
fn count_local_sturm_sequence_roots(
    sequence: &[Vec<LocalFieldElement>],
    fiber_lower: &Real,
    fiber_upper: &Real,
    field: &mut LocalAlgebraicField,
) -> Result<LocalRootCountOutcome, LocalFieldError> {
    let sequence_length = sequence.len();
    let Some(lower_variations) = local_sturm_boundary_variations(sequence, fiber_lower, field)?
    else {
        return Ok(LocalRootCountOutcome::EndpointRoot { sequence_length });
    };
    let Some(upper_variations) = local_sturm_boundary_variations(sequence, fiber_upper, field)?
    else {
        return Ok(LocalRootCountOutcome::EndpointRoot { sequence_length });
    };
    let count = lower_variations
        .checked_sub(upper_variations)
        .ok_or(LocalFieldError::Undecided)?;
    Ok(LocalRootCountOutcome::Counted {
        count,
        sequence_length,
    })
}

/// Remember both nonroot variation counts and proved endpoint roots.
/// A cache miss reserves its slot before evaluating the sign sequence.
/// On failure existing entries survive and this endpoint remains absent.
fn cached_local_sturm_boundary_variations<'a>(
    cache: &mut Vec<(&'a Real, Option<usize>)>,
    sequence: &[Vec<LocalFieldElement>],
    parameter: &'a Real,
    field: &mut LocalAlgebraicField,
) -> Result<Option<usize>, LocalFieldError> {
    if let Some((_, variations)) = cache
        .iter()
        .find(|(cached_parameter, _)| *cached_parameter == parameter)
    {
        return Ok(*variations);
    }
    cache.try_reserve(1)?;
    check_work()?;
    let variations = local_sturm_boundary_variations(sequence, parameter, field)?;
    cache.push((parameter, variations));
    Ok(variations)
}

/// Record the cause and completed work of a failed count, with no numeric root count.
fn fiber_root_count_error_report(
    error: LocalFieldError,
    sturm_sequence_length: usize,
    retained_refinement_steps: usize,
    certainty: Certainty,
) -> AlgebraicFiberRootCountReport {
    // A predicate may have deferred because its enclosing scope stopped.
    let error = match error {
        LocalFieldError::Undecided if check_work().is_err() => LocalFieldError::BudgetExhausted,
        other => other,
    };
    let (status, message) = match error {
        LocalFieldError::StorageUnavailable => (
            AlgebraicFiberRootCountStatus::StorageUnavailable,
            "could not reserve storage for fiber root counting",
        ),
        LocalFieldError::BudgetExhausted => (
            AlgebraicFiberRootCountStatus::BudgetExhausted,
            "the enclosing work budget denied the operation",
        ),
        LocalFieldError::InvalidEvidence => (
            AlgebraicFiberRootCountStatus::InvalidEvidence,
            "the retained algebraic-root evidence is invalid",
        ),
        LocalFieldError::InvalidInterval => (
            AlgebraicFiberRootCountStatus::InvalidInterval,
            "the fiber bounds are reversed or the open interval has zero width",
        ),
        LocalFieldError::UnsupportedCoefficient => (
            AlgebraicFiberRootCountStatus::UnsupportedCoefficient,
            "a specialized coefficient could not be represented in the selected field",
        ),
        LocalFieldError::DivisionByZero => (
            AlgebraicFiberRootCountStatus::Undecided,
            "a local-field Sturm divisor vanished at the retained root",
        ),
        LocalFieldError::Undecided => (
            AlgebraicFiberRootCountStatus::Undecided,
            "exact local-field arithmetic or coefficient signing did not complete",
        ),
    };
    fiber_root_count_report(
        status,
        None,
        sturm_sequence_length,
        retained_refinement_steps,
        certainty,
        Some(message),
    )
}

/// Assemble the root count, status, work counters and weakest consumed certainty for one query.
fn fiber_root_count_report(
    status: AlgebraicFiberRootCountStatus,
    distinct_root_count: Option<usize>,
    sturm_sequence_length: usize,
    retained_refinement_steps: usize,
    certainty: Certainty,
    message: Option<&'static str>,
) -> AlgebraicFiberRootCountReport {
    AlgebraicFiberRootCountReport {
        status,
        distinct_root_count,
        sturm_sequence_length,
        retained_refinement_steps,
        certainty,
        message,
    }
}

#[cfg(test)]
mod tests;
