//! Projection of dense selected-tuple polynomials onto their last axis
//! and isolation of the resulting candidate parameters.

use super::*;

#[cfg(test)]
mod budget_tests;

/// Extract a coefficient on the output axis. A scalar has no such
/// axis. With a valid axis even a power above the degree has an exact
/// zero grid, so an absent row can only mean refused storage.
pub(super) fn selected_dense_coefficient(
    polynomial: &DenseTensorPolynomial,
    power: usize,
) -> Classification<DenseTensorPolynomial> {
    crate::policy::classify_with_work(|| {
        if polynomial.dimensions().is_empty() {
            return Classification::Uncertain(UncertaintyReason::Unsupported);
        }
        match dense_last_axis_coefficient(polynomial, power) {
            Some(row) => Classification::Decided(row),
            None => Classification::Uncertain(UncertaintyReason::StorageUnavailable),
        }
    })
}

/// Remove the reserved output axis from each temporary tensor before
/// admitting a common field. Dependence or an unresolved sign declines
/// this construction. Resource failures stop it. Discard the entire batch
/// on either outcome, since earlier tensors may already have lost the axis.
pub(super) fn remove_independent_output_axes<'a>(
    polynomials: impl IntoIterator<Item = &'a mut DenseTensorPolynomial>,
    axis: usize,
) -> Classification<Option<()>> {
    for polynomial in polynomials {
        let removed = polynomial
            .remove_independent_axis(axis, hypersolve::PredicatePolicy::MAX_REFINEMENT_PRECISION);
        if decided!(crate::policy::optional_predicate(removed)) != Some(true) {
            return Classification::Decided(None);
        }
    }
    Classification::Decided(Some(()))
}

/// Reduce each selected source modulo its defining polynomial. Drop an
/// axis proved independent or take its norm. The final univariate can
/// include conjugate candidates and still needs incidence checks.
/// A refused input copy, reduction or resultant row stops projection
/// before another axis or proof. The input and selections remain available
/// for retry. The caller supplies replayed source equations.
/// Refusal while removing an independent axis stops before the norm
/// can add conjugate multiplicity or consume another promotion.
pub(super) fn selected_dense_last_axis_projection(
    polynomial: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
) -> CurveResult<Classification<DenseTensorPolynomial>> {
    if polynomial.dimensions().len() != sources.len() + 1 {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    }
    decided!(crate::policy::decided_after_work(()), Ok);
    let Some(mut projection) = hypersolve::tensor_support::try_clone_dense_tensor(polynomial)
    else {
        return Ok(Classification::Uncertain(
            UncertaintyReason::StorageUnavailable,
        ));
    };
    for (source_index, source) in sources.iter().enumerate() {
        decided!(
            projection.reduce_axis_in_place(
                0,
                &source.polynomial_coefficients,
                hypersolve::PredicatePolicy::STRICT,
            ),
            Ok
        );
        projection = projection.compact_coefficients();
        // Quotient-ring reduction preserves the constraint's nominal axis
        // width even when every positive-power coefficient cancels. Certify
        // and remove such an axis before constructing a resultant; recursive
        // curve fields frequently retain several selected roots that the
        // final sparse incidence no longer uses.
        let removed = projection
            .remove_independent_axis(0, hypersolve::PredicatePolicy::MAX_REFINEMENT_PRECISION);
        if decided!(crate::policy::optional_predicate(removed), Ok) == Some(true) {
            continue;
        }
        if projection.dimensions()[0] == 1 {
            return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
        }
        let report = hypersolve::resultant_tensor_polynomial_univariate_constraint(
            &projection,
            &source.polynomial_coefficients,
            0,
            hypersolve::PredicatePolicy::MAX_REFINEMENT_PRECISION,
        );
        projection = match report.status {
            hypersolve::TensorConstraintResultantStatus::BudgetExhausted => {
                return Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted,
                ));
            }
            hypersolve::TensorConstraintResultantStatus::Constructed => report
                .resultant
                .expect("a constructed tensor projection retains its polynomial"),
            hypersolve::TensorConstraintResultantStatus::UndecidedCoefficient => {
                return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
            }
            hypersolve::TensorConstraintResultantStatus::AllocationFailed => {
                return Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable,
                ));
            }
            hypersolve::TensorConstraintResultantStatus::InvalidAxis
            | hypersolve::TensorConstraintResultantStatus::InvalidConstraint
            | hypersolve::TensorConstraintResultantStatus::DimensionOverflow
            | hypersolve::TensorConstraintResultantStatus::ResultantError
            | hypersolve::TensorConstraintResultantStatus::InterpolationDivisionFailed => {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            }
        };
        for (axis, retained_source) in sources[source_index + 1..].iter().enumerate() {
            decided!(
                projection.reduce_axis_in_place(
                    axis,
                    &retained_source.polynomial_coefficients,
                    hypersolve::PredicatePolicy::STRICT,
                ),
                Ok
            );
        }
    }
    if projection.dimensions().len() != 1 {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    }
    Ok(Classification::Decided(projection))
}

/// Product of selected source isolators and a target isolator used for
/// a strict incidence or exclusion proof. Each axis selects one root
/// of its defining polynomial. The intervals can have positive width.
#[derive(Clone, Debug)]
pub(super) struct BezierDenseSelectedCandidateBox2 {
    /// Refined source isolators in tensor-axis order.
    pub(super) sources: Vec<AlgebraicRootRepresentation>,
    /// Selected target and its current isolating interval.
    pub(super) candidate: AlgebraicRootRepresentation,
}

/// A strict interval proof about the tensor on a product of isolators.
#[derive(Clone, Debug)]
pub(super) enum BezierDenseCandidateBoxIncidence2 {
    /// The tensor vanishes somewhere in the box at the selected sources.
    /// To identify that zero with the candidate, the caller must know
    /// every possible target zero in the box is a root of the candidate’s
    /// isolating polynomial.
    Root(
        /// Box containing a simultaneous zero.
        BezierDenseSelectedCandidateBox2,
    ),
    /// The projected root fails the original equation at this selection.
    Disjoint(
        /// Box certifying exclusion.
        BezierDenseSelectedCandidateBox2,
    ),
}

/// Test an algebraic target against the original tensor. Opposite
/// strict signs on both faces of each source equation and on the
/// tensor’s target faces give a common zero by Poincaré–Miranda.
/// A signed enclosure can decide the box directly. Equal nonzero
/// target face signs and a strictly signed target derivative exclude
/// a zero by monotonicity.
///
/// The system projection enumerates all target zeros. A candidate
/// isolating one of those roots therefore identifies a common zero
/// in its box. For a different component, only exclusion transfers
/// unconditionally. A crossing can occur elsewhere in the interval.
///
/// Refine the sources `source_lead` steps ahead of a fixed schedule
/// through at most `min(maximum_steps, 512)` target steps. A decided
/// absence means inapplicable input, stalled refinement or insufficient
/// evidence. Carry refused derivative or face rows and source parameter
/// failures through the classification before another proof is attempted.
pub(super) fn projected_selected_dense_candidate_box_incidence(
    polynomial: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    candidate: &BezierParameter2,
    maximum_steps: usize,
    source_lead: usize,
) -> Classification<Option<BezierDenseCandidateBoxIncidence2>> {
    use crate::policy::{decided_after_work, optional_coordinate_proof};
    decided!(decided_after_work(()));
    if polynomial.dimensions().len() != sources.len() + 1 {
        return Classification::Decided(None);
    }
    let BezierParameter2::Algebraic(_) = candidate else {
        return Classification::Decided(None);
    };
    let Some(derivative) = dense_last_axis_derivative(polynomial) else {
        return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
    };
    let strict = &CurveContext::STRICT;
    let mut source_parameters = Vec::new();
    if source_parameters.try_reserve_exact(sources.len()).is_err() {
        return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
    }
    for source in sources {
        let Some(parameter) = decided!(optional_coordinate_proof(
            BezierParameter2::from_algebraic_root_representation_unbounded(source, strict)
        )) else {
            return Classification::Decided(None);
        };
        source_parameters.push(parameter);
    }
    let mut source_refinements = decided!(crate::storage::workspace(sources.len()));
    source_refinements.extend(
        source_parameters
            .iter()
            .map(|source| BezierParameterRefinement2::new(source, strict)),
    );
    let mut candidate_refinement = BezierParameterRefinement2::new(candidate, strict);
    let mut source_defining = decided!(crate::storage::workspace(sources.len()));
    for source in sources {
        let row = decided!(crate::storage::copy(&source.polynomial_coefficients));
        source_defining.push(decided!(square_free_projection(row)));
    }
    let defining_face_signs = |root: &AlgebraicRootRepresentation, coefficients: &[Real]| {
        if root.interval.lower == root.interval.upper {
            return None;
        }
        let lower = real_sign(
            &Real::eval_poly(coefficients, &root.interval.lower),
            &CurveContext::STRICT,
        )?;
        let upper = real_sign(
            &Real::eval_poly(coefficients, &root.interval.upper),
            &CurveContext::STRICT,
        )?;
        matches!(
            (lower, upper),
            (RealSign::Negative, RealSign::Positive) | (RealSign::Positive, RealSign::Negative)
        )
        .then_some((lower, upper))
    };

    let mut previous = None;
    for target_steps in [0_usize, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
        if target_steps > maximum_steps {
            break;
        }
        let source_steps = target_steps.saturating_add(source_lead);
        let mut refined_sources = decided!(crate::storage::workspace(sources.len()));
        refined_sources.extend(
            source_refinements
                .iter_mut()
                .map(|source| bezier_parameter_root_representation(source.refine_to(source_steps))),
        );
        let refined_candidate =
            bezier_parameter_root_representation(candidate_refinement.refine_to(target_steps));
        if previous
            .as_ref()
            .is_some_and(|(old_sources, old_candidate)| {
                old_sources == &refined_sources && old_candidate == &refined_candidate
            })
        {
            break;
        }
        previous = Some((refined_sources.clone(), refined_candidate.clone()));
        let source_defining_ok = !refined_sources
            .iter()
            .zip(&source_defining)
            .zip(sources)
            .any(|((source, defining), original)| {
                let row = defining
                    .as_deref()
                    .unwrap_or(&original.polynomial_coefficients);
                defining_face_signs(source, row).is_none()
            });
        decided!(decided_after_work(()));
        let Some(lower) = dense_specialize_last_axis(polynomial, &refined_candidate.interval.lower)
        else {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        };
        let Some(upper) = dense_specialize_last_axis(polynomial, &refined_candidate.interval.upper)
        else {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        };
        let coefficient_bits = source_steps.max(64).min(i32::MAX as usize) as i32;
        let face_sign = |face: &DenseTensorPolynomial| {
            dense_tensor_interval_with_coefficient_precision(
                face,
                &refined_sources,
                Some(-coefficient_bits),
            )
            .as_ref()
            .and_then(dense_strict_interval_sign)
        };
        let face_signs = (face_sign(&lower), face_sign(&upper));
        if matches!(
            face_signs,
            (Some(RealSign::Negative), Some(RealSign::Positive))
                | (Some(RealSign::Positive), Some(RealSign::Negative))
        ) && source_defining_ok
        {
            return decided_after_work(Some(BezierDenseCandidateBoxIncidence2::Root(
                BezierDenseSelectedCandidateBox2 {
                    sources: refined_sources,
                    candidate: refined_candidate,
                },
            )));
        }
        let mut selected = refined_sources.clone();
        selected.push(refined_candidate.clone());
        let selected_sign = dense_polynomial_value_interval_with_coefficient_precision(
            polynomial,
            &selected,
            -coefficient_bits,
        )
        .as_ref()
        .and_then(dense_strict_interval_sign);
        if let Some(sign) = selected_sign {
            let certificate = BezierDenseSelectedCandidateBox2 {
                sources: refined_sources,
                candidate: refined_candidate,
            };
            return decided_after_work(Some(if sign == RealSign::Zero {
                BezierDenseCandidateBoxIncidence2::Root(certificate)
            } else {
                BezierDenseCandidateBoxIncidence2::Disjoint(certificate)
            }));
        }
        if matches!(
            face_signs,
            (Some(RealSign::Negative), Some(RealSign::Negative))
                | (Some(RealSign::Positive), Some(RealSign::Positive))
        ) && dense_polynomial_value_interval_with_coefficient_precision(
            &derivative,
            &selected,
            -coefficient_bits,
        )
        .as_ref()
        .and_then(dense_strict_interval_sign)
        .is_some_and(|sign| sign != RealSign::Zero)
        {
            return decided_after_work(Some(BezierDenseCandidateBoxIncidence2::Disjoint(
                BezierDenseSelectedCandidateBox2 {
                    sources: refined_sources,
                    candidate: refined_candidate,
                },
            )));
        }
    }
    decided_after_work(None)
}

/// Reusable outcome of eliminating the source axes before choosing a target domain.
#[derive(Debug)]
pub(super) enum BezierSelectedDenseLastAxisUnivariate2 {
    /// The selected fiber vanishes for every value of the target parameter.
    IdenticallyZero,
    /// The selected fiber is a nonzero constant.
    Empty,
    /// Isolate the projected roots and check them against the original selected tuple.
    Polynomial {
        /// Eliminant that may include roots from other source selections.
        polynomial: BezierParameterPolynomial,
        /// Whether strict square-free reduction succeeded, enabling specialized isolation.
        square_free: bool,
    },
}

/// Share the eliminant for one represented center and parallel across target subranges.
#[derive(Debug)]
pub(super) struct BezierRepresentedCenterParallelSchedule2 {
    /// Projection before domain restriction or angular and normal-sheet tests.
    pub(super) univariate: BezierSelectedDenseLastAxisUnivariate2,
    /// First decided isolation on the canonical unit range. Other domains isolate separately.
    pub(super) unit_interval: OnceLock<BezierAlgebraicFiberProjection2>,
}

/// Reuse the projection's ascending row. Collapse an exact rational
/// normal form where available and keep every other scalar unchanged.
fn projected_power_coefficients(projection: DenseTensorPolynomial) -> Vec<Real> {
    let (_, mut coefficients) = projection.into_parts();
    for coefficient in &mut coefficients {
        if let Some(value) = coefficient.exact_rational_normal_form() {
            *coefficient = Real::new(value);
        }
    }
    coefficients
}

/// Try to remove multiplicities before checking projected isolators.
/// Only an inconclusive proof permits reuse of the original equation.
fn square_free_projection(coefficients: Vec<Real>) -> Classification<Option<Vec<Real>>> {
    crate::policy::optional_predicate(crate::bezier_parameter::sturm_evidence(
        hypersolve::root_isolation::square_free_for_proof(
            coefficients,
            hypersolve::PredicatePolicy::STRICT,
        ),
    ))
}

/// Eliminates every already-selected source axis into one reusable exact
/// univariate authority. Isolation domains must not repeat this projection or
/// its potentially expensive square-free normalization. Checked storage
/// failure in the tagged norm stops projection before any fallback.
/// When the eliminant vanishes, replay the selected coefficients to
/// distinguish a whole fiber, a nonzero constant and a component from
/// another conjugate. An inconclusive square-free proof leaves the
/// full polynomial for general isolation. A refused copy or proof
/// row stops the operation.
pub(super) fn selected_dense_last_axis_univariate(
    polynomial: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    policy: &CurveContext,
) -> CurveResult<Classification<BezierSelectedDenseLastAxisUnivariate2>> {
    let projection = decided!(
        selected_dense_last_axis_projection(polynomial, sources)?,
        Ok
    );
    let mut coefficients = projected_power_coefficients(projection);
    let exact_rational_zero = coefficients.iter().try_fold(true, |zero, coefficient| {
        coefficient
            .exact_rational_ref()
            .map(|q| zero && q.is_zero())
    });
    let structural_zero = if let Some(zero) = exact_rational_zero {
        Classification::Decided(zero)
    } else {
        polynomial_coefficients_are_identically_zero(&coefficients, policy)
    };
    match structural_zero {
        Classification::Decided(true) => {
            match selected_dense_last_axis_active_degree(polynomial, sources, policy)? {
                Classification::Decided(None) => {
                    return Ok(Classification::Decided(
                        BezierSelectedDenseLastAxisUnivariate2::IdenticallyZero,
                    ));
                }
                Classification::Decided(Some(0)) => {
                    return Ok(Classification::Decided(
                        BezierSelectedDenseLastAxisUnivariate2::Empty,
                    ));
                }
                Classification::Decided(Some(_)) => {
                    // A foreign conjugate tuple owns a target-wide component,
                    // but the authored selected tuple has a finite nonzero
                    // fiber. Tagging every source tuple turns those complete
                    // components into retained-axis content; Hypersolve
                    // saturates that content exactly before projecting the
                    // target. This is the single rank-independent completion
                    // path for every dense selected system.
                    #[cfg(test)]
                    if std::env::var_os("HYPERCURVE_DEBUG_CHORD_PAIR_SIDES").is_some() {
                        eprintln!(
                            "tagged tensor projection begin dimensions={:?} sources={}",
                            polynomial.dimensions(),
                            sources.len()
                        );
                    }
                    let tagged = policy.strict_predicate_pass(|| {
                        project_selected_tensor_fiber_via_tagged_norm(polynomial, sources)
                    });
                    #[cfg(test)]
                    if std::env::var_os("HYPERCURVE_DEBUG_CHORD_PAIR_SIDES").is_some() {
                        eprintln!("tagged tensor projection end status={:?}", tagged.status);
                    }
                    match tagged.status {
                        AlgebraicFiberProjectionStatus::StorageUnavailable => {
                            return Ok(Classification::Uncertain(
                                UncertaintyReason::StorageUnavailable,
                            ));
                        }
                        AlgebraicFiberProjectionStatus::BudgetExhausted => {
                            return Ok(Classification::Uncertain(
                                UncertaintyReason::BudgetExhausted,
                            ));
                        }
                        AlgebraicFiberProjectionStatus::Constructed => {
                            coefficients = tagged.coefficients;
                            #[cfg(feature = "dispatch-trace")]
                            hyperreal::dispatch_trace::record(
                                "hypercurve",
                                "selected-dense-degenerate",
                                "tagged-norm-selected-fiber",
                            );
                        }
                        AlgebraicFiberProjectionStatus::InvalidEvidence => {
                            return Err(CurveError::InvalidBezierAlgebraicParameter);
                        }
                        AlgebraicFiberProjectionStatus::DegreeLimitExceeded { .. }
                        | AlgebraicFiberProjectionStatus::UnsupportedCoefficient
                        | AlgebraicFiberProjectionStatus::Undecided => {
                            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                        }
                    }
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        Classification::Decided(false) => {}
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    }
    let row = decided!(crate::storage::copy(&coefficients), Ok);
    let (coefficients, square_free) = match decided!(square_free_projection(row), Ok) {
        Some(coefficients) => (coefficients, true),
        None => (coefficients, false),
    };
    let polynomial = decided!(
        BezierParameterPolynomial::try_new_power_basis_with_policy(coefficients, policy)?,
        Ok
    );
    Ok(Classification::Decided(
        BezierSelectedDenseLastAxisUnivariate2::Polynomial {
            polynomial,
            square_free,
        },
    ))
}

/// Enumerate candidates in a finite range, on an incident ray or
/// on the affine line. Square-free unit charts can use subdivision.
/// For a bounded ray, exclude the barrier and all roots beyond it.
/// Preserve a whole fiber as a distinct outcome.
pub(super) fn isolate_selected_dense_last_axis_univariate(
    univariate: &BezierSelectedDenseLastAxisUnivariate2,
    domain: SelectedThirdAxisDomain2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
    let BezierSelectedDenseLastAxisUnivariate2::Polynomial {
        polynomial,
        square_free,
    } = univariate
    else {
        return Ok(Classification::Decided(match univariate {
            BezierSelectedDenseLastAxisUnivariate2::IdenticallyZero => {
                BezierAlgebraicFiberProjection2::IdenticallyZero
            }
            BezierSelectedDenseLastAxisUnivariate2::Empty => {
                BezierAlgebraicFiberProjection2::Parameters(Vec::new())
            }
            BezierSelectedDenseLastAxisUnivariate2::Polynomial { .. } => unreachable!(),
        }));
    };
    let isolated = match (*square_free, domain) {
        (true, SelectedThirdAxisDomain2::Finite(range))
            if range == &CurveParameterRange2::unit() =>
        {
            polynomial.isolate_square_free_unit_interval_roots(policy)?
        }
        (
            true,
            SelectedThirdAxisDomain2::IncidentRay {
                anchor,
                direction,
                barrier,
            },
        ) => {
            let parameters = decided!(
                polynomial.isolate_square_free_incident_ray_roots(anchor, direction, policy)?,
                Ok
            );
            retain_parameters_before_incident_barrier(parameters, barrier, direction, policy)?
        }
        (true, SelectedThirdAxisDomain2::Finite(range)) => {
            match square_free_rational_unit_subrange_roots(polynomial, range, policy)? {
                Some(isolated) => isolated,
                None => domain.isolate(polynomial, policy)?,
            }
        }
        _ => domain.isolate(polynomial, policy)?,
    };
    Ok(isolated.map(BezierAlgebraicFiberProjection2::Parameters))
}

/// Isolates a square-free rational fiber on a unit-contained subrange.
///
/// Use Bernstein–Descartes subdivision on `[0, 1]` in the original
/// chart, then test each isolated root against the exact range endpoints.
/// Decline with `None` unless the coefficients and both outward bounds
/// are stored rationals and the envelope is certified inside the unit
/// interval. Resource refusal stops the shortcut even before isolation.
/// Compact the isolated row in place in increasing parameter order.
/// Undecided membership never publishes a prefix.
fn square_free_rational_unit_subrange_roots(
    polynomial: &BezierParameterPolynomial,
    range: &CurveParameterRange2,
    policy: &CurveContext,
) -> CurveResult<Option<Classification<Vec<BezierParameter2>>>> {
    if polynomial
        .coefficients()
        .iter()
        .any(|coefficient| coefficient.exact_rational_ref().is_none())
    {
        return Ok(None);
    }
    let domain = CurveParameterDomain2::new(range, None);
    let [outer_lower, outer_upper] =
        match crate::policy::optional_predicate(domain.finite_envelope(policy)?) {
            Classification::Decided(Some((_, bounds))) => bounds,
            Classification::Decided(None) => return Ok(None),
            Classification::Uncertain(reason) => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
        };
    use std::cmp::Ordering::{Equal, Greater, Less};
    if !matches!(
        compare_reals(outer_lower, &Real::zero(), policy),
        Some(Greater | Equal)
    ) || !matches!(
        compare_reals(outer_upper, &Real::one(), policy),
        Some(Less | Equal)
    ) || outer_lower.exact_rational_ref().is_none()
        || outer_upper.exact_rational_ref().is_none()
    {
        return Ok(None);
    }
    let mut roots = match polynomial.isolate_square_free_unit_interval_roots(policy)? {
        Classification::Decided(roots) => roots,
        Classification::Uncertain(reason) => {
            return Ok(Some(Classification::Uncertain(reason)));
        }
    };
    let mut retained = 0;
    for index in 0..roots.len() {
        match domain.contains_finite_parameter(&roots[index].clone().into(), policy)? {
            Classification::Decided(true) => {
                roots.swap(index, retained);
                retained += 1;
            }
            Classification::Decided(false) => {}
            Classification::Uncertain(reason) => {
                return Ok(Some(Classification::Uncertain(reason)));
            }
        }
    }
    roots.truncate(retained);
    Ok(Some(crate::policy::decided_after_work(roots)))
}

/// Eliminates every already-selected source axis and isolates all candidates
/// on the final curve-parameter axis.
///
/// The resultant is only an enumerator. Sequential elimination can include
/// conjugate tuples or degree-drop factors, so callers must replay the
/// original tensor at every returned parameter before admitting topology.
pub(super) fn selected_dense_last_axis_parameters(
    polynomial: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    domain: SelectedThirdAxisDomain2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
    let univariate = decided!(
        selected_dense_last_axis_univariate(polynomial, sources, policy)?,
        Ok
    );
    isolate_selected_dense_last_axis_univariate(&univariate, domain, policy)
}

/// Projects one selected dense fiber once, then isolates its finite span and
/// optional incident ray from that same exact univariate authority.
pub(super) fn selected_dense_last_axis_parameters_with_incident_domain(
    polynomial: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    domain: CurveParameterDomain2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
    let univariate = decided!(
        selected_dense_last_axis_univariate(polynomial, sources, policy)?,
        Ok
    );
    selected_dense_last_axis_univariate_parameters_with_incident_domain(&univariate, domain, policy)
}

/// Isolate the finite roots and any incident extension, charging
/// qualified selected boundaries before strict clipping.
pub(super) fn selected_dense_last_axis_univariate_parameters_with_incident_domain(
    univariate: &BezierSelectedDenseLastAxisUnivariate2,
    domain: CurveParameterDomain2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
    selected_fiber::with_admitted_fibers(domain.finite, None, policy, || {
        selected_axis_parameters_in_domain(domain, policy, |domain| {
            isolate_selected_dense_last_axis_univariate(univariate, domain, policy)
        })
    })
}

/// Returns the exact degree of a dense target polynomial after fixing every
/// selected source root. `Decided(None)` means the complete selected fiber
/// is zero. An unavailable coefficient stops the scan before a lower power
/// can be mistaken for the leading term.
///
/// Sequential resultants can vanish because a different conjugate source
/// tuple owns a target-wide component. This local coefficient replay does not
/// isolate positive-degree roots, but it can prove the important constant
/// nonzero case immediately and without admitting a conjugate component.
pub(super) fn selected_dense_last_axis_active_degree(
    polynomial: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    policy: &CurveContext,
) -> CurveResult<Classification<Option<usize>>> {
    if polynomial.dimensions().len() != sources.len() + 1 {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    }
    let target_count = *polynomial
        .dimensions()
        .last()
        .expect("a selected dense polynomial has a target axis");
    let strict = policy.strict_counterpart();
    for target_power in (0..target_count).rev() {
        let coefficient = decided!(selected_dense_coefficient(polynomial, target_power), Ok);
        let value = decided!(represented_dense_value_refined(&coefficient, sources), Ok);
        match represented_policy_sign(&value, &strict) {
            Classification::Decided(RealSign::Zero) => {}
            Classification::Decided(RealSign::Positive | RealSign::Negative) => {
                return Ok(Classification::Decided(Some(target_power)));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    Ok(Classification::Decided(None))
}

/// Substitute approximate source midpoints into a dense polynomial,
/// preserving the last axis and its stored high zeros. These numbers
/// can only propose intervals. Missing or nonfinite conversions decline
/// the guide, while denied source refinement or storage stops it.
fn guide_coefficients(
    polynomial: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
) -> Classification<Option<Vec<f64>>> {
    let dimensions = polynomial.dimensions();
    if dimensions.len() != sources.len() + 1 {
        return Classification::Decided(None);
    }
    let mut source_values = decided!(crate::storage::workspace(sources.len()));
    for source in sources {
        let refined = decided!(hypersolve::represented_root::refine_source_bounds(
            source, 64
        ));
        let (Some(lower), Some(upper)) = (
            refined.interval.lower.to_f64_lossy(),
            refined.interval.upper.to_f64_lossy(),
        ) else {
            return Classification::Decided(None);
        };
        source_values.push((lower + upper) * 0.5);
    }
    let target_count = dimensions[sources.len()];
    let mut result = decided!(crate::storage::workspace(target_count));
    result.resize(target_count, 0.0_f64);
    let mut exponents = decided!(crate::storage::workspace(sources.len()));
    exponents.resize(sources.len(), 0_usize);
    for (flat_index, coefficient) in polynomial.coefficients().iter().enumerate() {
        let mut remaining = flat_index / target_count;
        for axis in (0..sources.len()).rev() {
            exponents[axis] = remaining % dimensions[axis];
            remaining /= dimensions[axis];
        }
        let Some(mut value) = coefficient.to_f64_lossy() else {
            return Classification::Decided(None);
        };
        for (source, &exponent) in source_values.iter().zip(&exponents) {
            let Ok(power) = i32::try_from(exponent) else {
                return Classification::Decided(None);
            };
            value *= source.powi(power);
        }
        result[flat_index % target_count] += value;
    }
    crate::policy::decided_after_work(
        result
            .iter()
            .all(|value| value.is_finite())
            .then_some(result),
    )
}

/// Propose one or two finite parameters for the selected quadratic.
/// Scale-relative thresholds only choose guesses. A nonpositive speed
/// or a numerically degenerate equation can decline the shortcut.
/// Release the coefficient buffers before starting exact projection.
fn quadratic_guide_roots(
    rational: &DenseTensorPolynomial,
    radical: &DenseTensorPolynomial,
    radicand: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
) -> Classification<Option<Vec<f64>>> {
    let Some(rational) = decided!(guide_coefficients(rational, sources)) else {
        return crate::policy::decided_after_work(None);
    };
    let Some(radical) = decided!(guide_coefficients(radical, sources)) else {
        return crate::policy::decided_after_work(None);
    };
    let Some(radicand) = decided!(guide_coefficients(radicand, sources)) else {
        return crate::policy::decided_after_work(None);
    };
    let speed_squared = radicand[0];
    if speed_squared <= 0.0 {
        return crate::policy::decided_after_work(None);
    }
    let speed = speed_squared.sqrt();
    let coefficient_count = rational.len().max(radical.len());
    let mut coefficients = decided!(crate::storage::workspace(coefficient_count));
    coefficients.extend((0..coefficient_count).map(|index| {
        rational.get(index).copied().unwrap_or(0.0)
            + speed * radical.get(index).copied().unwrap_or(0.0)
    }));
    let mut roots = decided!(crate::storage::workspace(2));
    while coefficients.len() > 1
        && coefficients
            .last()
            .is_some_and(|coefficient| *coefficient == 0.0)
    {
        coefficients.pop();
    }
    let scale = coefficients
        .iter()
        .map(|coefficient| coefficient.abs())
        .fold(0.0_f64, f64::max);
    if !scale.is_finite() || scale <= 0.0 {
        return Classification::Decided(None);
    }
    let tolerance = scale * 1.0e-12;
    let c = coefficients.first().copied().unwrap_or(0.0);
    let b = coefficients.get(1).copied().unwrap_or(0.0);
    let a = coefficients.get(2).copied().unwrap_or(0.0);
    if a.abs() <= tolerance {
        if b.abs() <= tolerance {
            return Classification::Decided(None);
        }
        roots.push(-c / b);
    } else {
        let discriminant = b * b - 4.0 * a * c;
        let discriminant_tolerance = (b * b).abs().max((4.0 * a * c).abs()).max(1.0) * 1.0e-12;
        if discriminant.is_nan() || discriminant < -discriminant_tolerance {
            return Classification::Decided(None);
        }
        let square_root = discriminant.max(0.0).sqrt();
        roots.push((-b - square_root) / (2.0 * a));
        if square_root > discriminant_tolerance.sqrt() {
            roots.push((-b + square_root) / (2.0 * a));
        }
    }
    if !roots.iter().all(|root| root.is_finite()) {
        return crate::policy::decided_after_work(None);
    }
    roots.sort_by(f64::total_cmp);
    roots.dedup_by(|first, second| {
        (*first - *second).abs() <= 1.0e-11 * first.abs().max(second.abs()).max(1.0)
    });
    crate::policy::decided_after_work(Some(roots))
}

/// Uses a binary64 solve only to locate the at-most-two roots of one selected
/// quadratic `P + sqrt(Q) R` with target-independent positive Q.
/// The caller supplies those degree assumptions. Each proposed parameter
/// must isolate a simple root of the square-free projection inside a
/// rational interval disjoint from the other guides. A failed certificate
/// declines the shortcut unless work or storage was denied, in which
/// case the failure propagates. The caller must still check the original sheet
/// and the exact number of distinct roots before using this list.
pub(super) fn selected_dense_guided_quadratic_parameters(
    rational: &DenseTensorPolynomial,
    radical: &DenseTensorPolynomial,
    radicand: &DenseTensorPolynomial,
    projection: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
) -> CurveResult<Classification<Option<Vec<BezierParameter2>>>> {
    use crate::policy::{decided_after_work, optional_predicate};
    decided!(decided_after_work(()), Ok);
    let Some(roots) = decided!(
        quadratic_guide_roots(rational, radical, radicand, sources),
        Ok
    ) else {
        return Ok(decided_after_work(None));
    };
    let Some(univariate) = decided!(
        optional_predicate(selected_dense_last_axis_projection(projection, sources)?),
        Ok
    ) else {
        return Ok(decided_after_work(None));
    };
    let Some(coefficients) = decided!(
        square_free_projection(projected_power_coefficients(univariate)),
        Ok
    ) else {
        return Ok(decided_after_work(None));
    };
    /// Fractional bits of the grid used to propose root intervals.
    /// Exact projection signs, root counts and disjointness must
    /// certify the intervals before the caller checks the sheet.
    const GUIDE_BITS: u32 = 44;
    let denominator_integer = 1_i128 << GUIDE_BITS;
    let denominator = Real::from(denominator_integer);
    let mut parameters = decided!(crate::storage::workspace(roots.len()), Ok);
    for root in roots {
        let scaled = root * denominator_integer as f64;
        if !scaled.is_finite() || scaled.abs() > i128::MAX as f64 {
            return Ok(decided_after_work(None));
        }
        let center = scaled.round() as i128;
        let mut parameter = None;
        for radius in [
            4_i128, 16, 64, 256, 1_024, 4_096, 16_384, 65_536, 262_144, 1_048_576, 4_194_304,
        ] {
            let (Ok(lower), Ok(upper)) = (
                Real::from(center.saturating_sub(radius)) / &denominator,
                Real::from(center.saturating_add(radius)) / &denominator,
            ) else {
                continue;
            };
            let lower_sign = real_sign(
                &Real::eval_poly(&coefficients, &lower),
                &CurveContext::STRICT,
            );
            let upper_sign = real_sign(
                &Real::eval_poly(&coefficients, &upper),
                &CurveContext::STRICT,
            );
            if !matches!(
                (lower_sign, upper_sign),
                (Some(RealSign::Negative), Some(RealSign::Positive))
                    | (Some(RealSign::Positive), Some(RealSign::Negative))
            ) {
                continue;
            }
            let singleton = decided!(
                optional_predicate(crate::bezier_parameter::sturm_evidence(
                    hypersolve::root_isolation::prove_one_owned_root(
                        &coefficients,
                        &lower,
                        &upper,
                        hypersolve::PredicatePolicy::STRICT,
                        false,
                        false
                    )
                )),
                Ok
            );
            if singleton != Some(true) {
                continue;
            }
            let Some(interval) = decided!(
                optional_predicate(BezierParameterInterval::try_new_with_policy(
                    lower,
                    upper,
                    &CurveContext::STRICT,
                )?),
                Ok
            ) else {
                continue;
            };
            parameter = BezierAlgebraicParameter2::from_certified_simple_power_basis(
                decided!(crate::storage::copy(&coefficients), Ok),
                interval,
            )
            .map(BezierParameter2::Algebraic);
            if parameter.is_some() {
                break;
            }
        }
        let Some(parameter) = parameter else {
            return Ok(decided_after_work(None));
        };
        // Two distinct numeric guesses can converge to the same projected
        // root. Only disjoint, ordered isolators count as two witnesses.
        if let (Some(BezierParameter2::Algebraic(previous)), BezierParameter2::Algebraic(current)) =
            (parameters.last(), &parameter)
            && compare_reals(
                previous.interval().end(),
                current.interval().start(),
                &CurveContext::STRICT,
            ) != Some(std::cmp::Ordering::Less)
        {
            return Ok(decided_after_work(None));
        }
        parameters.push(parameter);
    }
    Ok(decided_after_work(Some(parameters)))
}
