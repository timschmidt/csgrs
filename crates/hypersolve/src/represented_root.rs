//! Exact values, intervals, ratios and tensor images built from isolated
//! algebraic roots.
//!
//! Every decision uses certified STRICT predicates unless an
//! [`ApproximationPolicy`] permits and records an approximate terminal.
//! An undecided result is `Unsupported` when the representation or
//! elimination cannot be built, `Predicate` when a sign stays undecided, and
//! `Boundary` when a value required to be nonzero is certified zero. The checked
//! tensor copies in tuple-sign queries and the nested-radical residual lift can
//! report `StorageUnavailable` when their buffers cannot be reserved.
//! A refused comparison row also stops sign, scalar order and quarter-turn
//! proofs and shared tensor basis construction before a fallback can consume a different certificate.

use std::cmp::Ordering;

use hyperreal::{Real, RealSign, ZeroKnowledge};

use crate::algebraic::algebraic_root_affine_relation;
use crate::bivariate_arithmetic::polynomial_derivative;
use crate::classification::{Classification, UncertaintyReason, check_arithmetic_work};
use crate::radical_expression::TwoSquareRootExpression;
use crate::real_interval::{RealInterval, strict_compare_reals, strict_real_sign};
use crate::tensor_support::*;
use crate::*;

/// Replay each admitted axis in order. An interval without a point still
/// requires upstream isolation. A strict proof that could not finish is
/// distinct from a missing admission or a refuted payload.
pub(crate) fn replay_tensor_sources(
    sources: &[AlgebraicRootRepresentation],
) -> Result<(), UncertaintyReason> {
    for source in sources {
        if !source.is_valid() {
            return Err(UncertaintyReason::Unsupported);
        }
        match crate::algebraic::strict_root_payload_validity(source) {
            Some(true) => {}
            Some(false) => return Err(UncertaintyReason::Unsupported),
            None => return Err(UncertaintyReason::Predicate),
        }
    }
    Ok(())
}

/// Build a candidate interval from strictly comparable closed coordinate bounds.
/// Equal bounds supply a proposed point witness. The caller proves polynomial
/// incidence and, for distinct bounds, uniqueness before publishing the interval.
fn represented_coordinate_interval(lower: &Real, upper: &Real) -> Option<IsolatedRootInterval> {
    match strict_compare_reals(lower, upper)? {
        Ordering::Greater => None,
        Ordering::Equal => Some(IsolatedRootInterval {
            lower: lower.clone(),
            upper: upper.clone(),
            exact_root: Some(lower.clone()),
            distinct_root_count: 1,
        }),
        Ordering::Less => Some(IsolatedRootInterval {
            lower: lower.clone(),
            upper: upper.clone(),
            exact_root: None,
            distinct_root_count: 1,
        }),
    }
}

/// Select the unique root of an ascending-power polynomial in a closed box.
/// At a singleton, certify exact incidence and use its linear point equation.
/// On a wider box, certify a strictly signed derivative enclosure and bracket
/// the root by endpoint signs. Preserve the polynomial and the three source
/// indices. A root at the lower endpoint needs an explicit point witness
/// because an unwitnessed positive-width isolator excludes that endpoint.
///
/// Unordered bounds, inconclusive signs or an inconclusive monotonicity proof
/// return predicate uncertainty. A constant input, a root-free monotone box
/// or failed final structural validation returns unsupported. A refused
/// derivative, linear point equation or retained source row returns
/// [`UncertaintyReason::StorageUnavailable`] without a partial selector.
/// A stopped work scope forbids publication, even on the point path.
pub fn represented_univariate_coordinate(
    coefficients: &[Real],
    lower: &Real,
    upper: &Real,
    provenance: &AlgebraicRootRepresentation,
) -> Classification<AlgebraicRootRepresentation> {
    if let Err(reason) = check_arithmetic_work() {
        return Classification::Uncertain(reason);
    }
    if coefficients.len() <= 1 {
        return Classification::Uncertain(UncertaintyReason::Unsupported);
    }
    let Some(mut interval) = represented_coordinate_interval(lower, upper) else {
        return Classification::Uncertain(UncertaintyReason::Predicate);
    };
    let row = if let Some(root) = interval.exact_root.as_ref() {
        if strict_real_sign(&Real::eval_poly(coefficients, root)) != Some(RealSign::Zero) {
            return Classification::Uncertain(UncertaintyReason::Predicate);
        }
        crate::algebraic::linear_point_equation(root)
    } else {
        // Monotonicity gives uniqueness. Endpoint signs below establish existence.
        let Ok(derivative) = polynomial_derivative(coefficients) else {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        };
        let parameter_interval = RealInterval {
            lower: interval.lower.clone(),
            upper: interval.upper.clone(),
        };
        let Some(derivative_bounds) =
            RealInterval::evaluate_power_basis(&derivative, &parameter_interval)
        else {
            return Classification::Uncertain(UncertaintyReason::Predicate);
        };
        let derivative_nonzero = strict_compare_reals(&derivative_bounds.lower, &Real::zero())
            == Some(Ordering::Greater)
            || strict_compare_reals(&derivative_bounds.upper, &Real::zero())
                == Some(Ordering::Less);
        if !derivative_nonzero {
            return Classification::Uncertain(UncertaintyReason::Predicate);
        }
        // The signed derivative makes the polynomial strictly monotone here,
        // so a root exists exactly when the endpoint values do not share a
        // nonzero sign. Callers' constructions normally guarantee one; check
        // it rather than publish a root that is not there.
        match (
            strict_real_sign(&Real::eval_poly(coefficients, &interval.lower)),
            strict_real_sign(&Real::eval_poly(coefficients, &interval.upper)),
        ) {
            (Some(RealSign::Zero), _) => {
                interval.upper = interval.lower.clone();
                interval.exact_root = Some(interval.lower.clone());
            }
            (_, Some(RealSign::Zero)) => {}
            (Some(lower), Some(upper)) if lower != upper => {}
            (Some(_), Some(_)) => return Classification::Uncertain(UncertaintyReason::Unsupported),
            _ => return Classification::Uncertain(UncertaintyReason::Predicate),
        }
        crate::root_isolation::copy_row(coefficients)
    };
    let Ok(polynomial_coefficients) = row else {
        return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
    };
    let mut representation = AlgebraicRootRepresentation {
        polynomial_coefficients,
        interval,
        validation: AlgebraicRootValidationReport::valid(),
        ..*provenance
    };
    representation.validation =
        validate_algebraic_root_representation(&representation, crate::PredicatePolicy::STRICT);
    if representation.is_valid() {
        finish_coordinates(Classification::Decided(representation))
    } else {
        Classification::Uncertain(UncertaintyReason::Unsupported)
    }
}

/// Select an output of the supplied source relation in a closed coordinate
/// enclosure. Both endpoints can be attained. With no sources only an exact
/// point satisfying the univariate equation can be returned.
fn represented_tensor_coordinate(
    relation: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    lower: &Real,
    upper: &Real,
) -> Classification<AlgebraicRootRepresentation> {
    let Some(interval) = represented_coordinate_interval(lower, upper) else {
        return Classification::Uncertain(UncertaintyReason::Predicate);
    };
    if sources.is_empty() {
        if relation.dimensions().len() != 1 {
            return Classification::Uncertain(UncertaintyReason::Unsupported);
        }
        let Some(root) = interval.exact_root.as_ref() else {
            return Classification::Uncertain(UncertaintyReason::Predicate);
        };
        return match strict_real_sign(&Real::eval_poly(relation.coefficients(), root)) {
            Some(RealSign::Zero) => crate::classification::coefficient_storage(
                AlgebraicRootRepresentation::from_exact_value(root),
            ),
            Some(RealSign::Negative | RealSign::Positive) => {
                Classification::Uncertain(UncertaintyReason::Unsupported)
            }
            None => Classification::Uncertain(UncertaintyReason::Predicate),
        };
    }
    #[cfg(test)]
    if std::env::var_os("HYPERCURVE_DEBUG_CHORD_PAIR_SIDES").is_some() {
        eprintln!(
            "tensor image begin dimensions={:?} sources={}",
            relation.dimensions(),
            sources.len()
        );
    }
    let report = crate::algebraic_tensor_image::select_tensor_image(
        relation,
        sources,
        &interval,
        crate::root_isolation::IntervalOwnership::Closed,
    );
    #[cfg(test)]
    if std::env::var_os("HYPERCURVE_DEBUG_CHORD_PAIR_SIDES").is_some() {
        eprintln!("tensor image end status={:?}", report.status);
    }
    match report.status {
        AlgebraicTensorImageStatus::StorageUnavailable => {
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        }
        AlgebraicTensorImageStatus::BudgetExhausted => {
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        }
        AlgebraicTensorImageStatus::Transformed => Classification::Decided(
            report
                .representation
                .expect("a transformed tensor image retains its representation"),
        ),
        AlgebraicTensorImageStatus::NonIsolatingImageInterval
        | AlgebraicTensorImageStatus::Undecided => {
            Classification::Uncertain(UncertaintyReason::Predicate)
        }
        AlgebraicTensorImageStatus::InvalidSourceEvidence
        | AlgebraicTensorImageStatus::InvalidRelationShape
        | AlgebraicTensorImageStatus::SourceSquareFreeFailed
        | AlgebraicTensorImageStatus::EliminationFailed
        | AlgebraicTensorImageStatus::ImageSquareFreeFailed
        | AlgebraicTensorImageStatus::InvalidTransformedEvidence => {
            Classification::Uncertain(UncertaintyReason::Unsupported)
        }
    }
}

/// Refines selected source isolators until one exact tensor-image root is
/// separated in the closed image enclosure. Double the requested refinement
/// depth after an inconclusive attempt. When the source intervals stay fixed,
/// request finer dyadic bounds before treating a repeated image enclosure as
/// stalled. The callback receives the source refinement depth and a negative
/// binary precision for any outward rounding. An exhausted work budget is
/// reported separately from stalled bounds or an unrepresentable step count.
/// A missing enclosure allows a finer attempt. Refusing storage for the
/// tuple, a source or a radical proof ends the attempt immediately.
pub(crate) fn represented_tensor_coordinate_refined(
    relation: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    initial_refinement_steps: usize,
    _hot_refinement_limit: usize,
    _trace_operation: &'static str,
    mut image_interval: impl FnMut(
        &[AlgebraicRootRepresentation],
        usize,
        i32,
    ) -> Classification<Option<RealInterval>>,
) -> Classification<AlgebraicRootRepresentation> {
    let mut refinement_steps = initial_refinement_steps;
    let mut previous: Option<(Vec<AlgebraicRootRepresentation>, RealInterval, i32)> = None;
    #[cfg(feature = "dispatch-trace")]
    if initial_refinement_steps > _hot_refinement_limit {
        hyperreal::dispatch_trace::record(
            "hypersolve",
            _trace_operation,
            "unbounded-cold-continuation",
        );
    }
    loop {
        if crate::work_budget::exhaustion().is_some() {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        let refined_sources = crate::decided!(refine_source_tuple(sources, refinement_steps));
        if crate::work_budget::exhaustion().is_some() {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        let same_sources = previous
            .as_ref()
            .filter(|(old_sources, _, _)| old_sources == &refined_sources);
        let requested_bits = refinement_steps.max(64).min(i32::MAX as usize) as i32;
        let enclosure_bits = same_sources.map_or(requested_bits, |(_, _, old_bits)| {
            requested_bits.max(old_bits.saturating_mul(2))
        });
        if let Some(mut interval) = crate::decided!(image_interval(
            &refined_sources,
            refinement_steps,
            -enclosure_bits
        )) {
            // A retained exact `Real` expression can collapse interval
            // arithmetic to one non-rational endpoint before its canonical
            // univariate polynomial has been replayed. Replaying that endpoint
            // against the eliminant asks Hyperreal to rediscover a deep
            // eliminant cancellation and can reject otherwise valid evidence.
            // Replace only this degenerate non-rational enclosure with certified
            // dyadic bounds. The tensor-image authority still proves singleton
            // isolation under STRICT; no approximation selects the root.
            if strict_compare_reals(&interval.lower, &interval.upper) == Some(Ordering::Equal)
                && interval.lower.exact_rational_normal_form().is_none()
                && let Some([lower, upper]) =
                    interval.lower.certified_rational_interval(-enclosure_bits)
            {
                interval = RealInterval {
                    lower: Real::new(lower),
                    upper: Real::new(upper),
                };
            }
            let unchanged =
                same_sources.is_some_and(|(_, old_interval, _)| old_interval == &interval);
            #[cfg(test)]
            if relation.dimensions().len() == 4
                && std::env::var_os("HYPERCURVE_DEBUG_CHORD_PAIR_SIDES").is_some()
            {
                eprintln!(
                    "tensor coordinate refinement operation={_trace_operation} steps={refinement_steps} unchanged={unchanged}"
                );
            }
            match represented_tensor_coordinate(
                relation,
                &refined_sources,
                &interval.lower,
                &interval.upper,
            ) {
                decided @ Classification::Decided(_) => return decided,
                exhausted @ Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted | UncertaintyReason::StorageUnavailable,
                ) => {
                    return exhausted;
                }
                Classification::Uncertain(UncertaintyReason::Unsupported) => {
                    return Classification::Uncertain(UncertaintyReason::Unsupported);
                }
                Classification::Uncertain(_) if unchanged => {
                    return Classification::Uncertain(UncertaintyReason::Predicate);
                }
                Classification::Uncertain(_) => {}
            }
            previous = Some((refined_sources, interval, enclosure_bits));
        }
        let Some(next_steps) = (if refinement_steps == 0 {
            Some(4)
        } else {
            refinement_steps.checked_mul(2)
        }) else {
            return Classification::Uncertain(UncertaintyReason::Predicate);
        };
        #[cfg(feature = "dispatch-trace")]
        if refinement_steps <= _hot_refinement_limit && next_steps > _hot_refinement_limit {
            hyperreal::dispatch_trace::record(
                "hypersolve",
                _trace_operation,
                "unbounded-cold-continuation",
            );
        }
        refinement_steps = next_steps;
    }
}

/// Check for cancellation during an allocation or a nested proof before
/// returning a coordinate or pair. Discard the staged result on denial.
fn finish_coordinates<T>(result: Classification<T>) -> Classification<T> {
    match check_arithmetic_work() {
        Ok(()) => result,
        Err(reason) => Classification::Uncertain(reason),
    }
}

/// Constructs one exact affine image of already selected algebraic numbers.
/// Exact point witnesses and certified affine-related sources collapse before
/// elimination. Any remaining selected roots retain their exact isolators as
/// tensor axes. All supplied selections must replay local evidence, including
/// terms with zero coefficients. Malformed evidence returns unsupported.
/// A single-root image with unresolved transformed bounds returns predicate
/// uncertainty. A stopped isolation attempt returns budget exhaustion.
/// A refused affine proof stops before tensor fallback. A failed term,
/// equation, diagnostic or tensor reservation gives `StorageUnavailable`.
/// Cancellation also applies to constants and identity images. Scalar
/// arithmetic and the size of the elimination are not bounded by these checks.
pub fn represented_affine_coordinate(
    terms: &[(&AlgebraicRootRepresentation, &Real)],
    offset: &Real,
) -> Classification<AlgebraicRootRepresentation> {
    if let Err(reason) = check_arithmetic_work() {
        return Classification::Uncertain(reason);
    }
    let mut affine_offset = offset.clone();
    let mut active = Vec::new();
    for &(source, scale) in terms {
        if !source.has_valid_local_evidence() {
            return Classification::Uncertain(UncertaintyReason::Unsupported);
        }
        if scale.zero_status() == ZeroKnowledge::Zero {
            continue;
        }
        if let Some(value) = source.exact_point_witness() {
            affine_offset += scale * value;
        } else {
            if active.try_reserve(1).is_err() {
                return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
            }
            active.push((source, scale));
        }
    }
    if active.is_empty() {
        return finish_coordinates(crate::classification::coefficient_storage(
            AlgebraicRootRepresentation::from_exact_value(&affine_offset),
        ));
    }
    let affine_image = |source: &AlgebraicRootRepresentation, scale: &Real, offset: &Real| {
        if scale.zero_status() == ZeroKnowledge::Zero {
            return crate::classification::coefficient_storage(
                AlgebraicRootRepresentation::from_exact_value(offset),
            );
        }
        if scale == &Real::one() && offset.zero_status() == ZeroKnowledge::Zero {
            return crate::classification::coefficient_storage(copy_represented_root(source));
        }
        let report = transform_algebraic_root_affine(
            source,
            scale.clone(),
            offset.clone(),
            crate::PredicatePolicy::STRICT,
        );
        match report.status {
            AlgebraicRootAffineTransformStatus::Transformed => Classification::Decided(
                report
                    .representation
                    .expect("a transformed affine root retains its representation"),
            ),
            AlgebraicRootAffineTransformStatus::Undecided => {
                Classification::Uncertain(UncertaintyReason::Predicate)
            }
            AlgebraicRootAffineTransformStatus::StorageUnavailable => {
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            }
            AlgebraicRootAffineTransformStatus::BudgetExhausted => {
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            }
            AlgebraicRootAffineTransformStatus::InvalidEvidence
            | AlgebraicRootAffineTransformStatus::ZeroScale
            | AlgebraicRootAffineTransformStatus::InvalidTransformedEvidence => {
                Classification::Uncertain(UncertaintyReason::Unsupported)
            }
        }
    };
    if active.len() == 1 {
        return finish_coordinates(affine_image(active[0].0, active[0].1, &affine_offset));
    }
    let base = active[0].0;
    let mut combined_scale = active[0].1.clone();
    let mut combined_offset = affine_offset.clone();
    let mut all_affine = true;
    for (source, coefficient) in active.iter().skip(1) {
        let relation = if *source == base {
            Some(crate::AlgebraicRootAffineRelation {
                scale: Real::one(),
                offset: Real::zero(),
            })
        } else {
            match algebraic_root_affine_relation(base, source) {
                Ok(candidate) => candidate,
                Err(reason) => return Classification::Uncertain(reason),
            }
        };
        let Some(relation) = relation else {
            all_affine = false;
            break;
        };
        combined_scale += *coefficient * relation.scale;
        combined_offset += *coefficient * relation.offset;
    }
    if all_affine {
        return finish_coordinates(affine_image(base, &combined_scale, &combined_offset));
    }
    let rank = active.len() + 1;
    let output_axis = rank - 1;
    let linear = |axis, coefficients: [Real; 2]| {
        checked_tensor_row(DenseTensorPolynomial::from_axis_polynomial(
            rank,
            axis,
            &coefficients,
        ))
    };
    let mut relation = crate::decided!(linear(output_axis, [-&affine_offset, Real::one()]).into());
    let mut sources = crate::decided!(crate::classification::coefficient_storage(
        crate::integer_interpolation::reserved_row(active.len()),
    ));
    for (axis, &(source, scale)) in active.iter().enumerate() {
        let term = crate::decided!(linear(axis, [Real::zero(), scale.clone()]).into());
        relation = crate::decided!(checked_tensor_row(relation.subtract(&term)).into());
        crate::decided!(crate::classification::coefficient_storage(
            retain_tensor_source(&mut sources, source)
        ));
    }
    represented_tensor_coordinate_refined(
        &relation,
        &sources,
        0,
        256,
        "represented-affine-image-separation",
        |refined_sources, _, _| {
            let mut interval = RealInterval {
                lower: affine_offset.clone(),
                upper: affine_offset.clone(),
            };
            for (source, &(_, scale)) in refined_sources.iter().zip(&active) {
                let source_interval = RealInterval {
                    lower: source.interval.lower.clone(),
                    upper: source.interval.upper.clone(),
                };
                let scale_interval = RealInterval {
                    lower: scale.clone(),
                    upper: scale.clone(),
                };
                let Some(term_interval) = source_interval.multiply(&scale_interval) else {
                    return Classification::Decided(None);
                };
                interval = interval.add(&term_interval);
            }
            Classification::Decided(Some(interval))
        },
    )
}

/// Controls how a dense enclosure bounds coefficients and selected axes.
/// The default uses unrounded arithmetic and only the roots’ own evidence.
/// No option changes the selected roots or certifies their isolation.
#[derive(Clone, Copy, Debug, Default)]
pub struct DenseIntervalOptions<'a> {
    /// Request outward dyadic bounds at this binary exponent for
    /// coefficients and nonconstant axes. More negative means finer.
    pub coefficient_precision: Option<i32>,
    /// Optional scalar candidates in source order, one slot per axis.
    /// Use a point only after strict equality with the selected root.
    /// A conflict rejects the query. Undecided equality leaves the
    /// original point witness or isolating bounds in force.
    pub source_real_witnesses: Option<&'a [Option<Real>]>,
}

/// Enclose a polynomial image with one axis per selected root followed
/// by a unit output axis. The final axis takes no witness. Use
/// [`dense_polynomial_interval`] for a tensor without that axis.
/// The two queries share the same evidence and failure rules.
pub fn dense_image_interval(
    polynomial: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    options: DenseIntervalOptions<'_>,
) -> Result<RealInterval, UncertaintyReason> {
    let Some((&1, axes)) = polynomial.dimensions().split_last() else {
        return Err(UncertaintyReason::Unsupported);
    };
    dense_interval_over_axes(polynomial, axes, sources, options)
}

/// Poll after the last scalar operation so cancellation during allocation
/// or evaluation cannot publish a completed enclosure.
fn finish_dense_interval(interval: RealInterval) -> Result<RealInterval, UncertaintyReason> {
    crate::work_budget::check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
    Ok(interval)
}

/// Evaluate the polynomial on its borrowed parameter dimensions in row-major order.
/// A scalar tensor uses its full shape. An image tensor omits its checked trailing
/// unit axis, which changes neither the flat coefficient indices nor their strides.
/// Both paths validate each selected source and any supplied point witness.
/// A refused interval row leaves the enclosure unavailable. A stored
/// zero needs no row and still checks all source evidence.
fn dense_interval_over_axes(
    polynomial: &DenseTensorPolynomial,
    dimensions: &[usize],
    sources: &[AlgebraicRootRepresentation],
    options: DenseIntervalOptions<'_>,
) -> Result<RealInterval, UncertaintyReason> {
    let DenseIntervalOptions {
        source_real_witnesses,
        coefficient_precision,
    } = options;
    crate::work_budget::check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
    if dimensions.len() != sources.len()
        || source_real_witnesses.is_some_and(|witnesses| witnesses.len() != sources.len())
    {
        return Err(UncertaintyReason::Unsupported);
    }
    replay_tensor_sources(sources)?;
    let stored_zero = dense_tensor_is_stored_zero(polynomial);
    let count = if stored_zero { 0 } else { sources.len() };
    let mut source_intervals = crate::integer_interpolation::reserved_row(count)
        .map_err(|_| UncertaintyReason::StorageUnavailable)?;
    for (index, source) in sources.iter().enumerate() {
        let mut bounds = match source.exact_point_witness() {
            Some(point) => (point, point),
            None => (&source.interval.lower, &source.interval.upper),
        };
        if let Some(value) = source_real_witnesses.and_then(|witnesses| witnesses[index].as_ref()) {
            match crate::algebraic::admitted_exact_point_is_represented_root(
                value,
                source,
                PredicatePolicy::STRICT,
            ) {
                Some(true) => bounds = (value, value),
                Some(false) => return Err(UncertaintyReason::Unsupported),
                None => {}
            }
        }
        if stored_zero {
            continue;
        }
        let (lower, upper) = bounds;
        let interval =
            if let Some(precision) = coefficient_precision.filter(|_| dimensions[index] > 1) {
                RealInterval {
                    lower: Real::new(
                        lower
                            .certified_dyadic_interval(precision)
                            .ok_or(UncertaintyReason::Unsupported)?[0]
                            .clone(),
                    ),
                    upper: Real::new(
                        upper
                            .certified_dyadic_interval(precision)
                            .ok_or(UncertaintyReason::Unsupported)?[1]
                            .clone(),
                    ),
                }
            } else {
                RealInterval {
                    lower: lower.clone(),
                    upper: upper.clone(),
                }
            };
        source_intervals.push(interval);
    }
    if stored_zero {
        return finish_dense_interval(RealInterval {
            lower: Real::zero(),
            upper: Real::zero(),
        });
    }
    /// Evaluate one tensor suffix by interval Horner arithmetic. At a leaf,
    /// enclose the coefficient at the requested precision. Checked strides
    /// and indices guard the row-major lookup at each recursive level.
    /// Extent-one axes leave the index unchanged. Skip them iteratively
    /// so every recursive descent removes at least a factor of two
    /// from the remaining coefficient count.
    fn evaluate(
        polynomial: &DenseTensorPolynomial,
        dimensions: &[usize],
        source_intervals: &[RealInterval],
        coefficient_precision: Option<i32>,
        mut axis: usize,
        flat_prefix: usize,
    ) -> Option<RealInterval> {
        while dimensions.get(axis) == Some(&1) {
            axis += 1;
        }
        if axis == source_intervals.len() {
            let coefficient = polynomial.coefficients().get(flat_prefix)?;
            if coefficient
                .exact_rational_ref()
                .is_some_and(|value| value.is_zero())
            {
                return Some(RealInterval {
                    lower: Real::zero(),
                    upper: Real::zero(),
                });
            }
            if let Some(precision) = coefficient_precision {
                // A coefficient can be an exact but structurally opaque
                // cancellation. Requiring its sign would block the entire tensor
                // even when its certified magnitude is far too small to affect
                // the result. Dyadic bounds are exact enclosures, not an
                // approximate equality decision.
                let [lower, upper] = coefficient.certified_dyadic_interval(precision)?;
                return Some(RealInterval {
                    lower: Real::new(lower),
                    upper: Real::new(upper),
                });
            }
            return Some(RealInterval {
                lower: coefficient.clone(),
                upper: coefficient.clone(),
            });
        }
        let stride = dimensions[axis + 1..]
            .iter()
            .try_fold(1_usize, |stride, dimension| stride.checked_mul(*dimension))?;
        let degree = dimensions[axis].checked_sub(1)?;
        let mut value = evaluate(
            polynomial,
            dimensions,
            source_intervals,
            coefficient_precision,
            axis + 1,
            flat_prefix.checked_add(degree.checked_mul(stride)?)?,
        )?;
        for exponent in (0..degree).rev() {
            let coefficient = evaluate(
                polynomial,
                dimensions,
                source_intervals,
                coefficient_precision,
                axis + 1,
                flat_prefix.checked_add(exponent.checked_mul(stride)?)?,
            )?;
            value = value.multiply(&source_intervals[axis])?.add(&coefficient);
        }
        Some(value)
    }
    evaluate(
        polynomial,
        dimensions,
        &source_intervals,
        coefficient_precision,
        0,
        0,
    )
    .ok_or(UncertaintyReason::Unsupported)
    .and_then(finish_dense_interval)
}

/// Tighten an upstream singleton isolator by at most `refinement_steps`
/// strict bisections. Keep its defining row, identity and selectors.
/// Zero steps, a point witness or inconclusive refinement preserve the
/// input. Local validation of a narrower interval does not certify that
/// the original interval isolated the intended root.
///
/// A denied shared work scope or refused proof or copy row stops the
/// query. The step count bounds subdivisions, not scalar arithmetic
/// or total allocation.
pub fn refine_source_bounds(
    source: &AlgebraicRootRepresentation,
    refinement_steps: usize,
) -> Classification<AlgebraicRootRepresentation> {
    if crate::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    let Ok(mut refined) = copy_represented_root(source) else {
        return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
    };
    if refinement_steps == 0 || source.interval.exact_root.is_some() {
        return finish_coordinates(Classification::Decided(refined));
    }
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::record("hypersolve", "represented-root-bounds", "refine");
    let report = refine_isolated_univariate_polynomial_interval(
        &source.polynomial_coefficients,
        &source.interval,
        RootIsolationConfig {
            policy: crate::PredicatePolicy::STRICT,
            max_interval_width: None,
            max_refinement_steps: refinement_steps,
        },
    );
    if crate::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    if report.status == IsolatedRootRefinementStatus::StorageUnavailable {
        return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
    }
    if let Some(interval) = report.refined_interval {
        refined.interval = interval;
        let validation =
            validate_algebraic_root_representation(&refined, crate::PredicatePolicy::STRICT);
        if validation.status == AlgebraicRootValidationStatus::Valid {
            refined.validation = validation;
        } else {
            refined.interval = source.interval.clone();
        }
    }
    finish_coordinates(Classification::Decided(refined))
}

/// Reserve one entry per retained source and stop at the first refused
/// proof. No caller receives an incomplete tuple of selected intervals.
fn refine_source_tuple(
    sources: &[AlgebraicRootRepresentation],
    refinement_steps: usize,
) -> Classification<Vec<AlgebraicRootRepresentation>> {
    let Ok(mut bounds) = crate::integer_interpolation::reserved_row(sources.len()) else {
        return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
    };
    for source in sources {
        bounds.push(crate::decided!(refine_source_bounds(
            source,
            refinement_steps
        )));
    }
    Classification::Decided(bounds)
}

/// Validate the trailing unit axis and replay each admitted source in
/// order. The relation y − p has the same rank, so after these checks
/// only storage can prevent construction of the output variable or sum.
fn dense_value_relation(
    polynomial: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
) -> Classification<DenseTensorPolynomial> {
    let rank = polynomial.dimensions().len();
    if rank != sources.len() + 1 || polynomial.dimensions().last() != Some(&1) {
        return Classification::Uncertain(UncertaintyReason::Unsupported);
    }
    if let Err(reason) = replay_tensor_sources(sources) {
        return Classification::Uncertain(reason);
    }
    let relation =
        DenseTensorPolynomial::from_axis_polynomial(rank, rank - 1, &[Real::zero(), Real::one()])
            .and_then(|output| output.subtract(polynomial));
    match relation {
        Some(relation) => Classification::Decided(relation),
        None => Classification::Uncertain(UncertaintyReason::StorageUnavailable),
    }
}

/// Preserve a failed replay or resource denial. With an already
/// admitted tuple, missing numerical bounds permit another refinement.
fn optional_dense_interval(
    interval: Result<RealInterval, UncertaintyReason>,
) -> Classification<Option<RealInterval>> {
    match interval {
        Ok(bounds) => Classification::Decided(Some(bounds)),
        Err(UncertaintyReason::Unsupported) => Classification::Decided(None),
        Err(reason) => Classification::Uncertain(reason),
    }
}

/// Construct the output equation, bound its value once at optional precision,
/// then ask the tensor-image authority to isolate that output root.
fn represented_dense_value_with_optional_coefficient_precision(
    polynomial: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    coefficient_precision: Option<i32>,
) -> Classification<AlgebraicRootRepresentation> {
    let relation = crate::decided!(dense_value_relation(polynomial, sources));
    let Some(interval) = crate::decided!(optional_dense_interval(dense_image_interval(
        polynomial,
        sources,
        DenseIntervalOptions {
            coefficient_precision,
            ..Default::default()
        }
    ))) else {
        return Classification::Uncertain(UncertaintyReason::Predicate);
    };
    #[cfg(test)]
    if relation.dimensions().len() == 4
        && std::env::var_os("HYPERCURVE_DEBUG_CHORD_PAIR_SIDES").is_some()
    {
        eprintln!("tensor coordinate direct operation=represented-dense-value");
    }
    represented_tensor_coordinate(&relation, sources, &interval.lower, &interval.upper)
}

/// Select the tensor value by enclosing its coefficients and active axes at
/// the requested binary precision, then isolating the exact output of the
/// relation output − polynomial = 0. Outward rounding only bounds the query.
/// As in [`represented_dense_value_refined`], an unresolved source gives
/// `Predicate` and a refused relation or enclosure row gives `StorageUnavailable`.
pub fn represented_dense_value_with_coefficient_precision(
    polynomial: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    coefficient_precision: i32,
) -> Classification<AlgebraicRootRepresentation> {
    #[cfg(test)]
    if polynomial.dimensions().len() == 4
        && std::env::var_os("HYPERCURVE_DEBUG_CHORD_PAIR_SIDES").is_some()
    {
        eprintln!(
            "represented dense value caller=tuple-sign coefficient-precision={coefficient_precision}"
        );
    }
    represented_dense_value_with_optional_coefficient_precision(
        polynomial,
        sources,
        Some(coefficient_precision),
    )
}

/// Construct a tensor image using unrounded coefficients and source bounds.
fn represented_dense_value(
    polynomial: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
) -> Classification<AlgebraicRootRepresentation> {
    #[cfg(test)]
    if polynomial.dimensions().len() == 4
        && std::env::var_os("HYPERCURVE_DEBUG_CHORD_PAIR_SIDES").is_some()
    {
        eprintln!("represented dense value caller=vector-dot-cross");
    }
    represented_dense_value_with_optional_coefficient_precision(polynomial, sources, None)
}

/// Isolate a tensor value by refining the selected axes until its enclosure
/// separates the intended output root. When the source bounds stay fixed,
/// request finer outward rounding of the image. Repeated bounds can leave the
/// predicate undecided. A reached work limit reports budget exhaustion.
/// A source-free scalar becomes an exact point. The output axis must have
/// extent one. A malformed shape or refuted source gives `Unsupported`.
/// An unresolved source gives `Predicate`. A refused relation, enclosure
/// or refinement row gives `StorageUnavailable` without a partial point.
pub fn represented_dense_value_refined(
    polynomial: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
) -> Classification<AlgebraicRootRepresentation> {
    if let Err(reason) = check_arithmetic_work() {
        return Classification::Uncertain(reason);
    }
    if sources.is_empty() && polynomial.dimensions() == [1] {
        return finish_coordinates(crate::classification::coefficient_storage(
            AlgebraicRootRepresentation::from_exact_value(&polynomial.coefficients()[0]),
        ));
    }
    let relation = crate::decided!(dense_value_relation(polynomial, sources));
    represented_tensor_coordinate_refined(
        &relation,
        sources,
        0,
        256,
        "represented-dense-image-separation",
        |refined, _, precision| {
            optional_dense_interval(dense_image_interval(
                polynomial,
                refined,
                DenseIntervalOptions {
                    coefficient_precision: Some(precision),
                    ..Default::default()
                },
            ))
        },
    )
}

/// Express selected coordinates in input order as polynomials on a shared
/// list of source roots. Point witnesses become constants. Each other
/// coordinate reuses the first retained source with a certified rational
/// affine relation or strict equality. Otherwise it supplies a new axis.
/// Separate axes do not certify algebraic independence.
///
/// The last axis of each tensor has extent one and is reserved for an output.
/// Empty input produces two empty lists. Invalid local evidence returns
/// [`UncertaintyReason::Unsupported`]. Refused work or checked storage for
/// identification, retained rows or tensors stops the whole construction
/// with its resource reason. Scalar allocations are outside these checks.
pub fn represented_tensor_coordinates(
    coordinates: &[AlgebraicRootRepresentation],
) -> Classification<(Vec<AlgebraicRootRepresentation>, Vec<DenseTensorPolynomial>)> {
    build_tensor_coordinates(coordinates, &[]).into()
}

/// Preserve the selected root and its provenance, reserving both variable
/// length fields before copying. A valid caller-supplied report can still
/// carry a message.
// Keep the owned root off the stack during recursive comparison proofs.
#[inline(never)]
fn retain_tensor_source(
    sources: &mut Vec<AlgebraicRootRepresentation>,
    source: &AlgebraicRootRepresentation,
) -> Result<(), std::collections::TryReserveError> {
    sources.try_reserve(1)?;
    sources.push(copy_represented_root(source)?);
    Ok(())
}

/// Copy a selected root for a consumer that needs independent coefficient
/// and diagnostic storage. Preserve the source indices, isolator, scalar
/// witnesses and validation status verbatim, including rejected evidence.
/// This does not replay the selection or upgrade its certainty.
///
/// A refused message or polynomial row returns a reservation error and
/// leaves the input usable. Scalar payloads retain their own sharing rules.
pub fn copy_represented_root(
    source: &AlgebraicRootRepresentation,
) -> Result<AlgebraicRootRepresentation, std::collections::TryReserveError> {
    let message = if let Some(original) = &source.validation.message {
        let mut copy = String::new();
        copy.try_reserve_exact(original.len())?;
        copy.push_str(original);
        Some(copy)
    } else {
        None
    };
    Ok(AlgebraicRootRepresentation {
        polynomial_coefficients: crate::root_isolation::copy_row(&source.polynomial_coefficients)?,
        interval: source.interval.clone(),
        validation: AlgebraicRootValidationReport {
            status: source.validation.status.clone(),
            message,
        },
        ..*source
    })
}

/// Borrow a slice or the components of two vectors. Only newly retained
/// axes require owned copies of the defining polynomials.
fn build_tensor_coordinates(
    first: &[AlgebraicRootRepresentation],
    second: &[AlgebraicRootRepresentation],
) -> Result<(Vec<AlgebraicRootRepresentation>, Vec<DenseTensorPolynomial>), UncertaintyReason> {
    use crate::integer_interpolation::reserved_row;
    use UncertaintyReason::StorageUnavailable;

    if crate::work_budget::exhaustion().is_some() {
        return Err(UncertaintyReason::BudgetExhausted);
    }
    let mut sources = Vec::<AlgebraicRootRepresentation>::new();
    let mut descriptions =
        reserved_row(first.len() + second.len()).map_err(|_| StorageUnavailable)?;
    for coordinate in first.iter().chain(second) {
        if !coordinate.has_valid_local_evidence() {
            return Err(UncertaintyReason::Unsupported);
        }
        if let Some(value) = coordinate.exact_point_witness() {
            descriptions.push((None, Real::zero(), value.clone()));
            continue;
        }
        let mut shared = None;
        for (axis, source) in sources.iter().enumerate() {
            let relation = if source == coordinate {
                crate::AlgebraicRootAffineRelation {
                    scale: Real::one(),
                    offset: Real::zero(),
                }
            } else if let Some(relation) = algebraic_root_affine_relation(source, coordinate)?
                && let (Some(scale), Some(offset)) = (
                    rational_tensor_constant(&relation.scale),
                    rational_tensor_constant(&relation.offset),
                )
            {
                // An irrational relation (for example sqrt(1/3) as
                // sqrt(2/3) * sqrt(1/2)) would move a field generator into
                // tensor coefficients; give that root its own axis instead.
                crate::AlgebraicRootAffineRelation { scale, offset }
            } else if strict_order_for_proof(source, coordinate)? == Some(Ordering::Equal) {
                crate::AlgebraicRootAffineRelation {
                    scale: Real::one(),
                    offset: Real::zero(),
                }
            } else {
                continue;
            };
            shared = Some((axis, relation));
            break;
        }
        if let Some((axis, relation)) = shared {
            descriptions.push((Some(axis), relation.scale, relation.offset));
        } else {
            let axis = sources.len();
            retain_tensor_source(&mut sources, coordinate).map_err(|_| StorageUnavailable)?;
            descriptions.push((Some(axis), Real::one(), Real::zero()));
        }
    }

    // Each description has either one valid source axis or a constant.
    // The output axis guarantees positive rank even for a constant tuple.
    let rank = sources.len() + 1;
    let constant = |value: &Real| {
        DenseTensorPolynomial::from_axis_polynomial(rank, 0, std::slice::from_ref(value))
    };
    let mut polynomials = reserved_row(descriptions.len()).map_err(|_| StorageUnavailable)?;
    for (source, scale, offset) in descriptions {
        let polynomial = if let Some(axis) = source {
            DenseTensorPolynomial::from_axis_polynomial(rank, axis, &[offset, scale])
        } else {
            constant(&offset)
        }
        .ok_or(StorageUnavailable)?;
        polynomials.push(polynomial);
    }
    if crate::work_budget::exhaustion().is_some() {
        return Err(UncertaintyReason::BudgetExhausted);
    }
    Ok((sources, polynomials))
}

/// Enclose A + B·r over the selected source intervals and the signed radical interval.
/// Both tensors need a trailing unit output axis. All inputs need valid local root
/// evidence, including r when B vanishes. This interval operation takes no discriminant.
/// Failures follow [`dense_image_interval`]. A missing product gives `Unsupported`.
pub fn represented_tensor_nested_interval(
    retained: &DenseTensorPolynomial,
    candidate: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    signed_radical: &AlgebraicRootRepresentation,
) -> Result<RealInterval, UncertaintyReason> {
    replay_tensor_sources(std::slice::from_ref(signed_radical))?;
    let retained = dense_image_interval(retained, sources, Default::default())?;
    let candidate = dense_image_interval(candidate, sources, Default::default())?;
    let radical = RealInterval {
        lower: signed_radical.interval.lower.clone(),
        upper: signed_radical.interval.upper.clone(),
    };
    finish_dense_interval(
        retained.add(
            &candidate
                .multiply(&radical)
                .ok_or(UncertaintyReason::Unsupported)?,
        ),
    )
}

/// Construct U² − V² S with the already validated common axis layout.
/// The order of products keeps the two branches of the relation separate.
/// The caller must still select a root using the signed radical enclosure.
fn nested_relation(
    retained: &DenseTensorPolynomial,
    candidate: &DenseTensorPolynomial,
    discriminant: &DenseTensorPolynomial,
) -> Result<DenseTensorPolynomial, UncertaintyReason> {
    let left = checked_tensor_row(retained.multiply(retained))?;
    let square = checked_tensor_row(candidate.multiply(candidate))?;
    let right = checked_tensor_row(square.multiply(discriminant))?;
    checked_tensor_row(left.subtract(&right))
}

/// Isolate the denominator A + B r using the already proved r² = S.
/// A known zero B avoids squaring. Otherwise use (z − A)² − B² S and
/// refine the signed enclosure to separate the selected root. Resource
/// failures stop before a quotient can use this nonzero test.
#[allow(clippy::too_many_arguments)]
fn represented_tensor_nested_value_refined(
    retained: &DenseTensorPolynomial,
    candidate: &DenseTensorPolynomial,
    discriminant: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    signed_radical: &AlgebraicRootRepresentation,
    initial_refinement_steps: usize,
    hot_refinement_limit: usize,
    trace_operation: &'static str,
) -> Classification<AlgebraicRootRepresentation> {
    if candidate
        .coefficients()
        .iter()
        .all(|coefficient| coefficient.zero_status() == ZeroKnowledge::Zero)
    {
        return represented_dense_value_refined(retained, sources);
    }
    let rank = sources.len() + 1;
    let relation = {
        let output = crate::decided!(
            checked_tensor_row(DenseTensorPolynomial::from_axis_polynomial(
                rank,
                sources.len(),
                &[Real::zero(), Real::one()],
            ))
            .into()
        );
        let residual = crate::decided!(checked_tensor_row(output.subtract(retained)).into());
        crate::decided!(nested_relation(&residual, candidate, discriminant).into())
    };
    represented_tensor_coordinate_refined(
        &relation,
        sources,
        initial_refinement_steps,
        hot_refinement_limit,
        trace_operation,
        |refined_sources, refinement_steps, _| {
            let refined_radical =
                crate::decided!(refine_source_bounds(signed_radical, refinement_steps));
            optional_dense_interval(represented_tensor_nested_interval(
                retained,
                candidate,
                refined_sources,
                &refined_radical,
            ))
        },
    )
}

/// Allow another proof only when no order was found without a resource stop.
fn strict_order_for_proof(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
) -> Result<Option<Ordering>, UncertaintyReason> {
    match represented_order(left, right) {
        Classification::Decided(order) => Ok(Some(order)),
        Classification::Uncertain(reason) if reason.is_resource_failure() => Err(reason),
        Classification::Uncertain(_) => Ok(None),
    }
}

/// Order two upstream-isolated roots under STRICT. Replay local evidence,
/// refine overlapping bounds and compare the exact difference as needed.
/// Invalid evidence gives [`UncertaintyReason::Unsupported`]. An unresolved
/// order gives [`UncertaintyReason::Ordering`]. A denied work scope or
/// refused comparison row preserves its own reason, even for callers
/// that only need equality.
pub fn represented_order(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
) -> Classification<Ordering> {
    if crate::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    let report = compare_algebraic_root_representations_by_difference(
        left,
        right,
        AlgebraicRootRefinementComparisonConfig {
            policy: crate::PredicatePolicy::STRICT,
            ..AlgebraicRootRefinementComparisonConfig::default()
        },
    );
    match report.comparison.status {
        AlgebraicRootComparisonStatus::BudgetExhausted => {
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        }
        AlgebraicRootComparisonStatus::StorageUnavailable => {
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        }
        _ if crate::work_budget::exhaustion().is_some() => {
            Classification::Uncertain(UncertaintyReason::BudgetExhausted)
        }
        AlgebraicRootComparisonStatus::Compared
        | AlgebraicRootComparisonStatus::SameRepresentation => report.comparison.ordering.map_or(
            Classification::Uncertain(UncertaintyReason::Ordering),
            Classification::Decided,
        ),
        AlgebraicRootComparisonStatus::InvalidEvidence => {
            Classification::Uncertain(UncertaintyReason::Unsupported)
        }
        AlgebraicRootComparisonStatus::OverlappingIntervals
        | AlgebraicRootComparisonStatus::Undecided => {
            Classification::Uncertain(UncertaintyReason::Ordering)
        }
    }
}

/// Seek a STRICT certificate of `right = scale * left + offset` for
/// upstream-isolated roots. Identical selections reuse the identity after
/// local replay. Otherwise try centered polynomial coefficients first,
/// then strict equality even across different degrees. The first certified
/// relation wins. Its coefficients need not be rational or unique.
///
/// A decided `None` means no certificate was found by these tests. It
/// does not prove independence. Invalid local evidence is unsupported.
/// Denied work and unavailable proof rows stop the search before fallback.
#[inline(always)]
pub fn represented_affine_relation(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
) -> Classification<Option<AlgebraicRootAffineRelation>> {
    if crate::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    if left == right {
        if !left.has_valid_local_evidence() {
            return Classification::Uncertain(UncertaintyReason::Unsupported);
        }
    } else {
        match algebraic_root_affine_relation(left, right) {
            Err(reason) => return Classification::Uncertain(reason),
            Ok(Some(relation)) => return Classification::Decided(Some(relation)),
            Ok(None) => {}
        }
        match represented_order(left, right) {
            Classification::Decided(Ordering::Equal) => {}
            Classification::Decided(_) | Classification::Uncertain(UncertaintyReason::Ordering) => {
                return Classification::Decided(None);
            }
            Classification::Uncertain(reason) => return Classification::Uncertain(reason),
        }
    }
    Classification::Decided(Some(AlgebraicRootAffineRelation {
        scale: Real::one(),
        offset: Real::zero(),
    }))
}

/// Sign an upstream-isolated root under strict policy. A replayable interval
/// lying strictly to one side of zero certifies the sign immediately. Otherwise
/// compare the selected root with the exact zero point. If that comparison
/// cannot separate them, replay the local evidence and sign the polynomial
/// `x` at the selected root. This last query relies on the upstream singleton
/// proof and can decline at endpoints. Invalid local evidence or an
/// unresolved sign yields `Predicate`. A refused proof stops the query
/// with `StorageUnavailable` or `BudgetExhausted`. Only
/// [`represented_policy_sign`] may consume an approximate terminal.
pub fn represented_strict_sign(value: &AlgebraicRootRepresentation) -> Classification<RealSign> {
    if crate::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    let bound_sign = if strict_compare_reals(&value.interval.upper, &Real::zero())
        == Some(Ordering::Less)
    {
        RealSign::Negative
    } else if strict_compare_reals(&value.interval.lower, &Real::zero()) == Some(Ordering::Greater)
    {
        RealSign::Positive
    } else {
        let order = match strict_order_for_proof(
            value,
            &crate::decided!(crate::classification::coefficient_storage(
                AlgebraicRootRepresentation::from_exact_value(&Real::zero())
            )),
        ) {
            Ok(Some(order)) => order,
            Err(reason) => return Classification::Uncertain(reason),
            Ok(None) => {
                if !value.has_valid_local_evidence() {
                    return Classification::Uncertain(UncertaintyReason::Predicate);
                }
                match sign_at_selected_root(
                    &value.polynomial_coefficients,
                    &[Real::zero(), Real::one()],
                    &value.interval,
                ) {
                    Ok(Some(order)) => order,
                    Ok(None) => return Classification::Uncertain(UncertaintyReason::Predicate),
                    Err(reason) => return Classification::Uncertain(reason),
                }
            }
        };
        return Classification::Decided(match order {
            Ordering::Less => RealSign::Negative,
            Ordering::Equal => RealSign::Zero,
            Ordering::Greater => RealSign::Positive,
        });
    };
    if value.has_valid_local_evidence() {
        Classification::Decided(bound_sign)
    } else {
        Classification::Uncertain(UncertaintyReason::Predicate)
    }
}

/// Select the image of two isolated roots under division. The denominator
/// interval must exclude zero and interval division must certify bounds.
/// Otherwise return `Predicate` without attempting to refine the inputs.
/// The relation d·z − n uses one axis per operand and one for the quotient.
///
/// An exhausted scope stops before interval division. A refused tensor
/// or source copy gives `StorageUnavailable`. The image proof can also
/// reject invalid evidence, fail to isolate the quotient or run out of work.
/// Scalar arithmetic can allocate independently.
pub fn represented_ratio(
    numerator: &AlgebraicRootRepresentation,
    denominator: &AlgebraicRootRepresentation,
) -> Classification<AlgebraicRootRepresentation> {
    if let Err(reason) = check_arithmetic_work() {
        return Classification::Uncertain(reason);
    }
    let numerator_interval = RealInterval {
        lower: numerator.interval.lower.clone(),
        upper: numerator.interval.upper.clone(),
    };
    let denominator_interval = RealInterval {
        lower: denominator.interval.lower.clone(),
        upper: denominator.interval.upper.clone(),
    };
    let Some(interval) = numerator_interval.divide(&denominator_interval) else {
        return Classification::Uncertain(UncertaintyReason::Predicate);
    };
    let axis = |index| {
        checked_tensor_row(DenseTensorPolynomial::from_axis_polynomial(
            3,
            index,
            &[Real::zero(), Real::one()],
        ))
    };
    let n = crate::decided!(axis(0).into());
    let d = crate::decided!(axis(1).into());
    let z = crate::decided!(axis(2).into());
    let relation = {
        let product = crate::decided!(checked_tensor_row(d.multiply(&z)).into());
        crate::decided!(checked_tensor_row(product.subtract(&n)).into())
    };
    let copy = |root| crate::classification::coefficient_storage(copy_represented_root(root));
    let sources = [
        crate::decided!(copy(numerator)),
        crate::decided!(copy(denominator)),
    ];
    finish_coordinates(represented_tensor_coordinate(
        &relation,
        &sources,
        &interval.lower,
        &interval.upper,
    ))
}

/// Preserve the priority of [`Classification::zip`] for geometric failures.
/// A resource stop on the first coordinate ends the pair before the second
/// proof. Poll cancellation before publishing either component.
fn coordinate_pair(
    first: Classification<AlgebraicRootRepresentation>,
    second: impl FnOnce() -> Classification<AlgebraicRootRepresentation>,
) -> Classification<[AlgebraicRootRepresentation; 2]> {
    if let Err(reason) = check_arithmetic_work() {
        return Classification::Uncertain(reason);
    }
    if let Classification::Uncertain(reason) = first
        && reason.is_resource_failure()
    {
        return Classification::Uncertain(reason);
    }
    finish_coordinates(first.zip(second()).map(|(x, y)| [x, y]))
}

/// Return the dot product and oriented determinant in that order. Replay the
/// four component selections before substituting exact points. A point vector
/// gives two affine images. Otherwise both products share the same source
/// basis. Denied work stops even the point shortcut. A failed basis
/// proof or unavailable product row stops both products. Tensor product
/// bit limits and cancellation give `BudgetExhausted`. Failed reservations
/// give `StorageUnavailable`. A refused dot proof stops before the cross
/// proof. Other classifications combine under [`Classification::zip`].
pub fn represented_vector_dot_cross(
    first: &[AlgebraicRootRepresentation; 2],
    second: &[AlgebraicRootRepresentation; 2],
) -> Classification<[AlgebraicRootRepresentation; 2]> {
    if crate::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    if !first
        .iter()
        .chain(second)
        .all(AlgebraicRootRepresentation::has_valid_local_evidence)
    {
        return Classification::Uncertain(UncertaintyReason::Unsupported);
    }
    if let [Some(first_x), Some(first_y), Some(second_x), Some(second_y)] = [
        first[0].exact_point_witness(),
        first[1].exact_point_witness(),
        second[0].exact_point_witness(),
        second[1].exact_point_witness(),
    ] {
        let point = |value: Real| {
            crate::classification::coefficient_storage(
                AlgebraicRootRepresentation::from_exact_value(&value),
            )
        };
        return coordinate_pair(point(first_x * second_x + first_y * second_y), || {
            point(first_x * second_y - first_y * second_x)
        });
    }
    if let [Some(second_x), Some(second_y)] = [
        second[0].exact_point_witness(),
        second[1].exact_point_witness(),
    ] {
        let negative_x = -second_x;
        return coordinate_pair(
            represented_affine_coordinate(
                &[(&first[0], second_x), (&first[1], second_y)],
                &Real::zero(),
            ),
            || {
                represented_affine_coordinate(
                    &[(&first[0], second_y), (&first[1], &negative_x)],
                    &Real::zero(),
                )
            },
        );
    }
    if let [Some(first_x), Some(first_y)] = [
        first[0].exact_point_witness(),
        first[1].exact_point_witness(),
    ] {
        let negative_y = -first_y;
        return coordinate_pair(
            represented_affine_coordinate(
                &[(&second[0], first_x), (&second[1], first_y)],
                &Real::zero(),
            ),
            || {
                represented_affine_coordinate(
                    &[(&second[0], &negative_y), (&second[1], first_x)],
                    &Real::zero(),
                )
            },
        );
    }
    let (sources, coordinates) = match build_tensor_coordinates(first, second) {
        Ok(basis) => basis,
        Err(reason) => return Classification::Uncertain(reason),
    };
    let [first_x, first_y, second_x, second_y]: [DenseTensorPolynomial; 4] = coordinates
        .try_into()
        .expect("the represented vector basis retains all four coordinates");
    let dot = crate::decided!(
        checked_tensor_row(
            first_x
                .multiply(&second_x)
                .and_then(|xx| xx.add(&first_y.multiply(&second_y)?))
        )
        .into()
    );
    let cross = crate::decided!(
        checked_tensor_row(
            first_x
                .multiply(&second_y)
                .and_then(|xy| xy.subtract(&first_y.multiply(&second_x)?))
        )
        .into()
    );
    coordinate_pair(represented_dense_value(&dot, &sources), || {
        represented_dense_value(&cross, &sources)
    })
}

/// Set by [`represented_zero_offset_unit_scales`] for the identity.
pub const POSITIVE_UNIT_SCALE: u8 = 1;
/// Set by [`represented_zero_offset_unit_scales`] for negation.
pub const NEGATIVE_UNIT_SCALE: u8 = 2;

/// Proves `right = sign * left` directly from already validated polynomial
/// and isolator evidence. Proportional defining polynomials describe the same
/// root set, while the equal or reflected one-root intervals select the same
/// sheet. This avoids rerunning a Sturm common-root proof for representations
/// produced by an exact identity or negation.
fn represented_structural_unit_scale(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
    sign: i8,
) -> bool {
    if left.polynomial_coefficients.len() != right.polynomial_coefficients.len() {
        return false;
    }
    let (expected_lower, expected_upper) = if sign > 0 {
        (left.interval.lower.clone(), left.interval.upper.clone())
    } else {
        (-left.interval.upper.clone(), -left.interval.lower.clone())
    };
    if strict_compare_reals(&expected_lower, &right.interval.lower) != Some(Ordering::Equal)
        || strict_compare_reals(&expected_upper, &right.interval.upper) != Some(Ordering::Equal)
    {
        return false;
    }

    let left_leading = left.polynomial_coefficients.last().unwrap();
    let right_leading = right.polynomial_coefficients.last().unwrap();
    let degree = left.polynomial_coefficients.len() - 1;
    let transformed_leading = if sign < 0 && !degree.is_multiple_of(2) {
        -left_leading
    } else {
        left_leading.clone()
    };
    let same_support = left
        .polynomial_coefficients
        .iter()
        .zip(&right.polynomial_coefficients)
        .enumerate()
        .all(|(power, (left_coefficient, right_coefficient))| {
            let transformed = if sign < 0 && !power.is_multiple_of(2) {
                -left_coefficient
            } else {
                left_coefficient.clone()
            };
            strict_compare_reals(
                &(transformed * right_leading),
                &(right_coefficient * &transformed_leading),
            ) == Some(Ordering::Equal)
        });
    // Reflection exchanges endpoint inclusion. The complete affine path
    // refines or materializes an endpoint root before transporting it.
    same_support
        && (sign > 0
            || crate::algebraic::algebraic_root_interval_endpoints_are_roots(
                left,
                PredicatePolicy::STRICT,
            ) == Some(false))
}

/// Seek certificates of `right = scale * left` for upstream-isolated
/// roots. Combine [`POSITIVE_UNIT_SCALE`] and [`NEGATIVE_UNIT_SCALE`]
/// in a bit mask. A selected zero can admit both signs, as required for
/// axial quarter turns. A decided empty mask proves neither relation
/// and does not rule them out. Reflection at a partition endpoint uses
/// the ownership-aware affine transform.
///
/// Invalid local evidence gives `Unsupported`. A refused proof discards
/// any partial mask and returns `StorageUnavailable` or `BudgetExhausted`.
pub fn represented_zero_offset_unit_scales(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
) -> Classification<u8> {
    finish_coordinates(unit_scale_proof(left, right).into())
}

/// Certify the signs relating two selected coordinates without publishing
/// a partial mask after a refused comparison, reflection or affine proof.
fn unit_scale_proof(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
) -> Result<u8, UncertaintyReason> {
    if crate::work_budget::exhaustion().is_some() {
        return Err(UncertaintyReason::BudgetExhausted);
    }
    if !left.has_valid_local_evidence() || !right.has_valid_local_evidence() {
        return Err(UncertaintyReason::Unsupported);
    }
    if let (Some(left), Some(right)) = (left.exact_point_witness(), right.exact_point_witness()) {
        let mut scales = 0;
        if strict_compare_reals(left, right) == Some(Ordering::Equal) {
            scales |= POSITIVE_UNIT_SCALE;
        }
        if strict_compare_reals(&(-left), right) == Some(Ordering::Equal) {
            scales |= NEGATIVE_UNIT_SCALE;
        }
        return Ok(scales);
    }

    // A unique zero can be selected without a point witness. Check its
    // ownership before a structural equality shortcut returns a single bit.
    if left.polynomial_coefficients[0].zero_status() != ZeroKnowledge::NonZero
        && crate::algebraic::represented_root_sign_admitted(left, PredicatePolicy::STRICT)
            == Some(Ordering::Equal)
        && crate::algebraic::represented_root_sign_admitted(right, PredicatePolicy::STRICT)
            == Some(Ordering::Equal)
    {
        return Ok(POSITIVE_UNIT_SCALE | NEGATIVE_UNIT_SCALE);
    }

    let mut scales = 0;
    if left == right || represented_structural_unit_scale(left, right, 1) {
        scales |= POSITIVE_UNIT_SCALE;
    }
    if represented_structural_unit_scale(left, right, -1) {
        scales |= NEGATIVE_UNIT_SCALE;
    }
    if scales != 0 {
        return Ok(scales);
    }

    if strict_order_for_proof(left, right)? == Some(Ordering::Equal) {
        scales |= POSITIVE_UNIT_SCALE;
    }
    let reflected = crate::transform_algebraic_root_affine(
        left,
        Real::from(-1_i8),
        Real::zero(),
        crate::PredicatePolicy::STRICT,
    );
    match reflected.status {
        AlgebraicRootAffineTransformStatus::StorageUnavailable => {
            return Err(UncertaintyReason::StorageUnavailable);
        }
        AlgebraicRootAffineTransformStatus::BudgetExhausted => {
            return Err(UncertaintyReason::BudgetExhausted);
        }
        _ => {}
    }
    if let Some(image) = &reflected.representation
        && strict_order_for_proof(image, right)? == Some(Ordering::Equal)
    {
        scales |= NEGATIVE_UNIT_SCALE;
    }
    if scales != 0 {
        return Ok(scales);
    }

    if let Some(relation) = algebraic_root_affine_relation(left, right)?
        && strict_compare_reals(&relation.offset, &Real::zero()) == Some(Ordering::Equal)
    {
        if strict_compare_reals(&relation.scale, &Real::one()) == Some(Ordering::Equal) {
            scales |= POSITIVE_UNIT_SCALE;
        }
        if strict_compare_reals(&relation.scale, &Real::from(-1_i8)) == Some(Ordering::Equal) {
            scales |= NEGATIVE_UNIT_SCALE;
        }
    }
    Ok(scales)
}

/// Counterclockwise rotation about the origin, in multiples of π/2.
/// Each variant gives the image of a vector `(x, y)`.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum QuarterTurns {
    /// Keep `(x, y)`.
    Zero,
    /// Rotate to `(−y, x)`.
    One,
    /// Negate both coordinates to obtain `(−x, −y)`.
    Two,
    /// Rotate to `(y, −x)`.
    Three,
}

/// Seek a signed permutation proving that `second` is a rotation of `first`.
///
/// Coordinates must be upstream-isolated scalars with replayable evidence.
/// No unit-length assumption is needed. Try zero and two turns before
/// swapping the axes for one and three turns. A selected zero admits
/// both signs, so two zero vectors return [`QuarterTurns::Zero`].
/// `Decided(None)` means no rotation was certified, leaving a general
/// dot and cross product available. Invalid local evidence is unsupported.
/// A refused proof or exhausted work budget stops before the next axis.
/// Scalar arithmetic and report copies may still allocate.
pub fn represented_quarter_turns(
    first: &[AlgebraicRootRepresentation; 2],
    second: &[AlgebraicRootRepresentation; 2],
) -> Classification<Option<QuarterTurns>> {
    let scales = represented_zero_offset_unit_scales;
    let direct_x = crate::decided!(scales(&first[0], &second[0]));
    let direct_y = crate::decided!(scales(&first[1], &second[1]));
    let common = direct_x & direct_y;
    if common & POSITIVE_UNIT_SCALE != 0 {
        return Classification::Decided(Some(QuarterTurns::Zero));
    }
    if common & NEGATIVE_UNIT_SCALE != 0 {
        return Classification::Decided(Some(QuarterTurns::Two));
    }
    let x_from_y = crate::decided!(scales(&first[1], &second[0]));
    let y_from_x = crate::decided!(scales(&first[0], &second[1]));
    Classification::Decided(
        if x_from_y & NEGATIVE_UNIT_SCALE != 0 && y_from_x & POSITIVE_UNIT_SCALE != 0 {
            Some(QuarterTurns::One)
        } else if x_from_y & POSITIVE_UNIT_SCALE != 0 && y_from_x & NEGATIVE_UNIT_SCALE != 0 {
            Some(QuarterTurns::Three)
        } else {
            None
        },
    )
}

/// Copy the selected axes, optionally appending one radical. Reserve
/// the complete list before retaining the equations and their provenance.
fn tensor_source_list(
    sources: &[AlgebraicRootRepresentation],
    radical: Option<&AlgebraicRootRepresentation>,
) -> Result<Vec<AlgebraicRootRepresentation>, UncertaintyReason> {
    let mut axes =
        crate::integer_interpolation::reserved_row(sources.len() + usize::from(radical.is_some()))
            .map_err(|_| UncertaintyReason::StorageUnavailable)?;
    for source in sources.iter().chain(radical) {
        retain_tensor_source(&mut axes, source)
            .map_err(|_| UncertaintyReason::StorageUnavailable)?;
    }
    Ok(axes)
}

/// Substitute proven affine relations in the ordered source tuple before
/// projection. Preserve the retained root and its correlation with every
/// removed axis. Missing or disproved evidence and wrong rank give
/// `Unsupported`. Unresolved source evidence gives `Predicate`. Work or
/// storage denial stops comparison and substitution without a partial basis.
pub fn dense_substitute_affinely_related_sources(
    mut polynomial: DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
) -> Result<(DenseTensorPolynomial, Vec<AlgebraicRootRepresentation>), UncertaintyReason> {
    let replay = if polynomial.dimensions().len() == sources.len() {
        replay_tensor_sources(sources)
    } else {
        Err(UncertaintyReason::Unsupported)
    };
    crate::work_budget::check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
    replay?;
    let mut sources = tensor_source_list(sources, None)?;
    'next_relation: loop {
        for retained in 0..sources.len() {
            for removed in retained + 1..sources.len() {
                let relation = if sources[retained] == sources[removed]
                    || strict_order_for_proof(&sources[retained], &sources[removed])?
                        == Some(Ordering::Equal)
                {
                    Some(crate::AlgebraicRootAffineRelation {
                        scale: Real::one(),
                        offset: Real::zero(),
                    })
                } else {
                    algebraic_root_affine_relation(&sources[retained], &sources[removed])?
                };
                let Some(relation) = relation else {
                    continue;
                };
                polynomial = polynomial
                    .substitute_affine_axis(retained, removed, &relation.scale, &relation.offset)
                    .ok_or(UncertaintyReason::StorageUnavailable)?;
                sources.remove(removed);
                continue 'next_relation;
            }
        }
        break;
    }
    crate::work_budget::check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
    Ok((polynomial, sources))
}

/// Returns the sign of every value in an interval when certified by STRICT
/// predicates or by more precision on a structurally nonzero endpoint.
pub fn dense_strict_interval_sign(value: &RealInterval) -> Option<RealSign> {
    // Hyperlimit's ordinary STRICT scalar predicate deliberately stops at its
    // fixed refinement budget. Interval endpoints can independently carry a
    // structural nonzero certificate, however, so asking Hyperreal for more
    // precision is still an exact sign proof rather than an equality policy.
    // This is substantially smaller than projecting a recursive algebraic
    // norm for tiny but already-known-nonzero endpoint values.
    let certified_nonzero_sign = |value: &Real| {
        (value.zero_status() == ZeroKnowledge::NonZero)
            .then(|| {
                value
                    .immediate_sign()
                    .or_else(|| value.certified_sign_until(-4096).sign())
            })
            .flatten()
            .filter(|sign| *sign != RealSign::Zero)
    };
    let upper_sign =
        strict_real_sign(&value.upper).or_else(|| certified_nonzero_sign(&value.upper));
    let lower_sign =
        strict_real_sign(&value.lower).or_else(|| certified_nonzero_sign(&value.lower));
    if upper_sign == Some(RealSign::Negative) {
        Some(RealSign::Negative)
    } else if lower_sign == Some(RealSign::Positive) {
        Some(RealSign::Positive)
    } else if value.lower.zero_status() == ZeroKnowledge::Zero
        && value.upper.zero_status() == ZeroKnowledge::Zero
    {
        Some(RealSign::Zero)
    } else {
        None
    }
}

/// Enclose a polynomial with exactly one tensor axis per selected root.
/// Use the empty tuple for a rank-zero scalar. The caller proves each
/// source isolator. Replay checks local evidence even for a stored zero.
/// Horner evaluation borrows the coefficient grid. A nonzero grid needs
/// one interval per axis in addition to scalar arithmetic storage.
/// Every source is checked. Only axes with positive degree need a
/// recursive frame, at most log₂ of the stored coefficient count.
///
/// An incompatible shape, conflicting witness, refuted source or missing
/// arithmetic bound gives `Unsupported`. Unresolved source replay gives
/// `Predicate`. Refused interval storage gives `StorageUnavailable` and
/// denied work gives `BudgetExhausted`. A failed query supplies no sign.
pub fn dense_polynomial_interval(
    polynomial: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    options: DenseIntervalOptions<'_>,
) -> Result<RealInterval, UncertaintyReason> {
    dense_interval_over_axes(polynomial, polynomial.dimensions(), sources, options)
}

/// Encloses a two-radical expression on its positive square-root branches at
/// a represented root tuple, with optional real witnesses for the sources and
/// outward rounding as in [`dense_polynomial_interval`]. The caller supplies
/// real radical generators. All coefficient and radicand ranks must match
/// the source count. Stored-zero terms need no generator enclosure, and
/// a box straddling zero encloses the nonnegative part of a used radicand.
/// A returned box alone therefore does not establish the radicands’ domain.
/// Refused source interval storage yields [`UncertaintyReason::StorageUnavailable`].
/// Incompatible ranks, conflicting evidence or unavailable arithmetic
/// yield [`UncertaintyReason::Unsupported`]. Source replay and work denial
/// follow [`dense_polynomial_interval`].
pub fn dense_two_positive_square_root_interval(
    expression: &TwoSquareRootExpression<DenseTensorPolynomial>,
    first_speed_squared: &DenseTensorPolynomial,
    second_speed_squared: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    options: DenseIntervalOptions<'_>,
) -> Result<RealInterval, UncertaintyReason> {
    // An inactive term can skip arithmetic, but still belongs to this tuple’s ring.
    if [
        &expression.first,
        &expression.second,
        &expression.product,
        first_speed_squared,
        second_speed_squared,
    ]
    .into_iter()
    .any(|input| input.dimensions().len() != sources.len())
    {
        return Err(UncertaintyReason::Unsupported);
    }
    let interval = |polynomial| dense_polynomial_interval(polynomial, sources, options);
    let radicands = [first_speed_squared, second_speed_squared];
    let mut roots: [Option<RealInterval>; 2] = [None, None];
    let mut value = interval(&expression.rational)?;
    for (coefficient, mask) in [
        (&expression.first, 1),
        (&expression.second, 2),
        (&expression.product, 3),
    ] {
        if dense_tensor_is_stored_zero(coefficient) {
            continue;
        }
        let mut term = interval(coefficient)?;
        for (index, radicand) in radicands.iter().enumerate() {
            if mask & (1 << index) != 0 {
                let root = match &roots[index] {
                    Some(root) => root,
                    None => roots[index].insert(
                        interval(radicand)?
                            .nonnegative_square_root(options.coefficient_precision)
                            .ok_or(UncertaintyReason::Unsupported)?,
                    ),
                };
                term = term.multiply(root).ok_or(UncertaintyReason::Unsupported)?;
            }
        }
        value = value.add(&term);
    }
    finish_dense_interval(value)
}

/// Enclose `rational + radical * sqrt(radicand)` on the positive branch.
/// The three tensors use [`dense_polynomial_interval`] with the same
/// source order, bounds and failure rules. A box straddling zero uses
/// its nonnegative part. This does not prove the real domain at the
/// selected tuple. Use [`dense_positive_square_root_sum_sign`] for that
/// decision. A missing real square root or product gives `Unsupported`.
pub fn dense_positive_square_root_interval(
    rational: &DenseTensorPolynomial,
    radical: &DenseTensorPolynomial,
    radicand: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    options: DenseIntervalOptions<'_>,
) -> Result<RealInterval, UncertaintyReason> {
    let interval = |polynomial| dense_polynomial_interval(polynomial, sources, options);
    let speed = interval(radicand)?
        .nonnegative_square_root(options.coefficient_precision)
        .ok_or(UncertaintyReason::Unsupported)?;
    finish_dense_interval(
        interval(rational)?.add(
            &interval(radical)?
                .multiply(&speed)
                .ok_or(UncertaintyReason::Unsupported)?,
        ),
    )
}

/// Combines the signs of two terms on the same positive-root sheet: a zero
/// term defers to the other, equal signs agree, and opposite signs are undecided.
pub fn same_positive_root_sheet_signs(first: RealSign, second: RealSign) -> Option<RealSign> {
    match (first, second) {
        (RealSign::Zero, sign) | (sign, RealSign::Zero) => Some(sign),
        (first, second) if first == second => Some(first),
        _ => None,
    }
}

/// The approximation protocol of a predicate evaluation context.
///
/// A context may select the `APPROXIMATE_512` terminal for an operation while
/// a strict pass temporarily forbids consuming it. Exact constructions consult
/// these facts and report every approximate decision they consume.
pub trait ApproximationPolicy {
    /// Whether the operation selected the `APPROXIMATE_512` terminal, even if
    /// a strict pass currently forbids consuming it.
    fn selects_approximate_512(&self) -> bool;
    /// Whether an approximate terminal decision may be consumed now.
    fn permits_approximate_512(&self) -> bool;
    /// Records that an approximate terminal decision was consumed.
    fn observe_approximate_512(&self);
}

/// First seek a strict sign. If the policy permits a terminal comparison,
/// replay local evidence and sign the explicit witness or both enclosure bounds.
/// Bounds must agree. Record one receipt when a consumed decision is approximate.
/// A refused strict comparison returns [`UncertaintyReason::StorageUnavailable`]
/// without consulting the approximate terminal or recording a receipt.
pub fn represented_policy_sign(
    value: &AlgebraicRootRepresentation,
    policy: &impl ApproximationPolicy,
) -> Classification<RealSign> {
    match represented_strict_sign(value) {
        Classification::Uncertain(UncertaintyReason::Predicate) => {}
        result => return result,
    }
    if !policy.permits_approximate_512() {
        return Classification::Uncertain(UncertaintyReason::Predicate);
    }
    if !value.has_valid_local_evidence() {
        return Classification::Uncertain(UncertaintyReason::Predicate);
    }
    let scalar_order = |x: &Real| match hyperlimit::compare_reals(
        x,
        &Real::zero(),
        PredicatePolicy::APPROXIMATE_512,
    ) {
        hyperlimit::PredicateOutcome::Decided {
            value, certainty, ..
        } => Some((value, certainty == hyperlimit::Certainty::Approximate)),
        hyperlimit::PredicateOutcome::Unknown { .. } => None,
    };
    let result = if let Some(point) = value.exact_point_witness() {
        scalar_order(point)
    } else {
        scalar_order(&value.interval.lower).and_then(|(lower, lower_approximate)| {
            let (upper, upper_approximate) = scalar_order(&value.interval.upper)?;
            (lower == upper).then_some((lower, lower_approximate || upper_approximate))
        })
    };
    let Some((order, approximate)) = result else {
        return Classification::Uncertain(UncertaintyReason::Predicate);
    };
    if approximate {
        policy.observe_approximate_512();
    }
    Classification::Decided(match order {
        Ordering::Less => RealSign::Negative,
        Ordering::Equal => RealSign::Zero,
        Ordering::Greater => RealSign::Positive,
    })
}

/// Decides the sign of a reduced dense polynomial at a selected source tuple
/// by refining the source isolators.
///
/// `value` is `polynomial` with an appended unit output axis. Each refinement
/// first tries a certified tensor-interval sign. Fixed sources still admit
/// tighter dyadic bounds through the 512-step round. STRICT can continue past
/// that round while the source isolators progress. When they stop progressing
/// it also tries exact point substitution and a remaining singleton-root sign.
/// A reached work limit yields
/// budget exhaustion before a terminal sign can be consumed. An
/// `APPROXIMATE_512` operation stops at 512 refinement steps, where it either
/// consumes the approximate terminal or, inside a strict pass, reports the
/// sign as undecided for the outer replay. A refused two-root proof
/// table, enclosure row or image comparison stops before further refinement, a global
/// image fallback or a terminal sign.
pub fn dense_tuple_sign_by_refinement(
    polynomial: &DenseTensorPolynomial,
    value: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    policy: &impl ApproximationPolicy,
) -> Classification<RealSign> {
    if crate::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    if polynomial.dimensions().len() != sources.len()
        || value.dimensions().split_last() != Some((&1, polynomial.dimensions()))
    {
        return Classification::Uncertain(UncertaintyReason::Unsupported);
    }
    if let Err(reason) = replay_tensor_sources(sources) {
        return Classification::Uncertain(reason);
    }
    // Both representations drive decisions. Copies from the normal lifting
    // path agree structurally. Independently built coefficients may need a
    // scalar proof before the image can stand for the requested polynomial.
    for (source, lifted) in polynomial.coefficients().iter().zip(value.coefficients()) {
        if source != lifted {
            match strict_compare_reals(source, lifted) {
                Some(Ordering::Equal) => {}
                Some(_) => return Classification::Uncertain(UncertaintyReason::Unsupported),
                None => return Classification::Uncertain(UncertaintyReason::Predicate),
            }
        }
    }
    let mut previous = None;
    let mut refinement_steps = 0_usize;
    let mut two_root_proof_attempted = false;
    loop {
        let refined = crate::decided!(refine_source_tuple(sources, refinement_steps));
        if crate::work_budget::exhaustion().is_some() {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        let progressed = previous.as_ref() != Some(&refined);
        let coefficient_bits = refinement_steps.max(64).min(i32::MAX as usize) as i32;
        let coefficient_precision = -coefficient_bits;
        if !progressed && refinement_steps <= 64 {
            // The last attempt already used the same sources and 64-bit bounds.
            refinement_steps *= 2;
            continue;
        }
        let enclosure = crate::decided!(optional_dense_interval(dense_image_interval(
            value,
            &refined,
            DenseIntervalOptions {
                coefficient_precision: Some(coefficient_precision),
                ..Default::default()
            },
        )));
        if let Some(sign) = enclosure.as_ref().and_then(dense_strict_interval_sign) {
            return Classification::Decided(sign);
        }
        let bounded_terminal = policy.selects_approximate_512() && refinement_steps == 512;
        // Both passes of APPROXIMATE_512 use interval certification through
        // the terminal. STRICT can additionally promote the algebraic image.
        // Two independently selected roots admit a Sturm-Tarski proof in the
        // local field of one of them, which settles even an exact zero
        // without the global tensor image below. Try it once, at the first
        // round that would otherwise build that image.
        if !policy.selects_approximate_512()
            && !two_root_proof_attempted
            && let [_, _] = sources
        {
            two_root_proof_attempted = true;
            let sign =
                crate::algebraic_fiber::dense_sign_at_two_selected_roots(polynomial, sources);
            if crate::work_budget::exhaustion().is_some() {
                return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
            }
            use crate::algebraic_fiber::AlgebraicFieldError;
            match sign {
                Ok(Some(sign)) => {
                    return Classification::Decided(match sign {
                        Ordering::Less => RealSign::Negative,
                        Ordering::Equal => RealSign::Zero,
                        Ordering::Greater => RealSign::Positive,
                    });
                }
                Err(AlgebraicFieldError::StorageUnavailable) => {
                    return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
                }
                Err(AlgebraicFieldError::BudgetExhausted) => {
                    return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
                }
                Ok(None) | Err(_) => {}
            }
        }
        if !policy.selects_approximate_512() {
            match represented_dense_value_with_coefficient_precision(
                value,
                &refined,
                coefficient_precision,
            ) {
                Classification::Decided(image) => {
                    let sign = represented_strict_sign(&image);
                    if crate::work_budget::exhaustion().is_some() {
                        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
                    }
                    if sign != Classification::Uncertain(UncertaintyReason::Predicate) {
                        return sign;
                    }
                }
                Classification::Uncertain(reason)
                    if reason.is_resource_failure() || reason == UncertaintyReason::Unsupported =>
                {
                    return Classification::Uncertain(reason);
                }
                Classification::Uncertain(_) => {}
            }
        }
        if bounded_terminal && policy.permits_approximate_512() && enclosure.is_some() {
            policy.observe_approximate_512();
            return Classification::Decided(RealSign::Zero);
        }
        if bounded_terminal {
            return Classification::Uncertain(UncertaintyReason::Predicate);
        }
        if !progressed && refinement_steps >= 512 {
            return match sign_at_selected_tuple(polynomial, &refined) {
                Ok(Some(Ordering::Less)) => Classification::Decided(RealSign::Negative),
                Ok(Some(Ordering::Equal)) => Classification::Decided(RealSign::Zero),
                Ok(Some(Ordering::Greater)) => Classification::Decided(RealSign::Positive),
                Ok(None) => Classification::Uncertain(UncertaintyReason::Predicate),
                Err(reason) => Classification::Uncertain(reason),
            };
        }
        previous = Some(refined);
        refinement_steps = if refinement_steps == 0 {
            4
        } else if let Some(next) = refinement_steps.checked_mul(2) {
            next
        } else {
            return Classification::Uncertain(UncertaintyReason::Predicate);
        };
    }
}

/// Certifies that a represented value is nonzero.
fn represented_value_nonzero(
    value: Classification<AlgebraicRootRepresentation>,
) -> Classification<()> {
    let value = match value {
        Classification::Decided(value) => value,
        uncertain => return uncertain.map(|_| ()),
    };
    match crate::decided!(represented_strict_sign(&value)) {
        RealSign::Positive | RealSign::Negative => Classification::Decided(()),
        RealSign::Zero => Classification::Uncertain(UncertaintyReason::Boundary),
    }
}

/// Certifies that a dense tensor value is nonzero at a represented root tuple.
fn represented_dense_nonzero(
    polynomial: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
) -> Classification<()> {
    represented_value_nonzero(represented_dense_value_refined(polynomial, sources))
}

/// Verify r² = S at the supplied selections before a squared quotient relation is used.
/// Reduction by each source equation may settle the residual for every conjugate.
/// Otherwise the isolators select the sign at this tuple, including dependent roots.
/// A refused source, reduction or substitution row stops before fallback.
/// Only the final image fallback calls `lift_residual` to append the unit output axis.
fn validate_nested_radical(
    discriminant: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    radical: &AlgebraicRootRepresentation,
    lift_residual: impl FnOnce(&DenseTensorPolynomial) -> Option<DenseTensorPolynomial>,
) -> Classification<()> {
    let axes = match tensor_source_list(sources, Some(radical)) {
        Ok(axes) => axes,
        Err(reason) => return Classification::Uncertain(reason),
    };
    // The caller has checked the discriminant's rank and trailing unit
    // axis. The square and subtraction therefore have compatible ranks.
    // Failure to materialize the padded residual is a storage refusal.
    let Some(residual) = DenseTensorPolynomial::from_axis_polynomial(
        axes.len(),
        sources.len(),
        &[Real::zero(), Real::zero(), Real::one()],
    )
    .and_then(|square| square.subtract(discriminant)) else {
        return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
    };
    let Some(copy) = try_clone_dense_tensor(&residual) else {
        return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
    };
    let reduced = match reduce_source_axes(copy, &axes, 0) {
        Ok(reduced) => reduced,
        Err(reason) if reason.is_resource_failure() => return Classification::Uncertain(reason),
        Err(_) => residual,
    };
    let coefficients = reduced.coefficients();
    let agrees = if coefficients[1..].iter().all(Real::definitely_zero) {
        strict_real_sign(&coefficients[0]).map(|sign| sign == RealSign::Zero)
    } else {
        match sign_at_selected_tuple(&reduced, &axes) {
            Err(reason) => return Classification::Uncertain(reason),
            Ok(Some(order)) => Some(order == Ordering::Equal),
            Ok(None) => {
                let Some(query) = lift_residual(&reduced) else {
                    // Appending a unit axis preserves the validated coefficient count.
                    return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
                };
                match represented_dense_value_refined(&query, &axes) {
                    Classification::Decided(value) => {
                        Some(crate::decided!(represented_strict_sign(&value)) == RealSign::Zero)
                    }
                    Classification::Uncertain(reason) => return Classification::Uncertain(reason),
                }
            }
        }
    };
    match agrees {
        Some(true) => Classification::Decided(()),
        Some(false) => Classification::Uncertain(UncertaintyReason::Unsupported),
        None => Classification::Uncertain(UncertaintyReason::Predicate),
    }
}

/// Materializes `(A + branch*B*sqrt(S)) / (C + branch*D*sqrt(S))`
/// from one retained tensor authority. The supplied signed radical interval
/// selects the authored square-root sheet; the exact squared relation remains
/// independent of that procedural branch choice. The signed radical must satisfy
/// its squared equation at the supplied sources. A proved mismatch returns
/// `Unsupported`, and an unresolved relation cannot select a quotient. If verifying
/// the squared relation cannot reserve the residual, reduction rows or
/// unit output axis, or either quotient enclosure cannot reserve its source intervals,
/// the result carries `StorageUnavailable`. An exhausted shared work
/// budget takes precedence. All five inputs require one axis per
/// source and a trailing unit axis. Failed working rows for the
/// squared relations or source-free Möbius image give `StorageUnavailable`.
/// The product coefficient limit gives `BudgetExhausted`. The same
/// inputs can be retried.
pub fn represented_tensor_nested_ratio(
    numerator_retained: &DenseTensorPolynomial,
    numerator_candidate: &DenseTensorPolynomial,
    denominator_retained: &DenseTensorPolynomial,
    denominator_candidate: &DenseTensorPolynomial,
    discriminant: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    signed_radical: &AlgebraicRootRepresentation,
) -> Classification<AlgebraicRootRepresentation> {
    if crate::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    if let Err(reason) = replay_tensor_sources(sources)
        .and_then(|()| replay_tensor_sources(std::slice::from_ref(signed_radical)))
    {
        return Classification::Uncertain(reason);
    }
    let rank = sources.len() + 1;
    if [
        numerator_retained,
        numerator_candidate,
        denominator_retained,
        denominator_candidate,
        discriminant,
    ]
    .into_iter()
    .any(|polynomial| {
        polynomial.dimensions().len() != rank || polynomial.dimensions().last() != Some(&1)
    }) {
        return Classification::Uncertain(UncertaintyReason::Unsupported);
    }
    let agreement = validate_nested_radical(
        discriminant,
        sources,
        signed_radical,
        dense_tensor_with_output_axis,
    );
    if crate::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    if let Classification::Uncertain(reason) = agreement {
        return Classification::Uncertain(reason);
    }
    // With no retained tensor axes this is exactly an ordinary Mobius image
    // of the already represented signed radical. Reuse the complete quotient
    // authority instead of maintaining a second transform loop.
    if sources.is_empty() {
        let linear = |a: &DenseTensorPolynomial, b: &DenseTensorPolynomial| {
            checked_tensor_row(DenseTensorPolynomial::from_axis_polynomial(
                2,
                0,
                &[a.coefficients()[0].clone(), b.coefficients()[0].clone()],
            ))
        };
        let numerator = crate::decided!(linear(numerator_retained, numerator_candidate).into());
        let denominator =
            crate::decided!(linear(denominator_retained, denominator_candidate).into());
        return represented_tensor_ratio(
            &numerator,
            &denominator,
            std::slice::from_ref(signed_radical),
        );
    }
    let relation = {
        let output = crate::decided!(
            checked_tensor_row(DenseTensorPolynomial::from_axis_polynomial(
                rank,
                sources.len(),
                &[Real::zero(), Real::one()],
            ))
            .into()
        );
        let residual = |n, d: &DenseTensorPolynomial| {
            let product = checked_tensor_row(d.multiply(&output))?;
            checked_tensor_row(product.subtract(n))
        };
        let retained = crate::decided!(residual(numerator_retained, denominator_retained).into());
        let candidate =
            crate::decided!(residual(numerator_candidate, denominator_candidate).into());
        crate::decided!(nested_relation(&retained, &candidate, discriminant).into())
    };
    for refinement_steps in [0, 4, 8, 16, 32, 64] {
        let refined_sources = crate::decided!(refine_source_tuple(sources, refinement_steps));
        let refined_radical =
            crate::decided!(refine_source_bounds(signed_radical, refinement_steps));
        let (Some(numerator), Some(denominator)) = (
            crate::decided!(optional_dense_interval(represented_tensor_nested_interval(
                numerator_retained,
                numerator_candidate,
                &refined_sources,
                &refined_radical
            ))),
            crate::decided!(optional_dense_interval(represented_tensor_nested_interval(
                denominator_retained,
                denominator_candidate,
                &refined_sources,
                &refined_radical
            ))),
        ) else {
            continue;
        };
        let Some(interval) = numerator.divide(&denominator) else {
            continue;
        };
        match represented_tensor_coordinate(
            &relation,
            &refined_sources,
            &interval.lower,
            &interval.upper,
        ) {
            decided @ Classification::Decided(_) => return decided,
            Classification::Uncertain(reason)
                if reason.is_resource_failure() || reason == UncertaintyReason::Unsupported =>
            {
                return Classification::Uncertain(reason);
            }
            Classification::Uncertain(_) => {}
        }
    }
    if let Classification::Uncertain(reason) =
        represented_value_nonzero(represented_tensor_nested_value_refined(
            denominator_retained,
            denominator_candidate,
            discriminant,
            sources,
            signed_radical,
            128,
            64,
            "represented-nested-denominator-separation",
        ))
    {
        return Classification::Uncertain(reason);
    }
    represented_tensor_coordinate_refined(
        &relation,
        sources,
        128,
        64,
        "represented-nested-ratio-image-separation",
        |refined_sources, refinement_steps, _| {
            let refined_radical =
                crate::decided!(refine_source_bounds(signed_radical, refinement_steps));
            let Some(numerator) =
                crate::decided!(optional_dense_interval(represented_tensor_nested_interval(
                    numerator_retained,
                    numerator_candidate,
                    refined_sources,
                    &refined_radical
                )))
            else {
                return Classification::Decided(None);
            };
            let Some(denominator) =
                crate::decided!(optional_dense_interval(represented_tensor_nested_interval(
                    denominator_retained,
                    denominator_candidate,
                    refined_sources,
                    &refined_radical
                )))
            else {
                return Classification::Decided(None);
            };
            Classification::Decided(numerator.divide(&denominator))
        },
    )
}

/// Reduce a single-source quotient under STRICT. Return the common
/// factor alongside both quotients so the caller can exclude its zeros
/// on the selected branch. A declined algebraic proof permits the
/// unreduced tensor path. A refused row stops this attempt.
fn reduced_tensor_ratio_rows(
    numerator: &[Real],
    denominator: &[Real],
) -> Classification<Option<[Vec<Real>; 3]>> {
    use crate::curve_resultant::divide_polynomial_for_proof;
    use crate::root_isolation::{SturmError, copy_row, gcd_for_proof};
    let optional = |result: Result<Vec<Real>, SturmError>| match result {
        Ok(row) => Classification::Decided(Some(row)),
        Err(SturmError::StorageUnavailable) => {
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        }
        Err(_) => Classification::Decided(None),
    };
    let gcd = || {
        gcd_for_proof(
            copy_row(numerator)?,
            copy_row(denominator)?,
            PredicatePolicy::STRICT,
        )
    };
    let Some(common) = crate::decided!(optional(gcd())) else {
        return Classification::Decided(None);
    };
    // Preserve both quotient checks on an ordinary algebraic decline.
    let divide = |row: &[Real]| divide_polynomial_for_proof(copy_row(row)?, &common);
    let n = crate::decided!(optional(divide(numerator)));
    let d = crate::decided!(optional(divide(denominator)));
    Classification::Decided(n.zip(d).map(|(n, d)| [common, n, d]))
}

/// Materialize a quotient at a strictly validated source tuple. Each
/// tensor has one axis per source and a final axis of extent one.
/// A mismatched shape or invalid source gives `Unsupported`.
///
/// The numerator and denominator stay in their common selected-root tensor
/// until the output relation is constructed.  This is important for
/// projective constructions such as a retained line-line intersection: first
/// eliminating the two values independently can discard the cancellation
/// which proves that the denominator is nonzero on the authored tuple.
/// A proved pole of a reduced linear-fractional map returns boundary
/// uncertainty. A cancelled or exhausted scope stops even a constant
/// shortcut. The product in `denominator * z - numerator` observes the
/// coefficient bit limit. Its refusal gives `BudgetExhausted`. A failed
/// reservation for a GCD input, quotient, common factor, output axis,
/// product, padded difference or source interval row gives `StorageUnavailable`. Scalar
/// arithmetic and normalization can still allocate independently.
pub fn represented_tensor_ratio(
    numerator: &DenseTensorPolynomial,
    denominator: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
) -> Classification<AlgebraicRootRepresentation> {
    if crate::work_budget::exhaustion().is_some() {
        return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
    }
    if let Err(reason) = replay_tensor_sources(sources) {
        return Classification::Uncertain(reason);
    }
    let rank = sources.len() + 1;
    if [numerator, denominator].into_iter().any(|polynomial| {
        polynomial.dimensions().len() != rank || polynomial.dimensions().last() != Some(&1)
    }) {
        return Classification::Uncertain(UncertaintyReason::Unsupported);
    }
    // A rank-one tensor quotient is an ordinary rational function of one
    // selected algebraic root. Cancel its exact polynomial content before
    // invoking the general tensor-image eliminator. Recursive procedural
    // geometry commonly arrives as `L(alpha) * H(alpha) / H(alpha)`; exposing
    // the affine/Mobius image avoids manufacturing a high-degree resultant
    // for a value already carried by the source field.
    if sources.len() == 1
        && let Some([common, numerator, denominator]) = crate::decided!(reduced_tensor_ratio_rows(
            numerator.coefficients(),
            denominator.coefficients(),
        ))
    {
        if common.len() > 1 {
            let Some(common) = DenseTensorPolynomial::from_axis_polynomial(2, 0, &common) else {
                return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
            };
            if let Classification::Uncertain(reason) = represented_dense_nonzero(&common, sources) {
                return Classification::Uncertain(reason);
            }
        }
        if numerator.len() == 1
            && denominator.len() == 1
            && let Ok(value) = &numerator[0] / &denominator[0]
        {
            return crate::classification::coefficient_storage(
                AlgebraicRootRepresentation::from_exact_value(&value),
            );
        }
        if numerator.len() <= 2 && denominator.len() <= 2 {
            let report = transform_algebraic_root_mobius(
                &sources[0],
                numerator.get(1).cloned().unwrap_or_else(Real::zero),
                numerator.first().cloned().unwrap_or_else(Real::zero),
                denominator.get(1).cloned().unwrap_or_else(Real::zero),
                denominator.first().cloned().unwrap_or_else(Real::zero),
                PredicatePolicy::STRICT,
            );
            if report.status == AlgebraicRootMobiusTransformStatus::Transformed
                && let Some(representation) = report.representation
            {
                return Classification::Decided(representation);
            }
            match report.status {
                AlgebraicRootMobiusTransformStatus::CertifiedZeroDenominator => {
                    return Classification::Uncertain(UncertaintyReason::Boundary);
                }
                AlgebraicRootMobiusTransformStatus::StorageUnavailable => {
                    return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
                }
                AlgebraicRootMobiusTransformStatus::BudgetExhausted => {
                    return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
                }
                _ => {}
            }
        }
    }
    // The appended output axis is valid for every admitted input.
    // Multiplication and subtraction have equal ranks. Only multiplication
    // can also stop on a work limit, including coefficient growth.
    let Some(output) = DenseTensorPolynomial::from_axis_polynomial(
        rank,
        sources.len(),
        &[Real::zero(), Real::one()],
    ) else {
        return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
    };
    let Some(relation) = denominator
        .multiply(&output)
        .and_then(|product| product.subtract(numerator))
    else {
        return Classification::Uncertain(if crate::work_budget::exhaustion().is_some() {
            UncertaintyReason::BudgetExhausted
        } else {
            UncertaintyReason::StorageUnavailable
        });
    };
    for refinement_steps in [0, 4, 8, 16, 32, 64, 128] {
        let refined_sources = crate::decided!(refine_source_tuple(sources, refinement_steps));
        let (Some(numerator), Some(denominator)) = (
            crate::decided!(optional_dense_interval(dense_image_interval(
                numerator,
                &refined_sources,
                Default::default()
            ))),
            crate::decided!(optional_dense_interval(dense_image_interval(
                denominator,
                &refined_sources,
                Default::default()
            ))),
        ) else {
            continue;
        };
        let Some(interval) = numerator.divide(&denominator) else {
            continue;
        };
        match represented_tensor_coordinate(
            &relation,
            &refined_sources,
            &interval.lower,
            &interval.upper,
        ) {
            decided @ Classification::Decided(_) => return decided,
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Classification::Uncertain(reason);
            }
            Classification::Uncertain(_) => {}
        }
    }
    if let Classification::Uncertain(reason) = represented_dense_nonzero(denominator, sources) {
        return Classification::Uncertain(reason);
    }
    represented_tensor_coordinate_refined(
        &relation,
        sources,
        256,
        128,
        "represented-ratio-image-separation",
        |refined_sources, _, _| {
            let Some(numerator) = crate::decided!(optional_dense_interval(dense_image_interval(
                numerator,
                refined_sources,
                Default::default()
            ))) else {
                return Classification::Decided(None);
            };
            let Some(denominator) = crate::decided!(optional_dense_interval(dense_image_interval(
                denominator,
                refined_sources,
                Default::default()
            ))) else {
                return Classification::Decided(None);
            };
            Classification::Decided(numerator.divide(&denominator))
        },
    )
}

/// Compare a selected root with an exact scalar under STRICT. If the
/// order remains open, sign the exact difference under `policy`. Refused
/// comparison storage returns [`UncertaintyReason::StorageUnavailable`]
/// before constructing the difference or consuming an approximate sign.
pub fn represented_order_to_real(
    value: &AlgebraicRootRepresentation,
    target: &Real,
    policy: &impl ApproximationPolicy,
) -> Classification<Ordering> {
    match strict_order_for_proof(
        value,
        &crate::decided!(crate::classification::coefficient_storage(
            AlgebraicRootRepresentation::from_exact_value(target)
        )),
    ) {
        Ok(Some(order)) => return Classification::Decided(order),
        Err(reason) => return Classification::Uncertain(reason),
        Ok(None) => {}
    }
    match represented_affine_coordinate(&[(value, &Real::one())], &(-target)) {
        Classification::Decided(difference) => {
            represented_policy_sign(&difference, policy).map(|sign| match sign {
                RealSign::Negative => Ordering::Less,
                RealSign::Zero => Ordering::Equal,
                RealSign::Positive => Ordering::Greater,
            })
        }
        uncertain => uncertain.map(|_| unreachable!("only a decided outcome maps its value")),
    }
}

/// Intersect two lines `a*x + b*y + c = 0` by Cramer's rule on one
/// selected tuple. Each triple is ordered [a, b, c]. Each coefficient
/// needs one axis per isolated source and a final axis of extent one.
/// A wrong shape or rejected source is `Unsupported`. Parallel and
/// coincident lines both lack a unique finite crossing. They give
/// `Predicate`, as does an unresolved quotient.
///
/// Form the shared determinant and both numerators before dividing.
/// Product bit limits, cancellation and exhausted work give
/// `BudgetExhausted`. A refused minor or quotient row gives
/// `StorageUnavailable`. Refusal on x stops before y. Optional
/// low-degree witness compaction can retain the original exact root.
pub fn represented_projective_line_intersection(
    first: [DenseTensorPolynomial; 3],
    second: [DenseTensorPolynomial; 3],
    sources: &[AlgebraicRootRepresentation],
) -> Classification<[AlgebraicRootRepresentation; 2]> {
    if let Err(reason) = check_arithmetic_work() {
        return Classification::Uncertain(reason);
    }
    if first.iter().chain(&second).any(|term| {
        term.dimensions().len() != sources.len() + 1 || term.dimensions().last() != Some(&1)
    }) {
        return Classification::Uncertain(UncertaintyReason::Unsupported);
    }
    let minor = |i: usize, j: usize| {
        let left = checked_tensor_row(first[i].multiply(&second[j]))?;
        let right = checked_tensor_row(second[i].multiply(&first[j]))?;
        checked_tensor_row(left.subtract(&right))
    };
    let denominator = crate::decided!(minor(0, 1).into());
    let x = crate::decided!(minor(1, 2).into());
    let y = crate::decided!(minor(2, 0).into());
    let ratio = |numerator| represented_tensor_ratio(numerator, &denominator, sources);
    let coordinates = match coordinate_pair(ratio(&x), || ratio(&y)) {
        Classification::Decided(pair) => pair,
        Classification::Uncertain(UncertaintyReason::Boundary) => {
            return Classification::Uncertain(UncertaintyReason::Predicate);
        }
        uncertain => return uncertain,
    };
    let compact = coordinates.map(|coordinate| {
        compact_algebraic_root_low_degree_witness(&coordinate).unwrap_or(coordinate)
    });
    finish_coordinates(Classification::Decided(compact))
}

/// Incremental certified refinement of one represented root.
///
/// The caller supplies an upstream isolation proof for the selected root.
/// Opposite endpoint signs permit inexpensive subdivision of that singleton.
/// They alone cannot establish uniqueness for an arbitrary polynomial.
/// Use [`refine_isolated_univariate_polynomial_interval`] to check an untrusted
/// interval. Values over one selected tuple can share this refinement state.
#[derive(Clone, Debug)]
pub struct RepresentedRootRefinement {
    /// Current selection with its defining equation and source indices.
    root: AlgebraicRootRepresentation,
    /// Largest cumulative request that advanced the selection.
    completed_steps: usize,
}

impl RepresentedRootRefinement {
    /// Copy the supplied selection and its evidence for private refinement.
    /// An exhausted scope or refused equation or diagnostic buffer prevents
    /// construction. The caller still owns the original isolation proof.
    pub fn new(root: &AlgebraicRootRepresentation) -> Classification<Self> {
        refine_source_bounds(root, 0).map(|root| Self {
            root,
            completed_steps: 0,
        })
    }

    /// Request only the subdivisions beyond the last completed target.
    /// A smaller request reuses the tightest bracket. A point may finish
    /// early and an inconclusive proof may leave the selection unchanged.
    ///
    /// Denied work or storage leaves the last published selection and
    /// target intact. Retry in a fresh scope to resume from that bracket.
    /// The target counts bisections, without bounding scalar work or memory.
    pub fn refine_to(
        &mut self,
        target_steps: usize,
    ) -> Classification<&AlgebraicRootRepresentation> {
        if crate::work_budget::exhaustion().is_some() {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        let additional_steps = target_steps.saturating_sub(self.completed_steps);
        if additional_steps != 0 {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypersolve",
                "represented-root-refinement",
                "advance",
            );
            if let Some(interval) =
                refine_root_by_sign_change(&self.root, additional_steps, self.completed_steps != 0)
            {
                if crate::work_budget::exhaustion().is_some() {
                    return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
                }
                if interval != self.root.interval {
                    self.root.interval = interval;
                    self.completed_steps = target_steps;
                }
            } else {
                let refined = crate::decided!(refine_source_bounds(&self.root, additional_steps));
                if refined != self.root {
                    self.root = refined;
                    self.completed_steps = target_steps;
                }
            }
        }
        Classification::Decided(&self.root)
    }
}

/// Bisects an isolating interval whose endpoints carry certified opposite
/// signs of the defining polynomial, using only midpoint signs. A sub-bracket
/// of an isolating interval still isolates the same root, so the retained
/// validation stays authoritative. Returns `None` when the endpoint signs are
/// not certified opposites, a split sign is undecided, or a refinement unit is unavailable.
/// Stage only the interval. The owner keeps its equation and checks the
/// work receipt before publication or a general refinement attempt.
/// On the first advance, replay the supplied payload before transporting its
/// upstream isolation proof. Later advances use this owner's private refined clone.
fn refine_root_by_sign_change(
    root: &AlgebraicRootRepresentation,
    steps: usize,
    already_refined: bool,
) -> Option<IsolatedRootInterval> {
    if root.interval.exact_root.is_some() || (!already_refined && !root.has_valid_local_evidence())
    {
        return None;
    }
    let polynomial = &root.polynomial_coefficients;
    let mut lower = root.interval.lower.clone();
    let mut upper = root.interval.upper.clone();
    let mut lower_sign = strict_real_sign(&Real::eval_poly(polynomial, &lower))?;
    let upper_sign = strict_real_sign(&Real::eval_poly(polynomial, &upper))?;
    if lower_sign == RealSign::Zero || upper_sign == RealSign::Zero || lower_sign == upper_sign {
        return None;
    }
    for _ in 0..steps {
        crate::work_budget::consume(crate::work_budget::WorkKind::RootRefinement, 1).ok()?;
        let midpoint = scalar_in_open_interval(&lower, &upper);
        match strict_real_sign(&Real::eval_poly(polynomial, &midpoint))? {
            RealSign::Zero => {
                return Some(IsolatedRootInterval {
                    lower: midpoint.clone(),
                    upper: midpoint.clone(),
                    exact_root: Some(midpoint),
                    distinct_root_count: 1,
                });
            }
            sign if sign == lower_sign => {
                lower = midpoint;
                lower_sign = sign;
            }
            _ => upper = midpoint,
        }
    }
    Some(IsolatedRootInterval {
        lower,
        upper,
        exact_root: None,
        distinct_root_count: 1,
    })
}

/// A scalar strictly inside `(lower, upper)`, preferring a short dyadic
/// rational between certified inner bounds of symbolic endpoints.
/// The caller establishes strict endpoint order. Rational endpoints use their
/// exact average. Otherwise, double the requested dyadic precision until the
/// inner bounds separate, falling back to the exact average if enclosure or
/// further precision is unavailable.
pub fn scalar_in_open_interval(lower: &Real, upper: &Real) -> Real {
    if lower.exact_rational_ref().is_some() && upper.exact_rational_ref().is_some() {
        return Real::average_pair(lower, upper);
    }
    let mut precision = -4_i32;
    loop {
        let (Some([_, inner_lower]), Some([inner_upper, _])) = (
            lower.certified_dyadic_interval(precision),
            upper.certified_dyadic_interval(precision),
        ) else {
            break;
        };
        if inner_lower < inner_upper {
            return Real::average_pair(&Real::new(inner_lower), &Real::new(inner_upper));
        }
        let Some(next_precision) = precision.checked_mul(2) else {
            break;
        };
        precision = next_precision;
    }
    Real::average_pair(lower, upper)
}

/// A selected-field operation could not maintain a requirement of its retained
/// representation, such as a common field or a positive projective denominator.
/// The message describes the operation and carries no work-budget receipt.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FieldInvariantError(
    /// The selected-algebra diagnostic supplied at the point of failure.
    pub String,
);

impl std::fmt::Display for FieldInvariantError {
    /// Forward the diagnostic text unchanged, including any formatter error.
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(&self.0)
    }
}

impl std::error::Error for FieldInvariantError {}

/// Evaluation context for exact constructions over selected algebraic roots.
///
/// The context supplies its approximation protocol, its scalar sign policy,
/// strict and bounded exact predicate passes, and its specialized sign
/// authority for one selected root, which may retain caches of its own.
pub trait SelectedAlgebraContext: ApproximationPolicy + Sized {
    /// Error raised by the context's specialized authorities; construction
    /// invariant failures convert into it.
    type Error: From<FieldInvariantError> + From<hyperreal::Problem>;

    /// The sign of a scalar under this context's policy, recording any
    /// approximate decision it consumes.
    fn real_sign(&self, value: &Real) -> Option<RealSign>;

    /// The same context restricted to certified STRICT decisions.
    fn strict_counterpart(&self) -> Self;

    /// Evaluates `evaluate` inside a pass that forbids approximate terminals.
    fn strict_predicate_pass<T>(&self, evaluate: impl FnOnce() -> T) -> T;

    /// Evaluates `evaluate` inside a bounded exact predicate pass.
    fn bounded_exact_predicate_pass<T>(&self, evaluate: impl FnOnce() -> T) -> T;

    /// Whether a bounded exact predicate pass is active, in which case an
    /// undecided specialized result is reported instead of refined further.
    fn has_bounded_exact_predicate_budget(&self) -> bool;

    /// The sign of a univariate power-basis polynomial at one selected root.
    fn univariate_sign_at_root(
        &self,
        coefficients: &[Real],
        root: &AlgebraicRootRepresentation,
    ) -> Result<Classification<RealSign>, Self::Error>;
}

/// Whether every coefficient is certified zero by STRICT predicates.
fn strict_coefficients_identically_zero(coefficients: &[Real]) -> Classification<bool> {
    let mut uncertain = false;
    for coefficient in coefficients {
        match strict_real_sign(coefficient) {
            Some(RealSign::Zero) => {}
            Some(RealSign::Positive | RealSign::Negative) => {
                return Classification::Decided(false);
            }
            None => uncertain = true,
        }
    }
    if uncertain {
        Classification::Uncertain(UncertaintyReason::RealSign)
    } else {
        Classification::Decided(true)
    }
}

/// Copy a tensor into working storage and determine its sign at the selected roots.
/// A prior work denial returns `BudgetExhausted` before allocation. A failed
/// copy returns `StorageUnavailable` before consulting the root authority.
#[track_caller]
pub fn dense_polynomial_tuple_sign<C: SelectedAlgebraContext>(
    polynomial: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    policy: &C,
) -> Result<Classification<RealSign>, C::Error> {
    if crate::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    let Some(polynomial) = try_clone_dense_tensor(polynomial) else {
        return Ok(Classification::Uncertain(
            UncertaintyReason::StorageUnavailable,
        ));
    };
    dense_polynomial_tuple_sign_owned(polynomial, sources, policy)
}

/// The sign of an owned dense tensor polynomial at a selected root tuple:
/// affine source collapse and reduction, structural zero, multi-source point
/// substitution, the context's single-root authority, then refinement. Resource
/// refusals from the authority end the query and preserve the reason for retry.
/// A refused source copy, affine expansion, modular reduction or point
/// substitution also stops before another authority or approximation.
/// Refinement needs an additional tensor axis. If its working buffers cannot
/// be reserved, the query returns `StorageUnavailable` before refinement.
#[track_caller]
pub fn dense_polynomial_tuple_sign_owned<C: SelectedAlgebraContext>(
    polynomial: DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    policy: &C,
) -> Result<Classification<RealSign>, C::Error> {
    if crate::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    let (polynomial, sources) = match dense_substitute_affinely_related_sources(polynomial, sources)
    {
        Ok(collapse) => collapse,
        Err(reason) => return Ok(Classification::Uncertain(reason)),
    };
    if crate::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    let polynomial = match reduce_source_axes(polynomial, &sources, 0) {
        Ok(reduced) => reduced.compact_coefficients(),
        Err(reason) => return Ok(Classification::Uncertain(reason)),
    };
    match strict_coefficients_identically_zero(polynomial.coefficients()) {
        Classification::Decided(true) => {
            return Ok(Classification::Decided(RealSign::Zero));
        }
        Classification::Decided(false) => {}
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    }
    // Point substitution is a proof attempt, not a replacement for the
    // retained equations. An undecided scalar/field query falls through to
    // the original selected tuple and its image replay.
    if sources.len() > 1 {
        match sign_at_selected_tuple(&polynomial, &sources) {
            Err(reason) => return Ok(Classification::Uncertain(reason)),
            Ok(Some(sign)) => {
                return Ok(Classification::Decided(match sign {
                    Ordering::Less => RealSign::Negative,
                    Ordering::Equal => RealSign::Zero,
                    Ordering::Greater => RealSign::Positive,
                }));
            }
            Ok(None) => {}
        }
    }
    if let [source] = sources.as_slice() {
        let result = policy.univariate_sign_at_root(polynomial.coefficients(), source)?;
        if crate::work_budget::exhaustion().is_some() {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        if result.is_decided()
            || result.is_resource_failure()
            || policy.has_bounded_exact_predicate_budget()
        {
            return Ok(result);
        }
    }
    let Some(value) = dense_tensor_with_output_axis(&polynomial) else {
        return Ok(Classification::Uncertain(
            UncertaintyReason::StorageUnavailable,
        ));
    };
    Ok(dense_tuple_sign_by_refinement(
        &polynomial,
        &value,
        &sources,
        policy,
    ))
}

/// Combine sign failures with the priority of [`Classification::zip`]. Two
/// decided signs yield the generic predicate reason for callers that still
/// lack a proof from those signs.
pub fn combined_sign_uncertainty(
    first: &Classification<RealSign>,
    second: &Classification<RealSign>,
) -> UncertaintyReason {
    match first.zip(*second) {
        Classification::Decided(_) => UncertaintyReason::Predicate,
        Classification::Uncertain(reason) => reason,
    }
}

/// Combines signs for A+B*sqrt(S), with S strictly positive and magnitude
/// A^2-B^2*S. A zero magnitude alone does not select the cancelling sheet.
/// A resource refusal in any supplied decision takes priority according to [`Classification::zip`].
pub fn positive_root_sum_sign_from_components(
    rational_sign: Classification<RealSign>,
    radical_sign: Classification<RealSign>,
    magnitude_sign: Classification<RealSign>,
) -> Classification<RealSign> {
    if let Classification::Uncertain(reason) = rational_sign.zip(radical_sign).zip(magnitude_sign)
        && reason.is_resource_failure()
    {
        return Classification::Uncertain(reason);
    }
    match magnitude_sign {
        Classification::Decided(RealSign::Positive) => rational_sign,
        Classification::Decided(RealSign::Negative) => radical_sign,
        Classification::Decided(RealSign::Zero) => match (&rational_sign, &radical_sign) {
            (Classification::Decided(rational_sign), Classification::Decided(radical_sign)) => {
                Classification::Decided(
                    same_positive_root_sheet_signs(*rational_sign, *radical_sign)
                        .unwrap_or(RealSign::Zero),
                )
            }
            _ => {
                Classification::Uncertain(combined_sign_uncertainty(&rational_sign, &radical_sign))
            }
        },
        Classification::Uncertain(reason) => Classification::Uncertain(reason),
    }
}

/// Decide whether the real square root collapses at the selected tuple. An enclosure
/// can certify the sign directly. When it straddles zero, use the strict tuple
/// authority so an approximate zero cannot erase a nonzero radical.
fn real_radicand_is_zero<C: SelectedAlgebraContext>(
    radicand: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    policy: &C,
) -> Result<Classification<bool>, C::Error> {
    if crate::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    let sign = match crate::decided!(
        optional_dense_interval(dense_polynomial_interval(
            radicand,
            sources,
            Default::default()
        )),
        Ok
    )
    .as_ref()
    .and_then(dense_strict_interval_sign)
    {
        Some(sign) => Classification::Decided(sign),
        None => policy.strict_predicate_pass(|| {
            dense_polynomial_tuple_sign(radicand, sources, &policy.strict_counterpart())
        })?,
    };
    if crate::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    Ok(match sign {
        Classification::Decided(RealSign::Zero) => Classification::Decided(true),
        Classification::Decided(RealSign::Positive) => Classification::Decided(false),
        Classification::Decided(RealSign::Negative) => {
            Classification::Uncertain(UncertaintyReason::Unsupported)
        }
        Classification::Uncertain(reason) => Classification::Uncertain(reason),
    })
}

/// Recover a tensor copy or same-rank arithmetic result. Inputs have
/// validated shapes and the caller establishes compatible ranks and
/// axis indices before arithmetic. Under those preconditions only unaddressable or
/// refused storage and work limits can prevent construction. Poll even
/// on success so cancellation during a reservation stops the proof.
fn checked_tensor_row(
    row: Option<DenseTensorPolynomial>,
) -> Result<DenseTensorPolynomial, UncertaintyReason> {
    check_arithmetic_work()?;
    row.ok_or(UncertaintyReason::StorageUnavailable)
}

/// Reduce a checked copy or intermediate at the selected tuple, without
/// a free output axis. Rank errors and failed divisor proofs retain the
/// solver's reason. A declined reduction cannot justify a sign.
fn reduce_radical_tensor(
    row: Option<DenseTensorPolynomial>,
    sources: &[AlgebraicRootRepresentation],
) -> Result<DenseTensorPolynomial, UncertaintyReason> {
    reduce_source_axes(checked_tensor_row(row)?, sources, 0)
}

/// Copy only the next required input. A denied attempt must stop before
/// allocating its first row or touching the following component.
fn reduce_radical_input(
    polynomial: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
) -> Result<DenseTensorPolynomial, UncertaintyReason> {
    crate::work_budget::check_work().map_err(|_| UncertaintyReason::BudgetExhausted)?;
    reduce_radical_tensor(try_clone_dense_tensor(polynomial), sources)
}

/// Coefficients and squared speeds reduced on the same ordered tuple.
/// Their real domains still need to be checked, even for zero multipliers.
struct ReducedRadicalPair {
    /// Coefficients of 1, √a, √b and √a√b in that order.
    expression: TwoSquareRootExpression<DenseTensorPolynomial>,
    /// Reduced radicand a of the inner sign test.
    first_speed_squared: DenseTensorPolynomial,
    /// Reduced radicand b eliminated by the outer norm.
    second_speed_squared: DenseTensorPolynomial,
}

/// Prepare both ordinary and projected-zero sign tests in component
/// order. Record which input stopped the reduction so the ordinary
/// dispatch trace can identify it without evaluating any later input.
fn reduce_radical_pair(
    expression: &TwoSquareRootExpression<DenseTensorPolynomial>,
    first_speed_squared: &DenseTensorPolynomial,
    second_speed_squared: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
) -> Result<ReducedRadicalPair, (UncertaintyReason, &'static str)> {
    let input = |term, path| reduce_radical_input(term, sources).map_err(|reason| (reason, path));
    Ok(ReducedRadicalPair {
        expression: TwoSquareRootExpression {
            rational: input(&expression.rational, "rational-input-reduction")?,
            first: input(&expression.first, "first-input-reduction")?,
            second: input(&expression.second, "second-input-reduction")?,
            product: input(&expression.product, "product-input-reduction")?,
        },
        first_speed_squared: input(first_speed_squared, "first-speed-input-reduction")?,
        second_speed_squared: input(second_speed_squared, "second-speed-input-reduction")?,
    })
}

/// The sign of `rational + radical*sqrt(radicand)` on the positive branch at
/// a selected root tuple. Zero radicand leaves the rational term. A negative
/// radicand is outside the real domain and returns `Unsupported`, including
/// when its coefficient vanishes. An unresolved domain check propagates.
///
/// Each tensor needs one axis per supplied, isolated source. Coefficients
/// are reduced modulo the source equations before comparing signs. Failed
/// tensor storage returns `StorageUnavailable`. Cancellation and exhausted
/// work or product bit limits return `BudgetExhausted`.
#[track_caller]
pub fn dense_positive_square_root_sum_sign<C: SelectedAlgebraContext>(
    rational: &DenseTensorPolynomial,
    radical: &DenseTensorPolynomial,
    radicand: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    policy: &C,
) -> Result<Classification<RealSign>, C::Error> {
    let reduce = |term| reduce_radical_input(term, sources);
    let (rational, radical, radicand) =
        match (|| Ok((reduce(rational)?, reduce(radical)?, reduce(radicand)?)))() {
            Ok(rows) => rows,
            Err(reason) => {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypersolve",
                    "dense-positive-root-sign-blocker",
                    "input-reduction",
                );
                return Ok(Classification::Uncertain(reason));
            }
        };
    if crate::decided!(real_radicand_is_zero(&radicand, sources, policy)?, Ok) {
        return dense_polynomial_tuple_sign(&rational, sources, policy);
    }
    sign_with_positive_radicand(&rational, &radical, &radicand, sources, policy)
}

/// Sign a reduced one-root sum after the caller has proved its radicand strictly
/// positive. Equal component signs decide directly. Opposing signs need the norm.
/// A work or storage refusal ends evaluation before the next component is queried.
fn sign_with_positive_radicand<C: SelectedAlgebraContext>(
    rational: &DenseTensorPolynomial,
    radical: &DenseTensorPolynomial,
    radicand: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    policy: &C,
) -> Result<Classification<RealSign>, C::Error> {
    let reduce = |row| reduce_radical_tensor(row, sources);
    let rational_sign = dense_polynomial_tuple_sign(rational, sources, policy)?;
    if rational_sign.is_resource_failure() {
        return Ok(rational_sign);
    }
    let radical_sign = dense_polynomial_tuple_sign(radical, sources, policy)?;
    if radical_sign.is_resource_failure() {
        return Ok(radical_sign);
    }
    if let (Classification::Decided(rational_sign), Classification::Decided(radical_sign)) =
        (&rational_sign, &radical_sign)
        && let Some(sign) = same_positive_root_sheet_signs(*rational_sign, *radical_sign)
    {
        return Ok(Classification::Decided(sign));
    }
    let magnitude = match (|| {
        let rational_squared = reduce(rational.multiply(rational))?;
        let radical_squared = reduce(radical.multiply(radical))?;
        let radical_squared = reduce(radical_squared.multiply(radicand))?;
        reduce(rational_squared.subtract(&radical_squared))
    })() {
        Ok(row) => row,
        Err(reason) => {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypersolve",
                "dense-positive-root-sign-blocker",
                "magnitude-construction",
            );
            return Ok(Classification::Uncertain(reason));
        }
    };
    let magnitude_sign = dense_polynomial_tuple_sign(&magnitude, sources, policy)?;
    Ok(positive_root_sum_sign_from_components(
        rational_sign,
        radical_sign,
        magnitude_sign,
    ))
}

/// Check both real domains, returning the sign of the surviving terms when
/// either root is zero. A decided `None` authorizes the strictly positive-sheet formulas.
fn collapsed_two_root_sign<C: SelectedAlgebraContext>(
    expression: &TwoSquareRootExpression<DenseTensorPolynomial>,
    first: &DenseTensorPolynomial,
    second: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    policy: &C,
) -> Result<Classification<Option<RealSign>>, C::Error> {
    let first_zero = crate::decided!(real_radicand_is_zero(first, sources, policy)?, Ok);
    let second_zero = crate::decided!(real_radicand_is_zero(second, sources, policy)?, Ok);
    let sign = match (first_zero, second_zero) {
        (false, false) => return Ok(Classification::Decided(None)),
        (true, true) => dense_polynomial_tuple_sign(&expression.rational, sources, policy)?,
        (true, false) => sign_with_positive_radicand(
            &expression.rational,
            &expression.second,
            second,
            sources,
            policy,
        )?,
        (false, true) => sign_with_positive_radicand(
            &expression.rational,
            &expression.first,
            first,
            sources,
            policy,
        )?,
    };
    Ok(sign.map(Some))
}

/// The sign of a two-radical expression on its positive branches at a
/// selected root tuple. Both radicands must be real and nonnegative. A zero
/// radicand removes its own term and the product term. A proved negative
/// radicand returns `Unsupported` even when its multiplier vanishes.
///
/// The caller supplies isolated roots and one axis per root in every
/// component. Opposing signs can require a second norm. Unavailable
/// tensor rows stop the query with `StorageUnavailable`, and cancellation
/// or an observed work or product bit limit with `BudgetExhausted`.
#[track_caller]
pub fn dense_two_positive_square_root_sum_sign<C: SelectedAlgebraContext>(
    expression: &TwoSquareRootExpression<DenseTensorPolynomial>,
    first_speed_squared: &DenseTensorPolynomial,
    second_speed_squared: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    policy: &C,
) -> Result<Classification<RealSign>, C::Error> {
    let reduce = |row| reduce_radical_tensor(row, sources);
    let ReducedRadicalPair {
        expression,
        first_speed_squared,
        second_speed_squared,
    } = match reduce_radical_pair(
        expression,
        first_speed_squared,
        second_speed_squared,
        sources,
    ) {
        Ok(inputs) => inputs,
        Err((reason, _path)) => {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record("hypersolve", "dense-two-root-sign-blocker", _path);
            return Ok(Classification::Uncertain(reason));
        }
    };
    if let Some(sign) = crate::decided!(
        collapsed_two_root_sign(
            &expression,
            &first_speed_squared,
            &second_speed_squared,
            sources,
            policy,
        )?,
        Ok
    ) {
        return Ok(Classification::Decided(sign));
    }
    let retained = sign_with_positive_radicand(
        &expression.rational,
        &expression.first,
        &first_speed_squared,
        sources,
        policy,
    )?;
    if retained.is_resource_failure() {
        return Ok(retained);
    }
    let candidate = sign_with_positive_radicand(
        &expression.second,
        &expression.product,
        &first_speed_squared,
        sources,
        policy,
    )?;
    if candidate.is_resource_failure() {
        return Ok(candidate);
    }
    if let (Classification::Decided(retained), Classification::Decided(candidate)) =
        (&retained, &candidate)
        && let Some(sign) = same_positive_root_sheet_signs(*retained, *candidate)
    {
        return Ok(Classification::Decided(sign));
    }
    let norm_rational = match (|| {
        let rational_squared = reduce(expression.rational.multiply(&expression.rational))?;
        let first_squared = reduce(expression.first.multiply(&expression.first))?;
        let first_squared = reduce(first_squared.multiply(&first_speed_squared))?;
        let retained_squared = reduce(rational_squared.add(&first_squared))?;
        let second_squared = reduce(expression.second.multiply(&expression.second))?;
        let product_squared = reduce(expression.product.multiply(&expression.product))?;
        let product_squared = reduce(product_squared.multiply(&first_speed_squared))?;
        let candidate_squared = reduce(second_squared.add(&product_squared))?;
        let candidate_squared = reduce(candidate_squared.multiply(&second_speed_squared))?;
        reduce(retained_squared.subtract(&candidate_squared))
    })() {
        Ok(row) => row,
        Err(reason) => {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypersolve",
                "dense-two-root-sign-blocker",
                "norm-rational-construction",
            );
            return Ok(Classification::Uncertain(reason));
        }
    };
    let norm_radical = match (|| {
        let retained_product = reduce(expression.rational.multiply(&expression.first))?;
        let candidate_product = reduce(expression.second.multiply(&expression.product))?;
        let candidate_product = reduce(candidate_product.multiply(&second_speed_squared))?;
        reduce(
            checked_tensor_row(retained_product.subtract(&candidate_product))?
                .scale(&Real::from(2_i8)),
        )
    })() {
        Ok(row) => row,
        Err(reason) => {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypersolve",
                "dense-two-root-sign-blocker",
                "norm-radical-construction",
            );
            return Ok(Classification::Uncertain(reason));
        }
    };
    let norm_sign = sign_with_positive_radicand(
        &norm_rational,
        &norm_radical,
        &first_speed_squared,
        sources,
        policy,
    )?;
    Ok(match norm_sign {
        Classification::Decided(RealSign::Positive) => retained,
        Classification::Decided(RealSign::Negative) => candidate,
        Classification::Decided(RealSign::Zero) => match (&retained, &candidate) {
            (Classification::Decided(retained), Classification::Decided(candidate)) => {
                Classification::Decided(
                    same_positive_root_sheet_signs(*retained, *candidate).unwrap_or(RealSign::Zero),
                )
            }
            _ => Classification::Uncertain(combined_sign_uncertainty(&retained, &candidate)),
        },
        Classification::Uncertain(reason) => Classification::Uncertain(reason),
    })
}

/// Selects the authored `(+sqrt(first), +sqrt(second))` sheet after the
/// complete two-radical norm was independently certified zero at `sources`.
/// The caller supplies that norm-zero premise. Both radicands still require
/// real-domain validation. A zero radicand reduces the query to the remaining
/// expression, and a negative one returns `Unsupported`.
///
/// Write the value as `u + v sqrt(second)`, where both `u` and `v` are
/// one-root values over `sqrt(first)`.  If their signs oppose, the sign of
/// `u^2 - v^2 second` selects the dominant term.  The supplied norm-zero
/// certificate makes that magnitude itself a one-root sheet-selection
/// problem, so its two polynomial component signs decide exact equality
/// without reconstructing the eliminated tensor coordinate.
///
/// Each component has one axis per supplied, isolated root. The norm
/// premise does not override a failed reduction. Tensor storage refusal
/// yields `StorageUnavailable`, cancellation or work exhaustion yields
/// `BudgetExhausted`, and an incompatible rank yields `Unsupported`.
pub fn dense_two_positive_square_root_sum_sign_at_projected_zero<C: SelectedAlgebraContext>(
    expression: &TwoSquareRootExpression<DenseTensorPolynomial>,
    first_speed_squared: &DenseTensorPolynomial,
    second_speed_squared: &DenseTensorPolynomial,
    sources: &[AlgebraicRootRepresentation],
    policy: &C,
) -> Result<Classification<RealSign>, C::Error> {
    let reduce = |row| reduce_radical_tensor(row, sources);
    let ReducedRadicalPair {
        expression,
        first_speed_squared,
        second_speed_squared,
    } = match reduce_radical_pair(
        expression,
        first_speed_squared,
        second_speed_squared,
        sources,
    ) {
        Ok(inputs) => inputs,
        Err((reason, _path)) => {
            return Ok(Classification::Uncertain(reason));
        }
    };
    if let Some(sign) = crate::decided!(
        collapsed_two_root_sign(
            &expression,
            &first_speed_squared,
            &second_speed_squared,
            sources,
            policy,
        )?,
        Ok
    ) {
        return Ok(Classification::Decided(sign));
    }
    let structurally_zero = |polynomial: &DenseTensorPolynomial| {
        polynomial
            .coefficients()
            .iter()
            .all(|coefficient| coefficient.zero_status() == ZeroKnowledge::Zero)
    };
    let nonzero_components = [
        &expression.rational,
        &expression.first,
        &expression.second,
        &expression.product,
    ]
    .into_iter()
    .filter(|component| !structurally_zero(component))
    .count();
    if nonzero_components <= 1 {
        // Both roots are strictly positive here. A lone monomial can vanish
        // on a conjugate sheet only when its coefficient vanishes on every sheet.
        return Ok(Classification::Decided(RealSign::Zero));
    }
    let one_root_sign = |rational: &DenseTensorPolynomial, radical: &DenseTensorPolynomial| {
        sign_with_positive_radicand(rational, radical, &first_speed_squared, sources, policy)
    };
    let retained = crate::decided!(one_root_sign(&expression.rational, &expression.first)?, Ok);
    let candidate = crate::decided!(one_root_sign(&expression.second, &expression.product)?, Ok);
    if let Some(sign) = same_positive_root_sheet_signs(retained, candidate) {
        return Ok(Classification::Decided(sign));
    }
    // Keep this certificate's reduction order. The inner products
    // are added or subtracted before reducing the resulting component.
    let (norm_rational, norm_radical) = match (|| {
        let rational_squared = reduce(expression.rational.multiply(&expression.rational))?;
        let first_squared = reduce(expression.first.multiply(&expression.first))?;
        let retained_squared = reduce(rational_squared.add(&checked_tensor_row(
            first_squared.multiply(&first_speed_squared),
        )?))?;
        let second_squared = reduce(expression.second.multiply(&expression.second))?;
        let product_squared = reduce(expression.product.multiply(&expression.product))?;
        let candidate_squared = reduce(second_squared.add(&checked_tensor_row(
            product_squared.multiply(&first_speed_squared),
        )?))?;
        let norm_rational = reduce(retained_squared.subtract(&checked_tensor_row(
            candidate_squared.multiply(&second_speed_squared),
        )?))?;
        let retained_product = reduce(expression.rational.multiply(&expression.first))?;
        let candidate_product = reduce(expression.second.multiply(&expression.product))?;
        let difference = checked_tensor_row(retained_product.subtract(&checked_tensor_row(
            candidate_product.multiply(&second_speed_squared),
        )?))?;
        let norm_radical = reduce(difference.scale(&Real::from(2_i8)))?;
        Ok((norm_rational, norm_radical))
    })() {
        Ok(rows) => rows,
        Err(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let norm_rational = crate::decided!(
        dense_polynomial_tuple_sign(&norm_rational, sources, policy)?,
        Ok
    );
    let norm_radical = crate::decided!(
        dense_polynomial_tuple_sign(&norm_radical, sources, policy)?,
        Ok
    );
    let norm = match (norm_rational, norm_radical) {
        (RealSign::Zero, _) | (_, RealSign::Zero) => RealSign::Zero,
        (first, second) if first == second => first,
        _ => RealSign::Zero,
    };
    Ok(Classification::Decided(match norm {
        RealSign::Positive => retained,
        RealSign::Negative => candidate,
        RealSign::Zero => RealSign::Zero,
    }))
}

/// Refuse the final unit-axis lift for r² = x where x = √2 and r is the positive
/// fourth root of two. The same selections must still certify the relation on retry.
#[test]
fn nested_radical_lift_failure_preserves_the_storage_reason_and_retries() {
    let provenance = AlgebraicRootRepresentation::from_exact_value(&Real::zero()).unwrap();
    let positive_root = |coefficients: &[i64]| {
        let coefficients: Vec<_> = coefficients.iter().copied().map(Real::from).collect();
        let Classification::Decided(root) = represented_univariate_coordinate(
            &coefficients,
            &Real::one(),
            &Real::from(2),
            &provenance,
        ) else {
            panic!("strictly increasing polynomial with a sign change on [1, 2]")
        };
        root
    };
    let sources = [positive_root(&[-2, 0, 1])];
    let radical = positive_root(&[-2, 0, 0, 0, 1]);
    let x =
        DenseTensorPolynomial::from_axis_polynomial(2, 0, &[Real::zero(), Real::one()]).unwrap();
    let refused = validate_nested_radical(&x, &sources, &radical, |residual| {
        assert_eq!(residual.dimensions(), &[2, 3]);
        None
    });
    assert_eq!(
        refused,
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    );
    assert_eq!(
        validate_nested_radical(&x, &sources, &radical, dense_tensor_with_output_axis),
        Classification::Decided(())
    );
}
