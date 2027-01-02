//! Recursive quadratic field helpers: bases, embeddings, projections and values.

use super::*;

/// Represent the unit radicand on every selected axis, including the empty tuple.
/// Either row can be refused before the tensor is published.
pub(super) fn recursive_unit_tensor(rank: usize) -> Classification<DenseTensorPolynomial> {
    let mut dimensions = decided!(crate::storage::workspace(rank));
    dimensions.resize(rank, 1);
    let coefficients = decided!(crate::storage::singleton(Real::one()));
    Classification::Decided(
        DenseTensorPolynomial::try_new(dimensions, coefficients)
            .expect("one coefficient covers the unit extents"),
    )
}

/// Import a rational image of selected roots without adjoining new radicals.
/// Unit radicands leave both generators trivial. Preserve a refused row or
/// interrupted witness search separately from rejected local evidence.
pub(super) fn recursive_rational_base(
    sources: Vec<AlgebraicRootRepresentation>,
) -> Classification<Option<RecursiveQuadraticField>> {
    let first = decided!(recursive_unit_tensor(sources.len()));
    let second = decided!(recursive_unit_tensor(sources.len()));
    RecursiveQuadraticField::base(sources, first, second)
}

/// Copy a validated radicand or embedded polynomial without changing its shape.
/// The extents and coefficient count are already known to fit.
pub(super) fn copy_recursive_tensor(
    polynomial: &DenseTensorPolynomial,
) -> Classification<DenseTensorPolynomial> {
    match hypersolve::tensor_support::try_clone_dense_tensor(polynomial) {
        Some(copy) => Classification::Decided(copy),
        None => Classification::Uncertain(UncertaintyReason::StorageUnavailable),
    }
}

/// Preserve axis order, equations and isolators without refining the selected roots.
/// Stop at the first refused row or interrupted copy.
pub(super) fn copy_recursive_sources(
    sources: &[AlgebraicRootRepresentation],
) -> Classification<Vec<AlgebraicRootRepresentation>> {
    let mut copies = decided!(crate::storage::workspace(sources.len()));
    for source in sources {
        copies.push(decided!(hypersolve::refine_source_bounds(source, 0)));
    }
    Classification::Decided(copies)
}

/// Use the pair discriminant as the first radicand and one as the second.
/// Keep storage and work refusal distinct from rejected base evidence.
pub(super) fn recursive_quadratic_pair_base(
    sources: &[AlgebraicRootRepresentation],
    discriminant: DenseTensorPolynomial,
) -> Classification<Option<RecursiveQuadraticField>> {
    let sources = decided!(copy_recursive_sources(sources));
    let one = decided!(recursive_unit_tensor(sources.len()));
    RecursiveQuadraticField::base(sources, discriminant, one)
}

/// Embed the rational term plus the branch multiplier times the first
/// radical. Keep the second and product terms zero. The map supplies
/// the branch sign. Report each refused row and let the base enforce
/// the source rank and reduce both coefficients at the selected roots.
pub(super) fn recursive_quadratic_pair_value(
    base: &triomphe::Arc<RecursiveQuadraticBaseField>,
    rational: DenseTensorPolynomial,
    radical: DenseTensorPolynomial,
    branch: i8,
) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
    use UncertaintyReason::StorageUnavailable;
    use hypersolve::radical_expression::ExactPolynomialRing;
    let zero = rational.zero_like()?;
    RecursiveQuadraticValue::from_base(
        base.clone(),
        TwoSquareRootExpression {
            rational,
            first: radical
                .scale(&Real::from(branch))
                .ok_or(StorageUnavailable)?,
            second: zero.checked_copy().ok_or(StorageUnavailable)?,
            product: zero,
        },
    )
}

/// Look up the stored selections without introducing an axis or changing
/// a generator. A structurally different source needs the general join,
/// even if it might later prove equal. A refused map stops both paths.
pub(super) fn recursive_existing_axes(
    source: &RecursiveQuadraticBaseField,
    target: &RecursiveQuadraticBaseField,
) -> Classification<Option<Vec<usize>>> {
    let mut axes = decided!(crate::storage::workspace(source.sources().len()));
    for root in source.sources() {
        let Some(axis) = target
            .sources()
            .iter()
            .position(|candidate| candidate == root)
        else {
            return Classification::Decided(None);
        };
        axes.push(axis);
    }
    Classification::Decided(Some(axes))
}

/// Transport both numerators and their common denominator through the same axis and extension
/// maps. Stop at the first failed component and preserve its cause.
pub(super) fn recursive_rebase_point_preserving_base(
    point: &BezierRecursiveQuadraticProjectivePoint2,
    map: &RecursiveQuadraticRebase,
) -> Result<BezierRecursiveQuadraticProjectivePoint2, UncertaintyReason> {
    Ok(BezierRecursiveQuadraticProjectivePoint2 {
        x: map.value(&point.x)?,
        y: map.value(&point.y)?,
        denominator: map.value(&point.denominator)?,
    })
}

/// Join the incoming point’s selected field with the field of the existing points. Return all
/// points lifted into the joined tower. An unavailable embedding gives
/// decided absence. Refused source maps, speed reductions or point storage stop the merge.
pub(super) fn recursive_merge_projective_point_fields(
    field: &RecursiveQuadraticField,
    represented: &[BezierRecursiveQuadraticProjectivePoint2],
    point: &BezierRecursiveQuadraticProjectivePoint2,
    policy: &CurveContext,
) -> CurveResult<
    Classification<
        Option<(
            RecursiveQuadraticField,
            Vec<BezierRecursiveQuadraticProjectivePoint2>,
            BezierRecursiveQuadraticProjectivePoint2,
        )>,
    >,
> {
    let first_base = field.retained_base();
    let second_field = point.denominator.field();
    let second_base = second_field.retained_base();
    let (sources, first_axes, second_axes) = decided!(
        recursive_quadratic_source_union(first_base.sources(), second_base.sources()),
        Ok
    );
    let Some((rebased_field, map)) = decided!(field.rebase_over_sources(sources, first_axes), Ok)
    else {
        return Ok(Classification::Decided(None));
    };
    let mut rebased = decided!(crate::storage::workspace(represented.len()), Ok);
    for point in represented {
        let Some(image) = decided!(
            optional_recursive_image(recursive_rebase_point_preserving_base(point, &map)),
            Ok
        ) else {
            return Ok(Classification::Decided(None));
        };
        rebased.push(image);
    }
    let (joined, embedding) =
        match recursive_embed_foreign_field(&second_field, second_axes, rebased_field, policy)? {
            Classification::Decided(Some(joined)) => joined,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
    let Some(point) = decided!(
        optional_recursive_image(foreign_embedding_projective_point(
            &embedding, point, &joined
        )),
        Ok
    ) else {
        return Ok(Classification::Decided(None));
    };
    for image in &mut rebased {
        let Some(lifted) = decided!(optional_recursive_image(image.lifted_to(&joined)), Ok) else {
            return Ok(Classification::Decided(None));
        };
        *image = lifted;
    }
    Ok(crate::policy::decided_after_work(Some((
        joined, rebased, point,
    ))))
}

/// Convert ascending powers to Bernstein controls on the unit interval.
/// For degree n, control i uses weights C(i,k)/C(n,k) for k ≤ i.
/// These rational weights leave the selected generators unchanged.
/// Empty input and mixed fields give no control row. A refused row
/// or interrupted coefficient proof stops both interval sign tests.
/// The two linear tables support a quadratic number of field operations.
fn recursive_quadratic_power_to_unit_bernstein(
    polynomial: &[RecursiveQuadraticValue],
) -> Classification<Option<Vec<RecursiveQuadraticValue>>> {
    let Some(first) = polynomial.first() else {
        return Classification::Decided(None);
    };
    let degree = polynomial.len() - 1;
    let field = first.field();
    if polynomial
        .iter()
        .skip(1)
        .any(|value| !field.same_field(&value.field()))
    {
        return Classification::Decided(None);
    }
    if u64::try_from(degree).is_err() {
        return Classification::Uncertain(UncertaintyReason::Unsupported);
    }
    // Every integer factor is bounded by the checked degree.
    let integer = |value: usize| Real::from(value as u64);
    let quotient = |result: Result<Real, hyperreal::Problem>| match result {
        Ok(value) => Classification::Decided(value),
        Err(error) => Classification::Uncertain(UncertaintyReason::from_real_division(error)),
    };
    let mut degree_binomials = decided!(crate::storage::workspace(polynomial.len()));
    let mut binomial = Real::one();
    for index in 0..=degree {
        degree_binomials.push(binomial.clone());
        if index != degree {
            binomial = decided!(quotient(
                binomial * integer(degree - index) / integer(index + 1)
            ));
        }
    }

    let mut controls = decided!(crate::storage::workspace(polynomial.len()));
    for index in 0..=degree {
        let mut value = decided!(Classification::from(field.constant(Real::zero())));
        let mut row_binomial = Real::one();
        for power in 0..=index {
            let scale = decided!(quotient(&row_binomial / &degree_binomials[power]));
            let term = decided!(Classification::from(polynomial[power].scale(&scale)));
            value = decided!(Classification::from(value.add(&term)));
            if power != index {
                row_binomial = decided!(quotient(
                    row_binomial * integer(index - power) / integer(power + 1)
                ));
            }
        }
        controls.push(value);
    }
    crate::policy::decided_after_work(Some(controls))
}

/// A nonzero one-signed Bernstein sequence is strict throughout `(0, 1)`:
/// every Bernstein basis function is positive there.  Structural zeros are
/// accepted at either endpoint, which is essential for adjacent carriers
/// whose common endpoint may be a stationary support contact.
/// Check the whole control row before resolving mixed signs. A refused
/// control or sign table stops before projection.
pub(super) fn recursive_quadratic_open_unit_bernstein_sign(
    polynomial: &[RecursiveQuadraticValue],
) -> Classification<Option<RealSign>> {
    crate::policy::classify_with_work(|| {
        let Some(controls) = decided!(recursive_quadratic_power_to_unit_bernstein(polynomial))
        else {
            return Classification::Decided(None);
        };
        let mut signs = decided!(crate::storage::workspace(controls.len()));
        decided!(crate::policy::decided_after_work(()));
        for control in controls {
            signs.push(decided!(control.bounded_or_exact_real_witness_sign()));
        }
        let mut retained = None;
        for sign in signs {
            let Some(sign) = sign else {
                return Classification::Decided(None);
            };
            match (retained, sign) {
                (None, RealSign::Positive | RealSign::Negative) => retained = Some(sign),
                (Some(expected), actual @ (RealSign::Positive | RealSign::Negative))
                    if expected != actual =>
                {
                    return Classification::Decided(None);
                }
                (_, RealSign::Zero) | (Some(_), _) => {}
            }
        }
        Classification::Decided(retained)
    })
}

/// Certifies that a retained-field polynomial has no root anywhere in the
/// closed unit interval. Endpoint controls must be strictly one-signed;
/// interior zeros are harmless because the endpoint Bernstein basis
/// functions remain positive throughout the open interval. Stop at the
/// first missing sign, preserving any resource refusal.
pub(super) fn recursive_quadratic_closed_unit_bernstein_sign(
    polynomial: &[RecursiveQuadraticValue],
) -> Classification<Option<RealSign>> {
    crate::policy::classify_with_work(|| {
        let Some(controls) = decided!(recursive_quadratic_power_to_unit_bernstein(polynomial))
        else {
            return Classification::Decided(None);
        };
        let mut signs = decided!(crate::storage::workspace(controls.len()));
        decided!(crate::policy::decided_after_work(()));
        for control in controls {
            let Some(sign) = decided!(control.bounded_or_exact_real_witness_sign()) else {
                return Classification::Decided(None);
            };
            signs.push(sign);
        }
        let Some(&sign) = signs.first() else {
            return Classification::Decided(None);
        };
        if !matches!(sign, RealSign::Positive | RealSign::Negative)
            || signs.last() != Some(&sign)
            || signs
                .iter()
                .any(|control| *control != sign && *control != RealSign::Zero)
        {
            return Classification::Decided(None);
        }
        Classification::Decided(Some(sign))
    })
}

/// Embed ascending real powers as constants in the selected field, keeping
/// trailing zeros. Empty input denotes one zero coefficient. Reserve the
/// destination before requesting coefficients so generated line equations
/// need no temporary real row. Each scalar belongs to this field by
/// construction. A refused row or constant reports unavailable storage,
/// and interrupted work takes precedence over either.
pub(super) fn recursive_quadratic_real_polynomial(
    field: &RecursiveQuadraticField,
    coefficients: impl IntoIterator<Item = Real, IntoIter: ExactSizeIterator>,
) -> Classification<Vec<RecursiveQuadraticValue>> {
    crate::policy::classify_with_work(|| {
        let coefficients = coefficients.into_iter();
        let mut row = decided!(crate::storage::workspace(coefficients.len().max(1)));
        decided!(crate::policy::decided_after_work(()));
        for coefficient in coefficients {
            let value = decided!(Classification::from(field.constant(coefficient)));
            decided!(crate::storage::push(&mut row, value));
        }
        if row.is_empty() {
            row.push(decided!(Classification::from(field.constant(Real::zero()))));
        }
        Classification::Decided(row)
    })
}

/// Scale each coefficient in its own field, preserving order, trailing
/// zeros and empty rows. Propagate work, row reservation and product failures.
pub(super) fn recursive_quadratic_polynomial_scale_real(
    polynomial: &[RecursiveQuadraticValue],
    scale: &Real,
) -> Result<Vec<RecursiveQuadraticValue>, UncertaintyReason> {
    crate::storage::collect_proof(
        polynomial
            .iter()
            .map(|coefficient| coefficient.scale(scale)),
    )
}

/// Join the selected target root with the existing base axes and rebase each positive
/// generator. Keep the target value and the coefficient map for Horner replay.
/// Propagate source, speed and parameter tensor refusals. A missing
/// generator image gives decided absence. Resource refusals stop the lift.
pub(super) fn recursive_quadratic_target_embedding(
    field: &RecursiveQuadraticField,
    base: &triomphe::Arc<RecursiveQuadraticBaseField>,
    target: &AlgebraicRootRepresentation,
) -> Classification<Option<BezierRecursiveQuadraticTargetEmbedding2>> {
    let (sources, source_axes, target_axes) = decided!(recursive_quadratic_source_union(
        base.sources(),
        std::slice::from_ref(target)
    ));
    let rank = sources.len();
    let Some((field, rebase)) = decided!(field.rebase_over_sources(sources, source_axes)) else {
        return Classification::Decided(None);
    };
    let target_axis = target_axes[0];
    let Some(polynomial) = DenseTensorPolynomial::from_axis_polynomial(
        rank,
        target_axis,
        &[Real::zero(), Real::one()],
    ) else {
        return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
    };
    let expression = decided!(Classification::from(
        TwoSquareRootExpression::from_rational(polynomial)
    ));
    let target = decided!(
        RecursiveQuadraticValue::from_base(rebase.target_base().clone(), expression)
            .map_or_else(Classification::Uncertain, Classification::Decided)
    );
    optional_recursive_image(field.lift(&target).map(|parameter| {
        BezierRecursiveQuadraticTargetEmbedding2 {
            parameter,
            field,
            rebase,
            target_axis,
        }
    }))
}

/// Evaluate the original polynomial on a selected candidate after
/// merging its parameter with the coefficient tuple. Only an unavailable
/// field image can decline. A failed reduction stops candidate selection.
pub(super) fn recursive_target_polynomial(
    field: &RecursiveQuadraticField,
    base: &triomphe::Arc<RecursiveQuadraticBaseField>,
    target: &AlgebraicRootRepresentation,
    coefficients: &[RecursiveQuadraticValue],
) -> Classification<Option<RecursiveQuadraticValue>> {
    let Some(embedding) = decided!(recursive_quadratic_target_embedding(field, base, target))
    else {
        return Classification::Decided(None);
    };
    optional_recursive_image(embedding.polynomial_value(coefficients))
}

/// Certifies identity on the authored coefficient sheet. A formal norm can
/// vanish on a foreign conjugate without vanishing on the selected field.
pub(super) fn recursive_quadratic_polynomial_is_identically_zero(
    polynomial: &[RecursiveQuadraticValue],
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    policy.strict_predicate_pass(|| {
        for coefficient in polynomial {
            match coefficient.sign(policy)? {
                Classification::Decided(RealSign::Zero) => {}
                Classification::Decided(RealSign::Positive | RealSign::Negative) => {
                    return Ok(Classification::Decided(false));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        Ok(Classification::Decided(true))
    })
}

/// Embed the isolated parameter and strictly check its homogeneous weight. For a normal
/// parallel require positive squared speed and reuse or adjoin its positive root. Zero weight
/// or required speed rejects the candidate.
/// A refused generator row stops evaluation before another root can be adjoined.
pub(super) fn recursive_quadratic_parallel_candidate_evaluation(
    field: &RecursiveQuadraticField,
    base: &triomphe::Arc<RecursiveQuadraticBaseField>,
    weight: &[RecursiveQuadraticValue],
    speed_squared: &[RecursiveQuadraticValue],
    unit_target_speed: bool,
    target_parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierRecursiveQuadraticParallelEvaluation2>>> {
    let Some(embedding) = decided!(
        recursive_quadratic_target_embedding(
            field,
            base,
            &bezier_parameter_root_representation(target_parameter)?,
        ),
        Ok
    ) else {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    };
    let weight = decided!(
        optional_recursive_image(embedding.polynomial_value(weight)),
        Ok
    )
    .ok_or_else(|| {
        CurveError::Topology("a recursive parallel weight exceeded its field budget".into())
    })?;
    match policy.strict_predicate_pass(|| weight.sign(policy))? {
        Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
        Classification::Decided(RealSign::Zero) => {
            return Ok(Classification::Decided(None));
        }
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    }
    if unit_target_speed {
        let speed_field = embedding.field.clone();
        let Some(speed) = decided!(
            optional_recursive_image(speed_field.constant(Real::one())),
            Ok
        ) else {
            return Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable,
            ));
        };
        return Ok(Classification::Decided(Some(
            BezierRecursiveQuadraticParallelEvaluation2 {
                embedding,
                speed_field,
                speed,
            },
        )));
    }
    let speed_squared = decided!(
        optional_recursive_image(embedding.polynomial_value(speed_squared)),
        Ok
    )
    .ok_or_else(|| {
        CurveError::Topology("a recursive parallel speed exceeded its field budget".into())
    })?;
    match policy.strict_predicate_pass(|| speed_squared.sign(policy))? {
        Classification::Decided(RealSign::Positive) => {}
        Classification::Decided(RealSign::Zero) => {
            return Ok(Classification::Decided(None));
        }
        Classification::Decided(RealSign::Negative) => {
            return Err(CurveError::Topology(
                "a recursive parallel target had negative speed squared".into(),
            ));
        }
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    }
    let parent = embedding.field.clone();
    // A target field may already own this speed as a generator; a second
    // copy would make the tower reducible and its coefficients explode.
    if let Some(speed) = decided!(parent.retained_positive_square_root(&speed_squared), Ok) {
        return Ok(Classification::Decided(Some(
            BezierRecursiveQuadraticParallelEvaluation2 {
                embedding,
                speed_field: parent,
                speed,
            },
        )));
    }
    let speed_field = crate::policy::require_projection(optional_recursive_image(
        parent.extension(speed_squared),
    ))?
    .ok_or_else(|| {
        CurveError::Topology("a recursive parallel speed could not extend its target field".into())
    })?;
    let speed = decided!(speed_field.extension_generator(), Ok).ok_or_else(|| {
        CurveError::Topology("a recursive parallel speed requires an extension".into())
    })?;
    Ok(Classification::Decided(Some(
        BezierRecursiveQuadraticParallelEvaluation2 {
            embedding,
            speed_field,
            speed,
        },
    )))
}

/// Enclose a power polynomial by interval Horner evaluation over the target interval using the
/// specified source refinement and coefficient precision. An unavailable
/// product gives `Unsupported`. Coefficient refusals retain their reason.
pub(super) fn recursive_quadratic_polynomial_interval(
    coefficients: &[RecursiveQuadraticValue],
    target: &RealInterval,
    source_steps: usize,
    coefficient_precision: i32,
) -> Result<RealInterval, UncertaintyReason> {
    let zero = Real::zero();
    let mut value = RealInterval {
        lower: zero.clone(),
        upper: zero,
    };
    for coefficient in coefficients.iter().rev() {
        value = value
            .multiply(target)
            .ok_or(UncertaintyReason::Unsupported)?
            .add(&coefficient.interval(source_steps, Some(coefficient_precision))?);
    }
    Ok(value)
}

/// Try strict target refinements through 512 steps. At each level the callback receives 64
/// additional source steps and a dyadic precision exponent. Return the first proved sign.
/// Refused target storage or source refinement stops the proof before a later attempt.
pub(super) fn recursive_quadratic_parameter_interval_sign(
    target_parameter: &BezierParameter2,
    interval_value: impl Fn(&RealInterval, usize, i32) -> Result<RealInterval, UncertaintyReason>,
) -> CurveResult<Option<RealSign>> {
    let strict = &CurveContext::STRICT;
    let mut target_refinement = BezierParameterRefinement2::new(target_parameter, strict);
    for target_steps in [0_usize, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
        let target = bezier_parameter_root_representation(crate::storage::require_slots(
            target_refinement.refine_to(target_steps)?,
        )?)?;
        let source_steps = target_steps.saturating_add(64);
        let coefficient_bits = source_steps.max(64).min(i32::MAX as usize) as i32;
        let interval = RealInterval {
            lower: target.interval.lower,
            upper: target.interval.upper,
        };
        if let Some(sign) = crate::policy::require_projection(optional_enclosure(interval_value(
            &interval,
            source_steps,
            -coefficient_bits,
        )))?
        .as_ref()
        .and_then(dense_strict_interval_sign)
        {
            return Ok(Some(sign));
        }
    }
    Ok(None)
}

/// Enclose the rational term plus the radical coefficient times positive speed. Unit-speed
/// targets use one. Missing coefficient or square-root bounds decline the filter.
pub(super) fn recursive_quadratic_parallel_expression_interval(
    expression: &BezierRecursiveQuadraticParallelExpression2,
    unit_target_speed: bool,
    target: &RealInterval,
    source_steps: usize,
    coefficient_precision: i32,
) -> Result<RealInterval, UncertaintyReason> {
    let rational = recursive_quadratic_polynomial_interval(
        &expression.rational,
        target,
        source_steps,
        coefficient_precision,
    )?;
    let radical = recursive_quadratic_polynomial_interval(
        &expression.radical,
        target,
        source_steps,
        coefficient_precision,
    )?;
    let speed = if unit_target_speed {
        RealInterval {
            lower: Real::one(),
            upper: Real::one(),
        }
    } else {
        recursive_quadratic_polynomial_interval(
            &expression.speed_squared,
            target,
            source_steps,
            coefficient_precision,
        )?
        .nonnegative_square_root(Some(coefficient_precision))
        .ok_or(UncertaintyReason::Unsupported)?
    };
    Ok(rational.add(
        &radical
            .multiply(&speed)
            .ok_or(UncertaintyReason::Unsupported)?,
    ))
}

/// Certifies authored-sheet incidence directly on the candidate box.
/// An exactly zero enclosure proves incidence, including multiple roots.
/// Otherwise, opposite strict signs on the target faces give an existence
/// proof for the fixed selected recursive tuple. Since the bracket contains
/// exactly one root of the complete norm projection, it must be the published
/// parameter. A strictly nonzero enclosure rejects a conjugate candidate
/// without constructing its field.
/// Refused target storage or source refinement stops the proof before a later attempt.
pub(super) fn recursive_quadratic_parallel_expression_root_by_interval(
    expression: &BezierRecursiveQuadraticParallelExpression2,
    unit_target_speed: bool,
    target_parameter: &BezierParameter2,
) -> CurveResult<Option<bool>> {
    let strict = &CurveContext::STRICT;
    let mut target_refinement = BezierParameterRefinement2::new(target_parameter, strict);
    for target_steps in [0_usize, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
        let target = bezier_parameter_root_representation(crate::storage::require_slots(
            target_refinement.refine_to(target_steps)?,
        )?)?;
        let source_steps = target_steps.saturating_add(64);
        let coefficient_bits = source_steps.max(64).min(i32::MAX as usize) as i32;
        let coefficient_precision = -coefficient_bits;
        let interval = RealInterval {
            lower: target.interval.lower.clone(),
            upper: target.interval.upper.clone(),
        };
        let expression_interval = |target| {
            crate::policy::require_projection(optional_enclosure(
                recursive_quadratic_parallel_expression_interval(
                    expression,
                    unit_target_speed,
                    target,
                    source_steps,
                    coefficient_precision,
                ),
            ))
        };
        match expression_interval(&interval)?
            .as_ref()
            .and_then(dense_strict_interval_sign)
        {
            Some(RealSign::Zero) => return Ok(Some(true)),
            Some(RealSign::Positive | RealSign::Negative) => return Ok(Some(false)),
            None => {}
        }
        let lower = RealInterval {
            lower: target.interval.lower.clone(),
            upper: target.interval.lower,
        };
        let upper = RealInterval {
            lower: target.interval.upper.clone(),
            upper: target.interval.upper,
        };
        let lower_sign = expression_interval(&lower)?
            .as_ref()
            .and_then(dense_strict_interval_sign);
        let upper_sign = expression_interval(&upper)?
            .as_ref()
            .and_then(dense_strict_interval_sign);
        if strict_signs_are_opposite(lower_sign, upper_sign) {
            return Ok(Some(true));
        }
    }
    Ok(None)
}

/// Embed the retained rational image in a one-parameter base field.
/// Keep the original signed weight. A missing representation permits another
/// proof. Propagate a refused coordinate row or exhausted reduction.
pub(super) fn recursive_projective_algebraic_point_source(
    point: &RationalBezierAlgebraicPointImage2,
) -> Classification<Option<BezierRecursiveQuadraticProjectivePoint2>> {
    let sources = copy_recursive_sources(std::slice::from_ref(point.parameter()));
    let Some(field) = decided!(recursive_rational_base(decided!(sources))) else {
        return Classification::Decided(None);
    };
    recursive_projective_point_source_in_field(
        &field,
        &BezierRecursiveProjectivePointSource2::Algebraic(point.clone()),
    )
}

/// Import a point through its original guard and image policy, preserving
/// its homogeneous denominator and selected field when available.
/// Rational images check the original guard first and use one active
/// total degree for both coordinates and the weight. A refused power
/// table stops the import before evaluating any later component.
pub(super) fn recursive_projective_point_source(
    point: &CurvePoint2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<BezierRecursiveProjectivePointSource2>>> {
    let source = match point {
        CurvePoint2(CurvePointData2::RationalImage(image)) => {
            if let Classification::Uncertain(reason) = image.validate(policy)? {
                return Ok(Classification::Uncertain(reason));
            }
            let sources = match recursive_projective_evidence_points(&[&image.source], policy)? {
                Classification::Decided(Some(sources)) => sources,
                Classification::Decided(None) => return Ok(Classification::Decided(None)),
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            };
            let source = &sources[0];
            let polynomials = [
                &image.map.numerators()[0],
                &image.map.numerators()[1],
                image.map.denominator(),
            ];
            let degree = decided!(
                crate::rational_map::common_homogeneous_degree(&polynomials),
                Ok
            );
            let evaluate = |polynomial| {
                Classification::from(evaluate_bivariate_homogeneous_polynomial(
                    polynomial,
                    &source.x,
                    &source.y,
                    &source.denominator,
                    degree,
                ))
            };
            let [x, y, denominator] = polynomials;
            let x = decided!(evaluate(x), Ok);
            let y = decided!(evaluate(y), Ok);
            let denominator = decided!(evaluate(denominator), Ok);
            return Ok(positive_recursive_projective_point(
                BezierRecursiveQuadraticProjectivePoint2 { x, y, denominator },
            )?
            .map(|point| Some(BezierRecursiveProjectivePointSource2::Recursive(point))));
        }
        CurvePoint2(CurvePointData2::Polynomial(_)) => None,
        CurvePoint2(CurvePointData2::Endpoint(endpoint)) => {
            return match endpoint.resolve(policy)? {
                Classification::Decided(Some(point)) => {
                    recursive_projective_point_source(&point, policy)
                }
                Classification::Decided(None) => Ok(Classification::Decided(None)),
                Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
            };
        }
        CurvePoint2(CurvePointData2::Exact(point)) => {
            Some(BezierRecursiveProjectivePointSource2::Exact(point.clone()))
        }
        CurvePoint2(CurvePointData2::Algebraic(point)) => Some(
            BezierRecursiveProjectivePointSource2::Algebraic(point.clone()),
        ),
        CurvePoint2(CurvePointData2::AlgebraicChordPair(point)) => {
            return Ok(match point.recursive_projective_point(policy)? {
                Classification::Decided(point) => Classification::Decided(
                    point.map(BezierRecursiveProjectivePointSource2::Recursive),
                ),
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            });
        }
        CurvePoint2(CurvePointData2::AlgebraicCuspChord(point)) => {
            return Ok(match point.recursive_projective_point(policy)? {
                Classification::Decided(point) => Classification::Decided(
                    point.map(BezierRecursiveProjectivePointSource2::Recursive),
                ),
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            });
        }
        CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(point)) => {
            return Ok(match point.recursive_projective_point(policy)? {
                Classification::Decided(point) => Classification::Decided(
                    point.map(BezierRecursiveProjectivePointSource2::Recursive),
                ),
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            });
        }
        CurvePoint2(CurvePointData2::AlgebraicChordParallel(point)) => {
            // Cardinal materialization is only an accelerator here.  Do not
            // ask a composite source chord to rediscover axis alignment by
            // exact endpoint comparison before importing the procedural
            // normalized point; that can construct the same joined field the
            // recursive carrier is specifically meant to avoid.
            if point.data.source.certified_axis_direction().is_some()
                && let Some(cardinal) = point.strict_cardinal_point_evidence(policy)?
            {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "recursive-projective-point",
                    "cardinal-displacement-canonicalized",
                );
                return recursive_projective_point_source(&cardinal, policy);
            }
            return Ok(match point.recursive_projective_point(policy)? {
                Classification::Decided(point) => Classification::Decided(
                    point.map(BezierRecursiveProjectivePointSource2::Recursive),
                ),
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            });
        }
        CurvePoint2(CurvePointData2::Similarity(point)) => {
            decided!(point.consume_policy(policy), Ok);
            let source = match recursive_projective_point_source(&point.data.source, policy)? {
                Classification::Decided(Some(source)) => source,
                Classification::Decided(None) => return Ok(Classification::Decided(None)),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            let source = match source {
                BezierRecursiveProjectivePointSource2::Exact(source) => {
                    BezierRecursiveProjectivePointSource2::Exact(
                        source.transform_similarity(&point.data.transform)?,
                    )
                }
                source @ (BezierRecursiveProjectivePointSource2::Algebraic(_)
                | BezierRecursiveProjectivePointSource2::Recursive(_)) => {
                    let source = match source {
                        BezierRecursiveProjectivePointSource2::Algebraic(source) => {
                            let Some(source) =
                                decided!(recursive_projective_algebraic_point_source(&source), Ok)
                            else {
                                return Ok(Classification::Decided(None));
                            };
                            source
                        }
                        BezierRecursiveProjectivePointSource2::Recursive(source) => source,
                        BezierRecursiveProjectivePointSource2::Exact(_) => unreachable!(),
                    };
                    let (m00, m01, m10, m11, tx, ty) = point.data.transform.affine_components();
                    let source = decided!(
                        Classification::from(source.transformed_affine(m00, m01, m10, m11, tx, ty)),
                        Ok
                    );
                    BezierRecursiveProjectivePointSource2::Recursive(source)
                }
            };
            Some(source)
        }
        CurvePoint2(CurvePointData2::AnalyticParallel(point)) => {
            return Ok(match point.recursive_projective_point(policy)? {
                Classification::Decided(point) => Classification::Decided(
                    point.map(BezierRecursiveProjectivePointSource2::Recursive),
                ),
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            });
        }
    };
    Ok(Classification::Decided(source))
}

/// Returns the homogeneous-denominator orientation already certified by a
/// retained point's construction.
///
/// Recursive chord, cusp, normalized-displacement, and analytic-parallel
/// points are published only after their denominators have been made
/// positive. Similarities preserve that denominator verbatim. A standalone
/// rational algebraic image is the sole variant whose authored weight may be
/// negative, so it reuses the image's exact selected-parameter predicate.
pub(super) fn recursive_projective_evidence_denominator_sign(
    point: &CurvePoint2,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    match point {
        CurvePoint2(CurvePointData2::RationalImage(image)) => {
            // The homogeneous image above is normalized before publication.
            image
                .validate(policy)
                .map(|valid| valid.map(|()| RealSign::Positive))
        }
        CurvePoint2(CurvePointData2::Polynomial(_)) => {
            Ok(Classification::Decided(RealSign::Positive))
        }
        CurvePoint2(CurvePointData2::Endpoint(endpoint)) => match endpoint.resolve(policy)? {
            Classification::Decided(Some(point)) => {
                recursive_projective_evidence_denominator_sign(&point, policy)
            }
            Classification::Decided(None) => {
                Ok(Classification::Uncertain(UncertaintyReason::RealSign))
            }
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        },
        CurvePoint2(CurvePointData2::Exact(_)) => Ok(Classification::Decided(RealSign::Positive)),
        CurvePoint2(CurvePointData2::Algebraic(point)) => point
            .predicate_evaluator(&policy.strict_counterpart())
            .map(|predicate| predicate.map(|predicate| predicate.denominator_sign())),
        CurvePoint2(CurvePointData2::Similarity(point)) => {
            decided!(point.consume_policy(policy), Ok);
            recursive_projective_evidence_denominator_sign(&point.data.source, policy)
        }
        CurvePoint2(CurvePointData2::AlgebraicChordParallel(point)) => {
            // Importing a cardinal displacement can reuse a translated
            // authored algebraic point, including its signed weight. Match
            // the exact representation chosen by the source importer.
            if point.data.source.certified_axis_direction().is_some()
                && let Some(cardinal) = point.strict_cardinal_point_evidence(policy)?
            {
                return recursive_projective_evidence_denominator_sign(&cardinal, policy);
            }
            Ok(Classification::Decided(RealSign::Positive))
        }
        CurvePoint2(CurvePointData2::AlgebraicChordPair(_))
        | CurvePoint2(CurvePointData2::AlgebraicCuspChord(_))
        | CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_))
        | CurvePoint2(CurvePointData2::AnalyticParallel(_)) => {
            Ok(Classification::Decided(RealSign::Positive))
        }
    }
}

/// Imports all participating points together. A base-field merge must rebase
/// the frame and every earlier point, not just the newest incoming point.
pub(super) fn embed_recursive_projective_point_sources<const N: usize>(
    authority: BezierRecursiveCircleFrame2,
    sources: [BezierRecursiveProjectivePointSource2; N],
    policy: &CurveContext,
) -> CurveResult<
    Classification<
        Option<(
            BezierRecursiveCircleFrame2,
            [BezierRecursiveQuadraticProjectivePoint2; N],
        )>,
    >,
> {
    let mut field = authority.field;
    let mut represented = Vec::with_capacity(N + 2);
    represented.extend([authority.center, authority.support_center]);
    for source in sources {
        if let Some(point) = decided!(
            recursive_projective_point_source_in_field(&field, &source),
            Ok
        ) {
            represented.push(point);
            continue;
        }
        let point = match source {
            BezierRecursiveProjectivePointSource2::Exact(_) => {
                return Ok(Classification::Decided(None));
            }
            BezierRecursiveProjectivePointSource2::Algebraic(algebraic) => {
                let Some(point) =
                    decided!(recursive_projective_algebraic_point_source(&algebraic), Ok)
                else {
                    return Ok(Classification::Decided(None));
                };
                point
            }
            BezierRecursiveProjectivePointSource2::Recursive(point) => point,
        };
        let point_field = point.denominator.field();
        if let Some(lifted) = decided!(
            optional_recursive_image(crate::storage::collect_proof(
                represented
                    .iter()
                    .map(|point| point.lifted_to(&point_field))
            )),
            Ok
        ) {
            field = point_field;
            represented = lifted;
            represented.push(point);
            continue;
        }
        let joined = decided!(field.joined_with(&point_field, policy)?, Ok);
        if let Some((joined, embeddings)) = joined
            && let Some(lifted) = decided!(
                optional_recursive_image(crate::storage::collect_proof(
                    represented.iter().map(|point| point.lifted_to(&joined))
                )),
                Ok
            )
            && let Some(point) = decided!(
                optional_recursive_image(point.embedded_to(&joined, &embeddings)),
                Ok
            )
        {
            field = joined;
            represented = lifted;
            represented.push(point);
            continue;
        }
        match recursive_merge_projective_point_fields(&field, &represented, &point, policy)? {
            Classification::Decided(Some((joined, lifted, point))) => {
                field = joined;
                represented = lifted;
                represented.push(point);
            }
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    let points = represented.split_off(2).try_into().unwrap_or_else(|_| {
        unreachable!("a frame import preserves the number of participating points")
    });
    let [center, support_center] = represented
        .try_into()
        .unwrap_or_else(|_| unreachable!("a circle frame retains its center and radial anchor"));
    Ok(Classification::Decided(Some((
        BezierRecursiveCircleFrame2 {
            field,
            center,
            support_center,
            normal_denominator: authority.normal_denominator,
        },
        points,
    ))))
}

/// Embeds an exact, singly selected, or ancestral recursive point in an
/// existing quadratic tower. Algebraic points are admitted only when their
/// selected parameter is already one of the base axes; adding an unrelated
/// root would destroy the tower's correlation and belongs in the represented
/// tensor fallback instead. Propagate work and storage refusals during
/// coordinate import before attempting a different field or projection.
pub(super) fn recursive_projective_point_source_in_field(
    field: &RecursiveQuadraticField,
    source: &BezierRecursiveProjectivePointSource2,
) -> Classification<Option<BezierRecursiveQuadraticProjectivePoint2>> {
    let point = match source {
        BezierRecursiveProjectivePointSource2::Exact(point) => (|| {
            Ok(BezierRecursiveQuadraticProjectivePoint2 {
                x: field.constant(point.x().clone())?,
                y: field.constant(point.y().clone())?,
                denominator: field.constant(Real::one())?,
            })
        })(),
        BezierRecursiveProjectivePointSource2::Algebraic(point) => {
            let base = field.retained_base();
            let Some(axis) = base
                .sources()
                .iter()
                .position(|source| source == point.parameter())
            else {
                return Classification::Decided(None);
            };
            let Some((x, y, denominator)) = (match point.retained_coordinate_polynomials() {
                Ok(rows) => rows,
                Err(error) => return crate::policy::projection_failure(error),
            }) else {
                return Classification::Decided(None);
            };
            let value = |coefficients: &[Real]| {
                if coefficients.is_empty() {
                    return Err(UncertaintyReason::Unsupported);
                }
                // A matched axis and nonempty powers establish a valid tensor:
                // all other extents are one. Only storage can prevent its
                // construction or the three zero radical coefficients.
                let polynomial = DenseTensorPolynomial::from_axis_polynomial(
                    base.sources().len(),
                    axis,
                    coefficients,
                )
                .ok_or(UncertaintyReason::StorageUnavailable)?;
                let expression = TwoSquareRootExpression::from_rational(polynomial)?;
                RecursiveQuadraticValue::from_base(base.clone(), expression)
            };
            let embed = || -> Result<_, UncertaintyReason> {
                Ok(BezierRecursiveQuadraticProjectivePoint2 {
                    x: value(x)?,
                    y: value(y)?,
                    denominator: value(denominator)?,
                })
            };
            embed().and_then(|point| point.lifted_to(field))
        }
        BezierRecursiveProjectivePointSource2::Recursive(point) => {
            if let Some(image) = decided!(optional_recursive_image(point.lifted_to(field))) {
                return Classification::Decided(Some(image));
            }
            if let Some(image) = decided!(optional_recursive_image(
                point.embedded_to_equivalent_field(field)
            )) {
                return Classification::Decided(Some(image));
            }
            // A stored speed may use a radical in only one frame. A new
            // axis or generator needs the explicit join path.
            let source_field = point.denominator.field();
            let source_base = source_field.retained_base();
            let target_base = field.retained_base();
            let Some(axes) = decided!(recursive_existing_axes(source_base, target_base)) else {
                return Classification::Decided(None);
            };
            let strict = CurveContext::STRICT;
            let replay = strict
                .bounded_exact_predicate_pass(|| {
                    recursive_embed_foreign_field(&source_field, axes, field.clone(), &strict)
                })
                .unwrap_or_else(crate::policy::projection_failure);
            let Some((target, embedding)) =
                decided!(crate::policy::optional_specialization(replay))
            else {
                return Classification::Decided(None);
            };
            if !target.same_field(field) {
                return Classification::Decided(None);
            }
            return optional_recursive_image(foreign_embedding_projective_point(
                &embedding, point, &target,
            ));
        }
    };
    optional_recursive_image(point)
}

/// Recovers a finite parameter on a certified nonsingular quadratic conic.
/// The caller owns incidence on the target support. Homogeneous dual linear
/// forms stay in the point's existing recursive field; no new construction
/// root or global Cartesian projection is required. `None` excludes the
/// target's closed unit chart, including its affine infinity.
pub(crate) fn quadratic_conic_parameter_at_incident_point(
    point: &CurvePoint2,
    target: &RationalBezier2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<CurveParameter2>>> {
    let controls = match target.quadratic_homogeneous_controls(policy)? {
        Classification::Decided(Some(controls)) => controls,
        Classification::Decided(None) => {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        }
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let point = match recursive_projective_evidence_points(&[point], policy)? {
        Classification::Decided(Some(mut points)) => points
            .pop()
            .expect("one conic inverse request retains one projective point"),
        Classification::Decided(None) => {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        }
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    };
    let point = decided!(positive_recursive_projective_point(point)?, Ok);

    let cross = |first: &[Real; 3], second: &[Real; 3]| {
        [
            &first[1] * &second[2] - &first[2] * &second[1],
            &first[2] * &second[0] - &first[0] * &second[2],
            &first[0] * &second[1] - &first[1] * &second[0],
        ]
    };
    let dual = [
        cross(&controls[1], &controls[2]),
        cross(&controls[2], &controls[0]),
        cross(&controls[0], &controls[1]),
    ];
    let coordinate = |linear: &[Real; 3]| {
        point
            .x
            .scale(&linear[0])?
            .add(&point.y.scale(&linear[1])?)?
            .add(&point.denominator.scale(&linear[2])?)
    };
    // On the incident conic the dual coordinates are proportional to
    // ((1-u)^2, 2u(1-u), u^2). Thus (b + 2c) / (2(a + b + c))
    // recovers every finite u, including both endpoints. The two separate
    // ratios b/(2a+b) and 2c/(b+2c) introduce avoidable endpoint base points
    // and require deciding a vanishing denominator before changing charts.
    // Combine the linear forms before importing them into the point field.
    let two = Real::from(2_i8);
    let numerator_linear = std::array::from_fn(|axis| &dual[1][axis] + &two * &dual[2][axis]);
    let denominator_linear =
        std::array::from_fn(|axis| &two * (&dual[0][axis] + &dual[1][axis] + &dual[2][axis]));
    let (Some(numerator), Some(denominator)) = (
        decided!(optional_recursive_image(coordinate(&numerator_linear)), Ok),
        decided!(
            optional_recursive_image(coordinate(&denominator_linear)),
            Ok
        ),
    ) else {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    };
    let strict = policy.strict_counterpart();
    let (numerator, denominator) = match denominator.sign(&strict)? {
        Classification::Decided(RealSign::Positive) => (numerator, denominator),
        Classification::Decided(RealSign::Negative) => (
            decided!(
                Classification::from(numerator.scale(&Real::from(-1_i8))),
                Ok
            ),
            decided!(
                Classification::from(denominator.scale(&Real::from(-1_i8))),
                Ok
            ),
        ),
        Classification::Decided(RealSign::Zero) => {
            return Ok(Classification::Decided(None));
        }
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    };
    let parameter = RecursiveQuadraticProjectiveScalar {
        numerator,
        denominator,
    };
    let zero_order = decided!(parameter.order_to_real(&Real::zero(), &strict)?, Ok);
    let one_order = decided!(parameter.order_to_real(&Real::one(), &strict)?, Ok);
    if zero_order == std::cmp::Ordering::Less || one_order == std::cmp::Ordering::Greater {
        return Ok(Classification::Decided(None));
    }
    if zero_order == std::cmp::Ordering::Equal {
        return Ok(Classification::Decided(Some(CurveParameter2::from(
            BezierParameter2::Exact(Real::zero()),
        ))));
    }
    if one_order == std::cmp::Ordering::Equal {
        return Ok(Classification::Decided(Some(CurveParameter2::from(
            BezierParameter2::Exact(Real::one()),
        ))));
    }
    if let Some(exact) = parameter.exact_real_value() {
        return Ok(Classification::Decided(Some(CurveParameter2::from(
            BezierParameter2::Exact(exact),
        ))));
    }
    Ok(BezierRecursiveProjectiveParameter2::new(parameter, policy)?
        .map(|parameter| Some(CurveParameter2::from_recursive_projective(parameter))))
}

/// Imports a fixed set of retained point evidences into their least shared
/// recursive tower. When no input owns a tower yet, the independently
/// selected algebraic parameters form a rational dense base with two trivial
/// positive generators. Exact and base-axis algebraic points then enter as
/// constants or native polynomials, while divergent descendants append only
/// their certified positive generators.
#[track_caller]
pub(super) fn recursive_projective_evidence_points(
    points: &[&CurvePoint2],
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Vec<BezierRecursiveQuadraticProjectivePoint2>>>> {
    let mut sources = decided!(crate::storage::workspace(points.len()), Ok);
    for point in points {
        match recursive_projective_point_source(point, policy)? {
            Classification::Decided(Some(source)) => sources.push(source),
            Classification::Decided(None) => {
                return Ok(Classification::Decided(None));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    let mut field = if let Some(field) = sources.iter().find_map(|source| match source {
        BezierRecursiveProjectivePointSource2::Recursive(point) => Some(point.denominator.field()),
        BezierRecursiveProjectivePointSource2::Exact(_)
        | BezierRecursiveProjectivePointSource2::Algebraic(_) => None,
    }) {
        field
    } else {
        let mut base_sources = Vec::new();
        for source in &sources {
            let BezierRecursiveProjectivePointSource2::Algebraic(point) = source else {
                continue;
            };
            if !base_sources.contains(point.parameter()) {
                decided!(
                    crate::storage::push(
                        &mut base_sources,
                        decided!(hypersolve::refine_source_bounds(point.parameter(), 0), Ok)
                    ),
                    Ok
                );
            }
        }
        let Some(field) = decided!(recursive_rational_base(base_sources), Ok) else {
            return Ok(Classification::Decided(None));
        };
        field
    };
    let mut represented = decided!(crate::storage::workspace(sources.len()), Ok);
    for source in &sources {
        if let Some(point) = decided!(
            recursive_projective_point_source_in_field(&field, source),
            Ok
        ) {
            represented.push(point);
            continue;
        }
        let source_point = match source {
            BezierRecursiveProjectivePointSource2::Algebraic(point) => {
                let Some(point) = decided!(recursive_projective_algebraic_point_source(point), Ok)
                else {
                    return Ok(Classification::Decided(None));
                };
                point
            }
            BezierRecursiveProjectivePointSource2::Recursive(point) => point.clone(),
            BezierRecursiveProjectivePointSource2::Exact(_) => {
                unreachable!("exact points embed in every recursive field")
            }
        };
        let mut point = source_point;
        let active_base = field.retained_base();
        let point_field = point.denominator.field();
        let point_base = point_field.retained_base();
        if !triomphe::Arc::ptr_eq(active_base, point_base)
            && recursive_quadratic_bases_equivalent(active_base, point_base)
        {
            let Some(rebased) = decided!(
                optional_recursive_image(point.rebased_to_equivalent_base(active_base.clone())),
                Ok
            ) else {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            };
            point = rebased;
        }
        let point_field = point.denominator.field();
        if let Some(lifted) = decided!(
            optional_recursive_image(crate::storage::collect_proof(
                represented
                    .iter()
                    .map(|point| point.lifted_to(&point_field))
            )),
            Ok
        ) {
            field = point_field;
            represented = lifted;
            represented.push(point.clone());
            continue;
        }
        #[cfg(test)]
        let force_field_join = std::env::var_os("HYPERCURVE_DEBUG_FORCE_RECURSIVE_JOIN").is_some()
            && matches!(
                points,
                [
                    CurvePoint2(CurvePointData2::AlgebraicChordParallel(first)),
                    CurvePoint2(CurvePointData2::AlgebraicChordParallel(second)),
                ] if !first.shares_carrier(second)
                    && matches!(first.source_endpoint(), CurvePoint2(CurvePointData2::Exact(_)))
                    && first.source_endpoint().shares_storage(second.source_endpoint())
            );
        #[cfg(not(test))]
        let force_field_join = false;
        if policy.has_bounded_exact_predicate_budget() && !force_field_join {
            #[cfg(test)]
            if std::env::var_os("HYPERCURVE_DEBUG_CHORD_PAIR_SIDES").is_some()
                && points.len() == 2
                && points.iter().all(|point| {
                    matches!(
                        point,
                        CurvePoint2(CurvePointData2::AlgebraicChordParallel(_))
                    )
                })
            {
                let active_depth = field.extension_depth();
                let active_base = field.retained_base();
                let incoming_depth = point_field.extension_depth();
                let incoming_base = point_field.retained_base();
                let shared_sources = active_base
                    .sources()
                    .iter()
                    .filter(|source| incoming_base.sources().contains(source))
                    .count();
                eprintln!(
                    "recursive parallel tuple fields bases=({},{}) shared-sources={} extensions=({},{}) same-base={} equivalent-base={}",
                    active_base.sources().len(),
                    incoming_base.sources().len(),
                    shared_sources,
                    active_depth,
                    incoming_depth,
                    triomphe::Arc::ptr_eq(active_base, incoming_base),
                    recursive_quadratic_bases_equivalent(active_base, incoming_base),
                );
            }
            // Divergent recursive descendants require a new exact field
            // compositum.  That is the unbounded cold promotion which the
            // APPROXIMATE_512 preliminary pass is expressly allowed to
            // decline: the enclosing complete kernel immediately replays
            // with its terminal policy enabled.  STRICT still reaches the
            // exact join below, and no approximate decision is consumed
            // here.
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "recursive-projective-evidence",
                "bounded-before-field-join",
            );
            return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
        }
        #[cfg(test)]
        if std::env::var_os("HYPERCURVE_DEBUG_CHORD_PAIR_SIDES").is_some() {
            let caller = std::panic::Location::caller();
            eprintln!(
                "recursive evidence field join caller={}:{} points={} selects-approximate={} permits-approximate={}",
                caller.file(),
                caller.line(),
                points.len(),
                policy.selects_approximate_512(),
                policy.permits_approximate_512(),
            );
        }
        let joined = decided!(field.joined_with(&point_field, policy)?, Ok);
        let Some((joined, embeddings)) = joined else {
            match recursive_merge_projective_point_fields(&field, &represented, &point, policy)? {
                Classification::Decided(Some((joined, mut lifted, point))) => {
                    field = joined;
                    lifted.push(point);
                    represented = lifted;
                    continue;
                }
                Classification::Decided(None) => {
                    return Ok(Classification::Decided(None));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        };
        let Some(lifted) = decided!(
            optional_recursive_image(crate::storage::collect_proof(
                represented.iter().map(|point| point.lifted_to(&joined))
            )),
            Ok
        ) else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        let Some(point) = decided!(
            optional_recursive_image(point.embedded_to(&joined, &embeddings)),
            Ok
        ) else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        field = joined;
        represented = lifted;
        represented.push(point);
    }
    Ok(Classification::Decided(Some(represented)))
}

/// Imports point evidence for predicates whose homogeneous formulas require
/// positive denominators. Authored algebraic images can retain negative
/// weights; transport their existing sign proof before consuming that formula.
/// The raw importer remains available to consumers that handle signed gauges.
pub(super) fn positive_recursive_projective_evidence_points(
    evidence: &[&CurvePoint2],
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Vec<BezierRecursiveQuadraticProjectivePoint2>>>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    let points = match recursive_projective_evidence_points(evidence, policy)? {
        Classification::Decided(Some(points)) => points,
        other => return Ok(other),
    };
    let mut positive = Vec::with_capacity(points.len());
    for (point, evidence) in points.into_iter().zip(evidence) {
        let sign = decided!(
            recursive_projective_evidence_denominator_sign(evidence, policy)?,
            Ok
        );
        positive.push(orient_recursive_projective_point_positive(point, sign)?);
    }
    Ok(crate::policy::decided_after_work(Some(positive)))
}

/// Imports fixed affine points through their selected coordinate witnesses
/// instead of constructing a primitive compositum of divergent recursive
/// towers.  Every coordinate remains an exact selected algebraic number; the
/// dense base merely evaluates their authored isolated tuple directly.
/// Drop unit output axes before field admission. A refused row stops the batch.
pub(super) fn represented_projective_evidence_points(
    points: &[&CurvePoint2],
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Vec<BezierRecursiveQuadraticProjectivePoint2>>>> {
    let mut represented = Vec::with_capacity(points.len().saturating_mul(2));
    for point in points {
        match represented_point_evidence_coordinates(point, policy)? {
            Classification::Decided(coordinates) => represented.extend(coordinates),
            Classification::Uncertain(reason) => {
                #[cfg(test)]
                if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
                    let kind = match point {
                        CurvePoint2(CurvePointData2::Polynomial(_)) => "polynomial",
                        CurvePoint2(CurvePointData2::RationalImage(_)) => "rational-image",
                        CurvePoint2(CurvePointData2::Exact(_)) => "exact",
                        CurvePoint2(CurvePointData2::Algebraic(_)) => "algebraic",
                        CurvePoint2(CurvePointData2::AlgebraicChordPair(_)) => "pair",
                        CurvePoint2(CurvePointData2::AlgebraicCuspChord(_)) => "cusp",
                        CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_)) => "derived",
                        CurvePoint2(CurvePointData2::AlgebraicChordParallel(_)) => "parallel",
                        CurvePoint2(CurvePointData2::AnalyticParallel(_)) => "analytic",
                        CurvePoint2(
                            CurvePointData2::Similarity(_) | CurvePointData2::Endpoint(_),
                        ) => "similarity",
                    };
                    eprintln!(
                        "represented projective evidence stage=coordinate kind={kind} reason={reason:?}"
                    );
                }
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    let Some((sources, mut coordinates)) = decided!(
        crate::policy::optional_predicate(represented_tensor_coordinates(&represented)),
        Ok
    ) else {
        return Ok(Classification::Decided(None));
    };
    let Some(()) = decided!(
        remove_independent_output_axes(&mut coordinates, sources.len()),
        Ok
    ) else {
        return Ok(Classification::Decided(None));
    };
    let one = decided!(recursive_unit_tensor(sources.len()), Ok);
    let Some(field) = decided!(recursive_rational_base(sources), Ok) else {
        return Ok(Classification::Decided(None));
    };
    let RecursiveQuadraticField::Base(base) = &field else {
        unreachable!("a represented point import begins in its dense base field")
    };
    let Some(denominator) = decided!(
        optional_recursive_image(recursive_quadratic_rational_value(base, one)),
        Ok
    ) else {
        return Ok(Classification::Decided(None));
    };
    let mut imported = Vec::with_capacity(points.len());
    for coordinates in coordinates.as_chunks::<2>().0 {
        let (Some(x), Some(y)) = (
            decided!(
                optional_recursive_image(recursive_quadratic_rational_value(
                    base,
                    coordinates[0].clone()
                )),
                Ok
            ),
            decided!(
                optional_recursive_image(recursive_quadratic_rational_value(
                    base,
                    coordinates[1].clone()
                )),
                Ok
            ),
        ) else {
            return Ok(Classification::Decided(None));
        };
        imported.push(BezierRecursiveQuadraticProjectivePoint2 {
            x,
            y,
            denominator: denominator.clone(),
        });
    }
    if imported.len() != points.len() {
        return Ok(Classification::Decided(None));
    }
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::record(
        "hypercurve",
        "recursive-projective-evidence",
        "represented-flat-base",
    );
    Ok(Classification::Decided(Some(imported)))
}

/// Evaluate ascending power coefficients at n/d after multiplying through by dᵏ,
/// where k is the last coefficient index. An empty polynomial or incompatible
/// lift gives `Unsupported`. Preserve work, storage and reduction failures.
pub(super) fn recursive_projective_polynomial_value(
    coefficients: &[RecursiveQuadraticValue],
    scalar: &RecursiveQuadraticProjectiveScalar,
) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
    let field = scalar.denominator.field();
    let mut coefficients = coefficients.iter().rev();
    let mut value = field.lift(coefficients.next().ok_or(UncertaintyReason::Unsupported)?)?;
    let mut denominator_power = field.constant(Real::one())?;
    for coefficient in coefficients {
        denominator_power = denominator_power.multiply(&scalar.denominator)?;
        value = value
            .multiply(&scalar.numerator)?
            .add(&field.lift(coefficient)?.multiply(&denominator_power)?)?;
    }
    Ok(value)
}

/// Substitutes one recursive projective scalar for the first axis while
/// preserving a caller-selected common homogeneous degree. The returned
/// coefficients remain a polynomial in the independent second parameter.
/// Insufficient degree gives `Unsupported`. A failed column stops the row.
pub(super) fn recursive_projective_bivariate_first_parameter_polynomial(
    polynomial: &BivariatePolynomial,
    parameter: &BezierRecursiveProjectiveParameter2,
    first_degree: usize,
) -> Result<Vec<RecursiveQuadraticValue>, UncertaintyReason> {
    if bivariate_first_active_degree(polynomial) > first_degree {
        return Err(UncertaintyReason::Unsupported);
    }
    let coefficient_count = polynomial
        .coefficients
        .iter()
        .map(Vec::len)
        .max()
        .unwrap_or(1)
        .max(1);
    crate::storage::collect_proof((0..coefficient_count).map(|second_power| {
        let first_coefficients = polynomial
            .coefficients
            .iter()
            .map(|row| row.get(second_power).cloned().unwrap_or_else(Real::zero))
            .collect::<Vec<_>>();
        parameter.homogeneous_polynomial_value(&first_coefficients, first_degree)
    }))
}

/// A unique simple unit-interval root of an incidence polynomial of degree
/// at most two. Opposite endpoint signs force exactly one crossing, including
/// when the nominal quadratic has degree one.
#[derive(Clone, Debug)]
pub(super) struct BezierRecursiveQuadraticUnitCrossing2 {
    /// Strict sign of the incidence polynomial at zero.
    pub(super) start_sign: RealSign,
    /// Strict sign at one, also the derivative sign at the crossing.
    pub(super) end_sign: RealSign,
    /// Present only when the quadratic orientation separated under a small
    /// bounded filter.  Opposite endpoint signs already prove one unique,
    /// simple unit root for a polynomial of degree at most two; they do not
    /// require expanding a deep retained field merely to orient its leading
    /// coefficient.
    pub(super) leading_sign: Option<RealSign>,
    /// Lower bracket endpoint, equal to the upper endpoint for a proved exact root.
    pub(super) lower: Real,
    /// Upper bracket endpoint after optional certified bisection.
    pub(super) upper: Real,
}

/// Try the endpoint sign witness for three ascending power coefficients.
/// At most twelve midpoint signs tighten the bracket. An unavailable midpoint
/// sign leaves the last certified bracket usable.
/// Storage or work refusal stops even an optional midpoint query.
pub(super) fn recursive_quadratic_polynomial_strict_unit_crossing(
    field: &RecursiveQuadraticField,
    coefficients: &[RecursiveQuadraticValue],
) -> Classification<Option<BezierRecursiveQuadraticUnitCrossing2>> {
    let [constant, _, quadratic] = coefficients else {
        return Classification::Decided(None);
    };
    let value_at = |parameter: &Real| {
        let parameter = field.constant(parameter.clone())?;
        let mut value = field.constant(Real::zero())?;
        for coefficient in coefficients.iter().rev() {
            value = value.multiply(&parameter)?.add(coefficient)?;
        }
        Ok(value)
    };
    let start_sign = decided!(constant.bounded_or_exact_real_witness_sign());
    #[cfg(test)]
    if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
        eprintln!(
            "strict unit crossing stage=start-sign sign={start_sign:?} exact-real-witness={}",
            constant
                .exact_real_value_with_retained_witnesses()
                .is_some(),
        );
        if start_sign.is_none() {
            for (index, coefficient) in coefficients.iter().enumerate() {
                let witness = coefficient.exact_real_value_with_retained_witnesses();
                let interval = coefficient.interval(512, Some(-512));
                eprintln!(
                    "strict unit crossing coefficient={index} structural-zero={} stored-zero={} witness-value={:?} witness-zero={:?} witness-immediate={:?} witness-certified={:?} interval={:?}",
                    coefficient.is_structurally_zero(),
                    coefficient.is_coefficientwise_stored_zero(),
                    witness.as_ref().map(Real::to_f64_lossy),
                    witness.as_ref().map(Real::zero_status),
                    witness.as_ref().and_then(Real::immediate_sign),
                    witness
                        .as_ref()
                        .and_then(|value| value.certified_sign_until(-512).sign()),
                    interval.map(|interval| (
                        interval.lower.to_f64_lossy(),
                        interval.upper.to_f64_lossy(),
                    )),
                );
            }
        }
    }
    let Some(start_sign) = start_sign else {
        return Classification::Decided(None);
    };
    let Some(end_value) = decided!(optional_recursive_image(value_at(&Real::one()))) else {
        return Classification::Decided(None);
    };
    let end_sign = decided!(end_value.bounded_or_exact_real_witness_sign());
    #[cfg(test)]
    if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
        eprintln!(
            "strict unit crossing stage=end-sign sign={end_sign:?} exact-real-witness={}",
            end_value
                .exact_real_value_with_retained_witnesses()
                .is_some(),
        );
    }
    let Some(end_sign) = end_sign else {
        return Classification::Decided(None);
    };
    if matches!(
        (start_sign, end_sign),
        (RealSign::Positive, RealSign::Negative) | (RealSign::Negative, RealSign::Positive)
    ) {
        // Keep the radical-formula fast path when the orientation is cheap,
        // but never let this optional representation choice dominate the
        // exact opposite-sign bracket authority.
        let leading_sign = decided!(quadratic.bounded_interval_sign(0..=16));
        let leading_sign = leading_sign.filter(|sign| *sign != RealSign::Zero);
        #[cfg(test)]
        if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
            eprintln!("strict unit crossing stage=leading-sign sign={leading_sign:?}");
        }
        let mut lower = Real::zero();
        let mut upper = Real::one();
        let mut lower_sign = start_sign;
        // Retain enough construction-time bits for downstream normalized
        // offset predicates. Four bits prove the unique crossing but leave a
        // dependency-wide Cartesian enclosure; twelve still costs only a
        // handful of low-degree retained-field interval signs and avoids a
        // later recursive norm for ordinary separated offset supports.
        for _refinement_index in 0..12 {
            let Ok(midpoint) = (&lower + &upper) / Real::from(2_i8) else {
                return Classification::Decided(None);
            };
            let Some(midpoint_value) = decided!(optional_recursive_image(value_at(&midpoint)))
            else {
                break;
            };
            let Some(midpoint_sign) = (if midpoint_value.is_structurally_zero() {
                Some(RealSign::Zero)
            } else {
                decided!(midpoint_value.bounded_or_exact_real_witness_sign())
            }) else {
                // This refinement is optional. The existing opposite-sign
                // bracket still certifies the unique root of degree at most two.
                break;
            };
            match midpoint_sign {
                RealSign::Zero => {
                    lower = midpoint.clone();
                    upper = midpoint;
                    break;
                }
                sign if sign == lower_sign => {
                    lower = midpoint;
                    lower_sign = sign;
                }
                _ => upper = midpoint,
            }
            #[cfg(test)]
            if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
                eprintln!(
                    "strict unit crossing stage=refinement-complete index={_refinement_index}"
                );
            }
        }
        Classification::Decided(Some(BezierRecursiveQuadraticUnitCrossing2 {
            start_sign,
            end_sign,
            leading_sign,
            lower,
            upper,
        }))
    } else {
        Classification::Decided(None)
    }
}

/// Solves one linear or quadratic polynomial directly in its retained
/// recursive coefficient field. `None` declines the fast path when the active
/// degree or a required strict sign cannot be certified. Denied work and
/// storage stop the query before projection. Every returned denominator is
/// strictly positive and the roots are ordered by their authored real value.
/// A double root contributes one entry. Reserve the entire result before
/// publishing any branch, even at a known pair of endpoints.
pub(super) fn recursive_quadratic_polynomial_projective_roots(
    field: &RecursiveQuadraticField,
    coefficients: &[RecursiveQuadraticValue],
    strict_unit_crossing: Option<&BezierRecursiveQuadraticUnitCrossing2>,
    policy: &CurveContext,
) -> CurveResult<Option<Vec<RecursiveQuadraticProjectiveScalar>>> {
    use crate::policy::{optional_predicate, require_projection};
    use crate::storage::{require_slots, singleton, workspace};
    let strict = policy.strict_counterpart();
    match coefficients {
        [constant, linear] => {
            let (numerator, denominator) =
                match require_projection(optional_predicate(linear.sign(&strict)?))? {
                    Some(RealSign::Positive) => (
                        constant
                            .scale(&Real::from(-1_i8))
                            .map_err(crate::storage::proof_error)?,
                        linear.clone(),
                    ),
                    Some(RealSign::Negative) => (
                        constant.clone(),
                        linear
                            .scale(&Real::from(-1_i8))
                            .map_err(crate::storage::proof_error)?,
                    ),
                    Some(RealSign::Zero) | None => {
                        return Ok(None);
                    }
                };

            let roots = require_slots(singleton(RecursiveQuadraticProjectiveScalar {
                numerator,
                denominator,
            }))?;
            crate::policy::check_curve_work()?;
            Ok(Some(roots))
        }
        [constant, linear, quadratic] => {
            let quadratic_sign = if let Some(crossing) = strict_unit_crossing {
                let Some(sign) = crossing.leading_sign else {
                    return Ok(None);
                };
                sign
            } else {
                let quadratic_sign = quadratic.sign(&strict)?;
                #[cfg(test)]
                if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
                    eprintln!(
                        "recursive quadratic roots stage=quadratic-sign result={quadratic_sign:?} exact-real-witness={}",
                        quadratic
                            .exact_real_value_with_retained_witnesses()
                            .is_some(),
                    );
                }
                match require_projection(optional_predicate(quadratic_sign))? {
                    Some(sign @ (RealSign::Positive | RealSign::Negative)) => sign,
                    Some(RealSign::Zero) | None => {
                        return Ok(None);
                    }
                }
            };
            if strict_unit_crossing.is_none()
                && require_projection(constant.bounded_or_exact_real_witness_sign())?
                    == Some(RealSign::Zero)
                && let Some(end) = require_projection(optional_recursive_image(
                    constant.add(linear).and_then(|value| value.add(quadratic)),
                ))?
                && require_projection(end.bounded_or_exact_real_witness_sign())?
                    == Some(RealSign::Zero)
                && let (Some(zero), Some(one)) = (
                    require_projection(optional_recursive_image(field.constant(Real::zero())))?,
                    require_projection(optional_recursive_image(field.constant(Real::one())))?,
                )
            {
                // A nonzero quadratic vanishing at both native endpoints is
                // a*x*(x-1). Keep those exact scalars instead of adjoining
                // sqrt(a²) and later reconstructing 0 and 1 from that field.
                let mut roots = require_slots(workspace(2))?;
                roots.extend([
                    RecursiveQuadraticProjectiveScalar {
                        numerator: zero,
                        denominator: one.clone(),
                    },
                    RecursiveQuadraticProjectiveScalar {
                        numerator: one.clone(),
                        denominator: one,
                    },
                ]);
                crate::policy::check_curve_work()?;
                return Ok(Some(roots));
            }
            let discriminant = linear
                .square()
                .and_then(|linear_squared| {
                    quadratic
                        .multiply(constant)
                        .and_then(|product| product.scale(&Real::from(4_i8)))
                        .and_then(|product| linear_squared.subtract(&product))
                })
                .map_err(crate::storage::proof_error)?;
            let discriminant_sign = if strict_unit_crossing.is_some() {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "recursive-polynomial-roots",
                    "strict-sign-change-discriminant",
                );
                RealSign::Positive
            } else {
                let discriminant_sign = discriminant.sign(&strict)?;
                #[cfg(test)]
                if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
                    eprintln!(
                        "recursive quadratic roots stage=discriminant-sign result={discriminant_sign:?} exact-real-witness={}",
                        discriminant
                            .exact_real_value_with_retained_witnesses()
                            .is_some(),
                    );
                }
                match require_projection(optional_predicate(discriminant_sign))? {
                    Some(sign) => sign,
                    None => return Ok(None),
                }
            };
            if discriminant_sign == RealSign::Negative {
                return Ok(Some(Vec::new()));
            }
            let root_field = if discriminant_sign == RealSign::Positive {
                crate::policy::require_projection(optional_recursive_image(
                    field.extension(discriminant),
                ))?
            } else {
                Some(field.clone())
            }
            .ok_or_else(|| {
                CurveError::Topology("a recursive quadratic root could not extend its field".into())
            })?;
            let lifted_linear = root_field
                .lift(linear)
                .map_err(crate::storage::proof_error)?;
            let lifted_quadratic = root_field
                .lift(quadratic)
                .map_err(crate::storage::proof_error)?;
            let denominator_negative = quadratic_sign == RealSign::Negative;
            let mut denominator = lifted_quadratic
                .scale(&Real::from(2_i8))
                .map_err(crate::storage::proof_error)?;
            if denominator_negative {
                denominator = denominator
                    .scale(&Real::from(-1_i8))
                    .map_err(crate::storage::proof_error)?;
            }
            let radical = if discriminant_sign == RealSign::Positive {
                crate::policy::require_projection(optional_recursive_image(
                    root_field.element(
                        field
                            .constant(Real::zero())
                            .map_err(crate::storage::proof_error)?,
                        field
                            .constant(Real::one())
                            .map_err(crate::storage::proof_error)?,
                    ),
                ))?
            } else {
                Some(
                    root_field
                        .constant(Real::zero())
                        .map_err(crate::storage::proof_error)?,
                )
            }
            .ok_or_else(|| {
                CurveError::Topology(
                    "a recursive quadratic field lost its discriminant root".into(),
                )
            })?;
            let branches: &[i8] = if discriminant_sign == RealSign::Zero {
                &[0]
            } else {
                &[-1, 1]
            };
            let mut roots = require_slots(workspace(branches.len()))?;
            for branch in branches {
                let mut numerator = lifted_linear
                    .scale(&Real::from(-1_i8))
                    .and_then(|value| {
                        radical
                            .scale(&Real::from(*branch))
                            .and_then(|root| value.add(&root))
                    })
                    .map_err(crate::storage::proof_error)?;
                if denominator_negative {
                    numerator = numerator
                        .scale(&Real::from(-1_i8))
                        .map_err(crate::storage::proof_error)?;
                }
                roots.push(RecursiveQuadraticProjectiveScalar {
                    numerator,
                    denominator: denominator.clone(),
                });
            }
            if roots.len() == 2 && denominator_negative {
                roots.swap(0, 1);
            }
            crate::policy::check_curve_work()?;
            Ok(Some(roots))
        }
        _ => Ok(None),
    }
}

/// Sign a power-basis polynomial at a retained parameter. A recursive root
/// supplies its own sign authority. For a native Bézier parameter, evaluate in
/// the joint target embedding. Other parameter representations decline.
pub(super) fn recursive_projective_polynomial_sign_at_parameter(
    field: &RecursiveQuadraticField,
    coefficients: &[RecursiveQuadraticValue],
    parameter: &CurveParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    if let Some(parameter) = parameter.as_recursive_projective() {
        // A selected polynomial root is an exact parameter even when it has
        // no explicit projective scalar. Signs consume its retained root
        // authority directly instead of requiring a field-valued image.
        return parameter.recursive_polynomial_sign(coefficients, policy);
    }
    let Some(parameter) = parameter.as_bezier_parameter() else {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    };
    let base = field.retained_base();
    decided!(
        recursive_target_polynomial(
            field,
            base,
            &bezier_parameter_root_representation(parameter)?,
            coefficients
        ),
        Ok
    )
    .ok_or_else(|| {
        CurveError::Topology(
            "a recursive polynomial predicate exceeded its retained field budget".into(),
        )
    })?
    .sign(policy)
}

/// Keeps simple roots in the already-selected recursive coefficient field.
/// On a finite interval the division-free Bernstein isolator returns exact
/// endpoint values or brackets sharing the original polynomial authority.
/// A zero polynomial or unresolved multiplicity leaves enumeration to the
/// caller. A reached work limit stops isolation and an invalid interval fails.
pub(super) fn recursive_quadratic_polynomial_local_parameters(
    field: &RecursiveQuadraticField,
    coefficients: &[RecursiveQuadraticValue],
    bounds: [&Real; 2],
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Vec<CurveParameter2>>>> {
    use crate::policy::classification_after_work;
    decided!(classification_after_work(Classification::Decided(())), Ok);
    let mut context = RecursiveQuadraticOrderedFieldContext {
        field: field.clone(),
        policy: *policy,
    };
    let authority = crate::storage::share(decided!(
        BezierRecursivePolynomialParameterAuthority2::new(
            field.clone(),
            decided!(crate::storage::copy(coefficients), Ok),
        ),
        Ok
    ))?;
    let report = match isolate_ordered_field_polynomial_roots(
        decided!(crate::storage::copy(&authority.coefficients), Ok),
        bounds[0],
        bounds[1],
        OrderedFieldRootIsolationConfig {
            max_subdivision_depth: 512,
            refinement_steps: 8,
        },
        &mut context,
    ) {
        Ok(report) => report,
        Err(RecursiveQuadraticOrderedFieldError::Uncertain(reason)) => {
            #[cfg(test)]
            if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
                eprintln!("recursive polynomial local isolation stage=sign-uncertain");
            }
            return Ok(crate::policy::optional_specialization(
                Classification::Uncertain(reason),
            ));
        }
        Err(RecursiveQuadraticOrderedFieldError::Context(error)) => return Err(error),
    };
    #[cfg(test)]
    if std::env::var_os("HYPERCURVE_DEBUG_RATIONAL_BLOCKER").is_some() {
        eprintln!(
            "recursive polynomial local isolation stage=complete status={:?} subdivisions={}",
            report.status, report.subdivision_steps,
        );
    }
    match report.status {
        OrderedFieldRootIsolationStatus::Isolated => {}
        OrderedFieldRootIsolationStatus::CompleteFallbackRequired
        | OrderedFieldRootIsolationStatus::IdenticallyZero => {
            return Ok(classification_after_work(Classification::Decided(None)));
        }
        OrderedFieldRootIsolationStatus::BudgetExhausted => {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        OrderedFieldRootIsolationStatus::InvalidInterval => {
            return Err(CurveError::InvalidBezierRange);
        }
    }
    let mut retained = decided!(crate::storage::workspace(report.intervals.len()), Ok);
    for root in report.intervals {
        retained.push(if let Some(value) = root.exact_root {
            CurveParameter2::from(BezierParameter2::Exact(value))
        } else {
            CurveParameter2::from_recursive_projective(
                BezierRecursiveProjectiveParameter2::from_data(
                    BezierRecursiveProjectiveParameterData2 {
                        projection: crate::storage::share(
                            BezierRecursiveParameterProjection2::default(),
                        )?,
                        authority: BezierRecursiveProjectiveParameterAuthority2::Polynomial {
                            authority: authority.clone(),
                            endpoint_signs: std::array::from_fn(|_| OnceLock::new()),
                        },
                        lower: root.lower,
                        upper: root.upper,
                        refinement_steps: 0,
                        identity: None,
                        line_branch: 0,
                        policy: policy.retained_object_policy(),
                    },
                )?,
            )
        });
    }
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::record(
        "hypercurve",
        "recursive-polynomial-roots",
        "local-bernstein",
    );
    Ok(classification_after_work(Classification::Decided(Some(
        retained,
    ))))
}

/// Isolates every root in an original-parameter domain over a retained
/// recursive quadratic field. Linear and quadratic roots remain projective
/// values when the direct formula applies. A certified unit crossing or local
/// finite-interval isolation can retain a polynomial root directly. Global
/// projection enumerates the remaining candidates for replay on the authored
/// recursive sheet. An identically zero polynomial has no discrete root list.
/// Reserve the output for all candidates before filtering. Refusal or
/// cancellation discards the list, including any roots already selected.
pub(super) fn recursive_projective_polynomial_parameters_with_crossing(
    field: &RecursiveQuadraticField,
    mut coefficients: Vec<RecursiveQuadraticValue>,
    strict_unit_crossing: Option<BezierRecursiveQuadraticUnitCrossing2>,
    domain: SelectedThirdAxisDomain2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<Vec<CurveParameter2>>> {
    decided!(
        crate::policy::classification_after_work(Classification::Decided(())),
        Ok
    );
    while coefficients
        .last()
        .is_some_and(RecursiveQuadraticValue::is_structurally_zero)
    {
        coefficients.pop();
    }
    let Some(first) = coefficients.first() else {
        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
    };
    if !field.same_field(&first.field())
        || coefficients
            .iter()
            .any(|coefficient| !field.same_field(&coefficient.field()))
    {
        return Err(CurveError::Topology(
            "a recursive polynomial crossed retained coefficient fields".into(),
        ));
    }
    if coefficients.len() == 1 {
        return Ok(match first.sign(policy)? {
            Classification::Decided(RealSign::Positive | RealSign::Negative) => {
                Classification::Decided(Vec::new())
            }
            Classification::Decided(RealSign::Zero) => {
                Classification::Uncertain(UncertaintyReason::Boundary)
            }
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        });
    }

    let unit_domain = matches!(domain, SelectedThirdAxisDomain2::Finite(range) if range == &CurveParameterRange2::unit());
    debug_assert!(strict_unit_crossing.is_none() || unit_domain);
    if unit_domain
        && decided!(
            recursive_quadratic_closed_unit_bernstein_sign(&coefficients),
            Ok
        )
        .is_some()
    {
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "recursive-polynomial-roots",
            "compact-witness-bernstein-no-root",
        );
        return Ok(Classification::Decided(Vec::new()));
    }

    if let Some(crossing) = strict_unit_crossing.as_ref()
        && crossing.leading_sign.is_none()
    {
        let authority = crate::storage::share(decided!(
            BezierRecursivePolynomialParameterAuthority2::new(field.clone(), coefficients,),
            Ok
        ))?;
        let parameter = BezierRecursiveProjectiveParameter2::from_data(
            BezierRecursiveProjectiveParameterData2 {
                projection: crate::storage::share(BezierRecursiveParameterProjection2::default())?,
                authority: BezierRecursiveProjectiveParameterAuthority2::Polynomial {
                    authority,
                    endpoint_signs: if crossing.lower == crossing.upper {
                        [RealSign::Zero; 2]
                    } else {
                        [crossing.start_sign, crossing.end_sign]
                    }
                    .map(OnceLock::from),
                },
                lower: crossing.lower.clone(),
                upper: crossing.upper.clone(),
                refinement_steps: 0,
                identity: None,
                line_branch: 0,
                policy: policy.retained_object_policy(),
            },
        )?;
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "recursive-polynomial-roots",
            "opposite-sign-bracket",
        );
        return Ok(crate::policy::classification_after_work(
            crate::storage::singleton(CurveParameter2::from_recursive_projective(parameter)),
        ));
    }

    if let Some(scalars) = recursive_quadratic_polynomial_projective_roots(
        field,
        &coefficients,
        strict_unit_crossing.as_ref(),
        policy,
    )? {
        let (skip, count, mut bounds) = match (strict_unit_crossing, scalars.as_slice()) {
            (Some(crossing), [_, _]) => {
                // For `a*t^2+b*t+c`, the sign strictly between the two
                // ordered roots is `-sign(a)`. If zero starts between the
                // roots, the upper root is the unique unit crossing;
                // otherwise the lower root is. The opposite endpoint sign
                // proves that selected root lies strictly before one.
                let between_sign = product_sign(
                    crossing
                        .leading_sign
                        .expect("direct quadratic roots retain a leading orientation"),
                    RealSign::Negative,
                );
                let selected = usize::from(crossing.start_sign == between_sign);
                (selected, 1, Some((crossing.lower, crossing.upper)))
            }
            _ => (0, scalars.len(), None),
        };
        let mut retained = decided!(crate::storage::workspace(count), Ok);
        for scalar in scalars.into_iter().skip(skip).take(count) {
            // Only the single selected crossing has an independent bracket.
            let certified_bounds = bounds.take();
            let has_certified_bounds = certified_bounds.is_some();
            let parameter = decided!(
                BezierRecursiveProjectiveParameter2::new_with_certified_bounds(
                    scalar,
                    certified_bounds,
                    policy,
                )?,
                Ok
            );
            if !has_certified_bounds {
                match domain.contains_parameter(
                    &CurveParameter2::from_recursive_projective(parameter.clone()),
                    policy,
                )? {
                    Classification::Decided(true) => {}
                    Classification::Decided(false) => continue,
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            let scalar = parameter
                .projective_scalar()
                .expect("a direct recursive polynomial root owns its scalar");
            // The linear/quadratic solver constructs roots in this exact
            // retained field after certifying its nonzero leading term and
            // discriminant. That construction is already the root proof.
            // Evaluating the equation again would discard the formula's
            // cancellation identity inside reconstructed scalar products.
            retained.push(scalar.exact_real_value().map_or_else(
                || CurveParameter2::from_recursive_projective(parameter),
                |value| CurveParameter2::from(BezierParameter2::Exact(value)),
            ));
        }
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "recursive-polynomial-roots",
            "direct-projective",
        );
        return Ok(crate::policy::decided_after_work(retained));
    }

    if let SelectedThirdAxisDomain2::Finite(range) = domain {
        let (_, bounds) = decided!(
            CurveParameterDomain2::new(range, None).finite_envelope(policy)?,
            Ok
        );
        if let Some(candidates) = decided!(
            recursive_quadratic_polynomial_local_parameters(field, &coefficients, bounds, policy)?,
            Ok
        ) {
            if unit_domain {
                return Ok(Classification::Decided(candidates));
            }
            let mut retained = decided!(crate::storage::workspace(candidates.len()), Ok);
            for candidate in candidates {
                match domain.contains_parameter(&candidate, policy)? {
                    Classification::Decided(true) => retained.push(candidate),
                    Classification::Decided(false) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            return Ok(crate::policy::decided_after_work(retained));
        }
    }

    if hypersolve::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    let (base, projection) = decided!(
        Classification::from(recursive_quadratic_polynomial_projection(&coefficients)),
        Ok
    );
    if !recursive_quadratic_bases_equivalent(&base, field.retained_base()) {
        return Err(CurveError::Topology(
            "a recursive polynomial projection changed its retained base".into(),
        ));
    }
    let candidates =
        match selected_dense_last_axis_parameters(&projection, base.sources(), domain, policy)? {
            Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(candidates)) => {
                candidates
            }
            Classification::Decided(
                BezierAlgebraicFiberProjection2::IdenticallyZero
                | BezierAlgebraicFiberProjection2::Degenerate,
            ) => return Ok(Classification::Uncertain(UncertaintyReason::Boundary)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
    let mut retained = decided!(crate::storage::workspace(candidates.len()), Ok);
    for candidate in candidates {
        let candidate = CurveParameter2::from(candidate);
        match recursive_projective_polynomial_sign_at_parameter(
            field,
            &coefficients,
            &candidate,
            policy,
        )? {
            Classification::Decided(RealSign::Zero) => retained.push(candidate),
            Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::record(
        "hypercurve",
        "recursive-polynomial-roots",
        "projected-replay",
    );
    Ok(crate::policy::decided_after_work(retained))
}

/// Isolate on the supplied chart, first looking for a certified single
/// crossing when the domain is the closed unit interval.
pub(super) fn recursive_projective_polynomial_parameters(
    field: &RecursiveQuadraticField,
    coefficients: Vec<RecursiveQuadraticValue>,
    domain: SelectedThirdAxisDomain2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<Vec<CurveParameter2>>> {
    let strict_unit_crossing = if matches!(domain, SelectedThirdAxisDomain2::Finite(range) if range == &CurveParameterRange2::unit())
    {
        decided!(
            recursive_quadratic_polynomial_strict_unit_crossing(field, &coefficients),
            Ok
        )
    } else {
        None
    };
    recursive_projective_polynomial_parameters_with_crossing(
        field,
        coefficients,
        strict_unit_crossing,
        domain,
        policy,
    )
}

/// Isolates every rational-curve parameter whose chosen coordinate equals one
/// retained recursive projective point coordinate. Collinear range clipping
/// uses the chord's certified monotone axis, so this single coordinate
/// equation is sufficient and avoids constructing independent Cartesian
/// images for a deep endpoint. A refused coordinate or weight lift
/// stops the projection before the optional candidate search.
pub(crate) fn recursive_projective_point_rational_axis_parameters(
    point: &CurvePoint2,
    source: &RationalBezier2,
    axis: Axis2,
    range: &CurveParameterRange2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Vec<CurveParameter2>>>> {
    if range == &CurveParameterRange2::unit()
        && let CurvePoint2(CurvePointData2::AnalyticParallel(point)) = point
        && let Some(parameters) =
            point.zero_distance_rational_source_parameters_for_axis(source, axis, policy)?
    {
        #[cfg(feature = "dispatch-trace")]
        if matches!(&parameters, Classification::Decided(_)) {
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-chord-collinear-endpoint",
                "zero-distance-rational-source",
            );
        }
        return Ok(parameters
            .map(|parameters| Some(parameters.into_iter().map(CurveParameter2::from).collect())));
    }
    let points = match recursive_projective_evidence_points(&[point], policy)? {
        Classification::Decided(Some(points)) => points,
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    };
    let [point]: [BezierRecursiveQuadraticProjectivePoint2; 1] = points
        .try_into()
        .expect("a recursive endpoint projection retains one authored point");
    let point = decided!(positive_recursive_projective_point(point)?, Ok);
    let field = point.denominator.field();
    let source = source.homogeneous_power_basis()?;
    let source_axis = match axis {
        Axis2::X => &source.x_numerator,
        Axis2::Y => &source.y_numerator,
    };
    let point_axis = match axis {
        Axis2::X => &point.x,
        Axis2::Y => &point.y,
    };
    let source_axis = decided!(
        recursive_quadratic_real_polynomial(&field, source_axis.iter().cloned()),
        Ok
    );
    let mut weight = decided!(
        recursive_quadratic_real_polynomial(&field, source.weight.iter().cloned()),
        Ok
    );
    let mut equation = decided!(
        Classification::from((|| {
            recursive_quadratic_polynomial_combine(
                &recursive_quadratic_polynomial_scale(&source_axis, &point.denominator)?,
                &recursive_quadratic_polynomial_scale(&weight, point_axis)?,
                true,
            )
        })()),
        Ok
    );
    while equation
        .last()
        .is_some_and(RecursiveQuadraticValue::is_structurally_zero)
    {
        equation.pop();
    }
    while weight
        .last()
        .is_some_and(RecursiveQuadraticValue::is_structurally_zero)
    {
        weight.pop();
    }
    let candidates = decided!(
        recursive_projective_polynomial_parameters(
            &field,
            equation,
            SelectedThirdAxisDomain2::Finite(range),
            policy,
        )?,
        Ok
    );
    let mut retained = Vec::with_capacity(candidates.len());
    for candidate in candidates {
        let weight_sign = policy.strict_predicate_pass(|| {
            recursive_projective_polynomial_sign_at_parameter(&field, &weight, &candidate, policy)
        })?;
        match weight_sign {
            Classification::Decided(RealSign::Positive | RealSign::Negative) => {
                retained.push(candidate)
            }
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::record(
        "hypercurve",
        "algebraic-chord-collinear-endpoint",
        "recursive-projective",
    );
    Ok(Classification::Decided(Some(retained)))
}

/// Require contact and center to belong to the declared field, then
/// orient their weights independently. A mismatched field is a topology
/// error. An undecided weight prevents publication of the pair.
pub(super) fn normalize_recursive_contact_frame(
    frame: BezierRecursiveQuadraticChordContactFrame2,
) -> CurveResult<Classification<BezierRecursiveQuadraticChordContactFrame2>> {
    if !frame.field.same_field(&frame.point.denominator.field())
        || !frame.field.same_field(&frame.center.denominator.field())
    {
        return Err(CurveError::Topology(
            "a recursive contact frame crossed retained coefficient fields".into(),
        ));
    }
    let point = decided!(positive_recursive_projective_point(frame.point)?, Ok);
    let center = decided!(positive_recursive_projective_point(frame.center)?, Ok);
    Ok(Classification::Decided(
        BezierRecursiveQuadraticChordContactFrame2 {
            field: frame.field,
            point,
            center,
        },
    ))
}

/// Transport a known denominator sign to a positive homogeneous chart.
/// Negating all three entries preserves the affine point. Zero weight or
/// an unrepresentable rescaling is reported as a topology error.
pub(super) fn orient_recursive_projective_point_positive(
    mut point: BezierRecursiveQuadraticProjectivePoint2,
    denominator_sign: RealSign,
) -> CurveResult<BezierRecursiveQuadraticProjectivePoint2> {
    match denominator_sign {
        RealSign::Positive => Ok(point),
        RealSign::Negative => {
            let negative = Real::from(-1_i8);
            point.x = point
                .x
                .scale(&negative)
                .map_err(crate::storage::proof_error)?;
            point.y = point
                .y
                .scale(&negative)
                .map_err(crate::storage::proof_error)?;
            point.denominator = point
                .denominator
                .scale(&negative)
                .map_err(crate::storage::proof_error)?;
            Ok(point)
        }
        RealSign::Zero => Err(CurveError::Topology(
            "a recursive projective point retained a zero denominator".into(),
        )),
    }
}

/// Orient a finite projective point whose denominator is already proved
/// nonzero. Use that certificate for sign refinement and propagate an
/// unresolved sign. A structural zero contradicts the input contract.
pub(super) fn positive_recursive_projective_point(
    point: BezierRecursiveQuadraticProjectivePoint2,
) -> CurveResult<Classification<BezierRecursiveQuadraticProjectivePoint2>> {
    if point.denominator.is_structurally_zero() {
        return Err(CurveError::Topology(
            "a recursive projective point retained a zero denominator".into(),
        ));
    }
    // Recursive projective constructors certify a nonzero homogeneous
    // denominator before publishing the point. Normalization needs only its
    // orientation, so exact interval separation is complete; constructing a
    // selected-root norm here would redundantly solve denominator equality.
    match point.denominator.sign_with_nonzero_certificate()? {
        Classification::Decided(sign) => {
            orient_recursive_projective_point_positive(point, sign).map(Classification::Decided)
        }
        Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
    }
}

/// Decide whether every coefficient in the third variable vanishes at the two retained
/// parameters. A nonzero coefficient suffices to disprove the identity. Each coefficient
/// first uses a strict box and may require algebraic sign replay.
pub(super) fn selected_trivariate_third_axis_is_identically_zero(
    polynomial: &TrivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<bool>> {
    if trivariate_coefficients_are_zero(polynomial, policy) {
        return Ok(Classification::Decided(true));
    }
    let (_, _, third_count) = polynomial.dimensions();
    for third in 0..third_count {
        let coefficient = BivariatePolynomial::new(
            polynomial
                .coefficients
                .iter()
                .map(|rows| {
                    rows.iter()
                        .map(|row| row.get(third).cloned().unwrap_or_else(Real::zero))
                        .collect()
                })
                .collect(),
        );
        let sign = if let Some(sign) = decided!(
            bivariate_parameter_pair_strict_sign_by_refinement(
                &coefficient,
                first_parameter,
                second_parameter,
                policy,
            )?,
            Ok
        ) {
            Classification::Decided(sign)
        } else {
            signed_bivariate_at_parameter_pair(
                &coefficient,
                first_parameter,
                second_parameter,
                policy,
            )?
        };
        match sign {
            Classification::Decided(RealSign::Zero) => {}
            Classification::Decided(RealSign::Positive | RealSign::Negative) => {
                return Ok(Classification::Decided(false));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    Ok(Classification::Decided(true))
}

/// Allowed values of the target parameter after fixing the selected source
/// coordinates. Both local isolation and projection use the same boundaries.
#[derive(Clone, Copy)]
pub(super) enum SelectedThirdAxisDomain2<'a> {
    /// Closed interval between the retained endpoints, in either traversal order.
    Finite(
        /// Traversal endpoints retain the scalar or geometric authority needed to order roots.
        &'a CurveParameterRange2,
    ),
    /// All finite real values of the target parameter.
    AffineLine,
    /// Open continuation from an endpoint up to the next excluded event.
    IncidentRay {
        /// Excluded parameter from which the continuation begins.
        anchor: &'a Real,
        /// Side of the anchor on which to search.
        direction: BezierParameterRayDirection2,
        /// First excluded parameter on that side, when the continuation is bounded.
        barrier: Option<&'a BezierParameter2>,
    },
}

impl SelectedThirdAxisDomain2<'_> {
    /// Decide membership against the selected endpoints. On a ray, compare
    /// against the anchor before testing the optional barrier.
    pub(super) fn contains_parameter(
        self,
        parameter: &CurveParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        match self {
            Self::Finite(range) => {
                CurveParameterDomain2::new(range, None).contains_finite_parameter(parameter, policy)
            }
            Self::AffineLine => Ok(Classification::Decided(true)),
            Self::IncidentRay {
                anchor,
                direction,
                barrier,
            } => {
                let wanted = match direction {
                    BezierParameterRayDirection2::Increasing => std::cmp::Ordering::Greater,
                    BezierParameterRayDirection2::Decreasing => std::cmp::Ordering::Less,
                };
                match parameter.cmp_by_refinement(&CurveParameter2::from(anchor.clone()), policy)? {
                    Classification::Decided(order) if order != wanted => {
                        return Ok(Classification::Decided(false));
                    }
                    Classification::Decided(_) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
                if let Some(barrier) = barrier {
                    return Ok(parameter
                        .cmp_by_refinement(&CurveParameter2::from(barrier.clone()), policy)?
                        .map(|order| order == wanted.reverse()));
                }
                Ok(Classification::Decided(true))
            }
        }
    }

    /// Decide whether the polynomial is nowhere zero on the selected domain.
    /// A single admitted root suffices to disprove nonvanishing.
    /// A refused coefficient copy or interrupted search leaves the
    /// decision open even when no root has yet been found.
    pub(super) fn polynomial_is_nonzero(
        self,
        coefficients: &[Real],
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        if let Self::Finite(range) = self {
            return polynomial_is_nonzero_on_parameter_range(coefficients, range, policy);
        }
        crate::policy::classify_result_with_work(|| {
            let row = decided!(crate::storage::copy(coefficients), Ok);
            let polynomial = match polynomial_from_coefficients(row, policy)? {
                Classification::Decided(Some(polynomial)) => polynomial,
                Classification::Decided(None) => return Ok(Classification::Decided(false)),
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            };
            Ok(self
                .isolate(&polynomial, policy)?
                .map(|roots| roots.is_empty()))
        })
    }

    /// Choose an interior scalar under strict predicates. Use zero for the
    /// whole line and a unit step from the anchor for an unbounded ray.
    pub(super) fn strict_sample(self, policy: &CurveContext) -> CurveResult<Classification<Real>> {
        policy.strict_predicate_pass(|| match self {
            Self::Finite(range) => range.strict_interior_scalar(policy),
            Self::AffineLine => Ok(Classification::Decided(Real::zero())),
            Self::IncidentRay {
                anchor,
                direction,
                barrier,
            } => {
                let anchor_parameter = BezierParameter2::Exact(anchor.clone());
                match (direction, barrier) {
                    (BezierParameterRayDirection2::Increasing, Some(barrier)) => {
                        anchor_parameter.strict_scalar_between_ordered(barrier, policy)
                    }
                    (BezierParameterRayDirection2::Decreasing, Some(barrier)) => {
                        barrier.strict_scalar_between_ordered(&anchor_parameter, policy)
                    }
                    (BezierParameterRayDirection2::Increasing, None) => {
                        Ok(Classification::Decided(anchor + Real::one()))
                    }
                    (BezierParameterRayDirection2::Decreasing, None) => {
                        Ok(Classification::Decided(anchor - Real::one()))
                    }
                }
            }
        })
    }

    /// Enumerate the selected roots. On the affine line, reverse the negative
    /// ray into increasing order and insert zero exactly once if it is a root.
    /// On an incident ray, retain roots strictly before its barrier.
    /// Refused growth at the origin or while joining the two rays
    /// discards the entire partial list.
    pub(super) fn isolate(
        self,
        polynomial: &BezierParameterPolynomial,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<BezierParameter2>>> {
        match self {
            Self::Finite(range) => {
                CurveParameterDomain2::new(range, None).finite_roots(polynomial, policy)
            }
            Self::AffineLine => {
                let zero = Real::zero();
                let mut decreasing = decided!(
                    polynomial.isolate_incident_ray_roots_with_policy(
                        &zero,
                        BezierParameterRayDirection2::Decreasing,
                        policy,
                    )?,
                    Ok
                );
                decreasing.reverse();
                match real_sign(&polynomial.evaluate(&zero), policy) {
                    Some(RealSign::Zero) => {
                        decided!(
                            crate::storage::push(
                                &mut decreasing,
                                BezierParameter2::Exact(zero.clone())
                            ),
                            Ok
                        );
                    }
                    Some(RealSign::Negative | RealSign::Positive) => {}
                    None => {
                        return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
                    }
                }
                let increasing = decided!(
                    polynomial.isolate_incident_ray_roots_with_policy(
                        &zero,
                        BezierParameterRayDirection2::Increasing,
                        policy,
                    )?,
                    Ok
                );
                decided!(crate::storage::append(&mut decreasing, increasing), Ok);
                Ok(crate::policy::decided_after_work(decreasing))
            }
            Self::IncidentRay {
                anchor,
                direction,
                barrier,
            } => {
                let parameters = decided!(
                    polynomial.isolate_incident_ray_roots_with_policy(anchor, direction, policy)?,
                    Ok
                );
                retain_parameters_before_incident_barrier(parameters, barrier, direction, policy)
            }
        }
    }
}

/// Sample the incident continuation when specified, otherwise the interior
/// of the finite parallel span, for an authored-sheet component test.
pub(super) fn strict_sample_for_parallel_domain(
    range: &CurveParameterRange2,
    incident: Option<&BezierParallelIncidentDomain2>,
    policy: &CurveContext,
) -> CurveResult<Classification<Real>> {
    if let Some(incident) = incident {
        return (SelectedThirdAxisDomain2::IncidentRay {
            anchor: incident.anchor(),
            direction: incident.direction(),
            barrier: incident.barrier(),
        })
        .strict_sample(policy);
    }
    SelectedThirdAxisDomain2::Finite(range).strict_sample(policy)
}

/// Eliminates two retained selected roots and isolates every candidate on the
/// requested third-axis domain. The projection is enumeration only; callers
/// must replay their unsquared authored predicate at each returned triple
/// before admitting topology.
pub(super) fn selected_trivariate_third_axis_parameters(
    polynomial: &TrivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    domain: SelectedThirdAxisDomain2<'_>,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
    selected_trivariate_third_axis_parameters_with_resultant_limit(
        polynomial,
        first_parameter,
        second_parameter,
        domain,
        MAX_PARALLEL_INTERSECTION_RESULTANT_DEGREE,
        policy,
    )
}

/// Enumerate candidates on the requested third-axis domain. Only an
/// unsupported bounded elimination permits the dense tensor continuation.
/// The degree limit controls the first strategy. Work refusal and undecided
/// coefficients retain their original classifications. Preserve a refused
/// grid when transferring the bounded problem to the dense solver.
pub(super) fn selected_trivariate_third_axis_parameters_with_resultant_limit(
    polynomial: &TrivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    domain: SelectedThirdAxisDomain2<'_>,
    max_resultant_degree: usize,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
    let bounded = selected_trivariate_third_axis_parameters_bounded(
        polynomial,
        first_parameter,
        second_parameter,
        domain,
        max_resultant_degree,
        policy,
    )?;
    if !matches!(
        bounded,
        Classification::Uncertain(UncertaintyReason::Unsupported)
    ) {
        return Ok(bounded);
    }
    #[cfg(feature = "dispatch-trace")]
    hyperreal::dispatch_trace::record(
        "hypercurve",
        "selected-trivariate-projection",
        "rank-independent-tensor-fallback",
    );
    let polynomial = match polynomial.to_dense_polynomial() {
        Ok(grid) => grid,
        Err(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let sources = selected_parameter_representations([first_parameter, second_parameter])?;
    selected_dense_last_axis_parameters(&polynomial, &sources, domain, policy)
}

/// Reduce the first two axes modulo their defining polynomials before
/// eliminating them. Use direct substitutions where available and apply
/// the requested degree ceiling to general resultant construction. When
/// the eliminant vanishes, test the selected fiber itself to distinguish
/// a whole component from conjugate degeneracy. Isolated candidates still
/// require replay in the original equation.
/// A refused linear slice precludes a general projection retry.
/// Refused equation or tensor copies, failed selected-axis reductions
/// and refused slice or resultant storage stop before the dense continuation.
/// Refused square-free storage stops independent-axis isolation.
pub(super) fn selected_trivariate_third_axis_parameters_bounded(
    polynomial: &TrivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    domain: SelectedThirdAxisDomain2<'_>,
    max_resultant_degree: usize,
    policy: &CurveContext,
) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
    use hypersolve::radical_expression::ExactPolynomialRing;
    let defining = |parameter: &BezierParameter2| match parameter {
        BezierParameter2::Exact(value) => crate::storage::copy(&[-value.clone(), Real::one()]),
        BezierParameter2::Algebraic(root) => crate::storage::copy(root.polynomial().coefficients()),
    };
    // Resultants only need the quotient-ring representative at the two
    // already selected roots.  Reducing those axes before interpolation can
    // turn a high-degree squared geometric projection into a small tensor,
    // especially for the ubiquitous rational-line case.
    let first_defining = decided!(defining(first_parameter), Ok);
    let second_defining_coefficients = decided!(defining(second_parameter), Ok);
    let Some(mut reduced) = polynomial.checked_copy() else {
        return Ok(Classification::Uncertain(
            UncertaintyReason::StorageUnavailable,
        ));
    };
    for (axis, coefficients) in [
        (0_usize, first_defining.as_slice()),
        (1_usize, second_defining_coefficients.as_slice()),
    ] {
        let dimensions = reduced.dimensions();
        let count = [dimensions.0, dimensions.1, dimensions.2][axis];
        let degree = coefficients.len().saturating_sub(1);
        if count > degree {
            reduced = match trivariate_reduce_axis_mod_defining(reduced, axis, coefficients) {
                Ok(next) => next,
                Err(reason) => return Ok(Classification::Uncertain(reason)),
            };
        }
    }
    let polynomial = &reduced;
    let first_axis_is_independent = polynomial.dimensions().0 == 1;
    let config = CurveIntersectionResultantConfig {
        min_precision: hypersolve::PredicatePolicy::MAX_REFINEMENT_PRECISION,
        max_resultant_degree,
    };
    // Quotient reduction commonly leaves the first selected axis linear.  Its
    // constrained resultant has a direct homogeneous evaluation
    // `B^n Q(-A/B)`, which is exact even when the generic interpolation grid
    // meets a vanishing leading coefficient.  It also builds a substantially
    // smaller Real DAG than interpolating a Sylvester determinant.
    let direct_first_projection = if first_axis_is_independent {
        // The selected root remains valid evidence, but this relation no
        // longer depends on its axis. Eliminating it would only raise the
        // surviving polynomial to the constraint degree.
        let plane = &polynomial.coefficients[0];
        Some(decided!(
            crate::storage::bivariate_rows(plane.iter().map(Vec::as_slice)),
            Ok
        ))
    } else {
        match decided!(
            polynomial_proof(trivariate_linear_axis_coefficients(polynomial, 0)),
            Ok
        ) {
            Some((constant, linear, [1, 2])) => {
                match bivariate_linear_root_resultant(&constant, &linear, &first_defining) {
                    Ok(projection) => projection,
                    Err(error) => return Ok(Classification::Uncertain(error.reason())),
                }
            }
            _ => None,
        }
    };
    let first_projection = if let Some(projection) = direct_first_projection {
        projection
    } else {
        let report = resultant_trivariate_polynomial_univariate_constraint(
            polynomial,
            &first_defining,
            TrivariatePolynomialAxis::First,
            config,
        );
        match report.status {
            TrivariateConstraintResultantStatus::StorageUnavailable => {
                return Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable,
                ));
            }
            TrivariateConstraintResultantStatus::BudgetExhausted => {
                return Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted,
                ));
            }
            TrivariateConstraintResultantStatus::Constructed => report
                .resultant
                .expect("a constructed constrained resultant retains its polynomial"),
            TrivariateConstraintResultantStatus::UndecidedCoefficient => {
                return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
            }
            TrivariateConstraintResultantStatus::EmptyPolynomial
            | TrivariateConstraintResultantStatus::InvalidConstraint
            | TrivariateConstraintResultantStatus::DegreeBoundExceeded
            | TrivariateConstraintResultantStatus::ResultantError
            | TrivariateConstraintResultantStatus::InterpolationDivisionFailed => {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            }
        }
    };
    let direct_second_projection = match bivariate_quadratic_constraint_resultant(
        &first_projection,
        &second_defining_coefficients,
    ) {
        Ok(projection) => projection,
        Err(error) => return Ok(Classification::Uncertain(error.reason())),
    };
    let coefficients = if let Some(coefficients) = direct_second_projection {
        coefficients
    } else {
        let second_defining = decided!(
            crate::storage::first_variable(&second_defining_coefficients),
            Ok
        );
        let projection = resultant_bivariate_polynomial_system(
            &first_projection,
            &second_defining,
            CurveResultantParameter::Second,
            config,
        );
        match projection.status {
            CurveIntersectionResultantStatus::Constructed => projection.resultant_coefficients,
            CurveIntersectionResultantStatus::StorageUnavailable => {
                return Ok(Classification::Uncertain(
                    UncertaintyReason::StorageUnavailable,
                ));
            }
            CurveIntersectionResultantStatus::BudgetExhausted => {
                return Ok(Classification::Uncertain(
                    UncertaintyReason::BudgetExhausted,
                ));
            }
            CurveIntersectionResultantStatus::UndecidedCoefficient => {
                return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
            }
            CurveIntersectionResultantStatus::EmptyCoordinatePolynomial
            | CurveIntersectionResultantStatus::DegreeBoundExceeded
            | CurveIntersectionResultantStatus::ResultantError
            | CurveIntersectionResultantStatus::InterpolationDivisionFailed
            | CurveIntersectionResultantStatus::InvalidHomogeneousWeight => {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            }
        }
    };
    match polynomial_coefficients_are_identically_zero(&coefficients, policy) {
        Classification::Decided(true) => {
            return Ok(
                match selected_trivariate_third_axis_is_identically_zero(
                    polynomial,
                    first_parameter,
                    second_parameter,
                    policy,
                )? {
                    Classification::Decided(true) => {
                        Classification::Decided(BezierAlgebraicFiberProjection2::IdenticallyZero)
                    }
                    Classification::Decided(false) => {
                        Classification::Decided(BezierAlgebraicFiberProjection2::Degenerate)
                    }
                    Classification::Uncertain(reason) => Classification::Uncertain(reason),
                },
            );
        }
        Classification::Decided(false) => {}
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    }
    // Once the first selected axis is absent, this eliminant is only a local
    // candidate carrier. Repeated radical-norm factors add no roots; exact
    // authored-sheet replay below still owns admission. Preserve the existing
    // global schedule for genuinely two-field projections.
    let coefficients = if first_axis_is_independent {
        let (coefficients, _) = decided!(isolation_equation(coefficients), Ok);
        // Resultant interpolation can retain a large arithmetic DAG even when
        // a coefficient has a bounded exact rational normal form. Collapse
        // only those proven rationals before local fiber isolation; all other
        // exact scalar fields remain untouched.
        coefficients
            .into_iter()
            .map(|coefficient| {
                coefficient
                    .exact_rational_normal_form()
                    .map(Real::new)
                    .unwrap_or(coefficient)
            })
            .collect::<Vec<_>>()
    } else {
        coefficients
    };
    let polynomial = decided!(
        BezierParameterPolynomial::try_new_power_basis_with_policy(coefficients, policy)?,
        Ok
    );
    if matches!(domain, SelectedThirdAxisDomain2::Finite(range) if range == &CurveParameterRange2::unit())
        && first_axis_is_independent
        && polynomial.degree() > MAX_DIRECT_SELECTED_PAIR_NORM_ISOLATION_DEGREE
        && let BezierParameter2::Algebraic(second_parameter) = second_parameter
    {
        let selected = algebraic_selected_parameters_from_norm(
            &first_projection,
            &parameter_representation(second_parameter, policy)?,
            polynomial,
            &CurveParameterRange2::unit(),
            policy,
        )?;
        return Ok(selected.map(|projection| match projection {
            ResultantParameterProjection::Empty => {
                BezierAlgebraicFiberProjection2::Parameters(Vec::new())
            }
            ResultantParameterProjection::Parameters(parameters)
            | ResultantParameterProjection::SelectedParameters(parameters) => {
                BezierAlgebraicFiberProjection2::Parameters(parameters)
            }
            ResultantParameterProjection::Degenerate => BezierAlgebraicFiberProjection2::Degenerate,
        }));
    }
    domain
        .isolate(&polynomial, policy)
        .map(|isolated| isolated.map(BezierAlgebraicFiberProjection2::Parameters))
}

/// Try a strict sign on successively refined boxes of three selected
/// parameters. Multi-affine terms use the corners. Higher powers use
/// Bernstein controls after restriction to each box. The schedule
/// stops at the last depth at most `maximum_steps`, capped at 512.
///
/// A decided `None` leaves the correlated sign proof available.
/// Interrupted or undecided refinement propagates its classification
/// before another axis or fallback can run. Restriction and control
/// storage can also return a native error.
pub(super) fn trivariate_parameter_triple_bounded_box_sign(
    polynomial: &TrivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    third_parameter: &BezierParameter2,
    maximum_steps: usize,
) -> CurveResult<Classification<Option<RealSign>>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    let strict = &CurveContext::STRICT;
    let mut first_refinement = BezierParameterRefinement2::new(first_parameter, strict);
    let mut second_refinement = BezierParameterRefinement2::new(second_parameter, strict);
    let mut third_refinement = BezierParameterRefinement2::new(third_parameter, strict);
    let dimensions = polynomial.dimensions();
    let is_multi_affine = dimensions.0 <= 2 && dimensions.1 <= 2 && dimensions.2 <= 2;
    for target_steps in [0, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
        if target_steps > maximum_steps {
            break;
        }
        let first = decided!(first_refinement.refine_to(target_steps)?, Ok);
        let second = decided!(second_refinement.refine_to(target_steps)?, Ok);
        let third = decided!(third_refinement.refine_to(target_steps)?, Ok);
        let sign = if is_multi_affine {
            trivariate_multi_affine_parameter_box_strict_sign(
                polynomial, first, second, third, strict,
            )
        } else {
            trivariate_unit_cube_strict_bernstein_sign(
                trivariate_restrict_to_parameter_box(polynomial, first, second, third)?,
                strict,
            )?
        };
        if sign.is_some() {
            return Ok(crate::policy::decided_after_work(sign));
        }
    }
    Ok(crate::policy::decided_after_work(None))
}

/// Enumerates one exact third-axis norm projection and retains only roots
/// accepted by the caller's authored-sheet replay.  This is shared by the
/// one- and two-radical selected-pair kernels so candidate correlation,
/// transverse box certification, and even-root subresultants have one owner.
pub(super) fn selected_projected_trivariate_third_axis_parameters(
    projection: &TrivariatePolynomial,
    first_parameter: &BezierParameter2,
    second_parameter: &BezierParameter2,
    domain: SelectedThirdAxisDomain2<'_>,
    policy: &CurveContext,
    mut replay: impl FnMut(&BezierParameter2, bool) -> CurveResult<Classification<RealSign>>,
) -> CurveResult<Classification<BezierAlgebraicFiberProjection2>> {
    let candidates = match selected_trivariate_third_axis_parameters(
        projection,
        first_parameter,
        second_parameter,
        domain,
        policy,
    )? {
        Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(candidates)) => {
            candidates
        }
        Classification::Decided(BezierAlgebraicFiberProjection2::IdenticallyZero) => {
            return Ok(Classification::Decided(
                BezierAlgebraicFiberProjection2::IdenticallyZero,
            ));
        }
        Classification::Decided(BezierAlgebraicFiberProjection2::Degenerate) => {
            return Ok(Classification::Decided(
                BezierAlgebraicFiberProjection2::Degenerate,
            ));
        }
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    };
    let mut retained = Vec::with_capacity(candidates.len());
    for candidate in candidates {
        let has_box_root = projected_selected_trivariate_candidate_has_box_root(
            projection,
            first_parameter,
            second_parameter,
            &candidate,
            8,
        )?;
        if !has_box_root
            && decided!(
                trivariate_parameter_triple_bounded_box_sign(
                    projection,
                    first_parameter,
                    second_parameter,
                    &candidate,
                    64,
                )?,
                Ok
            )
            .is_some()
        {
            continue;
        }
        let projected_root_certified = if has_box_root {
            true
        } else {
            match projected_selected_trivariate_candidate_has_subresultant_root(
                projection,
                first_parameter,
                second_parameter,
                &candidate,
                policy,
            )? {
                Classification::Decided(true) => true,
                Classification::Decided(false) => continue,
                Classification::Uncertain(_) => false,
            }
        };
        match replay(&candidate, projected_root_certified)? {
            Classification::Decided(RealSign::Zero) => retained.push(candidate),
            Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
    }
    Ok(Classification::Decided(
        BezierAlgebraicFiberProjection2::Parameters(retained),
    ))
}
