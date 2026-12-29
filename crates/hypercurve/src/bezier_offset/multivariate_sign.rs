//! Exact sign, content, substitution and factorization helpers for
//! bivariate, trivariate and quadrivariate parameter polynomials.

use super::*;
use hypersolve::PolynomialProofError;

/// Test whether every stored coefficient signs as zero under the supplied policy.
/// An empty tensor passes. An undecided coefficient prevents a zero result.
#[inline]
pub(super) fn trivariate_coefficients_are_zero(
    polynomial: &TrivariatePolynomial,
    policy: &CurveContext,
) -> bool {
    for rows in &polynomial.coefficients {
        for row in rows {
            for coefficient in row {
                if real_sign(coefficient, policy) != Some(RealSign::Zero) {
                    return false;
                }
            }
        }
    }
    true
}

/// Returns the quotient-ring representative at two retained selected roots.
/// This is exact for every value of the untouched third axis and is therefore
/// suitable for maps that must later evaluate many target parameters.
pub(super) fn trivariate_reduce_parameter_pair_relations(
    polynomial: &TrivariatePolynomial,
    first: &BezierParameter2,
    second: &BezierParameter2,
) -> Option<TrivariatePolynomial> {
    let parameters = [first, second];
    let dimensions = polynomial.dimensions();
    let counts = [dimensions.0, dimensions.1];
    let degrees = parameters.map(|parameter| match parameter {
        BezierParameter2::Exact(_) => 1,
        BezierParameter2::Algebraic(parameter) => parameter.polynomial().degree(),
    });
    let reduce_axes: [bool; 2] = std::array::from_fn(|axis| counts[axis] > degrees[axis]);
    if !reduce_axes.into_iter().any(std::convert::identity) {
        return None;
    }
    let mut reduced = polynomial.clone();
    for (axis, parameter) in parameters.into_iter().enumerate() {
        if !reduce_axes[axis] {
            continue;
        }
        match parameter {
            BezierParameter2::Exact(parameter) => {
                let defining = [-parameter.clone(), Real::one()];
                reduced = trivariate_reduce_axis_mod_defining(reduced, axis, &defining)?;
            }
            BezierParameter2::Algebraic(parameter) => {
                reduced = trivariate_reduce_axis_mod_defining(
                    reduced,
                    axis,
                    parameter.polynomial().coefficients(),
                )?;
            }
        }
    }
    Some(reduced)
}

/// Returns a smaller tensor only when at least one selected-root relation
/// removes powers. Sequential reductions commute at the selected root tuple.
pub(super) fn trivariate_reduce_selected_root_relations(
    polynomial: &TrivariatePolynomial,
    first: &BezierParameter2,
    second: &BezierParameter2,
    third: &BezierParameter2,
) -> Option<TrivariatePolynomial> {
    let parameters = [first, second, third];
    let dimensions = polynomial.dimensions();
    let counts = [dimensions.0, dimensions.1, dimensions.2];
    let degrees = parameters.map(|parameter| match parameter {
        BezierParameter2::Exact(_) => 1,
        BezierParameter2::Algebraic(parameter) => parameter.polynomial().degree(),
    });
    let reduce_axes: [bool; 3] = std::array::from_fn(|axis| counts[axis] > degrees[axis]);
    if !reduce_axes.into_iter().any(std::convert::identity) {
        return None;
    }
    let mut reduced = polynomial.clone();
    for (axis, parameter) in parameters.into_iter().enumerate() {
        if !reduce_axes[axis] {
            continue;
        }
        match parameter {
            BezierParameter2::Exact(parameter) => {
                let defining = [-parameter.clone(), Real::one()];
                reduced = trivariate_reduce_axis_mod_defining(reduced, axis, &defining)?;
            }
            BezierParameter2::Algebraic(parameter) => {
                reduced = trivariate_reduce_axis_mod_defining(
                    reduced,
                    axis,
                    parameter.polynomial().coefficients(),
                )?;
            }
        }
    }
    Some(reduced)
}

/// Removes separable univariate tensor content and returns its selected sign.
/// An inconclusive factor sign leaves the multiplier unknown. A proved zero
/// factor suffices immediately. No outer result means no content was removed
/// or the division could not be proved. Borrow the original until a
/// quotient is needed. A refused row or sign budget discards every
/// intermediate quotient and precludes fallback on the original tensor.
pub(super) fn trivariate_strip_axis_contents<'a>(
    polynomial: &'a TrivariatePolynomial,
    first: &BezierParameter2,
    second: &BezierParameter2,
    third: &BezierParameter2,
) -> CurveResult<Option<(std::borrow::Cow<'a, TrivariatePolynomial>, Option<RealSign>)>> {
    let parameters = [first, second, third];
    let mut reduced = std::borrow::Cow::Borrowed(polynomial);
    let mut factor_sign = Some(RealSign::Positive);
    let mut changed = false;
    for (axis, parameter) in parameters.into_iter().enumerate() {
        let Some(content) = trivariate_axis_content(&reduced, axis)? else {
            continue;
        };
        changed = true;
        match signed_coefficients_at_parameter(&content, parameter, &CurveContext::STRICT)? {
            Classification::Decided(RealSign::Zero) => {
                return Ok(Some((reduced, Some(RealSign::Zero))));
            }
            Classification::Decided(sign) => {
                factor_sign = factor_sign.map(|accumulator| product_sign(accumulator, sign));
            }
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Err(CurveError::UncertainFiniteCurveProjection { reason });
            }
            Classification::Uncertain(_) => factor_sign = None,
        }
        let Some(quotient) = trivariate_divide_axis_content(&reduced, axis, &content)? else {
            return Ok(None);
        };
        reduced = std::borrow::Cow::Owned(quotient);
    }
    Ok(changed.then_some((reduced, factor_sign)))
}

/// Borrow the represented scalar twice for a point parameter, or the endpoints
/// of the current isolating interval for an algebraic selector.
pub(super) fn parameter_bounds(parameter: &BezierParameter2) -> (&Real, &Real) {
    match parameter {
        BezierParameter2::Exact(parameter) => (parameter, parameter),
        BezierParameter2::Algebraic(parameter) => {
            (parameter.interval().start(), parameter.interval().end())
        }
    }
}

/// Returns `(scale, offset)` only after exact evidence proves
/// `second = scale * first + offset`.
/// Two scalars give a translation directly. Two isolated roots require
/// strict replay, first for translation and then for a general affine map.
/// Mixed inputs and unproved candidates yield `None`. Refused equation
/// or proof storage and interrupted solver work stop before fallback.
pub(super) fn exact_parameter_affine_relation(
    first: &BezierParameter2,
    second: &BezierParameter2,
) -> CurveResult<Option<(Real, Real)>> {
    Ok(match (first, second) {
        (BezierParameter2::Exact(first), BezierParameter2::Exact(second)) => {
            Some((Real::one(), second - first))
        }
        (BezierParameter2::Algebraic(first), BezierParameter2::Algebraic(second)) => {
            let first = parameter_representation(first, &CurveContext::STRICT)?;
            let second = parameter_representation(second, &CurveContext::STRICT)?;
            if let Some(difference) = hypersolve::translated_algebraic_root_difference(
                &first,
                &second,
                hypersolve::PredicatePolicy::STRICT,
            )
            .map_err(crate::storage::proof_error)?
            {
                return Ok(Some((Real::one(), -difference)));
            }
            hypersolve::algebraic_root_affine_relation(&first, &second)
                .map_err(crate::storage::proof_error)?
                .map(|relation| (relation.scale, relation.offset))
        }
        (BezierParameter2::Exact(_), BezierParameter2::Algebraic(_))
        | (BezierParameter2::Algebraic(_), BezierParameter2::Exact(_)) => None,
    })
}

/// Proves `result = left op right` for the three selected parameter values.
///
/// Hypersolve constructs the arithmetic image as an exact represented root;
/// the separate difference comparison then proves that the image is the
/// selected result root rather than a foreign conjugate.
/// An unproved relation declines this substitution. Refused storage,
/// denied work or observed cancellation in either proof stops the search.
pub(super) fn exact_parameter_binary_relation(
    left: &BezierParameter2,
    right: &BezierParameter2,
    result: &BezierParameter2,
    operation: hypersolve::AlgebraicRootArithmeticOp,
) -> CurveResult<bool> {
    let left = bezier_parameter_root_representation(left)?;
    let right = bezier_parameter_root_representation(right)?;
    let result = bezier_parameter_root_representation(result)?;
    let arithmetic = hypersolve::arithmetic_algebraic_root_representations(
        &left,
        Some(&right),
        operation,
        hypersolve::PredicatePolicy::STRICT,
    );
    match arithmetic.status {
        hypersolve::AlgebraicRootArithmeticStatus::StorageUnavailable => {
            return Err(CurveError::StorageUnavailable);
        }
        hypersolve::AlgebraicRootArithmeticStatus::BudgetExhausted => {
            return Err(CurveError::UncertainFiniteCurveProjection {
                reason: UncertaintyReason::BudgetExhausted,
            });
        }
        _ if !crate::bezier_algebraic_image::algebraic_arithmetic_succeeded(&arithmetic.status) => {
            return Ok(false);
        }
        _ => {}
    }
    let candidate = if let Some(root) = arithmetic.result_representation {
        root
    } else if let Some(point) = arithmetic.exact_result {
        AlgebraicRootRepresentation::from_exact_value(&point)?
    } else {
        return Ok(false);
    };
    let comparison = hypersolve::compare_algebraic_root_representations_by_difference(
        &candidate,
        &result,
        hypersolve::AlgebraicRootRefinementComparisonConfig {
            policy: hypersolve::PredicatePolicy::STRICT,
            ..hypersolve::AlgebraicRootRefinementComparisonConfig::default()
        },
    )
    .comparison;
    use hypersolve::AlgebraicRootComparisonStatus as Status;
    match comparison.status {
        Status::StorageUnavailable => Err(CurveError::StorageUnavailable),
        Status::BudgetExhausted => Err(crate::storage::proof_error(
            UncertaintyReason::BudgetExhausted,
        )),
        Status::Compared | Status::SameRepresentation => {
            Ok(comparison.ordering == Some(std::cmp::Ordering::Equal))
        }
        Status::InvalidEvidence | Status::Undecided | Status::OverlappingIntervals => Ok(false),
    }
}

/// Arithmetic to replay when substituting one selected parameter in terms of two
/// others. Copying the tag selects the same operation and carries no root evidence.
#[derive(Clone, Copy)]
pub(super) enum TrivariateParameterBinaryRelation2 {
    /// The result parameter equals the sum of the two retained parameters.
    Sum,
    /// The result parameter equals their product.
    Product,
}

impl TrivariateParameterBinaryRelation2 {
    /// Select the Hypersolve arithmetic image used to establish this relation.
    const fn operation(self) -> hypersolve::AlgebraicRootArithmeticOp {
        match self {
            Self::Sum => hypersolve::AlgebraicRootArithmeticOp::Add,
            Self::Product => hypersolve::AlgebraicRootArithmeticOp::Multiply,
        }
    }
}

/// Exact interval rejection keeps unrelated root triples out of resultant
/// construction. Endpoint products bound the image when
/// both operand intervals are proved nonnegative. Otherwise retain the candidate.
pub(super) fn parameter_binary_relation_may_overlap(
    left: &BezierParameter2,
    right: &BezierParameter2,
    result: &BezierParameter2,
    relation: TrivariateParameterBinaryRelation2,
) -> bool {
    let (left_lower, left_upper) = parameter_bounds(left);
    let (right_lower, right_upper) = parameter_bounds(right);
    let (result_lower, result_upper) = parameter_bounds(result);
    if matches!(relation, TrivariateParameterBinaryRelation2::Product)
        && [left_lower, left_upper, right_lower, right_upper]
            .into_iter()
            .any(|bound| {
                matches!(
                    compare_reals(bound, &Real::zero(), &CurveContext::STRICT),
                    Some(std::cmp::Ordering::Less) | None
                )
            })
    {
        return true;
    }
    let (image_lower, image_upper) = match relation {
        TrivariateParameterBinaryRelation2::Sum => {
            (left_lower + right_lower, left_upper + right_upper)
        }
        TrivariateParameterBinaryRelation2::Product => {
            (left_lower * right_lower, left_upper * right_upper)
        }
    };
    compare_reals(&image_upper, result_lower, &CurveContext::STRICT)
        != Some(std::cmp::Ordering::Less)
        && compare_reals(result_upper, &image_lower, &CurveContext::STRICT)
            != Some(std::cmp::Ordering::Less)
}

/// Try each choice of result axis, first for addition and then for multiplication.
/// Substitute only after proving the arithmetic image equals that selected root.
/// Return the first decided bivariate sign, or no witness.
pub(super) fn trivariate_binary_related_parameter_sign(
    polynomial: &TrivariatePolynomial,
    first: &BezierParameter2,
    second: &BezierParameter2,
    third: &BezierParameter2,
) -> CurveResult<Option<RealSign>> {
    let parameters = [first, second, third];
    let dimensions = polynomial.dimensions();
    let counts = [dimensions.0, dimensions.1, dimensions.2];
    let root_degree = |axis: usize| match parameters[axis] {
        BezierParameter2::Exact(_) => 1,
        BezierParameter2::Algebraic(parameter) => parameter.polynomial().degree(),
    };
    let mut candidates = [(0, 1, 2), (0, 2, 1), (1, 2, 0)];
    candidates.sort_by_key(|(left, right, product)| {
        (
            root_degree(*left).saturating_mul(root_degree(*right)),
            counts[*left]
                .saturating_add(counts[*product])
                .saturating_mul(counts[*right].saturating_add(counts[*product])),
        )
    });
    for (left_axis, right_axis, result_axis) in candidates {
        for relation in [
            TrivariateParameterBinaryRelation2::Sum,
            TrivariateParameterBinaryRelation2::Product,
        ] {
            if !parameter_binary_relation_may_overlap(
                parameters[left_axis],
                parameters[right_axis],
                parameters[result_axis],
                relation,
            ) || !exact_parameter_binary_relation(
                parameters[left_axis],
                parameters[right_axis],
                parameters[result_axis],
                relation.operation(),
            )? {
                continue;
            }
            let reduced = match relation {
                TrivariateParameterBinaryRelation2::Sum => {
                    trivariate_substitute_sum_axis(polynomial, left_axis, right_axis, result_axis)
                }
                TrivariateParameterBinaryRelation2::Product => trivariate_substitute_product_axis(
                    polynomial,
                    left_axis,
                    right_axis,
                    result_axis,
                ),
            };
            let Some(reduced) = reduced else {
                continue;
            };
            if let Classification::Decided(sign) = signed_bivariate_at_parameter_pair_exact_first(
                &reduced,
                parameters[left_axis],
                parameters[right_axis],
            )? {
                return Ok(Some(sign));
            }
        }
    }
    Ok(None)
}

/// Substitute a proved affine relation between a pair of axes and evaluate the
/// remaining bivariate polynomial at its two selectors under the caller’s policy.
/// Return no sign if every attempted relation or evaluation is inconclusive.
/// A refused affine power or result grid stops before the next relation.
pub(super) fn trivariate_affinely_related_parameter_sign(
    polynomial: &TrivariatePolynomial,
    first: &BezierParameter2,
    second: &BezierParameter2,
    third: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Option<RealSign>> {
    let parameters = [first, second, third];
    for (retained_axis, substituted_axis) in [(0, 1), (0, 2), (1, 2)] {
        let Some((scale, offset)) = exact_parameter_affine_relation(
            parameters[retained_axis],
            parameters[substituted_axis],
        )?
        else {
            continue;
        };
        let remaining_axis = 3 - retained_axis - substituted_axis;
        let Some(reduced) = trivariate_substitute_affine_axis(
            polynomial,
            retained_axis,
            substituted_axis,
            &scale,
            &offset,
        )
        .map_err(|_| CurveError::StorageUnavailable)?
        else {
            continue;
        };
        if let Classification::Decided(sign) = signed_bivariate_at_parameter_pair(
            &reduced,
            parameters[retained_axis],
            parameters[remaining_axis],
            policy,
        )? {
            return Ok(Some(sign));
        }
    }
    Ok(None)
}

/// Splits a cubic tensor axis when the cubic has a repeated linear factor over
/// the exact bivariate fraction field.
///
/// For `a*x^3+b*x^2+c*x+d`, a non-triple repeated root is
/// `(9*a*d-b*c)/(2*(b^2-3*a*c))`; a triple root is `-b/(3*a)`.
/// These expressions only propose polynomial coefficient pairs. Common
/// bivariate content is removed when necessary, and exact division of the full
/// tensor is the final authority, so neither a vanishing invariant nor a
/// rational-function candidate can create a false factor. The same factor
/// must divide the first quotient. A refused grid or result row stops
/// both the proof and the caller's search for alternative splits.
#[cold]
#[inline(never)]
pub(super) fn trivariate_repeated_cubic_axis_factorizations(
    polynomial: &TrivariatePolynomial,
    axis: usize,
) -> Result<Option<Vec<(TrivariatePolynomial, TrivariatePolynomial)>>, PolynomialProofError> {
    if let Some(exceeded) = hypersolve::work_budget::exhaustion() {
        return Err(PolynomialProofError::BudgetExceeded(exceeded));
    }
    let Some((raw, remaining)) = trivariate_repeated_cubic_factor_coefficients(polynomial, axis)?
    else {
        return Ok(None);
    };
    let Some((factor_coefficients, quotient)) = trivariate_normalize_and_divide_linear_axis_factor(
        polynomial,
        axis,
        raw,
        PARALLEL_FACTOR_RESULTANT_CONFIG,
    )?
    else {
        return Ok(None);
    };
    if trivariate_divide_linear_axis_factor(&quotient, axis, &factor_coefficients)?.is_none() {
        return Ok(None);
    }
    let Some(factor) =
        trivariate_from_axis_bivariate_coefficients(&factor_coefficients, axis, remaining)?
    else {
        return Ok(None);
    };
    let mut result = Vec::new();
    result.try_reserve_exact(1)?;
    result.push((factor, quotient));
    Ok(Some(result))
}

/// Propose constant and linear coefficients of a repeated factor along a cubic
/// axis. Reject a nonzero derivative remainder or an inconsistent triple-root
/// invariant. A refused grid is an error. The caller must still divide the
/// original tensor and its quotient.
fn trivariate_repeated_cubic_factor_coefficients(
    polynomial: &TrivariatePolynomial,
    axis: usize,
) -> Result<Option<([BivariatePolynomial; 2], [usize; 2])>, PolynomialProofError> {
    let Some((coefficients, remaining)) = trivariate_axis_bivariate_coefficients(polynomial, axis)?
    else {
        return Ok(None);
    };
    let Ok([constant, linear, quadratic, cubic]): Result<[_; 4], _> = coefficients.try_into()
    else {
        return Ok(None);
    };
    if !matches!(bivariate_exact_nonzero_metadata(&cubic), Some(Some(_)))
        || cubic_specialization_rejects_repeated_factor([&constant, &linear, &quadratic, &cubic])
    {
        return Ok(None);
    }

    let product = |first: &BivariatePolynomial, second: &BivariatePolynomial| {
        try_bivariate_multiply(first, second).ok_or(PolynomialProofError::StorageUnavailable)
    };
    let quadratic_square = product(&quadratic, &quadratic)?;
    let cubic_linear = product(&cubic, &linear)?;
    let Classification::Decided(copy) = crate::storage::copy_bivariate(&cubic_linear) else {
        return Err(PolynomialProofError::StorageUnavailable);
    };
    let delta_zero = quadratic_square.difference(&bivariate_scale(copy, &Real::from(3_i8)))?;
    let Some(delta_support) = bivariate_exact_nonzero_metadata(&delta_zero) else {
        return Ok(None);
    };
    let raw = if delta_support.is_none() {
        // Delta-one vanishes exactly for a triple root once delta-zero does.
        // Reject x^3+d and related square-free cubics before component work.
        let quadratic_cube = product(&quadratic_square, &quadratic)?;
        let cubic_quadratic_linear = product(&cubic_linear, &quadratic)?;
        let cubic_square = product(&cubic, &cubic)?;
        let cubic_square_constant = product(&cubic_square, &constant)?;
        let delta_one = bivariate_scale(quadratic_cube, &Real::from(2_i8))
            .difference(&bivariate_scale(cubic_quadratic_linear, &Real::from(9_i8)))?
            .sum(&bivariate_scale(cubic_square_constant, &Real::from(27_i8)))?;
        if !matches!(bivariate_exact_nonzero_metadata(&delta_one), Some(None)) {
            return Ok(None);
        }
        drop(delta_zero);
        drop(constant);
        drop(linear);
        [quadratic, bivariate_scale(cubic, &Real::from(3_i8))]
    } else {
        let quadratic_linear = product(&quadratic, &linear)?;
        let cubic_constant = product(&cubic, &constant)?;
        let factor_constant =
            quadratic_linear.difference(&bivariate_scale(cubic_constant, &Real::from(9_i8)))?;
        let factor_linear = bivariate_scale(delta_zero, &Real::from(2_i8));
        // At x=-factor_constant/factor_linear, the derivative numerator
        // must vanish for a repeated root. This cheap structural rejection
        // keeps square-free cubics out of general component extraction.
        let constant_square = product(&factor_constant, &factor_constant)?;
        let constant_linear = product(&factor_constant, &factor_linear)?;
        let linear_square = product(&factor_linear, &factor_linear)?;
        let derivative_remainder =
            bivariate_scale(product(&cubic, &constant_square)?, &Real::from(3_i8))
                .difference(&bivariate_scale(
                    product(&quadratic, &constant_linear)?,
                    &Real::from(2_i8),
                ))?
                .sum(&product(&linear, &linear_square)?)?;
        if !matches!(
            bivariate_exact_nonzero_metadata(&derivative_remainder),
            Some(None)
        ) {
            return Ok(None);
        }
        drop((constant, linear, quadratic, cubic));
        [factor_constant, factor_linear]
    };
    drop((quadratic_square, cubic_linear));
    Ok(Some((raw, remaining)))
}

/// Try the independent-parameter sign, then an exact common-root witness for two
/// algebraic selectors. If neither settles the query, try strict box separation again.
pub(super) fn signed_bivariate_at_parameter_pair_exact_first(
    polynomial: &BivariatePolynomial,
    first: &BezierParameter2,
    second: &BezierParameter2,
) -> CurveResult<Classification<RealSign>> {
    let policy = &CurveContext::STRICT;
    let direct = signed_bivariate_at_parameter_pair(polynomial, first, second, policy)?;
    if direct.is_decided() || direct.is_resource_failure() {
        return Ok(direct);
    }
    if let (BezierParameter2::Algebraic(first), BezierParameter2::Algebraic(second)) =
        (first, second)
        && bivariate_parameter_pair_is_exact_common_root(polynomial, first, second)?
    {
        return Ok(Classification::Decided(RealSign::Zero));
    }
    if let Some(sign) = decided!(
        bivariate_parameter_pair_strict_sign_by_refinement(polynomial, first, second, policy)?,
        Ok
    ) {
        return Ok(Classification::Decided(sign));
    }
    Ok(direct)
}

/// Try strict box separation before independent-parameter sign replay. Propagate a
/// refinement denial even when a later algebraic path might decide the same query.
pub(super) fn signed_bivariate_at_parameter_pair_refinement_first(
    polynomial: &BivariatePolynomial,
    first: &BezierParameter2,
    second: &BezierParameter2,
) -> CurveResult<Classification<RealSign>> {
    let policy = &CurveContext::STRICT;
    if let Some(sign) = decided!(
        bivariate_parameter_pair_strict_sign_by_refinement(polynomial, first, second, policy)?,
        Ok
    ) {
        return Ok(Classification::Decided(sign));
    }
    signed_bivariate_at_parameter_pair(polynomial, first, second, policy)
}

/// Try axes linear in an isolated parameter, highest defining degree first.
/// A vanishing slope leaves the constant term. Otherwise a zero resultant and
/// opposite endpoint signs identify the selected root of the defining equation.
/// Without either witness this path contributes no sign.
/// A refused slice returns a storage error before another axis is tried.
pub(super) fn trivariate_linear_axis_resultant_sign(
    polynomial: &TrivariatePolynomial,
    first: &BezierParameter2,
    second: &BezierParameter2,
    third: &BezierParameter2,
) -> CurveResult<Option<RealSign>> {
    let parameters = [first, second, third];
    let root_degree = |axis: usize| match parameters[axis] {
        BezierParameter2::Exact(_) => 0,
        BezierParameter2::Algebraic(parameter) => parameter.polynomial().degree(),
    };
    let mut axes = [0, 1, 2];
    axes.sort_by_key(|axis| std::cmp::Reverse(root_degree(*axis)));
    for axis in axes {
        let BezierParameter2::Algebraic(axis_parameter) = parameters[axis] else {
            continue;
        };
        let Some((constant, linear, remaining)) =
            trivariate_linear_axis_coefficients(polynomial, axis)?
        else {
            continue;
        };
        let first_remaining = parameters[remaining[0]];
        let second_remaining = parameters[remaining[1]];

        // If the linear coefficient itself vanishes at the retained pair, the
        // full trivariate value is exactly its constant coefficient.
        if signed_bivariate_at_parameter_pair_refinement_first(
            &linear,
            first_remaining,
            second_remaining,
        )? == Classification::Decided(RealSign::Zero)
        {
            if let Classification::Decided(sign) =
                signed_bivariate_at_parameter_pair_refinement_first(
                    &constant,
                    first_remaining,
                    second_remaining,
                )?
            {
                return Ok(Some(sign));
            }
            continue;
        }

        let Some(resultant) = bivariate_linear_root_resultant(
            &constant,
            &linear,
            axis_parameter.polynomial().coefficients(),
        ) else {
            continue;
        };
        if signed_bivariate_at_parameter_pair_exact_first(
            &resultant,
            first_remaining,
            second_remaining,
        )? != Classification::Decided(RealSign::Zero)
        {
            continue;
        }

        // A zero resultant proves the unique root of the retained linear
        // polynomial is some root of the axis defining polynomial. Strictly
        // opposite endpoint signs place that root inside this selected
        // one-root isolator, proving it is the authored root rather than a
        // foreign conjugate.
        let (lower, upper) = parameter_bounds(parameters[axis]);
        let lower_sign = {
            let mut value = constant.clone();
            if bivariate_add_scaled_assign(&mut value, &linear, lower).is_none() {
                return Ok(None);
            }
            signed_bivariate_at_parameter_pair_refinement_first(
                &value,
                first_remaining,
                second_remaining,
            )?
        };
        let upper_sign = {
            let mut value = constant.clone();
            if bivariate_add_scaled_assign(&mut value, &linear, upper).is_none() {
                return Ok(None);
            }
            signed_bivariate_at_parameter_pair_refinement_first(
                &value,
                first_remaining,
                second_remaining,
            )?
        };
        if matches!(
            (lower_sign, upper_sign),
            (
                Classification::Decided(RealSign::Negative),
                Classification::Decided(RealSign::Positive)
            ) | (
                Classification::Decided(RealSign::Positive),
                Classification::Decided(RealSign::Negative)
            )
        ) {
            return Ok(Some(RealSign::Zero));
        }
    }
    Ok(None)
}

/// Pull the three parameter enclosures back to a unit cube by affine substitution.
/// A represented parameter specializes that axis to a single value.
/// A refused tensor or column prevents the sign test.
pub(super) fn trivariate_restrict_to_parameter_box(
    polynomial: &TrivariatePolynomial,
    first: &BezierParameter2,
    second: &BezierParameter2,
    third: &BezierParameter2,
) -> CurveResult<TrivariatePolynomial> {
    let (first_start, first_end) = parameter_bounds(first);
    let (second_start, second_end) = parameter_bounds(second);
    let (third_start, third_end) = parameter_bounds(third);

    trivariate_restrict_to_box_bounds(
        polynomial,
        [
            (first_start, first_end),
            (second_start, second_end),
            (third_start, third_end),
        ],
    )
    .map_err(Into::into)
}

/// Convert all three power-basis axes to Bernstein form on the closed unit cube.
/// Missing powers in ragged planes and rows contribute zero. A common nonzero
/// sign of every control bounds the polynomial throughout the cube, with the
/// certainty of the sign policy. Empty or mixed controls supply no strict sign.
/// Reuse the owned planes. A refused row or column blocks the query.
pub(super) fn trivariate_unit_cube_strict_bernstein_sign(
    polynomial: TrivariatePolynomial,
    policy: &CurveContext,
) -> CurveResult<Option<RealSign>> {
    use crate::storage::{require_slots, reserve_for_append, workspace};
    let (a_count, b_count, c_count) = polynomial.dimensions();
    if a_count == 0 || b_count == 0 || c_count == 0 {
        return Ok(None);
    }
    let mut controls = polynomial.coefficients;
    for rows in &mut controls {
        for row in rows.iter_mut() {
            *row = power_to_bernstein_coefficients(row, c_count - 1)?;
        }
        let missing = b_count - rows.len();
        require_slots(reserve_for_append(rows, missing))?;
        for _ in 0..missing {
            let mut row = require_slots(workspace(c_count))?;
            row.resize(c_count, Real::zero());
            rows.push(row);
        }
    }
    let mut coefficients = require_slots(workspace(a_count.max(b_count)))?;
    for rows in &mut controls {
        for c in 0..c_count {
            coefficients.clear();
            coefficients.extend(rows.iter().map(|row| row[c].clone()));
            for (row, coefficient) in rows
                .iter_mut()
                .zip(power_to_bernstein_coefficients(&coefficients, b_count - 1)?)
            {
                row[c] = coefficient;
            }
        }
    }
    let mut strict_sign = None;
    for b in 0..b_count {
        for c in 0..c_count {
            coefficients.clear();
            coefficients.extend(controls.iter().map(|plane| plane[b][c].clone()));
            for control in power_to_bernstein_coefficients(&coefficients, a_count - 1)? {
                let Some(sign @ (RealSign::Negative | RealSign::Positive)) =
                    real_sign(&control, policy)
                else {
                    return Ok(None);
                };
                match strict_sign {
                    Some(previous) if previous != sign => return Ok(None),
                    Some(_) => {}
                    None => strict_sign = Some(sign),
                }
            }
        }
    }
    Ok(strict_sign)
}

/// Evaluate all eight corners of the current parameter box by nested power-basis
/// evaluation. For degree at most one in each variable, a
/// common strict sign at the corners holds throughout the box. A zero corner
/// or an undecided sign prevents this certificate.
pub(super) fn trivariate_multi_affine_parameter_box_strict_sign(
    polynomial: &TrivariatePolynomial,
    first: &BezierParameter2,
    second: &BezierParameter2,
    third: &BezierParameter2,
    policy: &CurveContext,
) -> Option<RealSign> {
    debug_assert!({
        let dimensions = polynomial.dimensions();
        dimensions.0 <= 2 && dimensions.1 <= 2 && dimensions.2 <= 2
    });
    let (first_start, first_end) = parameter_bounds(first);
    let (second_start, second_end) = parameter_bounds(second);
    let (third_start, third_end) = parameter_bounds(third);
    let bounds = [
        [first_start, first_end],
        [second_start, second_end],
        [third_start, third_end],
    ];
    let coefficients: [[[Real; 2]; 2]; 2] = std::array::from_fn(|first| {
        std::array::from_fn(|second| {
            std::array::from_fn(|third| {
                polynomial
                    .coefficients
                    .get(first)
                    .and_then(|rows| rows.get(second))
                    .and_then(|row| row.get(third))
                    .cloned()
                    .unwrap_or_else(Real::zero)
            })
        })
    });
    let affine = |constant: &Real, linear: &Real, parameter: &Real| constant + linear * parameter;
    let third_values: [[[Real; 2]; 2]; 2] = std::array::from_fn(|first| {
        std::array::from_fn(|second| {
            std::array::from_fn(|third| {
                affine(
                    &coefficients[first][second][0],
                    &coefficients[first][second][1],
                    bounds[2][third],
                )
            })
        })
    });
    let second_values: [[[Real; 2]; 2]; 2] = std::array::from_fn(|first| {
        std::array::from_fn(|second| {
            std::array::from_fn(|third| {
                affine(
                    &third_values[first][0][third],
                    &third_values[first][1][third],
                    bounds[1][second],
                )
            })
        })
    });
    let mut strict_sign = None;
    for first_parameter in &bounds[0] {
        for (constant_row, linear_row) in second_values[0].iter().zip(&second_values[1]) {
            for (constant, linear) in constant_row.iter().zip(linear_row) {
                let control = affine(constant, linear, first_parameter);
                let Some(sign @ (RealSign::Negative | RealSign::Positive)) =
                    real_sign(&control, policy)
                else {
                    return None;
                };
                match strict_sign {
                    Some(previous) if previous != sign => return None,
                    Some(_) => {}
                    None => strict_sign = Some(sign),
                }
            }
        }
    }
    strict_sign
}

/// Try strict coefficient and Bernstein signs, then affine, linear-resultant
/// and binary parameter relations before introducing any further factor split.
/// Reuse a unit-cube sign only for a tuple enclosed in that cube. Extended
/// parameter ranges require a certificate on their own box.
pub(super) fn trivariate_existing_symbolic_sign(
    polynomial: &TrivariatePolynomial,
    first: &BezierParameter2,
    second: &BezierParameter2,
    third: &BezierParameter2,
) -> CurveResult<Option<RealSign>> {
    use hypersolve::radical_expression::ExactPolynomialRing;
    if trivariate_coefficients_are_zero(polynomial, &CurveContext::STRICT) {
        return Ok(Some(RealSign::Zero));
    }
    if let Some(sign) = trivariate_unit_cube_strict_bernstein_sign(
        polynomial
            .checked_copy()
            .ok_or(CurveError::StorageUnavailable)?,
        &CurveContext::STRICT,
    )? {
        let inside_unit_cube = [first, second, third].into_iter().all(|parameter| {
            let (lower, upper) = parameter_bounds(parameter);
            crate::classify::in_closed_unit_interval(lower, &CurveContext::STRICT) == Some(true)
                && crate::classify::in_closed_unit_interval(upper, &CurveContext::STRICT)
                    == Some(true)
        });
        if inside_unit_cube {
            return Ok(Some(sign));
        }
        let restricted = trivariate_restrict_to_parameter_box(polynomial, first, second, third)?;
        if let Some(sign) =
            trivariate_unit_cube_strict_bernstein_sign(restricted, &CurveContext::STRICT)?
        {
            return Ok(Some(sign));
        }
    }
    if let Some(sign) = trivariate_affinely_related_parameter_sign(
        polynomial,
        first,
        second,
        third,
        &CurveContext::STRICT,
    )? {
        return Ok(Some(sign));
    }
    if let Some(sign) = trivariate_linear_axis_resultant_sign(polynomial, first, second, third)? {
        return Ok(Some(sign));
    }
    trivariate_binary_related_parameter_sign(polynomial, first, second, third)
}

/// Sign one verified factor by the existing strict predicates. If needed and
/// split depth remains, try its own factorizations. A shared work denial blocks
/// the result even when symbolic replay returned a value.
pub(super) fn trivariate_factored_component_sign(
    polynomial: &TrivariatePolynomial,
    first: &BezierParameter2,
    second: &BezierParameter2,
    third: &BezierParameter2,
    remaining_splits: usize,
) -> CurveResult<Classification<Option<RealSign>>> {
    if hypersolve::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    let existing = trivariate_existing_symbolic_sign(polynomial, first, second, third)?;
    if hypersolve::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    if let Some(sign) = existing {
        return Ok(Classification::Decided(Some(sign)));
    }
    if remaining_splits == 0 {
        return Ok(Classification::Decided(None));
    }
    trivariate_bounded_factor_sign_with_budget(polynomial, first, second, third, remaining_splits)
}

/// Try verified tensor splits in order of axis extent and leading-slice density.
/// Zero in either factor decides the product. Other products require both signs.
/// The remaining split depth limits recursive searches. Shared work exhaustion
/// is reported independently of an unsuccessful bounded search.
/// A refused factor buffer stops the search before another axis or split.
pub(super) fn trivariate_bounded_factor_sign_with_budget(
    polynomial: &TrivariatePolynomial,
    first: &BezierParameter2,
    second: &BezierParameter2,
    third: &BezierParameter2,
    remaining_splits: usize,
) -> CurveResult<Classification<Option<RealSign>>> {
    if hypersolve::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    let dimensions = polynomial.dimensions();
    let counts = [dimensions.0, dimensions.1, dimensions.2];
    // A denser exact high-degree leading slice is less likely to lose
    // candidate factors at the bounded specializations. This is scheduling
    // only: an undecidable coefficient gives no preference and cannot create
    // a claim.
    let leading_nonzero_count = |axis: usize| {
        if counts[axis] < 6 {
            return 0;
        }
        let mut count = 0_usize;
        for (first, rows) in polynomial.coefficients.iter().enumerate() {
            for (second, row) in rows.iter().enumerate() {
                for (third, coefficient) in row.iter().enumerate() {
                    if [first, second, third][axis] + 1 != counts[axis] {
                        continue;
                    }
                    match real_sign(coefficient, &CurveContext::STRICT) {
                        Some(RealSign::Zero) => {}
                        Some(RealSign::Negative | RealSign::Positive) => count += 1,
                        None => return 0,
                    }
                }
            }
        }
        count
    };
    let leading_nonzero_counts: [usize; 3] = std::array::from_fn(leading_nonzero_count);
    let mut axes = [0, 1, 2];
    axes.sort_by_key(|axis| {
        (
            counts[*axis],
            std::cmp::Reverse(leading_nonzero_counts[*axis]),
        )
    });
    for axis in axes {
        let factorizations = match counts[axis] {
            3 => trivariate_quadratic_axis_factorizations(
                polynomial,
                axis,
                PARALLEL_FACTOR_RESULTANT_CONFIG,
            ),
            4 => match trivariate_repeated_cubic_axis_factorizations(polynomial, axis) {
                Ok(None) => trivariate_rational_multi_affine_axis_factorizations(
                    polynomial,
                    axis,
                    PARALLEL_FACTOR_RESULTANT_CONFIG,
                ),
                result => result,
            },
            5..=MAX_TRIVARIATE_EXACT_FACTOR_COEFFICIENTS => {
                trivariate_rational_multi_affine_axis_factorizations(
                    polynomial,
                    axis,
                    PARALLEL_FACTOR_RESULTANT_CONFIG,
                )
            }
            _ => Ok(None),
        };
        let factorizations = match factorizations {
            Ok(Some(factorizations)) => factorizations,
            Ok(None) => continue,
            Err(error) => return Ok(Classification::Uncertain(error.reason())),
        };
        for (factor, quotient) in factorizations {
            let next_budget = remaining_splits.saturating_sub(1);
            let factor_sign = decided!(
                trivariate_factored_component_sign(&factor, first, second, third, next_budget,)?,
                Ok
            );
            if factor_sign == Some(RealSign::Zero) {
                return Ok(Classification::Decided(factor_sign));
            }
            let quotient_sign = decided!(
                trivariate_factored_component_sign(&quotient, first, second, third, next_budget,)?,
                Ok
            );
            if quotient_sign == Some(RealSign::Zero) {
                return Ok(Classification::Decided(quotient_sign));
            }
            if let (Some(factor_sign), Some(quotient_sign)) = (factor_sign, quotient_sign) {
                return Ok(Classification::Decided(Some(product_sign(
                    factor_sign,
                    quotient_sign,
                ))));
            }
        }
    }
    Ok(Classification::Decided(None))
}

/// Replays the bounded exact quadratic, repeated-cubic, and rational
/// multi-affine factor authorities. The tensor degree supplies the useful
/// split budget, capped at the largest balanced multi-affine product admitted
/// by the existing control-count ceiling.
#[cold]
#[inline(never)]
pub(super) fn trivariate_bounded_factor_sign(
    polynomial: &TrivariatePolynomial,
    first: &BezierParameter2,
    second: &BezierParameter2,
    third: &BezierParameter2,
) -> CurveResult<Classification<Option<RealSign>>> {
    let dimensions = polynomial.dimensions();
    let total_degree = dimensions
        .0
        .saturating_sub(1)
        .saturating_add(dimensions.1.saturating_sub(1))
        .saturating_add(dimensions.2.saturating_sub(1));
    trivariate_bounded_factor_sign_with_budget(
        polynomial,
        first,
        second,
        third,
        total_degree.min(MAX_TRIVARIATE_EXACT_FACTOR_SPLITS),
    )
}

/// Preserves authored products that quotient-ring reduction may expand across
/// a defining-polynomial boundary. Separable contents and bounded coupled
/// factors are both replayed on the original tensor before this path makes an
/// exact claim.
#[cold]
#[inline(never)]
pub(super) fn trivariate_content_and_bounded_factor_sign(
    polynomial: &TrivariatePolynomial,
    first: &BezierParameter2,
    second: &BezierParameter2,
    third: &BezierParameter2,
) -> CurveResult<Classification<Option<RealSign>>> {
    match trivariate_bounded_factor_sign(polynomial, first, second, third)? {
        Classification::Decided(None) => {}
        result => return Ok(result),
    }
    let stripped = trivariate_strip_axis_contents(polynomial, first, second, third)?;
    if hypersolve::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    let Some((primitive, factor_sign)) = stripped else {
        return Ok(Classification::Decided(None));
    };
    if factor_sign == Some(RealSign::Zero)
        || trivariate_coefficients_are_zero(&primitive, &CurveContext::STRICT)
    {
        return Ok(Classification::Decided(Some(RealSign::Zero)));
    }
    let sign = match trivariate_bounded_factor_sign(&primitive, first, second, third)? {
        Classification::Decided(Some(sign)) => sign,
        result => return Ok(result),
    };
    if sign == RealSign::Zero {
        return Ok(Classification::Decided(Some(sign)));
    }
    Ok(Classification::Decided(
        factor_sign.map(|factor_sign| product_sign(factor_sign, sign)),
    ))
}

/// Select the dense tuple path when any axis exceeds the factor schedule or
/// the rectangular control count exceeds the fast path, including size overflow.
pub(super) fn trivariate_exceeds_bounded_symbolic_schedule(
    polynomial: &TrivariatePolynomial,
) -> bool {
    let dimensions = polynomial.dimensions();
    [dimensions.0, dimensions.1, dimensions.2]
        .into_iter()
        .any(|count| count > MAX_TRIVARIATE_EXACT_FACTOR_COEFFICIENTS)
        || dimensions
            .0
            .checked_mul(dimensions.1)
            .and_then(|count| count.checked_mul(dimensions.2))
            .is_none_or(|count| count > MAX_TRIVARIATE_BOUNDED_FAST_PATH_CONTROLS)
}

/// Build strict root representations in input order, preserving the defining
/// equation and interval of each isolated parameter for dense sign replay.
/// A refused scalar or isolated equation drops the prefix before tuple replay.
pub(super) fn selected_parameter_representations<const N: usize>(
    parameters: [&BezierParameter2; N],
) -> CurveResult<[AlgebraicRootRepresentation; N]> {
    let strict = CurveContext::STRICT;
    let mut roots = std::array::from_fn(|_| None);
    for (slot, parameter) in roots.iter_mut().zip(parameters) {
        *slot = Some(match parameter {
            BezierParameter2::Exact(value) => AlgebraicRootRepresentation::from_exact_value(value)?,
            BezierParameter2::Algebraic(parameter) => parameter_representation(parameter, &strict)?,
        });
    }
    Ok(roots.map(|root| root.expect("every input supplied one root")))
}

/// Sign the power-basis tensor at three selected parameters. Specialize a
/// represented coordinate first and route large tensors to dense tuple replay.
/// For bounded tensors, use box signs and selected-root relations or exact
/// factorizations. If refinement completes without separation, strict policy
/// reports uncertainty and the permitted terminal records an approximate zero.
/// A previously exhausted scope declines even the constant-zero shortcut.
/// A refused specialization or dense grid stops the sign query before refinement.
#[cold]
pub(super) fn trivariate_parameter_triple_sign_by_refinement(
    polynomial: &TrivariatePolynomial,
    first: &BezierParameter2,
    second: &BezierParameter2,
    third: &BezierParameter2,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    if hypersolve::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    if trivariate_coefficients_are_zero(polynomial, policy) {
        return Ok(Classification::Decided(RealSign::Zero));
    }
    let parameters = [first, second, third];
    for (axis, parameter) in parameters.into_iter().enumerate() {
        let BezierParameter2::Exact(parameter) = parameter else {
            continue;
        };
        let Some((specialized, remaining_axes)) = decided!(
            coefficient_storage(trivariate_specialize_axis_bivariate(
                polynomial, axis, parameter
            )),
            Ok
        ) else {
            continue;
        };
        return signed_bivariate_at_parameter_pair(
            &specialized,
            parameters[remaining_axes[0]],
            parameters[remaining_axes[1]],
            policy,
        );
    }
    if trivariate_exceeds_bounded_symbolic_schedule(polynomial) {
        let polynomial = match polynomial.to_dense_polynomial() {
            Ok(grid) => grid,
            Err(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let sources = selected_parameter_representations(parameters)?;
        return dense_polynomial_tuple_sign_owned(polynomial, &sources, policy);
    }
    let mut first_refinement = BezierParameterRefinement2::new(first, policy);
    let mut second_refinement = BezierParameterRefinement2::new(second, policy);
    let mut third_refinement = BezierParameterRefinement2::new(third, policy);
    let dimensions = polynomial.dimensions();
    let is_multi_affine = dimensions.0 <= 2 && dimensions.1 <= 2 && dimensions.2 <= 2;
    for target_steps in [0, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
        let first_refined = decided!(first_refinement.refine_to(target_steps)?, Ok);
        let second_refined = decided!(second_refinement.refine_to(target_steps)?, Ok);
        let third_refined = decided!(third_refinement.refine_to(target_steps)?, Ok);
        if hypersolve::work_budget::exhaustion().is_some() {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        let strict_sign = if is_multi_affine {
            trivariate_multi_affine_parameter_box_strict_sign(
                polynomial,
                first_refined,
                second_refined,
                third_refined,
                policy,
            )
        } else {
            trivariate_unit_cube_strict_bernstein_sign(
                trivariate_restrict_to_parameter_box(
                    polynomial,
                    first_refined,
                    second_refined,
                    third_refined,
                )?,
                policy,
            )?
        };
        if let Some(sign) = strict_sign {
            return Ok(Classification::Decided(sign));
        }
        // Let common nonzero boxes separate before constructing a field
        // relation, but do not grow a correlated zero to the 512-bit terminal
        // before exact symbolic substitution. Eight bisections preserve the
        // mapped-cusp nonzero fast path while bounding the zero-path work.
        if target_steps == 8
            && let Some(sign) = trivariate_affinely_related_parameter_sign(
                polynomial, first, second, third, policy,
            )?
        {
            return Ok(Classification::Decided(sign));
        }
        if target_steps == 8
            && let Some(sign) =
                trivariate_linear_axis_resultant_sign(polynomial, first, second, third)?
        {
            return Ok(Classification::Decided(sign));
        }
        if target_steps == 8 {
            let original_dimensions = polynomial.dimensions();
            let original_cubic_factor_attempted = [
                original_dimensions.0,
                original_dimensions.1,
                original_dimensions.2,
            ]
            .contains(&4);
            // Degree-three defining-polynomial reduction can preserve the
            // selected value while expanding an authored repeated factor.
            // Give an original cubic axis one exact replay first, and record
            // the attempt so a failed square-free tensor is not repeated.
            if original_cubic_factor_attempted {
                match trivariate_content_and_bounded_factor_sign(polynomial, first, second, third)?
                {
                    Classification::Decided(Some(sign)) => {
                        return Ok(Classification::Decided(sign));
                    }
                    Classification::Decided(None) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            let reduced =
                trivariate_reduce_selected_root_relations(polynomial, first, second, third);
            if let Some(reduced) = reduced.as_ref() {
                // Quotient-ring reduction changes the tensor away from the
                // roots, but preserves its value at this selected root tuple
                // exactly. A strict sign over the selected box is therefore
                // still valid.
                if trivariate_coefficients_are_zero(reduced, &CurveContext::STRICT) {
                    return Ok(Classification::Decided(RealSign::Zero));
                }
                let restricted = trivariate_restrict_to_parameter_box(
                    reduced,
                    decided!(first_refinement.refine_to(target_steps)?, Ok),
                    decided!(second_refinement.refine_to(target_steps)?, Ok),
                    decided!(third_refinement.refine_to(target_steps)?, Ok),
                )?;
                if let Some(sign) =
                    trivariate_unit_cube_strict_bernstein_sign(restricted, &CurveContext::STRICT)?
                {
                    return Ok(Classification::Decided(sign));
                }
                if let Some(sign) = trivariate_affinely_related_parameter_sign(
                    reduced,
                    first,
                    second,
                    third,
                    &CurveContext::STRICT,
                )? {
                    return Ok(Classification::Decided(sign));
                }
                if let Some(sign) =
                    trivariate_linear_axis_resultant_sign(reduced, first, second, third)?
                {
                    return Ok(Classification::Decided(sign));
                }
            }
            let symbolic = reduced.as_ref().unwrap_or(polynomial);
            if let Some(sign) =
                trivariate_binary_related_parameter_sign(symbolic, first, second, third)?
            {
                return Ok(Classification::Decided(sign));
            }
            let stripped = trivariate_strip_axis_contents(symbolic, first, second, third)?;
            if let Some((primitive, factor_sign)) = &stripped {
                if *factor_sign == Some(RealSign::Zero)
                    || trivariate_coefficients_are_zero(primitive, &CurveContext::STRICT)
                {
                    return Ok(Classification::Decided(RealSign::Zero));
                }
                let restricted = trivariate_restrict_to_parameter_box(
                    primitive,
                    decided!(first_refinement.refine_to(target_steps)?, Ok),
                    decided!(second_refinement.refine_to(target_steps)?, Ok),
                    decided!(third_refinement.refine_to(target_steps)?, Ok),
                )?;
                let primitive_sign = if let Some(sign) =
                    trivariate_unit_cube_strict_bernstein_sign(restricted, &CurveContext::STRICT)?
                {
                    Some(sign)
                } else if let Some(sign) = trivariate_affinely_related_parameter_sign(
                    primitive,
                    first,
                    second,
                    third,
                    &CurveContext::STRICT,
                )? {
                    Some(sign)
                } else if let Some(sign) =
                    trivariate_linear_axis_resultant_sign(primitive, first, second, third)?
                {
                    Some(sign)
                } else {
                    trivariate_binary_related_parameter_sign(primitive, first, second, third)?
                };
                if primitive_sign == Some(RealSign::Zero) {
                    return Ok(Classification::Decided(RealSign::Zero));
                }
                if let (Some(primitive_sign), Some(factor_sign)) = (primitive_sign, *factor_sign) {
                    return Ok(Classification::Decided(product_sign(
                        primitive_sign,
                        factor_sign,
                    )));
                }
            }
            let factor_source = stripped
                .as_ref()
                .map(|(primitive, _)| primitive.as_ref())
                .unwrap_or(symbolic);
            // A quadratic exact-square discriminant or a cubic repeated-root
            // invariant can propose a linear-axis factor. Split only after
            // exact factor-content removal and whole-tensor division have
            // replayed it; recursively replay the bounded quadratic quotient.
            match trivariate_bounded_factor_sign(factor_source, first, second, third)? {
                Classification::Decided(Some(sign)) => {
                    if sign == RealSign::Zero {
                        return Ok(Classification::Decided(sign));
                    }
                    let removed_sign = stripped
                        .as_ref()
                        .map_or(Some(RealSign::Positive), |(_, factor_sign)| *factor_sign);
                    if let Some(removed_sign) = removed_sign {
                        return Ok(Classification::Decided(product_sign(removed_sign, sign)));
                    }
                }
                Classification::Decided(None) => {}
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
            // Reducing powers modulo a selected defining polynomial can
            // obscure an authored factorization even though it preserves the
            // value at the root tuple. Replay the exact original product only
            // after the smaller reduced tensor has exhausted its authorities.
            if reduced.is_some() && !original_cubic_factor_attempted {
                match trivariate_content_and_bounded_factor_sign(polynomial, first, second, third)?
                {
                    Classification::Decided(Some(sign)) => {
                        return Ok(Classification::Decided(sign));
                    }
                    Classification::Decided(None) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
        }
    }
    if policy.permits_approximate_512() {
        policy.observe_approximate_512();
        Ok(Classification::Decided(RealSign::Zero))
    } else {
        Ok(Classification::Uncertain(UncertaintyReason::Predicate))
    }
}

/// Check all stored dense coefficients with the strict sign predicate. Any
/// nonzero or undecided coefficient rules out this all-zero shortcut.
pub(super) fn quadrivariate_coefficients_are_zero(polynomial: &DenseTensorPolynomial) -> bool {
    polynomial
        .coefficients()
        .iter()
        .all(|coefficient| real_sign(coefficient, &CurveContext::STRICT) == Some(RealSign::Zero))
}

/// Evaluate one power-basis axis at a represented scalar. Return the three
/// remaining input axes in their original order alongside the specialized tensor.
/// Wrong rank, an invalid axis or a failed checked allocation gives no result.
pub(super) fn quadrivariate_specialize_axis_trivariate(
    polynomial: &DenseTensorPolynomial,
    axis: usize,
    value: &Real,
) -> Option<(TrivariatePolynomial, [usize; 3])> {
    let &[_, _, _, _] = polynomial.dimensions() else {
        return None;
    };
    if axis >= 4 {
        return None;
    }
    let remaining = match axis {
        0 => [1, 2, 3],
        1 => [0, 2, 3],
        2 => [0, 1, 3],
        3 => [0, 1, 2],
        _ => unreachable!(),
    };
    let dimensions = remaining.map(|remaining| polynomial.dimensions()[remaining]);
    let mut coefficients = zero_trivariate_coefficients(dimensions).ok()?;
    let mut fiber = Vec::new();
    fiber
        .try_reserve_exact(polynomial.dimensions()[axis])
        .ok()?;
    for (first, planes) in coefficients.iter_mut().enumerate() {
        for (second, row) in planes.iter_mut().enumerate() {
            for (third, coefficient) in row.iter_mut().enumerate() {
                let retained = [first, second, third];
                fiber.clear();
                for power in 0..polynomial.dimensions()[axis] {
                    let mut exponents = [0; 4];
                    exponents[axis] = power;
                    for retained_axis in 0..3 {
                        exponents[remaining[retained_axis]] = retained[retained_axis];
                    }
                    fiber.push(
                        polynomial
                            .coefficient(&exponents)
                            .cloned()
                            .unwrap_or_else(Real::zero),
                    );
                }
                *coefficient = Real::eval_poly(&fiber, value);
            }
        }
    }
    Some((TrivariatePolynomial { coefficients }, remaining))
}

/// Sign a four-axis tensor on a parameter tuple. Try strict coefficient zero,
/// then specialize the first represented coordinate for trivariate replay.
/// Four isolated parameters use the dense selected-root sign authority. A prior
/// work denial takes precedence over rank validation and the zero shortcut.
/// Failure to reserve specialization buffers yields `StorageUnavailable`.
pub(super) fn quadrivariate_parameter_tuple_sign_by_refinement(
    polynomial: &DenseTensorPolynomial,
    parameters: [&BezierParameter2; 4],
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    if hypersolve::work_budget::exhaustion().is_some() {
        return Ok(Classification::Uncertain(
            UncertaintyReason::BudgetExhausted,
        ));
    }
    if polynomial.dimensions().len() != parameters.len() {
        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
    }
    if quadrivariate_coefficients_are_zero(polynomial) {
        return Ok(Classification::Decided(RealSign::Zero));
    }
    for (axis, parameter) in parameters.into_iter().enumerate() {
        let BezierParameter2::Exact(value) = parameter else {
            continue;
        };
        let Some((specialized, remaining)) =
            quadrivariate_specialize_axis_trivariate(polynomial, axis, value)
        else {
            return Ok(Classification::Uncertain(
                UncertaintyReason::StorageUnavailable,
            ));
        };
        return trivariate_parameter_triple_sign_by_refinement(
            &specialized,
            parameters[remaining[0]],
            parameters[remaining[1]],
            parameters[remaining[2]],
            policy,
        );
    }
    let sources = selected_parameter_representations(parameters)?;
    hypersolve::dense_polynomial_tuple_sign(polynomial, &sources, policy)
}

/// Exercise tuple sign certificates and work denial at their private entry points.
#[cfg(test)]
mod tests;
