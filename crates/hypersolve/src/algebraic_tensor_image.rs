//! Exact represented images of correlated selected-root tensors.
//!
//! Binary algebraic arithmetic is useful for genuinely independent values,
//! but repeatedly applying it to coordinates that share selected source roots
//! loses correlation and multiplies eliminant degrees.  This module keeps the
//! complete relation as one dense tensor. It substitutes selected values and
//! proved affine dependencies, eliminates remaining axes using square-free
//! source constraints, and isolates the image in the square-free output polynomial.
//!
//! Construction is always `STRICT`.  `APPROXIMATE_512` is a terminal equality
//! policy and is deliberately absent from this API.

use hyperlimit::{PredicatePolicy, compare_reals};
use hyperreal::Real;

use crate::algebraic::{
    AlgebraicRootAffineRelation, AlgebraicRootRepresentation, AlgebraicRootValidationReport,
    AlgebraicRootValidationStatus, algebraic_root_affine_relation, transform_input_failure,
    validate_algebraic_root_representation,
};
use crate::algebraic_fiber::{
    AlgebraicFiberProjectionReport, AlgebraicFiberProjectionStatus,
    project_bivariate_fiber_at_algebraic_parameter,
};
use crate::classification::{Classification, UncertaintyReason};
use crate::curve_resultant::{
    BivariatePolynomial, CurveResultantParameter, primitive_common_fiber_component,
};
use crate::root_isolation::{
    IntervalOwnership, IsolatedRootInterval, IsolatedRootRefinementStatus, RootIsolationConfig,
    SturmError, copy_row, divide_for_proof, polynomial_has_no_distinct_root_in_closed_interval,
    refine_interval_with_ownership, square_free_part,
};
use crate::tensor_resultant::{
    DenseTensorPolynomial, TensorConstraintResultantReport, TensorConstraintResultantStatus,
    compact_exact_coefficients, resultant_tensor_polynomial_univariate_constraint,
};

/// Outcome of constructing one correlated tensor image. Cloning preserves the
/// variant, equality compares the variant, and debug formatting names it.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AlgebraicTensorImageStatus {
    /// The final polynomial and selector represent one root, possibly in a positive-width isolator.
    Transformed,
    /// A source lacks a saved admission or STRICT replay refuted its payload.
    InvalidSourceEvidence,
    /// The source tuple was empty or the tensor axes could not represent the relation.
    InvalidRelationShape,
    /// A selected source constraint could not be square-freed exactly.
    SourceSquareFreeFailed,
    /// One exact constrained-axis resultant failed.
    EliminationFailed,
    /// The final image eliminant was constant or could not be square-freed.
    ImageSquareFreeFailed,
    /// The selector did not declare one root or exact replay disproved the selection.
    NonIsolatingImageInterval,
    /// STRICT could not decide a source or output witness, root count or coefficient.
    Undecided,
    /// The proposed interval was malformed or the final represented root failed STRICT validation.
    InvalidTransformedEvidence,
    /// Work was denied or cancelled before the result could be published.
    BudgetExhausted,
    /// A checked source, eliminant or image selection row could not be reserved.
    StorageUnavailable,
}

/// Exact construction report for a correlated selected-root tensor image.
/// Cloning retains the evidence fields. Equality compares their stored values,
/// including source metadata and diagnostics. Use a root comparison to decide
/// equality of represented numbers. Debug formatting includes the evidence.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicTensorImageReport {
    /// Final construction status.
    pub status: AlgebraicTensorImageStatus,
    /// Number of source axes eliminated successfully.
    pub elimination_count: usize,
    /// Failed elimination evidence, retained only on that failure path.
    pub failed_elimination: Option<TensorConstraintResultantReport>,
    /// Resulting represented image, or failed final validation evidence.
    pub representation: Option<AlgebraicRootRepresentation>,
    /// Compact diagnostic reason.
    pub message: Option<String>,
}

/// Build `(tag − source[0])²` with constant degree on every other axis. The tag
/// must be distinct from the first source and inside the requested rank.
fn squared_tag_difference_tensor(rank: usize, tag_axis: usize) -> Option<DenseTensorPolynomial> {
    if tag_axis == 0 || tag_axis >= rank {
        return None;
    }
    // Every nonparticipating axis has dimension one, so row-major storage for
    // (tag - source[0])^2 is the same 3 by 3 grid for every supported rank.
    let mut dimensions = crate::tensor_resultant::unit_extents(rank)?;
    dimensions[0] = 3;
    dimensions[tag_axis] = 3;
    let mut coefficients = crate::integer_interpolation::reserved_row(9).ok()?;
    coefficients.resize(9, Real::zero());
    coefficients[2] = Real::one();
    coefficients[4] = Real::from(-2);
    coefficients[6] = Real::one();
    DenseTensorPolynomial::try_new(dimensions, coefficients)
}

/// Move a nonempty retained-major grid into fiber-major polynomials before
/// extracting their primitive component. Reject inconsistent grid dimensions.
fn primitive_first_parameter_component_from_flat_rows(
    retained_count: usize,
    fiber_count: usize,
    coefficients: Vec<Real>,
) -> Result<BivariatePolynomial, SturmError> {
    if retained_count == 0
        || fiber_count == 0
        || retained_count.checked_mul(fiber_count) != Some(coefficients.len())
    {
        return Err(SturmError::Undecided);
    }
    // The tensor is already owned and row-major in [retained, fiber] order.
    // Move its scalars into the primitive component's fiber-major input rather
    // than nesting them, cloning a transpose, and discarding the first grid.
    let mut fibers = Vec::new();
    fibers.try_reserve_exact(fiber_count)?;
    for _ in 0..fiber_count {
        let mut fiber = Vec::new();
        fiber.try_reserve_exact(retained_count)?;
        fibers.push(fiber);
    }
    let mut coefficients = coefficients.into_iter();
    for _ in 0..retained_count {
        for fiber in &mut fibers {
            fiber.push(coefficients.next().expect("validated rectangular shape"));
        }
    }
    debug_assert!(coefficients.next().is_none());
    primitive_common_fiber_component(fibers, CurveResultantParameter::First)
}

/// Projects the final axis of one selected algebraic tensor after saturating
/// target-wide conjugate components.
///
/// Ordinary sequential norms can be identically zero when *any* foreign
/// source tuple makes `relation` vanish for every target value, even though
/// the authored selected tuple owns a nonzero polynomial. This construction
/// adds a retained tag `z` and eliminates the sum of squares
///
/// `relation(source, target)^2 + (z - source[0])^2`.
///
/// Every target-wide source component then contributes only retained-axis
/// content. Exact polynomial GCD and division remove that content before the
/// remaining bivariate relation is projected through the first selected root.
/// The resulting univariate polynomial is an enumerator: it can contain
/// foreign or complex-source candidates, and callers must replay every root
/// against the complete selected tuple. Construction and saturation are
/// always `STRICT`; no approximate predicate selects a factor or root.
///
/// Sources need saved admission and a STRICT structural replay, in axis
/// order. An unresolved replay gives [`AlgebraicFiberProjectionStatus::Undecided`].
/// As for [`AlgebraicRootRepresentation::has_valid_local_evidence`], callers
/// supply isolation proofs for interval-only sources. The final quotient
/// projection also checks the retained tag selection independently.
/// The caller must first prove that the authored selected fiber is not
/// identically zero. A zero selected fiber is a component, not a finite root
/// set, and therefore has no univariate projection.
/// A work budget charges one promotion at this entry, one for each tensor-axis
/// resultant that is needed, and another at the final bivariate quotient norm.
/// These share the caller's allowance; exhaustion returns `BudgetExhausted`
/// without partial coefficients. A checked refusal while copying or
/// square-freeing a constraint, lifting the tag, forming the sum of
/// squares, reducing a source axis, removing an independent axis or
/// eliminating a tensor axis returns
/// [`AlgebraicFiberProjectionStatus::StorageUnavailable`].
/// This includes a square or sum whose dense grid exceeds host capacity.
/// The same status covers the final transpose and primitive
/// component extraction, including content removal. An inconclusive
/// arithmetic proof remains `Undecided`.
pub fn project_selected_tensor_fiber_via_tagged_norm(
    relation: &DenseTensorPolynomial,
    source_roots: &[AlgebraicRootRepresentation],
) -> AlgebraicFiberProjectionReport {
    if source_roots.is_empty() || relation.dimensions().len() != source_roots.len() + 1 {
        return AlgebraicFiberProjectionReport {
            status: AlgebraicFiberProjectionStatus::InvalidEvidence,
            coefficients: Vec::new(),
        };
    }
    let projection_report = |status| AlgebraicFiberProjectionReport {
        status: if crate::work_budget::exhaustion().is_some() {
            AlgebraicFiberProjectionStatus::BudgetExhausted
        } else {
            status
        },
        coefficients: Vec::new(),
    };
    if crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1).is_err() {
        return projection_report(AlgebraicFiberProjectionStatus::BudgetExhausted);
    }
    for source in source_roots {
        if let Some(status) = transform_input_failure(
            &[source],
            AlgebraicFiberProjectionStatus::InvalidEvidence,
            AlgebraicFiberProjectionStatus::Undecided,
        ) {
            return projection_report(status);
        }
    }
    let mut constraints: Vec<Vec<Real>> = Vec::new();
    if constraints.try_reserve_exact(source_roots.len()).is_err() {
        return projection_report(AlgebraicFiberProjectionStatus::StorageUnavailable);
    }
    for (source_index, source) in source_roots.iter().enumerate() {
        // Conjugate selections commonly share one defining polynomial. Exact
        // structural equality is sufficient to reuse its proved square-free
        // constraint; a differently represented polynomial takes the full
        // independent path.
        if source_index > 0
            && source_roots[0].polynomial_coefficients == source.polynomial_coefficients
        {
            let Ok(row) = copy_row(&constraints[0]) else {
                return projection_report(AlgebraicFiberProjectionStatus::StorageUnavailable);
            };
            constraints.push(row);
            continue;
        }
        match copy_row(&source.polynomial_coefficients)
            .map_err(SturmError::from)
            .and_then(|row| square_free_part(row, PredicatePolicy::STRICT))
        {
            Ok(row) => constraints.push(compact_exact_coefficients(row)),
            Err(SturmError::StorageUnavailable) => {
                return projection_report(AlgebraicFiberProjectionStatus::StorageUnavailable);
            }
            Err(_) => {
                return projection_report(AlgebraicFiberProjectionStatus::UnsupportedCoefficient);
            }
        }
    }

    let source_count = source_roots.len();
    let rank = source_count + 2;
    let Some(lifted_relation) = relation.insert_independent_axis(source_count) else {
        return projection_report(AlgebraicFiberProjectionStatus::StorageUnavailable);
    };
    let Some(tag_difference_square) = squared_tag_difference_tensor(rank, source_count) else {
        return projection_report(AlgebraicFiberProjectionStatus::StorageUnavailable);
    };
    let Some(mut tagged_relation) = lifted_relation
        .multiply(&lifted_relation)
        .and_then(|square| square.add(&tag_difference_square))
    else {
        // Both tensors have the same validated rank. Apart from a work
        // denial (handled by projection_report), only an unaddressable
        // grid or a failed reservation can prevent this polynomial sum.
        return projection_report(AlgebraicFiberProjectionStatus::StorageUnavailable);
    };

    if let Err(status) = reduce_tagged_axes(&mut tagged_relation, &constraints) {
        return projection_report(status);
    }
    tagged_relation = normalize_tensor_relation(tagged_relation);

    for (source_index, constraint) in constraints.iter().enumerate() {
        let removed = match tagged_relation
            .remove_independent_axis(0, PredicatePolicy::MAX_REFINEMENT_PRECISION)
        {
            Classification::Decided(removed) => removed,
            Classification::Uncertain(UncertaintyReason::StorageUnavailable) => {
                return projection_report(AlgebraicFiberProjectionStatus::StorageUnavailable);
            }
            Classification::Uncertain(UncertaintyReason::BudgetExhausted) => {
                return projection_report(AlgebraicFiberProjectionStatus::BudgetExhausted);
            }
            // Independence is optional. An unresolved sign still allows a norm.
            Classification::Uncertain(_) => false,
        };
        if !removed {
            let elimination = resultant_tensor_polynomial_univariate_constraint(
                &tagged_relation,
                constraint,
                0,
                PredicatePolicy::MAX_REFINEMENT_PRECISION,
            );
            if elimination.status != TensorConstraintResultantStatus::Constructed {
                return projection_report(match elimination.status {
                    TensorConstraintResultantStatus::BudgetExhausted => {
                        AlgebraicFiberProjectionStatus::BudgetExhausted
                    }
                    TensorConstraintResultantStatus::AllocationFailed => {
                        AlgebraicFiberProjectionStatus::StorageUnavailable
                    }
                    _ => AlgebraicFiberProjectionStatus::Undecided,
                });
            }
            tagged_relation = elimination
                .resultant
                .expect("a constructed tagged tensor resultant retains its polynomial");
        }
        tagged_relation = normalize_tensor_relation(tagged_relation);
        if let Err(status) =
            reduce_tagged_axes(&mut tagged_relation, &constraints[source_index + 1..])
        {
            return projection_report(status);
        }
        tagged_relation = normalize_tensor_relation(tagged_relation);
    }

    let (dimensions, coefficients) = tagged_relation.into_parts();
    let [tag_count, target_count] = dimensions.as_slice() else {
        return projection_report(AlgebraicFiberProjectionStatus::Undecided);
    };
    let primitive = match primitive_first_parameter_component_from_flat_rows(
        *tag_count,
        *target_count,
        coefficients,
    ) {
        Ok(primitive) => primitive,
        Err(SturmError::StorageUnavailable) => {
            return projection_report(AlgebraicFiberProjectionStatus::StorageUnavailable);
        }
        Err(_) => return projection_report(AlgebraicFiberProjectionStatus::Undecided),
    };
    let first_constraint = constraints
        .into_iter()
        .next()
        .expect("a nonempty selected source tuple retains its first constraint");
    let mut square_free_projection_root = None;
    if first_constraint.len() < source_roots[0].polynomial_coefficients.len() {
        // All preceding reductions already used this exact square-free
        // constraint. Reusing it for the final norm removes only repeated
        // carrier multiplicity and preserves the enumerated root set.
        let source = &source_roots[0];
        let mut root = AlgebraicRootRepresentation {
            constraint_index: source.constraint_index,
            symbol: source.symbol,
            interval_index: source.interval_index,
            polynomial_coefficients: first_constraint,
            interval: source.interval.clone(),
            validation: source.validation.clone(),
        };
        root.validation = validate_algebraic_root_representation(&root, PredicatePolicy::STRICT);
        if !root.is_valid() {
            return projection_report(AlgebraicFiberProjectionStatus::Undecided);
        }
        square_free_projection_root = Some(root);
    }
    let projection_root = square_free_projection_root
        .as_ref()
        .unwrap_or(&source_roots[0]);
    let max_source_degree = projection_root
        .polynomial_coefficients
        .len()
        .saturating_sub(1);
    let mut projection = project_bivariate_fiber_at_algebraic_parameter(
        &primitive,
        CurveResultantParameter::First,
        projection_root,
        max_source_degree,
    );
    if projection.status == AlgebraicFiberProjectionStatus::Constructed {
        projection.coefficients = compact_exact_coefficients(projection.coefficients);
    }
    if crate::work_budget::exhaustion().is_some() {
        return projection_report(AlgebraicFiberProjectionStatus::BudgetExhausted);
    }
    projection
}

/// Retains an exact scalar witness for a selected linear or quadratic root,
/// or an exactly proved low-degree factor of a higher-degree polynomial.
///
/// Low-degree roots come directly from the coefficients, independent of the
/// isolating interval's width. A higher-degree source with a retained rational
/// point can use it directly after strict replay. Otherwise approximation proposes
/// a rational linear or quadratic factor. Exact incidence or monic division
/// and STRICT interval validation prove it. A floating screen may miss a
/// factor, so absence of a witness cannot establish irreducibility.
/// Quadratic proposals use both zero and the polynomial
/// root mean as their center, retaining translated factors without expansion.
/// A validated genuinely rational witness retains its monic linear equation
/// so later quotient reduction can eliminate that selected source entirely.
///
/// Direct candidates and proposal centers need at most two slots. No
/// candidate list is allocated. This optional optimization returns `None`
/// when the evidence, search or output row is unavailable. The source
/// remains authoritative and may be retried. Scalar arithmetic, validation
/// and higher-degree factor tests can still allocate.
pub fn compact_algebraic_root_low_degree_witness(
    root: &AlgebraicRootRepresentation,
) -> Option<AlgebraicRootRepresentation> {
    selected_root_compaction(root)?.ok()
}

/// Propose one validated compact description. Absence means no witness
/// was selected. Once selected, failure to reserve its equation must stay
/// observable to callers that compare compact representations for identity.
/// Optional scalar shortcuts can continue using the original equation.
pub(crate) fn selected_root_compaction(
    root: &AlgebraicRootRepresentation,
) -> Option<Result<AlgebraicRootRepresentation, std::collections::TryReserveError>> {
    if !root.is_valid() || root.polynomial_coefficients.len() < 2 {
        return None;
    }
    // Candidate selection relies on a STRICT isolating interval. Prove it
    // only once a proposed witness exists: for high-degree roots without a
    // low-degree factor that validation dominates, and no proposal is used
    // before it succeeds.
    let strictly_valid = std::cell::OnceCell::new();
    let strictly_valid = || {
        *strictly_valid.get_or_init(|| {
            validate_algebraic_root_representation(root, PredicatePolicy::STRICT).status
                == AlgebraicRootValidationStatus::Valid
        })
    };
    if root.polynomial_coefficients.len() > 3
        && let Some(point) = root
            .exact_point_witness()
            .filter(|point| point.exact_rational_ref().is_some())
    {
        if !strictly_valid() {
            return None;
        }
        let factor = [-point, Real::one()];
        return compact_selected_root_from_candidates(root, &factor, [point.clone()]);
    }
    let direct = (|| match root.polynomial_coefficients.as_slice() {
        [constant, linear] => Some(((-constant / linear).ok()?, None)),
        [constant, linear, quadratic] => {
            let center = (-linear / (Real::from(2) * quadratic)).ok()?;
            let radius = (&center * &center - (constant / quadratic).ok()?)
                .sqrt()
                .ok()?;
            Some((&center - &radius, Some(center + radius)))
        }
        _ => None,
    })();
    if let Some((first, second)) = direct {
        if !strictly_valid() {
            return None;
        }
        return compact_selected_root_from_candidates(
            root,
            &root.polynomial_coefficients,
            std::iter::once(first).chain(second),
        );
    }
    if let Some(witness) = exact_bounded_denominator_root_in_interval(
        &root.polynomial_coefficients,
        &root.interval,
        64,
    ) {
        let factor = [-witness.clone(), Real::one()];
        if !strictly_valid() {
            return None;
        }
        if let Some(compact) = compact_selected_root_from_candidates(root, &factor, [witness]) {
            return Some(compact);
        }
    }
    let lower = root.interval.lower.to_f64_lossy()?;
    let upper = root.interval.upper.to_f64_lossy()?;
    if !lower.is_finite() || !upper.is_finite() {
        return None;
    }
    let midpoint = lower / 2.0 + upper / 2.0;
    // The mean of the polynomial's roots is a cheap second origin. This
    // makes the existing pure-quadratic proposal work for translated even
    // eliminants too, without enumerating arbitrary pairs of coefficients.
    // A proposal never supplies evidence: exact division and selected-root
    // validation below still prove the factor and its owned branch.
    let degree = root.polynomial_coefficients.len() - 1;
    let leading = &root.polynomial_coefficients[degree];
    let next = &root.polynomial_coefficients[degree - 1];
    let mean = if leading.exact_rational_ref().is_some()
        && next.exact_rational_ref().is_some()
        && let Ok(center) = -next / (Real::from(degree as u128) * leading)
        && center
            .exact_rational_ref()
            .is_some_and(|value| !value.is_zero())
    {
        Some(center)
    } else {
        None
    };
    let screen = finite_coefficient_images(&root.polynomial_coefficients);
    for center in std::iter::once(Real::zero()).chain(mean) {
        let Some(center_approximation) = center.to_f64_lossy().filter(|value| value.is_finite())
        else {
            continue;
        };
        let displaced = midpoint - center_approximation;
        let square = displaced * displaced;
        for denominator in 1_i64..=64 {
            let numerator = (square * denominator as f64).round();
            if !numerator.is_finite() || numerator < 0.0 || numerator > i64::MAX as f64 {
                continue;
            }
            let rational =
                hyperreal::Rational::fraction(numerator as i64, denominator as u64).ok()?;
            let radius_squared = Real::new(rational);
            let factor = [
                &center * &center - &radius_squared,
                Real::from(-2) * &center,
                Real::one(),
            ];
            if let Some(images) = &screen {
                let root_offset = (numerator / denominator as f64).sqrt();
                if polynomial_clearly_nonzero_at(images, center_approximation + root_offset)
                    && polynomial_clearly_nonzero_at(images, center_approximation - root_offset)
                {
                    continue;
                }
            }
            if modular_divisibility_excluded(&root.polynomial_coefficients, &factor)
                || !exact_polynomial_divides(&root.polynomial_coefficients, &factor)
            {
                continue;
            }
            if !strictly_valid() {
                return None;
            }
            let radius = radius_squared.sqrt().ok()?;
            if let Some(compact) = compact_selected_root_from_candidates(
                root,
                &factor,
                [&center - &radius, &center + radius],
            ) {
                return Some(compact);
            }
        }
    }
    None
}

/// The caller supplies either the original polynomial or an exactly proved
/// factor. Exactly one distinct candidate must lie in the owned `(lower, upper]`
/// interval, or the singleton for an exact point. An existing point witness
/// supplies its effective singleton interval.
/// STRICT point validation then proves the published polynomial identity.
fn compact_selected_root_from_candidates(
    source: &AlgebraicRootRepresentation,
    polynomial: &[Real],
    candidates: impl IntoIterator<Item = Real>,
) -> Option<Result<AlgebraicRootRepresentation, std::collections::TryReserveError>> {
    let lower = source
        .exact_point_witness()
        .unwrap_or(&source.interval.lower);
    let upper = source
        .exact_point_witness()
        .unwrap_or(&source.interval.upper);
    let singleton =
        compare_reals(lower, upper, PredicatePolicy::STRICT).value()? == std::cmp::Ordering::Equal;
    let mut selected = None;
    for witness in candidates {
        let lower_order = compare_reals(lower, &witness, PredicatePolicy::STRICT).value()?;
        if lower_order == std::cmp::Ordering::Greater
            || (lower_order == std::cmp::Ordering::Equal && !singleton)
            || compare_reals(&witness, upper, PredicatePolicy::STRICT).value()?
                == std::cmp::Ordering::Greater
        {
            continue;
        }
        if let Some(previous) = &selected
            && compare_reals(previous, &witness, PredicatePolicy::STRICT).value()?
                != std::cmp::Ordering::Equal
        {
            return None;
        }
        selected = Some(witness);
    }
    let witness = selected?;
    let polynomial_coefficients = match copy_row(polynomial) {
        Ok(row) => row,
        Err(error) => return Some(Err(error)),
    };
    let mut compact = AlgebraicRootRepresentation {
        constraint_index: source.constraint_index,
        symbol: source.symbol,
        interval_index: source.interval_index,
        polynomial_coefficients,
        interval: IsolatedRootInterval {
            lower: witness.clone(),
            upper: witness.clone(),
            exact_root: Some(witness),
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport {
            status: AlgebraicRootValidationStatus::Valid,
            message: None,
        },
    };
    compact.validation = validate_algebraic_root_representation(&compact, PredicatePolicy::STRICT);
    if !compact.is_valid() {
        return None;
    }
    if let Some(witness) = compact
        .exact_point_witness()
        .filter(|value| value.exact_rational_ref().is_some())
        .cloned()
    {
        // STRICT validation above proves the original equation at the
        // selected point. Its rational payload gives a smaller defining
        // equation without making future operations rediscover that root.
        // Every candidate equation already has at least two coefficients.
        compact.polynomial_coefficients.clear();
        compact
            .polynomial_coefficients
            .extend([-witness, Real::one()]);
    }
    Some(Ok(compact))
}

/// Proves that a monic `factor` does not divide `polynomial` over the
/// rationals, using their reductions modulo the prime `2^61 - 1`.
///
/// When every coefficient is a rational whose reduced denominator is prime to
/// the modulus, division by a monic factor keeps each quotient coefficient
/// integral at the modulus, so exact divisibility over the rationals implies
/// divisibility of the reductions. A nonzero reduced remainder is therefore
/// an exact non-divisibility proof. Returns `false` when that implication is
/// unavailable or the reductions divide; only exact division can then decide.
fn modular_divisibility_excluded(polynomial: &[Real], factor: &[Real]) -> bool {
    /// Mersenne prime defining the field used to disprove rational divisibility.
    const MODULUS: u64 = (1 << 61) - 1;
    /// Reduce a widened product without overflowing either residue.
    fn multiply(left: u64, right: u64) -> u64 {
        ((u128::from(left) * u128::from(right)) % u128::from(MODULUS)) as u64
    }
    /// Invert a nonzero residue by Fermat’s little theorem.
    fn inverse(value: u64) -> u64 {
        let (mut base, mut exponent, mut result) = (value, MODULUS - 2, 1_u64);
        while exponent > 0 {
            if exponent & 1 == 1 {
                result = multiply(result, base);
            }
            base = multiply(base, base);
            exponent >>= 1;
        }
        result
    }
    /// Map an explicit rational into the prime field if its denominator is a unit.
    fn reduce(value: &Real) -> Option<u64> {
        let rational = value.exact_rational_ref()?;
        let modulus = num::BigUint::from(MODULUS);
        let denominator = num::ToPrimitive::to_u64(&(rational.denominator() % &modulus))?;
        if denominator == 0 {
            return None;
        }
        let numerator = num::ToPrimitive::to_u64(&(rational.numerator() % &modulus))?;
        let numerator = if rational.is_negative() {
            (MODULUS - numerator) % MODULUS
        } else {
            numerator
        };
        Some(multiply(numerator, inverse(denominator)))
    }
    if polynomial.len() < factor.len() || factor.last() != Some(&Real::one()) {
        return false;
    }
    let Some(mut remainder) = polynomial.iter().map(reduce).collect::<Option<Vec<_>>>() else {
        return false;
    };
    let Some(factor) = factor.iter().map(reduce).collect::<Option<Vec<_>>>() else {
        return false;
    };
    let factor_degree = factor.len() - 1;
    for degree in (factor_degree..remainder.len()).rev() {
        let coefficient = remainder[degree];
        for (factor_index, factor_coefficient) in factor.iter().enumerate() {
            let index = degree - factor_degree + factor_index;
            remainder[index] =
                (remainder[index] + MODULUS - multiply(coefficient, *factor_coefficient)) % MODULUS;
        }
    }
    remainder[..factor_degree]
        .iter()
        .any(|coefficient| *coefficient != 0)
}

/// Divide by a monic proposed factor and require each remainder coefficient
/// below its degree to be an explicit rational zero.
fn exact_polynomial_divides(polynomial: &[Real], factor: &[Real]) -> bool {
    if polynomial.len() < factor.len() || factor.last() != Some(&Real::one()) {
        return false;
    }
    let factor_degree = factor.len() - 1;
    let mut remainder = polynomial.to_vec();
    for degree in (factor_degree..remainder.len()).rev() {
        let coefficient = remainder[degree].clone();
        for (factor_degree_index, factor_coefficient) in factor.iter().enumerate() {
            let index = degree - factor_degree + factor_degree_index;
            remainder[index] = remainder[index].clone() - &coefficient * factor_coefficient;
        }
    }
    remainder[..factor_degree].iter().all(|coefficient| {
        coefficient
            .exact_rational_ref()
            .is_some_and(|coefficient| coefficient.is_zero())
    })
}

/// Constructs one exact represented value from a correlated tensor relation.
///
/// The final tensor axis is the image variable. Every preceding axis matches
/// the source root at the same index, with at least one source required.
/// Replay saved admissions and live payloads in source order. An unresolved
/// STRICT replay gives [`AlgebraicTensorImageStatus::Undecided`] before
/// any substitution. For interval-only sources the caller supplies the
/// isolation proof required by [`AlgebraicRootRepresentation::has_valid_local_evidence`].
/// The caller establishes that the selected tuple's image lies in the supplied
/// isolator. Elimination can also project images of other conjugates. This
/// operation proves uniqueness among projected roots in the owned interval.
/// Without an exact witness a positive-width isolator owns (lower, upper].
/// A supplied witness is checked for incidence, containment and uniqueness.
/// The declared root count must be one. A reached promotion or refinement
/// budget is reported through [`AlgebraicTensorImageStatus::BudgetExhausted`].
/// Refused rows during the input copy, exact substitution or affine
/// expansion give `StorageUnavailable` without counting the failed step.
/// Reduction modulo a source equation also preserves row and work
/// refusals, including after a previous successful elimination.
/// Refused storage during affine identification stops before eliminating
/// the affected axis and preserves the count of prior substitutions.
/// Refusal while removing an independent axis stops before attempting
/// a resultant and leaves the completed count unchanged.
/// A refused constrained resultant reports storage failure and retains
/// the failed elimination report without a partial image. Refusal of the
/// linear output row also keeps the completed count. A work denial observed
/// before publication, including cancellation, withholds the representation.
pub fn represent_algebraic_tensor_image(
    relation: &DenseTensorPolynomial,
    source_roots: &[AlgebraicRootRepresentation],
    image_interval: &IsolatedRootInterval,
) -> AlgebraicTensorImageReport {
    select_tensor_image(
        relation,
        source_roots,
        image_interval,
        IntervalOwnership::Partitioned,
    )
}

/// Eliminate the common source axes, then select one image using the caller's
/// endpoint ownership in both the rational shortcuts and general root count.
pub(crate) fn select_tensor_image(
    relation: &DenseTensorPolynomial,
    source_roots: &[AlgebraicRootRepresentation],
    image_interval: &IsolatedRootInterval,
    ownership: IntervalOwnership,
) -> AlgebraicTensorImageReport {
    if relation.dimensions().len() != source_roots.len() + 1 || source_roots.is_empty() {
        return report(
            AlgebraicTensorImageStatus::InvalidRelationShape,
            0,
            None,
            None,
            "a correlated tensor image requires one source root per non-output axis",
        );
    }
    if let Err(error) =
        crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1)
    {
        return report(
            AlgebraicTensorImageStatus::BudgetExhausted,
            0,
            None,
            None,
            error.to_string(),
        );
    }
    let mut image = construct_tensor_image(relation, source_roots, image_interval, ownership);
    if let Some(error) = crate::work_budget::exhaustion()
        && image.status != AlgebraicTensorImageStatus::BudgetExhausted
    {
        image.status = AlgebraicTensorImageStatus::BudgetExhausted;
        image.representation = None;
        image.message = Some(error.to_string());
    }
    image
}

/// Replay each source before touching the next, substitute certified
/// dependencies, then eliminate and select the image. The caller checks
/// shape and promotion first and observes work denial again on return.
fn construct_tensor_image(
    relation: &DenseTensorPolynomial,
    source_roots: &[AlgebraicRootRepresentation],
    image_interval: &IsolatedRootInterval,
    ownership: IntervalOwnership,
) -> AlgebraicTensorImageReport {
    for source in source_roots {
        if let Some(status) = transform_input_failure(
            &[source],
            AlgebraicTensorImageStatus::InvalidSourceEvidence,
            AlgebraicTensorImageStatus::Undecided,
        ) {
            return report(
                status,
                0,
                None,
                None,
                "tensor-image source evidence did not validate under STRICT",
            );
        }
    }
    let original_source_count = source_roots.len();
    let first_source = &source_roots[0];
    let Some((mut source_roots, mut relation)) = tensor_image_inputs(relation, source_roots) else {
        return unavailable_image_storage(0);
    };
    if let Err(error) = crate::work_budget::check_work() {
        return report(
            AlgebraicTensorImageStatus::BudgetExhausted,
            0,
            None,
            None,
            error.to_string(),
        );
    }
    let has_unresolved_source = source_roots
        .iter()
        .any(|source| source.exact_point_witness().is_none());
    // Exact-value and affine substitutions remove a source axis just as
    // conclusively as a later resultant or certified independence proof.
    // Keep the public count faithful on every early-return path, not only
    // after full construction.
    // Each successful substitution removes exactly one source and its
    // corresponding axis. Indices below are therefore valid and distinct.
    // A declined substitution here means refused storage.
    let mut eliminated_source_count = 0;
    let mut source_index = 0;
    while source_index < source_roots.len() {
        let substitution_value =
            source_roots[source_index]
                .exact_point_witness()
                .and_then(|value| {
                    if has_unresolved_source {
                        Some(value.clone())
                    } else {
                        value.exact_rational_normal_form().map(Real::new)
                    }
                });
        if let Some(value) = substitution_value {
            let Some(substituted) = relation.substitute_axis_value(source_index, &value) else {
                return unavailable_image_storage(eliminated_source_count);
            };
            relation = substituted;
            source_roots.remove(source_index);
            eliminated_source_count += 1;
            continue;
        }
        let mut affine = None;
        for (retained_index, source) in source_roots[..source_index].iter().enumerate() {
            let candidate = if source == &source_roots[source_index] {
                AlgebraicRootAffineRelation {
                    scale: Real::one(),
                    offset: Real::zero(),
                }
            } else {
                match algebraic_root_affine_relation(source, source_roots[source_index]) {
                    Ok(Some(candidate)) => candidate,
                    Err(crate::classification::UncertaintyReason::StorageUnavailable) => {
                        return unavailable_image_storage(eliminated_source_count);
                    }
                    Err(crate::classification::UncertaintyReason::BudgetExhausted) => {
                        return report(
                            AlgebraicTensorImageStatus::BudgetExhausted,
                            eliminated_source_count,
                            None,
                            None,
                            "affine source identification exhausted its work budget",
                        );
                    }
                    _ => continue,
                }
            };
            affine = Some((retained_index, candidate));
            break;
        }
        if let Some((retained_index, affine)) = affine {
            let Some(diagonal) = relation.substitute_affine_axis(
                retained_index,
                source_index,
                &affine.scale,
                &affine.offset,
            ) else {
                return unavailable_image_storage(eliminated_source_count);
            };
            relation = diagonal;
            source_roots.remove(source_index);
            eliminated_source_count += 1;
        } else {
            source_index += 1;
        }
    }
    let Ok(mut constraints): Result<Vec<Vec<Real>>, _> =
        crate::integer_interpolation::reserved_row(source_roots.len())
    else {
        return unavailable_image_storage(eliminated_source_count);
    };
    for (source_index, source) in source_roots.iter().enumerate() {
        if let Some(shared_index) = source_roots[..source_index]
            .iter()
            .position(|prior| prior.polynomial_coefficients == source.polynomial_coefficients)
        {
            // Distinct selected conjugates can retain the same exact carrier
            // even after affine-related axes have been collapsed. Its proved
            // square-free constraint is independent of the selected interval.
            let Ok(constraint) = copy_row(&constraints[shared_index]) else {
                return unavailable_image_storage(eliminated_source_count);
            };
            constraints.push(constraint);
            continue;
        }
        let constraint = match copy_row(&source.polynomial_coefficients)
            .map_err(SturmError::from)
            .and_then(|row| square_free_part(row, PredicatePolicy::STRICT))
        {
            Ok(row) => row,
            Err(SturmError::StorageUnavailable) => {
                return unavailable_image_storage(eliminated_source_count);
            }
            Err(_) => {
                return report(
                    AlgebraicTensorImageStatus::SourceSquareFreeFailed,
                    eliminated_source_count,
                    None,
                    None,
                    "a tensor-image source constraint could not be square-freed exactly",
                );
            }
        };
        constraints.push(compact_exact_coefficients(constraint));
    }
    // Keep every selected source axis canonical from the outset. Repeating
    // this reduction for every still-live source after each resultant avoids
    // degree growth in powers already implied by those source constraints.
    for (axis, constraint) in constraints.iter().enumerate() {
        // A stored power bound strictly below the divisor degree is already
        // its own quotient-ring remainder. Avoid cloning (or zero-padding)
        // the complete dense tensor for that exact no-op.
        if relation
            .dimensions()
            .get(axis)
            .is_some_and(|dimension| *dimension < constraint.len())
        {
            continue;
        }
        if let Classification::Uncertain(reason) =
            relation.reduce_axis_in_place(axis, constraint, PredicatePolicy::STRICT)
        {
            return image_reduction_failure(
                reason,
                eliminated_source_count,
                "a tensor-image source axis could not be reduced in its exact quotient ring",
            );
        }
    }
    relation = normalize_tensor_relation(relation);

    for (source_index, constraint) in constraints.iter().enumerate() {
        // An independent axis preserves the selected zero set without
        // raising the image polynomial to the source constraint degree.
        let removed =
            match relation.remove_independent_axis(0, PredicatePolicy::MAX_REFINEMENT_PRECISION) {
                Classification::Decided(removed) => removed,
                Classification::Uncertain(UncertaintyReason::StorageUnavailable) => {
                    return unavailable_image_storage(eliminated_source_count);
                }
                Classification::Uncertain(UncertaintyReason::BudgetExhausted) => {
                    return report(
                        AlgebraicTensorImageStatus::BudgetExhausted,
                        eliminated_source_count,
                        None,
                        None,
                        "tensor-image independence proof exhausted its work budget",
                    );
                }
                Classification::Uncertain(_) => false,
            };
        if !removed {
            let elimination = resultant_tensor_polynomial_univariate_constraint(
                &relation,
                constraint,
                0,
                PredicatePolicy::MAX_REFINEMENT_PRECISION,
            );
            if elimination.status != TensorConstraintResultantStatus::Constructed {
                let message = elimination.message.clone().unwrap_or_else(|| {
                    "one tensor-image constrained-axis resultant failed".to_owned()
                });
                return AlgebraicTensorImageReport {
                    status: match elimination.status {
                        TensorConstraintResultantStatus::BudgetExhausted => {
                            AlgebraicTensorImageStatus::BudgetExhausted
                        }
                        TensorConstraintResultantStatus::AllocationFailed => {
                            AlgebraicTensorImageStatus::StorageUnavailable
                        }
                        _ => AlgebraicTensorImageStatus::EliminationFailed,
                    },
                    elimination_count: eliminated_source_count,
                    failed_elimination: Some(elimination),
                    representation: None,
                    message: Some(message),
                };
            }
            relation = elimination
                .resultant
                .expect("a constructed tensor resultant retains its polynomial");
        }
        eliminated_source_count += 1;
        relation = normalize_tensor_relation(relation);
        for (axis, remaining_constraint) in constraints.iter().skip(source_index + 1).enumerate() {
            if relation
                .dimensions()
                .get(axis)
                .is_some_and(|dimension| *dimension < remaining_constraint.len())
            {
                continue;
            }
            if let Classification::Uncertain(reason) =
                relation.reduce_axis_in_place(axis, remaining_constraint, PredicatePolicy::STRICT)
            {
                return image_reduction_failure(
                    reason,
                    eliminated_source_count,
                    "a remaining tensor-image source axis could not be reduced in its exact quotient ring",
                );
            }
        }
        relation = normalize_tensor_relation(relation);
    }
    if relation.dimensions().len() != 1 {
        debug_assert_eq!(eliminated_source_count, original_source_count);
        return report(
            AlgebraicTensorImageStatus::InvalidRelationShape,
            original_source_count,
            None,
            None,
            "tensor-image elimination did not leave one output axis",
        );
    }
    debug_assert_eq!(eliminated_source_count, original_source_count);
    let (_, relation_coefficients) = relation.into_parts();
    let polynomial_coefficients =
        match square_free_part(relation_coefficients, PredicatePolicy::STRICT) {
            Ok(row) => row,
            Err(SturmError::StorageUnavailable) => {
                return unavailable_image_storage(original_source_count);
            }
            Err(_) => {
                return report(
                    AlgebraicTensorImageStatus::ImageSquareFreeFailed,
                    original_source_count,
                    None,
                    None,
                    "the final tensor-image eliminant could not be square-freed exactly",
                );
            }
        };
    // Resultant interpolation can retain a large arithmetic DAG even when a
    // coefficient belongs to a small exact field. Rebuild proven bounded
    // normal forms before Sturm replay; every other exact coefficient keeps
    // its original representation and complete predicate fallback.
    let polynomial_coefficients = compact_exact_coefficients(polynomial_coefficients);
    if polynomial_coefficients.len() <= 1 {
        return report(
            AlgebraicTensorImageStatus::ImageSquareFreeFailed,
            original_source_count,
            None,
            None,
            "the final tensor-image eliminant was constant",
        );
    }

    if image_interval.distinct_root_count != 1 {
        return report(
            AlgebraicTensorImageStatus::NonIsolatingImageInterval,
            original_source_count,
            None,
            None,
            "tensor-image selection requires a declared singleton isolator",
        );
    }
    let exact_linear_root = if polynomial_coefficients.len() == 2 {
        crate::policy_division::reciprocal_with_policy(
            &polynomial_coefficients[1],
            PredicatePolicy::STRICT,
        )
        .map(|reciprocal| -polynomial_coefficients[0].clone() * reciprocal)
        .and_then(|root| root.exact_rational_normal_form().map(Real::new))
        .filter(|root| image_interval_contains_candidate(image_interval, root, ownership))
    } else {
        None
    };
    // A nonlinear eliminant can retain exact cardinal roots from conjugate
    // source tuples that are not the authored tuple. Factor the proposed root
    // and certify that its cofactor has no root in the supplied interval;
    // only then is the cardinal candidate the unique possible authored image.
    // Narrow cardinal intervals usually finish in one Horner enclosure, while
    // the exact Sturm fallback rejects intervals containing a foreign root.
    let exact_cardinal_root = if let Some(root) =
        exact_cardinal_root_in_interval(&polynomial_coefficients, image_interval, ownership)
    {
        match cardinal_cofactor_excluded(&polynomial_coefficients, &root, image_interval) {
            Ok(true) => Some(root),
            Err(SturmError::StorageUnavailable) => {
                return unavailable_image_storage(original_source_count);
            }
            Ok(false) | Err(_) => None,
        }
    } else {
        None
    };
    let exact_rational_root = exact_linear_root.or(exact_cardinal_root);
    let interval = if let Some(root) = &exact_rational_root {
        IsolatedRootInterval {
            lower: root.clone(),
            upper: root.clone(),
            exact_root: Some(root.clone()),
            distinct_root_count: 1,
        }
    } else {
        let refinement = refine_interval_with_ownership(
            &polynomial_coefficients,
            image_interval,
            RootIsolationConfig {
                policy: PredicatePolicy::STRICT,
                max_interval_width: None,
                max_refinement_steps: 4,
            },
            ownership,
        );
        let Some(interval) = refinement.refined_interval else {
            let status = if crate::work_budget::exhaustion().is_some() {
                AlgebraicTensorImageStatus::BudgetExhausted
            } else {
                match refinement.status {
                    IsolatedRootRefinementStatus::BudgetExhausted => {
                        AlgebraicTensorImageStatus::BudgetExhausted
                    }
                    IsolatedRootRefinementStatus::StorageUnavailable => {
                        AlgebraicTensorImageStatus::StorageUnavailable
                    }
                    IsolatedRootRefinementStatus::NonUnitIsolation => {
                        AlgebraicTensorImageStatus::NonIsolatingImageInterval
                    }
                    IsolatedRootRefinementStatus::InvalidPolynomial
                    | IsolatedRootRefinementStatus::InvalidInterval => {
                        AlgebraicTensorImageStatus::InvalidTransformedEvidence
                    }
                    IsolatedRootRefinementStatus::Undecided
                    | IsolatedRootRefinementStatus::Refined
                    | IsolatedRootRefinementStatus::ExactRoot => {
                        AlgebraicTensorImageStatus::Undecided
                    }
                }
            };
            return AlgebraicTensorImageReport {
                status,
                elimination_count: original_source_count,
                failed_elimination: None,
                representation: None,
                message: refinement.message,
            };
        };
        interval
    };
    let polynomial_coefficients = if let Some(root) = exact_rational_root {
        let Ok(row) = crate::integer_interpolation::array_row([-root, Real::one()]) else {
            return unavailable_image_storage(original_source_count);
        };
        row
    } else {
        polynomial_coefficients
    };
    let mut representation = AlgebraicRootRepresentation {
        constraint_index: first_source.constraint_index,
        symbol: first_source.symbol,
        interval_index: first_source.interval_index,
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
        return AlgebraicTensorImageReport {
            status: if representation.validation.status == AlgebraicRootValidationStatus::Undecided
            {
                AlgebraicTensorImageStatus::Undecided
            } else {
                AlgebraicTensorImageStatus::InvalidTransformedEvidence
            },
            elimination_count: original_source_count,
            failed_elimination: None,
            representation: Some(representation),
            message: Some("tensor-image representation did not validate under STRICT".to_owned()),
        };
    }
    AlgebraicTensorImageReport {
        status: AlgebraicTensorImageStatus::Transformed,
        elimination_count: original_source_count,
        failed_elimination: None,
        representation: Some(representation),
        message: None,
    }
}

/// Check a proposed eliminant root against the input's bounds and any explicit
/// point witness. Polynomial incidence and uniqueness are proved by the caller.
fn image_interval_contains_candidate(
    interval: &IsolatedRootInterval,
    candidate: &Real,
    ownership: IntervalOwnership,
) -> bool {
    let compare = |left, right| compare_reals(left, right, PredicatePolicy::STRICT).value();
    if let Some(witness) = &interval.exact_root
        && compare(witness, candidate) != Some(std::cmp::Ordering::Equal)
    {
        return false;
    }
    let owns_lower = ownership == IntervalOwnership::Closed || interval.exact_root.is_some();
    let lower = compare(&interval.lower, candidate);
    (lower == Some(std::cmp::Ordering::Less)
        || (owns_lower && lower == Some(std::cmp::Ordering::Equal)))
        && matches!(
            compare(candidate, &interval.upper),
            Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
        )
}

/// A cardinal proposal must divide the eliminant exactly and leave no
/// distinct cofactor root anywhere in the closed image enclosure.
fn cardinal_cofactor_excluded(
    polynomial: &[Real],
    root: &Real,
    interval: &IsolatedRootInterval,
) -> Result<bool, SturmError> {
    let factor = [-root.clone(), Real::one()];
    let (quotient, remainder) =
        divide_for_proof(copy_row(polynomial)?, &factor, PredicatePolicy::STRICT)?;
    if !remainder
        .iter()
        .all(|c| c.exact_rational_ref().is_some_and(|r| r.is_zero()))
    {
        return Ok(false);
    }
    polynomial_has_no_distinct_root_in_closed_interval(
        &quotient,
        &interval.lower,
        &interval.upper,
        PredicatePolicy::STRICT,
    )
}

/// Reduce every remaining source in order, retaining both tag and
/// output axes. Only the caller owns the partially reduced temporary.
fn reduce_tagged_axes(
    relation: &mut DenseTensorPolynomial,
    constraints: &[Vec<Real>],
) -> Result<(), AlgebraicFiberProjectionStatus> {
    for (axis, constraint) in constraints.iter().enumerate() {
        if let Classification::Uncertain(reason) =
            relation.reduce_axis_in_place(axis, constraint, PredicatePolicy::STRICT)
        {
            return Err(match reason {
                UncertaintyReason::StorageUnavailable => {
                    AlgebraicFiberProjectionStatus::StorageUnavailable
                }
                UncertaintyReason::BudgetExhausted => {
                    AlgebraicFiberProjectionStatus::BudgetExhausted
                }
                _ => AlgebraicFiberProjectionStatus::UnsupportedCoefficient,
            });
        }
    }
    Ok(())
}

/// A reduction is preparatory work, so failure retains the previous
/// count and cannot supply a failed resultant or a partial image.
fn image_reduction_failure(
    reason: UncertaintyReason,
    count: usize,
    message: &'static str,
) -> AlgebraicTensorImageReport {
    let status = match reason {
        UncertaintyReason::StorageUnavailable => return unavailable_image_storage(count),
        UncertaintyReason::BudgetExhausted => AlgebraicTensorImageStatus::BudgetExhausted,
        _ => AlgebraicTensorImageStatus::SourceSquareFreeFailed,
    };
    report(status, count, None, None, message)
}

/// A failed proof row supplies no image and no failed resultant.
/// Preserve the number of axes already eliminated without allocating a message.
fn unavailable_image_storage(elimination_count: usize) -> AlgebraicTensorImageReport {
    AlgebraicTensorImageReport {
        status: AlgebraicTensorImageStatus::StorageUnavailable,
        elimination_count,
        failed_elimination: None,
        representation: None,
        message: None,
    }
}

/// Recovers a selected cardinal image without using approximation as proof,
/// leaving every other algebraic image on the unchanged exact isolator path.
fn exact_cardinal_root_in_interval(
    polynomial_coefficients: &[Real],
    interval: &IsolatedRootInterval,
    ownership: IntervalOwnership,
) -> Option<Real> {
    // These three coordinates dominate canonical CAD frames and need no
    // approximate proposal or rational-root factorization. Other rational
    // images retain their complete algebraic isolator.
    for candidate in [Real::zero(), Real::from(-1_i8), Real::one()] {
        let value = polynomial_coefficients
            .iter()
            .rev()
            .fold(Real::zero(), |value, coefficient| {
                value * &candidate + coefficient
            });
        if !value
            .exact_rational_ref()
            .is_some_and(|value| value.is_zero())
        {
            continue;
        }
        if image_interval_contains_candidate(interval, &candidate, ownership) {
            return Some(candidate);
        }
    }
    None
}

/// Screen optional candidates using finite binary64 Horner values for both
/// the polynomial and its absolute coefficient scale. A residual larger than
/// 1e-9 times that scale skips the candidate. Neither outcome certifies a
/// sign or root. Acceptance still requires exact replay, and skipping a
/// proposal leaves the original algebraic carrier available.
fn polynomial_clearly_nonzero_at(coefficients: &[f64], x: f64) -> bool {
    let (mut value, mut scale) = (0.0_f64, 0.0_f64);
    for coefficient in coefficients.iter().rev() {
        value = value * x + coefficient;
        scale = scale * x.abs() + coefficient.abs();
    }
    value.is_finite() && scale.is_finite() && value.abs() > 1e-9 * scale
}

/// Finite `f64` images of exact coefficients, when every one has one.
fn finite_coefficient_images(coefficients: &[Real]) -> Option<Vec<f64>> {
    coefficients
        .iter()
        .map(|coefficient| coefficient.to_f64_lossy().filter(|value| value.is_finite()))
        .collect()
}

/// Propose rationals near the floating midpoint up to the denominator cap.
/// Check containment in the closed bounds and exact polynomial incidence.
/// The caller still checks ownership of the selected root.
fn exact_bounded_denominator_root_in_interval(
    polynomial_coefficients: &[Real],
    interval: &IsolatedRootInterval,
    max_denominator: i64,
) -> Option<Real> {
    let lower = interval.lower.to_f64_lossy()?;
    let upper = interval.upper.to_f64_lossy()?;
    if !lower.is_finite() || !upper.is_finite() {
        return None;
    }
    let midpoint = lower / 2.0 + upper / 2.0;
    let screen = finite_coefficient_images(polynomial_coefficients);
    for denominator in 1..=max_denominator {
        let numerator = (midpoint * denominator as f64).round();
        if !numerator.is_finite() || numerator < i64::MIN as f64 || numerator > i64::MAX as f64 {
            continue;
        }
        let rational = hyperreal::Rational::fraction(numerator as i64, denominator as u64).ok()?;
        let candidate = Real::new(rational);
        if candidate
            .to_f64_lossy()
            .is_none_or(|candidate| candidate < lower || candidate > upper)
        {
            continue;
        }
        if let Some(images) = &screen
            && candidate
                .to_f64_lossy()
                .is_some_and(|candidate| polynomial_clearly_nonzero_at(images, candidate))
        {
            continue;
        }
        if !matches!(
            compare_reals(&interval.lower, &candidate, PredicatePolicy::STRICT).value(),
            Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
        ) || !matches!(
            compare_reals(&candidate, &interval.upper, PredicatePolicy::STRICT).value(),
            Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
        ) {
            continue;
        }
        let value = polynomial_coefficients
            .iter()
            .rev()
            .fold(Real::zero(), |value, coefficient| {
                value * &candidate + coefficient
            });
        if value
            .exact_rational_ref()
            .is_some_and(|value| value.is_zero())
        {
            return Some(candidate);
        }
    }
    None
}

/// Substitution changes the live axes, never the original selections.
/// Reserve the active list and both tensor rows before reducing rational
/// content. An affine substitution can obscure this common scale.
/// Return `None` if any of the three input rows cannot be reserved.
fn tensor_image_inputs<'a>(
    relation: &DenseTensorPolynomial,
    sources: &'a [AlgebraicRootRepresentation],
) -> Option<(Vec<&'a AlgebraicRootRepresentation>, DenseTensorPolynomial)> {
    let mut active = crate::integer_interpolation::reserved_row(sources.len()).ok()?;
    active.extend(sources.iter());
    let copy = crate::tensor_support::try_clone_dense_tensor(relation)?;
    Some((active, normalize_tensor_relation(copy)))
}

// Compact between eliminations, before their arithmetic history reaches the
// square-free/GCD and Sturm kernels. This is an optional exact reduction, not a
// restriction of the polynomial's coefficient field.
/// Remove common rational content where an exact primitive integer representative
/// exists. All other coefficient fields retain their original relation.
fn normalize_tensor_relation(polynomial: DenseTensorPolynomial) -> DenseTensorPolynomial {
    let (dimensions, coefficients) = polynomial.into_parts();
    let coefficients = compact_exact_coefficients(coefficients);
    // These tensors describe zero sets. Clear one common rational scale
    // before the next norm can raise that irrelevant content to another power.
    let normalized = crate::integer_interpolation::primitive_integer_polynomial(&coefficients);
    DenseTensorPolynomial::try_new(dimensions, normalized.unwrap_or(coefficients))
        .expect("normalizing tensor coefficients preserves its validated shape")
}

/// Preserve the completed axis count and any available evidence with a diagnostic.
fn report(
    status: AlgebraicTensorImageStatus,
    elimination_count: usize,
    failed_elimination: Option<TensorConstraintResultantReport>,
    representation: Option<AlgebraicRootRepresentation>,
    message: impl Into<String>,
) -> AlgebraicTensorImageReport {
    AlgebraicTensorImageReport {
        status,
        elimination_count,
        failed_elimination,
        representation,
        message: Some(message.into()),
    }
}

/// Regression fixtures for conjugate selection, exact compaction, elimination and typed exhaustion.
#[cfg(test)]
mod tests {
    use super::*;
    use hyperreal::Real;

    use crate::algebraic::{
        AlgebraicRootAffineTransformStatus, AlgebraicRootValidationReport,
        AlgebraicRootValidationStatus, represented_root_sign, transform_algebraic_root_affine,
    };
    use crate::symbolic::SymbolId;

    /// Lift a signed fixture integer into the exact coefficient field.
    fn real(value: i64) -> Real {
        Real::from(value)
    }

    /// Select positive √n in (1,n] for fixture integers n > 1 without storing its point value.
    fn square_root(square: i64) -> AlgebraicRootRepresentation {
        AlgebraicRootRepresentation {
            constraint_index: square as usize,
            symbol: SymbolId(square as u32),
            interval_index: 0,
            polynomial_coefficients: vec![-real(square), Real::zero(), Real::one()],
            interval: IsolatedRootInterval {
                lower: Real::one(),
                upper: real(square),
                exact_root: None,
                distinct_root_count: 1,
            },
            validation: AlgebraicRootValidationReport {
                status: AlgebraicRootValidationStatus::Valid,
                message: None,
            },
        }
    }

    /// Give an integer its monic linear polynomial and singleton selector.
    fn exact_root(value: i64) -> AlgebraicRootRepresentation {
        AlgebraicRootRepresentation {
            constraint_index: value.unsigned_abs() as usize,
            symbol: SymbolId(value.unsigned_abs() as u32),
            interval_index: 0,
            polynomial_coefficients: vec![real(-value), Real::one()],
            interval: IsolatedRootInterval {
                lower: real(value),
                upper: real(value),
                exact_root: Some(real(value)),
                distinct_root_count: 1,
            },
            validation: AlgebraicRootValidationReport {
                status: AlgebraicRootValidationStatus::Valid,
                message: None,
            },
        }
    }

    /// Retain the quadratic equation together with the explicit positive square root.
    fn exact_square_root(square: i64) -> AlgebraicRootRepresentation {
        let mut root = square_root(square);
        let value = real(square).sqrt().expect("a positive integer has a root");
        root.interval = IsolatedRootInterval {
            lower: value.clone(),
            upper: value.clone(),
            exact_root: Some(value),
            distinct_root_count: 1,
        };
        root
    }

    /// Locate a coefficient from its in-range power tuple using last-axis-fastest storage.
    fn flat_index(dimensions: &[usize], exponents: &[usize]) -> usize {
        dimensions
            .iter()
            .zip(exponents)
            .fold(0, |index, (dimension, exponent)| {
                index * dimension + exponent
            })
    }

    /// Accept zero only while it satisfies the proposed image polynomial inside the isolator.
    #[test]
    fn exact_small_rational_image_candidates_require_exact_replay() {
        let tenth = (Real::one() / real(10)).unwrap();
        let interval = IsolatedRootInterval {
            lower: -tenth.clone(),
            upper: tenth,
            exact_root: None,
            distinct_root_count: 1,
        };
        // z(z^2-2) has the selected rational root zero inside the isolator.
        assert_eq!(
            exact_cardinal_root_in_interval(
                &[Real::zero(), real(-2), Real::zero(), Real::one()],
                &interval,
                IntervalOwnership::Partitioned,
            ),
            Some(Real::zero()),
        );
        // The same candidate hint must not be accepted without exact
        // polynomial incidence.
        assert_eq!(
            exact_cardinal_root_in_interval(
                &[Real::one(), real(-2), Real::zero(), Real::one()],
                &interval,
                IntervalOwnership::Partitioned,
            ),
            None,
        );
    }

    /// A retained rational root has an exact linear equation regardless of its
    /// denominator or the width of the upstream isolator.
    #[test]
    fn compaction_reuses_a_witness_outside_the_rational_proposal_search() {
        // (1009x−1)(x²+1) has only one real root, so a wide box is legitimate.
        let witness = (Real::one() / real(1009)).unwrap();
        let mut root = exact_root(17);
        root.interval_index = 5;
        root.polynomial_coefficients = [-1, 1009, -1, 1009].map(real).into();
        root.interval.lower = real(-40);
        root.interval.upper = real(2);
        root.interval.exact_root = Some(witness.clone());
        let compact = compact_algebraic_root_low_degree_witness(&root)
            .expect("the stored exact witness already selects the rational root");
        assert_eq!(
            compact.polynomial_coefficients,
            vec![-witness.clone(), Real::one()]
        );
        assert_eq!(compact.interval.lower, witness);
        assert_eq!(compact.interval.upper, witness);
        assert_eq!(compact.exact_point_witness(), Some(&witness));

        assert_eq!(compact.symbol, root.symbol);
        assert_eq!(compact.constraint_index, root.constraint_index);
        assert_eq!(compact.interval_index, root.interval_index);

        for constant_equation in [vec![], vec![Real::zero()], vec![Real::one()]] {
            let mut invalid = root.clone();
            invalid.polynomial_coefficients = constant_equation;
            assert!(compact_algebraic_root_low_degree_witness(&invalid).is_none());
        }
        root.interval.exact_root = Some(Real::one());
        assert!(compact_algebraic_root_low_degree_witness(&root).is_none());
    }

    /// Recover both roots of translated and scaled quadratics in wide and narrow isolators, preserving provenance.
    #[test]
    fn selected_low_degree_witness_does_not_depend_on_interval_precision() {
        for denominator in [11, 13, 17, 1009] {
            let square = (Real::one() / real(denominator)).unwrap();
            let radius = square.clone().sqrt().unwrap();
            for center in [real(0), real(2)] {
                for gauge in [real(-3), Real::one()] {
                    for positive in [false, true] {
                        let expected = if positive {
                            &center + &radius
                        } else {
                            &center - &radius
                        };
                        let epsilon = (Real::one() / real(1024)).unwrap();
                        for (lower, upper) in [
                            if positive {
                                (center.clone(), &center + Real::one())
                            } else {
                                (&center - Real::one(), center.clone())
                            },
                            (&expected - &epsilon, &expected + &epsilon),
                        ] {
                            let root = AlgebraicRootRepresentation {
                                constraint_index: 7,
                                symbol: SymbolId(19),
                                interval_index: usize::from(positive),
                                polynomial_coefficients: vec![
                                    &gauge * (&center * &center - &square),
                                    real(-2) * &gauge * &center,
                                    gauge.clone(),
                                ],
                                interval: IsolatedRootInterval {
                                    lower,
                                    upper,
                                    exact_root: None,
                                    distinct_root_count: 1,
                                },
                                validation: AlgebraicRootValidationReport {
                                    status: AlgebraicRootValidationStatus::Valid,
                                    message: None,
                                },
                            };
                            let compact = compact_algebraic_root_low_degree_witness(&root).expect(
                                "the original quadratic supplies its exact selected witness",
                            );
                            assert_eq!(compact.exact_point_witness(), Some(&expected));
                            assert_eq!(
                                compact.polynomial_coefficients,
                                root.polynomial_coefficients
                            );
                            assert_eq!(compact.constraint_index, root.constraint_index);
                            assert_eq!(compact.symbol, root.symbol);
                            assert_eq!(compact.interval_index, root.interval_index);
                            assert_eq!(
                                validate_algebraic_root_representation(
                                    &compact,
                                    PredicatePolicy::STRICT
                                )
                                .status,
                                AlgebraicRootValidationStatus::Valid
                            );
                        }
                    }
                }
            }
        }
    }

    /// Select linear and quadratic roots over exact radical coefficients and distinguish the two sheets by a point witness.
    #[test]
    fn selected_low_degree_witness_accepts_exact_nonrational_coefficients() {
        let sqrt_two = real(2).sqrt().unwrap();
        for (polynomial, expected, lower, upper) in [
            (
                vec![-Real::one(), real(1009)],
                (Real::one() / real(1009)).unwrap(),
                real(0),
                real(1),
            ),
            (
                vec![-sqrt_two.clone(), real(3)],
                (&sqrt_two / real(3)).unwrap(),
                real(0),
                real(1),
            ),
            (
                vec![-sqrt_two.clone(), Real::zero(), Real::one()],
                sqrt_two.sqrt().unwrap(),
                real(1),
                real(2),
            ),
        ] {
            let root = AlgebraicRootRepresentation {
                constraint_index: 3,
                symbol: SymbolId(23),
                interval_index: 0,
                polynomial_coefficients: polynomial,
                interval: IsolatedRootInterval {
                    lower,
                    upper,
                    exact_root: None,
                    distinct_root_count: 1,
                },
                validation: AlgebraicRootValidationReport {
                    status: AlgebraicRootValidationStatus::Valid,
                    message: None,
                },
            };
            let compact = compact_algebraic_root_low_degree_witness(&root)
                .expect("an exact scalar coefficient need not have a rational payload");
            assert_eq!(compact.exact_point_witness(), Some(&expected));
            assert_eq!(
                validate_algebraic_root_representation(&compact, PredicatePolicy::STRICT).status,
                AlgebraicRootValidationStatus::Valid
            );
        }
        let mut ambiguous = square_root(2);
        ambiguous.interval.lower = real(-2);
        ambiguous.interval.upper = real(2);
        assert!(
            compact_algebraic_root_low_degree_witness(&ambiguous).is_none(),
            "an unvalidated two-root interval cannot select either sign"
        );
        for witness in [real(2).sqrt().unwrap(), -real(2).sqrt().unwrap()] {
            ambiguous.interval.exact_root = Some(witness.clone());
            let compact = compact_algebraic_root_low_degree_witness(&ambiguous)
                .expect("an existing point witness retains its selected branch");
            assert_eq!(compact.exact_point_witness(), Some(&witness));
        }
    }

    /// Collapse repeated rational roots and check which boundary root a positive-width selector owns.
    #[test]
    fn selected_quadratic_witness_preserves_repeated_and_endpoint_roots() {
        for (polynomial, expected, lower, upper) in [
            (vec![real(4), real(-4), real(1)], real(2), real(1), real(3)),
            (vec![real(4), real(-4), real(1)], real(2), real(2), real(2)),
            (vec![real(0), real(-2), real(1)], real(0), real(-1), real(0)),
            (vec![real(0), real(-2), real(1)], real(2), real(1), real(2)),
            (vec![real(0), real(-2), real(1)], real(2), real(0), real(2)),
            (vec![real(0), real(1)], real(0), real(-1), real(0)),
        ] {
            let mut root = exact_root(2);
            root.polynomial_coefficients = polynomial;
            root.interval = IsolatedRootInterval {
                lower,
                upper,
                exact_root: None,
                distinct_root_count: 1,
            };
            let compact = compact_algebraic_root_low_degree_witness(&root)
                .expect("a single owned root may be repeated, an upper endpoint or a singleton");
            assert_eq!(compact.exact_point_witness(), Some(&expected));
            assert_eq!(
                compact.polynomial_coefficients,
                vec![-expected, Real::one()]
            );
        }
        let mut excluded = exact_root(0);
        excluded.polynomial_coefficients = vec![real(0), real(-2), real(1)];
        excluded.interval.upper = Real::one();
        assert!(compact_algebraic_root_low_degree_witness(&excluded).is_some());
        excluded.interval.exact_root = None;
        assert!(
            compact_algebraic_root_low_degree_witness(&excluded).is_none(),
            "a root only at an unwitnessed lower endpoint is not owned"
        );
    }

    /// Reduce an axis modulo the linear factor recovered from a scaled square with rational root.
    #[test]
    fn selected_rational_quadratic_witness_eliminates_its_tensor_axis() {
        let third = (Real::one() / real(3)).unwrap();
        let small = (Real::one() / real(1009)).unwrap();
        for witness in [Real::zero(), third.clone(), -third, small] {
            for gauge in [Real::one(), real(-2), real(2).sqrt().unwrap()] {
                let epsilon = (Real::one() / real(10000)).unwrap();
                let mut root = exact_root(0);
                root.polynomial_coefficients = vec![
                    &gauge * &witness * &witness,
                    real(-2) * &gauge * &witness,
                    gauge,
                ];
                root.interval = IsolatedRootInterval {
                    lower: &witness - &epsilon,
                    upper: &witness + epsilon,
                    exact_root: None,
                    distinct_root_count: 1,
                };
                let compact = compact_algebraic_root_low_degree_witness(&root)
                    .expect("the repeated rational root has a unique exact point witness");
                assert_eq!(compact.exact_point_witness(), Some(&witness));
                assert_eq!(compact.constraint_index, root.constraint_index);
                assert_eq!(compact.symbol, root.symbol);
                assert_eq!(compact.interval_index, root.interval_index);
                let polynomial = DenseTensorPolynomial::from_axis_polynomial(
                    2,
                    1,
                    &[-witness.clone(), Real::one()],
                )
                .unwrap();
                let reduced = polynomial
                    .reduce_axis_modulo(
                        1,
                        &compact.polynomial_coefficients,
                        PredicatePolicy::STRICT,
                    )
                    .unwrap();
                assert_eq!(reduced.dimensions(), &[1, 1]);
                assert_eq!(reduced.coefficients(), &[Real::zero()]);
                assert_eq!(
                    validate_algebraic_root_representation(&compact, PredicatePolicy::STRICT)
                        .status,
                    AlgebraicRootValidationStatus::Valid
                );
            }
        }
    }

    /// Recover the linear factor for 1/2 and decline it when a changed constant destroys incidence.
    #[test]
    fn selected_root_rational_compaction_requires_exact_replay() {
        let half = (Real::one() / real(2)).unwrap();
        let eighth = (Real::one() / real(8)).unwrap();
        let root = AlgebraicRootRepresentation {
            constraint_index: 7,
            symbol: SymbolId(11),
            interval_index: 0,
            polynomial_coefficients: vec![real(2), real(-4), real(-1), real(2)],
            interval: IsolatedRootInterval {
                lower: &half - &eighth,
                upper: &half + eighth,
                exact_root: None,
                distinct_root_count: 1,
            },
            validation: AlgebraicRootValidationReport {
                status: AlgebraicRootValidationStatus::Valid,
                message: None,
            },
        };
        let compact = compact_algebraic_root_low_degree_witness(&root)
            .expect("the selected half root must compact exactly");
        assert_eq!(compact.interval.exact_root, Some(half.clone()));
        assert_eq!(compact.polynomial_coefficients, vec![-half, Real::one()]);

        let mut nonroot = root;
        nonroot.polynomial_coefficients[0] = real(1);
        assert!(compact_algebraic_root_low_degree_witness(&nonroot).is_none());
    }

    /// Select the negative root of x²−3/4 and decline the proposed factor after perturbing the cubic.
    #[test]
    fn selected_root_quadratic_compaction_requires_exact_factor() {
        let three_quarters = (real(3) / real(4)).unwrap();
        let root = AlgebraicRootRepresentation {
            constraint_index: 7,
            symbol: SymbolId(12),
            interval_index: 0,
            polynomial_coefficients: vec![real(3), real(-6), real(-4), real(8)],
            interval: IsolatedRootInterval {
                lower: real(-1),
                upper: -three_quarters.clone(),
                exact_root: None,
                distinct_root_count: 1,
            },
            validation: AlgebraicRootValidationReport {
                status: AlgebraicRootValidationStatus::Valid,
                message: None,
            },
        };
        let compact = compact_algebraic_root_low_degree_witness(&root)
            .expect("the selected negative square root must compact exactly");
        assert_eq!(
            compact.polynomial_coefficients,
            vec![-three_quarters, Real::zero(), Real::one()]
        );
        assert_eq!(
            compact.exact_point_witness(),
            Some(&(-((real(3) / real(4)).unwrap().sqrt().unwrap())))
        );

        // At either proposed root the new remainder is exactly 2^-80.
        // The coefficient images still describe the unperturbed cubic.
        let mut shifted = root.clone();
        shifted.polynomial_coefficients[0] = real(3) + real(2).powi_i64(-80).unwrap();
        assert_eq!(shifted.polynomial_coefficients[0].to_f64_lossy(), Some(3.0));
        assert_eq!(
            validate_algebraic_root_representation(&shifted, PredicatePolicy::STRICT).status,
            AlgebraicRootValidationStatus::Valid
        );
        assert!(!exact_polynomial_divides(
            &shifted.polynomial_coefficients,
            &compact.polynomial_coefficients
        ));
        assert!(compact_algebraic_root_low_degree_witness(&shifted).is_none());

        let mut nonfactor = root;
        nonfactor.polynomial_coefficients[0] = real(4);
        assert!(compact_algebraic_root_low_degree_witness(&nonfactor).is_none());
    }

    /// Extract both sheets of a translated quadratic from degree eight and reject a nonfactor and an excluded endpoint.
    #[test]
    fn translated_quadratic_compaction_preserves_selected_factor_and_ownership() {
        let q = |n, d| (real(n) / real(d)).unwrap();
        // Four different quadratic factors share a translated center. The
        // original degree-eight eliminant must not follow the selected root
        // into every later tensor product.
        for center in [q(1, 2), q(-7, 3)] {
            let factor = |radius_squared: &Real| {
                vec![
                    &center * &center - radius_squared,
                    real(-2) * &center,
                    Real::one(),
                ]
            };
            let mut polynomial = vec![Real::one()];
            for radius_squared in [q(3, 16), q(5, 16), q(7, 16), q(11, 16)] {
                let next = factor(&radius_squared);
                let mut product = vec![Real::zero(); polynomial.len() + next.len() - 1];
                for (i, a) in polynomial.iter().enumerate() {
                    for (j, b) in next.iter().enumerate() {
                        product[i + j] += a * b;
                    }
                }
                polynomial = product;
            }
            for branch in [-1, 1] {
                let (lo, hi) = if branch < 0 {
                    (q(-7, 16), q(-3, 8))
                } else {
                    (q(3, 8), q(7, 16))
                };
                let mut root = AlgebraicRootRepresentation {
                    constraint_index: 7,
                    symbol: SymbolId(12),
                    interval_index: usize::from(branch > 0),
                    polynomial_coefficients: polynomial.clone(),
                    interval: IsolatedRootInterval {
                        lower: &center + lo,
                        upper: &center + hi,
                        exact_root: None,
                        distinct_root_count: 1,
                    },
                    validation: AlgebraicRootValidationReport {
                        status: AlgebraicRootValidationStatus::Valid,
                        message: None,
                    },
                };
                let compact = compact_algebraic_root_low_degree_witness(&root)
                    .expect("the translated factor must be recovered with exact evidence");
                assert_eq!(compact.polynomial_coefficients, factor(&q(3, 16)));
                let witness = &center + real(branch) * q(3, 16).sqrt().unwrap();
                assert_eq!(compact.exact_point_witness(), Some(&witness));
                assert_eq!(compact.constraint_index, root.constraint_index);
                assert_eq!(compact.symbol, root.symbol);
                assert_eq!(compact.interval_index, root.interval_index);
                assert_eq!(
                    validate_algebraic_root_representation(&compact, PredicatePolicy::STRICT)
                        .status,
                    AlgebraicRootValidationStatus::Valid,
                );
                let mut perturbed = root.clone();
                perturbed.polynomial_coefficients[0] += q(1, 1_048_576);
                assert_eq!(
                    validate_algebraic_root_representation(&perturbed, PredicatePolicy::STRICT)
                        .status,
                    AlgebraicRootValidationStatus::Valid,
                );
                assert!(compact_algebraic_root_low_degree_witness(&perturbed).is_none());
                // The same root is not owned when it is only the excluded
                // lower endpoint of a non-singleton isolator.
                root.interval.lower = witness;
                assert!(compact_algebraic_root_low_degree_witness(&root).is_none());
            }
        }
    }

    /// Construct the relation z − c − Σxᵢ on the source axes followed by the output axis.
    fn sum_relation(count: usize, constant: Real) -> DenseTensorPolynomial {
        let dimensions = vec![2; count + 1];
        let mut coefficients = vec![Real::zero(); dimensions.iter().product()];
        coefficients[0] = -constant;
        for axis in 0..count {
            let mut exponent = vec![0; count + 1];
            exponent[axis] = 1;
            coefficients[flat_index(&dimensions, &exponent)] = -Real::one();
        }
        let mut exponent = vec![0; count + 1];
        exponent[count] = 1;
        coefficients[flat_index(&dimensions, &exponent)] = Real::one();
        DenseTensorPolynomial::try_new(dimensions, coefficients).unwrap()
    }

    /// Build (x−y)(8t³−1), whose fiber is target-wide when the two source values coincide.
    fn opposite_conjugate_cubic_fiber_relation() -> DenseTensorPolynomial {
        // (x - y) * (8 t^3 - 1). The selected tuple
        // (sqrt(2), -sqrt(2)) owns one cubic fiber, while the two foreign
        // tuples x=y make the ordinary sequential norm identically zero.
        let dimensions = vec![2, 2, 4];
        let mut coefficients = vec![Real::zero(); dimensions.iter().product()];
        for (exponents, coefficient) in [
            ([1, 0, 0], real(-1)),
            ([1, 0, 3], real(8)),
            ([0, 1, 0], Real::one()),
            ([0, 1, 3], real(-8)),
        ] {
            coefficients[flat_index(&dimensions, &exponents)] = coefficient;
        }
        DenseTensorPolynomial::try_new(dimensions, coefficients).unwrap()
    }

    /// Check the coefficients of (z−√7)³−√5 after an exact arithmetic chain and retain the source identifiers.
    #[test]
    fn tensor_images_replay_nonrational_coefficients_after_repeated_arithmetic() {
        let sqrt_five = real(5).sqrt().unwrap();
        let sqrt_seven = real(7).sqrt().unwrap();
        let mut shift = sqrt_seven.clone();
        let divisor = &sqrt_five + Real::one();
        for _ in 0..8 {
            shift = (((&shift + Real::one()) * &divisor - &divisor) / &divisor).unwrap();
        }
        let source = AlgebraicRootRepresentation {
            constraint_index: 23,
            symbol: SymbolId(29),
            interval_index: 0,
            polynomial_coefficients: vec![-sqrt_five.clone(), real(0), real(0), real(1)],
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
        };
        let relation = sum_relation(1, shift);
        let interval = IsolatedRootInterval {
            lower: real(3),
            upper: real(4),
            exact_root: None,
            distinct_root_count: 1,
        };
        let report = represent_algebraic_tensor_image(&relation, &[source], &interval);
        assert_eq!(report.status, AlgebraicTensorImageStatus::Transformed);
        let represented = report.representation.unwrap();
        // (y - sqrt(7))^3 - sqrt(5), retaining its selected real root.
        let expected = [
            -real(7) * &sqrt_seven - sqrt_five,
            real(21),
            -real(3) * sqrt_seven,
            Real::one(),
        ];
        assert_eq!(represented.polynomial_coefficients.len(), expected.len());
        for (actual, expected) in represented.polynomial_coefficients.iter().zip(expected) {
            assert_eq!(
                (actual - expected).quadratic_tower_sign(),
                Some(hyperreal::RealSign::Zero),
            );
        }
        assert_eq!(
            validate_algebraic_root_representation(&represented, PredicatePolicy::STRICT).status,
            AlgebraicRootValidationStatus::Valid,
        );
        assert_eq!(represented.constraint_index, 23);
        assert_eq!(represented.symbol, SymbolId(29));
    }

    /// Scale a radical sum relation by a large rational or its negative reciprocal and compare its normalized eliminant.
    #[test]
    fn tensor_images_remove_irrelevant_wide_rational_content() {
        let sources = [exact_square_root(2), exact_square_root(3)];
        let interval = IsolatedRootInterval {
            lower: real(3),
            upper: real(4),
            exact_root: None,
            distinct_root_count: 1,
        };
        let expected =
            represent_algebraic_tensor_image(&sum_relation(2, Real::zero()), &sources, &interval)
                .representation
                .unwrap()
                .polynomial_coefficients;
        let large = Real::from(2).powi_i64(4096).unwrap() + real(17);
        for scale in [large.clone(), -large.inverse_ref().unwrap()] {
            let relation = sum_relation(2, Real::zero()).scale(&scale).unwrap();
            let result = represent_algebraic_tensor_image(&relation, &sources, &interval);
            assert_eq!(result.status, AlgebraicTensorImageStatus::Transformed);
            let root = result.representation.unwrap();
            assert_eq!(root.polynomial_coefficients.len(), expected.len());
            assert!(root.polynomial_coefficients.iter().zip(&expected).all(
                |(actual, expected)| {
                    compare_reals(actual, expected, PredicatePolicy::STRICT).value()
                        == Some(std::cmp::Ordering::Equal)
                }
            ));
            assert_eq!(
                validate_algebraic_root_representation(&root, PredicatePolicy::STRICT).status,
                AlgebraicRootValidationStatus::Valid,
            );
        }
    }

    /// Check tag placement at ranks three through six against explicit subtraction and squaring.
    #[test]
    fn direct_tag_difference_square_matches_tensor_arithmetic() {
        assert!(squared_tag_difference_tensor(3, 0).is_none());
        assert!(squared_tag_difference_tensor(3, 3).is_none());
        for rank in 3..=6 {
            let tag_axis = rank - 2;
            let tag = DenseTensorPolynomial::from_axis_polynomial(
                rank,
                tag_axis,
                &[Real::zero(), Real::one()],
            )
            .unwrap();
            let source =
                DenseTensorPolynomial::from_axis_polynomial(rank, 0, &[Real::zero(), Real::one()])
                    .unwrap();
            let difference = tag.subtract(&source).unwrap();
            assert_eq!(
                squared_tag_difference_tensor(rank, tag_axis).unwrap(),
                difference.multiply(&difference).unwrap()
            );
        }
    }

    /// Transpose a rectangular coefficient grid into the primitive fiber and reject inconsistent dimensions.
    #[test]
    fn flat_first_parameter_handoff_matches_public_primitive_component() {
        let rows = vec![
            vec![real(1), real(2), Real::zero(), real(1)],
            vec![Real::zero(), real(1), real(1), Real::zero()],
            vec![real(1), Real::zero(), Real::zero(), real(1)],
        ];
        let expected = crate::curve_resultant::primitive_bivariate_fiber_component_exact(
            &BivariatePolynomial::new(rows.clone()),
            CurveResultantParameter::First,
        );
        let flat = rows.into_iter().flatten().collect();
        assert_eq!(
            primitive_first_parameter_component_from_flat_rows(3, 4, flat).unwrap(),
            expected.unwrap()
        );
        assert_eq!(
            primitive_first_parameter_component_from_flat_rows(0, 4, Vec::new()),
            Err(SturmError::Undecided)
        );
        assert_eq!(
            primitive_first_parameter_component_from_flat_rows(2, 2, vec![Real::one()]),
            Err(SturmError::Undecided)
        );
    }

    /// Retain t=1/2 when equal conjugates have a target-wide fiber, including repeated source constraints.
    #[test]
    fn tagged_norm_projects_nonzero_selected_fiber_past_foreign_wide_components() {
        let positive = square_root(2);
        let mut negative = positive.clone();
        negative.constraint_index = 3;
        negative.symbol = SymbolId(3);
        negative.interval = IsolatedRootInterval {
            lower: real(-2),
            upper: real(-1),
            exact_root: None,
            distinct_root_count: 1,
        };
        negative.validation =
            validate_algebraic_root_representation(&negative, PredicatePolicy::STRICT);
        assert!(negative.is_valid());

        let relation = opposite_conjugate_cubic_fiber_relation();
        let sources = [positive, negative];
        let report = project_selected_tensor_fiber_via_tagged_norm(&relation, &sources);
        assert_eq!(report.status, AlgebraicFiberProjectionStatus::Constructed);
        assert!(report.coefficients.len() > 1);
        assert!(report.coefficients.iter().any(|coefficient| {
            coefficient
                .exact_rational_ref()
                .is_none_or(|coefficient| !coefficient.is_zero())
        }));
        let half = (Real::one() / real(2)).unwrap();
        let value = report
            .coefficients
            .iter()
            .rev()
            .fold(Real::zero(), |value, coefficient| {
                value * &half + coefficient
            });
        assert!(
            value
                .exact_rational_ref()
                .is_some_and(|value| value.is_zero())
        );

        let mut repeated_sources = sources;
        let repeated_sqrt_two = vec![
            real(-8),
            Real::zero(),
            real(12),
            Real::zero(),
            real(-6),
            Real::zero(),
            Real::one(),
        ];
        for source in &mut repeated_sources {
            source.polynomial_coefficients = repeated_sqrt_two.clone();
        }
        assert_eq!(
            project_selected_tensor_fiber_via_tagged_norm(&relation, &repeated_sources),
            report
        );
    }

    /// The first tensor square can exhaust coefficient growth before any source
    /// elimination. Retry the same tagged relation and replay its known target.
    #[test]
    fn tagged_projection_reports_an_exhausted_tensor_square() {
        use crate::work_budget::{WorkKind, with_coefficient_bit_limit};
        let source = square_root(2);
        let coefficient = real(1_i64 << 20);
        let relation = DenseTensorPolynomial::try_new(
            vec![2, 2],
            vec![
                Real::zero(),
                Real::one(),
                -coefficient.clone(),
                Real::zero(),
            ],
        )
        .unwrap();
        let run = || {
            project_selected_tensor_fiber_via_tagged_norm(&relation, std::slice::from_ref(&source))
        };
        let denied = with_coefficient_bit_limit(32, || {
            let report = run();
            assert_eq!(
                report.status,
                AlgebraicFiberProjectionStatus::BudgetExhausted
            );
            assert!(report.coefficients.is_empty());
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::CoefficientGrowth
        );
        let retry = with_coefficient_bit_limit(4096, run).result.unwrap();
        assert_eq!(retry.status, AlgebraicFiberProjectionStatus::Constructed);
        assert!(retry.coefficients.iter().any(|c| !c.definitely_zero()));
        let target = coefficient * real(2).sqrt().unwrap();
        assert_eq!(Real::eval_poly(&retry.coefficients, &target), Real::zero());
    }

    /// Compare simple and cubed linear source constraints and reject missing axes or invalid evidence.
    #[test]
    fn tagged_norm_reuses_a_square_free_exact_witness_carrier() {
        let relation = DenseTensorPolynomial::try_new(
            vec![2, 2],
            vec![Real::zero(), Real::one(), real(-1), Real::zero()],
        )
        .unwrap();
        let square_free = AlgebraicRootRepresentation {
            constraint_index: 0,
            symbol: SymbolId(0),
            interval_index: 0,
            polynomial_coefficients: vec![real(-1), Real::one()],
            interval: IsolatedRootInterval {
                lower: Real::one(),
                upper: Real::one(),
                exact_root: Some(Real::one()),
                distinct_root_count: 1,
            },
            validation: AlgebraicRootValidationReport {
                status: AlgebraicRootValidationStatus::Valid,
                message: None,
            },
        };
        let mut repeated = square_free.clone();
        repeated.polynomial_coefficients = vec![real(-1), real(3), real(-3), Real::one()];

        let expected = project_selected_tensor_fiber_via_tagged_norm(
            &relation,
            std::slice::from_ref(&square_free),
        );
        assert_eq!(expected.status, AlgebraicFiberProjectionStatus::Constructed);
        assert_eq!(
            project_selected_tensor_fiber_via_tagged_norm(
                &relation,
                std::slice::from_ref(&repeated),
            ),
            expected
        );

        assert_eq!(
            project_selected_tensor_fiber_via_tagged_norm(&relation, &[]).status,
            AlgebraicFiberProjectionStatus::InvalidEvidence
        );
        let misshaped = DenseTensorPolynomial::try_new(vec![1, 1, 1], vec![Real::zero()]).unwrap();
        assert_eq!(
            project_selected_tensor_fiber_via_tagged_norm(
                &misshaped,
                std::slice::from_ref(&square_free),
            )
            .status,
            AlgebraicFiberProjectionStatus::InvalidEvidence
        );
        let mut invalid = square_free;
        invalid.validation.status = AlgebraicRootValidationStatus::InvalidPolynomial;
        assert_eq!(
            project_selected_tensor_fiber_via_tagged_norm(
                &relation,
                std::slice::from_ref(&invalid),
            )
            .status,
            AlgebraicFiberProjectionStatus::InvalidEvidence
        );
    }

    /// Verify the positive sum of four square roots against the returned quadratic over exact coefficients.
    #[test]
    fn tensor_image_represents_four_correlated_selected_roots() {
        let sources = [2_i64, 3, 5, 7].map(square_root);
        let report = represent_algebraic_tensor_image(
            &sum_relation(4, Real::zero()),
            &sources,
            &IsolatedRootInterval {
                lower: real(8),
                upper: real(9),
                exact_root: None,
                distinct_root_count: 1,
            },
        );
        assert_eq!(report.status, AlgebraicTensorImageStatus::Transformed);
        assert_eq!(report.elimination_count, 4);
        let mut representation = report.representation.unwrap();
        // Exact Real scales collapse all four selected axes to one quadratic
        // carrier. The intended value, rather than a degree-sixteen rational
        // presentation of it, is the construction contract.
        assert_eq!(representation.polynomial_coefficients.len(), 3);
        let expected = [2_i64, 3, 5, 7]
            .into_iter()
            .fold(Real::zero(), |sum, square| {
                sum + real(square).sqrt().unwrap()
            });
        representation.interval.exact_root = Some(expected);
        assert_eq!(
            validate_algebraic_root_representation(&representation, PredicatePolicy::STRICT).status,
            AlgebraicRootValidationStatus::Valid
        );
        assert_eq!(
            represented_root_sign(&representation, PredicatePolicy::STRICT),
            Some(std::cmp::Ordering::Greater)
        );
    }

    /// Check the linear eliminant for 2+3+5 and the quadratic for the mixed sum 2+√2.
    #[test]
    fn tensor_image_substitutes_exact_source_axes_before_elimination() {
        let exact_sources = [exact_root(2), exact_root(3), exact_root(5)];
        let exact_report = represent_algebraic_tensor_image(
            &sum_relation(3, Real::zero()),
            &exact_sources,
            &IsolatedRootInterval {
                lower: real(9),
                upper: real(11),
                exact_root: None,
                distinct_root_count: 1,
            },
        );
        assert_eq!(exact_report.status, AlgebraicTensorImageStatus::Transformed);
        assert_eq!(exact_report.elimination_count, 3);
        let exact_image = exact_report.representation.unwrap();
        assert_eq!(
            exact_image.polynomial_coefficients,
            vec![real(-10), Real::one()]
        );
        assert_eq!(exact_image.exact_point_witness(), Some(&real(10)));

        let mixed_report = represent_algebraic_tensor_image(
            &sum_relation(2, Real::zero()),
            &[exact_root(2), square_root(2)],
            &IsolatedRootInterval {
                lower: real(3),
                upper: real(4),
                exact_root: None,
                distinct_root_count: 1,
            },
        );
        assert_eq!(mixed_report.status, AlgebraicTensorImageStatus::Transformed);
        assert_eq!(mixed_report.elimination_count, 2);
        assert_eq!(
            mixed_report.representation.unwrap().polynomial_coefficients,
            vec![real(2), real(-4), Real::one()]
        );
    }

    /// Replay √2+√3 against the constructed quadratic when both input roots have point witnesses.
    #[test]
    fn tensor_image_retains_carriers_for_a_complete_nonrational_point_tuple() {
        let report = represent_algebraic_tensor_image(
            &sum_relation(2, Real::zero()),
            &[exact_square_root(2), exact_square_root(3)],
            &IsolatedRootInterval {
                lower: real(3),
                upper: real(4),
                exact_root: None,
                distinct_root_count: 1,
            },
        );
        assert_eq!(report.status, AlgebraicTensorImageStatus::Transformed);
        assert_eq!(report.elimination_count, 2);
        let mut representation = report.representation.unwrap();
        // The exact affine relation also applies to sources with point
        // witnesses; retaining their rational carrier is not a requirement.
        assert_eq!(representation.polynomial_coefficients.len(), 3);
        representation.interval.exact_root =
            Some(real(2).sqrt().unwrap() + real(3).sqrt().unwrap());
        assert_eq!(
            validate_algebraic_root_representation(&representation, PredicatePolicy::STRICT).status,
            AlgebraicRootValidationStatus::Valid
        );
    }

    /// Refuse entry, elimination and refinement under separate budgets, then reproduce the complete reference result.
    #[test]
    fn tensor_promotion_budget_is_typed_and_retryable() {
        use crate::work_budget::{WorkBudget, WorkKind, with_budget};

        let relation = sum_relation(1, Real::one());
        let roots = [square_root(2)];
        let interval = IsolatedRootInterval {
            lower: real(2),
            upper: real(3),
            exact_root: None,
            distinct_root_count: 1,
        };
        let expected = represent_algebraic_tensor_image(&relation, &roots, &interval);
        assert_eq!(expected.status, AlgebraicTensorImageStatus::Transformed);
        let failed = with_budget(WorkBudget::ZERO, || {
            let report = represent_algebraic_tensor_image(&relation, &roots, &interval);
            assert_eq!(report.status, AlgebraicTensorImageStatus::BudgetExhausted);
            assert!(report.representation.is_none());
            assert_eq!(report.elimination_count, 0);
            report
        });
        assert_eq!(
            failed.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        assert_eq!(failed.usage.promotions, 0);
        let elimination_limited = with_budget(
            WorkBudget {
                refinements: 64,
                promotions: 1,
            },
            || {
                let report = represent_algebraic_tensor_image(&relation, &roots, &interval);
                assert_eq!(report.status, AlgebraicTensorImageStatus::BudgetExhausted);
                assert!(report.representation.is_none());
                let failure = report.failed_elimination.unwrap();
                assert_eq!(
                    failure.status,
                    TensorConstraintResultantStatus::BudgetExhausted
                );
                assert!(failure.resultant.is_none());
            },
        );
        assert_eq!(
            elimination_limited.result.unwrap_err().kind(),
            WorkKind::AlgebraicPromotion
        );
        assert_eq!(elimination_limited.usage.promotions, 1);
        let refinement_limited = with_budget(
            WorkBudget {
                refinements: 0,
                promotions: 2,
            },
            || {
                let report = represent_algebraic_tensor_image(&relation, &roots, &interval);
                assert_eq!(report.status, AlgebraicTensorImageStatus::BudgetExhausted);
                assert!(report.representation.is_none());
            },
        );
        assert_eq!(
            refinement_limited.result.unwrap_err().kind(),
            WorkKind::RootRefinement
        );
        assert_eq!(refinement_limited.usage.promotions, 2);
        let completed = with_budget(
            WorkBudget {
                refinements: 64,
                promotions: 2,
            },
            || represent_algebraic_tensor_image(&relation, &roots, &interval),
        );
        assert_eq!(completed.usage.promotions, 2);
        assert!(completed.usage.refinements > 0);
        assert_eq!(completed.result.unwrap(), expected);
    }

    /// Check the coefficients of (z−√11)²−2 by strict scalar comparison.
    #[test]
    fn tensor_image_retains_exact_real_coefficient_fields() {
        let sqrt_eleven = real(11).sqrt().expect("positive exact square root");
        let report = represent_algebraic_tensor_image(
            &sum_relation(1, sqrt_eleven.clone()),
            &[square_root(2)],
            &IsolatedRootInterval {
                lower: real(4),
                upper: real(5),
                exact_root: None,
                distinct_root_count: 1,
            },
        );
        assert_eq!(report.status, AlgebraicTensorImageStatus::Transformed);
        let actual = report.representation.unwrap().polynomial_coefficients;
        let expected = vec![real(9), real(-2) * sqrt_eleven, Real::one()];
        assert_eq!(actual.len(), expected.len());
        assert!(actual.iter().zip(expected).all(|(actual, expected)| {
            hyperlimit::compare_reals(actual, &expected, PredicatePolicy::STRICT).value()
                == Some(std::cmp::Ordering::Equal)
        }));
    }

    /// Sum the same selection of √2 twice and require the eliminant z²−8.
    #[test]
    fn tensor_image_identifies_duplicate_selected_source_axes_exactly() {
        let source = square_root(2);
        let report = represent_algebraic_tensor_image(
            &sum_relation(2, Real::zero()),
            &[source.clone(), source],
            &IsolatedRootInterval {
                lower: real(2),
                upper: real(3),
                exact_root: None,
                distinct_root_count: 1,
            },
        );
        assert_eq!(report.status, AlgebraicTensorImageStatus::Transformed);
        assert_eq!(report.elimination_count, 2);
        assert_eq!(
            report.representation.unwrap().polynomial_coefficients,
            vec![real(-8), Real::zero(), Real::one()]
        );
    }

    /// Count the duplicate cubic axis before an undecided coefficient prevents the remaining resultant.
    #[test]
    fn tensor_image_counts_collapsed_axes_before_a_later_elimination_failure() {
        let source = AlgebraicRootRepresentation {
            constraint_index: 2,
            symbol: SymbolId(2),
            interval_index: 0,
            polynomial_coefficients: vec![real(-2), Real::zero(), Real::zero(), Real::one()],
            interval: IsolatedRootInterval {
                lower: Real::one(),
                upper: real(2),
                exact_root: None,
                distinct_root_count: 1,
            },
            validation: AlgebraicRootValidationReport {
                status: AlgebraicRootValidationStatus::Valid,
                message: None,
            },
        };
        let dimensions = vec![3, 3, 2];
        let mut coefficients = vec![Real::zero(); dimensions.iter().product()];
        coefficients[flat_index(&dimensions, &[1, 0, 0])] = real(-1);
        coefficients[flat_index(&dimensions, &[0, 1, 0])] = real(-1);
        coefficients[flat_index(&dimensions, &[0, 0, 1])] = Real::one();
        coefficients[flat_index(&dimensions, &[2, 0, 0])] = crate::test_support::terminal_zero();
        let relation = DenseTensorPolynomial::try_new(dimensions, coefficients).unwrap();

        let report = represent_algebraic_tensor_image(
            &relation,
            &[source.clone(), source],
            &IsolatedRootInterval {
                lower: real(2),
                upper: real(3),
                exact_root: None,
                distinct_root_count: 1,
            },
        );
        assert_eq!(report.status, AlgebraicTensorImageStatus::EliminationFailed);
        assert_eq!(report.elimination_count, 1);
        assert_eq!(
            report.failed_elimination.unwrap().status,
            TensorConstraintResultantStatus::UndecidedCoefficient
        );
    }

    /// Compare the sum of two distinct cubic selections before and after squaring their shared defining equation.
    #[test]
    fn tensor_image_reuses_square_free_constraint_for_selected_conjugates() {
        let polynomial = vec![Real::one(), real(-3), Real::zero(), Real::one()];
        let source = |interval_index, lower, upper| AlgebraicRootRepresentation {
            constraint_index: 31,
            symbol: SymbolId(31),
            interval_index,
            polynomial_coefficients: polynomial.clone(),
            interval: IsolatedRootInterval {
                lower: real(lower),
                upper: real(upper),
                exact_root: None,
                distinct_root_count: 1,
            },
            validation: AlgebraicRootValidationReport {
                status: AlgebraicRootValidationStatus::Valid,
                message: None,
            },
        };
        let sources = [source(0, -2, -1), source(1, 0, 1)];
        assert_eq!(
            crate::algebraic_root_affine_relation(&sources[0], &sources[1]),
            Ok(None)
        );
        let relation = sum_relation(2, Real::zero());
        let interval = IsolatedRootInterval {
            lower: real(-2),
            upper: real(-1),
            exact_root: None,
            distinct_root_count: 1,
        };
        let expected = represent_algebraic_tensor_image(&relation, &sources, &interval);
        assert_eq!(expected.status, AlgebraicTensorImageStatus::Transformed);

        let mut repeated = sources;
        for source in &mut repeated {
            source.polynomial_coefficients = vec![
                Real::one(),
                real(-6),
                real(9),
                real(2),
                real(-6),
                Real::zero(),
                Real::one(),
            ];
        }
        assert_eq!(
            represent_algebraic_tensor_image(&relation, &repeated, &interval),
            expected
        );
    }

    /// Recover z²−6z+1 for the sum of √2 and its translate by three.
    #[test]
    fn tensor_image_collapses_certified_affine_selected_source_axes() {
        let source = square_root(2);
        let shifted =
            transform_algebraic_root_affine(&source, Real::one(), real(3), PredicatePolicy::STRICT);
        assert_eq!(
            shifted.status,
            AlgebraicRootAffineTransformStatus::Transformed
        );
        let report = represent_algebraic_tensor_image(
            &sum_relation(2, Real::zero()),
            &[source, shifted.representation.unwrap()],
            &IsolatedRootInterval {
                lower: real(5),
                upper: real(6),
                exact_root: None,
                distinct_root_count: 1,
            },
        );
        assert_eq!(report.status, AlgebraicTensorImageStatus::Transformed);
        assert_eq!(report.elimination_count, 2);
        assert_eq!(
            report.representation.unwrap().polynomial_coefficients,
            vec![Real::one(), real(-6), Real::one()]
        );
    }

    /// Square the difference of two roots related by translation and require a linear equation with witness nine.
    #[test]
    fn tensor_image_materializes_an_enclosed_exact_linear_eliminant() {
        let source = square_root(2);
        let shifted =
            transform_algebraic_root_affine(&source, Real::one(), real(3), PredicatePolicy::STRICT)
                .representation
                .unwrap();
        let first = DenseTensorPolynomial::from_axis_polynomial(3, 0, &[Real::zero(), Real::one()])
            .unwrap();
        let second =
            DenseTensorPolynomial::from_axis_polynomial(3, 1, &[Real::zero(), Real::one()])
                .unwrap();
        let output =
            DenseTensorPolynomial::from_axis_polynomial(3, 2, &[Real::zero(), Real::one()])
                .unwrap();
        let difference = second.subtract(&first).unwrap();
        let relation = output
            .subtract(&difference.multiply(&difference).unwrap())
            .unwrap();
        let report = represent_algebraic_tensor_image(
            &relation,
            &[source, shifted],
            &IsolatedRootInterval {
                lower: Real::zero(),
                upper: real(10),
                exact_root: None,
                distinct_root_count: 1,
            },
        );
        assert_eq!(report.status, AlgebraicTensorImageStatus::Transformed);
        let representation = report.representation.unwrap();
        assert_eq!(
            representation.polynomial_coefficients,
            vec![real(-9), Real::one()]
        );
        assert_eq!(representation.interval.exact_root, Some(real(9)));
    }

    /// Recover the linear zero factor of z(z−√2) in a box that excludes the other roots.
    #[test]
    fn tensor_image_materializes_a_unique_cardinal_factor_of_a_nonlinear_eliminant() {
        let source = square_root(2);
        let source_axis =
            DenseTensorPolynomial::from_axis_polynomial(2, 0, &[Real::zero(), Real::one()])
                .unwrap();
        let output =
            DenseTensorPolynomial::from_axis_polynomial(2, 1, &[Real::zero(), Real::one()])
                .unwrap();
        let relation = output
            .multiply(&output.subtract(&source_axis).unwrap())
            .unwrap();
        let quarter = (Real::one() / real(4)).unwrap();
        let report = represent_algebraic_tensor_image(
            &relation,
            &[source],
            &IsolatedRootInterval {
                lower: -quarter.clone(),
                upper: quarter,
                exact_root: None,
                distinct_root_count: 1,
            },
        );
        assert_eq!(report.status, AlgebraicTensorImageStatus::Transformed);
        let representation = report.representation.unwrap();
        assert_eq!(
            representation.polynomial_coefficients,
            vec![Real::zero(), Real::one()]
        );
        assert_eq!(representation.interval.exact_root, Some(Real::zero()));
    }

    /// Keep the squared separation of distinct quartic selections positive despite a foreign zero on the interval boundary.
    #[test]
    fn tensor_image_does_not_select_an_extraneous_cardinal_conjugate_image() {
        let coefficients = [23775_i64, 141480, -110296, -47200, -10000]
            .map(real)
            .to_vec();
        let source = |interval_index, lower: Real, upper: Real| AlgebraicRootRepresentation {
            constraint_index: 17,
            symbol: SymbolId(23),
            interval_index,
            polynomial_coefficients: coefficients.clone(),
            interval: IsolatedRootInterval {
                lower,
                upper,
                exact_root: None,
                distinct_root_count: 1,
            },
            validation: AlgebraicRootValidationReport {
                status: AlgebraicRootValidationStatus::Valid,
                message: None,
            },
        };
        let first = source(
            0,
            (real(-5) / real(16)).unwrap(),
            (real(25) / real(32)).unwrap(),
        );
        let second = source(
            1,
            (real(25) / real(32)).unwrap(),
            (real(15) / real(8)).unwrap(),
        );
        let first_axis =
            DenseTensorPolynomial::from_axis_polynomial(3, 0, &[Real::zero(), Real::one()])
                .unwrap();
        let second_axis =
            DenseTensorPolynomial::from_axis_polynomial(3, 1, &[Real::zero(), Real::one()])
                .unwrap();
        let output =
            DenseTensorPolynomial::from_axis_polynomial(3, 2, &[Real::zero(), Real::one()])
                .unwrap();
        let difference = first_axis.subtract(&second_axis).unwrap();
        let relation = output
            .subtract(&difference.multiply(&difference).unwrap())
            .unwrap();

        let report = represent_algebraic_tensor_image(
            &relation,
            &[first, second],
            &IsolatedRootInterval {
                lower: Real::zero(),
                upper: real(10),
                exact_root: None,
                distinct_root_count: 1,
            },
        );
        assert_eq!(report.status, AlgebraicTensorImageStatus::Transformed);
        assert_eq!(
            represented_root_sign(
                &report
                    .representation
                    .expect("the authored nonzero image must be represented"),
                PredicatePolicy::STRICT,
            ),
            Some(std::cmp::Ordering::Greater)
        );
    }

    /// Distinguish a box containing both conjugates from a missing source tuple.
    #[test]
    fn tensor_image_rejects_nonisolating_and_misshaped_evidence() {
        let source = square_root(2);
        let relation = sum_relation(1, Real::zero());
        assert_eq!(
            represent_algebraic_tensor_image(
                &relation,
                std::slice::from_ref(&source),
                &IsolatedRootInterval {
                    lower: real(-2),
                    upper: real(2),
                    exact_root: None,
                    distinct_root_count: 1,
                },
            )
            .status,
            AlgebraicTensorImageStatus::NonIsolatingImageInterval
        );
        assert_eq!(
            represent_algebraic_tensor_image(&relation, &[], &source.interval).status,
            AlgebraicTensorImageStatus::InvalidRelationShape
        );
    }

    /// Check a rational product, a false quadratic factor and a coefficient outside the modular filter domain.
    #[test]
    fn modular_divisibility_never_excludes_an_exact_factor() {
        let r = |numerator: i64, denominator: u64| {
            Real::new(hyperreal::Rational::fraction(numerator, denominator).unwrap())
        };
        // (x - 1/3)(x + 5/7)(x^2 - 2) expanded, with the quadratic factor.
        let quadratic = [r(-2, 1), r(0, 1), r(1, 1)];
        let linear = [r(-1, 3), r(1, 1)];
        let other = [r(5, 7), r(1, 1)];
        let multiply = |left: &[Real], right: &[Real]| {
            let mut product = vec![Real::zero(); left.len() + right.len() - 1];
            for (i, a) in left.iter().enumerate() {
                for (j, b) in right.iter().enumerate() {
                    product[i + j] = product[i + j].clone() + a * b;
                }
            }
            product
        };
        let polynomial = multiply(&multiply(&quadratic, &linear), &other);
        assert!(exact_polynomial_divides(&polynomial, &quadratic));
        assert!(!modular_divisibility_excluded(&polynomial, &quadratic));

        let non_factor = [r(-3, 1), r(0, 1), r(1, 1)];
        assert!(!exact_polynomial_divides(&polynomial, &non_factor));
        assert!(modular_divisibility_excluded(&polynomial, &non_factor));

        // A non-rational coefficient leaves the decision to exact division.
        let irrational = [Real::from(2).sqrt().unwrap(), Real::one()];
        assert!(!modular_divisibility_excluded(&polynomial, &irrational));
    }
}
