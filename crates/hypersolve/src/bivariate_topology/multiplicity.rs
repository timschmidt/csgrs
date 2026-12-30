//! Checked square-free factors for a previously repeated finite-fiber source.
use super::*;
use crate::bivariate_arithmetic::{bivariate_outer_product, bivariate_storage_bidegree_sum};
use crate::bivariate_components::rational_parameter_component_support;
use crate::curve_resultant::{
    BivariatePolynomialAxisFactorStatus, BivariatePolynomialComponentStatus,
    extract_bivariate_polynomial_system_axis_factors,
    parameter_component_bivariate_polynomial_system,
};
use std::sync::Arc;

/// A product of distinct irreducible factors with one defining exponent.
///
/// This exponent is not a local contact or intersection multiplicity. Different
/// branches can belong to the same factor, and singular points need their own
/// incidence analysis. Factors need not be irreducible individually.
#[derive(Clone, Debug, PartialEq)]
pub struct BivariateMultiplicityFactor {
    /// Shared square-free product of the factors in this exponent group.
    equation: Arc<BivariatePolynomial>,
    /// Positive power of that product in the reconstructed defining equation.
    exponent: usize,
}

impl BivariateMultiplicityFactor {
    /// Exact supporting polynomial for this multiplicity group.
    pub fn equation(&self) -> &BivariatePolynomial {
        &self.equation
    }

    /// Exponent in the original defining polynomial.
    pub const fn exponent(&self) -> usize {
        self.exponent
    }
}

/// Exact factorization retained when generic repeated fibers need reduction.
///
/// The original polynomial equals `scale * product(factor^exponent)`. The
/// support has one copy of each factor. This checked live value is reconstructed
/// from the original polynomial on replay; serialized flags are not proof.
#[derive(Clone, Debug, PartialEq)]
pub struct BivariateRepeatedFactorization {
    /// Product of the distinct multiplicity groups, sharing storage for a single group.
    support: Arc<BivariatePolynomial>,
    /// Leading coefficient removed by monic normalization.
    scale: Real,
    /// Nonconstant square-free groups in increasing exponent order.
    factors: Vec<BivariateMultiplicityFactor>,
}

impl BivariateRepeatedFactorization {
    /// Square-free support of the original zero set.
    pub fn support(&self) -> &BivariatePolynomial {
        &self.support
    }

    /// Nonzero rational scalar in the exact reconstruction identity.
    pub const fn scale(&self) -> &Real {
        &self.scale
    }

    /// Coprime square-free factors, grouped by increasing positive exponent.
    pub fn factors(&self) -> &[BivariateMultiplicityFactor] {
        &self.factors
    }
}

/// An exact factor result or the topology failure preventing its construction.
type Result<T> = std::result::Result<T, BivariateTopologyError>;

/// Normalize coefficients to rationals and remove trailing zeros on both axes.
fn canonical(polynomial: &BivariatePolynomial) -> Result<BivariatePolynomial> {
    let mut rows = topology_row(polynomial.coefficients.len())?;
    for source in &polynomial.coefficients {
        let mut row = topology_row(source.len())?;
        for value in source {
            row.push(
                value
                    .exact_rational_normal_form()
                    .map(Real::new)
                    .ok_or(BivariateTopologyError::Undecided)?,
            );
        }
        while row.last().is_some_and(Real::definitely_zero) {
            row.pop();
        }
        rows.push(row);
    }
    while rows.last().is_some_and(Vec::is_empty) {
        rows.pop();
    }
    Ok(BivariatePolynomial::new(rows))
}

/// Multiplicative identity for factor accumulation.
fn one() -> Result<BivariatePolynomial> {
    let mut rows = topology_row(1)?;
    let mut scalar = topology_row(1)?;
    scalar.push(Real::one());
    rows.push(scalar);
    Ok(BivariatePolynomial::new(rows))
}

/// Detect a scalar or zero after canonical trimming of both axes.
fn constant(polynomial: &BivariatePolynomial) -> bool {
    polynomial.coefficients.len() <= 1
        && polynomial
            .coefficients
            .first()
            .is_none_or(|row| row.len() <= 1)
}

/// Scale a nonzero polynomial by the inverse of its last leading coefficient and preserve zero.
fn monic(polynomial: &BivariatePolynomial) -> Result<BivariatePolynomial> {
    let mut polynomial = canonical(polynomial)?;
    let Some(leading) = polynomial
        .coefficients
        .last()
        .and_then(|row| row.last())
        .cloned()
    else {
        return Ok(polynomial);
    };
    let inverse = (Real::one() / leading).map_err(|_| BivariateTopologyError::Undecided)?;
    for coefficient in polynomial.coefficients.iter_mut().flatten() {
        *coefficient *= &inverse;
    }
    canonical(&polynomial)
}

/// Require exact bivariate divisibility and canonicalize the quotient.
fn quotient(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
) -> Result<BivariatePolynomial> {
    checked_quotient(first, second)?
        .ok_or(BivariateTopologyError::Undecided)
        .and_then(|result| canonical(&result))
}

/// Reserve the full convolution before multiplication, then trim the
/// exact result before comparing or measuring its powers.
fn product(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
) -> Result<BivariatePolynomial> {
    canonical(
        &first
            .product(second)
            .map_err(|_| BivariateTopologyError::StorageUnavailable)?,
    )
}

/// Accumulate common axis content and checked generic components until the residuals are coprime.
/// Require exact division and degree progress for each generic component.
/// A refused joint axis factor or rational lift stops before either quotient.
/// Failure to accumulate a later factor discards the earlier product.
pub(super) fn gcd(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    config: BivariateTopologyConfig,
) -> Result<BivariatePolynomial> {
    work_budget::consume(WorkKind::AlgebraicPromotion, 1)
        .map_err(|_| BivariateTopologyError::BudgetExhausted)?;
    let result = common_divisor(first, second, config);
    work_budget::check_work().map_err(|_| BivariateTopologyError::BudgetExhausted)?;
    result
}

/// Compute the monic divisor within the admitted promotion. The caller
/// checks work on every exit, including zero or constant operands,
/// exact divisibility shortcuts and final monic normalization.
fn common_divisor(
    first: &BivariatePolynomial,
    second: &BivariatePolynomial,
    config: BivariateTopologyConfig,
) -> Result<BivariatePolynomial> {
    let mut pair = [monic(first)?, monic(second)?];
    work_budget::check_work().map_err(|_| BivariateTopologyError::BudgetExhausted)?;
    if pair[0].coefficients.is_empty() {
        let [_, rhs] = pair;
        return Ok(rhs);
    }
    if pair[1].coefficients.is_empty() {
        let [lhs, _] = pair;
        return Ok(lhs);
    }
    if constant(&pair[0]) || constant(&pair[1]) {
        return one();
    }
    for (dividend, divisor) in [(0, 1), (1, 0)] {
        let quotient = checked_quotient(&pair[dividend], &pair[divisor])?;
        work_budget::check_work().map_err(|_| BivariateTopologyError::BudgetExhausted)?;
        if quotient.is_some() {
            let [lhs, rhs] = pair;
            return Ok(if divisor == 0 { lhs } else { rhs });
        }
    }
    let mut common = one()?;
    let bounded = CurveIntersectionResultantConfig {
        max_resultant_degree: config.max_projection_degree,
        ..Default::default()
    };
    loop {
        let axes = extract_bivariate_polynomial_system_axis_factors(&pair[0], &pair[1]);
        match axes.status {
            BivariatePolynomialAxisFactorStatus::Primitive => {}
            BivariatePolynomialAxisFactorStatus::Reduced => {
                let factor = bivariate_outer_product(
                    &axes.first_parameter_factor,
                    &axes.second_parameter_factor,
                )
                .map_err(|_| BivariateTopologyError::StorageUnavailable)?;
                // Recheck the reported factor by exact division. Its entire
                // zero set stays in the accumulated gcd, including axis fibers.
                pair = [quotient(&pair[0], &factor)?, quotient(&pair[1], &factor)?];
                common = product(&common, &factor)?;
            }
            BivariatePolynomialAxisFactorStatus::StorageUnavailable => {
                return Err(BivariateTopologyError::StorageUnavailable);
            }
            BivariatePolynomialAxisFactorStatus::BudgetExhausted => {
                return Err(BivariateTopologyError::BudgetExhausted);
            }
            _ => return Err(BivariateTopologyError::Undecided),
        }
        if pair
            .iter()
            .any(|p| p.coefficients.iter().all(|row| row.len() <= 1))
        {
            // Any common factor of a first-axis polynomial was covered by the
            // exact axis-content gcd. No generic lifted factor can remain.
            return monic(&common);
        }
        let resultant = resultant_bivariate_polynomial_system(&pair[0], &pair[1], FIRST, bounded);
        require_projection(resultant.status)?;
        if !is_zero(&resultant.resultant_coefficients) {
            // A nonzero resultant proves generic coprimality. Common axis
            // factors were already retained above, so the full gcd is known.
            return monic(&common);
        }
        let report =
            parameter_component_bivariate_polynomial_system(&pair[0], &pair[1], FIRST, bounded);
        let component = match report.status {
            BivariatePolynomialComponentStatus::Rational => rational_parameter_component_support(
                FIRST,
                &report.numerator_coefficients,
                &report.denominator_coefficients,
            )
            .map_err(|_| BivariateTopologyError::StorageUnavailable)?,
            BivariatePolynomialComponentStatus::Implicit => report.implicit_component,
            BivariatePolynomialComponentStatus::StorageUnavailable => {
                return Err(BivariateTopologyError::StorageUnavailable);
            }
            BivariatePolynomialComponentStatus::BudgetExhausted => {
                return Err(BivariateTopologyError::BudgetExhausted);
            }
            BivariatePolynomialComponentStatus::DegreeBoundExceeded => {
                return Err(BivariateTopologyError::DegreeLimit);
            }
            _ => return Err(BivariateTopologyError::Undecided),
        }
        .ok_or(BivariateTopologyError::Undecided)?;
        let next = [
            quotient(&pair[0], &component)?,
            quotient(&pair[1], &component)?,
        ];
        if next
            .iter()
            .map(bivariate_storage_bidegree_sum)
            .sum::<usize>()
            >= pair
                .iter()
                .map(bivariate_storage_bidegree_sum)
                .sum::<usize>()
        {
            return Err(BivariateTopologyError::Undecided);
        }
        common = product(&common, &component)?;
        pair = next;
    }
}

/// Group repeated factors by exponent using both partial derivatives. Verify the full
/// scaled reconstruction and strict degree reduction before returning the support.
/// Checked rows cover derivatives, factors and products. Shared polynomial
/// owners and individual scalar values have separate allocation costs.
pub(super) fn factor(
    original: &BivariatePolynomial,
    config: BivariateTopologyConfig,
) -> Result<BivariateRepeatedFactorization> {
    let canonical_original = canonical(original)?;
    let scale = canonical_original
        .coefficients
        .last()
        .and_then(|row| row.last())
        .cloned()
        .ok_or(BivariateTopologyError::ZeroPolynomial)?;
    let normalized = monic(original)?;
    let dx = normalized
        .partial_derivative(FIRST)
        .map_err(|_| BivariateTopologyError::StorageUnavailable)?;
    let dy = normalized
        .partial_derivative(CurveResultantParameter::Second)
        .map_err(|_| BivariateTopologyError::StorageUnavailable)?;
    let mut repeated = gcd(&gcd(&normalized, &dy, config)?, &dx, config)?;
    let mut remaining = quotient(&normalized, &repeated)?;
    let mut exponent = 1_usize;
    let mut factors = Vec::new();
    while !constant(&remaining) {
        let common = gcd(&remaining, &repeated, config)?;
        let factor = quotient(&remaining, &common)?;
        if !constant(&factor) {
            factors
                .try_reserve(1)
                .map_err(|_| BivariateTopologyError::StorageUnavailable)?;
            factors.push(BivariateMultiplicityFactor {
                equation: Arc::new(factor),
                exponent,
            });
        }
        let next_repeated = quotient(&repeated, &common)?;
        if bivariate_storage_bidegree_sum(&common) + bivariate_storage_bidegree_sum(&next_repeated)
            >= bivariate_storage_bidegree_sum(&remaining)
                + bivariate_storage_bidegree_sum(&repeated)
        {
            return Err(BivariateTopologyError::Undecided);
        }
        remaining = common;
        repeated = next_repeated;
        exponent = exponent
            .checked_add(1)
            .ok_or(BivariateTopologyError::DegreeLimit)?;
    }
    if !constant(&repeated) || factors.is_empty() {
        return Err(BivariateTopologyError::Undecided);
    }
    let mut rows = topology_row(1)?;
    let mut leading = topology_row(1)?;
    leading.push(scale.clone());
    rows.push(leading);
    let mut rebuilt = BivariatePolynomial::new(rows);
    let mut support = one()?;
    for factor in &factors {
        support = product(&support, factor.equation())?;
        for _ in 0..factor.exponent {
            rebuilt = product(&rebuilt, factor.equation())?;
        }
    }
    if canonical(&rebuilt)? != canonical_original
        || bivariate_storage_bidegree_sum(&support)
            >= bivariate_storage_bidegree_sum(&canonical_original)
    {
        return Err(BivariateTopologyError::Undecided);
    }
    let support = if factors.len() == 1 {
        Arc::clone(&factors[0].equation)
    } else {
        Arc::new(support)
    };
    Ok(BivariateRepeatedFactorization {
        support,
        scale,
        factors,
    })
}

/// Bind each selected root to the retained multiplicity factors. Every factor
/// divides the reduced support. A factor root in an interval isolating one
/// support root therefore selects that same root. Multiple groups can meet at an event.
/// A refused index row or a failed count drops all memberships for this fiber.
pub(super) fn root_factors(
    evidence: &BivariateRepeatedFactorization,
    parameter: &AlgebraicRootRepresentation,
    roots: &[IsolatedRootInterval],
) -> Result<Vec<Vec<usize>>> {
    let mut memberships = topology_row(roots.len())?;
    for root in roots {
        let mut indices = topology_row(1)?;
        if evidence.factors.len() == 1 {
            indices.push(0);
        } else {
            for (index, factor) in evidence.factors.iter().enumerate() {
                let belongs = if let Some(exact) = &root.exact_root {
                    fiber_sign(factor.equation(), parameter, exact)? == Ordering::Equal
                } else {
                    let report = count_bivariate_fiber_roots_at_algebraic_parameter_closed(
                        factor.equation(),
                        FIRST,
                        parameter,
                        &root.lower,
                        &root.upper,
                        STRICT,
                    );
                    match require_fiber_count(&report)? {
                        1 => true,
                        0 => false,
                        _ => return Err(BivariateTopologyError::Undecided),
                    }
                };
                if belongs {
                    indices
                        .try_reserve(1)
                        .map_err(|_| BivariateTopologyError::StorageUnavailable)?;
                    indices.push(index);
                }
            }
            if indices.is_empty() {
                return Err(BivariateTopologyError::Undecided);
            }
        }
        memberships.push(indices);
    }
    Ok(memberships)
}

/// Attach all meeting factor groups to each event root and require one group per open branch.
pub(super) fn assign(
    topology: &mut BivariateCurveTopology,
    evidence: &BivariateRepeatedFactorization,
) -> Result<()> {
    for event in &mut topology.events {
        event.factor_indices = Some(root_factors(evidence, &event.parameter, &event.roots)?);
    }
    for slab in &mut topology.slabs {
        let parameter = AlgebraicRootRepresentation::from_exact_value(&slab.sample)?;
        let factors = root_factors(evidence, &parameter, &slab.roots)?;
        for (arc, factors) in slab.arcs.iter_mut().zip(factors) {
            // Distinct square-free factors cannot meet inside a projection
            // slab; their intersections are events of the reduced support.
            let [index] = factors.as_slice() else {
                return Err(BivariateTopologyError::Undecided);
            };
            arc.factor_index = Some(*index);
        }
    }
    Ok(())
}
