//! Eliminate the source variable u from F(α,u) and an image equation in z.
//!
//! A local norm enumerates the images of all residual sources over the
//! selected α. The optional global norm can add candidates from other
//! base roots. Neither step selects a real source or extends a rational
//! map through an excluded point.

use super::*;
use crate::resultant::quotient_ring_fiber_resultant_polynomial;
use AlgebraicFiberPolynomialImageProjectionStatus as Status;

#[cfg(test)]
mod tests;

/// Outcome of eliminating the fiber variable from a polynomial relation or rational map.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AlgebraicFiberPolynomialImageProjectionStatus {
    /// The requested local or global equation was constructed. A nonzero
    /// constant has no roots. Other candidates still need source checks.
    Constructed,
    /// Every coefficient of the specialized fiber equation vanishes.
    IdenticallyZeroFiber,
    /// The specialized fiber equation is a nonzero constant and has no root.
    ConstantNonzeroFiber,
    /// The image equation vanishes for every image coordinate on the entire source.
    /// A polynomial equation imposes no restriction there. A rational map is undefined there.
    IdenticallyZeroImageRelation,
    /// The retained algebraic-root representation is invalid.
    InvalidEvidence,
    /// A coefficient could not be represented by the exact local-field package.
    UnsupportedCoefficient,
    /// One explicitly bounded quotient-ring dimension was exceeded.
    DegreeLimitExceeded,
    /// Exact arithmetic or a predicate did not complete.
    Undecided,
    /// The enclosing operation declined required promotion or refinement work.
    BudgetExhausted,
    /// A checked input, proof, transport, elimination or output table
    /// could not be reserved. A completed local relation can remain available
    /// when global elimination fails. Failure to export that relation
    /// leaves both the relation and global coefficients absent.
    StorageUnavailable,
}

/// Image equations obtained by eliminating the fiber variable at a selected base root.
/// The projection includes candidate images from the residual source fiber. Selecting
/// one real image requires the source root, its domain and any denominator or branch guards.
///
/// On success, [`project_algebraic_fiber_polynomial_image`] returns the global image
/// polynomial and its retained relation. [`project_algebraic_fiber_polynomial_image_relation`]
/// and [`project_algebraic_fiber_rational_image_relation`] stop at the retained relation.
/// They leave `coefficients` empty even on success. If a global norm
/// fails, a retained relation still describes local candidates subject
/// to the same factor and branch checks. Always inspect `status` before
/// consuming a global polynomial. A denied work scope clears both outputs.
/// Checked table reservations do not bound scalar and field arithmetic.
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicFiberPolynomialImageProjectionReport {
    /// Final projection status.
    pub status: AlgebraicFiberPolynomialImageProjectionStatus,
    /// Global image eliminant in ascending powers, populated on successful global projection.
    pub coefficients: Vec<Real>,
    /// Exact image relation retained over the selected base parameter.
    ///
    /// `retained_relation.coefficients[first_power][second_power]` names the
    /// retained base parameter and image parameter respectively. This
    /// relation is the primitive local norm before the final norm through the
    /// retained parameter's defining polynomial. It can therefore be
    /// available even when construction of the larger global eliminant is
    /// declined.
    pub retained_relation: Option<BivariatePolynomial>,
    /// Source-fiber factor on which the complete image relation vanishes.
    ///
    /// The factor uses the same retained/fiber axis order as
    /// `fiber_equation`. It is removed before the residual image norm is
    /// constructed. A caller must test whether its specifically selected
    /// source root belongs to this factor before using the residual image;
    /// membership makes the polynomial image equation vanish for every image coordinate.
    /// For a rational map this is a common numerator/denominator zero where the
    /// authored map is undefined. Factor coefficients may carry a nonzero scale
    /// in the selected base field. An identically zero polynomial input needs
    /// no factor to describe its unrestricted image. An everywhere undefined
    /// rational map explicitly records the entire nonconstant source.
    pub identically_zero_fiber_factor: Option<BivariatePolynomial>,
    /// Degree of the specialized source fiber before saturation, or zero before degree discovery.
    pub fiber_degree: usize,
    /// Source degree times the image-variable degree of the specialized relation, before saturation.
    /// Zero before this bound is computed and `usize::MAX` on multiplication overflow.
    pub image_degree_bound: usize,
    /// Weakest predicate certainty consumed by visible decisions.
    pub certainty: Certainty,
}

/// Degree limits for the quotient-ring construction. Coefficient sizes and total work have separate costs.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct AlgebraicFiberPolynomialImageProjectionConfig {
    /// Maximum degree of the selected local fiber in its fiber parameter.
    pub max_fiber_degree: usize,
    /// Maximum degree of the retained base-root carrier.
    pub max_retained_degree: usize,
    /// Maximum source degree times image degree before saturation.
    /// This does not include the degree multiplier from a global norm.
    pub max_image_degree_bound: usize,
}

/// Projects `image_relation(u, z) = 0` through one selected algebraic fiber
/// `fiber_equation(alpha, u) = 0` without first constructing a global value
/// for `u`.
///
/// The first norm is evaluated in `K(α)[u] / (fiber_equation)` by a
/// division-free multiplication-matrix determinant. Its coefficients are
/// made primitive in `alpha` before the second norm through the defining
/// polynomial of `alpha`; this removes pseudo-reduction scale that could
/// otherwise vanish on an unrelated factor of a reducible root carrier.
/// `image_parameter` identifies the `z` axis of `image_relation`; the other
/// axis is `u`.
///
/// The explicit degree limits protect the bounded-memory fast path. A caller
/// whose dimensions exceed them needs another construction path.
/// `DegreeLimitExceeded` gives no geometric evidence. A work budget
/// charges one promotion before starting the local norm. Refinements
/// share the enclosing allowance. The matrix builder polls cancellation
/// between columns and reduction steps. The determinant also polls
/// between rows. These checks cannot interrupt an individual scalar
/// operation. Exhaustion returns `BudgetExhausted` without a partial
/// eliminant or retained relation.
/// A refused local matrix, determinant table or export row gives
/// [`AlgebraicFiberPolynomialImageProjectionStatus::StorageUnavailable`].
/// A refused global norm can leave the complete local relation available.
pub fn project_algebraic_fiber_polynomial_image(
    fiber_equation: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    image_relation: &BivariatePolynomial,
    image_parameter: CurveResultantParameter,
    retained_root: &AlgebraicRootRepresentation,
    config: AlgebraicFiberPolynomialImageProjectionConfig,
    policy: PredicatePolicy,
) -> AlgebraicFiberPolynomialImageProjectionReport {
    finalize_fiber_image_projection(project_image(
        fiber_equation,
        retained_parameter,
        FiberImageRelation::Polynomial(image_relation, image_parameter),
        retained_root,
        config,
        policy,
        true,
    ))
}

/// Retains the exact polynomial image relation over the selected base root.
///
/// This stops after the first norm in `K(α)[u] / (fiber_equation)` and
/// avoids constructing the degree-multiplied global image polynomial.  A
/// caller can isolate the image directly as another fiber over `alpha`, then
/// replay the authored relation to reject roots contributed by other local
/// fiber conjugates.
/// Like the global-image entry point, this charges one promotion when a norm
/// is needed and returns no construction evidence after budget exhaustion.
/// A failed reservation for a local matrix or retained row stops the
/// projection before it can publish an incomplete candidate relation.
pub fn project_algebraic_fiber_polynomial_image_relation(
    fiber_equation: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    image_relation: &BivariatePolynomial,
    image_parameter: CurveResultantParameter,
    retained_root: &AlgebraicRootRepresentation,
    config: AlgebraicFiberPolynomialImageProjectionConfig,
    policy: PredicatePolicy,
) -> AlgebraicFiberPolynomialImageProjectionReport {
    finalize_fiber_image_projection(project_image(
        fiber_equation,
        retained_parameter,
        FiberImageRelation::Polynomial(image_relation, image_parameter),
        retained_root,
        config,
        policy,
        false,
    ))
}

/// Retains the image relation for `z = N(alpha, u) / D(alpha, u)`.
///
/// All three input polynomials use the same axis order. The result uses the
/// selected base as its first variable and the image as its second. The local
/// norm of `D*z-N` shares the coefficient field of `fiber_equation`; no global
/// norm through the base-root polynomial is constructed.
///
/// This enumerates possible images, not the image of a selected fiber root.
/// The consumer must certify its denominator is nonzero and select the image
/// using its retained source. A common source factor where both `N` and `D`
/// vanish is saturated and reported explicitly; it is not a removable-pole
/// permission. If both specialize to the zero polynomial on a nonconstant
/// fiber, the factor is the entire specialized fiber with its multiplicities.
/// This needs no promotion. A pure pole with nonzero numerator contributes
/// no finite image and can leave a nonzero constant candidate equation.
///
/// Degree limits and promotion/refinement budgets have the same
/// meaning as in [`project_algebraic_fiber_polynomial_image_relation`]. They
/// do not bound total work, coefficient size, heap bytes or cancellation time.
/// A refused checked table returns storage failure even if the local
/// elimination already finished and only the retained rows remain to export.
pub fn project_algebraic_fiber_rational_image_relation(
    fiber_equation: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    numerator: &BivariatePolynomial,
    denominator: &BivariatePolynomial,
    retained_root: &AlgebraicRootRepresentation,
    config: AlgebraicFiberPolynomialImageProjectionConfig,
    policy: PredicatePolicy,
) -> AlgebraicFiberPolynomialImageProjectionReport {
    finalize_fiber_image_projection(project_image(
        fiber_equation,
        retained_parameter,
        FiberImageRelation::Rational(numerator, denominator),
        retained_root,
        config,
        policy,
        false,
    ))
}

/// Source equations for local image elimination. Both forms retain their authored axis order.
enum FiberImageRelation<'a> {
    /// Implicit relation with the indicated image axis and the fiber variable on the other axis.
    Polynomial(
        /// Authored polynomial that vanishes on the relation.
        &'a BivariatePolynomial,
        /// Axis representing the image coordinate.
        CurveResultantParameter,
    ),
    /// Rational image whose retained relation is denominator times image minus numerator.
    Rational(
        /// Numerator evaluated over the base and fiber.
        &'a BivariatePolynomial,
        /// Denominator whose nonvanishing the consumer must establish at its selected point.
        &'a BivariatePolynomial,
    ),
}

/// Strip partial relations and coefficients after a shared resource denial. Preserve the
/// observed degrees and certainty so callers can interpret the failed attempt.
fn finalize_fiber_image_projection(
    report: AlgebraicFiberPolynomialImageProjectionReport,
) -> AlgebraicFiberPolynomialImageProjectionReport {
    if crate::work_budget::exhaustion().is_some() {
        image_error(
            LocalFieldError::BudgetExhausted,
            report.fiber_degree,
            report.image_degree_bound,
            report.certainty,
        )
    } else {
        report
    }
}

/// Specialize and bound the source before charging a promotion. Saturate
/// only a vanishing norm. Global elimination can fail independently of
/// exporting a complete local equation.
fn project_image(
    fiber_equation: &BivariatePolynomial,
    retained_parameter: CurveResultantParameter,
    image: FiberImageRelation<'_>,
    retained_root: &AlgebraicRootRepresentation,
    config: AlgebraicFiberPolynomialImageProjectionConfig,
    policy: PredicatePolicy,
    construct_global_image: bool,
) -> AlgebraicFiberPolynomialImageProjectionReport {
    if crate::work_budget::exhaustion().is_some() {
        return image_error(LocalFieldError::BudgetExhausted, 0, 0, Certainty::Exact);
    }
    let report = |status, coefficients, fiber_degree, image_degree_bound, certainty| {
        AlgebraicFiberPolynomialImageProjectionReport {
            status,
            coefficients,
            retained_relation: None,
            identically_zero_fiber_factor: None,
            fiber_degree,
            image_degree_bound,
            certainty,
        }
    };
    let mut field = match LocalAlgebraicField::new(retained_root, policy) {
        Ok(field) => field,
        Err(error) => {
            return image_error(error, 0, 0, Certainty::Exact);
        }
    };
    let fiber = match local_fiber_polynomial(fiber_equation, retained_parameter, &mut field) {
        Ok(fiber) => fiber,
        Err(error) => {
            return image_error(error, 0, 0, field.certainty);
        }
    };
    match local_polynomial_is_zero(&fiber, &mut field) {
        Ok(true) => {
            return report(
                Status::IdenticallyZeroFiber,
                Vec::new(),
                0,
                0,
                field.certainty,
            );
        }
        Ok(false) if fiber.len() == 1 => {
            return report(
                Status::ConstantNonzeroFiber,
                Vec::new(),
                0,
                0,
                field.certainty,
            );
        }
        Ok(false) => {}
        Err(error) => {
            return image_error(error, 0, 0, field.certainty);
        }
    }
    let fiber_degree = fiber.len() - 1;
    if fiber_degree > config.max_fiber_degree
        || field.modulus().len() - 1 > config.max_retained_degree
    {
        return report(
            Status::DegreeLimitExceeded,
            Vec::new(),
            fiber_degree,
            0,
            field.certainty,
        );
    }

    let image_coefficients = match local_image_coefficients(&image, retained_parameter, &mut field)
    {
        Ok(coefficients) => coefficients,
        Err(error) => {
            return image_error(error, fiber_degree, 0, field.certainty);
        }
    };
    let Some(image_coefficients) = image_coefficients else {
        let mut empty = report(
            Status::IdenticallyZeroImageRelation,
            Vec::new(),
            fiber_degree,
            0,
            field.certainty,
        );
        if matches!(image, FiberImageRelation::Rational(..)) {
            // D and N vanish as polynomials over this base. Every source
            // multiplicity is excluded, even before computing a norm.
            match local_fiber_to_bivariate(fiber, retained_parameter) {
                Ok(Some(factor)) => empty.identically_zero_fiber_factor = Some(factor),
                Ok(None) => {
                    return image_error(
                        LocalFieldError::Undecided,
                        fiber_degree,
                        0,
                        field.certainty,
                    );
                }
                Err(error) => return image_error(error.into(), fiber_degree, 0, field.certainty),
            }
        }
        return empty;
    };
    let image_degree = image_coefficients.degree();
    let image_degree_bound = match fiber_degree.checked_mul(image_degree) {
        Some(bound) => bound,
        None => {
            return report(
                Status::DegreeLimitExceeded,
                Vec::new(),
                fiber_degree,
                usize::MAX,
                field.certainty,
            );
        }
    };
    if image_degree_bound > config.max_image_degree_bound {
        return report(
            Status::DegreeLimitExceeded,
            Vec::new(),
            fiber_degree,
            image_degree_bound,
            field.certainty,
        );
    }
    let image_coefficients = match image_coefficients.into_field() {
        Ok(rows) => rows,
        Err(error) => {
            return image_error(
                error.into(),
                fiber_degree,
                image_degree_bound,
                field.certainty,
            );
        }
    };
    let mut norm_fiber = fiber;
    let mut identically_zero_fiber_factor = None;
    if crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1).is_err() {
        return image_error(
            LocalFieldError::BudgetExhausted,
            fiber_degree,
            image_degree_bound,
            field.certainty,
        );
    }
    let primitive_image =
        match primitive_local_polynomial_image_norm(&norm_fiber, &image_coefficients, &mut field) {
            Ok(Some(image)) => image,
            Ok(None) => {
                let saturated = match saturate_identically_zero_image_fiber_factor(
                    &norm_fiber,
                    &image_coefficients,
                    retained_parameter,
                    &mut field,
                ) {
                    Ok(saturated) => saturated,
                    Err(error) => {
                        return image_error(
                            error,
                            fiber_degree,
                            image_degree_bound,
                            field.certainty,
                        );
                    }
                };
                let Some((residual_fiber, factor)) = saturated else {
                    return report(
                        Status::Undecided,
                        Vec::new(),
                        fiber_degree,
                        image_degree_bound,
                        field.certainty,
                    );
                };
                identically_zero_fiber_factor = Some(factor);
                norm_fiber = residual_fiber;
                if norm_fiber.len() == 1 {
                    return AlgebraicFiberPolynomialImageProjectionReport {
                        status: Status::IdenticallyZeroImageRelation,
                        coefficients: Vec::new(),
                        retained_relation: None,
                        identically_zero_fiber_factor,
                        fiber_degree,
                        image_degree_bound,
                        certainty: field.certainty,
                    };
                }
                match primitive_local_polynomial_image_norm(
                    &norm_fiber,
                    &image_coefficients,
                    &mut field,
                ) {
                    Ok(Some(image)) => image,
                    Ok(None) => {
                        return AlgebraicFiberPolynomialImageProjectionReport {
                            status: Status::Undecided,
                            coefficients: Vec::new(),
                            retained_relation: None,
                            identically_zero_fiber_factor,
                            fiber_degree,
                            image_degree_bound,
                            certainty: field.certainty,
                        };
                    }
                    Err(error) => {
                        return image_error(
                            error,
                            fiber_degree,
                            image_degree_bound,
                            field.certainty,
                        );
                    }
                }
            }
            Err(error) => {
                return image_error(error, fiber_degree, image_degree_bound, field.certainty);
            }
        };
    // Keep the two outcomes separate. Only global elimination may
    // fail while leaving a complete local candidate equation.
    let global = if !construct_global_image {
        Ok(Some(Vec::new()))
    } else if primitive_image
        .iter()
        .all(|coefficient| coefficient.len() <= 1)
    {
        reserved_row(primitive_image.len()).map(|mut row| {
            row.extend(
                primitive_image
                    .iter()
                    .map(|coefficient| coefficient.first().cloned().unwrap_or_else(Real::zero)),
            );
            Some(normalize_projective_image_polynomial(row))
        })
    } else {
        quotient_ring_fiber_resultant_polynomial(
            field.modulus(),
            &primitive_image,
            config.max_retained_degree,
            FiberNormScale::RootPolynomial,
        )
        .map(|polynomial| polynomial.map(normalize_projective_image_polynomial))
    };
    let retained_relation = match local_image_retained_relation(primitive_image) {
        Ok(relation) => relation,
        Err(error) => {
            return image_error(
                error.into(),
                fiber_degree,
                image_degree_bound,
                field.certainty,
            );
        }
    };
    let (status, coefficients) = match global {
        Ok(Some(row)) => (Status::Constructed, row),
        Ok(None) => (Status::Undecided, Vec::new()),
        Err(_) => (Status::StorageUnavailable, Vec::new()),
    };
    AlgebraicFiberPolynomialImageProjectionReport {
        status,
        coefficients,
        retained_relation: Some(retained_relation),
        identically_zero_fiber_factor,
        fiber_degree,
        image_degree_bound,
        certainty: field.certainty,
    }
}

/// Coefficients of the image equation grouped first by source-fiber power.
enum LocalImageCoefficients {
    /// An ordinary relation needs no selected-base arithmetic until degree admission.
    Scalars(
        /// Each row contains ascending powers of the image coordinate.
        Vec<Vec<Real>>,
    ),
    /// A rational map has already specialized its numerator and denominator at the retained base.
    Field(
        /// Each source power contributes a polynomial in the image coordinate over that base.
        Vec<LocalPolynomial>,
    ),
}

impl LocalImageCoefficients {
    /// Maximum image degree among all source-power rows, with zero for an empty collection.
    fn degree(&self) -> usize {
        match self {
            Self::Scalars(rows) => rows.iter().map(|row| row.len().saturating_sub(1)).max(),
            Self::Field(rows) => rows.iter().map(|row| row.len().saturating_sub(1)).max(),
        }
        .unwrap_or(0)
    }

    /// Lift scalar coefficients as constant field elements or move the already specialized rows.
    /// Reserve the lifted tables only after the image degree passes admission.
    fn into_field(self) -> Result<Vec<LocalPolynomial>, TryReserveError> {
        let rows = match self {
            Self::Field(rows) => return Ok(rows),
            Self::Scalars(rows) => rows,
        };
        let mut lifted = reserved_row(rows.len())?;
        for row in rows {
            let mut coefficients = reserved_row(row.len())?;
            for coefficient in row {
                coefficients.push(LocalFieldElement::constant(coefficient)?);
            }
            lifted.push(coefficients);
        }
        Ok(lifted)
    }
}

/// Source-fiber powers outside, image powers inside. Ordinary polynomial
/// images retain their scalar-coefficient path; rational maps specialize
/// both authored polynomials into the same selected coefficient field.
fn local_image_coefficients(
    image: &FiberImageRelation<'_>,
    retained_parameter: CurveResultantParameter,
    field: &mut LocalAlgebraicField,
) -> Result<Option<LocalImageCoefficients>, LocalFieldError> {
    match image {
        FiberImageRelation::Polynomial(relation, image_parameter) => {
            let mut coefficients = fiber_coefficient_polynomials(relation, *image_parameter)?;
            for row in &mut coefficients {
                trim_strict_exact_zero_storage(row);
            }
            while coefficients.len() > 1
                && coefficients
                    .last()
                    .is_some_and(|row| row.iter().all(strict_exact_zero_for_storage))
            {
                coefficients.pop();
            }
            if coefficients
                .iter()
                .flatten()
                .all(strict_exact_zero_for_storage)
            {
                return Ok(None);
            }
            Ok(Some(LocalImageCoefficients::Scalars(coefficients)))
        }
        FiberImageRelation::Rational(numerator, denominator) => {
            let mut numerator = local_fiber_polynomial(numerator, retained_parameter, field)?;
            let mut denominator = local_fiber_polynomial(denominator, retained_parameter, field)?;
            let length = numerator.len().max(denominator.len());
            numerator.try_reserve_exact(length - numerator.len())?;
            denominator.try_reserve_exact(length - denominator.len())?;
            for row in [&mut numerator, &mut denominator] {
                while row.len() < length {
                    row.push(LocalFieldElement::constant(Real::zero())?);
                }
            }
            let mut coefficients = reserved_row(length)?;
            for (mut n, d) in numerator.into_iter().zip(denominator) {
                n.negate();
                let mut row = array_row([n, d])?;
                trim_local_polynomial(&mut row, field)?;
                coefficients.push(row);
            }
            while coefficients.len() > 1
                && local_polynomial_is_zero(coefficients.last().expect("nonempty"), field)?
            {
                coefficients.pop();
            }
            if coefficients.len() == 1 && local_polynomial_is_zero(&coefficients[0], field)? {
                Ok(None)
            } else {
                Ok(Some(LocalImageCoefficients::Field(coefficients)))
            }
        }
    }
}

/// Take the determinant of multiplication by the image relation modulo the source fiber, then remove common coefficient content.
fn primitive_local_polynomial_image_norm(
    fiber: &[LocalFieldElement],
    image_coefficients: &[LocalPolynomial],
    field: &mut LocalAlgebraicField,
) -> Result<Option<Vec<Vec<Real>>>, LocalFieldError> {
    let fiber_degree = fiber
        .len()
        .checked_sub(1)
        .ok_or(LocalFieldError::Undecided)?;
    let matrix = local_polynomial_quotient_multiplication_matrix(fiber, image_coefficients, field)?;
    let local_image = polynomial_matrix::determinant(&matrix, fiber_degree, None, field)?;
    primitive_local_image_coefficients(local_image, field)
}

/// Removes source roots on which every image-parameter coefficient vanishes.
///
/// A polynomial `F(u)` independent of `z` divides `G(u,z)` over the selected
/// local field exactly when it divides every coefficient of `G` in `z`. Such
/// a factor makes the raw resultant identically zero but contributes no
/// isolated image roots. The returned factor remains explicit so the caller
/// can distinguish an unrelated conjugate component from its selected source
/// root lying on a genuinely positive-dimensional image.
fn saturate_identically_zero_image_fiber_factor(
    fiber: &[LocalFieldElement],
    image_coefficients: &[LocalPolynomial],
    retained_parameter: CurveResultantParameter,
    field: &mut LocalAlgebraicField,
) -> Result<Option<(Vec<LocalFieldElement>, BivariatePolynomial)>, LocalFieldError> {
    let image_coefficient_count = image_coefficients.iter().map(Vec::len).max().unwrap_or(1);
    let mut coefficients = reserved_row(image_coefficient_count)?;
    for image_power in 0..image_coefficient_count {
        let mut coefficient = reserved_row(image_coefficients.len())?;
        for source in image_coefficients {
            coefficient.push(match source.get(image_power) {
                Some(value) => value.copy_coefficients()?,
                None => LocalFieldElement::constant(Real::zero())?,
            });
        }
        trim_local_polynomial(&mut coefficient, field)?;
        if !local_polynomial_is_zero(&coefficient, field)? {
            coefficients.push(coefficient);
        }
    }
    // The GCD of the image-parameter coefficients is independent of the
    // residual source fiber. Compute it once, then intersect each successive
    // residual with that same content so every primary multiplicity is
    // removed even when the image contains the factor only once.
    let mut coefficients = coefficients.into_iter();
    let mut common_image_factor = coefficients.next().map_or_else(local_polynomial_zero, Ok)?;
    for coefficient in coefficients {
        common_image_factor =
            local_polynomial_greatest_common_divisor(common_image_factor, coefficient, field)?;
        if common_image_factor.len() == 1 {
            break;
        }
    }
    let mut residual = copy_local_polynomial(fiber)?;
    loop {
        let common_factor = local_polynomial_greatest_common_divisor(
            copy_local_polynomial(&residual)?,
            copy_local_polynomial(&common_image_factor)?,
            field,
        )?;
        if common_factor.len() == 1 {
            break;
        }
        residual = local_polynomial_divide_exact(residual, &common_factor, field)?;
        if residual.len() == 1 {
            break;
        }
    }
    if residual.len() == fiber.len() {
        return Ok(None);
    }
    let factor = local_polynomial_divide_exact(copy_local_polynomial(fiber)?, &residual, field)?;
    let residual = local_polynomial_clear_denominators(residual, field)?;
    let factor = local_polynomial_clear_denominators(factor, field)?;
    let factor =
        local_fiber_to_bivariate(factor, retained_parameter)?.ok_or(LocalFieldError::Undecided)?;
    Ok(Some((residual, factor)))
}

/// Transpose image-power rows into a bivariate equation with the retained parameter first, trimming proved zero trailing powers.
/// Keep one shared padding zero and reserve each complete row before
/// moving coefficients. No partial transpose is a candidate relation.
fn local_image_retained_relation(
    image: Vec<Vec<Real>>,
) -> Result<BivariatePolynomial, TryReserveError> {
    let retained_count = image.iter().map(Vec::len).max().unwrap_or(1);
    let mut coefficients = reserved_row(retained_count)?;
    let zero = Real::zero();
    for _ in 0..retained_count {
        let mut row = reserved_row(image.len())?;
        row.resize(image.len(), zero.clone());
        coefficients.push(row);
    }
    for (image_power, coefficient) in image.into_iter().enumerate() {
        for (retained_power, value) in coefficient.into_iter().enumerate() {
            coefficients[retained_power][image_power] = value;
        }
    }
    for row in &mut coefficients {
        trim_strict_exact_zero_storage(row);
    }
    while coefficients.len() > 1
        && coefficients
            .last()
            .is_some_and(|row| row.iter().all(strict_exact_zero_for_storage))
    {
        coefficients.pop();
    }
    Ok(BivariatePolynomial::new(coefficients))
}

/// Trim proved trailing zeros and rescale by the leading coefficient’s inverse when available.
fn normalize_projective_image_polynomial(mut coefficients: Vec<Real>) -> Vec<Real> {
    trim_strict_exact_zero_storage(&mut coefficients);
    if let Some(leading) = coefficients.last().cloned()
        && let Ok(inverse) = Real::one() / leading
    {
        for coefficient in &mut coefficients {
            *coefficient *= &inverse;
        }
    }
    coefficients
}

/// Remove trailing coefficients with strict zero evidence, preserving the constant slot of a nonempty input.
fn trim_strict_exact_zero_storage(coefficients: &mut Vec<Real>) {
    while coefficients.len() > 1
        && coefficients
            .last()
            .is_some_and(strict_exact_zero_for_storage)
    {
        coefficients.pop();
    }
}

/// Builds multiplication by one image relation in the pseudo-quotient ring
/// of the selected fiber. Pseudo-reduction uses only ring operations and one
/// shared power of the source leading coefficient, so every matrix entry
/// remains denominator-free in `K(α)`. Column j represents uʲ times the
/// relation, scaled by the leading coefficient raised to the source-variable
/// degree of the relation. Rows index increasing powers of u. A refused
/// square table or product row aborts the construction.
fn local_polynomial_quotient_multiplication_matrix(
    source: &[LocalFieldElement],
    relation: &[LocalPolynomial],
    field: &mut LocalAlgebraicField,
) -> Result<Vec<LocalPolynomial>, LocalFieldError> {
    let degree = source
        .len()
        .checked_sub(1)
        .ok_or(LocalFieldError::Undecided)?;
    let leading = source.last().ok_or(LocalFieldError::Undecided)?;
    if leading.is_zero(field)? {
        return Err(LocalFieldError::DivisionByZero);
    }
    let relation_degree = relation.len().saturating_sub(1);
    let matrix_len = degree
        .checked_mul(degree)
        .ok_or(LocalFieldError::StorageUnavailable)?;
    let product_len = degree
        .checked_add(relation_degree)
        .ok_or(LocalFieldError::StorageUnavailable)?;
    let mut matrix = reserved_row(matrix_len)?;
    // Every column writes exactly one entry per row. The private
    // placeholders never enter arithmetic or escape on error.
    check_work()?;
    matrix.resize_with(matrix_len, Vec::new);
    for column in 0..degree {
        check_work()?;
        let mut product = reserved_row(product_len)?;
        for _ in 0..product_len {
            product.push(local_polynomial_zero()?);
        }
        for (power, coefficient) in relation.iter().enumerate() {
            product[column + power] = copy_local_polynomial(coefficient)?;
        }
        for power in (degree..product_len).rev() {
            check_work()?;
            let eliminand = std::mem::take(&mut product[power]);
            let shift = power - degree;
            for coefficient in &mut product[..shift] {
                *coefficient = polynomial_matrix::scale(coefficient, leading, field)?;
            }
            for (source_power, source_coefficient) in source[..degree].iter().enumerate() {
                let index = shift + source_power;
                let retained = polynomial_matrix::scale(&product[index], leading, field)?;
                let removed = polynomial_matrix::scale(&eliminand, source_coefficient, field)?;
                product[index] = polynomial_matrix::combine(&retained, &removed, true, field)?;
            }
        }
        for row in 0..degree {
            matrix[row * degree + column] = std::mem::take(&mut product[row]);
        }
    }
    Ok(matrix)
}

/// Require denominator-free coefficients and remove common polynomial
/// content by exact division. A vanishing image has no primitive relation.
/// Refusing a GCD or division row stops before publishing any coefficients.
fn primitive_local_image_coefficients(
    mut image: LocalPolynomial,
    field: &mut LocalAlgebraicField,
) -> Result<Option<Vec<Vec<Real>>>, LocalFieldError> {
    trim_local_polynomial(&mut image, field)?;
    if image.len() == 1 && image[0].is_zero(field)? {
        return Ok(None);
    }
    if image
        .iter()
        .any(|coefficient| coefficient.denominator.is_some())
    {
        return Err(LocalFieldError::Undecided);
    }
    let mut content = None;
    for coefficient in &image {
        if coefficient.is_zero(field)? {
            continue;
        }
        content = Some(match content {
            Some(content) => {
                gcd_for_proof(content, copy_row(&coefficient.numerator)?, field.policy)?
            }
            None => copy_row(&coefficient.numerator)?,
        });
        if content.as_ref().is_some_and(|content| content.len() == 1) {
            break;
        }
    }
    let content = content.ok_or(LocalFieldError::Undecided)?;
    let mut rows = reserved_row(image.len())?;
    for coefficient in image {
        if coefficient.is_zero(field)? {
            rows.push(array_row([Real::zero()])?);
            continue;
        }
        if content.len() == 1 && content[0] == Real::one() {
            rows.push(coefficient.numerator);
            continue;
        }
        let (quotient, remainder) =
            divide_for_proof(coefficient.numerator, &content, field.policy)?;
        for coefficient in &remainder {
            if coefficient.zero_status() != ZeroKnowledge::Zero
                && field.compare(coefficient, &Real::zero())? != Ordering::Equal
            {
                return Err(LocalFieldError::Undecided);
            }
        }
        rows.push(quotient);
    }
    Ok(Some(rows))
}

/// Preserve the degree reached and its bound while returning the failure with no image or retained relation.
fn image_error(
    error: LocalFieldError,
    fiber_degree: usize,
    image_degree_bound: usize,
    certainty: Certainty,
) -> AlgebraicFiberPolynomialImageProjectionReport {
    let status = match error {
        LocalFieldError::InvalidEvidence | LocalFieldError::InvalidInterval => {
            Status::InvalidEvidence
        }
        LocalFieldError::UnsupportedCoefficient => Status::UnsupportedCoefficient,
        LocalFieldError::StorageUnavailable => Status::StorageUnavailable,
        LocalFieldError::BudgetExhausted => Status::BudgetExhausted,
        LocalFieldError::DivisionByZero | LocalFieldError::Undecided => Status::Undecided,
    };
    AlgebraicFiberPolynomialImageProjectionReport {
        status,
        coefficients: Vec::new(),
        retained_relation: None,
        identically_zero_fiber_factor: None,
        fiber_degree,
        image_degree_bound,
        certainty,
    }
}
