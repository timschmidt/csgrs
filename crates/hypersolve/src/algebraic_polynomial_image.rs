//! Polynomial-image construction for represented algebraic roots.
//!
//! For a selected root `P(α) = 0`, the image is the selected value `q(α)`.
//! Rational point witnesses and recognized constant relations give a linear
//! equation for the image. An affine map can reuse the Möbius transform.
//! The general path constructs a carrier proportional to `Res_x(P(x), q(x)−y)`
//! and selects the image of the original root among its real zeros.
//!
//! Elimination first tries a quotient-ring determinant. Its fallback computes
//! exact resultant samples at integer image coordinates and interpolates them.
//! A strict derivative sign over the source interval permits mapping the two
//! endpoints with their ownership. Otherwise closed interval Horner bounds
//! enclose the image. If the enclosure fails to isolate the intended root,
//! the selector can refine the source within its bounded schedule.

use std::borrow::Cow;
use std::cmp::Ordering;

use hyperlimit::PredicatePolicy;
use hyperreal::{Rational, Real};

use crate::RealInterval;

use crate::algebraic::{
    AlgebraicRootRepresentation, AlgebraicRootValidationReport, AlgebraicRootValidationStatus,
    transform_input_failure, validate_algebraic_root_representation,
};
use crate::algebraic_mobius::{
    AlgebraicRootMobiusTransformStatus, transform_algebraic_root_mobius,
};
use crate::integer_interpolation::{
    interpolate_integer_samples_up_to_scale, real_row, reserved_row, sturm_primitive_row,
};
use crate::resultant::{
    quotient_ring_resultant_polynomial, resultant_exact_rational_polynomials_value,
};
use crate::root_isolation::{
    AlgebraicImageEnclosure, IsolatedRootInterval, SturmError, certify_algebraic_image_interval,
    copy_row, square_free_part,
};

/// Largest sum of source and image degrees admitted by the bounded nonlinear resultant after source reduction.
const MAX_SYLVESTER_DIMENSION: usize = 8;

/// Status for constructing a polynomial image of a represented algebraic root.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum AlgebraicRootPolynomialImageStatus {
    /// An exact defining polynomial and a point or isolating interval select the image.
    Transformed,
    /// The input represented root failed structural validation.
    InvalidEvidence,
    /// The image polynomial has no coefficients.
    InvalidImagePolynomial,
    /// Bounded refinement could not certify one distinct image root.
    ImageIsolationFailed,
    /// The bounded exact resultant package refused the Sylvester dimension.
    UnsupportedDegree,
    /// The resultant polynomial or mapped interval failed validation.
    InvalidTransformedEvidence,
    /// Exact comparisons or scalar operations did not decide.
    Undecided,
    /// The enclosing operation declined required promotion or refinement work.
    BudgetExhausted,
    /// A source coefficient, bound, point witness or map coefficient has no
    /// stored rational payload required by this resultant implementation.
    UnsupportedScalarRepresentation,
    /// A checked map, normalization, quotient matrix, derivative or
    /// isolation row could not be reserved. A refused norm cannot
    /// trigger interpolation. No represented root was published.
    StorageUnavailable,
}

/// Report for `beta = q(alpha)`.
///
/// Report equality compares all four stored fields, including the diagnostic.
/// To compare the selected values of two successful images, use their
/// representations with [`crate::compare_algebraic_root_representations`].
#[derive(Clone, Debug, PartialEq)]
pub struct AlgebraicRootPolynomialImageReport {
    /// Final image-construction status.
    pub status: AlgebraicRootPolynomialImageStatus,
    /// Coefficients of `q` in ascending powers of the source variable. Reports
    /// issued after map normalization omit high zero coefficients. An
    /// unavailable map copy leaves this field empty. Check the status
    /// before interpreting an empty row as invalid input.
    pub image_coefficients: Vec<Real>,
    /// Resulting represented root when construction succeeds or when failed
    /// validation has useful evidence to inspect.
    pub representation: Option<AlgebraicRootRepresentation>,
    /// Compact diagnostic reason.
    pub message: Option<String>,
}

/// Construct an exact represented value for `q(alpha)`.
///
/// Supply at least one coefficient in ascending power order. Source coefficients,
/// interval endpoints, any explicit point witness, and map coefficients must
/// have stored rational payloads. The selected root itself can be irrational.
/// The constructor rechecks local evidence strictly and relies on the source
/// isolator's root count for an interval selection.
///
/// A success retains the source constraint, symbol and interval identifiers.
/// A rational image proved directly uses a singleton. General elimination
/// admits a sum of source and map degrees of at most eight, trying square-free
/// source reduction when the original degree sum exceeds that limit.
/// Elimination charges one algebraic promotion. After testing the original
/// interval, selection starts with eight batches of up to eight source
/// bisections. Subsequent batches double the cumulative depth while the
/// enclosure has a decisive count and needs further separation. A point,
/// stalled bounds or the machine depth limit ends refinement. Use
/// [a work scope](crate::work_budget::with_budget) to bound bisections.
/// Failure to isolate an image within the refinement schedule yields
/// [`AlgebraicRootPolynomialImageStatus::ImageIsolationFailed`]. Exhaustion
/// of the enclosing work budget yields [`AlgebraicRootPolynomialImageStatus::BudgetExhausted`].
/// A refused proof row yields [`AlgebraicRootPolynomialImageStatus::StorageUnavailable`]
/// without retrying with a narrower source interval. This does not bound
/// determinant scratch, scalar arithmetic or diagnostic strings.
pub fn transform_algebraic_root_polynomial_image(
    root: &AlgebraicRootRepresentation,
    image_coefficients: &[Real],
    policy: PredicatePolicy,
) -> AlgebraicRootPolynomialImageReport {
    let policy = policy.certified_only();
    let input_failure = |status, message| match copy_row(image_coefficients) {
        Ok(row) => polynomial_image_report(status, row, None, Some(message)),
        Err(_) => unavailable_image(Vec::new()),
    };
    if let Some(error) = crate::work_budget::exhaustion() {
        return input_failure(
            AlgebraicRootPolynomialImageStatus::BudgetExhausted,
            error.to_string(),
        );
    }
    if let Some(status) = transform_input_failure(
        &[root],
        AlgebraicRootPolynomialImageStatus::InvalidEvidence,
        AlgebraicRootPolynomialImageStatus::Undecided,
    ) {
        return input_failure(
            status,
            "algebraic root representation must be valid before transformation".to_owned(),
        );
    }
    if root
        .polynomial_coefficients
        .iter()
        .any(|coefficient| coefficient.exact_rational_ref().is_none())
        || root.interval.lower.exact_rational_ref().is_none()
        || root.interval.upper.exact_rational_ref().is_none()
        || root
            .interval
            .exact_root
            .as_ref()
            .is_some_and(|witness| witness.exact_rational_ref().is_none())
    {
        return input_failure(
            AlgebraicRootPolynomialImageStatus::UnsupportedScalarRepresentation,
            "polynomial image construction requires exact-rational source evidence".to_owned(),
        );
    }
    if image_coefficients.is_empty() {
        return polynomial_image_report(
            AlgebraicRootPolynomialImageStatus::InvalidImagePolynomial,
            Vec::new(),
            None,
            Some("polynomial image construction requires at least one coefficient".to_owned()),
        );
    }
    if image_coefficients
        .iter()
        .any(|coefficient| coefficient.exact_rational_ref().is_none())
    {
        return input_failure(
            AlgebraicRootPolynomialImageStatus::UnsupportedScalarRepresentation,
            "polynomial image construction requires a nonempty exact-rational polynomial"
                .to_owned(),
        );
    }
    let Ok(image) = copy_row(trim_exact_rational_polynomial(image_coefficients)) else {
        return unavailable_image(Vec::new());
    };
    if image.len() == 1 {
        let value = image[0].clone();
        return exact_constant_image(root, image, value);
    }
    if let Some(witness) = root.exact_point_witness() {
        let Some(value) = evaluate_rational_polynomial(&image, witness) else {
            return polynomial_image_report(
                AlgebraicRootPolynomialImageStatus::Undecided,
                image,
                None,
                Some("could not evaluate an exact rational source witness".to_owned()),
            );
        };
        return exact_constant_image(root, image, value);
    }
    if image.len() > 2
        && let Some(value) = exact_constant_source_relation(&root.polynomial_coefficients, &image)
    {
        return exact_constant_image(root, image, value);
    }
    if image.len() == 2 {
        let affine = transform_algebraic_root_mobius(
            root,
            image[1].clone(),
            image[0].clone(),
            Real::zero(),
            Real::one(),
            policy,
        );
        if affine.status == AlgebraicRootMobiusTransformStatus::StorageUnavailable {
            return unavailable_image(image);
        }
        if affine.status == AlgebraicRootMobiusTransformStatus::BudgetExhausted {
            return polynomial_image_report(
                AlgebraicRootPolynomialImageStatus::BudgetExhausted,
                image,
                None,
                affine.message,
            );
        }
        if affine.status == AlgebraicRootMobiusTransformStatus::Transformed
            && let Some(mut representation) = affine.representation
        {
            let polynomial = match sturm_primitive_row(&representation.polynomial_coefficients) {
                Err(_) => return unavailable_image(image),
                Ok(value) => value,
            };
            if let Some(polynomial) = polynomial {
                representation.polynomial_coefficients = polynomial;
                representation.validation =
                    validate_algebraic_root_representation(&representation, policy);
                if representation.is_valid() {
                    return polynomial_image_report(
                        AlgebraicRootPolynomialImageStatus::Transformed,
                        image,
                        Some(representation),
                        None,
                    );
                }
            }
        }
    }

    let image_degree = image.len() - 1;
    let mut source_polynomial: Cow<'_, [Real]> = Cow::Borrowed(&root.polynomial_coefficients);
    if (source_polynomial.len() - 1)
        .checked_add(image_degree)
        .is_none_or(|dimension| dimension > MAX_SYLVESTER_DIMENSION)
    {
        let Ok(row) = copy_row(&source_polynomial) else {
            return unavailable_image(image);
        };
        source_polynomial = match square_free_part(row, PredicatePolicy::STRICT) {
            Ok(reduced) => Cow::Owned(reduced),
            Err(SturmError::StorageUnavailable) => return unavailable_image(image),
            Err(_) => {
                return polynomial_image_report(
                    AlgebraicRootPolynomialImageStatus::Undecided,
                    image,
                    None,
                    Some("could not square-free an oversized polynomial-image carrier".to_owned()),
                );
            }
        };
        if image.len() > 2
            && let Some(value) = exact_constant_source_relation(&source_polynomial, &image)
        {
            return exact_constant_image(root, image, value);
        }
    }
    let source_degree = source_polynomial.len() - 1;
    let Some(sylvester_dimension) = source_degree.checked_add(image_degree) else {
        return polynomial_image_report(
            AlgebraicRootPolynomialImageStatus::UnsupportedDegree,
            image,
            None,
            Some("polynomial image resultant dimension overflowed".to_owned()),
        );
    };
    if sylvester_dimension > MAX_SYLVESTER_DIMENSION {
        return polynomial_image_report(
            AlgebraicRootPolynomialImageStatus::UnsupportedDegree,
            image,
            None,
            Some(
                "polynomial image resultant exceeds the bounded exact resultant package".to_owned(),
            ),
        );
    }

    if let Err(error) =
        crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1)
    {
        return polynomial_image_report(
            AlgebraicRootPolynomialImageStatus::BudgetExhausted,
            image,
            None,
            Some(error.to_string()),
        );
    }
    let polynomial_coefficients = match resultant_polynomial_for_image(&source_polynomial, &image) {
        Ok(row) => row,
        Err(SturmError::StorageUnavailable) => return unavailable_image(image),
        Err(_) => {
            return polynomial_image_report(
                AlgebraicRootPolynomialImageStatus::Undecided,
                image,
                None,
                Some("could not construct resultant image polynomial exactly".to_owned()),
            );
        }
    };
    let interval = match certified_polynomial_image_interval(
        &source_polynomial,
        &root.interval,
        &image,
        &polynomial_coefficients,
    ) {
        Ok(interval) => interval,
        Err(SturmError::StorageUnavailable) => return unavailable_image(image),
        Err(_) => {
            return polynomial_image_report(
                AlgebraicRootPolynomialImageStatus::ImageIsolationFailed,
                image,
                None,
                Some("could not certify a one-root polynomial image interval".to_owned()),
            );
        }
    };
    let mut representation = AlgebraicRootRepresentation {
        constraint_index: root.constraint_index,
        symbol: root.symbol,
        interval_index: root.interval_index,
        polynomial_coefficients,
        interval,
        validation: AlgebraicRootValidationReport {
            status: AlgebraicRootValidationStatus::Valid,
            message: None,
        },
    };
    representation.validation = validate_algebraic_root_representation(&representation, policy);
    if !representation.is_valid() {
        return polynomial_image_report(
            AlgebraicRootPolynomialImageStatus::InvalidTransformedEvidence,
            image,
            Some(representation),
            Some("polynomial image evidence did not validate".to_owned()),
        );
    }

    polynomial_image_report(
        AlgebraicRootPolynomialImageStatus::Transformed,
        image,
        Some(representation),
        None,
    )
}

/// Report the refused row without attempting to rebuild it or its diagnostic.
fn unavailable_image(image: Vec<Real>) -> AlgebraicRootPolynomialImageReport {
    polynomial_image_report(
        AlgebraicRootPolynomialImageStatus::StorageUnavailable,
        image,
        None,
        None,
    )
}

/// Represent a known rational image value by its linear equation and exact singleton, keeping the source identifiers.
fn exact_constant_image(
    root: &AlgebraicRootRepresentation,
    image: Vec<Real>,
    value: Real,
) -> AlgebraicRootPolynomialImageReport {
    let interval = IsolatedRootInterval {
        lower: value.clone(),
        upper: value.clone(),
        exact_root: Some(value.clone()),
        distinct_root_count: 1,
    };
    let Ok(mut polynomial_coefficients) = reserved_row(2) else {
        return unavailable_image(image);
    };
    polynomial_coefficients.extend([-value, Real::one()]);
    let representation = AlgebraicRootRepresentation {
        constraint_index: root.constraint_index,
        symbol: root.symbol,
        interval_index: root.interval_index,
        polynomial_coefficients,
        interval,
        validation: AlgebraicRootValidationReport {
            status: AlgebraicRootValidationStatus::Valid,
            message: None,
        },
    };
    debug_assert_eq!(
        validate_algebraic_root_representation(&representation, PredicatePolicy::STRICT).status,
        AlgebraicRootValidationStatus::Valid,
        "canonical exact polynomial-image output must validate",
    );
    // Only reached after the entry exhaustion check and before any charged
    // work. Constructing a constant witness does not need a second TLS lookup.
    AlgebraicRootPolynomialImageReport {
        status: AlgebraicRootPolynomialImageStatus::Transformed,
        image_coefficients: image,
        representation: Some(representation),
        message: None,
    }
}

/// Detect q=kP+c by comparing exact rational coefficients. At every selected root of P the image equals c.
fn exact_constant_source_relation(source: &[Real], image: &[Real]) -> Option<Real> {
    if source.len() <= 1 || source.len() != image.len() {
        return None;
    }
    for (source_coefficient, image_coefficient) in source[1..source.len() - 1]
        .iter()
        .zip(&image[1..image.len() - 1])
    {
        let source_is_zero = source_coefficient.exact_rational_ref()?.is_zero();
        let image_is_zero = image_coefficient.exact_rational_ref()?.is_zero();
        if source_is_zero != image_is_zero {
            return None;
        }
    }
    let source_leading = source.last()?.exact_rational_ref()?;
    if source_leading.is_zero() {
        return None;
    }
    let image_leading = image.last()?.exact_rational_ref()?;
    let scale = image_leading / source_leading;
    for (source_coefficient, image_coefficient) in source[1..source.len() - 1]
        .iter()
        .zip(&image[1..image.len() - 1])
    {
        let source_coefficient = source_coefficient.exact_rational_ref()?;
        if source_coefficient.is_zero() {
            continue;
        }
        if image_coefficient.exact_rational_ref()? != &(source_coefficient * &scale) {
            return None;
        }
    }
    let constant = image[0].exact_rational_ref()? - &(source[0].exact_rational_ref()? * scale);
    Some(Real::from(constant))
}

/// Eliminate the source parameter from P(x) and q(x)−y to obtain the
/// image carrier up to scale. Only a live work scope permits interpolation
/// after a declined determinant. A refused determinant, normalization,
/// sample or shifted map row stops elimination.
fn resultant_polynomial_for_image(
    source_polynomial: &[Real],
    image_polynomial: &[Real],
) -> Result<Vec<Real>, SturmError> {
    let source_degree = source_polynomial.len() - 1;
    let source_polynomial = sturm_primitive_row(source_polynomial)?.ok_or(SturmError::Undecided)?;
    let (image_polynomial, image_scale) = primitive_integer_image_relation(image_polynomial)?;
    let mut polynomial = if let Some(coefficients) = quotient_ring_resultant_polynomial(
        &source_polynomial,
        &image_polynomial,
        std::slice::from_ref(&image_scale),
    )? {
        coefficients
    } else {
        // The enclosing report preserves the work receipt. Never sample
        // after a refused coefficient-growth limit or cancellation.
        if crate::work_budget::exhaustion().is_some() {
            return Err(SturmError::Undecided);
        }
        let mut samples = reserved_row(source_degree + 1)?;
        for sample in 0..=source_degree {
            let y = Real::from(sample as i64) * image_scale.clone();
            let mut shifted_image = copy_row(&image_polynomial)?;
            shifted_image[0] = shifted_image[0].clone() - y;
            let resultant =
                resultant_exact_rational_polynomials_value(&source_polynomial, &shifted_image, -64)
                    .map_err(crate::UnivariateResultantError::image_error)?;
            samples.push(resultant);
        }
        interpolate_integer_samples_up_to_scale(&samples)?.ok_or(SturmError::Undecided)?
    };
    if source_degree % 2 == 1 {
        for coefficient in &mut polynomial {
            *coefficient = -coefficient.clone();
        }
    }
    trim_owned_exact_rational_polynomial(polynomial).ok_or(SturmError::Undecided)
}

/// Clear denominators jointly in q and the unit y coefficient, preserving their relative scale in q(x)−y.
fn primitive_integer_image_relation(
    image_polynomial: &[Real],
) -> Result<(Vec<Real>, Real), SturmError> {
    let y_coefficient = Rational::one();
    let mut rationals = reserved_row(image_polynomial.len() + 1)?;
    for coefficient in image_polynomial {
        rationals.push(
            coefficient
                .exact_rational_ref()
                .ok_or(SturmError::Undecided)?,
        );
    }
    rationals.push(&y_coefficient);
    let mut integers = Vec::new();
    Rational::write_primitive_bigint_ratio(&rationals, &mut integers)?;
    let mut coefficients = real_row(integers)?;
    let image_scale = coefficients.pop().ok_or(SturmError::Undecided)?;
    Ok((coefficients, image_scale))
}

/// Map a point or the two endpoints of an interval with certified monotonicity, transporting endpoint inclusion.
fn polynomial_image_interval(
    interval: &IsolatedRootInterval,
    image_polynomial: &[Real],
) -> Option<AlgebraicImageEnclosure> {
    if let Some(root) = &interval.exact_root {
        return Some(AlgebraicImageEnclosure::point(
            evaluate_rational_polynomial(image_polynomial, root)?,
        ));
    }
    AlgebraicImageEnclosure::monotone(
        evaluate_rational_polynomial(image_polynomial, &interval.lower)?,
        evaluate_rational_polynomial(image_polynomial, &interval.upper)?,
    )
}

/// Bound the image over successive source enclosures until the resultant
/// owns exactly one root. A refused derivative or selection row stops
/// the proof even when a narrower enclosure might suffice.
fn certified_polynomial_image_interval(
    source_polynomial: &[Real],
    source_interval: &IsolatedRootInterval,
    image_polynomial: &[Real],
    resultant_polynomial: &[Real],
) -> Result<IsolatedRootInterval, SturmError> {
    let derivative = derivative_coefficients(image_polynomial)?;
    certify_algebraic_image_interval(
        source_polynomial,
        source_interval,
        resultant_polynomial,
        // The entry checks require rational data. Both endpoint
        // transport and interval Horner converge to the selected value.
        crate::algebraic::image_refinement_batches(|| true),
        |source_interval| {
            Ok(polynomial_image_enclosure(
                source_interval,
                image_polynomial,
                &derivative,
            ))
        },
    )
}

/// Transport endpoint ownership on a monotone interval, otherwise enclose all polynomial values in closed Horner bounds.
fn polynomial_image_enclosure(
    interval: &IsolatedRootInterval,
    image_polynomial: &[Real],
    derivative: &[Real],
) -> Option<AlgebraicImageEnclosure> {
    if interval.exact_root.is_some()
        || certify_polynomial_interval_sign(derivative, interval)
            .is_some_and(|sign| sign != Ordering::Equal)
    {
        return polynomial_image_interval(interval, image_polynomial);
    }
    let image = evaluate_interval_polynomial(
        image_polynomial,
        &RealInterval {
            lower: interval.lower.clone(),
            upper: interval.upper.clone(),
        },
    )?;
    Some(AlgebraicImageEnclosure {
        lower: image.lower,
        upper: image.upper,
        lower_included: true,
        upper_included: true,
    })
}

/// Read a strict sign or singleton zero from rational interval Horner bounds, declining an inseparable sign.
fn certify_polynomial_interval_sign(
    polynomial: &[Real],
    interval: &IsolatedRootInterval,
) -> Option<Ordering> {
    if polynomial.is_empty() {
        return Some(Ordering::Equal);
    }
    let value_interval = evaluate_rational_interval_polynomial(
        polynomial,
        &RealInterval {
            lower: interval.lower.clone(),
            upper: interval.upper.clone(),
        },
    )?;
    let lower = rational_sign(&value_interval.lower);
    let upper = rational_sign(&value_interval.upper);
    if lower == Ordering::Greater {
        Some(Ordering::Greater)
    } else if upper == Ordering::Less {
        Some(Ordering::Less)
    } else if lower == Ordering::Equal && upper == Ordering::Equal {
        Some(Ordering::Equal)
    } else {
        None
    }
}

/// Differentiate the ascending power coefficients, scaling each nonconstant term by its exponent.
fn derivative_coefficients(polynomial: &[Real]) -> Result<Vec<Real>, SturmError> {
    let mut derivative = reserved_row(polynomial.len().saturating_sub(1))?;
    for (degree, coefficient) in polynomial.iter().enumerate().skip(1) {
        let rational = coefficient
            .exact_rational_ref()
            .ok_or(SturmError::Undecided)?;
        derivative.push(Real::from(rational * Rational::new(degree as i64)));
    }
    Ok(derivative)
}

/// Evaluate at a rational point by Horner arithmetic, declining coefficients without rational payloads.
fn evaluate_rational_polynomial(polynomial: &[Real], point: &Real) -> Option<Real> {
    let point = point.exact_rational_ref()?;
    let mut coefficients = polynomial.iter().rev();
    let mut value = coefficients.next()?.exact_rational_ref()?.clone();
    for coefficient in coefficients {
        value = &value * point + coefficient.exact_rational_ref()?;
    }
    Some(Real::from(value))
}

/// Lift the rational Horner range to exact real endpoints for image selection.
fn evaluate_interval_polynomial(polynomial: &[Real], point: &RealInterval) -> Option<RealInterval> {
    let value = evaluate_rational_interval_polynomial(polynomial, point)?;
    Some(RealInterval {
        lower: Real::from(value.lower),
        upper: Real::from(value.upper),
    })
}

/// Enclose values on rational bounds with the leading sign controlling the first Horner product.
fn evaluate_rational_interval_polynomial(
    polynomial: &[Real],
    point: &RealInterval,
) -> Option<RationalValueInterval> {
    let point = RationalValueInterval {
        lower: point.lower.exact_rational_ref()?.clone(),
        upper: point.upper.exact_rational_ref()?.clone(),
    };
    let mut coefficients = polynomial.iter().rev();
    let Some(leading) = coefficients.next() else {
        return Some(RationalValueInterval {
            lower: Rational::zero(),
            upper: Rational::zero(),
        });
    };
    let leading = leading.exact_rational_ref()?;
    let mut value = RationalValueInterval {
        lower: leading.clone(),
        upper: leading.clone(),
    };
    if let Some(coefficient) = coefficients.next() {
        let (lower, upper) = if leading.is_negative() {
            (leading * &point.upper, leading * &point.lower)
        } else {
            (leading * &point.lower, leading * &point.upper)
        };
        let coefficient = coefficient.exact_rational_ref()?;
        value = RationalValueInterval {
            lower: lower + coefficient,
            upper: upper + coefficient,
        };
    }
    for coefficient in coefficients {
        let product = rational_interval_mul(&value, &point)?;
        let coefficient = coefficient.exact_rational_ref()?;
        value = RationalValueInterval {
            lower: product.lower + coefficient,
            upper: product.upper + coefficient,
        };
    }
    Some(value)
}

/// Closed finite rational bounds used by the image and derivative enclosure filters.
struct RationalValueInterval {
    /// Least admitted enclosure value.
    lower: Rational,
    /// Greatest admitted enclosure value.
    upper: Rational,
}

/// Choose the extremes of all four rational endpoint products.
fn rational_interval_mul(
    left: &RationalValueInterval,
    right: &RationalValueInterval,
) -> Option<RationalValueInterval> {
    let mut products = [
        &left.lower * &right.lower,
        &left.lower * &right.upper,
        &left.upper * &right.lower,
        &left.upper * &right.upper,
    ];
    sort_rationals(&mut products)?;
    let [lower, _, _, upper] = products;
    Some(RationalValueInterval { lower, upper })
}

/// Borrow the prefix remaining after high rational zeros, keeping one coefficient for a nonempty zero polynomial.
fn trim_exact_rational_polynomial(polynomial: &[Real]) -> &[Real] {
    let mut len = polynomial.len();
    while len > 1
        && polynomial[len - 1]
            .exact_rational_ref()
            .is_some_and(Rational::is_zero)
    {
        len -= 1;
    }
    &polynomial[..len]
}

/// Trim high zeros in owned storage and require rational payloads throughout the remaining polynomial.
fn trim_owned_exact_rational_polynomial(mut polynomial: Vec<Real>) -> Option<Vec<Real>> {
    if polynomial.is_empty() {
        return None;
    }
    while polynomial.len() > 1
        && polynomial
            .last()?
            .exact_rational_ref()
            .is_some_and(Rational::is_zero)
    {
        polynomial.pop();
    }
    polynomial
        .iter()
        .all(|coefficient| coefficient.exact_rational_ref().is_some())
        .then_some(polynomial)
}

/// Map an exact rational coefficient to its order relative to zero.
fn rational_sign(value: &Rational) -> Ordering {
    if value.is_negative() {
        Ordering::Less
    } else if value.is_zero() {
        Ordering::Equal
    } else {
        Ordering::Greater
    }
}

/// Insertion-sort the rational endpoint products for selection of the lower and upper bound.
fn sort_rationals(values: &mut [Rational]) -> Option<()> {
    for index in 1..values.len() {
        let mut cursor = index;
        while cursor > 0 {
            if values[cursor].partial_cmp(&values[cursor - 1])? != Ordering::Less {
                break;
            }
            values.swap(cursor, cursor - 1);
            cursor -= 1;
        }
    }
    Some(())
}

/// Pair the authored map with its image outcome. A reached work limit suppresses publication of a representation.
fn polynomial_image_report(
    mut status: AlgebraicRootPolynomialImageStatus,
    image_coefficients: Vec<Real>,
    mut representation: Option<AlgebraicRootRepresentation>,
    mut message: Option<String>,
) -> AlgebraicRootPolynomialImageReport {
    if let Some(error) = crate::work_budget::exhaustion() {
        status = AlgebraicRootPolynomialImageStatus::BudgetExhausted;
        representation = None;
        message = Some(error.to_string());
    }
    AlgebraicRootPolynomialImageReport {
        status,
        image_coefficients,
        representation,
        message,
    }
}

#[cfg(test)]
mod tests;
