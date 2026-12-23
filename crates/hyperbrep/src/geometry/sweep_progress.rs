//! Sweep progress, straight images and positive sections in sweeps and lofts.

use super::*;
use crate::reservation::{collect_geometry, geometry_table, reserved_geometry_buffer};

/// How a certified sweep path advances through its parallel section planes.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum SweepProgress {
    /// Plane progress is an exact affine function of the path parameter, so
    /// one exact division gives the section parameter of a point.
    Affine,
    /// Plane progress has a certified positive derivative on the closed
    /// parameter domain without being affine. A point's section parameter is
    /// the path's unique exact contact with the point's section plane. This is
    /// admitted only for a fixed profile frame.
    Monotone,
}

/// Certifies that a rational Bézier path with positive weights crosses the
/// planes `normal · x = c` with strictly positive speed at every parameter of
/// the closed unit domain.
///
/// Write the plane progress as `h = N / W`. The exact affine identity
/// `N = (start + (end - start) t) W` is tried first. Otherwise `h' > 0` on
/// `[0, 1]` exactly when `D = N'W - NW' > 0` there, since `W > 0`. `D` is
/// written in the degree `2d - 1` Bernstein basis; nonnegative coefficients
/// with positive endpoint coefficients prove positivity. If an interior
/// coefficient is negative, an exact Sturm count of the roots of `D` in
/// `(0, 1]` decides. A zero of `h'` anywhere, including a stationary endpoint
/// such as `h = t²`, is outside this certificate and returns `None`, as does
/// progress that decreases somewhere although its endpoints increase.
/// Mismatched lengths and fewer than two controls also return `None`.
/// Refused coefficient storage, arithmetic failures and unresolved
/// signs propagate. The local arrays have linear length. The polynomial
/// solver and exact scalar operations have separate storage costs.
pub(crate) fn certified_sweep_progress(
    control_points: &[Point3],
    weights: &[Real],
    normal: &Vector3,
) -> GeometryResult<Option<SweepProgress>> {
    let Some(degree) = control_points
        .len()
        .checked_sub(1)
        .filter(|degree| *degree > 0)
    else {
        return Ok(None);
    };
    let elevated_degree = control_points.len();
    if weights.len() != control_points.len() {
        return Ok(None);
    }
    let scalar = |point: &Point3| normal.dot(&Vector3::from(point.clone()));
    let start = scalar(&control_points[0]);
    let end = scalar(&control_points[degree]);
    if decided_order(compare_reals(
        &(&end - &start),
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Greater
    {
        return Ok(None);
    }
    let mut numerators = geometry_table(
        control_points
            .iter()
            .zip(weights)
            .map(|(control, weight)| weight * scalar(control)),
    )?;
    if affine_progress_identity(&numerators, weights, &start, &end, elevated_degree)? {
        return Ok(Some(SweepProgress::Affine));
    }
    if monotone_progress_certificate(
        control_points,
        weights,
        &start,
        scalar,
        false,
        &mut numerators,
    )? {
        Ok(Some(SweepProgress::Monotone))
    } else {
        Ok(None)
    }
}

/// Proves an injective straight image with possibly isolated stationary
/// parameters. Returned Bernstein values retain the exact authored progress
/// in a regular planar side chart; they do not assert a regular source chart.
/// Callers supply at least two controls and one certified positive weight per
/// control. A successful result contains the normalized scalar controls in
/// source order, to be used with those same rational Bézier weights.
/// Nonnegative polynomial `N'W - NW'` then has only finitely many zeros, so
/// every nonempty parameter interval has positive integrated progress.
/// Decline a noncollinear path or a reversal. An undecided sign or a
/// refused coefficient buffer cannot establish a straight image.
pub(crate) fn certified_straight_sweep_image(
    control_points: &[Point3],
    weights: &[Real],
    normal: &Vector3,
) -> GeometryResult<Option<Vec<Real>>> {
    let start = &control_points[0];
    let end = &control_points[control_points.len() - 1];
    let direction = end - start;
    let progress = normal.dot(&direction);
    if decided_order(compare_reals(
        &progress,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Greater
    {
        return Ok(None);
    }
    for point in control_points {
        if !strict_values_equal(
            &(point - start).cross(&direction).norm_squared(),
            &Real::zero(),
        )? {
            return Ok(None);
        }
    }
    let scalar = |point: &Point3| normal.dot(&Vector3::from(point.clone()));
    let mut numerators = reserved_geometry_buffer(control_points.len())?;
    if !monotone_progress_certificate(
        control_points,
        weights,
        &scalar(start),
        scalar,
        true,
        &mut numerators,
    )? {
        return Ok(None);
    }
    // Return unweighted controls for use with the original weights.
    for (value, point) in numerators.iter_mut().zip(control_points) {
        *value = (normal.dot(&(point - start)) / &progress).map_err(GeometryError::Numeric)?;
    }
    Ok(Some(numerators))
}

/// Compare each degree-elevated numerator control with the corresponding control
/// of the product of the affine endpoint interpolant and the denominator.
/// Both sides use the same positive degree-elevation factor.
fn affine_progress_identity(
    numerators: &[Real],
    weights: &[Real],
    start: &Real,
    end: &Real,
    elevated_degree: usize,
) -> GeometryResult<bool> {
    let degree = elevated_degree - 1;
    for index in 0..=elevated_degree {
        let lower_count = Real::from(
            u128::try_from(elevated_degree - index).expect("usize is representable as u128"),
        );
        let upper_count =
            Real::from(u128::try_from(index).expect("usize is representable as u128"));
        let elevated_numerator = (if index <= degree {
            &lower_count * &numerators[index]
        } else {
            Real::zero()
        }) + if index > 0 {
            &upper_count * &numerators[index - 1]
        } else {
            Real::zero()
        };
        let affine_times_weight = (if index <= degree {
            &lower_count * start * &weights[index]
        } else {
            Real::zero()
        }) + if index > 0 {
            &upper_count * end * &weights[index - 1]
        } else {
            Real::zero()
        };
        if !strict_values_equal(&elevated_numerator, &affine_times_weight)? {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Sign certificate for `D = N'W - NW'`, where `N = Σ wᵢ hᵢ Bᵢᵈ` and
/// `W = Σ wᵢ Bᵢᵈ`. With `aᵢ = wᵢ hᵢ`, the coefficient of `Bₖ²ᵈ⁻¹` is a
/// positive multiple of
/// `Eₖ = Σ_{i+j=k} C(d-1,i) C(d,j) ((aᵢ₊₁ - aᵢ) wⱼ - (wᵢ₊₁ - wᵢ) aⱼ)`.
/// Translating `h` leaves `D` unchanged, so heights are taken from `start`.
/// For regular progress both endpoint rates must be positive. If a negative
/// Bernstein coefficient is inconclusive, use a Sturm count to exclude roots.
/// Straight-image admission allows stationary points and instead asks whether
/// the polynomial is nonnegative on the entire closed unit interval.
/// Reuse the caller's reserved numerator array, replacing any affine
/// trial with translated heights. Allocate a power table only when
/// direct signs do not suffice. Propagate allocation and solver errors.
fn monotone_progress_certificate(
    control_points: &[Point3],
    weights: &[Real],
    start: &Real,
    scalar: impl Fn(&Point3) -> Real,
    allow_stationary: bool,
    numerators: &mut Vec<Real>,
) -> GeometryResult<bool> {
    let degree = control_points.len() - 1;
    let count = degree
        .checked_mul(2)
        .ok_or(GeometryError::Numeric(hyperreal::Problem::OutOfRange))?;
    let product_degree = count - 1;
    numerators.clear();
    debug_assert!(numerators.capacity() >= control_points.len());
    numerators.extend(
        control_points
            .iter()
            .zip(weights)
            .map(|(control, weight)| weight * (scalar(control) - start)),
    );
    let derivative_binomials =
        collect_geometry((0..degree).map(|index| binomial_real(degree - 1, index)))?;
    let binomials =
        collect_geometry((0..control_points.len()).map(|index| binomial_real(degree, index)))?;
    let mut coefficients = reserved_geometry_buffer(count)?;
    let mut interior_negative = false;
    for product_index in 0..=product_degree {
        let mut coefficient = Real::zero();
        for first in product_index.saturating_sub(degree)..=product_index.min(degree - 1) {
            let second = product_index - first;
            let numerator_step = &numerators[first + 1] - &numerators[first];
            let weight_step = &weights[first + 1] - &weights[first];
            coefficient += &derivative_binomials[first]
                * &binomials[second]
                * (numerator_step * &weights[second] - weight_step * &numerators[second]);
        }
        let endpoint = product_index == 0 || product_index == product_degree;
        match decided_order(compare_reals(
            &coefficient,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? {
            Ordering::Greater => {}
            // A nonpositive endpoint rate is a stationary or retreating start
            // or end, not merely a weak sufficient certificate.
            Ordering::Equal | Ordering::Less if endpoint && !allow_stationary => return Ok(false),
            Ordering::Equal => {}
            Ordering::Less => interior_negative = true,
        }
        coefficients.push(coefficient);
    }
    if !interior_negative {
        return Ok(true);
    }
    // `D / d = Σ Eₖ tᵏ (1 - t)²ᵈ⁻¹⁻ᵏ` in the power basis.
    let mut power = reserved_geometry_buffer(count)?;
    power.resize(count, Real::zero());
    for (index, coefficient) in coefficients.iter().enumerate() {
        for offset in 0..=product_degree - index {
            let term = coefficient * binomial_real(product_degree - index, offset)?;
            if offset % 2 == 0 {
                power[index + offset] += term;
            } else {
                power[index + offset] -= term;
            }
        }
    }
    if allow_stationary {
        return hypersolve::root_isolation::prove_univariate_nonnegativity(
            &power,
            &Real::zero(),
            &Real::one(),
            crate::STRICT_PREDICATES,
        )
        .map_err(polynomial_proof_error);
    }
    no_unit_interval_roots(&power)
}

/// Form the coefficients of the weighted axis cross product and the
/// squared denominator in increasing Bernstein order. The three
/// nonempty slices must have equal length. Check the doubled degree
/// before evaluating any coefficient. Callers decide planarity and
/// constant area in their own predicate order, stopping at the first
/// error. Each term uses exact ratios for its three binomial factors.
pub(crate) fn sweep_frame_product<'a>(
    u: &'a [Vector3],
    v: &'a [Vector3],
    weights: &'a [Real],
) -> GeometryResult<impl ExactSizeIterator<Item = GeometryResult<(Vector3, Real)>> + 'a> {
    let degree = weights.len() - 1;
    let product_degree = degree
        .checked_mul(2)
        .ok_or(GeometryError::Numeric(hyperreal::Problem::OutOfRange))?;
    Ok((0..product_degree + 1).map(move |index| {
        let mut cross = Vector3::zero();
        let mut square = Real::zero();
        for first in index.saturating_sub(degree)..=degree.min(index) {
            let second = index - first;
            let coefficient = bernstein_product_coefficient(degree, first, second)?;
            let weighted_u = u[first].clone() * &weights[first];
            let weighted_v = v[second].clone() * &weights[second];
            cross = cross + weighted_u.cross(&weighted_v) * &coefficient;
            square += &coefficient * &weights[first] * &weights[second];
        }
        Ok((cross, square))
    }))
}

/// Factor of the degree-2d basis function at i+j in the product
/// of the degree-d functions at i and j. Both indices must be at
/// most d. Reject degree overflow before computing either binomial.
fn bernstein_product_coefficient(
    degree: usize,
    first: usize,
    second: usize,
) -> GeometryResult<Real> {
    let product_degree = degree
        .checked_mul(2)
        .ok_or(GeometryError::Numeric(hyperreal::Problem::OutOfRange))?;
    let numerator = binomial_real(degree, first)? * binomial_real(degree, second)?;
    (numerator / binomial_real(product_degree, first + second)?).map_err(GeometryError::Numeric)
}

/// Integrate the relative oriented section area for a frame with a
/// common positive control weight. The caller supplies its nonempty
/// Bernstein determinant numerator divided by the squared initial
/// normal length, before removing the common weight squared.
///
/// End coefficients are the endpoint values. Nonnegative interior
/// coefficients suffice because the endpoint basis functions are
/// positive in the open interval. A negative interior control calls
/// for an exact discriminant or root count, including repeated roots.
/// Return `None` for a collapse or reversal. Unresolved arithmetic
/// remains an error. Refusing the power series or a Sturm row reports
/// exhaustion. Basis conversion costs quadratic scalar work.
/// The Sturm chain can grow with degree and coefficient size and is
/// outside the refinement and promotion counters.
pub(crate) fn polynomial_sweep_area_integral(
    numerators: &[Real],
    weight: &Real,
) -> GeometryResult<Option<Real>> {
    let weight_squared = weight * weight;
    let mut integral = Real::zero();
    let mut needs_root_count = false;
    for (index, numerator) in numerators.iter().enumerate() {
        let coefficient = (numerator / &weight_squared).map_err(GeometryError::Numeric)?;
        match decided_order(compare_reals(
            &coefficient,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? {
            Ordering::Greater => {}
            _ if index == 0 || index + 1 == numerators.len() => return Ok(None),
            Ordering::Equal => {}
            Ordering::Less => needs_root_count = true,
        }
        integral += coefficient;
    }
    // The common weight factor is positive and does not affect roots.
    if needs_root_count {
        let positive = match numerators {
            [a, b, c] => positive_between_ends(a, &(b + b), c)?,
            _ => no_unit_interval_roots(&bernstein_power_series(numerators)?)?,
        };
        if !positive {
            return Ok(None);
        }
    }
    // Every degree-n Bernstein basis function has integral 1/(n+1).
    let count = Real::from(numerators.len() as u128);
    Ok(Some((integral / count).map_err(GeometryError::Numeric)?))
}

/// Require a strictly positive turn throughout a linear loft span.
/// The caller supplies the coefficients of `(1-t)²`, `t(1-t)` and
/// `t²` in the determinant of successive interpolated edges.
/// Preserve unresolved signs, including for near-collapsing sections.
pub(crate) fn positive_loft_turn(a: &Real, mixed: &Real, c: &Real) -> GeometryResult<bool> {
    for endpoint in [a, c] {
        if decided_order(compare_reals(
            endpoint,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != Ordering::Greater
        {
            return Ok(false);
        }
    }
    if decided_order(compare_reals(
        mixed,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Less
    {
        return positive_between_ends(a, mixed, c);
    }
    Ok(true)
}

/// Given `a,c > 0` and `mixed < 0`, divide the section quadratic
/// by `(1-t)²` and put `x = t/(1-t)`. The minimum of
/// `a + mixed*x + c*x²` occurs at positive x, so strict positivity
/// requires a negative discriminant. Equality is an interior collapse.
fn positive_between_ends(a: &Real, mixed: &Real, c: &Real) -> GeometryResult<bool> {
    Ok(decided_order(compare_reals(
        &(mixed * mixed),
        &(Real::from(4) * a * c),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Less)
}

/// Sweep callers supply a nonempty row and ordered unit bounds.
/// Preserve a refused solver buffer separately from an inconclusive sign.
fn polynomial_proof_error(error: hypersolve::root_isolation::SturmError) -> GeometryError {
    if error == hypersolve::root_isolation::SturmError::StorageUnavailable {
        return GeometryError::Numeric(hyperreal::Problem::Exhausted);
    }
    GeometryError::PredicateUnresolved {
        needed: hyperlimit::RefinementNeed::RealRefinement,
        stage: hyperlimit::Escalation::Undecided,
    }
}

/// Count distinct roots of an ascending power polynomial on `(0, 1]`.
/// Both callers already proved positive endpoints, so an empty count
/// certifies strict positivity throughout the closed interval.
fn no_unit_interval_roots(power: &[Real]) -> GeometryResult<bool> {
    let sturm =
        hypersolve::UnivariateSturmSequence::from_coefficients(power, crate::STRICT_PREDICATES)
            .map_err(polynomial_proof_error)?;
    Ok(sturm
        .root_count(&Real::zero(), &Real::one(), crate::STRICT_PREDICATES)
        .map_err(polynomial_proof_error)?
        == 0)
}

/// Require an unrepresentable combined Bernstein degree to fail before coefficient
/// evaluation.
#[cfg(test)]
#[test]
fn bernstein_degree_overflow_is_a_range_error() {
    assert_eq!(
        bernstein_product_coefficient(usize::MAX, 0, 0).map_err(crate::BuildError::from),
        Err(crate::BuildError::Geometry(GeometryError::Numeric(
            hyperreal::Problem::OutOfRange
        )))
    );
}

/// Controls (2i−n)²−1 represent n(n−1)(2t−1)² + n−1. Their negative
/// middle control requires conversion before strict positivity can be
/// certified. Check both conversion algorithms and the degree boundary.
#[cfg(test)]
#[test]
fn sweep_area_power_storage_retry() {
    for n in [4_i32, 32, 34] {
        let controls = (0..=n)
            .map(|i| Real::from((2 * i - n).pow(2) - 1))
            .collect::<Vec<_>>();
        let run = || polynomial_sweep_area_integral(&controls, &Real::one());
        assert_eq!(
            crate::reservation::with_refused_layout::<Real, _>(Some(controls.len()), 0, run),
            Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        );
        assert_eq!(
            run().unwrap(),
            Some((Real::from((n - 1) * (n + 3)) / Real::from(3)).unwrap())
        );
    }
}

/// A refused polynomial table must reach the geometry layer as exhaustion,
/// while an inconclusive sign still requests predicate refinement.
#[cfg(test)]
#[test]
fn sturm_storage_is_distinct_from_unresolved_progress() {
    use hypersolve::root_isolation::SturmError;
    assert!(matches!(
        polynomial_proof_error(SturmError::StorageUnavailable),
        GeometryError::Numeric(hyperreal::Problem::Exhausted)
    ));
    assert!(matches!(
        polynomial_proof_error(SturmError::Undecided),
        GeometryError::PredicateUnresolved {
            needed: hyperlimit::RefinementNeed::RealRefinement,
            stage: hyperlimit::Escalation::Undecided,
        }
    ));
}
