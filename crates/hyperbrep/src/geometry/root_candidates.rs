//! Recover represented scalars for selected planar and spatial parameters.
//!
//! These searches propose values in the source chart. Only comparison
//! with the selected parameter or coordinate can certify a proposal.
//! The bounded searches can miss real roots, so an empty list cannot
//! prove that an intersection is empty. Storage checks cover the local
//! tables. Scalar arithmetic and solver work have their own limits.

use super::*;
use crate::reservation::{append_geometry, geometry_vec, push_geometry};

/// Recover coordinates for a selected point on `defining`. Use a represented
/// coordinate, a patch boundary or a projection event to specialize the
/// equation. Compare boundary and polynomial candidates against the other
/// coordinate of the same selection. Missing proofs return `None`.
/// Invalid input and interrupted elimination or comparison propagate.
/// Refused specialization storage stops both coordinate searches with
/// numeric exhaustion before a partial candidate can be accepted.
pub(crate) fn certified_scalar_point(
    selected: &hypercurve::CurvePoint2,
    defining: &hypersolve::BivariatePolynomial,
) -> GeometryResult<Option<CurvePoint2>> {
    use hypersolve::bivariate_arithmetic::{
        bivariate_specialize_first, bivariate_specialize_second,
    };
    let coordinate = |axis: usize| {
        let (a, b) = if axis == 0 {
            (Real::one(), Real::zero())
        } else {
            (Real::zero(), Real::one())
        };
        selected.affine_form(a, b, Real::zero())
    };
    // Proves a selected coordinate equal to one exact candidate.
    let certify = |selected: &hypercurve::CurvePointAffineForm2,
                   candidates: Vec<Real>|
     -> GeometryResult<Option<Real>> {
        first_proved_equal(
            [Real::zero(), Real::one()].into_iter().chain(candidates),
            |candidate| Ok(selected.compare_to_real(candidate)?),
        )
    };
    for known in [0, 1] {
        // A scalar view, a patch-boundary value, or an event abscissa:
        // branch ends lie on the patch boundary or where the defining
        // polynomial and its derivative across `known` vanish together,
        // so the exact resultant eliminating the other coordinate
        // proposes event candidates.
        let selected_known = coordinate(known);
        let value = match selected_known.parameter()?.scalar().cloned() {
            Some(value) => value,
            None => {
                let candidates = match event_polynomial(defining, known)? {
                    Some(events) => exact_root_candidates(&events)?,
                    None => Vec::new(),
                };
                let Some(value) = certify(&selected_known, candidates)? else {
                    continue;
                };
                value
            }
        };
        let polynomial = if known == 0 {
            bivariate_specialize_first(defining, &value)?
        } else {
            bivariate_specialize_second(defining, &value)?
        };
        let candidates = exact_root_candidates(&polynomial)?;
        if let Some(other) = certify(&coordinate(1 - known), candidates)? {
            return Ok(Some(if known == 0 {
                CurvePoint2::new(value, other)
            } else {
                CurvePoint2::new(other, value)
            }));
        }
    }
    Ok(None)
}

/// Propose represented roots for ascending powers. Strip proved factors
/// of x with one zero proposal, then record each rational root before
/// attempting exact division. Try radicals on the remaining polynomial.
/// Work denial, cancellation or a refused candidate buffer discards
/// the list. A refused rational search table stops the query before radical proposals.
/// A declined divisibility proof leaves the proposals found so far.
/// A refused quotient row discards them all.
pub(super) fn exact_root_candidates(coefficients: &[Real]) -> GeometryResult<Vec<Real>> {
    use hypersolve::curve_resultant::divide_univariate_polynomial_exact;
    use hypersolve::exact_factor::exact_rational_polynomial_root;
    let check_work = || match hypersolve::work_budget::exhaustion() {
        Some(receipt) => Err(GeometryError::WorkBudget(receipt)),
        None => Ok(()),
    };
    check_work()?;
    let mut candidates = Vec::new();
    let mut polynomial = coefficients;
    while polynomial.len() > 1 && curve_plane::is_zero(&polynomial[0]).is_ok_and(|zero| zero) {
        if candidates.is_empty() {
            push_geometry(&mut candidates, Real::zero())?;
        }
        polynomial = &polynomial[1..];
    }
    let mut deflated;
    loop {
        let Some(root) = exact_rational_polynomial_root(polynomial)? else {
            append_geometry(&mut candidates, radical_root_candidates(polynomial)?)?;
            break;
        };
        push_geometry(&mut candidates, root.clone())?;
        let Some(quotient) = divide_univariate_polynomial_exact(polynomial, &[-root, Real::one()])?
        else {
            break;
        };
        deflated = quotient;
        polynomial = &deflated;
    }
    check_work()?;
    Ok(candidates)
}

/// Peel off rational quadratic factors in discovery order until the
/// remaining degree is at most four or the bounded search fails. Keep
/// only the current quotient, independent of the number of factors.
/// An undecided family contributes no proposals. Propagated domain
/// and resource errors end the entire search, including refused
/// quotient storage while testing a quadratic.
fn radical_root_candidates(coefficients: &[Real]) -> GeometryResult<Vec<Real>> {
    let proposals = |result: GeometryResult<Vec<Real>>| match result {
        Err(error) if error.allows_alternative_proof() => Ok(Vec::new()),
        other => other,
    };
    let mut candidates = Vec::new();
    let mut polynomial = coefficients;
    let mut remaining;
    loop {
        let degree = polynomial
            .iter()
            .rposition(|value| !value.definitely_zero())
            .unwrap_or(0);
        if degree <= 4 {
            append_geometry(&mut candidates, proposals(low_degree_roots(polynomial))?)?;
            append_geometry(&mut candidates, proposals(cubic_roots(polynomial))?)?;
            append_geometry(&mut candidates, proposals(quartic_roots(polynomial))?)?;
            break;
        }
        let Some((quadratic, quotient)) = rational_quadratic_factor(&polynomial[..=degree])? else {
            break;
        };
        append_geometry(&mut candidates, proposals(low_degree_roots(&quadratic))?)?;
        remaining = quotient;
        polynomial = &remaining;
    }
    Ok(candidates)
}

/// Clear denominators, then evaluate the integer polynomial at 0, 1
/// and −1 by Horner's rule. Nonrational coefficients, a common scale
/// above 10⁹ or an unrepresentable i128 intermediate decline this search.
/// The caller supplies empty tables reserved for one entry per coefficient.
fn factor_samples(
    polynomial: &[Real],
    rationals: &mut Vec<hyperreal::Rational>,
    integers: &mut Vec<i128>,
) -> Option<[i128; 3]> {
    let mut scale: i128 = 1;
    for value in polynomial {
        let rational = value.exact_rational_normal_form()?;
        let denominator = i128::try_from(rational.denominator()).ok()?;
        let (mut a, mut b) = (scale, denominator);
        while b != 0 {
            (a, b) = (b, a % b);
        }
        scale = scale.checked_mul(denominator / a)?;
        if scale > 1_000_000_000 {
            return None;
        }
        rationals.push(rational);
    }
    for rational in rationals.iter() {
        let numerator = i128::try_from(rational.numerator()).ok()?;
        let denominator = i128::try_from(rational.denominator()).ok()?;
        let signed = if Real::new(rational.clone()) < Real::zero() {
            -numerator
        } else {
            numerator
        };
        integers.push(signed.checked_mul(scale / denominator)?);
    }
    let evaluate = |x: i128| {
        integers
            .iter()
            .rev()
            .try_fold(0_i128, |sum, value| sum.checked_mul(x)?.checked_add(*value))
    };
    Some([evaluate(0)?, evaluate(1)?, evaluate(-1)?])
}

/// Interpolate a quadratic factor from its signed divisors at 0, 1
/// and −1. Search only nonzero samples of magnitude at most 10⁶.
/// Accept a triple only after exact division. A search miss leaves
/// the polynomial unresolved. Refused sample and divisor tables propagate
/// exhaustion. An unavailable division row stops the search before
/// another triple can be tried.
fn rational_quadratic_factor(
    polynomial: &[Real],
) -> GeometryResult<Option<([Real; 3], Vec<Real>)>> {
    use hypersolve::curve_resultant::divide_univariate_polynomial_exact;
    let Some(values) = factor_samples(
        polynomial,
        &mut reserved_geometry_buffer(polynomial.len())?,
        &mut reserved_geometry_buffer(polynomial.len())?,
    ) else {
        return Ok(None);
    };
    if values
        .iter()
        .any(|value| *value == 0 || value.unsigned_abs() > 1_000_000)
    {
        return Ok(None);
    }
    let divisors = |value: i128| -> GeometryResult<Vec<i128>> {
        let value = value.abs();
        let mut divisors = Vec::new();
        for divisor in 1..=value {
            if value % divisor == 0 {
                push_geometry(&mut divisors, divisor)?;
                push_geometry(&mut divisors, -divisor)?;
            }
        }
        Ok(divisors)
    };
    let (zero, one, minus) = (
        divisors(values[0])?,
        divisors(values[1])?,
        divisors(values[2])?,
    );
    let half = |value: i128| Real::from(value) / Real::from(2);
    for &c in &zero {
        for &at_one in &one {
            for &at_minus in &minus {
                let a = half(at_one + at_minus)? - Real::from(c);
                if a.definitely_zero() {
                    continue;
                }
                let b = half(at_one - at_minus)?;
                let quadratic = [Real::from(c), b, a];
                if let Some(quotient) = divide_univariate_polynomial_exact(polynomial, &quadratic)?
                {
                    return Ok(Some((quadratic, quotient)));
                }
            }
        }
    }
    Ok(None)
}

/// Accept only a proved equality. An unsupported intersection or
/// inconclusive proof permits another candidate. Invalid input, domain
/// errors and resource failures stop the scan before a later match.
pub(super) fn first_proved_equal(
    candidates: impl IntoIterator<Item = Real>,
    compare: impl Fn(&Real) -> GeometryResult<Ordering>,
) -> GeometryResult<Option<Real>> {
    for candidate in candidates {
        match compare(&candidate) {
            Ok(Ordering::Equal) => return Ok(Some(candidate)),
            Ok(_) | Err(GeometryError::UnsupportedIntersection) => {}
            Err(error) if error.allows_alternative_proof() => {}
            Err(error) => return Err(error),
        }
    }
    Ok(None)
}

/// Skip only leading powers whose coefficients compare equal to zero.
/// Each radical formula checks its own degree under the strict policy.
fn reduced_coefficients(mut polynomial: &[Real]) -> GeometryResult<&[Real]> {
    while let Some((leading, lower)) = polynomial.split_last() {
        if !curve_plane::is_zero(leading)? {
            break;
        }
        polynomial = lower;
    }
    Ok(polynomial)
}

/// Divide the N coefficients of a cubic or quartic by the proved
/// nonzero leading coefficient. Other degrees decline this formula.
fn monic_coefficients<const N: usize>(polynomial: &[Real]) -> GeometryResult<Option<[Real; N]>> {
    let Ok(coefficients) = <&[Real; N]>::try_from(reduced_coefficients(polynomial)?) else {
        return Ok(None);
    };
    let mut monic = coefficients.clone();
    for value in &mut monic {
        *value = (&*value / &coefficients[N - 1])?;
    }
    Ok(Some(monic))
}

/// Compare a radical argument or a discriminant with zero under the
/// strict policy. An unresolved sign cannot select a formula branch.
fn sign(value: &Real) -> GeometryResult<Ordering> {
    decided_order(compare_reals(
        value,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))
}

/// Exact real cube root, with `cbrt(-x) = -cbrt(x)`.
fn real_cube_root(value: &Real) -> GeometryResult<Real> {
    match sign(value)? {
        Ordering::Equal => Ok(Real::zero()),
        Ordering::Greater => value.clone().root_n(3).map_err(GeometryError::Numeric),
        Ordering::Less => Ok(-(-value.clone()).root_n(3).map_err(GeometryError::Numeric)?),
    }
}

/// Exact radical real roots of a cubic (ascending powers, after dropping
/// exactly zero leading coefficients). The shift `x = t - c2/3` gives the
/// monic depressed cubic `t^3 + p t + q` with `D = (q/2)^2 + (p/3)^3`. With
/// `p = 0` the real root is the pure cube root `cbrt(-q)`; otherwise for
/// `D > 0` it is Cardano's `cbrt(-q/2 + sqrt(D)) + cbrt(-q/2 - sqrt(D))`, and
/// for `D = 0` the roots are `3q/p` and `-3q/(2p)`. Three distinct real roots
/// (`D < 0`) give no candidates from this real-radical routine. Exact
/// comparisons decide some Cardano forms and not others; callers prove every
/// candidate by exact comparison and skip undecided ones.
fn cubic_roots(polynomial: &[Real]) -> GeometryResult<Vec<Real>> {
    let divide = |a: Real, b: &Real| (a / b).map_err(GeometryError::Numeric);
    let Some(c) = monic_coefficients::<4>(polynomial)? else {
        return Ok(Vec::new());
    };
    let h = divide(-c[2].clone(), &Real::from(3))?;
    // Taylor shift by h: b_k = sum_{i >= k} C(i, k) c_i h^(i - k).
    let binomial = [[1, 0, 0, 0], [1, 1, 0, 0], [1, 2, 1, 0], [1, 3, 3, 1]];
    let powers = [Real::one(), h.clone(), &h * &h, &h * &h * &h];
    let shifted: [Real; 4] = std::array::from_fn(|k| {
        (k..4).fold(Real::zero(), |total, i| {
            total + Real::from(binomial[i][k]) * &c[i] * &powers[i - k]
        })
    });
    let (p, q) = (&shifted[1], &shifted[0]);
    let half_q = divide(q.clone(), &Real::from(2))?;
    let third_p = divide(p.clone(), &Real::from(3))?;
    let discriminant = &half_q * &half_q + &third_p * &third_p * &third_p;
    let mut depressed = match sign(&discriminant)? {
        Ordering::Less => Vec::new(),
        Ordering::Equal => {
            if sign(p)? == Ordering::Equal {
                geometry_vec([Real::zero()])?
            } else {
                geometry_vec([
                    divide(Real::from(3) * q, p)?,
                    divide(-(Real::from(3) * q), &(Real::from(2) * p))?,
                ])?
            }
        }
        Ordering::Greater if sign(p)? == Ordering::Equal => {
            geometry_vec([real_cube_root(&(-q.clone()))?])?
        }
        // Cardano's sum: exact comparisons decide some of these forms and not
        // others; undecided ones certify nothing.
        Ordering::Greater => {
            let root = discriminant.sqrt().map_err(GeometryError::Numeric)?;
            geometry_vec([
                real_cube_root(&(-&half_q + &root))? + real_cube_root(&(-&half_q - &root))?
            ])?
        }
    };
    for root in &mut depressed {
        *root = &*root + &h;
    }
    Ok(depressed)
}

/// Exact radical roots of a quartic (ascending powers, after dropping exactly
/// zero leading coefficients), when they exist in a form `Real` represents.
/// The shift `x = y - c3/4` gives the monic depressed quartic
/// `y^4 + p y^2 + q y + r`. With `q = 0` its roots are `±sqrt(z)` for the
/// nonnegative roots `z` of `z^2 + p z + r`. Otherwise a rational root `m` of
/// Ferrari's resolvent `8m^3 - 4p m^2 - 8r m + 4pr - q^2` with
/// `s² = 2m − p > 0` splits it into `y² − s y + m + q/(2s)` and
/// `y² + s y + m − q/(2s)`. Missing the split yields no candidates.
/// The caller still proves equality with the selected parameter.
/// A refused rational table ends the resolvent search with exhaustion.
/// A refused quotient row also stops the search with exhaustion.
fn quartic_roots(polynomial: &[Real]) -> GeometryResult<Vec<Real>> {
    use hypersolve::exact_factor::exact_rational_polynomial_root;
    let divide = |a: Real, b: &Real| (a / b).map_err(GeometryError::Numeric);
    let Some(c) = monic_coefficients::<5>(polynomial)? else {
        return Ok(Vec::new());
    };
    // Taylor shift by h = -c3/4: b_k = sum_{i >= k} C(i, k) c_i h^(i - k).
    let h = divide(-c[3].clone(), &Real::from(4))?;
    let binomial = [
        [1, 0, 0, 0, 0],
        [1, 1, 0, 0, 0],
        [1, 2, 1, 0, 0],
        [1, 3, 3, 1, 0],
        [1, 4, 6, 4, 1],
    ];
    let mut power = Real::one();
    let powers: [Real; 5] = std::array::from_fn(|i| {
        if i > 0 {
            power = &power * &h;
        }
        power.clone()
    });
    let shifted: [Real; 5] = std::array::from_fn(|k| {
        (k..5).fold(Real::zero(), |total, i| {
            total + Real::from(binomial[i][k]) * &c[i] * &powers[i - k]
        })
    });
    let (p, q, r) = (&shifted[2], &shifted[1], &shifted[0]);
    let mut depressed = Vec::new();
    if sign(q)? == Ordering::Equal {
        for z in low_degree_roots(&[r.clone(), p.clone(), Real::one()])? {
            match sign(&z)? {
                Ordering::Less => {}
                Ordering::Equal => push_geometry(&mut depressed, Real::zero())?,
                Ordering::Greater => {
                    let root = z.sqrt().map_err(GeometryError::Numeric)?;
                    push_geometry(&mut depressed, -root.clone())?;
                    push_geometry(&mut depressed, root)?;
                }
            }
        }
    } else {
        // (y^2 + m)^2 - [(2m - p) y^2 - q y + (m^2 - r)]: the bracket is the
        // square (s y - q/(2s))^2 exactly when q^2 = 4(2m - p)(m^2 - r).
        let coefficients = [
            Real::from(4) * p * r - q * q,
            -(Real::from(8) * r),
            -(Real::from(4) * p),
            Real::from(8),
        ];
        let mut resolvent = coefficients.as_slice();
        let mut divided;
        // The bounded divisor search requires a nonzero constant coefficient.
        // A zero constant already proves m=0 and can yield a positive 2m-p.
        while resolvent.len() > 1 {
            let m = if resolvent[0].definitely_zero() {
                Real::zero()
            } else if let Some(m) = exact_rational_polynomial_root(resolvent)? {
                m
            } else {
                break;
            };
            let square = Real::from(2) * &m - p;
            if sign(&square)? == Ordering::Greater {
                let s = square.sqrt().map_err(GeometryError::Numeric)?;
                let offset = divide(q.clone(), &(Real::from(2) * &s))?;
                for (linear, constant) in [(-s.clone(), &m + &offset), (s.clone(), &m - &offset)] {
                    append_geometry(
                        &mut depressed,
                        low_degree_roots(&[constant, linear, Real::one()])?,
                    )?;
                }
                break;
            }
            let Some(quotient) = hypersolve::curve_resultant::divide_univariate_polynomial_exact(
                resolvent,
                &[-m, Real::one()],
            )?
            else {
                break;
            };
            divided = quotient;
            resolvent = &divided;
        }
    }
    for root in &mut depressed {
        *root = &*root + &h;
    }
    Ok(depressed)
}

/// The exact resultant of `F` and `dF/d(other)` eliminating the other
/// coordinate. Its roots propose critical projection values. Domain ends and
/// intersections with horizontal box boundaries can contribute other events.
/// A refused derivative returns numeric exhaustion before elimination.
/// The resultant retains its own work and storage statuses. An
/// inconclusive or constant resultant supplies no coordinate candidates.
fn event_polynomial(
    defining: &hypersolve::BivariatePolynomial,
    known: usize,
) -> GeometryResult<Option<Vec<Real>>> {
    use hypersolve::curve_resultant::resultant_bivariate_polynomial_system_complete;
    use hypersolve::{
        CurveIntersectionResultantConfig, CurveIntersectionResultantStatus, CurveResultantParameter,
    };
    let (retained, eliminated) = if known == 0 {
        (
            CurveResultantParameter::First,
            CurveResultantParameter::Second,
        )
    } else {
        (
            CurveResultantParameter::Second,
            CurveResultantParameter::First,
        )
    };
    let derivative = defining.partial_derivative(eliminated)?;
    let report = resultant_bivariate_polynomial_system_complete(
        defining,
        &derivative,
        retained,
        CurveIntersectionResultantConfig::default(),
    );
    match report.status {
        CurveIntersectionResultantStatus::BudgetExhausted
        | CurveIntersectionResultantStatus::StorageUnavailable => {
            Err(GeometryError::PolynomialResultant(report.status))
        }
        CurveIntersectionResultantStatus::Constructed
            if report.resultant_coefficients.len() > 1 =>
        {
            Ok(Some(report.resultant_coefficients))
        }
        _ => Ok(None),
    }
}

/// The real roots of a polynomial (ascending powers) of degree one or two
/// after dropping exactly zero leading coefficients, as exact radicals. Other
/// degrees, and a zero polynomial, give no candidates.
fn low_degree_roots(polynomial: &[Real]) -> GeometryResult<Vec<Real>> {
    match reduced_coefficients(polynomial)? {
        [c, b] => geometry_vec([(-c / b)?]),
        [c, b, a] => {
            let discriminant = b * b - Real::from(4) * a * c;
            let twice = Real::from(2) * a;
            match sign(&discriminant)? {
                Ordering::Less => Ok(Vec::new()),
                Ordering::Equal => geometry_vec([(-b / &twice)?]),
                Ordering::Greater => {
                    let root = discriminant.sqrt().map_err(GeometryError::Numeric)?;
                    geometry_vec([
                        ((-b - &root) / &twice).map_err(GeometryError::Numeric)?,
                        ((-b + &root) / &twice).map_err(GeometryError::Numeric)?,
                    ])
                }
            }
        }
        _ => Ok(Vec::new()),
    }
}

#[cfg(test)]
/// Bounded rational factor proposals and radical candidates for selected spatial contacts.
mod quartic_tests {
    use super::*;

    /// The only real root of (x−1)¹² occurs twelve times. Refuse
    /// the dividend and quotient after the first candidate and again
    /// when another division would reuse the preceding quotient length.
    #[test]
    fn quotient_storage_root_deflation() {
        let power = [
            1, -12, 66, -220, 495, -792, 924, -792, 495, -220, 66, -12, 1,
        ]
        .map(Real::from);
        let run = || exact_root_candidates(&power);
        for (length, skip) in [(13, 0), (12, 0), (12, 1)] {
            let row = std::alloc::Layout::array::<Real>(length).unwrap();
            let error = crate::test_allocation::refuse(Some(row), skip, run).unwrap_err();
            assert_eq!(error, GeometryError::Numeric(hyperreal::Problem::Exhausted));
            assert!(!error.allows_alternative_proof());
        }
        assert_eq!(run().unwrap(), vec![Real::one(); 12]);
    }

    /// Repeated zeros produce one proposal, whereas two accepted divisions
    /// by x−1 retain both ones. No prefix may escape if the final pair
    /// ±√2 fails to fit, even after the three rational proposals.
    #[test]
    fn root_proposal_storage_retry() {
        use crate::reservation::with_refused_reservation;
        let run = || exact_root_candidates(&[0, 0, -2, 4, -1, -2, 1].map(Real::from));
        for skip in 0..3 {
            assert_eq!(
                with_refused_reservation::<Real, _>(skip, run),
                Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
            );
        }
        let s = Real::from(2).sqrt().unwrap();
        assert_eq!(
            run().unwrap(),
            [0.into(), 1.into(), 1.into(), -s.clone(), s]
        );
    }

    /// (x²−2)(x²−3)(x³−2) requires two factor searches. A failure
    /// during the second must discard even the first quadratic's roots.
    #[test]
    fn quadratic_search_storage_retry() {
        use crate::reservation::with_refused_reservation;
        let run = || exact_root_candidates(&[-12, 0, 10, 6, -2, -5, 0, 1].map(Real::from));
        for skip in 0..2 {
            assert_eq!(
                with_refused_reservation::<hyperreal::Rational, _>(skip, run),
                Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
            );
        }
        for skip in 0..4 {
            assert_eq!(
                with_refused_reservation::<i128, _>(skip, run),
                Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
            );
        }
        let roots = run().unwrap();
        assert_eq!(roots.len(), 5);
        for radicand in [2, 3] {
            let s = Real::from(radicand).sqrt().unwrap();
            for expected in [-s.clone(), s] {
                assert!(roots[..4].iter().any(|x| {
                    compare_reals(x, &expected, crate::STRICT_PREDICATES).value()
                        == Some(Ordering::Equal)
                }));
            }
        }
        assert_eq!(roots[4], Real::from(2).root_n(3).unwrap());
    }

    /// The selected point (1/4, 1/2) on y²=x requires the positive root.
    /// Refusing the specialized candidates cannot mean an absent scalar view.
    #[test]
    fn scalar_point_candidate_storage_retry() {
        let equation = hypersolve::BivariatePolynomial::new(vec![
            vec![0.into(), 0.into(), 1.into()],
            vec![(-1).into()],
        ]);
        let point = CurvePoint2::new(q(1, 4), q(1, 2));
        let selected = point.clone().into();
        let run = || certified_scalar_point(&selected, &equation);
        assert_eq!(
            crate::reservation::with_refused_reservation::<Real, _>(0, run),
            Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        );
        assert_eq!(run(), Ok(Some(point)));
    }

    /// Invalid comparison inputs stop the search even if the next
    /// candidate would compare equal.
    #[test]
    fn invalid_candidate_comparison_stops_the_scan() {
        for error in [
            GeometryError::InvalidParameterDomain,
            GeometryError::PlanarClassificationUnresolved(hypercurve::UncertaintyReason::Boundary),
            GeometryError::Numeric(hyperreal::Problem::DivideByZero),
            GeometryError::PlanarCurve(hypercurve::ExactCurveError::Invalid {
                operation: hypercurve::CurveOperation2::Classification,
                family: None,
                cause: hypercurve::CurveError::Scalar(hyperreal::Problem::OutOfRange),
            }),
        ] {
            check_stopped_candidate(error);
        }
    }

    /// Exact comparisons for rational deflation, a radical pair, two
    /// quadratic factors followed by a cubic, and a Ferrari split.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn root_proposal_dispatch() {
        use hyperreal::dispatch_trace;
        for policy in [
            hypercurve::PredicatePolicy::STRICT,
            hypercurve::PredicatePolicy::APPROXIMATE_512,
        ] {
            for (coefficients, count, comparisons, signs) in [
                (vec![0, 0, -2, 4, -1, -2, 1], 5, 14, 2),
                (vec![-12, 0, 10, 6, -2, -5, 0, 1], 5, 1123, 198),
                (vec![3, 2, -5, 0, 1], 4, 10, 0),
            ] {
                let polynomial = coefficients.into_iter().map(Real::from).collect::<Vec<_>>();
                dispatch_trace::reset();
                let measured = hypercurve::evaluate_under(policy, || {
                    dispatch_trace::with_recording(|| exact_root_candidates(&polynomial))
                });
                let trace = dispatch_trace::take_trace();
                assert_eq!(measured.certified().unwrap().unwrap().len(), count);
                assert_eq!(
                    trace.path_count("hyperlimit", "compare_reals", "exact-rational"),
                    comparisons
                );
                assert_eq!(
                    trace.path_count(
                        "hyperlimit",
                        "resolve_real_sign_direct",
                        "structural-real-facts"
                    ),
                    signs
                );
            }
        }
    }

    /// The roots of x²−2 are available without a work limit. A refused
    /// promotion or cancelled token must reach the caller with its original receipt.
    #[test]
    fn root_candidates_preserve_a_denied_work_receipt() {
        use hypersolve::work_budget::{
            CancellationToken, WorkKind, consume, with_cancellable_budget,
        };
        use std::error::Error;
        let polynomial = vec![(-2).into(), Real::zero(), Real::one()];
        let mut observed = None;
        let outcome = crate::OperationContext::strict(crate::WorkBudget::ZERO).evaluate(|| {
            consume(WorkKind::AlgebraicPromotion, 1).unwrap_err();
            observed = Some(exact_root_candidates(&polynomial));
        });
        let denied = outcome.result.unwrap_err();
        let error = observed.unwrap().unwrap_err();
        assert!(error.is_resource_failure());
        assert_eq!(error.source().and_then(|e| e.downcast_ref()), Some(&denied));
        let token = CancellationToken::new();
        let mut stopped = None;
        let cancelled = with_cancellable_budget(crate::WorkBudget::UNLIMITED, &token, || {
            token.cancel();
            stopped = Some(exact_root_candidates(&polynomial));
        });
        let receipt = cancelled.result.unwrap_err();
        assert_eq!(receipt.kind(), WorkKind::Cancellation);
        assert_eq!(stopped.unwrap(), Err(GeometryError::WorkBudget(receipt)));
        let roots = exact_root_candidates(&polynomial).unwrap();
        let expected = Real::from(2).sqrt().unwrap();
        assert_eq!(roots, [-expected.clone(), expected]);
    }

    /// The depressed quartic x⁴−2x²+4x−2 has no rational root. Ferrari's
    /// resolvent has m=0, which splits the quartic over Q(√2). Only the
    /// factor x²+√2 x−√2 has real roots.
    #[test]
    fn zero_resolvent_root_recovers_both_real_quartic_candidates() {
        let candidates = exact_root_candidates(&[-2, 4, -2, 0, 1].map(Real::from)).unwrap();
        let s = Real::from(2).sqrt().unwrap();
        let discriminant = (Real::from(2) + Real::from(4) * &s).sqrt().unwrap();
        assert_eq!(candidates.len(), 2);
        for sign in [-1, 1] {
            let expected = ((-&s + Real::from(sign) * &discriminant) / Real::from(2)).unwrap();
            assert!(candidates.iter().any(|x| {
                compare_reals(x, &expected, crate::STRICT_PREDICATES).value()
                    == Some(Ordering::Equal)
            }));
        }
        // Bernstein coefficients on [0,1] isolate the positive root in the
        // independent planar solver used for conic contact certification.
        assert_candidates_cover(
            [-2, 4, -2, 0, 1].map(Real::from).to_vec(),
            vec![(-2).into(), (-1).into(), q(-1, 3), 0.into(), 1.into()],
            1,
        );
    }

    /// A projection that could not reserve its determinant must
    /// stop the candidate search before any other proposal.
    #[test]
    fn refused_event_determinant_stops_candidates() {
        let error = GeometryError::PolynomialResultant(
            hypersolve::CurveIntersectionResultantStatus::StorageUnavailable,
        );
        assert!(error.is_resource_failure());
        check_stopped_candidate(error);
    }

    /// Eliminating y from y²-x and 2y gives a nonconstant multiple of x.
    /// A refused derivative stops the projection before elimination. A denied
    /// elimination must survive inside the enclosing budget receipt.
    #[test]
    fn event_projection_retains_a_denied_elimination() {
        let graph = hypersolve::BivariatePolynomial::new(vec![
            vec![0.into(), 0.into(), 1.into()],
            vec![(-1).into()],
        ]);
        let row = std::alloc::Layout::array::<Real>(2).unwrap();
        assert_eq!(
            crate::test_allocation::refuse(Some(row), 0, || event_polynomial(&graph, 0)),
            Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        );
        let mut inner = None;
        let denied = crate::OperationContext::strict(crate::WorkBudget::ZERO)
            .evaluate(|| inner = Some(event_polynomial(&graph, 0)));
        assert_eq!(denied.result.unwrap_err().limit(), 0);
        let error = GeometryError::PolynomialResultant(
            hypersolve::CurveIntersectionResultantStatus::BudgetExhausted,
        );
        assert!(error.is_resource_failure());
        assert_eq!(inner, Some(Err(error)));
        let polynomial = event_polynomial(&graph, 0).unwrap().unwrap();
        assert_eq!(polynomial.len(), 2);
        assert_eq!(polynomial[0], Real::zero());
        assert!(matches!(
            compare_reals(&polynomial[1], &Real::zero(), crate::STRICT_PREDICATES).value(),
            Some(Ordering::Less | Ordering::Greater)
        ));
    }

    /// The degree-six polynomial is strictly negative. Its values at both unit
    /// signs reach the signed integer minimum, outside the divisor-search bound.
    #[test]
    fn minimum_signed_factor_sample_declines_without_overflow() {
        let mut polynomial = vec![Real::zero(); 7];
        polynomial[0] = -Real::one();
        polynomial[6] = Real::from(-i128::MAX);
        assert!(exact_root_candidates(&polynomial).unwrap().is_empty());
    }

    /// (x^2 - 2)(x^3 - x - 1) = x^5 - 3x^3 - x^2 + 2x + 2 has no rational
    /// root; its rational quadratic factor yields exactly +-sqrt(2), and the
    /// cubic quotient its real (Cardano) root, each a root of the quintic.
    #[test]
    fn quintic_roots_split_rational_quadratic_factors() {
        let polynomial = vec![
            2.into(),
            2.into(),
            (-1).into(),
            (-3).into(),
            0.into(),
            1.into(),
        ];
        let candidates = exact_root_candidates(&polynomial).unwrap();
        let root_two = Real::from(2).sqrt().unwrap();
        for expected in [root_two.clone(), -root_two] {
            assert!(candidates.iter().any(|root| {
                compare_reals(root, &expected, crate::STRICT_PREDICATES).value()
                    == Some(Ordering::Equal)
            }));
        }
        let evaluate = |x: &Real| {
            polynomial
                .iter()
                .rev()
                .fold(Real::zero(), |sum, value| sum * x + value)
        };
        // The Cardano root's exact zero test is not structurally decided;
        // a 10^-30 residual bound is (candidates are proposals only).
        assert_eq!(candidates.len(), 3);
        let scale = (0..30).fold(Real::one(), |value, _| value * Real::from(10));
        let tolerance = (Real::one() / scale).unwrap();
        for root in &candidates {
            assert_eq!(
                compare_reals(&evaluate(root).abs(), &tolerance, crate::STRICT_PREDICATES).value(),
                Some(Ordering::Less)
            );
        }
    }

    /// (x - 1)^4 - 5(x - 1)^2 + 4 = ((x-1)^2 - 1)((x-1)^2 - 4): a shifted
    /// biquadratic with roots -1, 0, 2, 3, each verified exactly.
    #[test]
    fn shifted_biquadratic_roots_are_exact() {
        // Expanded: x^4 - 4x^3 + x^2 + 6x.
        let polynomial = vec![0.into(), 6.into(), 1.into(), (-4).into(), 1.into()];
        let roots = quartic_roots(&polynomial).unwrap();
        assert_eq!(roots.len(), 4);
        for expected in [-1, 0, 2, 3] {
            assert!(roots.iter().any(|root| {
                decided_order(compare_reals(
                    root,
                    &Real::from(expected),
                    crate::STRICT_PREDICATES,
                ))
                .unwrap()
                    == Ordering::Equal
            }));
        }
    }

    /// (y^2 - y - 1)(y^2 + y - 3) = y^4 - 5y^2 + 2y + 3 has q = 2 != 0. With
    /// p = -5, r = 3 the resolvent 8m^3 + 20m^2 - 24m - 64 = 4(m + 2)(2m^2 +
    /// m - 8) has the rational root m = -2 with s^2 = 2m - p = 1, so the split
    /// recovers both factors; the roots are checked exactly as (1 ± √5)/2 and
    /// (-1 ± √13)/2.
    #[test]
    fn ferrari_split_roots_are_exact() {
        let polynomial = vec![3.into(), 2.into(), (-5).into(), 0.into(), 1.into()];
        let roots = quartic_roots(&polynomial).unwrap();
        assert_eq!(roots.len(), 4);
        let five = Real::from(5).sqrt().unwrap();
        let thirteen = Real::from(13).sqrt().unwrap();
        let half = |value: Real| (value / Real::from(2)).unwrap();
        for expected in [
            half(Real::one() + &five),
            half(Real::one() - &five),
            half(-Real::one() + &thirteen),
            half(-Real::one() - &thirteen),
        ] {
            assert!(roots.iter().any(|root| {
                decided_order(compare_reals(root, &expected, crate::STRICT_PREDICATES)).unwrap()
                    == Ordering::Equal
            }));
        }
    }

    /// Exact ratio used to compare a radical candidate with an independently selected root.
    fn q(n: i64, d: i64) -> Real {
        (Real::from(n) / Real::from(d)).unwrap()
    }

    /// Hypercurve's complete selected roots on [0, 1] are the independent
    /// authority; each must equal one exact candidate.
    fn assert_candidates_cover(power: Vec<Real>, bernstein: Vec<Real>, expected: usize) {
        let candidates = exact_root_candidates(&power).unwrap();
        let roots = super::super::curve_implicit::roots(bernstein).unwrap();
        assert_eq!(roots.len(), expected);
        for (root, _) in roots {
            assert!(candidates.iter().any(|candidate| {
                root.compare(&Parameter::from(candidate.clone())).unwrap() == Ordering::Equal
            }));
        }
    }

    /// x^3 - 1/2 and (x - 1/4)^3 - 1/16: pure cube roots cbrt(1/2) and
    /// 1/4 + cbrt(1/16) equal Hypercurve's selected roots exactly.
    #[test]
    fn pure_cube_roots_are_exact() {
        assert_candidates_cover(
            vec![q(-1, 2), 0.into(), 0.into(), 1.into()],
            vec![q(-1, 2), q(-1, 2), q(-1, 2), q(1, 2)],
            1,
        );
        // (x - 1/4)^3 - 1/16 = x^3 - 3x^2/4 + 3x/16 - 5/64.
        let power = vec![q(-5, 64), q(3, 16), q(-3, 4), 1.into()];
        let bernstein = vec![
            q(-5, 64),
            q(-5, 64) + q(1, 16),
            q(-5, 64) + q(2, 16) + q(-1, 4),
            q(-5, 64) + q(3, 16) + q(-3, 4) + Real::one(),
        ];
        assert_candidates_cover(power, bernstein, 1);
    }

    /// x^3 + x - 1 proposes its Cardano root, whose comparison with
    /// Hypercurve's selected root is undecided: certification finds nothing
    /// and reports no error, leaving the caller's typed outcome.
    #[test]
    fn undecided_cardano_roots_certify_nothing() {
        let candidates =
            exact_root_candidates(&[(-1).into(), 1.into(), 0.into(), 1.into()]).unwrap();
        assert_eq!(candidates.len(), 1);
        let roots =
            super::super::curve_implicit::roots(vec![(-1).into(), q(-2, 3), q(-1, 3), 1.into()])
                .unwrap();
        let selected = roots[0].0.clone();
        assert!(
            first_proved_equal(candidates, |candidate| {
                selected.compare(&Parameter::from(candidate.clone()))
            })
            .unwrap()
            .is_none()
        );
    }

    /// Require the original error on the first comparison and a clean retry.
    fn check_stopped_candidate(error: GeometryError) {
        let calls = std::cell::Cell::new(0);
        let proved = first_proved_equal(vec![Real::zero(), Real::one()], |_| {
            calls.set(calls.get() + 1);
            if calls.get() == 1 {
                Err(error.clone())
            } else {
                Ok(Ordering::Equal)
            }
        });
        assert_eq!(proved, Err(error));
        assert_eq!(calls.get(), 1);
        // Failed attempts retain no state that could poison a retry.
        assert_eq!(
            first_proved_equal(vec![Real::one()], |_| Ok(Ordering::Equal)),
            Ok(Some(Real::one()))
        );
    }

    /// A cancelled periodic reduction can reach a comparison through either
    /// the contextual planar error or its underlying construction diagnostic.
    #[test]
    fn cancelled_planar_candidate_stops_before_a_match() {
        use std::sync::{Arc, atomic::AtomicBool};
        let p = hypercurve::Point2::from_values;
        let spline = hypercurve::PolynomialSplineCurve2::try_new_periodic(
            2,
            vec![p(0, 0), p(2, 0), p(2, 2), p(0, 2)],
            (0..=4).map(|n| q(n, 4)).collect(),
        )
        .unwrap();
        let mut t = Real::one().sin();
        let stop = Arc::new(AtomicBool::new(true));
        t.abort(stop.clone());
        let cancelled = spline.point_at_wrapped(&t).unwrap_err();
        let hypercurve::ExactCurveError::Invalid { cause, .. } = &cancelled else {
            panic!("{cancelled:?}");
        };
        assert_eq!(
            *cause,
            hypercurve::CurveError::Scalar(hyperreal::Problem::Cancelled)
        );
        check_stopped_candidate(GeometryError::from(cause.clone()));
        check_stopped_candidate(GeometryError::from(cancelled));
        stop.store(false, std::sync::atomic::Ordering::Relaxed);
        spline.point_at_wrapped(&t).unwrap();
    }

    /// A different proof can settle an unknown sign. An invalid matrix
    /// or an exhausted similarity check cannot authorize that fallback.
    #[test]
    fn similarity_proof_decline_preserves_the_retry_boundary() {
        use hypercurve::{CurveError, UncertaintyReason};
        let unknown = GeometryError::from(CurveError::UncertainSimilarityTransform {
            reason: UncertaintyReason::RealSign,
        });
        assert!(unknown.allows_alternative_proof());
        assert!(!unknown.is_resource_failure());
        assert!(
            !GeometryError::from(CurveError::InvalidSimilarityTransform).allows_alternative_proof()
        );
        let exhausted = GeometryError::from(CurveError::UncertainSimilarityTransform {
            reason: UncertaintyReason::BudgetExhausted,
        });
        assert!(exhausted.is_resource_failure());
        assert!(!exhausted.allows_alternative_proof());
        check_stopped_candidate(exhausted);
    }

    #[test]
    /// A denied candidate comparison stops the scan and permits a fresh retry.
    fn exhausted_candidate_comparison_must_stop_before_a_later_candidate() {
        for error in [
            GeometryError::Numeric(hyperreal::Problem::Exhausted),
            GeometryError::PlanarCurveConstruction(hypercurve::CurveError::StorageUnavailable),
            GeometryError::PlanarCurve(hypercurve::ExactCurveError::Invalid {
                operation: hypercurve::CurveOperation2::Construction,
                family: Some(hypercurve::CurveFamily2::RationalBezier),
                cause: hypercurve::CurveError::StorageUnavailable,
            }),
            GeometryError::PlanarCurveConstruction(hypercurve::CurveError::Scalar(
                hyperreal::Problem::Exhausted,
            )),
            GeometryError::PlanarCurve(hypercurve::ExactCurveError::Invalid {
                operation: hypercurve::CurveOperation2::Evaluation,
                family: Some(hypercurve::CurveFamily2::PolynomialBSpline),
                cause: hypercurve::CurveError::Scalar(hyperreal::Problem::Exhausted),
            }),
            GeometryError::Numeric(hyperreal::Problem::Cancelled),
            GeometryError::PolynomialTopology(
                hypersolve::bivariate_topology::BivariateTopologyError::StorageUnavailable,
            ),
            GeometryError::PolynomialTopology(
                hypersolve::bivariate_topology::BivariateTopologyError::BudgetExhausted,
            ),
            GeometryError::PlanarClassificationUnresolved(
                hypercurve::UncertaintyReason::BudgetExhausted,
            ),
            GeometryError::PlanarClassificationUnresolved(
                hypercurve::UncertaintyReason::StorageUnavailable,
            ),
            GeometryError::PlanarCurveConstruction(
                hypercurve::CurveError::UncertainFiniteCurveProjection {
                    reason: hypercurve::UncertaintyReason::BudgetExhausted,
                },
            ),
            GeometryError::PlanarCurveConstruction(
                hypercurve::CurveError::UncertainFiniteCurveProjection {
                    reason: hypercurve::UncertaintyReason::StorageUnavailable,
                },
            ),
        ] {
            check_stopped_candidate(error);
        }
    }

    /// The helper skips a failed comparison and proves the next candidate.
    #[test]
    fn failed_comparisons_do_not_hide_provable_candidates() {
        let proved = first_proved_equal(vec![Real::zero(), Real::one()], |candidate| {
            if *candidate == Real::zero() {
                Err(GeometryError::UnsupportedIntersection)
            } else {
                Ok(Ordering::Equal)
            }
        });
        assert!(proved.unwrap().is_some_and(|value| value == Real::one()));
    }
}
