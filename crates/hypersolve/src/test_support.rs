//! Shared exact scalar fixtures and reference interval kernels for solver unit tests.

#[path = "../../hyperreal/tests/support/real_order.rs"]
mod fixture_order;
pub(crate) use fixture_order::real_order;

use hyperreal::Real;

/// Return exactly 2⁻³⁰⁰⁰ through two cancelling geometric expressions involving π and √2.
/// The sign is positive regardless of which scalar proof recognizes the cancellation.
pub(crate) fn exact_normal_positive() -> Real {
    let root_two = Real::from(2).sqrt().unwrap();
    let root_two_over_pi = (root_two.clone() / Real::pi()).unwrap();
    let half = (Real::from(1) / Real::from(2)).unwrap();
    let shared_offset = root_two.clone() * Real::from(3) + half;
    let contact = (((root_two.clone() * Real::from(4) - shared_offset.clone()) * Real::pi())
        * root_two_over_pi.clone()
        / Real::from(4))
    .unwrap();
    let domain = (((root_two * Real::from(2) - shared_offset) * Real::pi()) * root_two_over_pi
        / Real::from(4))
    .unwrap()
        + Real::from(1);
    contact - domain + Real::from(2).powi_i64(-3000).unwrap()
}

/// Check the rational certificate for sin²(e)+cos²(e)−1, then return a separate
/// sine addition identity to exercise symbolic zero at a predicate policy boundary.
pub(crate) fn terminal_zero() -> Real {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let original = &sine * &sine + &cosine * &cosine - Real::one();
    // Preserve the original identity as a newly certified proof case.
    assert_eq!(
        original.exact_rational_normal_form(),
        Some(hyperreal::Rational::zero())
    );
    // A separate angle-addition identity retains the terminal-policy control.
    (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin()
}

/// Exactly 2⁻⁸¹⁹² expressed with a cancelling sine addition identity. A
/// terminal sign at 512 bits can round this positive value to zero.
pub(crate) fn positive_below_terminal_precision() -> Real {
    terminal_zero() + Real::from(2).powi_i64(-8192).unwrap()
}

/// Pair each of 26 polynomials with the 25 ordered pairs drawn from
/// {−7/3, −1/3, 0, 1/3, 7/3} and two windows with a π endpoint.
/// The 702 cases cover reversed bounds, singletons and symbolic coefficients.
pub(crate) fn rational_horner_cases() -> Vec<(Vec<Real>, Real, Real)> {
    use hyperreal::Rational;
    let mut polynomials = vec![vec![], vec![Real::zero()], vec![Real::one()]];
    for degree in 1..=16 {
        polynomials.push(
            (0..=degree)
                .map(|i| {
                    Real::from(
                        Rational::fraction(
                            ((i * 37 + degree * 13) % 41) as i64 - 20,
                            ((i * 11 + degree) % 19 + 1) as u64,
                        )
                        .unwrap(),
                    )
                })
                .collect(),
        );
    }
    polynomials.extend([
        vec![Real::one(), Real::pi(), Real::one()],
        vec![Real::one(), Real::pi()],
        vec![Real::pi(), Real::one()],
        vec![Real::pi()],
        vec![Real::from(2), Real::zero(), Real::zero(), Real::one()],
        vec![Real::one(), Real::zero(), Real::zero()],
        vec![
            Real::from(
                "12345678901234567890123456789/17"
                    .parse::<Rational>()
                    .unwrap(),
            ),
            Real::one(),
            Real::from(
                "-98765432109876543210987654321/19"
                    .parse::<Rational>()
                    .unwrap(),
            ),
        ],
    ]);
    let mut cases = Vec::new();
    for polynomial in polynomials {
        for lower in [-7, -1, 0, 1, 7] {
            for upper in [-7, -1, 0, 1, 7] {
                cases.push((
                    polynomial.clone(),
                    Real::from(Rational::fraction(lower, 3).unwrap()),
                    Real::from(Rational::fraction(upper, 3).unwrap()),
                ));
            }
        }
        cases.push((polynomial.clone(), Real::pi(), Real::from(4)));
        cases.push((polynomial, Real::zero(), Real::pi()));
    }
    assert_eq!(cases.len(), 702, "retain the full Horner migration corpus");
    cases
}

/// Run each Horner backend in a fresh process and compare its ordered trace lines.
/// Require the expected count from the legacy backend before accepting agreement.
#[cfg(feature = "dispatch-trace")]
pub(crate) fn compare_horner_processes(
    test: &str,
    expected_windows: usize,
    run: impl FnOnce(bool),
) {
    /// Select the implementation inside the named libtest receiver.
    const KEY: &str = "HYPERSOLVE_HORNER_BACKEND";
    if let Ok(backend) = std::env::var(KEY) {
        assert!(backend == "legacy" || backend == "shared");
        // Finish libtest's single-thread progress line before emitting Horner records.
        println!();
        run(backend == "legacy");
        return;
    }
    let process = |backend| {
        let output = std::process::Command::new(std::env::current_exe().unwrap())
            .args(["--exact", test, "--test-threads=1", "--nocapture"])
            .env(KEY, backend)
            .output()
            .unwrap();
        assert!(
            output.status.success(),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
        String::from_utf8(output.stdout)
            .unwrap()
            .lines()
            .filter(|line| line.starts_with("HORNER "))
            .map(str::to_owned)
            .collect::<Vec<_>>()
    };
    let old = process("legacy");
    let new = process("shared");
    assert_eq!(old.len(), expected_windows);
    assert_eq!(new, old);
}

/// Compute the exact bounds of a product of two nonempty closed rational intervals.
/// The sign-partitioned reference kernel from 8f5c14723 supplies the migration oracle.
pub(crate) fn legacy_rational_interval_product(
    left_lower: &hyperreal::Rational,
    left_upper: &hyperreal::Rational,
    right_lower: &hyperreal::Rational,
    right_upper: &hyperreal::Rational,
) -> (hyperreal::Rational, hyperreal::Rational) {
    if !left_lower.is_negative() {
        if !right_lower.is_negative() {
            return (left_lower * right_lower, left_upper * right_upper);
        }
        if !right_upper.is_positive() {
            return (left_upper * right_lower, left_lower * right_upper);
        }
        return (left_upper * right_lower, left_upper * right_upper);
    }
    if !left_upper.is_positive() {
        if !right_lower.is_negative() {
            return (left_lower * right_upper, left_upper * right_lower);
        }
        if !right_upper.is_positive() {
            return (left_upper * right_upper, left_lower * right_lower);
        }
        return (left_lower * right_upper, left_lower * right_lower);
    }
    if !right_lower.is_negative() {
        return (left_lower * right_upper, left_upper * right_upper);
    }
    if !right_upper.is_positive() {
        return (left_upper * right_lower, left_lower * right_lower);
    }
    let first_lower = left_lower * right_upper;
    let second_lower = left_upper * right_lower;
    let first_upper = left_lower * right_lower;
    let second_upper = left_upper * right_upper;
    let lower = if first_lower <= second_lower {
        first_lower
    } else {
        second_lower
    };
    let upper = if first_upper >= second_upper {
        first_upper
    } else {
        second_upper
    };
    (lower, upper)
}
