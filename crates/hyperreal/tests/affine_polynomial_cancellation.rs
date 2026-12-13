//! Ring identities behind symbolic affine planes, with independent controls.
use hyperreal::{Rational, Real, RealSign};

/// Evaluate the affine plane residual from two trigonometric coordinates and their translated origin using signed products.
fn affine_residual() -> Real {
    let origin = Real::from(6) - Real::from(2).sqrt().unwrap();
    let u = Real::from(6) - Real::from(2) * (Real::pi() / Real::from(8)).unwrap().sin();
    let v = Real::from(6)
        - Real::from(2)
            * ((Real::pi() * Real::from(3)) / Real::from(8))
                .unwrap()
                .sin();
    let nx = Real::from(6) * (&v - &origin);
    let ny = Real::from(-6) * (&u - &origin);
    let offset = -Real::dot2_refs([&nx, &ny], [&origin, &origin]);
    Real::signed_product_sum([true; 3], [[&nx, &u], [&ny, &v], [&offset, &Real::one()]])
}

#[test]
/// Check the expanded plane residual reduces to zero with an exact sign at the coarse grid.
fn affine_plane_identity_has_an_exact_rational_proof() {
    // h(v-o)u-h(u-o)v-[h(v-o)o-h(u-o)o] expands to zero.
    let value = affine_residual();
    assert_eq!(value.exact_rational_normal_form(), Some(Rational::zero()));
    assert_eq!(value.certified_sign_until(0).sign(), Some(RealSign::Zero));
}

#[test]
/// Recover each signed one-trillionth offset after removing the affine identity.
fn exact_displacements_survive_affine_cancellation() {
    for numerator in [-1_i64, 1] {
        let displacement = Rational::fraction(numerator, 1_000_000_000_000_u64).unwrap();
        let value = affine_residual() + Real::from(displacement.clone());
        assert_eq!(value.exact_rational_normal_form(), Some(displacement));
        assert_eq!(
            value.certified_sign_until(0).sign(),
            Some(if numerator < 0 {
                RealSign::Negative
            } else {
                RealSign::Positive
            }),
        );
    }
}

/// Independently construct a radical and two sine values used as atoms in the distributive identity.
fn atoms() -> [Real; 3] {
    [
        (Real::pi() / Real::from(8)).unwrap().sin(),
        Real::e().sin(),
        Real::from(2).sqrt().unwrap(),
    ]
}

#[test]
/// Require factored and expanded polynomials over separately built atoms to cancel exactly.
fn independently_rebuilt_atoms_obey_distributivity() {
    let [a, b, c] = atoms();
    let [x, y, z] = atoms();
    // (a+b)(a+c) - a^2 - ab - ac - bc = 0, without trig relations.
    let value = (&a + &b) * (&a + &c) - (&x * &x + &x * &y + &x * &z + &y * &z);
    assert_eq!(value.exact_rational_normal_form(), Some(Rational::zero()));
}

#[test]
/// Recover exact offsets from the unit circle at angle e and preserve an unresolved angle-addition proof.
fn unit_circle_proofs_preserve_offsets_and_unproved_angle_addition() {
    // Preserve the original e-angle fixture, now with its additional exact
    // unit-circle proof; signed offsets rule out treating near-zero as zero.
    for numerator in [-1, 0, 1] {
        let sine = Real::e().sin();
        let cosine = Real::e().cos();
        let original = &sine * &sine + &cosine * &cosine - Real::one();
        let offset = Rational::fraction(numerator, 1_000_000_000_000_u64).unwrap();
        let value = original + Real::from(offset.clone());
        assert_eq!(value.exact_rational_normal_form(), Some(offset));
        assert_eq!(
            value.certified_sign_until(-512).sign(),
            Some(match numerator {
                -1 => RealSign::Negative,
                0 => RealSign::Zero,
                _ => RealSign::Positive,
            })
        );
    }
    // This separate exact identity still requires an unavailable angle-
    // addition proof. Failure to recognize it cannot certify a zero.
    let value = (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin();
    assert_eq!(value.exact_rational_normal_form(), None);
    assert_eq!(value.certified_sign_until(-512).sign(), None);
}

#[test]
/// Check the reduced rotation orders, then prove unit-circle cancellation and offsets at all three angles.
fn unit_circle_proofs_cover_rational_turns_beyond_the_cyclotomic_order_limit() {
    // Cosine can retain a complementary sine argument. The reduced number of
    // full turns gives the order of exp(i*angle) for each exact degree input.
    for (numerator, denominator, order) in [
        (1, 10_000_u64, 3_600_000_u64),
        (1, 360, 129_600),
        (12_345, 1_000, 24_000),
    ] {
        let turns = Rational::fraction(numerator, 360 * denominator).unwrap();
        assert_eq!(turns.denominator(), &order.into());
        let angle = Real::new(Rational::fraction(numerator, denominator).unwrap()).to_radians();
        let (sine, cosine) = (angle.clone().sin(), angle.cos());
        for offset in [-1, 0, 1] {
            let offset = Rational::fraction(offset, 1_000_000_000_000_u64).unwrap();
            let value =
                &sine * &sine + &cosine * &cosine - Real::one() + Real::from(offset.clone());
            assert_eq!(value.exact_rational_normal_form(), Some(offset));
        }
        // Rotating (3, -5) by the angle and back returns its coordinates.
        let (x, y) = (Real::from(3), Real::from(-5));
        let (u, v) = (&cosine * &x - &sine * &y, &sine * &x + &cosine * &y);
        let back = &cosine * &u + &sine * &v;
        assert_eq!(
            (back - &x).exact_rational_normal_form(),
            Some(Rational::zero())
        );
    }
}

/// `(sin^2 + cos^2)^5 - 1 + offset` for the turn of 1/10000 degree: degree
/// ten in two atoms that only the unit-circle relation relates.
fn unit_circle_fifth_power(offset: &Rational) -> Real {
    let angle = Real::new(Rational::fraction(1, 10_000).unwrap()).to_radians();
    let (sine, cosine) = (angle.clone().sin(), angle.cos());
    let circle = &sine * &sine + &cosine * &cosine;
    let squared = &circle * &circle;
    &squared * &squared * &circle - Real::one() + Real::from(offset.clone())
}

#[test]
/// Check the extended normal form on two degree-ten identities declined by the ordinary attempt.
fn degree_ten_identities_need_the_extended_relation_attempt() {
    // Both values exceed the ordinary degree limit of 8; the extended attempt
    // allows degree 12. The first needs sin^2 + cos^2 = 1, the second no
    // relation at all: (x + y)^5 (x - y)^5 = (x^2 - y^2)^5 for opaque x, y.
    for offset in [-1, 0, 1] {
        let offset = Rational::fraction(offset, 1_000_000_000_000_u64).unwrap();
        let value = unit_circle_fifth_power(&offset);
        assert_eq!(value.exact_rational_normal_form(), None);
        assert_eq!(value.extended_rational_normal_form(), Some(offset));
    }
    let (x, y) = (Real::e(), Real::from(3).ln().unwrap());
    let fifth = |value: Real| {
        let squared = &value * &value;
        &squared * &squared * &value
    };
    let value = fifth(&x + &y) * fifth(&x - &y) - fifth(&x * &x - &y * &y);
    assert_eq!(value.exact_rational_normal_form(), None);
    assert_eq!(
        value.extended_rational_normal_form(),
        Some(Rational::zero())
    );
    // A completed proof is retained, so a later sign query is immediate.
    assert_eq!(value.certified_sign_until(0).sign(), Some(RealSign::Zero));
}

#[test]
/// Check an unsupported angle relation, a degree-fourteen expression and retry after clearing a stop.
fn the_extended_relation_attempt_does_not_guess() {
    // Angle addition is outside every attempt; declining is not a proof.
    let value = (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin();
    assert_eq!(value.extended_rational_normal_form(), None);
    assert_eq!(value.certified_sign_until(-512).sign(), None);
    // Degree 14 is beyond the extended limit too.
    let angle = Real::new(Rational::fraction(1, 10_000).unwrap()).to_radians();
    let (sine, cosine) = (angle.clone().sin(), angle.cos());
    let circle = &sine * &sine + &cosine * &cosine;
    let cubed = &circle * &circle * &circle;
    let seventh = &cubed * &cubed * &circle - Real::one();
    assert_eq!(seventh.extended_rational_normal_form(), None);
    // Cancellation stops the attempt without retaining negative evidence.
    let mut cancelled = unit_circle_fifth_power(&Rational::zero());
    let signal = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(true));
    cancelled.abort(signal.clone());
    assert_eq!(cancelled.extended_rational_normal_form(), None);
    signal.store(false, std::sync::atomic::Ordering::Relaxed);
    assert_eq!(
        cancelled.extended_rational_normal_form(),
        Some(Rational::zero())
    );
}

#[test]
/// Query a proved affine identity at three grid requests and share its exact sign with four readers.
fn a_proved_identity_survives_precision_changes_and_concurrent_queries() {
    let value = affine_residual();
    let clone = value.clone();
    assert_eq!(value.exact_rational_normal_form(), Some(Rational::zero()));
    for precision in [0, -1100, 0] {
        assert_eq!(
            clone.certified_sign_until(precision).sign(),
            Some(RealSign::Zero)
        );
    }
    std::thread::scope(|scope| {
        for _ in 0..4 {
            scope.spawn(|| {
                assert_eq!(clone.exact_rational_normal_form(), Some(Rational::zero()));
                assert_eq!(clone.certified_sign_until(0).sign(), Some(RealSign::Zero));
            });
        }
    });
}

#[cfg(feature = "serde")]
#[test]
/// Require deterministic JSON across proof publication and recover exact zero after decoding.
fn a_polynomial_proof_preserves_the_authoritative_serialized_expression() {
    let value = affine_residual();
    let before = serde_json::to_string(&value).unwrap();
    assert_eq!(value.exact_rational_normal_form(), Some(Rational::zero()));
    assert_eq!(serde_json::to_string(&value).unwrap(), before);
    let restored: Real = serde_json::from_str(&before).unwrap();
    assert_eq!(
        restored.exact_rational_normal_form(),
        Some(Rational::zero())
    );
    assert_eq!(
        restored.certified_sign_until(0).sign(),
        Some(RealSign::Zero)
    );
}
