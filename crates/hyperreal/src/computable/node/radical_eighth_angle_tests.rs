#[cfg(test)]
/// Raw-graph half-angle identities, signed arctangent rotations, a factored determinant and recognition limits.
mod radical_eighth_angle_tests {
    use super::*;

    /// Construct the requested graph node with invalid bound/sign facts and no signal.
    /// Bypass ordinary constructor simplification so each fixture exercises retained syntax.
    fn raw(approximation: Approximation) -> Computable {
        Computable {
            internal: Arc::new(Node::new(
                approximation,
                BoundCache::Invalid,
                ExactSignCache::Invalid,
            )),
            signal: None,
        }
    }
    /// Build an exact integer as a raw rational node with initially invalid sign facts.
    fn number(n: i32) -> Computable {
        raw(Approximation::Ratio(Rational::from(n)))
    }
    /// Keep a raw binary sum instead of folding or simplifying its operands.
    fn add(a: Computable, b: Computable) -> Computable {
        raw(Approximation::Add(a, b))
    }
    /// Keep a raw product so the radical reducer must establish its square relations.
    fn mul(a: Computable, b: Computable) -> Computable {
        raw(Approximation::Multiply(a, b))
    }
    /// Wrap a raw negation without importing a known sign.
    fn neg(a: Computable) -> Computable {
        raw(Approximation::Negate(a))
    }
    /// Build a product of two handles sharing the same child, rather than a Square node.
    fn square(a: Computable) -> Computable {
        mul(a.clone(), a)
    }
    /// Retain a raw PrescaledSin at the exact rational multiple n/d of pi.
    /// Use a binary shift for pi/8 and multiplication otherwise, covering both argument
    /// recognizer forms. The denominator must be nonzero or the fixture panics.
    fn sine(n: i64, d: u64) -> Computable {
        let pi = raw(Approximation::Constant(SharedConstant::Pi));
        let argument = if (n, d) == (1, 8) {
            raw(Approximation::Offset(pi, -3))
        } else {
            mul(
                pi,
                raw(Approximation::Ratio(Rational::fraction(n, d).unwrap())),
            )
        };
        raw(Approximation::PrescaledSin(argument))
    }

    #[test]
    /// Prove four half-angle identities for x=sin(pi/8), y=sin(3*pi/8), including 4*x*y=sqrt(2).
    /// For each, assert signed residuals -7, 0 and 11 twice without a numeric root cache.
    /// Also prove both sines positive and require their retained sine-node tags. Repeating
    /// a successful query checks behavior, not a claim that its reduction basis was cached.
    fn eighth_angle_tower_proves_selected_roots_and_products() {
        let (x, y) = (sine(1, 8), sine(3, 8));
        let q = raw(Approximation::Constant(SharedConstant::Sqrt2));
        let identities = [
            add(add(square(x.clone()), square(y.clone())), number(-1)),
            add(
                add(mul(number(4), square(x.clone())), q.clone()),
                number(-2),
            ),
            add(
                add(mul(number(4), square(y.clone())), neg(q.clone())),
                number(-2),
            ),
            add(mul(number(4), mul(x.clone(), y.clone())), neg(q)),
        ];
        for identity in identities {
            for (residual, sign) in [
                (-7, RealSign::Negative),
                (0, RealSign::Zero),
                (11, RealSign::Positive),
            ] {
                let expression = add(identity.clone(), number(residual));
                assert_eq!(expression.radical_tower_sign(), Some(sign));
                assert_eq!(expression.radical_tower_sign(), Some(sign));
                assert!(expression.cached().is_none(), "proof must not refine");
            }
        }
        assert_eq!(x.radical_tower_sign(), Some(RealSign::Positive));
        assert_eq!(y.radical_tower_sign(), Some(RealSign::Positive));
        assert!(matches!(
            x.internal.approximation,
            Approximation::PrescaledSin(_)
        ));
        assert!(matches!(
            y.internal.approximation,
            Approximation::PrescaledSin(_)
        ));
    }

    #[test]
    /// Prove the factored scalar determinant a*r^2*(x^2+y^2-1) vanishes at the selected angles.
    /// Use a=3/2 and r=2/5; the body evaluates this supplied factorization and invokes
    /// no hull or four-point determinant implementation.
    fn eighth_angle_tower_proves_the_full_hull_determinant() {
        // Independently expanded determinant of (0,r,0), (a,a,-r),
        // (0,-rx,-ry), (a,a+ry,-rx): a*r²*(x²+y²-1).
        let (x, y) = (sine(1, 8), sine(3, 8));
        let a = raw(Approximation::Ratio(Rational::fraction(3, 2).unwrap()));
        let r = raw(Approximation::Ratio(Rational::fraction(2, 5).unwrap()));
        let expression = mul(
            mul(a, square(r)),
            add(add(square(x), square(y)), number(-1)),
        );
        assert_eq!(expression.radical_tower_sign(), Some(RealSign::Zero));
    }

    #[test]
    /// Decline unsupported pure π fractions, an inverse at zero and a raw
    /// square root of a negative half-angle residual. Leave sign facts invalid.
    fn eighth_angle_tower_rejects_unsupported_leaves_and_invalid_domains() {
        for angle in [sine(1, 7), sine(5, 8), sine(9, 8), sine(1, 16)] {
            assert_eq!(angle.radical_tower_sign(), None);
            assert!(matches!(
                angle.internal.facts.exact_sign(),
                ExactSignCache::Invalid
            ));
        }
        let zero = add(add(square(sine(1, 8)), square(sine(3, 8))), number(-1));
        let invalid = raw(Approximation::Sqrt(add(zero.clone(), number(-1))));
        assert_eq!(invalid.radical_tower_sign(), None);
        assert!(matches!(
            invalid.internal.facts.exact_sign(),
            ExactSignCache::Invalid
        ));
        let inverse = raw(Approximation::Inverse(zero));
        assert_eq!(inverse.radical_tower_sign(), None);
        assert!(matches!(
            inverse.internal.facts.exact_sign(),
            ExactSignCache::Invalid
        ));
    }

    /// Build (k π/2 + atan(q)) / 2ⁿ without simplifying the angle.
    /// Keep both trig recipes on the same uncached argument.
    fn divided_turn(k: i32, q: Rational, n: i32) -> (Computable, Computable) {
        let pi = raw(Approximation::Constant(SharedConstant::Pi));
        let base = add(
            raw(Approximation::Offset(mul(number(k), pi), -1)),
            raw(Approximation::AtanRational(q)),
        );
        let a = raw(Approximation::Offset(base, -n));
        (
            raw(Approximation::PrescaledSin(a.clone())),
            raw(Approximation::PrescaledCos(a)),
        )
    }

    /// Rotating the 3-4-5 triangle by quarter turns gives each double
    /// angle exactly. Half angles rotate through eight octants. Check
    /// both signs independently of the squared magnitudes.
    #[test]
    fn atan_ruling_signed_octants() {
        for k in -9_i32..=9 {
            for sign in [-1, 1] {
                let q = Rational::fraction(i64::from(3 * sign), 4).unwrap();
                let (s, c) = divided_turn(k, q.clone(), 0);
                let (a, b) = [
                    (3 * sign, 4),
                    (4, -3 * sign),
                    (-3 * sign, -4),
                    (-4, 3 * sign),
                ][k.rem_euclid(4) as usize];
                for (value, expected) in [(s, a), (c, b)] {
                    let residual = add(mul(number(5), value), number(-expected));
                    assert_eq!(residual.radical_tower_sign(), Some(RealSign::Zero));
                }
                let (s, c) = divided_turn(k, q, 1);
                let (sy, cx) = [
                    (sign, 1),
                    (1, 1),
                    (1, -sign),
                    (1, -1),
                    (-sign, -1),
                    (-1, -1),
                    (-1, sign),
                    (-1, 1),
                ][k.rem_euclid(8) as usize];
                for (value, dir, squared) in [(s, sy, 5 - b), (c, cx, 5 + b)] {
                    let expected = if dir < 0 {
                        RealSign::Negative
                    } else {
                        RealSign::Positive
                    };
                    assert_eq!(
                        value.radical_tower_sign(),
                        Some(expected),
                        "turn {k}, sign {sign}"
                    );
                    let residual = add(mul(number(10), square(value.clone())), number(-squared));
                    assert_eq!(residual.radical_tower_sign(), Some(RealSign::Zero));
                    assert!(value.cached().is_none());
                }
            }
        }
    }

    /// For a = (atan(3/4) − π/2)/2 the pair is (−1,2)/√5.
    /// A further halving must retain the negative sine. Compare
    /// the non-Pythagorean case to the nested root for atan(1)/2.
    #[test]
    fn atan_ruling_uses_selected_principal_roots() {
        let q = Rational::fraction(3, 4).unwrap();
        let (s, c) = divided_turn(-1, q.clone(), 1);
        let root = raw(Approximation::Sqrt(number(5)));
        for (leaf, n) in [(s, 1), (c, -2)] {
            let zero = add(mul(leaf, root.clone()), number(n));
            for (delta, expected) in [
                (-1, RealSign::Negative),
                (0, RealSign::Zero),
                (1, RealSign::Positive),
            ] {
                let shifted = add(
                    zero.clone(),
                    raw(Approximation::Offset(number(delta), -256)),
                );
                assert_eq!(shifted.radical_tower_sign(), Some(expected));
                assert_eq!(shifted.radical_tower_sign(), Some(expected));
                assert!(shifted.cached().is_none());
            }
            let pole = raw(Approximation::Inverse(zero));
            assert_eq!(pole.radical_tower_sign(), None);
        }
        let (s, c) = divided_turn(-1, q, 2);
        assert_eq!(s.radical_tower_sign(), Some(RealSign::Negative));
        assert_eq!(c.radical_tower_sign(), Some(RealSign::Positive));
        let double = mul(number(2), mul(s, c));
        assert_eq!(
            add(mul(double, root), number(1)).radical_tower_sign(),
            Some(RealSign::Zero)
        );
        let (s, c) = divided_turn(0, Rational::one(), 1);
        for (value, eighth) in [(s, 1), (c, 3)] {
            assert_eq!(
                add(value, neg(sine(eighth, 8))).radical_tower_sign(),
                Some(RealSign::Zero)
            );
        }
    }

    /// Test reflection before halving with full turns beyond machine
    /// integer range. On an axis the selected zero must stay exactly zero.
    #[test]
    fn atan_ruling_reflections_and_axes() {
        let a = raw(Approximation::AtanRational(
            Rational::fraction(3, 4).unwrap(),
        ));
        let pi = raw(Approximation::Constant(SharedConstant::Pi));
        for direction in [-1, 1] {
            let turns = raw(Approximation::Offset(
                mul(number(direction), pi.clone()),
                105,
            ));
            let base = add(raw(Approximation::Offset(pi.clone(), -1)), neg(a.clone()));
            let angle = raw(Approximation::Offset(add(turns, base), -1));
            let s = raw(Approximation::PrescaledSin(angle.clone()));
            let c = raw(Approximation::PrescaledCos(angle));
            let root = raw(Approximation::Sqrt(number(5)));
            for (leaf, n) in [(s, 1), (c, 2)] {
                let residual = add(mul(root.clone(), leaf), number(-n));
                assert_eq!(residual.radical_tower_sign(), Some(RealSign::Zero));
            }
        }
        for (k, sy, cx) in [(-4, 0, -1), (-2, -1, 0), (0, 0, 1), (2, 1, 0), (4, 0, -1)] {
            let (s, c) = divided_turn(k, Rational::zero(), 1);
            for (leaf, n) in [(s, sy), (c, cx)] {
                assert_eq!(
                    add(leaf, number(-n)).radical_tower_sign(),
                    Some(RealSign::Zero)
                );
            }
        }
    }

    /// A rational translation, non-quarter base, third of an angle,
    /// oversized rational input and excessive root depth cannot supply
    /// a certificate. A decline must leave the shared argument usable.
    #[test]
    fn atan_ruling_respects_form_and_growth_guards() {
        let a = raw(Approximation::AtanRational(
            Rational::fraction(3, 4).unwrap(),
        ));
        let third = raw(Approximation::Ratio(Rational::fraction(1, 3).unwrap()));
        let pi = raw(Approximation::Constant(SharedConstant::Pi));
        for argument in [
            add(a.clone(), number(1)),
            add(a.clone(), mul(third.clone(), pi)),
            mul(third, a.clone()),
            raw(Approximation::Offset(a.clone(), -11)),
            raw(Approximation::AtanRational(Rational::from_bigint(
                BigInt::one() << 4096_usize,
            ))),
        ] {
            let value = raw(Approximation::PrescaledSin(argument));
            assert_eq!(value.radical_tower_sign(), None);
            assert_eq!(value.radical_tower_sign(), None);
            assert!(matches!(
                value.internal.facts.exact_sign(),
                ExactSignCache::Invalid
            ));
        }
        assert_eq!(
            raw(Approximation::PrescaledSin(a)).radical_tower_sign(),
            Some(RealSign::Positive)
        );
    }
}
