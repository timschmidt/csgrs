#[cfg(test)]
/// Exact angle construction, comparison, conservative declines and concurrent reuse.
mod atan_pi_anchor_tests {
    use super::*;

    /// Return arguments 1, sqrt(3), 1/sqrt(3) with independent expected principal sine squares 1/2, 3/4, 1/4.
    fn anchors() -> [(Computable, Rational); 3] {
        let three = Computable::rational(Rational::new(3)).sqrt();
        [
            (Computable::one(), Rational::fraction(1, 2).unwrap()),
            (three.clone(), Rational::fraction(3, 4).unwrap()),
            (three.inverse(), Rational::fraction(1, 4).unwrap()),
        ]
    }

    /// Require an exact zero sign at precision zero for value² minus the expected rational square.
    /// This checks squared magnitude; callers must establish the intended sign separately.
    fn assert_square(value: Computable, expected: &Rational) {
        assert_eq!(
            value
                .square()
                .add(Computable::rational(-expected.clone()))
                .sign_until(0),
            Some(RealSign::Zero)
        );
    }

    #[test]
    /// Check 126 angle forms from three anchors, two signs, seven periods and three complement compositions.
    /// Periods include -2^256 and 2^256+1. Before and after explicit angle warming,
    /// check sine/cosine signs and exact squares, then recheck squares after output
    /// refinement: 504 sign checks and 1008 square checks. In the unwarmed pass require
    /// the composed angle cache to stay empty; shared constant caches are not reset.
    fn atan_pi_anchors_preserve_facts_through_periods_and_complements() {
        let periods = [
            -(BigInt::one() << 256_usize),
            BigInt::from(-17),
            BigInt::from(-1),
            BigInt::zero(),
            BigInt::one(),
            BigInt::from(16),
            (BigInt::one() << 256_usize) + BigInt::one(),
        ];
        for (argument, sine_square) in anchors() {
            let cosine_square = Rational::one() - sine_square.clone();
            for sign in [-1, 1] {
                for period in &periods {
                    let principal = argument
                        .clone()
                        .multiply_rational(Rational::new(sign))
                        .atan();
                    let angle = principal.add(
                        Computable::pi().multiply_rational(Rational::from_bigint(period.clone())),
                    );
                    let parity = if period.bit(0) { -1 } else { 1 };
                    for (composed, squares, signs) in [
                        (
                            angle.clone(),
                            [sine_square.clone(), cosine_square.clone()],
                            [sign * parity, parity],
                        ),
                        (
                            Computable::pi().shift_right(1).add(angle.clone().negate()),
                            [cosine_square.clone(), sine_square.clone()],
                            [parity, sign * parity],
                        ),
                        (
                            Computable::pi()
                                .shift_right(1)
                                .negate()
                                .add(angle.clone().negate()),
                            [cosine_square.clone(), sine_square.clone()],
                            [-parity, -sign * parity],
                        ),
                    ] {
                        assert!(composed.cached().is_none());
                        for warm in [false, true] {
                            if warm {
                                let _ = composed.approx(-128);
                            }
                            for (i, value) in [composed.clone().sin(), composed.clone().cos()]
                                .into_iter()
                                .enumerate()
                            {
                                assert_eq!(
                                    value.sign_until(0),
                                    Some(if signs[i] > 0 {
                                        RealSign::Positive
                                    } else {
                                        RealSign::Negative
                                    })
                                );
                                assert_square(value.clone(), &squares[i]);
                                if !warm {
                                    assert!(composed.cached().is_none());
                                }
                                let _ = value.approx(-256);
                                assert_square(value, &squares[i]);
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    /// Decline seven non-anchor denominators, six nonzero 2^-512 perturbations and two other unsupported forms.
    /// For the perturbations, a coarse query must not claim zero and a -1024 query
    /// must prove the sign from strict increase of sine squared inside (0,pi/2).
    /// The coarse query may remain unresolved; decline alone does not prove inequality.
    fn atan_pi_anchor_reader_declines_unproved_correspondences() {
        for denominator in [1, 2, 5, 7, 8, 12, 1009] {
            let angle =
                Computable::pi().multiply_rational(Rational::fraction(1, denominator).unwrap());
            assert!(angle.pi_atan_trig_argument(true).is_none());
        }
        let epsilon = Rational::from_bigint_fraction(BigInt::one(), BigUint::one() << 512).unwrap();
        for (argument, square) in anchors() {
            let principal = argument.atan();
            for sign in [-1, 1] {
                let offset = &epsilon * Rational::new(sign);
                let angle = principal.clone().add(Computable::rational(offset));
                assert!(angle.pi_atan_trig_argument(true).is_none());
                let delta = angle
                    .sin()
                    .square()
                    .add(Computable::rational(-square.clone()));
                // The positive principal anchors are inside (0, pi/2), where
                // sine squared is strictly increasing. The offset is nonzero.
                assert_ne!(delta.sign_until(0), Some(RealSign::Zero));
                assert_eq!(
                    delta.sign_until(-1024),
                    Some(if sign > 0 {
                        RealSign::Positive
                    } else {
                        RealSign::Negative
                    })
                );
            }
        }
        let doubled = Computable::rational(Rational::fraction(1, 2).unwrap())
            .atan()
            .shift_left(1);
        assert!(doubled.pi_atan_trig_argument(true).is_none());
        let offset = Computable::pi().shift_right(2).add(Computable::one());
        assert!(offset.pi_atan_trig_argument(true).is_none());
    }

    #[test]
    /// Run sixteen workers over three shared anchor angles, with even workers explicitly warming each angle.
    /// Require sine/cosine square proofs in every worker and again after joining.
    /// This observes one concurrent execution; it is not exhaustive scheduling coverage
    /// or a timing/dispatch-count measurement, and squares alone do not determine signs.
    fn atan_pi_anchor_facts_survive_concurrent_refinement() {
        let values: Vec<_> = anchors()
            .into_iter()
            .map(|(argument, square)| (argument.atan(), square))
            .collect();
        let threads: Vec<_> = (0..16)
            .map(|worker| {
                let values = values.clone();
                std::thread::spawn(move || {
                    for (angle, sine_square) in values {
                        if worker % 2 == 0 {
                            let _ = angle.approx(-128);
                        }
                        assert_square(angle.clone().sin(), &sine_square);
                        assert_square(angle.cos(), &(Rational::one() - sine_square));
                    }
                })
            })
            .collect();
        for thread in threads {
            thread.join().unwrap();
        }
        for (angle, sine_square) in values {
            assert_square(angle.clone().sin(), &sine_square);
            assert_square(angle.cos(), &(Rational::one() - sine_square));
        }
    }

    /// Each row gives a + b√n = tan(kπ/d) in the first quadrant.
    const QUADRATIC_TANGENTS: [(i64, i64, i64, i64, u64); 4] = [
        (-1, 1, 2, 1, 8),
        (1, 1, 2, 3, 8),
        (2, -1, 3, 1, 12),
        (2, 1, 3, 5, 12),
    ];

    /// Exact tangent values follow from the half-angle formula at π/4,
    /// addition at π/4 ± π/6 and reciprocation in the first quadrant.
    /// Test both signs and both orientations with a common rational factor.
    /// A ±2^-512 perturbation is invisible at the requested grid, so only
    /// a proof may select its side. Neither root is sampled for this decision.
    #[test]
    fn quadratic_tangent_comparisons_preserve_exact_sides() {
        let tiny = Rational::from_bigint_fraction(BigInt::one(), BigUint::one() << 512).unwrap();
        for (a, b, n, k, d) in QUADRATIC_TANGENTS {
            let r = |v| Computable::rational(Rational::new(v));
            for sign in [-1, 1] {
                for weight in [-7, 7] {
                    for side in [-1, 0, 1] {
                        let argument = r(sign * a)
                            .add(r(n).sqrt().multiply(r(sign * b)))
                            .add(Computable::rational(&tiny * Rational::new(side)));
                        let angle = argument.atan();
                        let value = angle
                            .clone()
                            .multiply_rational(Rational::fraction(weight, 5).unwrap())
                            .add(Computable::pi().multiply_rational(
                                Rational::fraction(-weight * sign * k, 5 * d).unwrap(),
                            ));
                        let expected = Some(public_sign(Rational::new(weight * side).sign()));
                        assert_eq!(
                            value.sign_until(0),
                            expected,
                            "{k}/{d}, {weight}, {sign}, {side}"
                        );
                        assert!(angle.cached().is_none());
                        assert!(value.cached().is_none());
                        let _ = value.approx(-160);
                        assert_eq!(value.sign_until(-1024), expected);
                    }
                }
            }
        }
    }

    /// Check the public scalar after refinement and, with serde, JSON replay.
    /// Require the retained angle to survive a second operation as an exact
    /// zero displacement, including the negative principal branches.
    #[test]
    fn retained_atan_difference_is_exact_on_the_real_surface() {
        use crate::Real;
        for (a, b, n, k, d) in QUADRATIC_TANGENTS {
            for sign in [-1, 1] {
                let input =
                    Real::from(sign * a) + Real::from(sign * b) * Real::from(n).sqrt().unwrap();
                let angle = input.atan().unwrap();
                let expected = (Real::from(sign * k) * Real::pi() / Real::from(d)).unwrap();
                let check = |value: Real| {
                    let difference = value - &expected;
                    assert_eq!(difference.refine_sign_until(0), Some(RealSign::Zero));
                    assert_eq!(difference.atan2(-Real::one()).unwrap(), Real::pi());
                };
                check(angle.clone());
                #[cfg(feature = "serde")]
                check(Real::from_json(&angle.to_json()).unwrap());
                let _ = angle.certified_rational_interval(-160).unwrap();
                check(angle);
            }
        }
    }

    /// Imported atan kernels may retain the operand even for an angle
    /// normally stored as a π multiple. Check both signs, including
    /// the inverse root. Exclude period aliases and unsupported ratios.
    #[test]
    fn principal_tangent_does_not_wrap_comparisons() {
        for ((operand, _), d) in anchors().into_iter().zip([4, 3, 6]) {
            for sign in [-1, 1] {
                let x = operand.clone().multiply_rational(Rational::new(sign));
                let angle = Computable::atan_deferred(x);
                let delta = angle
                    .add(Computable::pi().multiply_rational(Rational::fraction(-sign, d).unwrap()));
                assert_eq!(delta.sign_until(0), Some(RealSign::Zero));
                assert!(delta.cached().is_none());
            }
        }
        for (k, d) in [
            (0, 1),
            (1, 2),
            (5, 8),
            (-7, 12),
            (9, 8),
            (-13, 12),
            (1, 5),
            (1, 16),
        ] {
            assert!(AtanPiAnchor::principal_tangent(Rational::fraction(k, d).unwrap()).is_none());
        }
        let tiny = Rational::from_bigint_fraction(BigInt::one(), BigUint::one() << 128).unwrap();
        assert!(AtanPiAnchor::principal_tangent(tiny.clone()).is_none());
        let near = Rational::fraction(1, 8).unwrap() + tiny;
        assert!(AtanPiAnchor::principal_tangent(near).is_none());
        let multiple = Computable::pi().multiply_rational(Rational::fraction(-1, 8).unwrap());
        // A second independent radical in the residual exceeds this proof.
        let mixed = Computable::atan_deferred(Computable::sqrt_constant(3).unwrap()).add(multiple);
        assert_eq!(mixed.inverse_trig_linear_sign(), None);
    }

    /// A cold equality uses the tangent proof once. A second query should
    /// read the sign cache without reconstructing the comparison.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn retained_tangent_decision_is_cached() {
        use crate::dispatch_trace::{reset, take_trace, with_recording};
        let x = Computable::sqrt_constant(2)
            .unwrap()
            .add(Computable::one().negate());
        let delta = x.atan().add(Computable::pi().shift_right(3).negate());
        for count in [1, 0] {
            reset();
            assert_eq!(with_recording(|| delta.sign_until(0)), Some(RealSign::Zero));
            let trace = take_trace();
            assert_eq!(
                trace.path_count("computable", "inverse_trig_linear_sign", "atan-tangent"),
                count
            );
            assert_eq!(
                trace.path_count("computable", "sign_until", "exact-sign-cache"),
                1
            );
        }
    }
}
