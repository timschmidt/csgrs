#[cfg(test)]
/// Argument-congruence proofs, function separation, inverse guards and retry limits.
mod ring_trig_congruence_tests {
    use super::*;

    /// Build an unsimplified recipe with invalid bound/sign facts, no sample and no stop signal.
    /// Fixtures use symbolic identities without relying on numeric evaluation of raw kernels.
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
    /// Create an exact i32 as a raw Ratio node, preserving the unsimplified test graph.
    fn number(n: i32) -> Computable {
        raw(Approximation::Ratio(Rational::from(n)))
    }
    /// Build a raw sum with the supplied operand order and sharing.
    fn add(a: Computable, b: Computable) -> Computable {
        raw(Approximation::Add(a, b))
    }
    /// Build a raw product without simplifying coefficients or discarding operand domains.
    fn multiply(a: Computable, b: Computable) -> Computable {
        raw(Approximation::Multiply(a, b))
    }
    /// Wrap an operand in raw negation without simplifying its recipe.
    fn negate(a: Computable) -> Computable {
        raw(Approximation::Negate(a))
    }
    /// Build a raw cosine when requested, otherwise a raw sine, over the supplied argument.
    /// This fixture helper does not perform prescaling or numerical kernel-range admission.
    fn function(cosine: bool, argument: Computable) -> Computable {
        raw(if cosine {
            Approximation::PrescaledCos(argument)
        } else {
            Approximation::PrescaledSin(argument)
        })
    }
    /// Return 3*(a+pi)-3*pi and 3*a for a=atan(3/4).
    /// The two graphs are structurally different but have exactly equal argument values.
    fn arguments() -> (Computable, Computable) {
        let a = raw(Approximation::AtanRational(
            Rational::fraction(3, 4).unwrap(),
        ));
        let pi = Computable::pi();
        // 3*(a+pi)-3*pi = 3*a, independently of the actual value of a.
        (
            add(
                multiply(number(3), add(a.clone(), pi.clone())),
                negate(multiply(number(3), pi)),
            ),
            multiply(number(3), a),
        )
    }
    /// Subtract the same trig function applied to the two exactly equal argument graphs.
    fn identity(cosine: bool) -> Computable {
        let (a, b) = arguments();
        add(function(cosine, a), negate(function(cosine, b)))
    }

    #[test]
    /// Require congruence beyond the shared-root-only stage for both functions and three residuals.
    /// Do not merge sine with cosine, or arguments differing by an exact 10^-12; successful
    /// proofs must leave the queried expression without a numerical sample.
    fn exact_arguments_share_only_the_same_function() {
        for cosine in [false, true] {
            for residual in [-7, 0, 11] {
                let value = add(identity(cosine), number(residual));
                assert_eq!(value.bounded_root_square_rational(), None);
                assert_eq!(
                    value.bounded_trig_congruence_rational(),
                    Some(Rational::from(residual))
                );
                assert!(
                    value.cached().is_none(),
                    "no numeric refinement is part of congruence"
                );
            }
            let (a, b) = arguments();
            let mixed = add(function(cosine, a), negate(function(!cosine, b)));
            assert_eq!(mixed.bounded_trig_congruence_rational(), None);
            let (a, b) = arguments();
            let gap = Computable::rational(Rational::fraction(1, 1_000_000_000_000_u64).unwrap());
            let nearby = add(function(cosine, a), negate(function(cosine, add(b, gap))));
            assert_eq!(nearby.bounded_trig_congruence_rational(), None);
        }
    }

    #[test]
    /// Prove equal nested cos(sin(argument)) values and sine values after division by three.
    /// Both cases use query-local argument equality. Only the second
    /// requires admission of the reciprocal of three.
    fn nested_functions_and_quotients_reuse_the_same_proof_scope() {
        let (a, b) = arguments();
        let first = function(true, function(false, a));
        let second = function(true, function(false, b));
        let value = add(first, negate(second));
        assert_eq!(
            value.bounded_trig_congruence_rational(),
            Some(Rational::zero())
        );
        let (a, b) = arguments();
        let divide = |x| multiply(x, raw(Approximation::Inverse(number(3))));
        let value = add(
            function(false, divide(a)),
            negate(function(false, divide(b))),
        );
        assert_eq!(
            value.bounded_trig_congruence_rational(),
            Some(Rational::zero())
        );
    }

    #[test]
    /// Decline matching-looking sine/cosine differences whose arguments contain 1/0.
    /// No exact root sign may be published from the invalid argument identities.
    fn invalid_inverse_arguments_cannot_cancel_through_function_congruence() {
        for cosine in [false, true] {
            let (a, b) = arguments();
            let invalid = || raw(Approximation::Inverse(number(0)));
            let value = add(
                function(cosine, multiply(a, invalid())),
                negate(function(cosine, multiply(b, invalid()))),
            );
            assert_eq!(value.bounded_trig_congruence_rational(), None);
            assert!(matches!(
                value.internal.facts.exact_sign(),
                ExactSignCache::Invalid
            ));
        }
    }

    #[test]
    /// Exercise small node/work/depth allowances and a stopped congruence query.
    /// Failed queries leave the root unsigned; clearing cancellation permits a fresh proof.
    fn exhaustion_and_cancellation_preserve_retry() {
        let mut value = identity(true);
        for (nodes, work, depth) in [(2, 8192, 64), (512, 2, 64), (512, 8192, 2)] {
            let mut recognition = RingRecognition::new(&value);
            recognition.trig_arguments = Some(Vec::new());
            recognition.nodes_left = nodes;
            recognition.operations_left = work;
            assert!(recognition.expand_quotient(&value, depth).is_none());
        }
        assert!(matches!(
            value.internal.facts.exact_sign(),
            ExactSignCache::Invalid
        ));
        let signal = Arc::new(AtomicBool::new(true));
        value.abort(signal.clone());
        assert_eq!(value.bounded_trig_congruence_rational(), None);
        assert!(matches!(
            value.internal.facts.exact_sign(),
            ExactSignCache::Invalid
        ));
        signal.store(false, std::sync::atomic::Ordering::Relaxed);
        assert_eq!(
            value.bounded_trig_congruence_rational(),
            Some(Rational::zero())
        );
    }

    /// Test all quadrants against the signed rotations of (cos x, sin x).
    /// Raw trig nodes here exercise symbolic projection only, without invoking
    /// the numerical kernel outside its admitted interval.
    #[test]
    fn quarter_turn_reduction_uses_exact_signed_rotations() {
        let angle = raw(Approximation::Sqrt(number(2)));
        let x = function(true, angle.clone());
        let y = function(false, angle.clone());
        for reflected in [false, true] {
            let source = if reflected {
                negate(angle.clone())
            } else {
                angle.clone()
            };
            let b = if reflected {
                negate(y.clone())
            } else {
                y.clone()
            };
            for k in -9_i64..=9 {
                let turn = multiply(
                    Computable::pi(),
                    raw(Approximation::Ratio(Rational::fraction(k, 2).unwrap())),
                );
                let shifted = add(source.clone(), turn);
                let (cosine, sine) = match k.rem_euclid(4) {
                    0 => (x.clone(), b.clone()),
                    1 => (negate(b.clone()), x.clone()),
                    2 => (negate(x.clone()), negate(b.clone())),
                    _ => (b.clone(), negate(x.clone())),
                };
                for (kind, expected) in [(true, cosine), (false, sine)] {
                    let actual = function(kind, shifted.clone());
                    for (left, right) in [
                        (actual.clone(), expected.clone()),
                        (expected.clone(), actual.clone()),
                    ] {
                        let difference = add(left, negate(right));
                        let value = add(number(-7), multiply(number(3), difference));
                        assert_eq!(
                            value.bounded_trig_congruence_rational(),
                            Some(Rational::from(-7))
                        );
                        assert!(value.cached().is_none());
                    }
                    assert_eq!(
                        add(actual, expected).bounded_trig_congruence_rational(),
                        None
                    );
                }
            }
        }
    }

    /// Divide the two arguments by two and retain a nonzero result over
    /// a separate divisor. A zero-only or numerator-only projection is insufficient.
    #[test]
    fn quarter_turn_reduction_preserves_quotient_values() {
        let x = raw(Approximation::Sqrt(number(2)));
        let half = |value| multiply(value, raw(Approximation::Inverse(number(2))));
        let shifted = function(false, half(add(x.clone(), Computable::pi())));
        let original = function(true, half(x));
        let numerator = add(number(7), add(shifted, negate(original)));
        let value = multiply(numerator, raw(Approximation::Inverse(number(3))));
        assert_eq!(
            value.bounded_trig_congruence_rational(),
            Some(Rational::fraction(7, 3).unwrap())
        );
        assert!(value.cached().is_none());
    }

    /// A nearby angle or an unproved divisor cannot justify a signed substitution.
    /// Refusal with no remaining work and cancellation both allow a later retry.
    #[test]
    fn quarter_turn_reduction_respects_guards_and_remaining_work() {
        let half_pi = Computable::pi().shift_right(1);
        let compare = |x: Computable, shift: Computable| {
            add(
                function(false, add(x.clone(), shift)),
                negate(function(true, x)),
            )
        };
        let x = raw(Approximation::Sqrt(number(2)));
        let tiny = raw(Approximation::Offset(number(1), -1000));
        for value in [
            compare(x.clone(), add(half_pi.clone(), tiny)),
            compare(x.clone(), Computable::pi().shift_right(2)),
            compare(x.clone(), Computable::pi()),
            compare(raw(Approximation::Inverse(number(0))), half_pi.clone()),
        ] {
            assert_eq!(value.bounded_trig_congruence_rational(), None);
            assert!(matches!(
                value.internal.facts.exact_sign(),
                ExactSignCache::Invalid
            ));
        }
        let mut value = compare(x, half_pi);
        let mut recognition = RingRecognition::new(&value);
        recognition.trig_arguments = Some(Vec::new());
        let quotient = recognition
            .expand_quotient(&value, RingRecognition::MAX_DEPTH)
            .unwrap();
        assert_eq!(recognition.project_quotient(&quotient), None);
        recognition.operations_left = 0;
        assert_eq!(recognition.project_quarter_turns(quotient), None);
        let signal = Arc::new(AtomicBool::new(true));
        value.abort(signal.clone());
        assert_eq!(value.bounded_trig_congruence_rational(), None);
        assert!(matches!(
            value.internal.facts.exact_sign(),
            ExactSignCache::Invalid
        ));
        signal.store(false, std::sync::atomic::Ordering::Relaxed);
        assert_eq!(
            value.bounded_trig_congruence_rational(),
            Some(Rational::zero())
        );
    }

    /// Rational sine is odd and cosine is even. Combine both residues
    /// with a quarter turn on a separate symbolic argument before division.
    #[test]
    fn rational_reflections_compose_with_quarter_turns() {
        let angle = raw(Approximation::Sqrt(number(2)));
        let quarter = add(
            function(false, add(angle.clone(), Computable::pi().shift_right(1))),
            negate(function(true, angle)),
        );
        for r in [Rational::fraction(1, 3).unwrap(), Rational::from(8)] {
            let sine = add(
                Computable::sin_rational(-&r),
                Computable::sin_rational(r.clone()),
            );
            let cosine = add(
                Computable::cos_rational(r.clone()),
                negate(Computable::cos_rational(-&r)),
            );
            let residual = add(add(quarter.clone(), sine), cosine);
            let value = multiply(
                add(number(7), residual),
                raw(Approximation::Inverse(number(3))),
            );
            assert_eq!(
                value.bounded_trig_congruence_rational(),
                Some(Rational::fraction(7, 3).unwrap())
            );
            assert!(value.cached().is_none());
        }
    }

    /// A near reflection, a function mismatch, a wrong sign, an oversized
    /// angle or an unproved inverse cannot publish a zero certificate.
    #[test]
    fn rational_reflections_require_exact_matching_leaves() {
        let r = Rational::fraction(1, 3).unwrap();
        let gap = Rational::fraction(1, 1_000_000_000_000_u64).unwrap();
        let huge = Rational::from_bigint(BigInt::one() << 4096_usize);
        let sine = Computable::sin_rational(r.clone());
        let reflected = Computable::sin_rational(-&r);
        for value in [
            add(sine.clone(), Computable::sin_rational(&gap - &r)),
            add(sine.clone(), Computable::cos_rational(-&r)),
            add(sine.clone(), negate(reflected.clone())),
            add(
                Computable::sin_rational(-&huge),
                Computable::sin_rational(huge),
            ),
            multiply(add(sine, reflected), raw(Approximation::Inverse(number(0)))),
        ] {
            assert_eq!(value.bounded_trig_congruence_rational(), None);
            assert!(matches!(
                value.internal.facts.exact_sign(),
                ExactSignCache::Invalid
            ));
        }
    }

    /// Refuse a spent query and a stopped attempt without poisoning a
    /// later retry. Only the completed projection may publish a sign.
    #[test]
    fn rational_reflections_share_work_and_allow_retry() {
        let r = Rational::fraction(5, 7).unwrap();
        let mut value = add(Computable::sin_rational(-&r), Computable::sin_rational(r));
        let mut recognition = RingRecognition::new(&value);
        recognition.trig_arguments = Some(Vec::new());
        let quotient = recognition
            .expand_quotient(&value, RingRecognition::MAX_DEPTH)
            .unwrap();
        recognition.operations_left = 1;
        assert_eq!(recognition.project_quarter_turns(quotient), None);
        let signal = Arc::new(AtomicBool::new(true));
        value.abort(signal.clone());
        assert_eq!(value.bounded_trig_congruence_rational(), None);
        assert!(matches!(
            value.internal.facts.exact_sign(),
            ExactSignCache::Invalid
        ));
        signal.store(false, std::sync::atomic::Ordering::Relaxed);
        assert_eq!(
            value.bounded_trig_congruence_rational(),
            Some(Rational::zero())
        );
        assert!(matches!(
            value.internal.facts.exact_sign(),
            ExactSignCache::Valid(Sign::NoSign)
        ));
    }

    /// Opposite angles at the coefficient limit must cancel even though
    /// subtracting them first would overflow the admitted bit length.
    #[test]
    fn rational_reflections_do_not_double_the_boundary_coefficient() {
        let angle = Rational::from_bigint(BigInt::one() << 4094_usize);
        assert!(RingRecognition::coefficient_fits(&angle));
        assert!(!RingRecognition::coefficient_fits(&(&angle + &angle)));
        let value = add(
            Computable::sin_rational(-&angle),
            Computable::sin_rational(angle),
        );
        assert_eq!(
            value.bounded_trig_congruence_rational(),
            Some(Rational::zero())
        );
        assert!(value.cached().is_none());
    }

    /// Interleaved opposite pairs exercise the remaining work at the end
    /// of expansion. Every angle lies strictly between −1 and 1 radians.
    #[test]
    fn mixed_reflections_fit_the_original_work_and_atom_limits() {
        let root = raw(Approximation::Constant(SharedConstant::Sqrt2));
        for n in [14, 15, 16] {
            for symbolic in 0..=n {
                let mut value = number(7);
                for i in 1..=n {
                    for sign in [1, -1] {
                        let r = Rational::fraction(i * sign, 64).unwrap();
                        let coordinate = if i <= symbolic {
                            function(false, multiply(root.clone(), raw(Approximation::Ratio(r))))
                        } else {
                            Computable::sin_rational(r)
                        };
                        value = add(value, coordinate);
                    }
                }
                assert_eq!(
                    value.bounded_trig_congruence_rational(),
                    Some(Rational::from(7)),
                    "{symbolic} of {n}"
                );
                assert!(value.cached().is_none());
            }
        }
    }

    /// For q just below 1/4, q√2 fits the small-angle kernel. The
    /// stored coefficient fits exactly but the difference q − (−q)
    /// needs one more bit. The reflection identity needs no difference.
    #[test]
    fn symbolic_reflection_at_the_coefficient_limit() {
        let q = Rational::from_bigint_fraction(
            BigInt::one() << 2046_usize,
            (BigUint::one() << 2048_usize) + 1_u32,
        )
        .unwrap();
        assert!(RingRecognition::coefficient_fits(&q));
        assert!(!RingRecognition::coefficient_fits(&(&q + &q)));
        let root = raw(Approximation::Constant(SharedConstant::Sqrt2));
        let coordinate =
            |cosine, r| function(cosine, multiply(root.clone(), raw(Approximation::Ratio(r))));
        for cosine in [false, true] {
            let a = coordinate(cosine, q.clone());
            let b = coordinate(cosine, -&q);
            let value = add(a, if cosine { negate(b) } else { b });
            assert_eq!(
                value.bounded_trig_congruence_rational(),
                Some(Rational::zero())
            );
            assert!(value.cached().is_none());
        }
    }

    /// At capacity, a nearby angle or the other coordinate cannot use
    /// the last ID. A stopped or underfunded search leaves the table
    /// intact. A fresh request can prove the exact reflection.
    #[test]
    fn full_trig_table_requires_a_proved_signed_coordinate() {
        let n = RingRecognition::MAX_ATOMS;
        assert_eq!(n, 32);
        let angles: Vec<_> = (1..=n)
            .map(|i| Computable::sin_rational(Rational::fraction(i as i64, 128).unwrap()))
            .collect();
        let last = Rational::fraction(-1, 4).unwrap();
        let near =
            Computable::sin_rational(&last + Rational::fraction(1, 1_000_000_000_000_u64).unwrap());
        let other = Computable::cos_rational(last.clone());
        let mut reflected = Computable::sin_rational(last);
        let signal = Arc::new(AtomicBool::new(false));
        reflected.abort(signal.clone());
        let mut recognition = RingRecognition::new(&reflected);
        recognition.trig_arguments = Some(Vec::new());
        for angle in &angles {
            recognition
                .expand_quotient(angle, RingRecognition::MAX_DEPTH)
                .unwrap();
        }
        for unmatched in [&near, &other] {
            assert!(
                recognition
                    .expand_quotient(unmatched, RingRecognition::MAX_DEPTH)
                    .is_none()
            );
        }
        signal.store(true, std::sync::atomic::Ordering::Relaxed);
        assert!(recognition.reuse_full_trig_atom(&reflected, None).is_none());
        signal.store(false, std::sync::atomic::Ordering::Relaxed);
        recognition.operations_left = n - 1;
        assert!(recognition.reuse_full_trig_atom(&reflected, None).is_none());
        assert_eq!(recognition.operations_left, 0);
        assert!(!recognition.trig_congruence_used);
        // Supply exactly one charge per candidate for this isolated retry.
        recognition.operations_left = n;
        let result = recognition.reuse_full_trig_atom(&reflected, None).unwrap();
        assert_eq!(
            result.terms,
            vec![(vec![(n - 1) as u8], Rational::from(-1))]
        );
        assert_eq!(recognition.operations_left, 0);
        assert!(recognition.trig_congruence_used);
        assert_eq!(recognition.atoms.len(), n);
    }
}
