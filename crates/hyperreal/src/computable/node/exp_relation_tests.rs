#[cfg(test)]
/// Exact exponential-relation witnesses, domain guards, finite recognition limits and cache/replay preservation.
mod exp_relation_tests {
    use super::*;
    use num::BigRational;

    /// Wrap raw syntax with invalid bound/sign facts and no stop signal, bypassing constructor rewrites.
    /// This fixture constructor does not validate operand domains; invalid cases are used only to test decline.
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
    /// Build an unsimplified Add(a, Negate(b)) so the exponential-difference recognizer sees the original operands.
    fn difference(a: Computable, b: Computable) -> Computable {
        raw(Approximation::Add(a, raw(Approximation::Negate(b))))
    }
    /// Convert a num BigRational fixture to an exact Hyperreal rational without float rounding.
    /// Its canonical positive nonzero denominator justifies both unwraps.
    fn from_q(q: &BigRational) -> Computable {
        Computable::rational(
            Rational::from_bigint_fraction(q.numer().clone(), q.denom().to_biguint().unwrap())
                .unwrap(),
        )
    }
    /// Construct an independent exact rational coefficient from signed literals; fixtures require a nonzero denominator.
    fn q(n: i64, d: i64) -> BigRational {
        BigRational::new(n.into(), d.into())
    }

    #[test]
    /// Generate 512 deterministic five-operation recipes from a fixed pseudo-random seed.
    /// Track binary-log, rational and common-atom weights independently with num BigRational.
    /// Require an exact relation proof and public zero-sign results, then add 1/128 to the
    /// reference exponent and require a negative difference. This finite generator
    /// does not cover all recipes, degrees or guard boundaries.
    fn independent_rational_log_coefficients_and_unequal_controls() {
        let mut seed = 15793u64;
        for case in 0..512 {
            let mut next = || {
                seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
                seed >> 32
            };
            let atom = || Computable::rational(Rational::fraction(3, 8).unwrap()).sin();
            let mut weight = q(1, 1);
            let mut constant = q((next() % 17) as i64 - 8, 8);
            let mut binary = q(0, 1);
            let exponent = atom().add(from_q(&constant));
            let mut value = raw(Approximation::PrescaledExp(exponent));
            for _ in 0..5 {
                match next() % 4 {
                    0 => {
                        let shift = (next() % 7) as i32 - 3;
                        value = raw(Approximation::Offset(value, shift));
                        binary += q(i64::from(shift), 1);
                    }
                    1 => {
                        value = raw(Approximation::Sqrt(value));
                        weight /= q(2, 1);
                        constant /= q(2, 1);
                        binary /= q(2, 1);
                    }
                    2 => {
                        value = raw(Approximation::Square(value));
                        weight *= q(2, 1);
                        constant *= q(2, 1);
                        binary *= q(2, 1);
                    }
                    _ => {
                        value = raw(Approximation::Inverse(value));
                        weight = -weight;
                        constant = -constant;
                        binary = -binary;
                    }
                }
            }
            let rhs_argument = atom()
                .multiply(from_q(&weight))
                .add(from_q(&constant))
                .add(Computable::ln2().multiply(from_q(&binary)));
            let rhs = raw(Approximation::PrescaledExp(rhs_argument.clone()));
            let zero = difference(value.clone(), rhs);
            assert!(zero.exact_positive_exp_difference_zero(), "case={case}");
            assert_eq!(zero.sign_until(-64), Some(RealSign::Zero), "case={case}");
            let unequal = raw(Approximation::PrescaledExp(
                rhs_argument.add(from_q(&q(1, 128))),
            ));
            let negative = difference(value, unequal);
            assert!(
                !negative.exact_positive_exp_difference_zero(),
                "case={case}"
            );
            assert_eq!(
                negative.sign_until(-256),
                Some(RealSign::Negative),
                "case={case}"
            );
        }
    }

    #[test]
    /// Check sqrt(exp(sqrt(2))*exp(sqrt(3))) against exp((sqrt(2)+sqrt(3))/2).
    /// A raw sqrt(-1) comparison must decline without assigning a sign.
    fn product_roots_require_positive_exponential_leaves() {
        let x = Computable::rational(Rational::new(2)).sqrt();
        let y = Computable::rational(Rational::new(3)).sqrt();
        let left = raw(Approximation::Sqrt(raw(Approximation::Multiply(
            x.clone().exp(),
            y.clone().exp(),
        ))));
        let right = (x.clone().add(y).shift_right(1)).exp();
        assert_eq!(
            difference(left, right).sign_until(-64),
            Some(RealSign::Zero)
        );
        let bad = raw(Approximation::Sqrt(Computable::rational(Rational::new(-1))));
        assert_eq!(
            difference(bad, x.exp()).exact_positive_exp_difference_sign(),
            None
        );
    }

    #[test]
    /// Use an exponent perturbation of 2^-1024 outside the coefficient guard to exercise refinement after Unknown.
    /// Two -64 requests remain unresolved with a cached structural failure; a -1200
    /// request must certify the independently negative difference. This tests recovery
    /// through finer approximation, not a larger structural-recognizer budget.
    fn cached_failure_does_not_prevent_later_separation() {
        let x = Computable::rational(Rational::fraction(1, 3).unwrap());
        let tiny = Computable::rational(
            Rational::from_bigint_fraction(BigInt::one(), BigUint::one() << 1024usize).unwrap(),
        );
        let value = difference(x.clone().exp().sqrt(), x.shift_right(1).add(tiny).exp());
        assert_eq!(value.sign_until(-64), None);
        assert_eq!(value.internal.facts.exact_sign(), ExactSignCache::Unknown);
        assert_eq!(value.sign_until(-64), None);
        assert_eq!(value.sign_until(-1200), Some(RealSign::Negative));
    }

    #[test]
    /// Check thirty signed dyadic perturbations at five widths through 999 bits, in three subtraction arrangements.
    /// The sign follows from exponential monotonicity and the independent perturbation
    /// sign. Require coarse public decisions for two arrangements with empty numerical
    /// caches and retention of the ordinary difference certificate.
    fn nonzero_remainders_and_both_subtraction_orientations() {
        let atom = || Computable::rational(Rational::fraction(3, 8).unwrap()).sin();
        for bits in [7usize, 127, 511, 767, 999] {
            for numerator in [-7i64, -3, -1, 1, 3, 7] {
                let delta = BigRational::new(numerator.into(), BigInt::one() << bits);
                let a = raw(Approximation::Sqrt(raw(
                    Approximation::PrescaledExp(atom()),
                )));
                let b = raw(Approximation::PrescaledExp(
                    atom().shift_right(1).add(from_q(&delta)),
                ));
                let expected = if numerator < 0 {
                    Sign::Plus
                } else {
                    Sign::Minus
                };
                let expected_public = if numerator < 0 {
                    RealSign::Positive
                } else {
                    RealSign::Negative
                };
                let ordinary = difference(a.clone(), b.clone());
                let reordered = raw(Approximation::Add(
                    raw(Approximation::Negate(b.clone())),
                    a.clone(),
                ));
                let reversed = difference(b, a);
                assert_eq!(
                    ordinary.exact_positive_exp_difference_sign(),
                    Some(expected)
                );
                assert_eq!(
                    reordered.exact_positive_exp_difference_sign(),
                    Some(expected)
                );
                assert_eq!(
                    reversed.exact_positive_exp_difference_sign(),
                    Some(negate_sign(expected))
                );
                assert_eq!(ordinary.sign_until(-64), Some(expected_public));
                assert_eq!(reordered.sign_until(-64), Some(expected_public));
                assert_eq!(
                    ordinary.cached(),
                    None,
                    "structural proof must not request an approximation"
                );
                assert_eq!(reordered.cached(), None);
                assert_eq!(
                    ordinary.internal.facts.exact_sign(),
                    ExactSignCache::Valid(expected)
                );
            }
        }
    }

    #[test]
    /// Warm both operands, prove a negative difference for a 2^-767 exponent perturbation and preserve their exact cache snapshots.
    /// With serde enabled, reload the same-process JSON and require the sign again;
    /// this is not a fresh-process replay or a byte-stability assertion.
    fn nonzero_proof_preserves_numeric_caches_and_recovers_after_serde() {
        let x = Computable::rational(Rational::new(2)).sqrt();
        let a = x.clone().exp().sqrt();
        let delta = BigRational::new(BigInt::one(), BigInt::one() << 767usize);
        let b = x.shift_right(1).add(from_q(&delta)).exp();
        let _ = a.approx(-512);
        let _ = b.approx(-512);
        let before = (a.cached(), b.cached());
        let value = difference(a.clone(), b.clone());
        assert_eq!(value.sign_until(-64), Some(RealSign::Negative));
        assert_eq!((a.cached(), b.cached()), before);
        #[cfg(feature = "serde")]
        {
            let encoded = serde_json::to_string(&value).unwrap();
            let restored: Computable = serde_json::from_str(&encoded).unwrap();
            assert_eq!(restored.sign_until(-64), Some(RealSign::Negative));
        }
    }

    #[test]
    /// Warm an exponential and its retained root, then prove sqrt(exp(x)) = exp(x/2) twice.
    /// Require unchanged operand/root cache snapshots and preservation of the Sqrt tag,
    /// so this witness checks proof reuse without replacing the authored root recipe.
    fn proof_preserves_hot_operand_and_root_caches() {
        let x = Computable::rational(Rational::new(2)).sqrt();
        let operand = x.clone().exp();
        let root = operand.clone().sqrt();
        let _ = operand.approx(-768);
        let _ = root.approx(-512);
        let before = (operand.cached(), root.cached());
        let zero = difference(root.clone(), x.shift_right(1).exp());
        assert_eq!(zero.zero_status(), ZeroKnowledge::Zero);
        assert_eq!(zero.zero_status(), ZeroKnowledge::Zero);
        assert_eq!((operand.cached(), root.cached()), before);
        assert!(matches!(
            root.internal.approximation,
            Approximation::Sqrt(_)
        ));
    }

    #[test]
    /// Require an unresolved sign for an eighteen-atom sum and 140 nested roots.
    /// The identities remain mathematically true; these cases cross fixed slot/visit
    /// guards and do not assert typed exhaustion, timing bounds or exact threshold minimality.
    fn structural_limits_fail_closed() {
        let mut exponent = Computable::zero();
        for i in 1..=18 {
            let atom = Computable::rational(Rational::fraction(i, 64).unwrap()).sin();
            exponent = exponent.add(atom);
        }
        let a = raw(Approximation::Sqrt(raw(Approximation::PrescaledExp(
            exponent.clone(),
        ))));
        let b = raw(Approximation::PrescaledExp(exponent.shift_right(1)));
        assert_eq!(difference(a, b).exact_positive_exp_difference_sign(), None);
        let mut nested = raw(Approximation::PrescaledExp(Computable::one()));
        for _ in 0..140 {
            nested = raw(Approximation::Sqrt(nested));
        }
        assert_eq!(
            difference(nested.clone(), nested).exact_positive_exp_difference_sign(),
            None
        );
    }

    /// The two operands together consume 128 visits. One extra identity offset
    /// must decline, and that attempt must leave the original comparison retryable.
    #[test]
    fn exponential_relation_shares_the_visit_limit_between_operands() {
        let mut operand = raw(Approximation::PrescaledExp(Computable::one()));
        for _ in 0..62 {
            operand = raw(Approximation::Square(operand));
        }
        let exact = difference(operand.clone(), operand.clone());
        let longer = raw(Approximation::Offset(operand.clone(), 0));
        assert_eq!(
            exact.exact_positive_exp_difference_sign(),
            Some(Sign::NoSign)
        );
        assert_eq!(
            difference(operand, longer).exact_positive_exp_difference_sign(),
            None
        );
        assert_eq!(
            exact.exact_positive_exp_difference_sign(),
            Some(Sign::NoSign)
        );
    }

    /// A logarithm of pi shares the sixteen live slots with opaque sine atoms.
    /// For rational exponents, the denominator of 2⁻¹⁰²³ fits 1024 bits exactly.
    #[test]
    fn exponential_relation_checks_combined_atom_slots_and_coefficient_width() {
        let mut sum = Computable::zero();
        for i in 1..=16 {
            let atom = raw(Approximation::PrescaledSinRational(
                Rational::fraction(i, 64).unwrap(),
            ));
            sum = raw(Approximation::Add(sum, atom));
            if i >= 15 {
                let product = raw(Approximation::Multiply(
                    raw(Approximation::PrescaledExp(sum.clone())),
                    Computable::pi(),
                ));
                let difference = difference(product.clone(), product);
                assert_eq!(
                    difference.exact_positive_exp_difference_sign(),
                    (i == 15).then_some(Sign::NoSign)
                );
                assert!(difference.cached().is_none());
            }
        }
        for bits in [1023, 1024] {
            let delta = from_q(&BigRational::new(BigInt::one(), BigInt::one() << bits));
            let value = difference(raw(Approximation::PrescaledExp(delta)), Computable::one());
            assert_eq!(
                value.exact_positive_exp_difference_sign(),
                (bits == 1023).then_some(Sign::Plus)
            );
        }
    }

    /// The conservative power estimate for 3^512 is 1024 bits. One more
    /// factor exceeds that guard. A fractional weight, an invalid ln(0) or
    /// a surviving opaque term must also leave this optional proof unresolved.
    #[test]
    fn rational_log_product_checks_power_width_and_domain() {
        let ln3 = Computable::ln_constant(3).unwrap();
        for (weight, expected) in [
            (Rational::new(512), Some(Sign::Plus)),
            (Rational::new(-512), Some(Sign::Minus)),
            (Rational::new(513), None),
            (Rational::fraction(1, 2).unwrap(), None),
        ] {
            let operand = raw(Approximation::PrescaledExp(raw(Approximation::Multiply(
                Computable::rational(weight),
                ln3.clone(),
            ))));
            let query = difference(operand, Computable::one());
            assert_eq!(query.exact_positive_exp_difference_sign(), expected);
            assert!(query.cached().is_none());
        }
        for atom in [
            raw(Approximation::PrescaledLnRational(Rational::from(-1))),
            raw(Approximation::PrescaledLn(Computable::integer((-2).into()))),
            raw(Approximation::PrescaledSinRational(
                Rational::fraction(1, 5).unwrap(),
            )),
        ] {
            let query = difference(raw(Approximation::PrescaledExp(atom)), Computable::one());
            assert_eq!(query.exact_positive_exp_difference_sign(), None);
        }
    }

    #[cfg(feature = "serde")]
    #[test]
    /// Require proving a root/exponential identity to leave its JSON bytes unchanged and recover its sign after reload.
    /// Replay occurs in this process; the fixture does not establish fresh-process or
    /// general deterministic serialization coverage.
    fn serialized_graph_recovers_proof_without_serialized_facts() {
        let x = Computable::rational(Rational::new(2)).sqrt();
        let zero = difference(x.clone().exp().sqrt(), x.shift_right(1).exp());
        let before = serde_json::to_string(&zero).unwrap();
        assert_eq!(zero.sign_until(-64), Some(RealSign::Zero));
        assert_eq!(serde_json::to_string(&zero).unwrap(), before);
        let restored: Computable = serde_json::from_str(&before).unwrap();
        assert_eq!(restored.sign_until(-64), Some(RealSign::Zero));
    }

    #[test]
    /// Check four pi/exponential inverse identities, shared-versus-raw sqrt(2) products and pi < pi*e.
    /// Expected outcomes follow from positive product/root laws and e > 1. Require
    /// public sign decisions at precision zero without numeric caches on the differences.
    fn positive_constant_products_replay_inverse_and_root_identities() {
        // Each side follows independently from (pi*exp(q))^-1 and sqrt(2)^2=2.
        for numerator in [-7, -1, 1, 9] {
            let q = Rational::fraction(numerator, 8).unwrap();
            let a = Computable::pi().multiply(Computable::exp_rational(q.clone()));
            let b = Computable::pi()
                .inverse()
                .multiply(Computable::exp_rational(-q));
            let zero = difference(a.inverse(), b);
            assert_eq!(zero.sign_until(0), Some(RealSign::Zero));
            assert!(zero.cached().is_none());
        }
        let common = Computable::pi().multiply(Computable::e_constant());
        let a = common
            .clone()
            .multiply(Computable::sqrt_constant(2).unwrap());
        let b = common.multiply(raw(Approximation::Sqrt(Computable::integer(2.into()))));
        let zero = difference(a, b);
        assert_eq!(zero.sign_until(0), Some(RealSign::Zero));
        assert!(zero.cached().is_none());
        let unequal = difference(
            Computable::pi(),
            Computable::pi().multiply(Computable::e_constant()),
        );
        assert_eq!(unequal.sign_until(0), Some(RealSign::Negative));
        assert!(unequal.cached().is_none());
    }

    #[cfg(feature = "serde")]
    #[test]
    /// Reject a hidden zero-times-inverse-zero exponent and a negative-root exponent.
    /// Compare the negative-root recipe with itself to rule out identity-only admission.
    /// Also certify exp(1)=e and exp(1)>1. These are direct import-mode recognizer
    /// checks on raw graphs, not deserialization tests or complete domain admission.
    fn imported_product_proofs_check_definedness_even_with_zero_coefficients() {
        let zero = raw(Approximation::Add(
            Computable::one(),
            Computable::one().negate(),
        ));
        let undefined = raw(Approximation::Inverse(zero));
        let hidden = raw(Approximation::Multiply(Computable::zero(), undefined));
        let exponent = raw(Approximation::Add(Computable::one(), hidden));
        let invalid = raw(Approximation::PrescaledExp(exponent));
        assert_eq!(
            invalid.compare_defined_positive_products(&Computable::e_constant()),
            None
        );
        assert!(invalid.cached().is_none());

        let root = raw(Approximation::Sqrt(Computable::integer((-1).into())));
        let invalid = raw(Approximation::PrescaledExp(root));
        assert_eq!(invalid.compare_defined_positive_products(&invalid), None);
        let valid = raw(Approximation::PrescaledExp(Computable::one()));
        assert_eq!(
            valid.compare_defined_positive_products(&Computable::e_constant()),
            Some(Sign::NoSign)
        );
        assert_eq!(
            valid.compare_defined_positive_products(&Computable::one()),
            Some(Sign::Plus)
        );
    }
}
