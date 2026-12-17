#[cfg(test)]
/// Guarded quotient identities, domain refusals, local reuse and resource regressions.
mod ring_quotient_tests {
    use super::*;

    /// Build a raw recipe with invalid sign/bound facts, no sample and no stop signal.
    /// Bypass simplifying constructors so each fixture exercises quotient admission.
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

    /// Build 4 + sin(1/3) with no immediate sign proof.
    /// Its mathematical positivity lets tests establish a witness later by refinement.
    fn positive_denominator() -> Computable {
        raw(Approximation::Add(
            raw(Approximation::Int(BigInt::from(4))),
            raw(Approximation::PrescaledSin(Computable::rational(
                Rational::fraction(1, 3).unwrap(),
            ))),
        ))
    }

    /// Build d*(1/d)-1 without simplifying it, sharing the supplied divisor node.
    /// The expected zero is valid only after d is proved defined and nonzero.
    fn inverse_identity(denominator: &Computable) -> Computable {
        raw(Approximation::Add(
            raw(Approximation::Multiply(
                denominator.clone(),
                raw(Approximation::Inverse(denominator.clone())),
            )),
            raw(Approximation::Int(BigInt::from(-1))),
        ))
    }

    /// Require the queried node to retain neither an exact sign nor a numerical sample.
    /// This does not assert absence of unrelated bounds or facts in child nodes.
    fn assert_unproved(value: &Computable) {
        assert!(matches!(
            value.internal.facts.exact_sign(),
            ExactSignCache::Invalid
        ));
        assert!(value.cached().is_none());
    }

    #[test]
    #[cfg(feature = "serde")]
    /// Check that conditional zero can reject a reciprocal domain without certifying it.
    /// Use an undefined opaque square root, verify a false rejection predicate and an
    /// unprojectable expression, and ensure rational-only recognition rejects the leaf.
    fn domain_contradictions_never_publish_conditional_facts() {
        let atom = raw(Approximation::Sqrt(raw(Approximation::Negate(raw(
            Approximation::AtanRational(Rational::one()),
        )))));
        let value = raw(Approximation::Multiply(Computable::zero(), atom.clone()));
        // If the atom denotes a real, this product is zero. That condition
        // suffices to reject its reciprocal, but does not define the product.
        assert!(value.bounded_domain_contradiction(Rational::is_zero));
        assert!(!value.bounded_domain_contradiction(|r| r.sign() == Sign::Minus));
        assert_unproved(&value);
        assert_unproved(&atom);
        assert_eq!(value.bounded_defined_rational(), None);
        assert_unproved(&value);

        let distinct = raw(Approximation::Add(Computable::pi(), Computable::one()));
        assert!(!distinct.bounded_domain_contradiction(|_| true));
        assert_unproved(&distinct);
    }

    #[test]
    #[cfg(feature = "serde")]
    /// Exercise depth rejection, a stopped query and retry after clearing the signal.
    /// Warm an atom's sign at repeated precisions; conditional cancellation may reject
    /// the domain but must leave the queried expression's facts and sample unpublished.
    fn domain_contradiction_limits_and_abort_preserve_facts_and_recover() {
        let atom = raw(Approximation::PrescaledSin(Computable::rational(
            Rational::fraction(1, 2).unwrap(),
        )));
        let mut value = raw(Approximation::Add(
            atom.clone(),
            raw(Approximation::Negate(atom.clone())),
        ));
        let mut deep = value.clone();
        for _ in 0..RingRecognition::MAX_DEPTH {
            deep = raw(Approximation::Negate(deep));
        }
        assert!(!deep.bounded_domain_contradiction(Rational::is_zero));
        assert_unproved(&deep);
        assert_unproved(&value);
        let signal = Arc::new(AtomicBool::new(true));
        value.abort(signal.clone());
        assert!(!value.bounded_domain_contradiction(Rational::is_zero));
        assert_unproved(&value);
        signal.store(false, std::sync::atomic::Ordering::Relaxed);
        for precision in [-8, -64, -8] {
            assert_eq!(atom.sign_until(precision), Some(RealSign::Positive));
            assert!(value.bounded_domain_contradiction(Rational::is_zero));
            assert_unproved(&value);
            assert_eq!(atom.immediate_sign(), Some(RealSign::Positive));
        }
    }

    #[test]
    /// Require a valid divisor sign rather than Invalid or Unknown cache states.
    /// After refinement establishes positivity, d/d-1 projects to zero without a sample.
    fn quotient_reuse_requires_a_real_nonzero_proof_and_can_recover() {
        let denominator = positive_denominator();
        let value = inverse_identity(&denominator);
        assert_eq!(denominator.immediate_sign(), None);
        assert_eq!(value.bounded_quotient_rational(), None);
        assert_unproved(&value);
        assert_unproved(&denominator);
        denominator
            .internal
            .facts
            .replace_exact_sign(ExactSignCache::Unknown);
        assert_eq!(value.bounded_quotient_rational(), None);
        assert_unproved(&value);
        assert_eq!(denominator.sign_until(-64), Some(RealSign::Positive));
        assert_eq!(denominator.immediate_sign(), Some(RealSign::Positive));
        assert_eq!(value.bounded_quotient_rational(), Some(Rational::zero()));
        assert_eq!(value.sign_until(0), Some(RealSign::Zero));
        assert!(value.cached().is_none());
    }

    #[test]
    /// Decline literal, raw and cancelled zero divisors as well as an unproved nonzero one.
    /// No attempted d/d-1 query may acquire a sign or approximation on these failures.
    fn quotient_rejects_zero_and_unproved_denominators() {
        let a = positive_denominator();
        let cancelled = raw(Approximation::Add(a.clone(), raw(Approximation::Negate(a))));
        for denominator in [
            Computable::zero(),
            raw(Approximation::Int(BigInt::zero())),
            cancelled,
            positive_denominator(),
        ] {
            let value = inverse_identity(&denominator);
            assert_eq!(value.bounded_quotient_rational(), None);
            assert_unproved(&value);
        }
    }

    #[test]
    /// Admit a divisor that cancels formally to two without publishing its local proof.
    /// Only the completed d/d-1 query succeeds; the divisor stays unsampled and unsigned.
    fn quotient_can_prove_a_nonzero_denominator_without_refinement() {
        let a = positive_denominator();
        let denominator = raw(Approximation::Add(
            raw(Approximation::Add(
                a.clone(),
                raw(Approximation::Int(BigInt::from(2))),
            )),
            raw(Approximation::Negate(a)),
        ));
        assert_eq!(denominator.immediate_sign(), None);
        let value = inverse_identity(&denominator);
        assert_eq!(value.bounded_quotient_rational(), Some(Rational::zero()));
        // The local denominator witness was not published as a partial root
        // result. Only the completed queried expression receives a proof.
        assert_unproved(&denominator);
        assert!(value.cached().is_none());
    }

    #[test]
    /// Check small node/work/depth allowances and cancellation on a guarded identity.
    /// Failures leave the root unproved; clearing cancellation permits a fresh exact retry.
    fn quotient_limits_and_cancellation_publish_no_partial_proof() {
        let denominator = positive_denominator();
        assert_eq!(denominator.sign_until(-64), Some(RealSign::Positive));
        let mut value = inverse_identity(&denominator);
        let mut nodes = RingRecognition::new(&value);
        nodes.nodes_left = 2;
        assert!(
            nodes
                .expand_quotient(&value, RingRecognition::MAX_DEPTH)
                .is_none()
        );
        let mut work = RingRecognition::new(&value);
        work.operations_left = 1;
        assert!(
            work.expand_quotient(&value, RingRecognition::MAX_DEPTH)
                .is_none()
        );
        assert!(
            RingRecognition::new(&value)
                .expand_quotient(&value, 1)
                .is_none()
        );
        assert_unproved(&value);
        let signal = Arc::new(AtomicBool::new(true));
        value.abort(signal.clone());
        assert_eq!(value.bounded_quotient_rational(), None);
        assert_unproved(&value);
        signal.store(false, std::sync::atomic::Ordering::Relaxed);
        assert_eq!(value.bounded_quotient_rational(), Some(Rational::zero()));
        assert!(value.cached().is_none());
    }

    #[test]
    /// Decline a reciprocal's degree-sixteen power and extreme signed dyadic offsets.
    /// Both i32 extremes must stop before coefficient materialization or root publication.
    fn quotient_expansion_preserves_degree_and_coefficient_limits() {
        let denominator = positive_denominator();
        assert_eq!(denominator.sign_until(-64), Some(RealSign::Positive));
        let mut value = raw(Approximation::Inverse(denominator.clone()));
        for _ in 0..4 {
            value = raw(Approximation::Square(value));
        }
        assert_eq!(value.bounded_quotient_rational(), None);
        assert_unproved(&value);
        for shift in [i32::MIN, i32::MAX] {
            let value = raw(Approximation::Offset(inverse_identity(&denominator), shift));
            assert_eq!(value.bounded_quotient_rational(), None);
            assert_unproved(&value);
        }
    }

    #[test]
    /// Prove 128*d/d-128 using a seven-level shared sum within unchanged node limits.
    /// This exercises DAG quotient reuse without demanding a numerical root sample.
    fn shared_quotient_subexpressions_fit_the_existing_expansion_budget() {
        let denominator = positive_denominator();
        assert_eq!(denominator.sign_until(-64), Some(RealSign::Positive));
        let mut sum = denominator.clone();
        for _ in 0..7 {
            sum = raw(Approximation::Add(sum.clone(), sum));
        }
        // 128*d/d - 128 = 0, with d > 0. The balanced shared sum contains
        // only seven new nodes, but unfolding it revisits d 128 times and
        // exceeds 512 arithmetic visits. Keep the original expansion caps.
        let value = raw(Approximation::Add(
            raw(Approximation::Multiply(
                sum,
                raw(Approximation::Inverse(denominator)),
            )),
            raw(Approximation::Int(BigInt::from(-128))),
        ));
        assert_eq!(value.bounded_quotient_rational(), Some(Rational::zero()));
        assert!(value.cached().is_none());
    }

    #[test]
    /// Verify memo hits need work, positive depth and a clear signal but no node visits.
    /// Local reuse alone publishes nothing; the completed public-in-crate query may then
    /// publish the identity's exact zero sign.
    fn reused_quotient_proofs_still_charge_work_and_observe_cancellation() {
        let denominator = positive_denominator();
        assert_eq!(denominator.sign_until(-64), Some(RealSign::Positive));
        let mut value = inverse_identity(&denominator);
        let signal = Arc::new(AtomicBool::new(false));
        value.abort(signal.clone());
        let mut recognition = RingRecognition::new(&value);
        let first = recognition
            .expand_quotient(&value, RingRecognition::MAX_DEPTH)
            .unwrap();
        assert_eq!(recognition.project_quotient(&first), Some(Rational::zero()));
        recognition.nodes_left = 0;
        recognition.operations_left = 0;
        assert!(recognition.expand_quotient(&value, 1).is_none());
        recognition.operations_left = 1;
        signal.store(true, std::sync::atomic::Ordering::Relaxed);
        assert!(recognition.expand_quotient(&value, 1).is_none());
        signal.store(false, std::sync::atomic::Ordering::Relaxed);
        assert!(recognition.expand_quotient(&value, 0).is_none());
        assert!(recognition.expand_quotient(&value, 1).is_some());
        assert_eq!(recognition.operations_left, 0);
        // Local projection reuse alone does not publish any root fact.
        assert_unproved(&value);
        drop(recognition);
        assert_eq!(value.bounded_quotient_rational(), Some(Rational::zero()));
    }

    #[test]
    /// Combine a proved zero fraction with a degree-eight reciprocal in both orders.
    /// Zero absorption and addition must preserve the identity without growing unused
    /// denominators beyond the degree cap or creating numerical samples.
    fn zero_quotients_do_not_accumulate_irrelevant_denominators() {
        let denominator = positive_denominator();
        assert_eq!(denominator.sign_until(-64), Some(RealSign::Positive));
        let reciprocal = raw(Approximation::Inverse(denominator));
        let zero = raw(Approximation::Add(
            reciprocal.clone(),
            raw(Approximation::Negate(reciprocal.clone())),
        ));
        let mut eighth_power = reciprocal;
        for _ in 0..3 {
            eighth_power = raw(Approximation::Square(eighth_power));
        }
        // Each child fits degree 8. Once 1/d - 1/d is proved zero,
        // multiplying its unused denominator by d^8 serves no proof.
        for (left, right) in [
            (zero.clone(), eighth_power.clone()),
            (eighth_power.clone(), zero),
        ] {
            let product = raw(Approximation::Multiply(left.clone(), right.clone()));
            assert_eq!(product.bounded_quotient_rational(), Some(Rational::zero()));
            let difference = raw(Approximation::Add(
                raw(Approximation::Add(left, right)),
                raw(Approximation::Negate(eighth_power.clone())),
            ));
            assert_eq!(
                difference.bounded_quotient_rational(),
                Some(Rational::zero())
            );
            assert!(product.cached().is_none());
            assert!(difference.cached().is_none());
        }
    }

    #[test]
    /// Prove 1/d⁴-d⁴/d⁸=0 without forming the unused degree-twelve denominator.
    /// Warm the nonzero divisors first and require an exact result without a root sample.
    fn cancelled_cross_numerators_need_no_denominator_product() {
        let denominator = positive_denominator();
        assert_eq!(denominator.sign_until(-64), Some(RealSign::Positive));
        let fourth = raw(Approximation::Square(raw(Approximation::Square(
            denominator,
        ))));
        let eighth = raw(Approximation::Square(fourth.clone()));
        assert_eq!(fourth.sign_until(-64), Some(RealSign::Positive));
        assert_eq!(eighth.sign_until(-64), Some(RealSign::Positive));
        // 1/d^4 - d^4/d^8 = 0. The cross numerator has degree 8;
        // constructing d^12 after it cancels would exceed the same cap.
        let value = raw(Approximation::Add(
            raw(Approximation::Inverse(fourth.clone())),
            raw(Approximation::Negate(raw(Approximation::Multiply(
                fourth,
                raw(Approximation::Inverse(eighth)),
            )))),
        ));
        assert_eq!(value.bounded_quotient_rational(), Some(Rational::zero()));
        assert!(value.cached().is_none());
    }

    #[test]
    /// Require both operand domains before absorbing zero on either multiplication side.
    /// An unproved positive divisor and an actual zero divisor both prevent publication.
    fn zero_absorption_does_not_hide_unproved_or_zero_divisors() {
        for denominator in [positive_denominator(), Computable::zero()] {
            let reciprocal = raw(Approximation::Inverse(denominator));
            for (left, right) in [
                (Computable::zero(), reciprocal.clone()),
                (reciprocal, Computable::zero()),
            ] {
                let value = raw(Approximation::Multiply(left, right));
                assert_eq!(value.bounded_quotient_rational(), None);
                assert_unproved(&value);
            }
        }
    }

    #[test]
    /// Charge the root and both occurrences before allowing cross-allocation
    /// reuse. A cancelled or short attempt leaves the same graph retryable.
    fn repeated_recipe_index_charges_visits_and_observes_cancellation() {
        let mut value = raw(Approximation::Add(
            raw(Approximation::One),
            raw(Approximation::One),
        ));
        let signal = Arc::new(AtomicBool::new(true));
        value.abort(signal.clone());
        let mut attempt = RingRecognition::new(&value);
        assert!(attempt.repeated_recipes(&value).is_none());
        assert_eq!(attempt.operations_left, RingRecognition::MAX_OPERATIONS);
        signal.store(false, std::sync::atomic::Ordering::Relaxed);
        attempt.operations_left = 2;
        assert!(attempt.repeated_recipes(&value).is_none());
        assert_eq!(attempt.operations_left, 0);
        assert_unproved(&value);

        let mut retry = RingRecognition::new(&value);
        let index = retry.repeated_recipes(&value).unwrap();
        assert_eq!(retry.operations_left, RingRecognition::MAX_OPERATIONS - 3);
        assert_eq!(index.len(), 3);
        retry.recipe_representatives = Some(&index);
        retry.native_relations = true;
        assert_eq!(retry.recognize_native(&value), Some(Rational::new(2)));
        assert_eq!(retry.quotients.len(), 2);
        assert_unproved(&value);
    }

    #[test]
    /// Distinguish degree, shift, operator, operand order and exact signed
    /// payloads even when child recipes coincide. These are recipe comparisons,
    /// so unequal keys need not represent unequal real numbers.
    fn repeated_recipe_index_preserves_tags_parameters_and_order() {
        let one = || raw(Approximation::One);
        let two = || raw(Approximation::Int(2.into()));
        let ratio = |n, d| raw(Approximation::Ratio(Rational::fraction(n, d).unwrap()));
        for (left, right) in [
            (
                Approximation::NthRoot(two(), 3),
                Approximation::NthRoot(two(), 5),
            ),
            (
                Approximation::Offset(one(), 1),
                Approximation::Offset(one(), -1),
            ),
            (Approximation::Negate(one()), Approximation::Square(one())),
            (
                Approximation::Add(one(), two()),
                Approximation::Multiply(one(), two()),
            ),
            (
                Approximation::Add(one(), two()),
                Approximation::Add(two(), one()),
            ),
            (
                Approximation::Add(one(), ratio(1, 3)),
                Approximation::Add(one(), ratio(-1, 3)),
            ),
            (
                Approximation::Add(one(), ratio(1, 3)),
                Approximation::Add(one(), ratio(1, 4)),
            ),
            (
                Approximation::Add(one(), ratio(1, 3)),
                Approximation::Add(one(), ratio(2, 3)),
            ),
        ] {
            let (a, b) = (raw(left), raw(right));
            let root = raw(Approximation::Add(a.clone(), b.clone()));
            let mut attempt = RingRecognition::new(&root);
            let index = attempt.repeated_recipes(&root).unwrap();
            attempt.recipe_representatives = Some(&index);
            assert_ne!(attempt.quotient_identity(&a), attempt.quotient_identity(&b));
        }
    }

    #[test]
    /// A zero numerator cannot admit 0/(1−1) even when both occurrences
    /// of one and both zero subexpressions share projection keys.
    fn repeated_recipe_recovery_requires_a_defined_inverse() {
        let zero = || {
            raw(Approximation::Add(
                raw(Approximation::One),
                raw(Approximation::Negate(raw(Approximation::One))),
            ))
        };
        let value = raw(Approximation::Multiply(
            zero(),
            raw(Approximation::Inverse(zero())),
        ));
        let mut attempt = RingRecognition::new(&value);
        let index = attempt.repeated_recipes(&value).unwrap();
        attempt.recipe_representatives = Some(&index);
        attempt.native_relations = true;
        assert!(attempt.recognize_native(&value).is_none());
        assert_unproved(&value);
    }

    /// Sum 256 separately constructed terms at depth eight above the leaves.
    fn balanced_sum(term: impl Fn(i32) -> Computable) -> Computable {
        let mut row = (0..256).map(term).collect::<Vec<_>>();
        while row.len() > 1 {
            let (pairs, remainder) = row.as_chunks::<2>();
            assert!(remainder.is_empty());
            row = pairs
                .iter()
                .map(|[left, right]| raw(Approximation::Add(left.clone(), right.clone())))
                .collect();
        }
        row.pop().unwrap()
    }

    #[test]
    /// A 511-node sum with distinct leaves plus one negation exactly
    /// fills the recipe table. Another sum with a repeated leaf still
    /// needs its own key and must decline without a partial index.
    fn repeated_recipe_index_enforces_the_distinct_recipe_limit() {
        let full = raw(Approximation::Negate(balanced_sum(|i| {
            raw(Approximation::Int(i.into()))
        })));
        let too_many = raw(Approximation::Add(full, raw(Approximation::Int(0.into()))));
        let mut attempt = RingRecognition::new(&too_many);
        assert!(attempt.repeated_recipes(&too_many).is_none());
        assert!(attempt.operations_left > 0);
        assert_unproved(&too_many);
    }

    #[test]
    /// Force indexed native projection of 256 independently constructed
    /// π·(1/π) terms. Storage identity alone cannot complete the scan.
    fn repeated_recipe_projection_retains_the_pi_reciprocal_relation() {
        let sum = balanced_sum(|_| {
            raw(Approximation::Multiply(
                raw(Approximation::Constant(SharedConstant::Pi)),
                raw(Approximation::Constant(SharedConstant::InvPi)),
            ))
        });
        assert_eq!(
            sum.bounded_native_relation_rational(),
            Some(Rational::new(256))
        );
        assert_eq!(sum.retained_rational_reduction(), Some(Rational::new(256)));
        assert!(sum.cached().is_none());
    }
}
