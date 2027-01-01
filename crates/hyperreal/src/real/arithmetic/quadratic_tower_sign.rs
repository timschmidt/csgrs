#[cfg(test)]
/// Fine-to-coarse sign and signal retention regressions across exact tower reconstruction.
mod quadratic_tower_sign_retention_tests;

/// Exact optional adapters from scaled Real representations to retained square-root tower reducers.
impl Real {
    /// Rebuild this value from its exact quadratic-tower reduction.
    ///
    /// Values in `Q(sqrt(d))(sqrt(a + b sqrt(d)))` can accumulate a large
    /// arithmetic graph while their reduced field basis remains fixed. This
    /// returns an equal, shallow `Real`, including a rational payload when the
    /// radicals cancel. Principal-root branches and the outer rational scale
    /// are preserved; no numerical approximation is used. An already retained
    /// exact sign remains available to subsequent lower-precision queries.
    ///
    /// `None` means this reduction did not cover the expression. It
    /// does not limit the original exact value or its subsequent operations.
    /// Rational representations return a clone directly. Otherwise the payload
    /// is reduced to `even + odd*sqrt(radicand)`, each component being a quadratic
    /// `a+b*sqrt(d)`. A zero odd part skips reconstruction of its radicand.
    ///
    /// Reconstruction first proves the outer radicand's sign before the public
    /// square-root domain check. Sign transport corrects for the reconstructed
    /// payload's own rational scale before applying this value's outer scale;
    /// the final result inherits the same abort signal when present. Pure symbolic
    /// work can succeed with that flag asserted; this is not an abort receipt.
    /// Reduction/sign caches can change even though the exact source is unchanged.
    /// Field/representation restrictions and explicit-shift guards can decline;
    /// there is no total-work, coefficient-growth or allocation budget here.
    pub fn compact_quadratic_tower(&self) -> Option<Self> {
        if self.exact_rational_ref().is_some() {
            return Some(self.clone());
        }
        let [even, odd, radicand] = self.computable_ref().quadratic_tower_parts()?;
        let odd_is_zero = odd[0].is_zero() && odd[1].is_zero();
        let quadratic = |[constant, scale, square]: [Rational; 3]| -> Option<Self> {
            let constant = Self::new(constant);
            if scale.is_zero() {
                Some(constant)
            } else {
                Some(constant + Self::new(scale) * Self::new(square).sqrt().ok()?)
            }
        };
        let mut compact = quadratic(even)?;
        if !odd_is_zero {
            let radicand = quadratic(radicand)?;
            // Retain its algebraic sign before the public square-root domain
            // check, so reconstruction cannot start scalar refinement.
            radicand.quadratic_tower_sign()?;
            compact += quadratic(odd)? * radicand.sqrt().ok()?;
        }
        if matches!(compact.class, Irrational) {
            // Before applying our outer scale, the reconstructed Real equals
            // our computable payload. Its own rational scale can have either
            // sign, so transfer the proof to its payload with that correction.
            compact.computable_ref().retain_sign_of_scaled_tower_source(
                &self.computable_ref(),
                compact.rational.sign(),
            );
        }
        compact *= Self::new(self.rational.clone());
        if let Some(signal) = self.abort_signal() {
            compact.abort(signal.clone());
        }
        Some(compact)
    }

    /// Include the outer scale in a graph for branch, annihilator and polynomial queries.
    /// Prefer a canonical exact-rational leaf, then collapse a zero outer scale;
    /// otherwise reuse the basis payload and multiply only a nonunit scale.
    /// The rational shortcut creates a fresh leaf rather than preserving a signal
    /// attachment; these algebraic queries do not provide cancellation receipts.
    fn tower_computable(&self) -> Computable {
        if let Some(rational) = self.exact_rational() {
            return Computable::rational(rational);
        }
        if self.rational.sign() == Sign::NoSign {
            return Computable::zero();
        }
        let payload = self.computable_clone();
        if self.rational.is_one() {
            payload
        } else {
            payload.multiply_rational(self.rational.clone())
        }
    }

    /// Sign proved by reduction in `Q(sqrt(d))(sqrt(a + b sqrt(d)))`.
    ///
    /// Zero scale and unit-basis rationals return their exact sign immediately.
    /// Otherwise reduce the shared unscaled payload and combine its proved sign
    /// with the rational scale. Success retains the reduction and exact sign on
    /// that payload for clones and later operations; no numeric refinement is used.
    ///
    /// `None` means the current graph/field recognition, a square relation or an
    /// explicit-shift guard declined, not that the value is mathematically outside
    /// every equivalent tower presentation. Quadratic failures are not retained
    /// as permanent failed reductions. The exact value is unchanged, but caches
    /// can be populated. There is no caller-supplied total resource bound.
    pub fn quadratic_tower_sign(&self) -> Option<RealSign> {
        let scale_sign = real_sign_from_num(self.rational.sign());
        if scale_sign == RealSign::Zero || matches!(self.class, One) {
            return Some(scale_sign);
        }
        // Query the shared payload so its reduction survives this call. The
        // outer rational factor changes only the sign, not the required field.
        multiply_public_sign(
            Some(scale_sign),
            self.computable_ref().quadratic_tower_sign(),
        )
    }

    /// Sign proved by reduction in an iterated square-root tower
    /// `Q(sqrt(r_1))...(sqrt(r_k))`, where each radicand may itself contain
    /// earlier roots.
    ///
    /// This extends [`Self::quadratic_tower_sign`] to several independent or
    /// nested radicals, including retained `sin(π/8)` and `sin(3π/8)`.
    /// Sine and cosine leaves also admit recognized sums
    /// `(k π/2 + Σ mᵢ atan(qᵢ)) / 2ⁿ` with integral k and mᵢ, rational
    /// qᵢ and 0 ≤ n ≤ 10. Each arctangent is principal. The projection
    /// carries signed quarter turns through addition and halving, so a
    /// full turn before division by two reverses both coordinates.
    ///
    /// The sum must expose at least one arctangent after collection.
    /// With the least common dyadic scale cleared,
    /// the absolute arctangent weights have at most 256 bits in total.
    /// Input and composed tangents each have at most 4,096 canonical
    /// numerator plus denominator bits. The Laurent reader and the
    /// radical tower can decline earlier under their own limits.
    ///
    /// Shifts and negations on a single arctangent are checked before
    /// expanding its weight. For linear sums with a binary shift of
    /// magnitude at least 256, a separate projection collects shifted
    /// rational factors before expanding them. It preserves cancellation
    /// and reduces only whole turns of the final angle. Scan and
    /// collection each allow 64 levels and 512 visits. On exhaustion
    /// the reader can retry with sharing. The retry scan charges each
    /// node once per remaining depth. Retry collection also distinguishes
    /// incoming binary shifts and charges inspections of rational factors.
    /// Each retry has its own 512 visits. Repeated edges still contribute
    /// their full rational weights. Unsupported forms and graphs beyond
    /// these limits can still reach ordinary readers that expand large powers.
    /// Common denominators and intermediate products have no total size cap.
    /// A decline returns `None` and leaves the symbolic representation intact.
    ///
    /// As with [`Self::quadratic_tower_sign`], zero/rational cases return directly and the
    /// outer scale is handled only through its sign. The general payload path
    /// currently limits recognized nodes, generators, terms and coefficient bits;
    /// those separate guards do not constitute a complete total-work bound.
    ///
    /// Successful payload signs are retained. Unlike the quadratic path, a
    /// declined radical reduction is memoized on the shared node, so later calls
    /// on that node can return `None` without traversal. This `Option` does not
    /// distinguish unsupported syntax, invalid radicands and guard exhaustion,
    /// nor certify universal undecidability. No precision/policy argument changes
    /// these recognizer limits, and no cancellation receipt is returned.
    ///
    /// ```
    /// use hyperreal::{Real, RealSign};
    /// let angle = ((Real::from(3) / Real::from(4))?.atan()?
    ///     - (Real::pi() / Real::from(2))?) / Real::from(2);
    /// let x = Real::from(5) * angle?.sin();
    /// let residual = x + Real::from(5).sqrt()?;
    /// assert_eq!(residual.radical_tower_sign(), Some(RealSign::Zero));
    ///
    /// // Rotate (4,3)/5 by (12,5)/13. Halving this angle gives (7,4)/√65.
    /// let first = (Real::from(3) / Real::from(4))?.atan()?;
    /// let second = (Real::from(5) / Real::from(12))?.atan()?;
    /// let half = ((first + second) / Real::from(2))?;
    /// let y = Real::from(65).sqrt()? * half.sin();
    /// assert_eq!((y - Real::from(4)).radical_tower_sign(), Some(RealSign::Zero));
    /// # Ok::<(), hyperreal::Problem>(())
    /// ```
    pub fn radical_tower_sign(&self) -> Option<RealSign> {
        let scale_sign = real_sign_from_num(self.rational.sign());
        if scale_sign == RealSign::Zero || matches!(self.class, One) {
            return Some(scale_sign);
        }
        multiply_public_sign(Some(scale_sign), self.computable_ref().radical_tower_sign())
    }

    /// Recognize a retained outer-root form `s + r*sqrt(q)` and return its rational center `s`.
    ///
    /// Require rational `s` and `r`, `r > 0`, and a positive outer radicand `q`. If `q`
    /// has an inner quadratic radical, its conjugate must be negative, leaving
    /// only the selected `q` with real outer roots; a rational positive `q` also
    /// passes that guard. The two real branches are then `s +/- r*sqrt(q)`.
    ///
    /// This is a representation-sensitive recognizer, not a general shifted-root
    /// decomposition: a simple `sqrt(2)` reduced into the inner quadratic field
    /// can decline, as can a negative outer coefficient or two positive conjugate
    /// radicands. The outer Real scale participates in recognition. Consumers
    /// must combine an annihilator-zero proof with `value > s` to select the
    /// positive branch; the returned center alone does not prove equality.
    pub fn quadratic_tower_positive_rational_branch(&self) -> Option<Rational> {
        self.tower_computable()
            .quadratic_tower_positive_rational_branch()
    }

    /// Rational polynomial satisfied by a value in the quadratic tower.
    ///
    /// Coefficients run from low degree to high and include the outer scale.
    /// The reducer emits a monic linear, quadratic or quartic equation using
    /// the retained square relations. It does not promise the minimal polynomial,
    /// square-free output, irreducibility or selection among conjugate roots.
    /// `None` means this representation was not admitted by the reducer, not
    /// proof that the mathematical value has no such rational polynomial.
    pub fn quadratic_tower_annihilating_polynomial(&self) -> Option<Vec<Rational>> {
        self.tower_computable()
            .quadratic_tower_annihilating_polynomial()
    }

    /// Evaluate `coefficients[0] + coefficients[1] t + ...` at `t = ±sqrt(square)`.
    ///
    /// The root is principal when `positive_root` is true and its negative otherwise;
    /// both choices agree for square zero. A negative square returns `None`.
    /// Empty coefficients give zero for an admitted nonnegative square.
    ///
    /// Every coefficient is folded with its own rational scale before the
    /// lower-layer query. All coefficient reductions and successive root powers
    /// must fit its compatible tower arithmetic; even a coefficient multiplied
    /// by zero is still reduced. Unsupported coefficients can therefore decline
    /// at square zero. This is exact power accumulation, not sampled evaluation,
    /// and `None` leaves the caller's general algebraic cascade authoritative.
    /// The coefficient-vector allocation and symbolic arithmetic have no total
    /// caller resource budget or cancellation receipt in this interface.
    pub fn sign_polynomial_at_rational_square_root(
        coefficients: &[Self],
        square: &Rational,
        positive_root: bool,
    ) -> Option<RealSign> {
        let coefficients = coefficients
            .iter()
            .map(Self::tower_computable)
            .collect::<Vec<_>>();
        Computable::sign_polynomial_at_rational_square_root(&coefficients, square, positive_root)
    }
}

#[cfg(test)]
/// Quadratic-field composition, selected-root polynomial and optional-compaction witnesses.
mod quadratic_tower_real_tests {
    use super::*;

    #[test]
    /// Apply eight exact add/multiply/subtract/divide cycles in a nested-root field, then compact both scale signs.
    /// Prove reconstruction and repeated compaction equal the original expression by exact zero reduction.
    fn compact_towers_preserve_nested_roots_after_repeated_arithmetic() {
        let inner = Real::from(5).sqrt().unwrap();
        let outer = (Real::from(3) + &inner).sqrt().unwrap();
        let expected = Real::one() + &inner + (Real::from(2) - &inner) * &outer;
        let divisor = &outer + Real::one();
        let mut value = expected.clone();
        for _ in 0..8 {
            value = (((&value + Real::one()) * &divisor - &divisor) / &divisor).unwrap();
        }
        for scale in [
            Rational::fraction(7, 13).unwrap(),
            Rational::fraction(-7, 13).unwrap(),
        ] {
            let scaled = &value * Real::new(scale.clone());
            let compact = scaled.compact_quadratic_tower().unwrap();
            assert!(compact.exact_rational_ref().is_none());
            assert_eq!(
                (&compact - &expected * Real::new(scale)).quadratic_tower_sign(),
                Some(RealSign::Zero),
            );
            let again = compact.compact_quadratic_tower().unwrap();
            assert_eq!(
                (again - compact).quadratic_tower_sign(),
                Some(RealSign::Zero),
            );
        }
    }

    #[test]
    /// Require rational ten and zero after radical cancellation, while a third independent root and pi decline.
    /// The declined three-root value still retains its known positive sign through ordinary queries.
    fn compact_towers_promote_proven_rationals_and_leave_other_fields_available() {
        let a = Real::from(3).sqrt().unwrap();
        let b = Real::from(7).sqrt().unwrap();
        let sum = &a + &b;
        let rational = &sum * &sum - Real::from(2) * Real::from(21).sqrt().unwrap();
        let compact = rational.compact_quadratic_tower().unwrap();
        assert_eq!(compact.exact_rational_ref(), Some(&Rational::new(10)));
        let zero = rational - Real::from(10);
        assert_eq!(
            zero.compact_quadratic_tower().unwrap().exact_rational_ref(),
            Some(&Rational::zero()),
        );

        let outside = a + b + Real::from(2).sqrt().unwrap();
        assert!(outside.compact_quadratic_tower().is_none());
        assert_eq!(outside.immediate_sign(), Some(RealSign::Positive));
        assert!(Real::pi().compact_quadratic_tower().is_none());
    }

    #[test]
    /// Prove a scaled binomial square identity zero and require its preexisting clone to expose that sign.
    /// Exercise both scale signs and shifted nonzero results on the retained shared payload.
    fn scaled_tower_sign_retains_the_shared_payload_proof() {
        let root = Real::from(3).sqrt().unwrap() + Real::from(7).sqrt().unwrap();
        let expanded = Real::from(10) + Real::from(2) * Real::from(21).sqrt().unwrap();
        let difference = &root * &root - expanded;
        for scale in [
            Rational::fraction(7, 13).unwrap(),
            Rational::fraction(-7, 13).unwrap(),
        ] {
            let value = &difference * Real::from(scale);
            let shared = value.clone();
            assert_eq!(value.quadratic_tower_sign(), Some(RealSign::Zero));
            assert_eq!(shared.immediate_sign(), Some(RealSign::Zero));
            for delta in [Real::one(), -Real::one()] {
                let shifted = &value + &delta;
                assert_eq!(shifted.quadratic_tower_sign(), delta.immediate_sign());
            }
        }
    }

    #[test]
    /// For three radicand pairs and both operand orders, prove sum/product/factorization/inverse identities.
    /// Check signed unit perturbations and retain a three-independent-root decline as the narrower-field frontier.
    fn biquadratic_bases_share_sums_products_and_inverses() {
        for (a, b) in [(3, 7), (2, 5), (11, 13)] {
            let x = Real::from(a).sqrt().unwrap();
            let y = Real::from(b).sqrt().unwrap();
            let xy = Real::from(a * b).sqrt().unwrap();
            for (x, y) in [(&x, &y), (&y, &x)] {
                let sum = x + y;
                assert_eq!(sum.quadratic_tower_sign(), Some(RealSign::Positive));
                let mixed = Real::one() + y;
                let product = &mixed * x;
                let cancellation = &product * x - (x * x) * &mixed;
                assert_eq!(cancellation.quadratic_tower_sign(), Some(RealSign::Zero));
                let expanded = Real::from(a + b) + Real::from(2) * &xy;
                let difference = &sum * &sum - expanded;
                assert_eq!(difference.quadratic_tower_sign(), Some(RealSign::Zero));
                let full = Real::one() + x + y + &xy;
                let factored = (Real::one() + x) * (Real::one() + y);
                assert_eq!(
                    (&full - &factored).quadratic_tower_sign(),
                    Some(RealSign::Zero)
                );
                let reciprocal = (Real::one() / &full).unwrap();
                let difference = reciprocal * factored - Real::one();
                assert_eq!(difference.quadratic_tower_sign(), Some(RealSign::Zero));
                for (delta, expected) in [
                    (Real::one(), RealSign::Positive),
                    (-Real::one(), RealSign::Negative),
                ] {
                    assert_eq!((&difference + delta).quadratic_tower_sign(), Some(expected));
                }
            }
        }
        let outside = Real::from(2).sqrt().unwrap()
            + Real::from(3).sqrt().unwrap()
            + Real::from(5).sqrt().unwrap();
        assert_eq!(outside.quadratic_tower_sign(), None);
    }

    #[test]
    /// Build normals from two equivalent squared-speed expressions for three rational radicand pairs.
    /// Prove component equality, squared component and unit-norm identities, then separate signed 2^-20 perturbations.
    fn independently_normalized_chord_normals_replay_exactly() {
        let q = |n: i32, d: i32| (Real::from(n) / Real::from(d)).unwrap();
        for (a, b) in [(11, 13), (3, 7), (2, 5)] {
            let alpha = q(1, a).sqrt().unwrap();
            let beta = q(1, b).sqrt().unwrap();
            let dx = Real::one() - &alpha;
            let speed = (&dx * &dx + &beta * &beta).sqrt().unwrap();
            let reduced_square = Real::one() + q(1, a) + q(1, b) - Real::from(2) * &alpha;
            let other_speed = reduced_square.clone().sqrt().unwrap();
            let nx = (-&beta / &speed).unwrap();
            let ny = (&dx / &speed).unwrap();
            for difference in [
                &nx + (&beta / &other_speed).unwrap(),
                &nx * &nx * &reduced_square - &beta * &beta,
                &nx * &nx + &ny * &ny - Real::one(),
            ] {
                assert_eq!(difference.quadratic_tower_sign(), Some(RealSign::Zero));
                assert_eq!((-&difference).quadratic_tower_sign(), Some(RealSign::Zero));
                let epsilon = q(1, 1 << 20);
                assert_eq!(
                    (&difference + &epsilon).quadratic_tower_sign(),
                    Some(RealSign::Positive)
                );
                assert_eq!(
                    (&difference - epsilon).quadratic_tower_sign(),
                    Some(RealSign::Negative)
                );
            }
        }
    }

    #[test]
    /// Require t^2-1/2 to reduce exactly to zero at both selected square-root branches.
    fn polynomial_vanishes_at_both_square_roots_of_one_half() {
        let half = Rational::fraction(1, 2).unwrap();
        let coefficients = [Real::from(half.clone().neg()), Real::zero(), Real::one()];
        assert_eq!(
            Real::sign_polynomial_at_rational_square_root(&coefficients, &half, true),
            Some(RealSign::Zero)
        );
        assert_eq!(
            Real::sign_polynomial_at_rational_square_root(&coefficients, &half, false),
            Some(RealSign::Zero)
        );
    }

    #[test]
    /// Require the sign of t to follow the selected positive/negative root of 1/2.
    fn polynomial_linear_term_follows_the_selected_square_root() {
        let half = Rational::fraction(1, 2).unwrap();
        let coefficients = [Real::zero(), Real::one()];
        assert_eq!(
            Real::sign_polynomial_at_rational_square_root(&coefficients, &half, true),
            Some(RealSign::Positive)
        );
        assert_eq!(
            Real::sign_polynomial_at_rational_square_root(&coefficients, &half, false),
            Some(RealSign::Negative)
        );
    }

    #[test]
    /// Check the rational center and exact coefficient vectors for 2+(1/2)^(1/4) and its unshifted root.
    /// These are annihilator/branch-recognizer expectations, not claims of a generic minimal-polynomial algorithm.
    fn shifted_fourth_root_has_a_rational_annihilator() {
        let beta = Real::from(Rational::fraction(1, 2).unwrap())
            .sqrt()
            .unwrap()
            .sqrt()
            .unwrap();
        let value = Real::from(2) + &beta;
        assert_eq!(
            value.quadratic_tower_positive_rational_branch(),
            Some(Rational::new(2))
        );
        assert_eq!(
            value.quadratic_tower_annihilating_polynomial(),
            Some(vec![
                Rational::fraction(31, 2).unwrap(),
                Rational::new(-32),
                Rational::new(24),
                Rational::new(-8),
                Rational::one(),
            ])
        );
        assert_eq!(
            beta.quadratic_tower_annihilating_polynomial(),
            Some(vec![
                Rational::fraction(-1, 2).unwrap(),
                Rational::zero(),
                Rational::zero(),
                Rational::zero(),
                Rational::one(),
            ])
        );
    }

    #[test]
    /// Prove that a positive nested radicand divided by the square of its reconstructed principal root is one.
    fn scaled_nested_normal_square_cancels() {
        let alpha = Real::from(Rational::fraction(1, 2).unwrap())
            .sqrt()
            .unwrap();
        let radicand = Real::one() + Real::from(4) * &alpha;
        let norm = radicand.clone().sqrt().unwrap();
        let quotient = (&radicand / &(norm.clone() * &norm)).unwrap();
        let difference = quotient - Real::one();
        assert_eq!(difference.quadratic_tower_sign(), Some(RealSign::Zero));
    }
}

#[cfg(test)]
/// Iterated-radical identity examples and comparison with the existing sign cascade.
mod radical_tower_real_tests {
    use super::*;

    /// Construct the principal root of a positive integer fixture; invalid fixture domains panic.
    fn root(value: i64) -> Real {
        Real::from(value).sqrt().unwrap()
    }

    #[test]
    /// Check nested/sum equivalence, a radical product and reordered cancellation across independent generators.
    fn independent_radicals_cancel_exactly() {
        let sum = root(2) + root(3);
        let nested = (Real::from(5) + Real::from(2) * root(6)).sqrt().unwrap();
        assert_eq!((&sum - &nested).radical_tower_sign(), Some(RealSign::Zero));
        assert_eq!(
            (root(5) * root(7) - root(35)).radical_tower_sign(),
            Some(RealSign::Zero)
        );
        assert_eq!(
            (root(2) + root(3) + root(5) - root(2) - root(5) - root(3)).radical_tower_sign(),
            Some(RealSign::Zero)
        );
    }

    #[test]
    /// Prove sqrt(3+sqrt(5)) equals (sqrt(10)+sqrt(2))/2, then check a positive rational perturbation.
    fn nested_radicals_denest_exactly() {
        // sqrt(3 + sqrt(5)) = (sqrt(10) + sqrt(2)) / 2.
        let nested = (Real::from(3) + root(5)).sqrt().unwrap();
        let denested = ((root(10) + root(2)) / Real::from(2)).unwrap();
        assert_eq!(
            (&nested - &denested).radical_tower_sign(),
            Some(RealSign::Zero)
        );
        let shifted = &nested - &denested + (Real::from(1) / Real::from(1_000_000_i64)).unwrap();
        assert_eq!(shifted.radical_tower_sign(), Some(RealSign::Positive));
    }

    #[test]
    /// Prove distributive and rationalized forms of two scalar unit-normal offset components agree.
    /// This is a scalar identity witness, not a complete geometric offset/topology test.
    fn unit_normal_offsets_meet_exactly() {
        // A corner offset by d along two unit normals, reached by two
        // different expression orders, is one exact point.
        let d = (Real::from(1) / Real::from(4)).unwrap();
        let n1 = (Real::from(4) / root(17)).unwrap();
        let n2 = (Real::from(3) / root(10)).unwrap();
        let first = &d * &n1 + &d * &n2;
        let second = &d * (&n2 + &n1);
        assert_eq!(
            (&first - &second).radical_tower_sign(),
            Some(RealSign::Zero)
        );
        let rationalized = &d * ((Real::from(4) * root(17)) / Real::from(17)).unwrap()
            + &d * ((Real::from(3) * root(10)) / Real::from(10)).unwrap();
        assert_eq!(
            (&first - &rationalized).radical_tower_sign(),
            Some(RealSign::Zero)
        );
    }

    #[test]
    /// Compare radical recognition with the existing certified sign query on five expressions.
    /// The reference query runs first and can warm shared evidence; equality of Options
    /// does not separately assert that every result is known or supply an independent oracle.
    fn nonzero_signs_match_refinement() {
        let values = [
            root(2) + root(3) - root(10),
            root(7) - root(2) - root(3),
            (Real::from(2) + root(3)).sqrt().unwrap()
                - root(2)
                - (Real::from(1) / Real::from(5)).unwrap(),
            root(11) * root(13) - Real::from(12),
            (root(5) - Real::from(2)).sqrt().unwrap() - (Real::from(1) / Real::from(2)).unwrap(),
        ];
        for value in values {
            let refined = value.certified_sign_until(-256);
            assert_eq!(value.radical_tower_sign(), refined.sign(), "{value:?}");
        }
    }

    #[test]
    /// Reject a negative radical before constructing its square root.
    /// A bare π has no recognized tower, while an integer is a rational leaf.
    fn negative_radicands_and_non_radicals_decline() {
        assert_eq!((-root(2)).sqrt(), Err(crate::Problem::SqrtNegative));
        assert_eq!(Real::pi().radical_tower_sign(), None);
        assert_eq!(Real::from(3).radical_tower_sign(), Some(RealSign::Positive));
    }
}
