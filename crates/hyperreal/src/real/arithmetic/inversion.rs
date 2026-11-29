/// Exact construction choice for cosine of a rational multiple of pi.
///
/// Both cases preserve the value: a tabulated Real or a signed sine on the canonical
/// positive interval. This private carrier selects a constructor without an additional
/// sign/refinement query; it adds no source-angle record, proof receipt or independent
/// evaluation cache.
enum CosPiRationalReduction {
    /// Return the already constructed integer, rational or radical table value.
    Exact(
        /// Exact cosine result, including its scalar representation and shared evidence.
        Real,
    ),
    /// Construct the retained cosine value as a signed sin(pi*reduced) basis. The reducer
    /// has removed integer/half-turn and table cases before choosing this variant.
    SinPi {
        /// Whether to negate the positive sine basis after cosine parity/reflection
        /// reduction.
        negate: bool,
        /// Canonical rational sine argument strictly between zero and one half. The
        /// producing reducer excludes its table entries, including the rational sine case
        /// one sixth.
        reduced: Rational,
    },
}

/// Preserve scalar structure across reciprocal construction and exact trigonometric
/// reduction. Internal sign helpers keep unresolved decisions separate from zero; the
/// assuming-nonzero hook delegates proof ownership to its caller. These methods add no
/// total resource policy.
impl Real {
    /// Return a sufficient inequality witness from exposed rational values or distinct
    /// known signs.
    ///
    /// When both borrowed exact-rational views exist, compare them directly. Otherwise
    /// read left then right structural facts and return true only for two different known
    /// signs. False does not prove equality: same-sign symbolic values such as pi and e
    /// are not distinguished here. No bounded refinement is requested explicitly and no
    /// certificate is returned; the queries retain their normal cache/fact behavior.
    pub fn definitely_not_equal(&self, other: &Self) -> bool {
        if let (Some(left), Some(right)) = (self.exact_rational_ref(), other.exact_rational_ref()) {
            return left != right;
        }

        let left_sign = self.structural_facts().sign;
        let right_sign = other.structural_facts().sign;
        if let (Some(left), Some(right)) = (left_sign, right_sign) {
            return left != right;
        }

        false
    }

    /// Project available sign information to num::Sign, conflating unknown with zero.
    ///
    /// For an admitted nonopaque Class, its basis is positive and the rational scale
    /// supplies the sign. For Irrational, query the unscaled computable basis to floor
    /// -2000, map an unresolved result to NoSign, then combine with the scale's sign.
    /// This can refine shared state even when the outer scale is zero. NoSign therefore
    /// is not a zero certificate.
    ///
    /// Use certificate-bearing APIs for domain, equality, endpoint and quadrant
    /// decisions. The hard-coded floor is neither a total-work nor memory bound; this
    /// convenience projection carries no uncertainty reason, resource receipt or proof
    /// route.
    ///
    /// Use [`Real::certified_sign_until`] to distinguish a proved zero from an
    /// unresolved query. Keep the certificate when another operation consumes the sign.
    ///
    /// ```
    /// use hyperreal::{CertifiedRealSign, Real, RealSign};
    /// let decision = Real::zero().certified_sign_until(-2000);
    /// assert!(matches!(decision, CertifiedRealSign::Known { sign: RealSign::Zero, .. }));
    /// ```
    ///
    /// The compatibility method triggers a diagnostic in code that denies deprecated APIs.
    ///
    /// ```compile_fail
    /// #![deny(deprecated)]
    /// let _ = hyperreal::Real::zero().best_sign();
    /// ```
    #[deprecated(
        since = "0.14.0",
        note = "use certified_sign_until and handle Unknown explicitly; best_sign maps an unresolved sign to zero"
    )]
    pub fn best_sign(&self) -> Sign {
        if !matches!(self.class, Irrational) {
            crate::trace_dispatch!("real", "best_sign", "symbolic-or-rational");
            self.rational.sign()
        } else {
            crate::trace_dispatch!("real", "best_sign", "scaled-computable");
            let computable_sign = self
                .computable_ref()
                .sign_until(-2000)
                .map(num_sign_from_real)
                .unwrap_or(Sign::NoSign);
            match (self.rational.sign(), computable_sign) {
                (Sign::NoSign, _) => Sign::NoSign,
                (_, Sign::NoSign) => Sign::NoSign,
                (Sign::Plus, Sign::Plus) => Sign::Plus,
                (Sign::Plus, Sign::Minus) => Sign::Minus,
                (Sign::Minus, Sign::Plus) => Sign::Minus,
                (Sign::Minus, Sign::Minus) => Sign::Plus,
            }
        }
    }

    /// Obtain an internal branch sign from certified_sign_until at
    /// PARTIAL_CMP_MIN_PRECISION.
    ///
    /// Known is projected to num::Sign, discarding its proof route. Unknown maps to
    /// Exhausted, not zero; that coarse category alone does not establish a consumed
    /// total-work limit. The query may refine or reuse cached evidence, and the current
    /// requested floor is -2048.
    #[inline]
    fn operation_sign(&self) -> Result<Sign, Problem> {
        match self.certified_sign_until(Self::PARTIAL_CMP_MIN_PRECISION) {
            CertifiedRealSign::Known { sign, .. } => Ok(num_sign_from_real(sign)),
            CertifiedRealSign::Unknown { .. } => Err(Problem::Exhausted),
        }
    }

    /// Try the same certified sign query for an optional optimization, returning None if
    /// unresolved.
    ///
    /// Known includes exact zero; the Option projection discards route/precision
    /// metadata. Callers must retain a branch-independent exact construction on None. The
    /// query can refine shared state to the requested floor -2048; it is not a cheap
    /// structural-only test.
    #[inline]
    fn operation_sign_if_known(&self) -> Option<Sign> {
        self.certified_sign_until(Self::PARTIAL_CMP_MIN_PRECISION)
            .sign()
            .map(num_sign_from_real)
    }

    /// Admit a reciprocal denominator through zero knowledge, then certified sign if
    /// needed.
    ///
    /// Query zero_status first: known zero returns DivideByZero and known nonzero
    /// succeeds. Only Unknown requests certified_sign_until at the current -2048 floor. A
    /// known zero there also fails, a known nonzero sign succeeds, and unresolved sign
    /// returns UnknownZero. No undecided result is accepted as nonzero. Success returns
    /// unit rather than a reusable receipt; this helper has no separate total-work,
    /// memory or cancellation contract.
    #[inline]
    fn require_nonzero(&self) -> Result<(), Problem> {
        match self.zero_status() {
            ZeroKnowledge::Zero => return Err(Problem::DivideByZero),
            ZeroKnowledge::NonZero => return Ok(()),
            ZeroKnowledge::Unknown => {}
        }
        match self.certified_sign_until(Self::PARTIAL_CMP_MIN_PRECISION) {
            CertifiedRealSign::Known {
                sign: RealSign::Zero,
                ..
            } => Err(Problem::DivideByZero),
            CertifiedRealSign::Known { .. } => Ok(()),
            CertifiedRealSign::Unknown { .. } => Err(Problem::UnknownZero),
        }
    }

    /// Fold the full scaled value into a graph, invoke convert once, then recover useful
    /// scalar structure.
    ///
    /// The caller owns convert's mathematical domain and meaning; this helper performs no
    /// new domain validation. Try exact rational recognition first, then a retained pure
    /// quadratic surd. Reconstruct that surd only when is_small_for_square_extraction admits
    /// the radicand, avoiding recursive rediscovery through the generic sqrt path. Its
    /// expect relies on the recognizer's nonnegative-radicand invariant.
    ///
    /// Otherwise store the converted graph under the opaque Irrational tag at unit scale,
    /// with a fresh empty primitive-view cache. The graph remains authoritative and
    /// exact; the tag does not prove irrationality or nonzero status.
    /// Recognition/reconstruction can allocate or consult shared facts and has its own
    /// limits; no operation-wide bound or certainty/cancellation receipt is supplied
    /// here.
    fn make_computable<F>(self, convert: F) -> Self
    where
        F: FnOnce(Computable) -> Computable,
    {
        // Folding preserves the exact definition but may leave a more general basis.
        // Callers should exhaust useful local symbolic shortcuts before using it.
        let computable = convert(self.fold());
        if let Some(rational) = computable.exact_rational() {
            return Self::new(rational);
        }
        if let Some((scale, radicand)) = computable.exact_pure_quadratic_surd() {
            // Reconstruct only while `Real::sqrt` can take its bounded rational
            // special-form path. An oversized residual would otherwise enter
            // the generic path unchanged and rediscover this same surd forever.
            if radicand.is_small_for_square_extraction() {
                let radical = Self::new(radicand)
                    .sqrt()
                    .expect("a retained quadratic-surd radicand is nonnegative");
                return radical.scaled_by_rational(&scale);
            }
            crate::trace_dispatch!(
                "real",
                "make_computable",
                "quadratic-surd-reconstruction-budget"
            );
        }

        Self {
            rational: Rational::one(),
            class: Irrational,
            computable: Some(computable),
            primitive_approx_cache: AtomicPrimitiveApproxCache::new(PrimitiveApproxCache::Empty),
        }
    }

    /// Wrap the supplied graph unchanged as an opaque unit-scaled Real with an empty
    /// primitive cache.
    ///
    /// Unlike make_computable, do not attempt rational/surd recovery or validate domains.
    /// The name is a storage classification, not proof of irrationality, nonzero value or
    /// successful future evaluation. The caller must supply an admitted exact graph; its
    /// shared node state and attached signal remain those of the supplied handle.
    pub(super) fn irrational_from_computable(computable: Computable) -> Self {
        Self {
            rational: Rational::one(),
            class: Irrational,
            computable: Some(computable),
            primitive_approx_cache: AtomicPrimitiveApproxCache::new(PrimitiveApproxCache::Empty),
        }
    }

    /// Recognize an admitted ConstOffset of the form k*(pi+offset) for integer rational
    /// k.
    ///
    /// Require pi_power=1 and exp_power=0, then borrow the integer magnitude and return
    /// its odd parity plus exact residual k*offset. Negative k uses the same magnitude
    /// parity but retains its sign in the residual. Sine/cosine callers negate for odd k;
    /// tangent uses its pi-periodicity separately. None means this representation did not
    /// qualify, not that the value lacks such an identity. Rational multiplication may
    /// allocate.
    fn integer_pi_offset_residual(&self) -> Option<(bool, Rational)> {
        // `ConstOffset` stores values as scale * (pi + offset). When the scale
        // is an integer k, trig can use k*pi + r periodicity and evaluate only
        // the tiny rational residual r. This is the hot 1000*pi+eps scalar
        // family; falling through to generic computable reduction pays for a
        // half-pi quotient, residual tree, and cached pi wrappers.
        let ConstOffset(offset) = &self.class else {
            return None;
        };
        if offset.pi_power != 1 || offset.exp_power != *rationals::ZERO {
            return None;
        }
        // Only the parity and magnitude are needed here, so borrowing the
        // integer magnitude avoids constructing a temporary signed BigInt.
        let multiple_magnitude = self.rational.integer_magnitude()?;
        let negate_for_odd_multiple = multiple_magnitude.bit(0);
        let residual = &offset.offset
            * Rational::from_integer_magnitude(self.rational.sign(), multiple_magnitude.clone());
        Some((negate_for_odd_multiple, residual))
    }

    /// Construct sin(pi/12) or, when large is true, sin(5*pi/12) in Q(sqrt(2),sqrt(3)).
    ///
    /// Use `(sqrt(6)-sqrt(2))/4` or `(sqrt(6)+sqrt(2))/4`, respectively. Positive fixed
    /// radicands and nonzero four justify the expects. This retains exact radical
    /// relations for later operations; it does not sample or fit the angle, nor establish
    /// unrelated circle topology.
    fn sin_pi_twelfth(large: bool) -> Real {
        let sqrt_six = Self::from(6).sqrt().expect("six is positive");
        let sqrt_two = constants::sqrt_constant(2).expect("sqrt(2) is canonical");
        let sum = if large {
            sqrt_six + sqrt_two
        } else {
            sqrt_six - sqrt_two
        };
        (sum / Self::from(4)).expect("four is nonzero")
    }

    /// Construct sin(pi*q) for an exact rational q, preserving a named or radical basis.
    ///
    /// Integers give zero. Reduced denominators 2, 3, 4, 6 and 12 use fixed exact
    /// magnitudes and sine parity; the twelfth cases select the 15/75-degree radical
    /// formula. Other arguments are folded by curve into a sign and a principal rational
    /// argument and stored as a SinPi certificate with a prescaled sine graph. Both
    /// routes are exact; falling outside the table is not an approximation or a
    /// missing-result condition.
    ///
    /// Canonical rational observation and graph construction may allocate and warm shared
    /// state. This constructor exposes no total-work bound or typed failure; internal
    /// expects retain their construction-invariant obligations.
    fn sin_pi_rational(rational: Rational) -> Real {
        if rational.is_integer() {
            return Self::zero();
        }
        let mut exact: Option<Real> = None;
        let denominator = rational.denominator();
        // Small rational multiples of pi have compact exact forms. Keep these symbolic so
        // later algebra and predicate queries avoid generic trig evaluation.
        if denominator == unsigned::TWO.deref() {
            exact = Some(Self::one());
        }
        if denominator == unsigned::THREE.deref() {
            exact = Some(constants::sqrt_three_over_two());
        }
        if denominator == unsigned::FOUR.deref() {
            exact = Some(constants::sqrt_two_over_two());
        }
        if denominator == unsigned::SIX.deref() {
            exact = Some(constants::half());
        }
        if denominator == &BigUint::from(12_u8) {
            // sin(k pi / 12) for k coprime to 12: the 15 and 75 degree values.
            let turn = if rational.sign() == Sign::Minus {
                rational.clone().neg()
            } else {
                rational.clone()
            }
            .fract();
            let twelfths = &turn * &Rational::new(12);
            exact = Some(Self::sin_pi_twelfth(
                twelfths == Rational::new(5) || twelfths == Rational::new(7),
            ));
        }
        if let Some(real) = exact {
            return if sin_pi_neg(rational) {
                real.neg()
            } else {
                real
            };
        }

        let (negate, reduced) = curve(rational);
        // For non-tabulated rational multiples, reduce to the principal curve and store a
        // SinPi certificate rather than collapsing to an opaque computable.
        let argument =
            Computable::multiply(Computable::pi(), Computable::rational(reduced.clone()));
        let computable = Computable::prescaled_sin(argument);
        if negate {
            Self {
                rational: Rational::new(-1),
                class: SinPi(reduced),
                computable: Some(computable),
                primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                    PrimitiveApproxCache::Empty,
                ),
            }
        } else {
            Self {
                rational: Rational::one(),
                class: SinPi(reduced),
                computable: Some(computable),
                primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                    PrimitiveApproxCache::Empty,
                ),
            }
        }
    }

    /// Select an exact cosine table value or a canonical sine definition for rational q.
    ///
    /// Integer parity gives +/-1. A positive q below one half uses its complementary
    /// angle directly, after checking the 3/4/6/12 denominator table. Otherwise use
    /// cosine's evenness, integer-turn parity and reflection above one half before table
    /// lookup; half turns produce zero. For a remaining case return the sign and
    /// `1/2-reduced_cosine_turn`, strictly between zero and one half, for
    /// sin_pi_from_canonical_reduction.
    ///
    /// This performs exact rational reduction, not approximate angle evaluation or a sign
    /// query on a computed cosine. The returned definition is not a separately serialized
    /// proof object; rational normalization/construction retains its own allocation
    /// costs.
    fn reduce_cos_pi_rational(rational: Rational) -> CosPiRationalReduction {
        if rational.is_integer() {
            let odd = rational
                .integer_magnitude()
                .expect("integer rational has integer magnitude")
                .bit(0);
            return CosPiRationalReduction::Exact(if odd { -Self::one() } else { Self::one() });
        }

        if rational.sign() == Sign::Plus && rational < *rationals::HALF {
            let denominator = rational.denominator();
            if denominator == unsigned::THREE.deref() {
                return CosPiRationalReduction::Exact(constants::half());
            }
            if denominator == unsigned::FOUR.deref() {
                return CosPiRationalReduction::Exact(constants::sqrt_two_over_two());
            }
            if denominator == unsigned::SIX.deref() {
                return CosPiRationalReduction::Exact(constants::sqrt_three_over_two());
            }
            if denominator == &BigUint::from(12_u8) {
                // cos(pi/12) = sin(5 pi/12); cos(5 pi/12) = sin(pi/12).
                return CosPiRationalReduction::Exact(Self::sin_pi_twelfth(
                    rational == Rational::fraction(1, 12).expect("twelve is nonzero"),
                ));
            }
            // This already is the principal positive cosine curve. Construct
            // its complementary SinPi certificate directly instead of first
            // adding one half and then reducing that sum back below one half.
            return CosPiRationalReduction::SinPi {
                negate: false,
                reduced: rationals::HALF.clone() - rational,
            };
        }

        // Cosine is even, then each whole pi turn flips its sign. Folding a
        // fractional turn above one half back onto the principal curve flips
        // it once more: cos(pi * (n + f)) = (-1)^n cos(pi * f).
        let magnitude = if rational.sign() == Sign::Minus {
            rational.neg()
        } else {
            rational
        };
        let mut negate = magnitude.shifted_big_integer(0).bit(0);
        let mut reduced = magnitude.fract();
        if reduced > *rationals::HALF {
            reduced = Rational::one() - reduced;
            negate = !negate;
        }

        let denominator = reduced.denominator();
        let exact = if reduced.is_zero() {
            Some(Self::one())
        } else if denominator == unsigned::TWO.deref() {
            Some(Self::zero())
        } else if denominator == unsigned::THREE.deref() {
            Some(constants::half())
        } else if denominator == unsigned::FOUR.deref() {
            Some(constants::sqrt_two_over_two())
        } else if denominator == unsigned::SIX.deref() {
            Some(constants::sqrt_three_over_two())
        } else if denominator == &BigUint::from(12_u8) {
            Some(Self::sin_pi_twelfth(
                reduced == Rational::fraction(1, 12).expect("twelve is nonzero"),
            ))
        } else {
            None
        };

        if let Some(exact) = exact {
            return CosPiRationalReduction::Exact(if negate { exact.neg() } else { exact });
        }

        CosPiRationalReduction::SinPi {
            negate,
            reduced: rationals::HALF.clone() - reduced,
        }
    }

    /// Build the signed SinPi basis already selected by the cosine reducer.
    ///
    /// The caller must supply its canonical nontabulated rational turn strictly between
    /// zero and one half. A debug assertion checks only the interval, not every
    /// class/table invariant, and is absent in release builds. Store the prescaled sine
    /// graph and signed unit rational scale with an empty primitive cache; do not repeat
    /// reduction, table lookup or prove the relationship to an original cosine argument.
    #[inline(always)]
    fn sin_pi_from_canonical_reduction(negate: bool, reduced: Rational) -> Real {
        debug_assert!(reduced.sign() == Sign::Plus && reduced < *rationals::HALF);
        let argument =
            Computable::multiply(Computable::pi(), Computable::rational(reduced.clone()));
        Self {
            rational: if negate {
                Rational::new(-1)
            } else {
                Rational::one()
            },
            class: SinPi(reduced),
            computable: Some(Computable::prescaled_sin(argument)),
            primitive_approx_cache: AtomicPrimitiveApproxCache::new(PrimitiveApproxCache::Empty),
        }
    }

    /// Consume this value and construct its reciprocal after admitting nonzero status.
    ///
    /// Known zero returns DivideByZero; an unresolved nonzero proof can return
    /// UnknownZero, so an error does not establish mathematical impossibility. Nonzero
    /// rational scales on the One, Pi, PiInv, Sqrt and ConstProductSqrt branches reuse
    /// admitted positive-basis invariants before require_nonzero. Other paths perform
    /// that check before construction.
    ///
    /// Preserve rational reciprocals, pi/exp powers and factored radicals where
    /// recognized. For `a*pi^n*exp(q)*sqrt(r)`, rationalization retains
    /// `pi^-n*exp(-q)*sqrt(r)/(a*r)`. Remaining values keep an exact reciprocal
    /// computable basis with inverted rational scale; they are not fitted or rounded.
    /// Result branches start with empty primitive-view caches, while retained/shared
    /// computable facts may be reused. This method returns no external policy/certainty
    /// receipt or total resource cap.
    ///
    /// Negate a compact signed pi exponent only when the result fits. The reciprocal
    /// of an admitted exponent -32768 uses the exact computable fallback, with the
    /// original rational scale inverted. Losing the compact class does not change the
    /// represented value or authorize an approximation; later exact recognition can
    /// still consume the retained expression.
    ///
    /// Example
    /// ```
    /// use hyperreal::{Rational,Real};
    /// let five = Real::new(Rational::new(5));
    /// let a_fifth = Real::new(Rational::fraction(1, 5).unwrap());
    /// assert_eq!(five.inverse(), Ok(a_fifth));
    /// ```
    pub fn inverse(self) -> Result<Self, Problem> {
        if self.rational.sign() != Sign::NoSign {
            match &self.class {
                One => {
                    crate::trace_dispatch!("real", "inverse", "prechecked-one");
                    return Ok(Self {
                        rational: self.rational.inverse()?,
                        class: One,
                        computable: None,
                        primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                            PrimitiveApproxCache::Empty,
                        ),
                    });
                }
                Pi => {
                    crate::trace_dispatch!("real", "inverse", "prechecked-pi");
                    return Ok(Self {
                        rational: self.rational.clone().inverse()?,
                        class: PiInv,
                        computable: Some(Computable::pi_inverse_constant()),
                        primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                            PrimitiveApproxCache::Empty,
                        ),
                    });
                }
                PiInv => {
                    crate::trace_dispatch!("real", "inverse", "prechecked-pi-inverse");
                    return Ok(Self {
                        rational: self.rational.clone().inverse()?,
                        class: Pi,
                        computable: Some(Computable::pi()),
                        primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                            PrimitiveApproxCache::Empty,
                        ),
                    });
                }
                Sqrt(sqrt) => {
                    crate::trace_dispatch!("real", "inverse", "prechecked-sqrt-rational-radical");
                    let rational = if self.rational.is_one() {
                        sqrt.clone().inverse()?
                    } else {
                        (self.rational * sqrt).inverse()?
                    };
                    return Ok(Self {
                        rational,
                        class: self.class,
                        computable: self.computable,
                        primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                            PrimitiveApproxCache::Empty,
                        ),
                    });
                }
                ConstProductSqrt(product) if product.pi_power != i16::MIN => {
                    crate::trace_dispatch!("real", "inverse", "prechecked-const-product-sqrt");
                    let radicand = product.radicand.clone();
                    let rational = if self.rational.is_one() {
                        radicand.clone().inverse()?
                    } else {
                        (self.rational * radicand.clone()).inverse()?
                    };
                    let (class, computable) = Class::make_const_product_sqrt(
                        -product.pi_power,
                        product.exp_power.clone().neg(),
                        radicand,
                    );
                    return Ok(Self {
                        rational,
                        class,
                        computable: Some(computable),
                        primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                            PrimitiveApproxCache::Empty,
                        ),
                    });
                }
                _ => {}
            }
        }
        self.require_nonzero()?;
        match &self.class {
            One => {
                // Rational reciprocals remain exact.
                crate::trace_dispatch!("real", "inverse", "one");
                return Ok(Self {
                    rational: self.rational.inverse()?,
                    class: One,
                    computable: None,
                    primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                        PrimitiveApproxCache::Empty,
                    ),
                });
            }
            Sqrt(sqrt) => {
                if let Some(sqrt) = sqrt.integer_magnitude() {
                    crate::trace_dispatch!("real", "inverse", "sqrt-rational-radical");
                    // Rationalize 1/(a*sqrt(n)) when n is integral, keeping a sqrt form
                    // instead of an opaque inverse node.
                    // Radicands are non-negative, so the borrowed BigUint is
                    // the exact type needed for the rational multiplier.
                    let rational = if self.rational.is_one() {
                        // Unit-scaled radicals are the hot path from sqrt table
                        // reductions. Avoid multiplying by one and then
                        // canonicalizing before inversion.
                        Rational::from_unsigned_integer(sqrt.clone()).inverse()?
                    } else {
                        (self.rational * Rational::from_unsigned_integer(sqrt.clone())).inverse()?
                    };
                    return Ok(Self {
                        rational,
                        class: self.class,
                        computable: self.computable,
                        primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                            PrimitiveApproxCache::Empty,
                        ),
                    });
                }
            }
            Pi => {
                // Consume the existing pi computable and only swap the lightweight class.
                // Rebuilding through `make_const_product` is measurably slower for `1/pi`.
                crate::trace_dispatch!("real", "inverse", "pi");
                return Ok(Self {
                    rational: self.rational.clone().inverse()?,
                    class: PiInv,
                    computable: Some(Computable::pi_inverse_constant()),
                    primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                        PrimitiveApproxCache::Empty,
                    ),
                });
            }
            PiInv => {
                // Reciprocal-pi is its own class; inverting it restores the
                // canonical cached pi class without generic const-product setup.
                crate::trace_dispatch!("real", "inverse", "pi-inverse");
                return Ok(Self {
                    rational: self.rational.clone().inverse()?,
                    class: Pi,
                    computable: Some(Computable::pi()),
                    primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                        PrimitiveApproxCache::Empty,
                    ),
                });
            }
            Exp(exp) => {
                // e^x inverts to e^-x symbolically.
                let exp = Neg::neg(exp.clone());
                crate::trace_dispatch!("real", "inverse", "exp");
                return Ok(Self {
                    rational: self.rational.clone().inverse()?,
                    class: Exp(exp.clone()),
                    computable: Some(Computable::exp_rational(exp)),
                    primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                        PrimitiveApproxCache::Empty,
                    ),
                });
            }
            PiExp(exp) => {
                // pi*e^x inverts to e^-x/pi, preserving the one-pi-factor class
                // used by division/multiplication fast arms.
                crate::trace_dispatch!("real", "inverse", "pi-exp");
                return Ok(Self {
                    rational: self.rational.clone().inverse()?,
                    class: PiInvExp(exp.clone().neg()),
                    computable: Some(self.computable_clone().inverse()),
                    primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                        PrimitiveApproxCache::Empty,
                    ),
                });
            }
            PiInvExp(exp) => {
                // The reciprocal of e^x/pi is pi*e^-x.
                crate::trace_dispatch!("real", "inverse", "pi-inv-exp");
                return Ok(Self {
                    rational: self.rational.clone().inverse()?,
                    class: PiExp(exp.clone().neg()),
                    computable: Some(self.computable_clone().inverse()),
                    primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                        PrimitiveApproxCache::Empty,
                    ),
                });
            }
            _ => (),
        }
        if let Some((pi_power, exp_power, radicand)) = self.class.const_product_sqrt_parts()
            && let Some(pi_power) = pi_power.checked_neg()
        {
            // Rationalize factored sqrt products as
            // 1 / (a*pi^n*e^q*sqrt(r)) = pi^-n*e^-q*sqrt(r) / (a*r).
            // Keeping the sqrt attached to the constant product lets later
            // multiplication cancel it without creating an opaque inverse node.
            crate::trace_dispatch!("real", "inverse", "const-product-sqrt");
            let rational = if self.rational.is_one() {
                // Most factored pi/e/sqrt products are unit-scaled. Skipping the
                // `1 * radicand` rational construction avoids one gcd while
                // preserving the exact rationalization identity above.
                radicand.clone().inverse()?
            } else {
                (self.rational * radicand.clone()).inverse()?
            };
            let (class, computable) =
                Class::make_const_product_sqrt(pi_power, exp_power.neg(), radicand);
            return Ok(Self {
                rational,
                class,
                computable: Some(computable),
                primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                    PrimitiveApproxCache::Empty,
                ),
            });
        }
        if let Some((pi_power, exp_power)) = self.class.const_product_parts()
            && let Some(pi_power) = pi_power.checked_neg()
        {
            // Keep reciprocal constant products symbolic as pi^-n * e^-q. This matters
            // for scalar and matrix division by pi-heavy constants because the product
            // can later collapse back to `One`, `Exp`, `Pi`, or `PiExp`.
            crate::trace_dispatch!("real", "inverse", "const-product");
            let (class, computable) = Class::make_const_product(pi_power, exp_power.neg());
            return Ok(Self {
                rational: self.rational.inverse()?,
                class,
                computable: Some(computable),
                primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                    PrimitiveApproxCache::Empty,
                ),
            });
        }
        crate::trace_dispatch!("real", "inverse", "generic");
        Ok(Self {
            rational: self.rational.clone().inverse()?,
            class: Irrational,
            computable: Some(Computable::inverse(self.computable_clone())),
            primitive_approx_cache: AtomicPrimitiveApproxCache::new(PrimitiveApproxCache::Empty),
        })
    }

    /// Construct a reciprocal without consuming this handle, preserving the same admitted
    /// value as inverse.
    ///
    /// Reuse positive named-basis/nonzero-scale branches before require_nonzero, and
    /// retain rational, pi, exponential and radical structure where available. Otherwise
    /// build an exact reciprocal graph. DivideByZero denotes rejected zero and
    /// UnknownZero an unresolved nonzero obligation; internal scalar errors propagate.
    /// A reciprocal exponent outside the compact class uses the exact computable
    /// fallback, just as in inverse; no exponent is wrapped or input rejected.
    ///
    /// Cloning selected rational/computable components preserves the input handle but
    /// does not promise cache purity: shared facts/refinement can change. The result's
    /// primitive cache starts empty. Borrowing avoids consuming the source; it is not a
    /// no-allocation, constant-time or cancellation/total-work guarantee.
    pub fn inverse_ref(&self) -> Result<Self, Problem> {
        if self.rational.sign() != Sign::NoSign {
            match &self.class {
                One => {
                    crate::trace_dispatch!("real", "inverse_ref", "prechecked-one");
                    return Ok(Self {
                        rational: self.rational.clone().inverse()?,
                        class: One,
                        computable: None,
                        primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                            PrimitiveApproxCache::Empty,
                        ),
                    });
                }
                Pi => {
                    crate::trace_dispatch!("real", "inverse_ref", "prechecked-pi");
                    return Ok(Self {
                        rational: self.rational.clone().inverse()?,
                        class: PiInv,
                        computable: Some(Computable::pi_inverse_constant()),
                        primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                            PrimitiveApproxCache::Empty,
                        ),
                    });
                }
                PiInv => {
                    crate::trace_dispatch!("real", "inverse_ref", "prechecked-pi-inverse");
                    return Ok(Self {
                        rational: self.rational.clone().inverse()?,
                        class: Pi,
                        computable: Some(Computable::pi()),
                        primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                            PrimitiveApproxCache::Empty,
                        ),
                    });
                }
                Sqrt(sqrt) => {
                    crate::trace_dispatch!(
                        "real",
                        "inverse_ref",
                        "prechecked-sqrt-rational-radical"
                    );
                    let rational = if self.rational.is_one() {
                        sqrt.clone().inverse()?
                    } else {
                        (&self.rational * sqrt).inverse()?
                    };
                    return Ok(Self {
                        rational,
                        class: self.class.clone(),
                        computable: self.computable.clone(),
                        primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                            PrimitiveApproxCache::Empty,
                        ),
                    });
                }
                ConstProductSqrt(product) if product.pi_power != i16::MIN => {
                    crate::trace_dispatch!("real", "inverse_ref", "prechecked-const-product-sqrt");
                    let radicand = product.radicand.clone();
                    let rational = if self.rational.is_one() {
                        radicand.clone().inverse()?
                    } else {
                        (&self.rational * radicand.clone()).inverse()?
                    };
                    let (class, computable) = Class::make_const_product_sqrt(
                        -product.pi_power,
                        product.exp_power.clone().neg(),
                        radicand,
                    );
                    return Ok(Self {
                        rational,
                        class,
                        computable: Some(computable),
                        primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                            PrimitiveApproxCache::Empty,
                        ),
                    });
                }
                _ => {}
            }
        }
        self.require_nonzero()?;
        match &self.class {
            One => {
                // Borrowed one-inverse keeps exact rational form and no extra cache.
                crate::trace_dispatch!("real", "inverse_ref", "one");
                Ok(Self::new(self.rational.clone().inverse()?))
            }
            Sqrt(sqrt) => {
                if let Some(sqrt) = sqrt.integer_magnitude() {
                    // Same rationalization as the owned path, but clone only the
                    // rational/computable pieces needed to leave `self` intact.
                    crate::trace_dispatch!("real", "inverse_ref", "sqrt-rational-radical");
                    let rational = if self.rational.is_one() {
                        // Borrowed unit-scaled sqrt inverses are common in
                        // vector normalization and matrix scalar division. The
                        // structural one fact lets us skip a rational multiply
                        // before exact inversion.
                        Rational::from_unsigned_integer(sqrt.clone()).inverse()?
                    } else {
                        (&self.rational * Rational::from_unsigned_integer(sqrt.clone()))
                            .inverse()?
                    };
                    return Ok(Self {
                        rational,
                        class: self.class.clone(),
                        computable: self.computable.clone(),
                        primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                            PrimitiveApproxCache::Empty,
                        ),
                    });
                }
                crate::trace_dispatch!("real", "inverse_ref", "sqrt-generic");
                Ok(Self {
                    rational: self.rational.clone().inverse()?,
                    class: Irrational,
                    computable: Some(Computable::inverse(self.computable_clone())),
                    primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                        PrimitiveApproxCache::Empty,
                    ),
                })
            }
            Pi => {
                // Preserve the dedicated reciprocal-pi class for borrowed scalar
                // division; rebuilding through the generic constant product costs more.
                crate::trace_dispatch!("real", "inverse_ref", "pi");
                Ok(Self {
                    rational: self.rational.clone().inverse()?,
                    class: PiInv,
                    computable: Some(Computable::pi_inverse_constant()),
                    primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                        PrimitiveApproxCache::Empty,
                    ),
                })
            }
            PiInv => {
                crate::trace_dispatch!("real", "inverse_ref", "pi-inverse");
                Ok(Self {
                    rational: self.rational.clone().inverse()?,
                    class: Pi,
                    computable: Some(Computable::pi()),
                    primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                        PrimitiveApproxCache::Empty,
                    ),
                })
            }
            Exp(exp) => {
                // Borrowed inverse keeps e^x symbolic as e^-x, avoiding a generic
                // reciprocal node in matrix/vector scalar division.
                let exp = exp.clone().neg();
                crate::trace_dispatch!("real", "inverse_ref", "exp");
                Ok(Self {
                    rational: self.rational.clone().inverse()?,
                    class: Exp(exp.clone()),
                    computable: Some(Computable::exp_rational(exp)),
                    primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                        PrimitiveApproxCache::Empty,
                    ),
                })
            }
            PiExp(exp) => {
                crate::trace_dispatch!("real", "inverse_ref", "pi-exp");
                Ok(Self {
                    rational: self.rational.clone().inverse()?,
                    class: PiInvExp(exp.clone().neg()),
                    computable: Some(self.computable_clone().inverse()),
                    primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                        PrimitiveApproxCache::Empty,
                    ),
                })
            }
            PiInvExp(exp) => {
                crate::trace_dispatch!("real", "inverse_ref", "pi-inv-exp");
                Ok(Self {
                    rational: self.rational.clone().inverse()?,
                    class: PiExp(exp.clone().neg()),
                    computable: Some(self.computable_clone().inverse()),
                    primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                        PrimitiveApproxCache::Empty,
                    ),
                })
            }
            _ => {
                if let Some((pi_power, exp_power, radicand)) = self.class.const_product_sqrt_parts()
                    && let Some(pi_power) = pi_power.checked_neg()
                {
                    // Borrowed path mirrors owned rationalization while cloning
                    // only the reduced rational radicand and symbolic powers.
                    crate::trace_dispatch!("real", "inverse_ref", "const-product-sqrt");
                    let rational = if self.rational.is_one() {
                        // Preserve the same symbolic rationalization but avoid
                        // constructing `1 * radicand` on the hot borrowed path;
                        // this follows the exact-structure-first strategy.
                        radicand.clone().inverse()?
                    } else {
                        (&self.rational * radicand.clone()).inverse()?
                    };
                    let (class, computable) =
                        Class::make_const_product_sqrt(pi_power, exp_power.neg(), radicand);
                    return Ok(Self {
                        rational,
                        class,
                        computable: Some(computable),
                        primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                            PrimitiveApproxCache::Empty,
                        ),
                    });
                }
                if let Some((pi_power, exp_power)) = self.class.const_product_parts()
                    && let Some(pi_power) = pi_power.checked_neg()
                {
                    // Rare constant products still stay symbolic in the borrowed
                    // path so `a / (pi^n e^q)` can cancel in the following multiply.
                    crate::trace_dispatch!("real", "inverse_ref", "const-product");
                    let (class, computable) = Class::make_const_product(pi_power, exp_power.neg());
                    return Ok(Self {
                        rational: self.rational.clone().inverse()?,
                        class,
                        computable: Some(computable),
                        primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                            PrimitiveApproxCache::Empty,
                        ),
                    });
                }
                crate::trace_dispatch!("real", "inverse_ref", "generic");
                Ok(Self {
                    rational: self.rational.clone().inverse()?,
                    class: Irrational,
                    computable: Some(Computable::inverse(self.computable_clone())),
                    primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                        PrimitiveApproxCache::Empty,
                    ),
                })
            }
        }
    }

    /// Construct a reciprocal under the caller's already established nonzero decision.
    ///
    /// First reject a zero rational scale. Nonopaque classes still delegate to
    /// inverse_ref; only the Irrational branch skips require_nonzero and builds an
    /// inverse graph directly. Delegation retains inverse_ref's exact fallback for
    /// compact exponent overflow. The scale check does not detect every opaque expression whose
    /// exact value is zero. Calling this with a false nonzero assumption can therefore
    /// create a mathematically invalid lazy reciprocal; successful construction is not a
    /// validation of the assumption.
    ///
    /// The caller must bind its exact or explicitly policy-authorized decision to this
    /// value and preserve the decision's qualification. No proof token or certainty
    /// receipt enters or leaves this hook. Policy-owning clients should use
    /// hyperlimit::reciprocal_real, which performs that decision and preserves its
    /// outcome on success. Construction retains the exact graph definition and uses a
    /// fresh empty primitive cache; it adds no resource bound and does not guarantee
    /// later refinement completes.
    pub fn inverse_ref_assuming_nonzero(&self) -> Result<Self, Problem> {
        if self.has_zero_scale() {
            return Err(Problem::DivideByZero);
        }
        if !matches!(self.class, Irrational) {
            return self.inverse_ref();
        }
        crate::trace_dispatch!("real", "inverse_ref", "externally-certified-nonzero");
        Ok(Self {
            rational: self.rational.clone().inverse()?,
            class: Irrational,
            computable: Some(Computable::inverse(self.computable_clone())),
            primitive_approx_cache: AtomicPrimitiveApproxCache::new(PrimitiveApproxCache::Empty),
        })
    }
}
