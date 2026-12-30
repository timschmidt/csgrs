/// Scalar facts, exact prepared arithmetic and certificate-bearing queries.
///
/// Named class and caller-proved representation invariants determine which
/// shortcuts apply. Optional recognizers may decline without proving a negative;
/// prepared unchecked adapters require their documented input classification.
/// These APIs do not supply a single total resource or cancellation contract.
impl Real {
    /// Check only whether the stored rational multiplier has zero sign.
    ///
    /// For admitted values, true proves exact zero. False says nothing about an
    /// opaque basis that may itself vanish. No graph, primitive cache, refinement
    /// or cancellation state is inspected.
    #[inline]
    fn has_zero_scale(&self) -> bool {
        self.rational.sign() == Sign::NoSign
    }

    /// Prove zero only from the stored zero rational scale.
    ///
    /// False is inconclusive for opaque expressions, even when another query has
    /// proved their basis zero. This structural shortcut emits its dispatch event
    /// and performs no approximation; use `zero_status` for broader retained facts.
    #[inline]
    pub fn definitely_zero(&self) -> bool {
        crate::trace_dispatch!("real", "definitely_zero", "rational-sign");
        self.has_zero_scale()
    }

    /// Return true only when detailed identity facts recognize exact one.
    ///
    /// The present identity rule requires class One and unit rational scale. False
    /// is not a proof of inequality for a symbolic expression. Computing the full
    /// detailed snapshot can traverse structural graph facts and update caches,
    /// though it requests no new numerical approximation.
    #[inline]
    pub fn definitely_one(&self) -> bool {
        crate::trace_dispatch!("real", "definitely_one", "identity-facts");
        matches!(
            self.detailed_facts().identity.zero_or_one,
            ZeroOneStatus::One
        )
    }

    /// Returns whether retained exact structure proves this value irrational.
    ///
    /// `false` is deliberately inconclusive: opaque computables and symbolic
    /// products whose rationality is mathematically unresolved are not claimed
    /// to be rational. A nonzero rational scale preserves irrationality.
    #[inline]
    pub fn definitely_irrational(&self) -> bool {
        crate::trace_dispatch!("real", "definitely_irrational", "symbolic-class");
        self.rational.sign() != Sign::NoSign && self.class.definitely_irrational()
    }

    /// Classifies the value as exact zero or exact one when structural facts prove it.
    ///
    /// Returns `Some(false)` for zero, `Some(true)` for one, and `None` for
    /// other values and identities this query does not recognize. The full detailed
    /// snapshot is computed first and can inspect/cache structural graph facts,
    /// though it requests no new numerical refinement.
    #[inline]
    pub fn zero_or_one(&self) -> Option<bool> {
        crate::trace_dispatch!("real", "zero_or_one", "identity-facts");
        match self.detailed_facts().identity.zero_or_one {
            ZeroOneStatus::Zero => Some(false),
            ZeroOneStatus::One => Some(true),
            ZeroOneStatus::NeitherOrUnknown => None,
        }
    }

    /// Classify zero, one or minus one from the detailed identity snapshot.
    ///
    /// Zero scale certifies zero; unit-class scales certify the two units. The
    /// remaining status combines other values with unrecognized identities. This
    /// supports sparse-vector and signed-permutation dispatch without introducing
    /// a tolerance. The full detailed snapshot is evaluated first and can inspect
    /// or cache structural graph facts; no new numerical refinement is requested.
    #[inline]
    pub fn zero_one_or_minus_one(&self) -> ZeroOneMinusOneStatus {
        crate::trace_dispatch!("real", "zero_one_or_minus_one", "identity-facts");
        self.detailed_facts().identity.zero_one_or_minus_one
    }

    /// Return an owned canonical rational only for a stored unit symbolic basis.
    ///
    /// Class One exposes its rational scale, canonicalizing lazy storage as needed
    /// and cloning the result. Other classes return None even if an optional exact
    /// normalizer could prove their value rational. Canonicalization may allocate
    /// and retain reduction state; this query is not a general rationality decision.
    #[inline]
    pub fn exact_rational(&self) -> Option<Rational> {
        match self.class {
            One => Some(self.rational.canonicalized_ref().clone()),
            _ => None,
        }
    }

    /// Return the exact rational value when bounded symbolic normalization proves one.
    ///
    /// Unlike [`Real::exact_rational`], this query may inspect a retained
    /// rational/π/quadratic expression or cancel structurally identical opaque
    /// atoms in a rational polynomial or quotient. Expanding an inverse requires
    /// an exact nonzero proof for its operand, either already retained or proved
    /// by this reduction. It never approximates: `None` means only
    /// that recognition did not establish a rational value. Polynomial expansion
    /// has separate node, depth, term, degree, coefficient and work limits;
    /// these do not bound the existing structural comparisons or the entire
    /// query's heap use. A declined attempt is not retained as negative evidence.
    /// The polynomial fallback permits 512 node visits, depth 64, 32 atoms,
    /// 64 monomials, degree 8 and 4096 stored coefficient bits. Its 8192 work
    /// charges count node visits, coefficient operations, term insertion and
    /// structural comparisons; one comparison can inspect a larger opaque DAG.
    /// After that fallback declines, a cyclotomic attempt can prove the value
    /// exactly zero when every leaf is a rational, `sin(pi * r)` or
    /// `cos(pi * r)` for rational `r`, `sqrt(2)`, `sqrt(3)`, or the square root
    /// of a nonnegative rational whose square-free part divides 6. These all
    /// lie in one cyclotomic field, so multiple-angle, complementary-angle and
    /// other field relations between different arguments are decided, not
    /// only identities of opaque atoms. The proof reduces the expression modulo
    /// primes `p = 1 (mod N)` at every conjugate of `zeta_N`; a norm bound
    /// carried through the graph turns enough zero residues into a proof. Each
    /// reciprocal needs a nonzero residue of its operand. Distinct DAG nodes
    /// are visited once. Limits: 4096 distinct nodes, field order 16384 and
    /// degree 1024, a carried bound of 2^16 bits, reciprocal exponents up to
    /// 1024, and 2^25 work charges for prime selection and modular arithmetic. This attempt proves only zero. A nonzero residue proves the
    /// value nonzero and passes the query to the attempts below, which may still
    /// prove a nonzero rational value; for a zero in this domain they are not
    /// reached.
    /// Quotient recognition then gets a separate
    /// attempt with the polynomial fallback's limits. Its charges also count comparisons of
    /// denominator coefficients. Earlier successful proofs remain preferred.
    /// Within that attempt, shared nodes reuse completed projections. Each hit
    /// consumes a work charge and checks cancellation, without another node
    /// expansion. At most 512 temporary projections are retained until return;
    /// this entry limit is not a heap-byte bound. No cache survives the query.
    /// Proved zero quotients discard their unused denominators after both
    /// operands pass expansion and inverse-domain checks.
    /// If quotient arithmetic declines, exact polynomial division may reduce
    /// its already admitted operands and retry within the remaining budget.
    /// Leading-term scans, monomial division and coefficient arithmetic consume
    /// work charges. Successful expansions do not perform this factor search;
    /// recovery adds no new attempt or larger limit and never bypasses a divisor
    /// witness, node admission, child depth, or cancellation check.
    /// If expansion of an opposite product sum still fails, individually
    /// admitted polynomial factors may be matched before multiplication. A
    /// proved-zero residual certifies the sum without expanding its common
    /// product. Every operand is checked, and total product degree and all
    /// remaining recognition limits still apply.
    /// After these paths decline, a separate attempt with the same limits may
    /// reduce pairs of the built-in `sqrt(2)` and `sqrt(3)` atoms to 2 and 3.
    /// Other atoms remain opaque. Every scan and coefficient reduction consumes
    /// work; inverse-domain obligations and cancellation remain enforced.
    /// A subsequent attempt with the same limits may identify sine or
    /// cosine values whose arguments have equal admitted quotient forms. Nested
    /// argument proofs share the remaining budgets and enforce inverse domains.
    /// At the 32-atom limit, a new sine or cosine can reuse a signed
    /// coordinate for the same or opposite one-term argument. The term
    /// must have an implicit denominator of one and cannot be a lone π
    /// multiple. Rational arguments use the constant monomial. This
    /// recovery spends the remaining work and adds no new atom.
    /// When direct projection declines, an integer multiple of π/2
    /// proved for the sum or difference of two admitted arguments can identify
    /// their sine or cosine coordinates up to sign. This uses the same work
    /// allowance and requires the exact coordinate swap and quadrant signs.
    /// If projection still declines, the same quarter-turn rule can pair
    /// a small, complementary or deferred large rational kernel with another
    /// admitted angle. Complementary kernels exchange sine and cosine to use
    /// their stored rational angle. Two rational arguments can only use the zero turn.
    /// Equal magnitudes give equal cosines and the relative sign of the
    /// sines. Coefficient limits and remaining work still apply.
    /// Unresolved pairs remain distinct.
    /// The ordinary relation attempt also admits nonnegative rational square-root radicands
    /// and the built-in `pi * inv_pi = 1` relation. Radicand admission, relation
    /// scans and coefficient arithmetic share that attempt's remaining limits.
    /// Earlier successful proofs retain their original paths and budgets.
    /// This attempt may also project rational quarter-turn atan trigonometry
    /// and apply `sin(a)^2 + cos(a)^2 = 1` for certified equal arguments, and
    /// `sin(a)^2 + sin(b)^2 = 1` or `cos(a)^2 + cos(b)^2 = 1` when `a + b`
    /// is proved to be exactly `pi / 2`. The latter is the form the sine and
    /// cosine of one rational turn take, since exact `cos(pi * r)` is stored
    /// as `sin(pi * (1/2 - r))`; it covers turns beyond the cyclotomic order
    /// limit.
    /// After those attempts decline, native projection can use matching Jacobi square relations,
    /// square roots with nonnegative radicand evidence, and exact inverse
    /// exponential relations. Its degree limit is 12; the other outer limits
    /// also cover derived arithmetic parsing and substitution. Logarithm
    /// replay and exponential matching have separate bounded helper budgets.
    /// Rational relations clear the same proved-nonzero factor on both sides
    /// of a quotient. A proposed rational constant is accepted only when its
    /// complete residual has an exact zero proof. At most 32 parameter
    /// quotients may remain opaque after inverse guards in their traversed
    /// arithmetic skeleton are checked. Other native function leaves must already
    /// be defined; this optional normalizer is not a full import-domain validator.
    /// Derived atoms and parameter-basis choices live only for this query;
    /// no refinement occurs and a declined attempt supplies no negative fact.
    /// If native projection and root completion decline with no nodes left,
    /// one more native projection can recognize repeated arithmetic recipes,
    /// including copies decoded without shared storage. It indexes integers,
    /// ratios, one, named constants, sums, products, negations, binary shifts,
    /// inverses, squares and roots by exact payload and ordered children.
    /// It also applies the rational square-root and `pi * inv_pi = 1`
    /// reductions. Indexing and projection share 8192 additional work charges,
    /// including one per indexed visit. At most 512 distinct recipes are indexed.
    /// Projection retains the limits of 512 node visits, depth 64 and the
    /// other native bounds.
    /// Reuse requires a completed projection with its inverse guards intact.
    ///
    /// A completed native rational proof is retained in the existing
    /// exact-reduction cache for subsequent arithmetic; the original
    /// expression and its serialized form remain unchanged. This proof cache
    /// shares the owning node's lifetime and is distinct from the temporary
    /// per-query polynomial memoization described above.
    ///
    /// Input graphs and native atoms must already be defined. The early Laurent
    /// attempt can cancel opaque atoms without proving all original domains, so
    /// this cascade must not validate arbitrary imported expressions. It tries the
    /// stored rational first, then Laurent, ring, cyclotomic zero, quotient, shared
    /// root squares, trig congruence, ordinary relations and native relations in
    /// that order. A successful unscaled projection is multiplied by the outer
    /// rational scale. The ordinary relation attempt additionally requires its
    /// relation-use flag; the extended entry point accepts any completed projection.
    /// Successful lower-layer attempts may retain exact signs or reduction state;
    /// None is not proof of irrationality, invalid input or exhausted total resources.
    ///
    /// Rational-turn denominators requiring a field above the cyclotomic attempt's
    /// order cap decline before order reconciliation. Later recognizers still run;
    /// a final None leaves the exact value available for certified refinement.
    pub fn exact_rational_normal_form(&self) -> Option<Rational> {
        if let Some(rational) = self.exact_rational() {
            return Some(rational);
        }
        let computable = self.computable_ref();
        let rational = computable
            .bounded_laurent_rational(64)
            .or_else(|| computable.bounded_ring_rational())
            .or_else(|| computable.bounded_cyclotomic_zero())
            .or_else(|| computable.bounded_quotient_rational())
            .or_else(|| computable.bounded_root_square_rational())
            .or_else(|| computable.bounded_trig_congruence_rational())
            .or_else(|| computable.bounded_relation_rational())
            .or_else(|| computable.bounded_native_relation_rational())?;
        Some(rational * &self.rational)
    }

    /// Return the exact rational value proved by one larger relation attempt.
    ///
    /// This repeats the attempt of [`Self::exact_rational_normal_form`] that
    /// admits the built-in `sqrt(2)` and `sqrt(3)` squares, nonnegative
    /// rational square-root radicands, `pi * inv_pi = 1`, rational quarter-turn
    /// trigonometry and `sin^2 + cos^2 = 1` for equal or complementary
    /// arguments, with a degree limit of 12 instead of 8 and 32,768 work
    /// charges instead of 8,192. The other polynomial limits are unchanged:
    /// 512 node visits, depth 64, 32 atoms, 64 monomials and 4096 stored
    /// coefficient bits. A completed projection is a proof whether or not one
    /// of those relations was needed. Zeros of rotations by rational turns
    /// beyond the cyclotomic order limit, such as a rotation by 1/10000 degree
    /// about a skew axis or a compound Euler rotation, need this degree or work.
    ///
    /// If this attempt's initial expansion declines, a final recovery can
    /// prove a sum of products zero by removing common polynomial factors.
    /// It retains at most 12 factors per product, checks their domains
    /// including inverse nonzero obligations, and expands only the residual.
    /// Each expanded factor and residual keeps the degree and term limits
    /// above; an unexpanded product can have greater total degree. Recovery
    /// shares the remaining node and work budgets with the failed expansion
    /// and observes the same cancellation signal. No work is refunded.
    ///
    /// It performs no approximation, and `None` means only that recognition
    /// declined; nothing is retained as negative evidence. A completed proof is
    /// retained as the node's exact sign. A decline can cost four times the
    /// work of the ordinary attempt, so callers should try this only after
    /// [`Self::exact_rational_normal_form`], [`Self::quadratic_tower_sign`] and
    /// [`Self::radical_tower_sign`] decline, as Hyperlimit's sign
    /// cascade does.
    ///
    /// This entry point first accepts stored rationals, then runs only that larger
    /// relation attempt, scaling its answer by the outer rational multiplier. It
    /// does not itself run the cheaper cascade. Defined inputs remain a caller
    /// precondition; local counters do not bound every nested comparison, allocation
    /// or arithmetic operation.
    pub fn extended_rational_normal_form(&self) -> Option<Rational> {
        if let Some(rational) = self.exact_rational() {
            return Some(rational);
        }
        let rational = self.computable_ref().bounded_extended_relation_rational()?;
        Some(rational * &self.rational)
    }

    /// Returns `(a, b, d)` when bounded symbolic normalization proves that
    /// this value equals `a + b * sqrt(d)`, with rational coefficients and
    /// nonnegative `d`. Rational values use `b = d = 0`.
    ///
    /// This shares the scalar normal form used for exact signs and principal
    /// square roots. It performs no approximation. `None` means only that
    /// the bounded normal form did not establish a quadratic value; the
    /// original exact expression remains available unchanged.
    ///
    /// The nontrivial path projects the unscaled basis through Laurent normalization
    /// with depth allowance 64, requiring power zero, no opaque atoms and at most
    /// one radical, then scales both coefficients. A missing radical becomes zero.
    /// This is not import-domain validation or a total-work/memory bound.
    pub fn exact_quadratic_normal_form(&self) -> Option<(Rational, Rational, Rational)> {
        if let Some(rational) = self.exact_rational() {
            return Some((rational, Rational::zero(), Rational::zero()));
        }
        let (constant, scale, radicand) = self.computable_ref().exact_quadratic_surd_parts()?;
        Some((
            constant * &self.rational,
            scale * &self.rational,
            radicand.unwrap_or_else(Rational::zero),
        ))
    }

    /// Return a borrowed exact rational when that is structurally known.
    ///
    /// Higher-level dense algebra kernels use this to batch exact rational
    /// linear combinations without cloning every scalar. It deliberately
    /// exposes only the already-public exact-rational shape; symbolic and
    /// computable values still go through their normal arithmetic paths.
    ///
    /// The borrowed value may retain a lazy internally unreduced ratio. Its
    /// public numeric operations still observe the canonical exact value.
    #[inline]
    pub fn exact_rational_ref(&self) -> Option<&Rational> {
        match self.class {
            // Lazy internal coordinates are still exact `Rational` values.
            // Borrow their shared node directly so shape-only queries and
            // storage-identity caches do not force a GCD. Public Rational
            // operations canonicalize only when their numeric kernel needs it.
            One => Some(&self.rational),
            _ => None,
        }
    }

    /// Returns an exact equality fact available from known rational structure.
    ///
    /// Both `Some(true)` and `Some(false)` certify the stated equality or
    /// inequality. `None` is inconclusive: symbolic values and rational pairs
    /// requiring wider arithmetic retain their ordinary comparison paths.
    /// This query reuses shared storage, signs, common denominators, dyadic
    /// comparisons, checked word products, and disjoint binary magnitudes. It
    /// does not construct a difference or arbitrary-width cross products.
    /// Borrowed digit comparisons are not a constant-time resource bound.
    ///
    /// ```
    /// use hyperreal::Real;
    /// assert_eq!(Real::one().immediate_equality(&Real::from(2)), Some(false));
    /// assert_eq!(Real::from(3).immediate_equality(&Real::from(3)), Some(true));
    /// ```
    #[inline]
    pub fn immediate_equality(&self, other: &Self) -> Option<bool> {
        self.exact_rational_ref()?
            .immediate_equality(other.exact_rational_ref()?)
    }

    /// Return an exact sign available without walking the computable graph.
    ///
    /// Exact rationals, certified symbolic classes, and facts already retained
    /// at an opaque expression's root can decide immediately. `None` means only
    /// that a graph walk, bounded refinement, or higher exact predicate is
    /// required. This makes the query suitable for constant-work accelerators
    /// that have a complete fallback.
    #[inline]
    pub fn immediate_sign(&self) -> Option<RealSign> {
        let scale_sign = real_sign_from_num(self.rational.sign());
        if scale_sign == RealSign::Zero {
            return Some(RealSign::Zero);
        }
        if !matches!(self.class, Irrational) {
            return Some(scale_sign);
        }
        multiply_public_sign(Some(scale_sign), self.computable_ref().immediate_sign())
    }

    /// Attempt the largest-magnitude component of `(b-a) cross (c-a)` exactly.
    ///
    /// All nine inputs must have stored rational class and fit the checked native
    /// word computation, including intermediate differences and determinants. Return
    /// axis 0/1/2 and its nonzero sign; equal magnitudes prefer the lowest index.
    /// None combines non-rational representation, width failure and zero cross
    /// product, so it does not prove collinearity. No unit normal or segment/topology
    /// certificate is produced, and eligibility can depend on stored rational form.
    pub fn exact_rational_dominant_affine_cross_axis(
        a: [&Real; 3],
        b: [&Real; 3],
        c: [&Real; 3],
    ) -> Option<(usize, RealSign)> {
        let [ax, ay, az] = a;
        let [bx, by, bz] = b;
        let [cx, cy, cz] = c;
        let a = [
            ax.exact_rational_ref()?,
            ay.exact_rational_ref()?,
            az.exact_rational_ref()?,
        ];
        let b = [
            bx.exact_rational_ref()?,
            by.exact_rational_ref()?,
            bz.exact_rational_ref()?,
        ];
        let c = [
            cx.exact_rational_ref()?,
            cy.exact_rational_ref()?,
            cz.exact_rational_ref()?,
        ];
        let (axis, sign) = Rational::dominant_affine_cross_axis_words(a, b, c)?;
        Some((
            axis,
            match sign {
                Sign::Plus => RealSign::Positive,
                Sign::Minus => RealSign::Negative,
                Sign::NoSign => RealSign::Zero,
            },
        ))
    }

    /// Returns storage-level reuse evidence when this value is an exact rational.
    ///
    /// This is an advisory scheduling fact for aggregate arithmetic. It is true
    /// when the rational storage is shared or already carries retained arithmetic
    /// state, `Some(false)` for the first observation of an isolated exact
    /// rational, and `None` for a symbolic value. The first isolated observation
    /// is remembered so a repeated borrowed call can select a retained schedule.
    /// It does not inspect an approximation or affect exact decisions.
    #[inline]
    pub fn exact_rational_reuse_evidence(&self) -> Option<bool> {
        matches!(self.class, One).then(|| self.rational.has_arithmetic_reuse_evidence())
    }

    /// Scale an admitted Real without folding its symbolic basis into a product graph.
    ///
    /// Zero scale or zero source multiplier returns canonical zero first. Unit scale
    /// clones the source; minus one delegates to borrowed negation. Otherwise multiply
    /// rational scales, returning a pure rational for class One or retaining the
    /// source class/payload with a fresh primitive cache. Consequently cache and
    /// abort-signal retention depend on the shortcut; zero drops source controls.
    /// There is no general sign decision, policy receipt or total resource budget.
    #[inline]
    fn scaled_by_rational(&self, scale: &Rational) -> Real {
        // Keep exact rational scaling as a structural operation. This is the
        // same fast path used by multiplication when one side is rational, and
        // the dot-product fallback below reuses it so mixed symbolic/rational
        // lanes do not build a generic product just to recover the same shape.
        if scale.sign() == Sign::NoSign || self.rational.sign() == Sign::NoSign {
            return Real::zero();
        }
        if scale.is_one() {
            return self.clone();
        }
        if scale.is_minus_one() {
            return -self;
        }

        let rational = scale * &self.rational;
        if matches!(self.class, One) {
            return Real::new(rational);
        }
        Real {
            rational,
            class: self.class.clone(),
            computable: self.computable.clone(),
            primitive_approx_cache: AtomicPrimitiveApproxCache::new(PrimitiveApproxCache::Empty),
        }
    }

    /// Returns true when this value is exactly rational with a dyadic denominator.
    ///
    /// This borrowed query exists for matrix and predicate kernels that need a
    /// representation heuristic without cloning the exact rational. Dyadic
    /// rationals reduce by shifts in `Rational`, so algorithms with more
    /// multiplications but fewer shared inverses can be profitable only on this
    /// structural class.
    ///
    /// False also covers values not stored as rationals, even if their mathematical
    /// value is dyadic. The denominator query can canonicalize lazy rational storage;
    /// no numerical approximation is needed and no total work bound is provided.
    #[inline]
    pub fn is_exact_dyadic_rational(&self) -> bool {
        matches!(self.class, One) && self.rational.is_dyadic()
    }

    /// Return exact-rational facts for a borrowed set of values.
    ///
    /// This is the scalar-layer entry point for object crates that want to
    /// carry common-scale eligibility without inspecting rational internals.
    /// Scalar representation facts are produced here, while geometry crates
    /// decide how long to retain them.
    ///
    /// The input is an iterator sequence: duplicates count and order/emptiness follow
    /// the aggregate helper. The snapshot is not bound to source identity or lifetime
    /// and carries no geometry/predicate-policy receipt. Recompute it when associated
    /// values change. No total iterator work or memory budget is imposed here.
    /// Borrowed scalars and [`crate::SignedRealRef`] views are accepted.
    /// Sign and unit counts reflect the view without constructing a negation.
    /// An empty iterator may need an explicit type, such as `std::iter::empty::<&Real>()`.
    pub fn exact_set_facts<'a, I>(values: I) -> crate::real::RealExactSetFacts
    where
        I: IntoIterator,
        I::Item: Into<crate::SignedRealRef<'a>>,
    {
        crate::real::RealExactSetFacts::from_reals(values)
    }

    /// Return a fused sum of signed exact-rational products.
    ///
    /// This is intentionally narrower than generic symbolic simplification:
    /// it succeeds only when every factor is already an exact rational. Dense
    /// algebra callers use it for fixed determinant/cofactor polynomials where
    /// reducing each product and partial sum dominates runtime. Non-rational
    /// symbolic and computable values keep their existing arithmetic trees so
    /// precision is still deferred in the established representation.
    ///
    /// True polarity adds and false subtracts each product. Every factor's class is
    /// checked, including factors in zero or cancelling terms. None means a stored
    /// class was ineligible, not that the mathematical sum is irrational. Empty
    /// products use the multiplicative identity and no terms gives zero. Rational
    /// intermediates and fixed-shape stack arrays have no total resource budget.
    pub fn exact_rational_signed_product_sum<const TERMS: usize, const FACTORS: usize>(
        positive_terms: [bool; TERMS],
        terms: [[&Real; FACTORS]; TERMS],
    ) -> Option<Real> {
        let mut rational_terms = [[rationals::ZERO.deref(); FACTORS]; TERMS];
        for i in 0..TERMS {
            for j in 0..FACTORS {
                rational_terms[i][j] = terms[i][j].exact_rational_ref()?;
            }
        }
        crate::trace_dispatch!("real", "product_sum", "exact-rational-shared-denom");
        Some(Real::new(Rational::signed_product_sum(
            positive_terms,
            rational_terms,
        )))
    }

    /// Return a fused sum of signed exact-rational products after the caller
    /// has already proved every factor is an exact rational.
    ///
    /// This deliberately bypasses per-factor class checks. It is for prepared
    /// exact matrix kernels that cache an aggregate exact-rational certificate
    /// before entering dense cofactor algebra.
    ///
    /// Every Real must already have class One. This adapter reads rational scales
    /// without checking that classification; a symbolic argument can silently give
    /// the scale-only answer. This is a caller-proof API, not an admission test.
    /// No policy receipt, merged abort signal or total work/memory budget is added.
    pub fn exact_rational_signed_product_sum_known_exact<
        const TERMS: usize,
        const FACTORS: usize,
    >(
        positive_terms: [bool; TERMS],
        terms: [[&Real; FACTORS]; TERMS],
    ) -> Real {
        let rational_terms = terms.map(|term| term.map(|factor| &factor.rational));
        crate::trace_dispatch!("real", "product_sum", "exact-rational-known-shared-denom");
        Real::new(Rational::signed_product_sum(positive_terms, rational_terms))
    }

    /// Return a two-term exact-rational product sum after the caller has
    /// already proved all four factors exact.
    ///
    /// This fixed-shape entry point lets complex and 2x2 determinant kernels
    /// attempt the scalar word reducer without first entering the generic
    /// product-shape planner.
    ///
    /// Every Real must already have class One. This adapter reads rational scales
    /// without checking that classification; a symbolic argument can silently give
    /// the scale-only answer. This is a caller-proof API, not an admission test.
    /// No policy receipt, merged abort signal or total work/memory budget is added.
    pub fn exact_rational_signed_product_sum2_known_exact(
        positive_terms: [bool; 2],
        terms: [[&Real; 2]; 2],
    ) -> Real {
        let rational_terms = terms.map(|term| term.map(|factor| &factor.rational));
        Real::new(Rational::signed_product_sum2(
            positive_terms,
            rational_terms,
        ))
    }

    /// Return a two-factor product sum after the caller has proved every
    /// factor is an exact dyadic rational.
    ///
    /// Prepared matrix kernels use this to enter the shift-aligned scalar
    /// reducer directly, without repeating denominator classification for
    /// every minor and cofactor.
    ///
    /// Every Real must already be a stored exact dyadic rational. Symbolic classes
    /// are not checked: only their rational scales reach the lower layer. Active
    /// non-dyadic scales can panic in unchecked dyadic helpers; a returned error or
    /// fallback is not a complete classification check. There is no total work,
    /// output-memory or cancellation budget on this adapter.
    pub fn exact_rational_signed_product_sum_known_dyadic<const TERMS: usize>(
        positive_terms: [bool; TERMS],
        terms: [[&Real; 2]; TERMS],
    ) -> Real {
        let rational_terms = terms.map(|term| term.map(|factor| &factor.rational));
        Real::new(Rational::signed_product_sum_known_dyadic(
            positive_terms,
            rational_terms,
        ))
    }

    /// Construct an exact 2D point and its parameter from a dyadic quotient.
    ///
    /// Given `t = numerator / denominator`, this returns `t` and
    /// `origin + t * delta`. The caller must have proved every input is an
    /// exact dyadic rational. Keeping the two affine numerators in the scalar
    /// layer avoids canonicalizing `t * delta` before adding the origin.
    ///
    /// Every Real must already be a stored exact dyadic rational. Symbolic classes
    /// are not checked: only their rational scales reach the lower layer. Active
    /// non-dyadic scales can panic in unchecked dyadic helpers; a returned error or
    /// fallback is not a complete classification check. There is no total work,
    /// output-memory or cancellation budget on this adapter.
    ///
    /// A zero denominator returns DivideByZero. The parameter is not restricted to
    /// `[0,1]` and a zero direction is allowed; output does not certify a segment hit.
    /// Numerator/denominator dyadic exponents are required even at zero numerator.
    pub fn exact_rational_parameterized_point2_known_dyadic(
        origin: [&Real; 2],
        delta: [&Real; 2],
        numerator: &Real,
        denominator: &Real,
    ) -> Result<(Real, [Real; 2]), crate::Problem> {
        let (parameter, coordinates) = Rational::parameterized_point2_known_dyadic(
            origin.map(|value| &value.rational),
            delta.map(|value| &value.rational),
            &numerator.rational,
            &denominator.rational,
        )?;
        crate::trace_dispatch!("real", "parameterized-point2", "exact-dyadic-quotient");
        Ok((Real::new(parameter), coordinates.map(Real::new)))
    }

    /// Interpolate exact 3D dyadic endpoints from a dyadic parameter ratio.
    ///
    /// This forms each complete numerator
    /// `start * denominator + numerator * end - numerator * start` before its
    /// one quotient reduction. The caller must have proved all inputs exact
    /// dyadics and the denominator nonzero.
    ///
    /// Every Real must already be a stored exact dyadic rational. Symbolic classes
    /// are not checked: only their rational scales reach the lower layer. Active
    /// non-dyadic scales can panic in unchecked dyadic helpers; a returned error or
    /// fallback is not a complete classification check. There is no total work,
    /// output-memory or cancellation budget on this adapter.
    ///
    /// A zero stored denominator scale is rejected with DivideByZero before coordinate
    /// construction. The internal quotient expect relies on that guard plus the
    /// caller's dyadic classification. Interpolation permits extrapolation; no range,
    /// segment membership or source-identity evidence accompanies the coordinates.
    pub fn exact_rational_interpolate_point3_known_dyadic(
        start: [&Real; 3],
        end: [&Real; 3],
        numerator: &Real,
        denominator: &Real,
    ) -> Result<[Real; 3], crate::Problem> {
        if denominator.has_zero_scale() {
            return Err(crate::Problem::DivideByZero);
        }
        let numerator = &numerator.rational;
        let denominator = &denominator.rational;
        let coordinates = std::array::from_fn(|index| {
            let affine_numerator = Rational::signed_product_sum_known_dyadic(
                [true, true, false],
                [
                    [&start[index].rational, denominator],
                    [numerator, &end[index].rational],
                    [numerator, &start[index].rational],
                ],
            );
            Real::new(
                Rational::quotient_known_dyadic(&affine_numerator, denominator)
                    .expect("the interpolation denominator was checked nonzero"),
            )
        });
        crate::trace_dispatch!("real", "interpolate-point3", "exact-dyadic-parameter-ratio");
        Ok(coordinates)
    }

    /// Construct the exact point where two exact-rational 2D lines meet.
    ///
    /// Endpoint differences, both line determinants, and the two affine point
    /// numerators are each reduced only after their complete polynomial has
    /// been formed. Non-rational inputs and parallel lines return `None`; a
    /// caller that already certified a proper segment crossing can use this as
    /// a construction schedule and retain its unchanged general fallback.
    ///
    /// Despite known_exact in its name, this entry point does check all stored
    /// classes. The lines are infinite supports: success can lie outside either
    /// segment, and degenerate/coincident supports also decline with zero determinant.
    /// No geometric selection, source identity or total-resource receipt is returned.
    pub fn exact_rational_line_intersection2_point_known_exact(
        first_start: [&Real; 2],
        first_end: [&Real; 2],
        second_start: [&Real; 2],
        second_end: [&Real; 2],
    ) -> Option<[Real; 2]> {
        let [
            Some(ax),
            Some(ay),
            Some(bx),
            Some(by),
            Some(cx),
            Some(cy),
            Some(dx),
            Some(dy),
        ] = [
            first_start[0],
            first_start[1],
            first_end[0],
            first_end[1],
            second_start[0],
            second_start[1],
            second_end[0],
            second_end[1],
        ]
        .map(Real::exact_rational_ref)
        else {
            return None;
        };

        let denominator = Rational::signed_product_sum(
            [true, false, false, true, false, true, true, false],
            [
                [bx, dy],
                [bx, cy],
                [ax, dy],
                [ax, cy],
                [by, dx],
                [by, cx],
                [ay, dx],
                [ay, cx],
            ],
        );
        if denominator.is_zero() {
            return None;
        }
        let numerator = Rational::signed_product_sum(
            [true, false, true, false, true, false],
            [[cx, dy], [ax, dy], [ax, cy], [cy, dx], [ay, dx], [ay, cx]],
        );
        let coordinate = |start: &Rational, end: &Rational| {
            let affine_numerator = Rational::signed_product_sum(
                [true, true, false],
                [
                    [start, &denominator],
                    [&numerator, end],
                    [&numerator, start],
                ],
            );
            Real::new(&affine_numerator / &denominator)
        };
        crate::trace_dispatch!("real", "line-intersection2", "exact-rational-fused-point");
        Some([coordinate(ax, bx), coordinate(ay, by)])
    }

    /// Attempt an exact supporting-line intersection from caller-classified dyadic Reals.
    ///
    /// Reads rational scales without checking Real classes. The owning rational
    /// helper checks dyadic/source/intermediate eligibility and a nonzero determinant;
    /// None combines these declines and parallel/coincident/degenerate lines. No
    /// segment-range or proper-crossing predicate is applied, so success alone does
    /// not certify the caller's geometric selection. Symbolic inputs violate the
    /// precondition even if their scales happen to pass the compact checks.
    ///
    /// Return retained compact parameters and exact coordinates, with lazy reduction
    /// where available. Parameter materializers promote reduced quotient parts beyond
    /// the native tier exactly. None is not proof of no intersection or typed exhaustion.
    /// Output allocation and arithmetic have no total resource bound.
    pub fn exact_rational_line_intersection2_point_known_dyadic(
        first_start: [&Real; 2],
        first_end: [&Real; 2],
        second_start: [&Real; 2],
        second_end: [&Real; 2],
    ) -> Option<(crate::ExactDyadicLineParameters2, [Real; 2])> {
        Rational::line_intersection2_point_known_dyadic(
            first_start.map(|value| &value.rational),
            first_end.map(|value| &value.rational),
            second_start.map(|value| &value.rational),
            second_end.map(|value| &value.rational),
        )
        .map(|(parameters, point)| (parameters, point.map(Real::new)))
    }

    /// Attempt an exact supporting-line intersection from caller-classified dyadic Reals.
    ///
    /// Reads rational scales without checking Real classes. The owning rational
    /// helper checks dyadic/source/intermediate eligibility and a nonzero determinant;
    /// None combines these declines and parallel/coincident/degenerate lines. No
    /// segment-range or proper-crossing predicate is applied, so success alone does
    /// not certify the caller's geometric selection. Symbolic inputs violate the
    /// precondition even if their scales happen to pass the compact checks.
    ///
    /// The wider tier uses four-limb determinants while source coordinates and their
    /// differences still require native dyadic words. Return retained wide parameters
    /// and exact coordinates, with lazy reduction where available. Wider scratch does
    /// not bound shifted output denominators, allocation or total work.
    pub fn exact_rational_line_intersection2_point_known_dyadic_wide(
        first_start: [&Real; 2],
        first_end: [&Real; 2],
        second_start: [&Real; 2],
        second_end: [&Real; 2],
    ) -> Option<(crate::ExactDyadicWideLineParameters2, [Real; 2])> {
        Rational::line_intersection2_point_known_dyadic_wide(
            first_start.map(|value| &value.rational),
            first_end.map(|value| &value.rational),
            second_start.map(|value| &value.rational),
            second_end.map(|value| &value.rational),
        )
        .map(|(parameters, point)| (parameters, point.map(Real::new)))
    }

    /// Attempt an exact supporting-line intersection from caller-classified dyadic Reals.
    ///
    /// Reads rational scales without checking Real classes. The owning rational
    /// helper checks dyadic/source/intermediate eligibility and a nonzero determinant;
    /// None combines these declines and parallel/coincident/degenerate lines. No
    /// segment-range or proper-crossing predicate is applied, so success alone does
    /// not certify the caller's geometric selection. Symbolic inputs violate the
    /// precondition even if their scales happen to pass the compact checks.
    ///
    /// Return both materialized line parameters followed by exact coordinates. Native
    /// parameter quotient limits are checked here: an exponent difference must fit
    /// i32 and reduced parts must fit u128. Thus this path can decline even when the
    /// retained-parameter point path succeeds. No partial tuple or typed exhaustion
    /// is published; output allocation and arithmetic are unbudgeted.
    pub fn exact_rational_line_intersection2_known_dyadic(
        first_start: [&Real; 2],
        first_end: [&Real; 2],
        second_start: [&Real; 2],
        second_end: [&Real; 2],
    ) -> Option<(Real, Real, [Real; 2])> {
        let (first_parameter, second_parameter, point) = Rational::line_intersection2_known_dyadic(
            first_start.map(|value| &value.rational),
            first_end.map(|value| &value.rational),
            second_start.map(|value| &value.rational),
            second_end.map(|value| &value.rational),
        )?;
        Some((
            Real::new(first_parameter),
            Real::new(second_parameter),
            point.map(Real::new),
        ))
    }

    /// Divide two exact dyadic rationals after the caller has classified them.
    ///
    /// Cross-cancellation happens before applying their power-of-two scales,
    /// avoiding the expanded numerator and denominator built by general exact
    /// rational division.
    ///
    /// Every Real must already be a stored exact dyadic rational. Symbolic classes
    /// are not checked: only their rational scales reach the lower layer. Active
    /// non-dyadic scales can panic in unchecked dyadic helpers; a returned error or
    /// fallback is not a complete classification check. There is no total work,
    /// output-memory or cancellation budget on this adapter.
    ///
    /// The rational helper checks zero denominator before zero numerator. Zero over
    /// a non-dyadic stored denominator can therefore return zero without checking its
    /// dyadic shape; callers still owe the declared classification.
    pub fn exact_rational_quotient_known_dyadic(
        numerator: &Real,
        denominator: &Real,
    ) -> Result<Real, crate::Problem> {
        Rational::quotient_known_dyadic(&numerator.rational, &denominator.rational).map(Real::new)
    }

    /// Multiply exact-rational complex component pairs after the caller has
    /// proved all four factors exact.
    ///
    /// The scalar layer converts each rational storage value once and returns
    /// `(ac - bd, ad + bc)` without exposing numerator or denominator storage
    /// to the complex-number layer.
    ///
    /// Every Real must already have class One. This adapter reads rational scales
    /// without checking that classification; a symbolic argument can silently give
    /// the scale-only answer. This is a caller-proof API, not an admission test.
    /// No policy receipt, merged abort signal or total work/memory budget is added.
    pub fn exact_rational_complex_product_known_exact(
        left: [&Real; 2],
        right: [&Real; 2],
    ) -> (Real, Real) {
        let (re, im) = Rational::complex_product_components(
            left.map(|value| &value.rational),
            right.map(|value| &value.rational),
        );
        (Real::new(re), Real::new(im))
    }

    /// Divide exact-rational complex component pairs after the caller has
    /// proved all four factors exact.
    ///
    /// This keeps conjugate-product formation, norm construction, and the two
    /// final quotient reductions in the scalar layer. Division by an exact
    /// zero norm returns [`Problem::DivideByZero`].
    ///
    /// Every Real must already have class One. This adapter reads rational scales
    /// without checking that classification; a symbolic argument can silently give
    /// the scale-only answer. This is a caller-proof API, not an admission test.
    /// No policy receipt, merged abort signal or total work/memory budget is added.
    pub fn exact_rational_complex_quotient_known_exact(
        left: [&Real; 2],
        right: [&Real; 2],
    ) -> Result<(Real, Real), crate::Problem> {
        let (re, im) = Rational::complex_quotient_components(
            left.map(|value| &value.rational),
            right.map(|value| &value.rational),
        )?;
        Ok((Real::new(re), Real::new(im)))
    }

    /// Construct a homogeneous three-plane intersection from an exact sparse row.
    ///
    /// Returns `None` unless all coefficients are exact rationals and one
    /// plane row has exactly one nonzero coefficient. The successful result
    /// preserves the expanded determinant's exact signed cofactor tuple while
    /// evaluating its three nonzero coordinates as scaled two-by-two minors.
    ///
    /// Checks every coefficient's stored rational class and chooses the first row
    /// with exactly one nonzero coefficient. The signed four-cofactor result can be
    /// all zero; success does not establish a unique finite intersection or permit
    /// dividing by its homogeneous coordinate without a separate nonzero decision.
    /// No approximate pivot, geometry certificate or total resource limit is added.
    pub fn exact_rational_sparse_homogeneous_plane_intersection3(
        matrix: [[&Real; 4]; 3],
    ) -> Option<[Real; 4]> {
        let mut rationals = [[rationals::ZERO.deref(); 4]; 3];
        let mut sparse = None;
        for row in 0..3 {
            let mut nonzero_count = 0;
            let mut nonzero_column = 0;
            for column in 0..4 {
                let rational = matrix[row][column].exact_rational_ref()?;
                rationals[row][column] = rational;
                if !rational.is_zero() {
                    nonzero_count += 1;
                    nonzero_column = column;
                }
            }
            if sparse.is_none() && nonzero_count == 1 {
                sparse = Some((row, nonzero_column));
            }
        }
        let (sparse_row, sparse_column) = sparse?;
        let result =
            Rational::homogeneous_plane_intersection3_sparse(rationals, sparse_row, sparse_column);
        crate::trace_dispatch!(
            "real",
            "homogeneous-plane-intersection3",
            "exact-rational-sparse-row"
        );
        Some(result.map(Real::new))
    }

    /// Invert a dense 3x3 matrix after the caller has proved every component
    /// is an exact rational.
    ///
    /// Fixed-size matrix crates use this aggregate entry point to keep all nine
    /// cofactors and their shared determinant reciprocal inside the scalar
    /// representation layer. Division by a singular exact matrix returns
    /// [`Problem::DivideByZero`].
    ///
    /// Every Real must already have class One. This adapter reads rational scales
    /// without checking that classification; a symbolic argument can silently give
    /// the scale-only answer. This is a caller-proof API, not an admission test.
    /// No policy receipt, merged abort signal or total work/memory budget is added.
    pub fn exact_rational_matrix3_inverse_known_exact(
        matrix: [[&Real; 3]; 3],
    ) -> Result<[[Real; 3]; 3], crate::Problem> {
        let rationals = matrix.map(|row| row.map(|value| &value.rational));
        let result = Rational::matrix3_inverse_components(rationals)?;
        crate::trace_dispatch!("real", "matrix3-inverse", "exact-rational-aggregate");
        Ok(result.map(|row| row.map(Real::new)))
    }

    /// Invert a dense 3x3 matrix after the caller has proved every component
    /// is an exact dyadic rational.
    ///
    /// Every Real must already be a stored exact dyadic rational. Symbolic classes
    /// are not checked: only their rational scales reach the lower layer. Active
    /// non-dyadic scales can panic in unchecked dyadic helpers; a returned error or
    /// fallback is not a complete classification check. There is no total work,
    /// output-memory or cancellation budget on this adapter.
    ///
    /// A singular exact matrix returns DivideByZero. Fixed dimensions do not bound
    /// coefficient growth or output allocations; success is the exact row-major inverse.
    pub fn exact_rational_matrix3_inverse_known_dyadic(
        matrix: [[&Real; 3]; 3],
    ) -> Result<[[Real; 3]; 3], crate::Problem> {
        let rationals = matrix.map(|row| row.map(|value| &value.rational));
        let result = Rational::matrix3_inverse_components_known_dyadic(rationals)?;
        crate::trace_dispatch!("real", "matrix3-inverse", "exact-dyadic-aggregate");
        Ok(result.map(|row| row.map(Real::new)))
    }

    /// Invert a dense 4x4 matrix after the caller has proved every component
    /// is an exact rational.
    ///
    /// The scalar aggregate keeps minors and cofactors in the rational layer
    /// and wraps only the final result. Division by a singular exact matrix returns
    /// [`Problem::DivideByZero`].
    ///
    /// Every Real must already have class One. This adapter reads rational scales
    /// without checking that classification; a symbolic argument can silently give
    /// the scale-only answer. This is a caller-proof API, not an admission test.
    /// No policy receipt, merged abort signal or total work/memory budget is added.
    pub fn exact_rational_matrix4_inverse_known_exact(
        matrix: [[&Real; 4]; 4],
    ) -> Result<[[Real; 4]; 4], crate::Problem> {
        let rationals = matrix.map(|row| row.map(|value| &value.rational));
        let result = Rational::matrix4_inverse_components(rationals)?;
        crate::trace_dispatch!("real", "matrix4-inverse", "exact-rational-aggregate");
        Ok(result.map(|row| row.map(Real::new)))
    }

    /// Invert a dense 4x4 matrix after the caller has proved every component
    /// is an exact dyadic rational.
    ///
    /// Every Real must already be a stored exact dyadic rational. Symbolic classes
    /// are not checked: only their rational scales reach the lower layer. Active
    /// non-dyadic scales can panic in unchecked dyadic helpers; a returned error or
    /// fallback is not a complete classification check. There is no total work,
    /// output-memory or cancellation budget on this adapter.
    ///
    /// A singular exact matrix returns DivideByZero. Fixed dimensions do not bound
    /// coefficient growth or output allocations; success is the exact row-major inverse.
    pub fn exact_rational_matrix4_inverse_known_dyadic(
        matrix: [[&Real; 4]; 4],
    ) -> Result<[[Real; 4]; 4], crate::Problem> {
        let rationals = matrix.map(|row| row.map(|value| &value.rational));
        let result = Rational::matrix4_inverse_components_known_dyadic(rationals)?;
        crate::trace_dispatch!("real", "matrix4-inverse", "exact-dyadic-aggregate");
        Ok(result.map(|row| row.map(Real::new)))
    }

    /// Normalize a fixed nonempty exact-rational coordinate set after the
    /// caller has proved every component exact.
    ///
    /// A shared positive denominator is irrelevant to direction, so this
    /// aggregate clears it before forming the norm. The returned coordinates
    /// are exactly equivalent to dividing each original value by its Euclidean
    /// magnitude; a zero vector returns [`Problem::DivideByZero`].
    ///
    /// Every Real must already have class One. This adapter reads rational scales
    /// without checking that classification; a symbolic argument can silently give
    /// the scale-only answer. This is a caller-proof API, not an admission test.
    /// No policy receipt, merged abort signal or total work/memory budget is added.
    ///
    /// N=0 panics at the explicit assertion. For N>0, a zero norm returns
    /// DivideByZero through reciprocal admission; other scalar errors propagate.
    /// The nonzero result can have a radical basis despite rational inputs. Clearing
    /// a common positive denominator preserves direction but supplies no source-
    /// identity receipt. Retained scalar/cache behavior follows sqrt and inverse.
    pub fn exact_rational_normalize_known_exact<const N: usize>(
        values: [&Real; N],
    ) -> Result<[Real; N], crate::Problem> {
        assert!(N > 0, "normalization requires at least one coordinate");
        let rationals = values.map(|value| &value.rational);
        let integers = Rational::clear_common_denominator(rationals);
        let terms = core::array::from_fn(|index| [&integers[index], &integers[index]]);
        let norm_squared = Rational::signed_product_sum([true; N], terms);
        let inverse_norm = Real::new(norm_squared).sqrt()?.inverse()?;
        crate::trace_dispatch!("real", "normalize", "exact-rational-common-scale");
        Ok(integers.map(|value| inverse_norm.scaled_by_rational(&value)))
    }

    /// Return a fused exact-rational product sum using a carried shared-scale
    /// certificate.
    ///
    /// This is the denominator-specialized counterpart to
    /// [`Self::exact_rational_signed_product_sum_known_exact`]. It is intended
    /// for geometric objects that already retained a common reduced
    /// denominator fact across all factors. `Rational` still validates the
    /// certificate before using the faster schedule, so stale or over-broad
    /// object facts fall back to the generic exact reducer instead of becoming
    /// arithmetic assumptions. Object structure is preserved until a certified
    /// arithmetic package can consume it, with fraction normalization delayed.
    ///
    /// Only the denominator opportunity is rechecked: Real class One remains a
    /// caller obligation. A symbolic factor's scale can pass that check and silently
    /// produce a scale-only result. Shared-denominator decline uses the ordinary
    /// exact rational reducer; it is not a failure of the mathematical product sum.
    /// There is no total-work/memory or cancellation receipt.
    pub fn exact_rational_signed_product_sum_known_shared_denominator<
        const TERMS: usize,
        const FACTORS: usize,
    >(
        positive_terms: [bool; TERMS],
        terms: [[&Real; FACTORS]; TERMS],
    ) -> Real {
        let rational_terms = terms.map(|term| term.map(|factor| &factor.rational));
        if let Some(value) =
            Rational::signed_product_sum_shared_denominator(positive_terms, rational_terms)
        {
            crate::trace_dispatch!("real", "product_sum", "exact-rational-known-common-scale");
            return Real::new(value);
        }
        crate::trace_dispatch!(
            "real",
            "product_sum",
            "exact-rational-known-common-scale-fallback"
        );
        Real::new(Rational::signed_product_sum(positive_terms, rational_terms))
    }

    /// Evaluate a fixed signed sum of products using retained exact structure.
    ///
    /// True polarity adds and false subtracts. Try the two-square complementary
    /// SinPi identity, then all-rational reduction, then the single sine/cosine-pair
    /// orthonormal zero recognizer. On decline, call active_signed_product_sum,
    /// which repeats those recognizers before its opposite-product and generic paths.
    /// This exact dispatch order is part of cache/proof reuse behavior.
    ///
    /// The fallback folds active terms in encounter order, prunes zero-scale factors
    /// and keeps rational multipliers separate. No terms gives zero; factor-free
    /// terms are units through the rational path. Fixed generic dimensions constrain
    /// shape, not coefficient growth, total work or retained expression memory.
    /// Inputs must already be defined; this is not domain validation under zero or
    /// cancellation. No predicate-policy receipt or uniform signal merge is produced.
    pub fn signed_product_sum<const TERMS: usize, const FACTORS: usize>(
        positive_terms: [bool; TERMS],
        terms: [[&Real; FACTORS]; TERMS],
    ) -> Real {
        if let Some(sum) = Self::sin_pi_pythagorean_product_sum(positive_terms, terms) {
            crate::trace_dispatch!("real", "product_sum", "sin-pi-pythagorean");
            return sum;
        }
        if let Some(sum) = Self::exact_rational_signed_product_sum(positive_terms, terms) {
            crate::trace_dispatch!("real", "product_sum", "fixed-exact-rational");
            return sum;
        }
        if let Some(sum) = Self::sin_pi_orthonormal_zero_product_sum(positive_terms, terms) {
            crate::trace_dispatch!("real", "product_sum", "sin-pi-orthonormal-zero");
            return sum;
        }

        crate::trace_dispatch!("real", "product_sum", "fixed-real-tree");
        Self::active_signed_product_sum(positive_terms, terms)
    }

    /// Evaluate a fixed signed product sum, including already-active prepared terms.
    ///
    /// Try the complementary two-square identity, all-rational reduction and the
    /// single-pair orthonormal zero recognizer, in that order. Next cancel exactly
    /// two opposite two-factor products when factors match in direct or reversed
    /// order. Remaining terms use product_term, which still skips zero scales even
    /// though callers commonly remove them first; signed products fold left in order.
    ///
    /// Empty input returns zero and factor-free terms reach the rational identity
    /// path. Active is a scheduling description, not a checked proof token. All
    /// inputs must be defined, and a failed structural match is not inequality.
    /// The fixed shape adds no total work, memory or cancellation bound.
    pub fn active_signed_product_sum<const TERMS: usize, const FACTORS: usize>(
        positive_terms: [bool; TERMS],
        terms: [[&Real; FACTORS]; TERMS],
    ) -> Real {
        if let Some(sum) = Self::sin_pi_pythagorean_product_sum(positive_terms, terms) {
            crate::trace_dispatch!("real", "product_sum", "active-sin-pi-pythagorean");
            return sum;
        }
        if let Some(sum) = Self::exact_rational_signed_product_sum(positive_terms, terms) {
            crate::trace_dispatch!("real", "product_sum", "active-fixed-exact-rational");
            return sum;
        }
        if let Some(sum) = Self::sin_pi_orthonormal_zero_product_sum(positive_terms, terms) {
            crate::trace_dispatch!("real", "product_sum", "active-sin-pi-orthonormal-zero");
            return sum;
        }
        if Self::opposite_products_cancel(positive_terms, terms) {
            return Real::zero();
        }

        let mut total = None;
        for i in 0..TERMS {
            let Some(product) = Self::product_term(terms[i]) else {
                continue;
            };
            let signed = if positive_terms[i] { product } else { -product };
            total = Some(match total.take() {
                Some(total) => &total + &signed,
                None => signed,
            });
        }
        total.unwrap_or_else(Real::zero)
    }

    /// A fixed product identity, not a numerical comparison or normalization
    /// of arbitrary expression trees. `Real` equality proves matching factors;
    /// a failed match supplies no fact about their mathematical values.
    #[inline]
    fn opposite_products_cancel<const TERMS: usize, const FACTORS: usize>(
        positive_terms: [bool; TERMS],
        terms: [[&Real; FACTORS]; TERMS],
    ) -> bool {
        if TERMS != 2 || FACTORS != 2 || positive_terms[0] == positive_terms[1] {
            return false;
        }
        let [a, b] = terms[0].as_slice() else {
            return false;
        };
        let [c, d] = terms[1].as_slice() else {
            return false;
        };
        let cancel = (a == c && b == d) || (a == d && b == c);
        if cancel {
            crate::trace_dispatch!("real", "product_sum", "opposite-identical-products");
        }
        cancel
    }

    /// Recognize two equally weighted complementary SinPi squares exactly.
    ///
    /// Require two terms with two factors and equal polarity. The first factor of
    /// each term supplies a SinPi argument; the other must share its symbolic basis.
    /// Arguments must sum exactly to one half and the two rational scale products
    /// must agree. Then `sin(pi*r)^2 + sin(pi*(1/2-r))^2 = 1` yields that common
    /// scale, negated for negative polarity. None means a shape/identity check failed,
    /// not inequality. No evaluation or domain validation of arbitrary graphs occurs.
    fn sin_pi_pythagorean_product_sum<const TERMS: usize, const FACTORS: usize>(
        positive_terms: [bool; TERMS],
        terms: [[&Real; FACTORS]; TERMS],
    ) -> Option<Real> {
        if TERMS != 2 || FACTORS != 2 || positive_terms[0] != positive_terms[1] {
            return None;
        }
        let [first_left, first_right] = terms[0].as_slice() else {
            return None;
        };
        let [second_left, second_right] = terms[1].as_slice() else {
            return None;
        };
        let (SinPi(first_argument), SinPi(second_argument)) =
            (&first_left.class, &second_left.class)
        else {
            return None;
        };
        if !first_left.same_symbolic_basis(first_right)
            || !second_left.same_symbolic_basis(second_right)
            || first_argument + second_argument != Rational::fraction(1, 2).expect("two is nonzero")
        {
            return None;
        }
        let first_scale = &first_left.rational * &first_right.rational;
        let second_scale = &second_left.rational * &second_right.rational;
        if first_scale != second_scale {
            return None;
        }
        Some(Real::new(if positive_terms[0] {
            first_scale
        } else {
            -first_scale
        }))
    }

    /// Recognizes a rational polynomial identity in one retained sine/cosine
    /// pair and certifies it only when reduction by `sin² + cos² = 1` leaves
    /// the zero polynomial.
    ///
    /// Geometry kernels use this at fixed determinant boundaries, where each
    /// factor is still either rational or one rational-scaled `SinPi` atom.
    /// It is deliberately not a general expression-tree simplifier.
    ///
    /// Choose the first encountered SinPi argument as the sine basis; every remaining
    /// factor must be rational, that same sine or its exact half-turn-complement cosine.
    /// Multiply rational scales and signed polarities, then expand each cosine pair
    /// as `1-sine^2` with exact binomial coefficients, retaining odd cosine parity.
    /// Return zero only when all resulting coefficients vanish; other cases decline.
    /// Zero-scaled factors are still inspected for supported classes. The temporary
    /// coefficient table has 2*(2*FACTORS+1) rational slots; factor counts, BigUint
    /// binomials and coefficient sizes have no total-work/memory/cancellation budget.
    fn sin_pi_orthonormal_zero_product_sum<const TERMS: usize, const FACTORS: usize>(
        positive_terms: [bool; TERMS],
        terms: [[&Real; FACTORS]; TERMS],
    ) -> Option<Real> {
        if !terms
            .iter()
            .flatten()
            .any(|factor| matches!(factor.class, SinPi(_)))
        {
            return None;
        }
        let half = Rational::fraction(1, 2).expect("two is nonzero");
        let mut base_argument: Option<Rational> = None;
        let mut monomials = Vec::with_capacity(TERMS);

        for term_index in 0..TERMS {
            let mut scale = Rational::from(1);
            let mut sine_power = 0usize;
            let mut cosine_power = 0usize;
            for factor in terms[term_index] {
                scale = &scale * &factor.rational;
                match &factor.class {
                    One => {}
                    SinPi(argument) => {
                        let base = base_argument.get_or_insert_with(|| argument.clone());
                        if argument == base {
                            sine_power += 1;
                        } else if &*base + argument == half {
                            cosine_power += 1;
                        } else {
                            return None;
                        }
                    }
                    _ => return None,
                }
            }
            if !positive_terms[term_index] {
                scale = -scale;
            }
            monomials.push((sine_power, cosine_power, scale));
        }

        let max_degree = FACTORS.saturating_mul(2);
        let mut reduced: Vec<[Rational; 2]> = (0..=max_degree)
            .map(|_| [Rational::from(0), Rational::from(0)])
            .collect();
        for (sine_power, cosine_power, scale) in monomials {
            let cosine_remainder = cosine_power % 2;
            let pairs = cosine_power / 2;
            let mut binomial = BigUint::from(1_u8);
            for expanded_pair in 0..=pairs {
                let degree = sine_power + expanded_pair * 2;
                let mut coefficient = &scale * &Self::rational_from_biguint(binomial.clone());
                if expanded_pair % 2 == 1 {
                    coefficient = -coefficient;
                }
                reduced[degree][cosine_remainder] =
                    &reduced[degree][cosine_remainder] + &coefficient;
                if expanded_pair < pairs {
                    binomial *= BigUint::from(pairs - expanded_pair);
                    binomial /= BigUint::from(expanded_pair + 1);
                }
            }
        }

        reduced
            .iter()
            .flatten()
            .all(|coefficient| coefficient.sign() == Sign::NoSign)
            .then(Real::zero)
    }

    /// Inspect admitted scalar representation and retained graph facts without new approximation.
    ///
    /// Class One uses rational facts first; other zero scales produce exact-zero
    /// facts while retaining a false stored-rational flag. Otherwise obtain the
    /// unscaled basis facts. For an unmaterialized rational radical, apply
    /// the graph's magnitude rules directly to its radicand. Other missing
    /// named payloads can require reconstruction. Named positive class
    /// certificates derive sign from the outer scale;
    /// opaque bases combine their sign with that scale. Known signs establish zero
    /// status, with unsigned nonzero graph evidence retained when sign is unknown.
    ///
    /// Scale the magnitude index using rational metadata. Its exact_msd flag survives
    /// only when the basis index was exact and the outer scale is a power of two;
    /// general significands can carry into the next binade. No new approximation is
    /// requested, but graph traversal, rational recognition, allocation and shared
    /// fact/cache updates can occur. This snapshot neither validates arbitrary input
    /// domains nor binds facts to a source identity, policy or total resource budget.
    #[inline]
    pub fn structural_facts(&self) -> RealStructuralFacts {
        if matches!(self.class, One) {
            crate::trace_dispatch!("real", "structural_facts", "exact-rational");
            return facts_from_rational(&self.rational, true);
        }

        let rational_sign = self.rational.sign();
        if rational_sign == Sign::NoSign {
            crate::trace_dispatch!("real", "structural_facts", "zero-scale");
            return facts_from_rational(&self.rational, false);
        }

        crate::trace_dispatch!(
            "real",
            "structural_facts",
            match self.class {
                One => "exact-rational",
                Irrational => "scaled-computable",
                Pi | PiPow(_) | PiInv | PiExp(_) | PiInvExp(_) | PiSqrt(_) | ConstProduct(_)
                | ConstOffset(_) | ConstProductSqrt(_) | Sqrt(_) | Exp(_) | Ln(_) | LnAffine(_)
                | LnProduct(_) | Log10(_) | Log2(_) | Pow10(_) | Pow2(_) | SinPi(_) | TanPi(_) =>
                    "symbolic-nonzero-scale",
            }
        );

        let (basis_sign, basis_zero, basis_magnitude) = match (&self.class, &self.computable) {
            (Sqrt(radicand), None) => {
                crate::trace_dispatch!("real", "radical_facts", "direct-radicand");
                (
                    Some(RealSign::Positive),
                    ZeroKnowledge::NonZero,
                    Computable::rational_sqrt_magnitude(radicand),
                )
            }
            _ => {
                let facts = self.computable_ref().structural_facts();
                (facts.sign, facts.zero, facts.magnitude)
            }
        };
        let sign = match self.class {
            One => Some(real_sign_from_num(rational_sign)),
            Pi | PiPow(_) | PiInv | PiExp(_) | PiInvExp(_) | PiSqrt(_) | ConstProduct(_)
            | ConstOffset(_) | ConstProductSqrt(_) | Sqrt(_) | Exp(_) | Ln(_) | LnAffine(_)
            | LnProduct(_) | Log10(_) | Log2(_) | Pow10(_) | Pow2(_) | SinPi(_) | TanPi(_) => {
                // Exact symbolic classes are positive by construction, so the
                // outer rational scale alone determines sign. Additive classes
                // such as ConstOffset/LnAffine are admitted only when this
                // invariant is certified.
                Some(real_sign_from_num(rational_sign))
            }
            Irrational => {
                multiply_public_sign(Some(real_sign_from_num(rational_sign)), basis_sign)
            }
        };

        let zero = match sign {
            Some(RealSign::Zero) => ZeroKnowledge::Zero,
            Some(RealSign::Negative | RealSign::Positive) => ZeroKnowledge::NonZero,
            None if matches!(basis_zero, ZeroKnowledge::NonZero) => ZeroKnowledge::NonZero,
            None => ZeroKnowledge::Unknown,
        };

        let magnitude = basis_magnitude.and_then(|magnitude| {
            self.rational
                .msd_exact_with_offset(magnitude.msd)
                .map(|(msd, power_of_two)| {
                    MagnitudeBits {
                        msd,
                        // Adding binade indices is exact only when the outer scale
                        // is itself a power of two; general significands can carry.
                        exact_msd: magnitude.exact_msd && power_of_two,
                    }
                })
        });

        RealStructuralFacts {
            sign,
            zero,
            exact_rational: false,
            magnitude,
        }
    }

    /// Build the richer scalar dispatch snapshot from structural facts and stored class data.
    ///
    /// Calls structural_facts first, so graph inspection and cache updates can occur
    /// without requesting new numerical refinement. Exact rationals use structural
    /// comparisons with ±1. Other values use magnitude/sign comparison only for outer
    /// scale ±1; other scales leave those ordering fields Unknown.
    ///
    /// Identity fields recognize zero scale and rational-class units, not every
    /// identity the graph can prove. Non-rational classes get false rational-property
    /// flags and the VeryLarge storage placeholder; these do not prove irrationality
    /// or actual memory size. Domain certificates derive from sign, zero and the
    /// unit comparisons. The unit_interval fields describe the symmetric interval
    /// `[-1,1]` or `(-1,1)`, not `[0,1]`. Symbolic dependencies describe retained class
    /// metadata, not a full graph dependency proof; computable_required also reflects
    /// payload presence. No source binding, policy receipt or total-work bound is added.
    #[inline]
    pub fn detailed_facts(&self) -> RealDetailedFacts {
        let base = self.structural_facts();
        let exact_rational = matches!(self.class, One);
        let cmp_one = if exact_rational {
            structural_cmp_from_ordering(self.rational.cmp_one_structural())
        } else if self.rational.is_one() || self.rational.is_minus_one() {
            // Multiplying two exact MSDs can carry into the next binade. Only
            // unit-magnitude outer scales preserve the computable's exact MSD
            // strongly enough to certify a comparison with one.
            structural_cmp_one_from_base(&base)
        } else {
            StructuralComparison::Unknown
        };
        let abs_cmp_one = if exact_rational {
            structural_cmp_from_ordering(self.rational.abs_cmp_one_structural())
        } else if self.rational.is_one() || self.rational.is_minus_one() {
            structural_abs_cmp_one_from_base(&base)
        } else {
            StructuralComparison::Unknown
        };
        let identity = IdentityFacts {
            known_one: exact_rational && self.rational.is_one(),
            known_minus_one: exact_rational && self.rational.is_minus_one(),
            zero_or_one: if self.rational.sign() == Sign::NoSign {
                ZeroOneStatus::Zero
            } else if exact_rational && self.rational.is_one() {
                ZeroOneStatus::One
            } else {
                ZeroOneStatus::NeitherOrUnknown
            },
            zero_one_or_minus_one: if self.rational.sign() == Sign::NoSign {
                ZeroOneMinusOneStatus::Zero
            } else if exact_rational && self.rational.is_one() {
                ZeroOneMinusOneStatus::One
            } else if exact_rational && self.rational.is_minus_one() {
                ZeroOneMinusOneStatus::MinusOne
            } else {
                ZeroOneMinusOneStatus::NeitherOrUnknown
            },
        };
        let rational = if exact_rational {
            self.rational.detailed_rational_facts()
        } else {
            RationalFacts {
                exact_integer: false,
                exact_small_integer_i64: false,
                exact_dyadic: false,
                power_of_two: false,
                storage: RationalStorageClass::VeryLarge,
            }
        };
        let ordering = OrderingFacts {
            cmp_one,
            abs_cmp_one,
        };
        let primitive = primitive_facts_from_base(&base);
        let domains = DomainFacts {
            reciprocal: domain_from_zero_nonzero(base.zero),
            sqrt: domain_from_sign_nonnegative(base.sign),
            log: domain_from_sign_positive(base.sign),
            asin_acos: domain_abs_cmp_one(abs_cmp_one, true),
            unit_interval_closed: domain_abs_cmp_one(abs_cmp_one, true),
            unit_interval_open: domain_abs_cmp_one(abs_cmp_one, false),
            acosh: domain_cmp_one_ge(cmp_one),
            atanh: domain_abs_cmp_one(abs_cmp_one, false),
        };
        let dependencies = symbolic_dependencies_for_class(&self.class);
        let symbolic = SymbolicFacts {
            kind: structural_kind_for_class(&self.class),
            degree: symbolic_degree_for_class(&self.class),
            dependencies,
            has_sqrt_factor: matches!(self.class, Sqrt(_) | PiSqrt(_) | ConstProductSqrt(_)),
            has_pi_factor: dependencies.contains(SymbolicDependencyMask::PI),
            has_exp_factor: dependencies.contains(SymbolicDependencyMask::EXP),
            has_log_factor: dependencies.contains(SymbolicDependencyMask::LOG),
            has_trig_factor: dependencies.contains(SymbolicDependencyMask::TRIG),
            computable_required: self.computable.is_some() || matches!(self.class, Irrational),
        };

        crate::trace_dispatch!(
            "real",
            "detailed_facts",
            match symbolic.kind {
                StructuralKind::ExactRational => "exact-rational",
                StructuralKind::PiLike => "pi-like",
                StructuralKind::ExpLike => "exp-like",
                StructuralKind::SqrtLike => "sqrt-like",
                StructuralKind::LogLike => "log-like",
                StructuralKind::TrigExact => "trig-exact",
                StructuralKind::ProductConstant => "product-constant",
                StructuralKind::ComputableOpaque => "computable-opaque",
            }
        );

        RealDetailedFacts {
            base,
            identity,
            rational,
            primitive,
            ordering,
            domains,
            symbolic,
        }
    }

    /// Return structural domain certificates for common unary operations.
    ///
    /// This is a convenience accessor around [`Real::detailed_facts`]. It does
    /// not approximate or refine the value. Domain facts are conservative:
    /// `Valid` and `Invalid` are certificates, while `Unknown` means callers
    /// need an exact predicate, a symbolic rewrite, or an explicit refinement
    /// policy.
    ///
    /// The delegated detailed snapshot can reconstruct a lazy named basis, traverse
    /// structural graph evidence and update shared caches. This is not a pure field
    /// read, full expression-domain validator or total-work bound. Unit-interval
    /// fields here use the symmetric bounds `[-1,1]` and `(-1,1)`.
    #[inline]
    pub fn domain_facts(&self) -> DomainFacts {
        self.detailed_facts().domains
    }

    /// Project the detailed structural domain status for `x != 0`.
    ///
    /// Valid and Invalid certify that condition for admitted inputs; Unknown means
    /// insufficient retained evidence, not invalidity. This computes the complete
    /// detailed snapshot and can inspect/cache structural facts without new numeric
    /// refinement. It does not perform the operation or validate arbitrary source domains.
    #[inline]
    pub fn reciprocal_domain(&self) -> DomainStatus {
        self.domain_facts().reciprocal
    }

    /// Project the detailed structural domain status for `x >= 0`.
    ///
    /// Valid and Invalid certify that condition for admitted inputs; Unknown means
    /// insufficient retained evidence, not invalidity. This computes the complete
    /// detailed snapshot and can inspect/cache structural facts without new numeric
    /// refinement. It does not perform the operation or validate arbitrary source domains.
    #[inline]
    pub fn sqrt_domain(&self) -> DomainStatus {
        self.domain_facts().sqrt
    }

    /// Project the detailed structural domain status for `x > 0`.
    ///
    /// Valid and Invalid certify that condition for admitted inputs; Unknown means
    /// insufficient retained evidence, not invalidity. This computes the complete
    /// detailed snapshot and can inspect/cache structural facts without new numeric
    /// refinement. It does not perform the operation or validate arbitrary source domains.
    #[inline]
    pub fn log_domain(&self) -> DomainStatus {
        self.domain_facts().log
    }

    /// Project the detailed structural domain status for `-1 <= x <= 1`.
    ///
    /// Valid and Invalid certify that condition for admitted inputs; Unknown means
    /// insufficient retained evidence, not invalidity. This computes the complete
    /// detailed snapshot and can inspect/cache structural facts without new numeric
    /// refinement. It does not perform the operation or validate arbitrary source domains.
    #[inline]
    pub fn asin_acos_domain(&self) -> DomainStatus {
        self.domain_facts().asin_acos
    }

    /// Project the detailed structural domain status for `x >= 1`.
    ///
    /// Valid and Invalid certify that condition for admitted inputs; Unknown means
    /// insufficient retained evidence, not invalidity. This computes the complete
    /// detailed snapshot and can inspect/cache structural facts without new numeric
    /// refinement. It does not perform the operation or validate arbitrary source domains.
    #[inline]
    pub fn acosh_domain(&self) -> DomainStatus {
        self.domain_facts().acosh
    }

    /// Project the detailed structural domain status for `-1 < x < 1`.
    ///
    /// Valid and Invalid certify that condition for admitted inputs; Unknown means
    /// insufficient retained evidence, not invalidity. This computes the complete
    /// detailed snapshot and can inspect/cache structural facts without new numeric
    /// refinement. It does not perform the operation or validate arbitrary source domains.
    #[inline]
    pub fn atanh_domain(&self) -> DomainStatus {
        self.domain_facts().atanh
    }

    /// Report Zero, NonZero or Unknown from the admitted representation.
    ///
    /// Zero scale returns Zero. Any named class with nonzero scale returns NonZero
    /// using its admission invariant. Only an opaque basis delegates to computable
    /// zero_status, which may derive/cache exact-sign or cheap-bound facts without
    /// new approximation. Unknown is not a nonzero proof. This is broader than
    /// definitely_zero but not a universal zero solver or source-domain validator.
    #[inline]
    pub fn zero_status(&self) -> ZeroKnowledge {
        match self.rational.sign() {
            Sign::NoSign => {
                crate::trace_dispatch!("real", "zero_status", "zero-scale");
                ZeroKnowledge::Zero
            }
            // All named/exact classes are non-zero when their rational scale is
            // non-zero; only opaque computables need refinement. Keep this as a
            // negative test so adding another exact class does not lengthen this
            // predicate-heavy fast path.
            Sign::Minus | Sign::Plus if !matches!(self.class, Irrational) => {
                crate::trace_dispatch!("real", "zero_status", "symbolic-nonzero-scale");
                ZeroKnowledge::NonZero
            }
            Sign::Minus | Sign::Plus => {
                crate::trace_dispatch!("real", "zero_status", "scaled-computable");
                self.computable_ref().zero_status()
            }
        }
    }

    /// Project the sign from certified_sign_until, discarding its proof-route receipt.
    ///
    /// None retains an unresolved result rather than zero. The supplied precision
    /// floor limits outer requests, not finer existing evidence, child guard bits,
    /// total work or memory. Shared proof/cache updates and the underlying query's
    /// interruption limitations remain; use the certificate-bearing method when the
    /// consumed proof route must be preserved.
    #[inline]
    pub fn refine_sign_until(&self, min_precision: i32) -> Option<RealSign> {
        self.certified_sign_until(min_precision).sign()
    }

    /// Try the exact sign cascade and report the route used for this query.
    ///
    /// First consume structural_facts; if it has a sign, return StructuralFacts even
    /// when that fact was retained by an earlier finer evaluation. The explicit zero-
    /// scale branch follows. Otherwise ask the unscaled basis sign_until, multiply
    /// its sign by the rational scale and report BoundedRefinement with the requested
    /// floor. Unknown records that floor, not a proof of zero or total exhaustion.
    ///
    /// The floor constrains outer refinement requests, not child guard bits, prior
    /// cached precision or total work/memory. Structural analysis and numerical
    /// refinement may publish reusable facts. No approximate-policy terminal is
    /// selected here, but this wrapper adds no abort check or cancellation receipt:
    /// interrupted underlying numerical work must not be adopted as a certified
    /// result merely because it returns a value. The caller must preserve defined
    /// input and valid uninterrupted-evaluation conditions for consumed proofs.
    #[inline]
    pub fn certified_sign_until(&self, min_precision: i32) -> CertifiedRealSign {
        let facts = self.structural_facts();
        if let Some(sign) = facts.sign {
            crate::trace_dispatch!("real", "certified_sign_until", "structural-facts");
            return CertifiedRealSign::Known {
                sign,
                certificate: RealSignCertificate::StructuralFacts,
            };
        }
        if self.rational.sign() == Sign::NoSign {
            crate::trace_dispatch!("real", "certified_sign_until", "zero-scale");
            return CertifiedRealSign::Known {
                sign: RealSign::Zero,
                certificate: RealSignCertificate::ExactZeroScale,
            };
        }
        crate::trace_dispatch!("real", "certified_sign_until", "computable-refine");
        let Some(computable_sign) = self.computable_ref().sign_until(min_precision) else {
            crate::trace_dispatch!("real", "certified_sign_until", "unknown");
            return CertifiedRealSign::Unknown { min_precision };
        };
        let Some(sign) = multiply_public_sign(
            Some(real_sign_from_num(self.rational.sign())),
            Some(computable_sign),
        ) else {
            crate::trace_dispatch!("real", "certified_sign_until", "scale-unknown");
            return CertifiedRealSign::Unknown { min_precision };
        };
        CertifiedRealSign::Known {
            sign,
            certificate: RealSignCertificate::BoundedRefinement { min_precision },
        }
    }

    /// Try to prove whether two values are equal without refining past
    /// `min_precision`.
    ///
    /// This is intentionally separate from [`PartialEq`]. `PartialEq` remains a
    /// fast structural relation, while this method can prove additional semantic
    /// equalities and inequalities by comparing exact rationals, checking cheap
    /// structural facts, and finally proving the sign of `self - other` through
    /// bounded exact-real refinement. `Unknown` means the requested refinement
    /// budget did not decide the result.
    ///
    /// The precise cascade is structural equality, exact-rational comparison,
    /// rational/proved-irrational separation, different scales over the same named
    /// basis, zero/sign/exact-magnitude separation, then the certified difference
    /// sign. The returned certificate projects the successful route; it is not bound
    /// to operand identity or policy. None/Unknown is not equality or inequality.
    /// The floor constrains outer refinement rather than child guard bits, prior
    /// cache precision, total work or memory. The underlying sign query's cancellation
    /// limitations apply; this wrapper performs no additional interruption validation.
    #[inline]
    pub fn certified_eq_until(&self, other: &Self, min_precision: i32) -> CertifiedRealEquality {
        if self == other {
            crate::trace_dispatch!("real", "certified_eq_until", "structural-equality");
            return CertifiedRealEquality::Equal {
                certificate: RealEqualityCertificate::StructuralEquality,
            };
        }

        if let (Some(left), Some(right)) = (self.exact_rational_ref(), other.exact_rational_ref()) {
            crate::trace_dispatch!("real", "certified_eq_until", "exact-rational-comparison");
            return if left == right {
                CertifiedRealEquality::Equal {
                    certificate: RealEqualityCertificate::ExactRationalComparison,
                }
            } else {
                CertifiedRealEquality::NotEqual {
                    certificate: RealEqualityCertificate::ExactRationalComparison,
                }
            };
        }

        if (self.exact_rational_ref().is_some() && other.definitely_irrational())
            || (other.exact_rational_ref().is_some() && self.definitely_irrational())
        {
            crate::trace_dispatch!(
                "real",
                "certified_eq_until",
                "irrational-rational-inequality"
            );
            return CertifiedRealEquality::NotEqual {
                certificate: RealEqualityCertificate::StructuralFacts,
            };
        }

        if self.class == other.class && !matches!(self.class, Irrational) {
            crate::trace_dispatch!(
                "real",
                "certified_eq_until",
                "same-exact-class-different-scale"
            );
            return CertifiedRealEquality::NotEqual {
                certificate: RealEqualityCertificate::StructuralFacts,
            };
        }

        let left_facts = self.structural_facts();
        let right_facts = other.structural_facts();

        match (left_facts.zero, right_facts.zero) {
            (ZeroKnowledge::Zero, ZeroKnowledge::Zero) => {
                crate::trace_dispatch!("real", "certified_eq_until", "structural-zero-equality");
                return CertifiedRealEquality::Equal {
                    certificate: RealEqualityCertificate::StructuralFacts,
                };
            }
            (ZeroKnowledge::Zero, ZeroKnowledge::NonZero)
            | (ZeroKnowledge::NonZero, ZeroKnowledge::Zero) => {
                crate::trace_dispatch!("real", "certified_eq_until", "structural-zero-inequality");
                return CertifiedRealEquality::NotEqual {
                    certificate: RealEqualityCertificate::StructuralFacts,
                };
            }
            _ => {}
        }

        if let (Some(left), Some(right)) = (left_facts.sign, right_facts.sign)
            && left != right
        {
            crate::trace_dispatch!("real", "certified_eq_until", "structural-sign-inequality");
            return CertifiedRealEquality::NotEqual {
                certificate: RealEqualityCertificate::StructuralFacts,
            };
        }

        if let (Some(left), Some(right)) = (left_facts.magnitude, right_facts.magnitude)
            && left.exact_msd
            && right.exact_msd
            && left.msd != right.msd
        {
            crate::trace_dispatch!(
                "real",
                "certified_eq_until",
                "structural-magnitude-inequality"
            );
            return CertifiedRealEquality::NotEqual {
                certificate: RealEqualityCertificate::StructuralFacts,
            };
        }

        let difference = self - other;
        match difference.certified_sign_until(min_precision) {
            CertifiedRealSign::Known {
                sign: RealSign::Zero,
                certificate,
            } => {
                crate::trace_dispatch!("real", "certified_eq_until", "difference-zero");
                CertifiedRealEquality::Equal {
                    certificate: equality_certificate_from_sign_certificate(certificate),
                }
            }
            CertifiedRealSign::Known { certificate, .. } => {
                crate::trace_dispatch!("real", "certified_eq_until", "difference-nonzero");
                CertifiedRealEquality::NotEqual {
                    certificate: equality_certificate_from_sign_certificate(certificate),
                }
            }
            CertifiedRealSign::Unknown { .. } => {
                crate::trace_dispatch!("real", "certified_eq_until", "unknown");
                CertifiedRealEquality::Unknown { min_precision }
            }
        }
    }

    /// Compare two values with a certified structural/refinement predicate.
    ///
    /// The comparison first uses representation equality and exact-rational
    /// ordering, then proves the sign of `self - other` through the same
    /// structural facts and bounded exact-real refinement used by
    /// [`Real::certified_sign_until`]. `Unknown` means the requested refinement
    /// budget did not certify an ordering; it is not an approximate equality.
    ///
    /// Before constructing a difference, operand structural facts can also prove an
    /// ordering. Returned route certificates are not source-identity or policy receipts.
    /// The precision floor bounds outer requests only, not prior finer cache evidence,
    /// child guard bits, total work or memory. Shared caches may change, and the
    /// underlying sign query's interruption limitations are not strengthened here.
    #[inline]
    pub fn certified_cmp_until(&self, other: &Self, min_precision: i32) -> CertifiedRealOrdering {
        if self == other {
            crate::trace_dispatch!("real", "certified_cmp_until", "structural-equality");
            return CertifiedRealOrdering::Known {
                ordering: Ordering::Equal,
                certificate: RealOrderingCertificate::StructuralEquality,
            };
        }

        if let (Some(left), Some(right)) = (self.exact_rational_ref(), other.exact_rational_ref()) {
            crate::trace_dispatch!("real", "certified_cmp_until", "exact-rational-comparison");
            return CertifiedRealOrdering::Known {
                ordering: left
                    .partial_cmp(right)
                    .expect("exact rationals should be comparable"),
                certificate: RealOrderingCertificate::ExactRationalComparison,
            };
        }

        let left_facts = self.structural_facts();
        let right_facts = other.structural_facts();
        if let Some(ordering) = structural_ordering_from_facts(left_facts, right_facts) {
            crate::trace_dispatch!("real", "certified_cmp_until", "structural-facts");
            return CertifiedRealOrdering::Known {
                ordering,
                certificate: RealOrderingCertificate::StructuralFacts,
            };
        }

        let difference = self - other;
        match difference.certified_sign_until(min_precision) {
            CertifiedRealSign::Known { sign, certificate } => {
                crate::trace_dispatch!("real", "certified_cmp_until", "difference-sign");
                CertifiedRealOrdering::Known {
                    ordering: ordering_from_real_sign(sign),
                    certificate: ordering_certificate_from_sign_certificate(certificate),
                }
            }
            CertifiedRealSign::Unknown { .. } => {
                crate::trace_dispatch!("real", "certified_cmp_until", "unknown");
                CertifiedRealOrdering::Unknown { min_precision }
            }
        }
    }

    /// Returns a closed rational interval certified to contain this
    /// value at the requested computable precision.
    ///
    /// A computable approximation at precision `p` is within one integer unit
    /// of `value * 2^-p`. Expanding that integer by one on both sides, restoring
    /// the dyadic scale, and multiplying by this real's exact rational scale
    /// therefore yields conservative exact bounds. This is useful for broad
    /// phases that need a cheap separation certificate but do not need the
    /// exact ordering of overlapping values.
    /// A cached sample can supply both neighboring integers directly
    /// when they fit in `i128`, even if the retained sample is wider.
    /// On a fresh kernel evaluation, fitting neighbors allow the
    /// original integer to move directly into the cache.
    /// Coarsening rounds the sample to nearest with ties toward positive
    /// infinity. Wider neighbors use arbitrary-precision arithmetic.
    /// Exact rational values retain point intervals. Bounds may have arbitrary
    /// rational denominators, including after scaling a computable value.
    ///
    /// Observing an abort flag before or after non-rational evaluation returns
    /// `None`; interrupted approximations are not certificates. These two polls
    /// are not an atomic cancellation history or a typed cancellation receipt.
    ///
    /// The rational-class point-interval path precedes the abort checks, so a flagged
    /// exact rational still succeeds. Other values check the attached flag before and
    /// after basis evaluation; no separate typed cancellation status is returned.
    /// Precision applies to the unscaled basis, so rational scaling changes width.
    /// No input precision/total-work/memory guard is imposed here; extreme shifts or
    /// child precision arithmetic can allocate heavily or panic. Inputs must be defined.
    pub fn certified_rational_interval(&self, precision: i32) -> Option<[Rational; 2]> {
        if let Some(exact) = self.exact_rational_ref() {
            return Some([exact.clone(), exact.clone()]);
        }
        if self.is_aborted() {
            return None;
        }
        let bounds = self.computable_ref().approximation_bounds(precision)?;
        Some(self.interval_from_units(bounds, precision))
    }

    /// Returns a certified rational interval using only an existing cache.
    ///
    /// Exact rationals return point intervals. Other values return `None` when
    /// the cache cannot answer the requested computable precision or evaluation
    /// is aborted. Finer cached values are rounded to the requested precision;
    /// this method never initiates numeric refinement. The exact rational scale
    /// is applied as in [`Self::certified_rational_interval`], including reversal
    /// of the interval for a negative scale.
    ///
    /// Exact rational point intervals also precede abort checks. Other values require
    /// an existing payload as well as a suitable cache; a lazy named class is not
    /// reconstructed on this path. Rational scaling/rounding can allocate despite the
    /// absence of new numerical refinement, and no total resource bound is supplied.
    pub fn cached_rational_interval(&self, precision: i32) -> Option<[Rational; 2]> {
        if let Some(exact) = self.exact_rational_ref() {
            return Some([exact.clone(), exact.clone()]);
        }
        if self.is_aborted() {
            return None;
        }
        let bounds = self.computable.as_ref()?.cached_approximation_bounds(precision)?;
        Some(self.interval_from_units(bounds, precision))
    }

    /// Restore the scale of an ordered pair of enclosing grid integers.
    ///
    /// The caller guarantees the unscaled bounds and uninterrupted
    /// evaluation. Restore the binary scale, multiply by the Real
    /// rational scale and reverse bounds if that scale is negative.
    /// A reduced scale of one returns the owned endpoints directly.
    /// This helper neither evaluates nor checks cancellation.
    ///
    /// Negative precision uses an exact power-of-two denominator. A shift
    /// below 128 needs no intermediate big-integer shift. Larger shifts
    /// and the resulting rational payloads can allocate without a local
    /// work or memory bound.
    fn interval_from_units(&self, [lower, upper]: [BigInt; 2], precision: i32) -> [Rational; 2] {
        /// Scale by `2^precision`. Construct a denominator directly from
        /// one unsigned word when possible. A shift of 128 or more needs
        /// a wider integer. Nonnegative precision shifts the numerator.
        fn scaled_integer(value: BigInt, precision: i32) -> Rational {
            if precision < 0 {
                let shift = precision.unsigned_abs();
                let denominator = match 1_u128.checked_shl(shift) {
                    Some(word) => BigUint::from(word),
                    None => BigUint::from(1_u8) << shift,
                };
                Rational::from_bigint_fraction(value, denominator)
                    .expect("a power-of-two denominator is nonzero")
            } else {
                let shift =
                    usize::try_from(precision as u32).expect("u32 precision should fit usize");
                Rational::from_bigint(value << shift)
            }
        }

        let lower = scaled_integer(lower, precision);
        let upper = scaled_integer(upper, precision);
        // Multiplication by a reduced positive unit would clone
        // each handle. Both endpoints are already owned and reduced.
        if !self.rational.is_internally_unreduced() && self.rational.is_one() {
            return [lower, upper];
        }
        let scaled_lower = &self.rational * &lower;
        let scaled_upper = &self.rational * &upper;
        if self.rational.sign() == Sign::Minus {
            [scaled_upper, scaled_lower]
        } else {
            [scaled_lower, scaled_upper]
        }
    }

    /// Returns certified bounds on the dyadic grid with spacing `2^precision`.
    ///
    /// First obtains a [`Self::certified_rational_interval`] at the same
    /// computable precision, then rounds its lower bound down and upper bound
    /// up. Thus every endpoint is dyadic even for arbitrary rational values
    /// or rationally scaled computables. This controls denominator growth in
    /// interval arithmetic; the exact value and its retained evidence stay
    /// unchanged. Only exact values on the grid can produce point intervals.
    ///
    /// The rational scale still affects the initial enclosure width; the grid
    /// spacing is not a bound on that width. Aborted evaluation returns `None`.
    ///
    /// The delegated exact-rational path can succeed even when an abort flag is set.
    /// Rounding and binary shifts may allocate, and precision is not a bound on total
    /// work or memory. This is a certified enclosure for admitted defined inputs,
    /// not a replacement for the retained exact scalar or a topology receipt.
    pub fn certified_dyadic_interval(&self, precision: i32) -> Option<[Rational; 2]> {
        let [lower, upper] = self.certified_rational_interval(precision)?;
        if lower == upper {
            return Some(lower.enclosing_dyadic_interval(precision));
        }
        Some([
            lower.enclosing_dyadic_interval(precision)[0].clone(),
            upper.enclosing_dyadic_interval(precision)[1].clone(),
        ])
    }
}

/// Real and exact-binary-float adapters for retained dyadic supporting lines.
impl crate::ExactDyadicLine2 {
    /// Retain a supporting line from caller-classified exact dyadic Real endpoints.
    ///
    /// Reads the rational scales without checking Real classes. The rational helper
    /// canonicalizes as needed and requires dyadic endpoints and differences fitting
    /// native words; None is eligibility failure, not invalid geometry. Coincident
    /// endpoints are allowed and yield a zero direction. Symbolic Reals violate the
    /// precondition even if their scales fit. No segment or source-identity proof,
    /// policy receipt or total allocation/work bound is supplied.
    pub fn from_reals(start: [&Real; 2], end: [&Real; 2]) -> Option<Self> {
        Rational::exact_dyadic_line2_from_rationals(
            start.map(|value| &value.rational),
            end.map(|value| &value.rational),
        )
    }

    /// Retain a supporting line from the exact binary values of finite f64 endpoints.
    ///
    /// NaN/infinity, overwide source values or difference/alignment failure return
    /// None without distinct causes. Signed zero is canonicalized; coincident endpoints
    /// are allowed. No segment/nondegeneracy test or approximation is performed:
    /// `0.1_f64` keeps its binary fraction, not decimal one tenth.
    pub fn from_f64(start: [f64; 2], end: [f64; 2]) -> Option<Self> {
        Rational::exact_dyadic_line2_from_f64(start, end)
    }

    /// Intersect two supporting lines using the compact determinant carrier.
    ///
    /// Second endpoints must already be exact dyadic Real values. Only rational
    /// scales are forwarded; symbolic classes are not checked.
    /// Source endpoints/differences still require native dyadic words. None combines
    /// source/intermediate ineligibility and zero determinant, including coincident
    /// or degenerate supports. No proper-crossing or segment-range test is performed;
    /// success can lie outside both segments. The retained first line is trusted.
    ///
    /// Return exact Real coordinates, preserving lazy rational reduction where available.
    /// Compact parameter materializers promote to arbitrary-size rational parts when
    /// the reduced quotient exceeds the native tier.
    /// No source-identity/selection receipt or total work, memory or cancellation bound
    /// is added by the wrapper.
    pub fn intersection_point(
        &self,
        second_start: [&Real; 2],
        second_end: [&Real; 2],
    ) -> Option<(crate::ExactDyadicLineParameters2, [Real; 2])> {
        Rational::line_intersection2_point_with_first_line(
            self,
            second_start.map(|value| &value.rational),
            second_end.map(|value| &value.rational),
        )
        .map(|(parameters, point)| (parameters, point.map(Real::new)))
    }

    /// Intersect two supporting lines using the compact determinant carrier.
    ///
    /// Second endpoints denote their exact finite binary values. Nonfinite inputs
    /// decline; no decimal rounding is performed.
    /// Source endpoints/differences still require native dyadic words. None combines
    /// source/intermediate ineligibility and zero determinant, including coincident
    /// or degenerate supports. No proper-crossing or segment-range test is performed;
    /// success can lie outside both segments. The retained first line is trusted.
    ///
    /// Return exact Real coordinates, preserving lazy rational reduction where available.
    /// Compact parameter materializers promote to arbitrary-size rational parts when
    /// the reduced quotient exceeds the native tier.
    /// No source-identity/selection receipt or total work, memory or cancellation bound
    /// is added by the wrapper.
    pub fn intersection_point_f64(
        &self,
        second_start: [f64; 2],
        second_end: [f64; 2],
    ) -> Option<(crate::ExactDyadicLineParameters2, [Real; 2])> {
        Rational::line_intersection2_point_with_first_line_exact_dyadic_f64(
            self,
            second_start,
            second_end,
        )
        .map(|(parameters, point)| (parameters, point.map(Real::new)))
    }

    /// Intersect two supporting lines using the compact determinant carrier.
    ///
    /// Second endpoints denote their exact finite binary values. Nonfinite inputs
    /// decline; no decimal rounding is performed.
    /// Source endpoints/differences still require native dyadic words. None combines
    /// source/intermediate ineligibility and zero determinant, including coincident
    /// or degenerate supports. No proper-crossing or segment-range test is performed;
    /// success can lie outside both segments. The retained first line is trusted.
    ///
    /// Return exact retained coordinates without materializing Rational/Real values.
    /// Compact parameter materializers promote to arbitrary-size rational parts when
    /// the reduced quotient exceeds the native tier.
    /// No source-identity/selection receipt or total work, memory or cancellation bound
    /// is added by the wrapper.
    pub fn retained_intersection_point_f64(
        &self,
        second_start: [f64; 2],
        second_end: [f64; 2],
    ) -> Option<(
        crate::ExactDyadicLineParameters2,
        crate::ExactDyadicLinePoint2,
    )> {
        Rational::line_intersection2_retained_point_with_first_line_exact_dyadic_f64(
            self,
            second_start,
            second_end,
        )
    }

    /// Intersect two supporting lines using the wide determinant carrier.
    ///
    /// Second endpoints must already be exact dyadic Real values. Only rational
    /// scales are forwarded; symbolic classes are not checked.
    /// Source endpoints/differences still require native dyadic words. None combines
    /// source/intermediate ineligibility and zero determinant, including coincident
    /// or degenerate supports. No proper-crossing or segment-range test is performed;
    /// success can lie outside both segments. The retained first line is trusted.
    ///
    /// Return exact Real coordinates, preserving lazy rational reduction where available.
    /// Wide parameters may require large shifted-rational allocations when materialized.
    /// No source-identity/selection receipt or total work, memory or cancellation bound
    /// is added by the wrapper.
    pub fn wide_intersection_point(
        &self,
        second_start: [&Real; 2],
        second_end: [&Real; 2],
    ) -> Option<(crate::ExactDyadicWideLineParameters2, [Real; 2])> {
        Rational::line_intersection2_point_wide_with_first_line(
            self,
            second_start.map(|value| &value.rational),
            second_end.map(|value| &value.rational),
        )
        .map(|(parameters, point)| (parameters, point.map(Real::new)))
    }

    /// Intersect two supporting lines using the wide determinant carrier.
    ///
    /// Second endpoints denote their exact finite binary values. Nonfinite inputs
    /// decline; no decimal rounding is performed.
    /// Source endpoints/differences still require native dyadic words. None combines
    /// source/intermediate ineligibility and zero determinant, including coincident
    /// or degenerate supports. No proper-crossing or segment-range test is performed;
    /// success can lie outside both segments. The retained first line is trusted.
    ///
    /// Return exact Real coordinates, preserving lazy rational reduction where available.
    /// Wide parameters may require large shifted-rational allocations when materialized.
    /// No source-identity/selection receipt or total work, memory or cancellation bound
    /// is added by the wrapper.
    pub fn wide_intersection_point_f64(
        &self,
        second_start: [f64; 2],
        second_end: [f64; 2],
    ) -> Option<(crate::ExactDyadicWideLineParameters2, [Real; 2])> {
        Rational::line_intersection2_point_wide_with_first_line_exact_dyadic_f64(
            self,
            second_start,
            second_end,
        )
        .map(|(parameters, point)| (parameters, point.map(Real::new)))
    }

    /// Intersect two supporting lines using the wide determinant carrier.
    ///
    /// Second endpoints denote their exact finite binary values. Nonfinite inputs
    /// decline; no decimal rounding is performed.
    /// Source endpoints/differences still require native dyadic words. None combines
    /// source/intermediate ineligibility and zero determinant, including coincident
    /// or degenerate supports. No proper-crossing or segment-range test is performed;
    /// success can lie outside both segments. The retained first line is trusted.
    ///
    /// Return exact retained coordinates without materializing Rational/Real values.
    /// Wide parameters may require large shifted-rational allocations when materialized.
    /// No source-identity/selection receipt or total work, memory or cancellation bound
    /// is added by the wrapper.
    pub fn wide_retained_intersection_point_f64(
        &self,
        second_start: [f64; 2],
        second_end: [f64; 2],
    ) -> Option<(
        crate::ExactDyadicWideLineParameters2,
        crate::ExactDyadicWideLinePoint2,
    )> {
        Rational::line_intersection2_retained_point_wide_with_first_line_exact_dyadic_f64(
            self,
            second_start,
            second_end,
        )
    }
}

/// Materialize compact retained line-point coordinates into exact Real scalars.
impl crate::ExactDyadicLinePoint2 {
    /// Wrap both retained exact rational coordinates as Real values.
    ///
    /// The owning carrier materializes x then y using its nonzero-denominator and
    /// sign/shift invariants; lazy rational reduction can be preserved. This does
    /// not rerun incidence or segment selection, nor add source identity. Shifted
    /// parts may allocate and have no total-work, memory or cancellation bound.
    pub fn materialize(&self) -> [Real; 2] {
        self.materialize_rationals().map(Real::new)
    }
}

/// Materialize wide retained line-point coordinates into exact Real scalars.
impl crate::ExactDyadicWideLinePoint2 {
    /// Wrap both retained exact rational coordinates as Real values.
    ///
    /// The owning carrier materializes x then y using its nonzero-denominator and
    /// sign/shift invariants; lazy rational reduction can be preserved. This does
    /// not rerun incidence or segment selection, nor add source identity. Shifted
    /// parts may allocate and have no total-work, memory or cancellation bound.
    pub fn materialize(&self) -> [Real; 2] {
        self.materialize_rationals().map(Real::new)
    }
}

/// Expose compact retained parameters as exact Real scalars, promoting quotient parts as needed.
impl crate::ExactDyadicLineParameters2 {
    /// Wrap the exact parameter on the first source supporting line as a Real.
    ///
    /// The compact quotient materializer first tries native reduced parts, then
    /// promotes the retained determinant words to the shared arbitrary-precision
    /// rational path. Nonzero shifted output requires a usize-sized shift and can
    /// allocate according to the exponent difference; no precision is discarded.
    /// No segment-range decision, source-identity receipt or total-work/memory bound
    /// is added. The fixed parameter index is valid by construction.
    pub fn materialize_first_parameter(&self) -> Real {
        Real::new(self.materialize_parameter(0))
    }

    /// Wrap the exact parameter on the second source supporting line as a Real.
    ///
    /// The compact quotient materializer first tries native reduced parts, then
    /// promotes the retained determinant words to the shared arbitrary-precision
    /// rational path. Nonzero shifted output requires a usize-sized shift and can
    /// allocate according to the exponent difference; no precision is discarded.
    /// No segment-range decision, source-identity receipt or total-work/memory bound
    /// is added. The fixed parameter index is valid by construction.
    pub fn materialize_second_parameter(&self) -> Real {
        Real::new(self.materialize_parameter(1))
    }
}

/// Expose wide retained parameters as Real scalars with unbudgeted materialization.
impl crate::ExactDyadicWideLineParameters2 {
    /// Wrap the exact parameter on the first source supporting line as a Real.
    ///
    /// The wide quotient materializer reduces arbitrary-precision rational parts.
    /// It trusts the carrier's nonzero denominator and sign/magnitude invariants;
    /// shift magnitudes must fit usize and output allocation can be large.
    /// No segment-range decision, source-identity receipt or total-work/memory bound
    /// is added. The fixed parameter index is valid by construction.
    pub fn materialize_first_parameter(&self) -> Real {
        Real::new(self.materialize_parameter(0))
    }

    /// Wrap the exact parameter on the second source supporting line as a Real.
    ///
    /// The wide quotient materializer reduces arbitrary-precision rational parts.
    /// It trusts the carrier's nonzero denominator and sign/magnitude invariants;
    /// shift magnitudes must fit usize and output allocation can be large.
    /// No segment-range decision, source-identity receipt or total-work/memory bound
    /// is added. The fixed parameter index is valid by construction.
    pub fn materialize_second_parameter(&self) -> Real {
        Real::new(self.materialize_parameter(1))
    }
}
