use std::ops::*;

/// Convert the shared arithmetic adapters' float operand to its exact binary value.
///
/// Used by addition, subtraction, multiplication and division; no decimal rounding
/// is performed, so `0.1_f64` is not the rational `1/10`.
///
/// # Panics
///
/// NaN and either infinity panic through `expect`, including in division adapters
/// whose arithmetic result is otherwise fallible. Use `Real::try_from` explicitly
/// when float validation must return a typed error. This helper does not impose a
/// total arithmetic work or allocation budget.
fn finite_f64_operand(value: f64) -> Real {
    Real::try_from(value).expect("Real arithmetic f64 operand must be finite")
}

/// Exact midpoint construction and symbolic shortcuts shared by sum and difference operators.
impl Real {
    /// Return the exact arithmetic mean of two admitted real values.
    ///
    /// The first shortcut compares symbolic bases (structural identity for opaque
    /// bases, not a general equality decision) and averages only the rational scales.
    /// A zero scale becomes canonical zero; a rational basis becomes a pure rational.
    /// Otherwise this shortcut retains the left basis and computable payload with a
    /// fresh primitive approximation cache. It does not merge operand abort signals.
    ///
    /// Next, a zero operand scales the other by one half. Mixed bases use ordinary
    /// addition followed by that exact rational scaling, preserving its recognized
    /// structure or retained graph. This avoids unnecessary graph nodes in geometry
    /// midpoints without rounding. There is no total work/memory budget or certainty
    /// receipt; cache and cancellation handling follow the selected arithmetic path.
    #[inline]
    pub fn average_pair(left: &Self, right: &Self) -> Self {
        if left.same_symbolic_basis(right) {
            crate::trace_dispatch!("real", "average_pair", "same-symbolic-basis");
            let rational = Rational::average_pair(&left.rational, &right.rational);
            if rational.sign() == Sign::NoSign {
                return Self::zero();
            }
            if left.class == One {
                return Self::new(rational);
            }
            return Self {
                rational,
                class: left.class.clone(),
                computable: left.computable.clone(),
                primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                    PrimitiveApproxCache::Empty,
                ),
            };
        }

        if left.has_zero_scale() {
            crate::trace_dispatch!("real", "average_pair", "lhs-zero");
            return right.scaled_by_rational(&rationals::HALF);
        }
        if right.has_zero_scale() {
            crate::trace_dispatch!("real", "average_pair", "rhs-zero");
            return left.scaled_by_rational(&rationals::HALF);
        }

        crate::trace_dispatch!("real", "average_pair", "mixed-symbolic-basis");
        (left + right).scaled_by_rational(&rationals::HALF)
    }

    /// Form the rational log argument `b^a * d^c` for integral coefficients.
    ///
    /// For the callers' positive logarithm bases this represents
    /// `a * ln(b) + c * ln(d)`. Checks `a` before `c`, returning `NotAnInteger`
    /// if either rational lacks an integer value; then propagates errors from the
    /// left and right rational powers in that order. Log-domain admission is the
    /// caller's responsibility, not performed here.
    ///
    /// Addition and subtraction treat any error, including a subsequent failure to
    /// construct the logarithm, as a declined shortcut and retain a generic sum.
    /// Large exponents can create large rationals: the TODO size guard is absent,
    /// and this helper has no total work, coefficient-growth or memory limit.
    fn simple_log_sum(
        a: Rational,
        b: Rational,
        c: Rational,
        d: Rational,
    ) -> Result<Rational, Problem> {
        // Simplify a*ln(b) + c*ln(d) as ln(b^a*d^c) when the coefficients are
        // integral. This keeps log-heavy algebra in lightweight Ln forms.
        let Some(a) = a.to_big_integer() else {
            return Err(Problem::NotAnInteger);
        };
        let Some(c) = c.to_big_integer() else {
            return Err(Problem::NotAnInteger);
        };
        /* TODO: Should not attempt to simplify once a, b, c, d are too big */
        let left = b.powi(a)?;
        let right = d.powi(c)?;
        Ok(left * right)
    }

    /// Attach a rational translation's operand signal to the new sum graph.
    ///
    /// If the left operand has a signal and the right has rational class `One`,
    /// attach that signal; otherwise try the symmetric case. The left case wins
    /// when both qualify. Two nonrational operands cause no attachment here, and
    /// signals are never merged. Existing signals inside child graphs are separate.
    ///
    /// Only the generic add/subtract path calls this helper, and only when at least
    /// one operand already has a signal. Keeping it out of line isolates that path;
    /// this is not a guarantee that all arithmetic branches preserve both signals.
    #[cold]
    #[inline(never)]
    fn inherit_translation_abort(left: &Real, right: &Real, sum: &mut Computable) {
        if let Some(signal) = left.abort_signal()
            && right.class == One
        {
            sum.abort(signal.clone());
        } else if let Some(signal) = right.abort_signal()
            && left.class == One
        {
            sum.abort(signal.clone());
        }
    }

    /// Try to keep a rational translation in a recognized pi/exponential class.
    ///
    /// Zero offset clones the term; zero term scale returns a pure rational offset.
    /// Otherwise extract the constant basis and existing offset, add
    /// `offset / term.rational` to that class offset, and ask the class constructor
    /// for a supported positive basis. `None` means this representation shortcut is
    /// unavailable, not that the exact sum is invalid or has exhausted resources.
    ///
    /// A constructed result keeps the term's rational scale, attaches its abort
    /// signal to the new class graph, and starts with an empty primitive cache.
    /// The offset carries no independent signal to combine. Rational arithmetic has
    /// no total work/memory budget here.
    fn try_add_rational_to_const_term(term: &Real, offset: Rational) -> Option<Real> {
        // Add rational offsets to a recognized pi/e constant without discarding
        // the symbolic certificate. This is the cheap path for facts on values
        // like pi - 3 and e - 2.
        if offset == *rationals::ZERO {
            return Some(term.clone());
        }
        if term.rational.sign() == Sign::NoSign {
            return Some(Real::new(offset));
        }
        let (pi_power, exp_power, existing_offset) = term.class.const_offset_parts()?;
        let class_offset = existing_offset + offset / &term.rational;
        let (class, computable) = Class::make_const_offset(pi_power, exp_power, class_offset)?;
        Some(Real {
            rational: term.rational.clone(),
            class,
            computable: Some(term.inherit_abort(computable)),
            primitive_approx_cache: AtomicPrimitiveApproxCache::new(PrimitiveApproxCache::Empty),
        })
    }
}

/// Construct an exact sum while borrowing the left operand.
impl<T: AsRef<Real>> Add<T> for &Real {
    /// The owned exact real produced by this operator; arithmetic retains its definition.
    type Output = Real;

    /// Add by the ordered structural shortcuts, then retain an exact sum graph.
    ///
    /// First combine equal symbolic bases, then handle left and right zero scales.
    /// Next try integral log combination, a rational right offset of a recognized
    /// constant, then the symmetric offset. An unavailable shortcut falls through.
    /// The generic path folds the left operand before the right and creates a
    /// unit-scale opaque sum; this tag does not prove irrationality.
    ///
    /// Same-basis results retain the left payload except for canonical zero or pure
    /// rational results. Zero shortcuts clone an operand; new symbolic results clear
    /// the primitive cache. Translation signal propagation is branch-specific and
    /// does not merge all operand signals. Construction is exact but has no typed
    /// total-resource exhaustion result or certainty receipt.
    fn add(self, other: T) -> Self::Output {
        let other = other.as_ref();
        if self.same_symbolic_basis(other) {
            crate::trace_dispatch!("real", "add", "same-symbolic-basis");
            // Same symbolic basis: combine only the rational scale and keep the existing
            // computable certificate.
            let rational = &self.rational + &other.rational;
            if rational.sign() == Sign::NoSign {
                return Self::Output::zero();
            }
            if self.class == One {
                return Self::Output::new(rational);
            }
            return Self::Output {
                rational,
                class: self.class.clone(),
                computable: self.computable.clone(),
                primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                    PrimitiveApproxCache::Empty,
                ),
            };
        }
        if self.has_zero_scale() {
            crate::trace_dispatch!("real", "add", "lhs-zero");
            return other.clone();
        }
        if other.has_zero_scale() {
            crate::trace_dispatch!("real", "add", "rhs-zero");
            return self.clone();
        }
        if self.class.is_ln() && other.class.is_ln() {
            // Log sums with integral coefficients can collapse to one Ln node, avoiding a
            // generic computable addition in log-heavy expressions.
            let Ln(b) = self.class.clone() else {
                unreachable!()
            };
            let Ln(d) = other.class.clone() else {
                unreachable!()
            };
            if let Ok(r) =
                Self::Output::simple_log_sum(self.rational.clone(), b, other.rational.clone(), d)
                && let Ok(simple) = Self::Output::ln_rational(r)
            {
                crate::trace_dispatch!("real", "add", "ln-combination");
                return simple;
            }
        }
        if other.class == One
            && self.class.can_take_const_offset()
            && let Some(sum) =
                Self::Output::try_add_rational_to_const_term(self, other.rational.clone())
        {
            crate::trace_dispatch!("real", "add", "rhs-rational-const-offset");
            // Preserve certified offsets such as `pi - 3` as exact structural
            // classes. This avoids paying generic addition during sign/MSD
            // predicates on almost-simple constants.
            return sum;
        }
        if self.class == One
            && other.class.can_take_const_offset()
            && let Some(sum) =
                Self::Output::try_add_rational_to_const_term(other, self.rational.clone())
        {
            crate::trace_dispatch!("real", "add", "lhs-rational-const-offset");
            return sum;
        }
        crate::trace_dispatch!("real", "add", "generic-computable");
        let left = self.fold_ref();
        let right = other.fold_ref();
        let mut computable = Computable::add(left, right);
        if self.abort_signal().is_some() || other.abort_signal().is_some() {
            Real::inherit_translation_abort(self, other, &mut computable);
        }
        Self::Output {
            rational: Rational::one(),
            class: Irrational,
            computable: Some(computable),
            primitive_approx_cache: AtomicPrimitiveApproxCache::new(PrimitiveApproxCache::Empty),
        }
    }
}

/// Forward owned addition to the borrowed implementation.
impl<T: AsRef<Real>> Add<T> for Real {
    /// The owned exact real produced by this operator; arithmetic retains its definition.
    type Output = Self;

    /// Borrow the consumed left value and delegate to exact addition with `other.as_ref()`.
    ///
    /// This preserves the borrowed implementation's shortcut order, graph construction
    /// and limitations; ownership does not select a separate in-place algorithm.
    fn add(self, other: T) -> Self {
        &self + other.as_ref()
    }
}

/// Add with an exact finite-float operand through the shared conversion adapter.
impl Add<f64> for Real {
    /// The owned exact real produced by this operator; arithmetic retains its definition.
    type Output = Self;

    /// Convert the float exactly, then add in the order of the left real and right float.
    ///
    /// The finite float denotes its binary rational value; `0.1_f64` is not `1/10`.
    /// The normal real operator supplies structural shortcuts and graph retention.
    ///
    /// # Panics
    ///
    /// NaN or either infinity panics during conversion. For typed validation, convert
    /// with `Real::try_from` before performing arithmetic.
    fn add(self, other: f64) -> Self {
        &self + &finite_f64_operand(other)
    }
}

/// Add with an exact finite-float operand through the shared conversion adapter.
impl Add<f64> for &Real {
    /// The owned exact real produced by this operator; arithmetic retains its definition.
    type Output = Real;

    /// Convert the float exactly, then add in the order of the left real and right float.
    ///
    /// The finite float denotes its binary rational value; `0.1_f64` is not `1/10`.
    /// The normal real operator supplies structural shortcuts and graph retention.
    ///
    /// # Panics
    ///
    /// NaN or either infinity panics during conversion. For typed validation, convert
    /// with `Real::try_from` before performing arithmetic.
    fn add(self, other: f64) -> Self::Output {
        self + &finite_f64_operand(other)
    }
}

/// Add with an exact finite-float operand through the shared conversion adapter.
impl Add<Real> for f64 {
    /// The owned exact real produced by this operator; arithmetic retains its definition.
    type Output = Real;

    /// Convert the float exactly, then add in the order of the left float and the owned right real.
    ///
    /// The finite float denotes its binary rational value; `0.1_f64` is not `1/10`.
    /// The normal real operator supplies structural shortcuts and graph retention.
    ///
    /// # Panics
    ///
    /// NaN or either infinity panics during conversion. For typed validation, convert
    /// with `Real::try_from` before performing arithmetic.
    fn add(self, other: Real) -> Self::Output {
        finite_f64_operand(self) + other
    }
}

/// Update a real sum, retaining a direct rational-class assignment path.
impl<T: AsRef<Real>> AddAssign<T> for Real {
    /// Add `other` to this value, using direct scale arithmetic for two rational classes.
    ///
    /// A zero result replaces the whole value with canonical zero. A nonzero rational
    /// result updates the scale and clears the primitive cache while retaining the
    /// existing class and payload. All other cases assign the ordinary borrowed sum,
    /// including its branch-specific evidence/signal handling and resource limits.
    #[inline]
    fn add_assign(&mut self, other: T) {
        let other = other.as_ref();
        if matches!(self.class, One) && matches!(other.class, One) {
            crate::trace_dispatch!("real", "add", "exact-rational-assign");
            let rational = &self.rational + &other.rational;
            if rational.sign() == Sign::NoSign {
                *self = Self::zero();
                return;
            }
            self.rational = rational;
            self.primitive_approx_cache.set(PrimitiveApproxCache::Empty);
            return;
        }
        *self = &*self + other;
    }
}

/// Assign a sum with an exact finite-float operand.
impl AddAssign<f64> for Real {
    /// Compute ordinary borrowed float addition, then replace this value.
    ///
    /// This does not use the generic assignment implementation's direct rational
    /// update path. The float is its exact binary value, not a rounded decimal.
    ///
    /// # Panics
    ///
    /// NaN or infinity panics before assignment, leaving this value unchanged.
    /// Use `Real::try_from` first when typed float rejection is required.
    fn add_assign(&mut self, other: f64) {
        *self = &*self + other;
    }
}

/// Lower iterator size hint at which sums choose streaming binary balancing.
///
/// Short-hint iterators use a left fold even if their actual length is large.
/// The hint selects a strategy, not a checked length or resource bound. Balancing
/// limits added tree depth for heterogeneous leaves, avoiding linear accumulation
/// of the two guard bits requested by each computable addition on early leaves.
/// Existing operand graphs and homogeneous-prefix work are outside that depth
/// claim; this constant is not a precision, total work or memory budget.
const BALANCED_REAL_SUM_THRESHOLD: usize = 256;

/// Insert one leaf into a streaming sum's binary-carry partial slots.
///
/// An occupied level represents an older block of leaves; combine it on the left
/// of the incoming carry and advance until a vacant slot is reached. Thus leaf
/// order is preserved while equal-sized blocks are paired. For `n` inserted
/// leaves, the slot vector grows logarithmically; the retained values and their
/// expression graphs can occupy substantially more space. This is no total
/// resource or cancellation bound, and a panicking addition need not restore
/// slots already taken from the caller's vector.
fn push_balanced_sum_partial(partials: &mut Vec<Option<Real>>, mut carry: Real) {
    let mut level = 0;
    loop {
        if level == partials.len() {
            partials.push(Some(carry));
            break;
        }
        if let Some(left) = partials[level].take() {
            carry = left + carry;
            level += 1;
        } else {
            partials[level] = Some(carry);
            break;
        }
    }
}

/// Sum owned values using a same-basis prefix followed by binary balancing.
///
/// Propagate the first input error before requesting another term or
/// combining the remaining partial sums. Empty input yields canonical zero.
/// While each value shares the current prefix's symbolic basis, assignment addition collapses it into that prefix.
/// Cancellation can change the prefix to rational zero and hence change the next
/// basis comparison. The first different basis inserts the collapsed prefix and
/// that value as leaves, then the remainder enters the binary-carry reducer.
/// Occupied slots are finally combined from largest to smallest, preserving leaf
/// order but changing parentheses relative to a left fold.
///
/// `guaranteed_len` is the iterator's lower hint, used only to reserve a number
/// of slots; actual consumption can grow that vector. Logarithmic slot storage
/// and added tree depth do not bound operand graphs, coefficient growth, total
/// work or memory. Structural simplifications, caches and signal propagation
/// follow the chosen grouping; no policy receipt or aggregate budget is returned.
fn balanced_sum_results<I, E>(mut iter: I, guaranteed_len: usize) -> Result<Real, E>
where
    I: Iterator<Item = Result<Real, E>>,
{
    let levels = usize::try_from(usize::BITS - guaranteed_len.leading_zeros())
        .expect("usize bit count fits usize");
    let mut partials: Vec<Option<Real>> = Vec::with_capacity(levels);

    // Homogeneous rational and symbolic sums collapse to one scaled value and
    // do not accumulate computable guard bits. Preserve that cheaper path even
    // for long iterators. If a distinct basis appears, the collapsed prefix is
    // already one leaf and the remainder enters the balanced reducer normally.
    let Some(first) = iter.next() else {
        return Ok(Real::zero());
    };
    let mut homogeneous_prefix = Some(first?);
    for value in iter.by_ref() {
        let value = value?;
        let prefix = homogeneous_prefix
            .as_mut()
            .expect("the homogeneous prefix exists until balancing begins");
        if prefix.same_symbolic_basis(&value) {
            *prefix += value;
            continue;
        }

        push_balanced_sum_partial(
            &mut partials,
            homogeneous_prefix
                .take()
                .expect("the first distinct basis consumes the prefix"),
        );
        push_balanced_sum_partial(&mut partials, value);
        break;
    }

    if let Some(prefix) = homogeneous_prefix {
        return Ok(prefix);
    }

    for value in iter {
        push_balanced_sum_partial(&mut partials, value?);
    }

    Ok(partials
        .into_iter()
        .rev()
        .flatten()
        .reduce(|left, right| left + right)
        .unwrap_or_else(Real::zero))
}

/// Apply the streaming reducer to infallible owned terms, preserving the
/// size hint selected by the caller. No error value can be constructed.
fn balanced_real_sum<I>(iter: I, guaranteed_len: usize) -> Real
where
    I: Iterator<Item = Real>,
{
    let Ok(total) =
        balanced_sum_results(iter.map(Ok::<_, std::convert::Infallible>), guaranteed_len);
    total
}

impl Real {
    /// Sum a finite stream of exact terms, stopping at the first input error.
    ///
    /// Return zero for an empty stream. Visit terms in order and propagate
    /// the original error without asking for another term or returning a
    /// partial sum. For example, a failed segment measurement can interrupt
    /// accumulation before the rest of the route is measured.
    ///
    /// A known upper bound below 256 permits a left fold from zero.
    /// Otherwise the reducer combines a common symbolic prefix and balances
    /// the remaining terms in traversal order, even for an unknown length.
    /// This limits the added sum depth and number of partials to logarithmic
    /// growth. Grouping can affect representation, cancellation signals and
    /// subsequent bounded decisions. Operand graphs, coefficient sizes,
    /// total work and memory have no aggregate budget here.
    ///
    /// ```
    /// use hyperreal::Real;
    ///
    /// let terms = [Ok(Real::one()), Err("missing length")];
    /// assert_eq!(Real::sum_results(terms), Err("missing length"));
    /// ```
    pub fn sum_results<E>(values: impl IntoIterator<Item = Result<Self, E>>) -> Result<Self, E> {
        let mut iter = values.into_iter();
        let (lower, upper) = iter.size_hint();
        if upper.is_some_and(|n| n < BALANCED_REAL_SUM_THRESHOLD) {
            return iter.try_fold(Self::zero(), |sum, term| Ok(sum + term?));
        }
        balanced_sum_results(iter, lower)
    }
}

/// Consume owned values with the strategy selected by the initial lower hint.
///
/// Below `BALANCED_REAL_SUM_THRESHOLD`, fold left from exact zero; otherwise use
/// the balanced reducer, including its same-basis prefix shortcut. An unknown or
/// small lower hint keeps even a long iterator on the left-fold path. Both paths
/// retain exact arithmetic definitions and return zero for empty input, but can
/// produce different representations and cache/dispatch histories. Neither path
/// adds a total work, memory or cancellation contract to the operand arithmetic.
fn real_sum<I>(iter: I) -> Real
where
    I: Iterator<Item = Real>,
{
    let guaranteed_len = iter.size_hint().0;
    if guaranteed_len < BALANCED_REAL_SUM_THRESHOLD {
        return iter.fold(Real::zero(), |sum, value| sum + value);
    }
    balanced_real_sum(iter, guaranteed_len)
}

/// Sum borrowed values without cloning each input before a short-hint fold.
///
/// The initial lower hint selects the same threshold as the owned reducer.
/// The left fold passes references directly to addition, which can itself clone
/// payloads. The balanced path clones inputs lazily into owned leaves; it does
/// not materialize the entire iterator first. Empty input returns canonical zero.
/// Exact meaning is retained, with grouping-dependent structure, caches and
/// signals and no total resource bound.
fn real_sum_borrowed<'a, I>(iter: I) -> Real
where
    I: Iterator<Item = &'a Real>,
{
    let guaranteed_len = iter.size_hint().0;
    if guaranteed_len < BALANCED_REAL_SUM_THRESHOLD {
        return iter.fold(Real::zero(), |sum, value| sum + value);
    }
    balanced_real_sum(iter.cloned(), guaranteed_len)
}

/// Collect owned reals through the adaptive exact sum reducer.
impl std::iter::Sum for Real {
    /// Sum owned inputs, selecting left folding or balancing from the initial lower size hint.
    ///
    /// Empty input is zero. The balanced path first collapses a same-basis prefix;
    /// retained graphs, coefficient growth and total work remain unbounded here.
    fn sum<I: Iterator<Item = Self>>(iter: I) -> Self {
        real_sum(iter)
    }
}

/// Collect borrowed reals through the adaptive exact sum reducer.
impl<'a> std::iter::Sum<&'a Real> for Real {
    /// Sum references, cloning input leaves only if the lower hint selects balancing.
    ///
    /// Short-hint folds borrow inputs directly; additions may still clone payloads.
    /// Empty input is zero, and the reducer provides no total resource budget.
    fn sum<I: Iterator<Item = &'a Real>>(iter: I) -> Self {
        real_sum_borrowed(iter)
    }
}

/// Negate an owned real by changing its rational scale.
impl Neg for Real {
    /// The owned exact real produced by this operator; arithmetic retains its definition.
    type Output = Self;

    /// Reverse the rational scale and clear the primitive approximation cache.
    ///
    /// The symbolic class and computable payload, including any attached signal,
    /// remain in place. This does not perform a sign decision or graph negation.
    /// Canonical zero and both unit scales use static storage. Other shared
    /// scales can require a new rational owner and integer limbs.
    #[inline]
    fn neg(mut self) -> Self {
        self.rational = -self.rational;
        self.primitive_approx_cache.set(PrimitiveApproxCache::Empty);
        self
    }
}

/// Negate a borrowed real while retaining its exact symbolic basis.
impl Neg for &Real {
    /// The owned exact real produced by this operator; arithmetic retains its definition.
    type Output = Real;

    /// Build a pure rational negation directly when no computable payload is present.
    ///
    /// Otherwise clone the value, negate its rational scale and clear its primitive
    /// approximation cache. The class and cloned payload retain their basis and
    /// signal; no sign decision or new computable negation node is needed.
    /// Borrowing a canonical unit reuses its static opposite. Other rational
    /// scales may allocate even when the symbolic basis is already shared.
    #[inline]
    fn neg(self) -> Self::Output {
        if matches!(self.class, One) && self.computable.is_none() {
            return Real {
                rational: -&self.rational,
                class: One,
                computable: None,
                primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                    PrimitiveApproxCache::Empty,
                ),
            };
        }
        let mut ret = self.clone();
        ret.rational = -ret.rational;
        ret.primitive_approx_cache.set(PrimitiveApproxCache::Empty);
        ret
    }
}

/// Construct an exact difference while borrowing the left operand.
impl<T: AsRef<Real>> Sub<T> for &Real {
    /// The owned exact real produced by this operator; arithmetic retains its definition.
    type Output = Real;

    /// Subtract by structural shortcuts in their defined order.
    ///
    /// Combine equal bases first, then recognize cached `pi - 3` and `3 - pi`,
    /// then handle right zero and left zero. Next try integral log combination with
    /// the right scale negated, a rational right constant-offset shortcut, then the
    /// symmetric offset followed by negation. Failed optimizations fall through.
    /// The generic path folds the left operand before negating the right folded
    /// graph, then adds them as a unit-scale opaque result.
    ///
    /// Same-basis results keep the left payload except for pure rational or zero
    /// results; zero shortcuts reuse an operand via cloning or negation. Newly built
    /// symbolic results clear primitive caches. Signals follow each chosen branch,
    /// without a universal merge, and opaque does not mean proved irrational.
    /// There is no total-resource exhaustion result or policy certainty receipt.
    fn sub(self, other: T) -> Self::Output {
        let other = other.as_ref();
        if self.same_symbolic_basis(other) {
            crate::trace_dispatch!("real", "sub", "same-symbolic-basis");
            // Same symbolic basis subtraction mirrors addition: update the scale only.
            let rational = &self.rational - &other.rational;
            if rational.sign() == Sign::NoSign {
                return Self::Output::zero();
            }
            if self.class == One {
                return Self::Output::new(rational);
            }
            return Self::Output {
                rational,
                class: self.class.clone(),
                computable: self.computable.clone(),
                primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                    PrimitiveApproxCache::Empty,
                ),
            };
        }
        if self.class == Pi
            && self.rational.is_one()
            && other.class == One
            && other.rational == *rationals::THREE
        {
            crate::trace_dispatch!("real", "sub", "cached-pi-minus-three");
            return constants::pi_minus_three(self);
        }
        if self.class == One
            && self.rational == *rationals::THREE
            && other.class == Pi
            && other.rational.is_one()
        {
            crate::trace_dispatch!("real", "sub", "cached-three-minus-pi");
            return -constants::pi_minus_three(other);
        }
        if other.has_zero_scale() {
            crate::trace_dispatch!("real", "sub", "rhs-zero");
            return self.clone();
        }
        if self.has_zero_scale() {
            crate::trace_dispatch!("real", "sub", "lhs-zero");
            return -other;
        }
        if self.class.is_ln() && other.class.is_ln() {
            // Log differences use the same ln-product simplifier with a negated
            // coefficient for the right-hand term.
            let Ln(b) = self.class.clone() else {
                unreachable!()
            };
            let Ln(d) = other.class.clone() else {
                unreachable!()
            };
            if let Ok(r) =
                Self::Output::simple_log_sum(self.rational.clone(), b, -other.rational.clone(), d)
                && let Ok(simple) = Self::Output::ln_rational(r)
            {
                crate::trace_dispatch!("real", "sub", "ln-combination");
                return simple;
            }
        }
        if other.class == One
            && self.class.can_take_const_offset()
            && let Some(difference) =
                Self::Output::try_add_rational_to_const_term(self, -other.rational.clone())
        {
            crate::trace_dispatch!("real", "sub", "rhs-rational-const-offset");
            return difference;
        }
        if self.class == One
            && other.class.can_take_const_offset()
            && let Some(difference) =
                Self::Output::try_add_rational_to_const_term(other, -self.rational.clone())
        {
            crate::trace_dispatch!("real", "sub", "lhs-rational-const-offset");
            return -difference;
        }
        crate::trace_dispatch!("real", "sub", "generic-computable");
        let left = self.fold_ref();
        let right = other.fold_ref().negate();
        let mut computable = Computable::add(left, right);
        if self.abort_signal().is_some() || other.abort_signal().is_some() {
            Real::inherit_translation_abort(self, other, &mut computable);
        }
        Self::Output {
            rational: Rational::one(),
            class: Irrational,
            computable: Some(computable),
            primitive_approx_cache: AtomicPrimitiveApproxCache::new(PrimitiveApproxCache::Empty),
        }
    }
}

/// Forward owned subtraction to the borrowed implementation.
impl<T: AsRef<Real>> Sub<T> for Real {
    /// The owned exact real produced by this operator; arithmetic retains its definition.
    type Output = Self;

    /// Borrow the consumed left value and delegate to exact subtraction with `other.as_ref()`.
    ///
    /// Operand order, structural shortcuts and graph/cache limitations are those of
    /// the borrowed implementation; no separate in-place algorithm is selected.
    fn sub(self, other: T) -> Self {
        &self - other.as_ref()
    }
}

/// Subtract with an exact finite-float operand through the shared conversion adapter.
impl Sub<f64> for Real {
    /// The owned exact real produced by this operator; arithmetic retains its definition.
    type Output = Self;

    /// Convert the float exactly, then subtract in the order of the left real and right float.
    ///
    /// The finite float denotes its binary rational value; `0.1_f64` is not `1/10`.
    /// The normal real operator supplies structural shortcuts and graph retention.
    ///
    /// # Panics
    ///
    /// NaN or either infinity panics during conversion. For typed validation, convert
    /// with `Real::try_from` before performing arithmetic.
    fn sub(self, other: f64) -> Self {
        &self - &finite_f64_operand(other)
    }
}

/// Subtract with an exact finite-float operand through the shared conversion adapter.
impl Sub<f64> for &Real {
    /// The owned exact real produced by this operator; arithmetic retains its definition.
    type Output = Real;

    /// Convert the float exactly, then subtract in the order of the left real and right float.
    ///
    /// The finite float denotes its binary rational value; `0.1_f64` is not `1/10`.
    /// The normal real operator supplies structural shortcuts and graph retention.
    ///
    /// # Panics
    ///
    /// NaN or either infinity panics during conversion. For typed validation, convert
    /// with `Real::try_from` before performing arithmetic.
    fn sub(self, other: f64) -> Self::Output {
        self - &finite_f64_operand(other)
    }
}

/// Subtract with an exact finite-float operand through the shared conversion adapter.
impl Sub<Real> for f64 {
    /// The owned exact real produced by this operator; arithmetic retains its definition.
    type Output = Real;

    /// Convert the float exactly, then subtract in the order of the left float and the owned right real.
    ///
    /// The finite float denotes its binary rational value; `0.1_f64` is not `1/10`.
    /// The normal real operator supplies structural shortcuts and graph retention.
    ///
    /// # Panics
    ///
    /// NaN or either infinity panics during conversion. For typed validation, convert
    /// with `Real::try_from` before performing arithmetic.
    fn sub(self, other: Real) -> Self::Output {
        finite_f64_operand(self) - other
    }
}

/// Update a real difference, retaining a direct rational-class assignment path.
impl<T: AsRef<Real>> SubAssign<T> for Real {
    /// Subtract `other`, using direct scale arithmetic when both classes are rational.
    ///
    /// Zero replaces the whole value with canonical zero. Otherwise this rational
    /// path updates the scale and clears the primitive cache, retaining the existing
    /// class and payload. Other cases assign the ordinary borrowed difference with
    /// its shortcut order, signal behavior and lack of a total resource bound.
    #[inline]
    fn sub_assign(&mut self, other: T) {
        let other = other.as_ref();
        if matches!(self.class, One) && matches!(other.class, One) {
            crate::trace_dispatch!("real", "sub", "exact-rational-assign");
            let rational = &self.rational - &other.rational;
            if rational.sign() == Sign::NoSign {
                *self = Self::zero();
                return;
            }
            self.rational = rational;
            self.primitive_approx_cache.set(PrimitiveApproxCache::Empty);
            return;
        }
        *self = &*self - other;
    }
}

/// Assign a difference with an exact finite-float operand.
impl SubAssign<f64> for Real {
    /// Compute ordinary borrowed float subtraction, then replace this value.
    ///
    /// This does not use the generic assignment implementation's direct rational
    /// update path. The float is its exact binary value, not a rounded decimal.
    ///
    /// # Panics
    ///
    /// NaN or infinity panics before assignment, leaving this value unchanged.
    /// Use `Real::try_from` first when typed float rejection is required.
    fn sub_assign(&mut self, other: f64) {
        *self = &*self - other;
    }
}

/// Preserve recognized rational-root products for the multiplication class table.
impl Real {
    /// Construct `sqrt(x) * sqrt(y)` for admitted nonnegative rational radicands.
    ///
    /// The multiplication class table supplies valid root bases; this helper does
    /// not check negative inputs and must not serve as root-domain admission.
    /// Equal bases collapse to `x`. The pair two/three in either order uses the
    /// direct `sqrt(6)` construction. Otherwise multiply radicands, return exact
    /// zero for zero product, and extract rational square factors. A residual one
    /// becomes rational; other residuals keep a scaled `Sqrt` class and exact graph.
    ///
    /// Square extraction is partial, so the residual need not be globally squarefree
    /// or a unique normal form despite the graph constructor's name. No input abort
    /// signals are available to transport from these rational bases. Every result
    /// starts with an empty primitive cache; there is no total work/memory budget.
    fn multiply_sqrts<T: AsRef<Rational>>(x: T, y: T) -> Self {
        let x = x.as_ref();
        let y = y.as_ref();
        if x == y {
            // sqrt(x)*sqrt(x) collapses to the exact rational x, eliminating an
            // otherwise expensive symbolic-irrational product.
            Self {
                rational: x.clone(),
                class: One,
                computable: None,
                primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                    PrimitiveApproxCache::Empty,
                ),
            }
        } else if matches!(
            (x.to_integer_i64(), y.to_integer_i64()),
            (Some(2), Some(3)) | (Some(3), Some(2))
        ) {
            // sqrt(2)*sqrt(3) is common enough in trig-derived matrices to keep
            // as sqrt(6) without running the general square-extraction code.
            // The small-integer test is structural and allocation-light; the
            // general path still handles arbitrary radicands exactly when this
            // cheap certificate does not apply.
            Self {
                rational: Rational::one(),
                class: Sqrt(rationals::SIX.clone()),
                computable: Some(Computable::sqrt_rational(rationals::SIX.clone())),
                primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                    PrimitiveApproxCache::Empty,
                ),
            }
        } else {
            let product = x * y;
            if product == *rationals::ZERO {
                return Self {
                    rational: product,
                    class: One,
                    computable: None,
                    primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                        PrimitiveApproxCache::Empty,
                    ),
                };
            }
            let (a, b) = product.extract_square_reduced();
            if b.is_one() {
                // The product contains a full square, so return only the exact
                // rational factor and keep subsequent sign/equality checks cheap.
                return Self {
                    rational: a,
                    class: One,
                    computable: None,
                    primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                        PrimitiveApproxCache::Empty,
                    ),
                };
            }
            Self {
                rational: a,
                class: Sqrt(b.clone()),
                computable: Some(Computable::sqrt_squarefree_rational(b)),
                primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                    PrimitiveApproxCache::Empty,
                ),
            }
        }
    }
}
