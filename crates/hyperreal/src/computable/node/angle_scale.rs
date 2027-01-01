/// Contributions to one angle coefficient, each stored as (binary shift,
/// signed rational multiplier). The projection never expands a power of
/// two just to bridge an unbounded exponent gap.
#[derive(Default)]
struct AngleWeight {
    /// Repeated exponents and opposite contributions are allowed.
    parts: Vec<(i64, Rational)>,
}

/// Clear denominators once for the whole sum. This bounds the cost of
/// exponent gaps, but the common denominator itself may still be large.
impl AngleWeight {
    /// Carry a signed integer to a higher binary place exactly. A nonzero
    /// discarded bit cannot be cancelled by any digit at or above that place.
    fn carry(value: BigInt, gap: u64) -> Option<BigInt> {
        if value.is_zero() {
            return Some(value);
        }
        (value.trailing_zeros()? >= gap).then(|| value >> gap)
    }

    /// Recover a dyadic atan weight, or a π multiplier modulo two.
    /// Work on the finest grid allowed by the tower, with one extra
    /// fractional bit for π because the initial units are quarter turns.
    /// Divide the integer digits by their common scale only at the end.
    fn resolve(mut self, pi: bool) -> Option<Rational> {
        use num::Integer;
        if self.parts.is_empty() {
            return Some(Rational::zero());
        }
        let bits = RADICAL_TOWER_MAX_GENERATORS as u64 + u64::from(pi);
        self.parts.sort_unstable_by_key(|(shift, _)| *shift);
        let one = Rational::one();
        let coefficients: Vec<_> = std::iter::once(&one)
            .chain(self.parts.iter().map(|(_, c)| c))
            .collect();
        let mut digits = Rational::clear_common_denominator_slice(&coefficients);
        let scale = digits.next()?.to_big_integer()?;
        let mut low = BigInt::zero();
        let mut place = (self.parts[0].0 + bits as i64).min(0);
        let mut upper = Vec::new();
        for ((shift, _), digit) in self.parts.iter().zip(digits) {
            let e = shift + bits as i64;
            let n = digit.to_big_integer()?;
            if e < 0 {
                low = Self::carry(low, (e - place) as u64)? + n;
                place = e;
            } else {
                upper.push((e as u64, n));
            }
        }
        low = Self::carry(low, place.unsigned_abs())?;
        let numerator = if pi {
            // Reduce only full turns of the FINAL angle. Working modulo
            // 2^(bits+1) * scale keeps odd denominators until they cancel.
            let modulus = &scale << (bits + 1);
            for (e, n) in upper {
                if scale.is_one() && e > bits {
                    continue;
                }
                if e <= bits {
                    low += n << e;
                } else {
                    low += n * BigInt::from(2).modpow(&BigInt::from(e), &modulus);
                }
            }
            low.mod_floor(&modulus)
        } else {
            // At this grid any admissible numerator is smaller than
            // scale * 2^(256 + bits). A high part aligned to the next
            // digit must fit that bound plus the sum of all remaining
            // digit magnitudes, since each remaining exponent is lower
            // or equal. Check before shifting, including at position zero.
            let tail = upper.iter().fold(low.abs(), |sum, (_, n)| sum + n.abs());
            let bound = tail + (&scale << (AtanRotation::MAX_WEIGHT_BITS + bits));
            let mut high = BigInt::zero();
            let mut last = upper.last().map_or(0, |(e, _)| *e);
            for (e, n) in upper.into_iter().rev().chain(std::iter::once((0, low))) {
                let gap = last - e;
                if !high.is_zero() {
                    if high.bits().checked_add(gap)? > bound.bits() {
                        return None;
                    }
                    high <<= gap;
                }
                high += n;
                last = e;
            }
            high
        };
        let (weight, remainder) = numerator.div_rem(&scale);
        if !remainder.is_zero() || (!pi && weight.bits() > AtanRotation::MAX_WEIGHT_BITS + bits) {
            return None;
        }
        Rational::from_bigint_fraction(weight, BigUint::one() << bits).ok()
    }
}

/// Sparse projection of a linear angle with a large retained binary shift.
/// The original graph and any stop handles stay with the caller. Only
/// the temporary π coefficient may be reduced modulo a full turn.
#[derive(Default)]
struct ScaledAngle {
    /// Constant translation in radians. It must cancel exactly.
    translation: AngleWeight,
    /// Signed multiple of π, including twice the weight of each τ.
    pi: AngleWeight,
    /// Weights keyed by structurally equal principal atan operands.
    atoms: Vec<(Computable, AngleWeight)>,
}

/// Keep ordinary angles on the Laurent path. The sparse reader handles
/// addition, negation, offsets, scaled rational products and three-term
/// linear combinations of rational, π, τ and atan leaves. Other forms
/// and traversals outside its limits retain the existing reader's costs.
impl ScaledAngle {
    /// Inspect linear arithmetic only. Limit the scan and the subsequent
    /// collection separately, charging repeated visits even on a shared DAG.
    /// On retry, skip already scanned allocations at the same depth.
    fn has_large_shift(
        value: &Computable,
        depth: usize,
        left: &mut usize,
        first: &mut impl FnMut(&Computable, usize) -> bool,
    ) -> bool {
        if depth == 0 || *left == 0 || !first(value, depth) {
            return false;
        }
        *left -= 1;
        let mut visit = |v| Self::has_large_shift(v, depth - 1, left, first);
        match &value.internal.approximation {
            Approximation::Offset(v, n) => {
                u64::from(n.unsigned_abs()) >= AtanRotation::MAX_WEIGHT_BITS || visit(v)
            }
            Approximation::Negate(v) => visit(v),
            Approximation::Multiply(a, b) | Approximation::Add(a, b) => visit(a) || visit(b),
            Approximation::LinearCombination3(c) => c.coefficients.iter().any(visit),
            _ => false,
        }
    }

    /// Peel binary shifts and negations from a rational factor on
    /// either side of a product. Failed inspections also spend visits.
    fn rational_factor(
        mut value: &Computable,
        depth: usize,
        left: &mut usize,
    ) -> Option<(i64, Rational)> {
        let mut shift = 0;
        let mut negative = false;
        for _ in 0..depth {
            *left = left.checked_sub(1)?;
            match &value.internal.approximation {
                Approximation::Offset(v, n) => {
                    shift += i64::from(*n);
                    value = v;
                }
                Approximation::Negate(v) => {
                    negative = !negative;
                    value = v;
                }
                _ => {
                    let q = value.exact_rational()?;
                    return Some((shift, if negative { -q } else { q }));
                }
            }
        }
        None
    }

    /// Expand one linear node in source order. Pass each child its
    /// accumulated shift and multiplier, sharing the visit counter with
    /// all scalar inspections. Return the unconsumed multiplier for
    /// a leaf and no multiplier for a completed branch.
    /// An outer None declines the entire projection.
    fn expand<'a>(
        value: &'a Computable,
        shift: i64,
        factor: Rational,
        depth: usize,
        left: &mut usize,
        mut visit: impl FnMut(&'a Computable, i64, Rational, &mut usize) -> Option<()>,
    ) -> Option<Option<Rational>> {
        if depth == 0 || *left == 0 {
            return None;
        }
        *left -= 1;
        match &value.internal.approximation {
            Approximation::Offset(v, n) => visit(v, shift + i64::from(*n), factor, left)?,
            Approximation::Negate(v) => visit(v, shift, -factor, left)?,
            Approximation::Add(a, b) => {
                visit(a, shift, factor.clone(), left)?;
                visit(b, shift, factor, left)?;
            }
            Approximation::Multiply(a, b) => {
                for (scalar, angle) in [(a, b), (b, a)] {
                    if let Some((n, c)) = Self::rational_factor(scalar, depth - 1, left) {
                        visit(angle, shift + n, factor * c, left)?;
                        return Some(None);
                    }
                }
                return None;
            }
            Approximation::LinearCombination3(c) => {
                for (v, q) in c.coefficients.iter().zip(&c.values) {
                    visit(v, shift, &factor * q, left)?;
                }
            }
            _ => return Some(Some(factor)),
        }
        Some(None)
    }

    /// Append one weighted leaf. Allocation identity never decides
    /// whether independently retained atan operands denote the same term.
    fn leaf(&mut self, value: &Computable, shift: i64, factor: Rational) -> Option<()> {
        match &value.internal.approximation {
            Approximation::Constant(SharedConstant::Pi | SharedConstant::Tau) => {
                let tau = value.shared_constant_kind() == Some(SharedConstant::Tau);
                self.pi.parts.push((shift + i64::from(tau), factor));
                Some(())
            }
            _ => {
                if let Some(q) = value.exact_rational() {
                    self.translation.parts.push((shift, factor * q));
                } else {
                    let operand = value.atan_argument()?;
                    let index = self
                        .atoms
                        .iter()
                        .position(|(v, _)| Computable::internal_structural_eq(v, &operand))
                        .unwrap_or_else(|| {
                            self.atoms.push((operand, AngleWeight::default()));
                            self.atoms.len() - 1
                        });
                    self.atoms[index].1.parts.push((shift, factor));
                }
                Some(())
            }
        }
    }

    /// Distribute scales directly when the ordinary visit allowance suffices.
    /// Keep this traversal allocation-free apart from the terms and arithmetic.
    fn collect(
        &mut self,
        value: &Computable,
        shift: i64,
        factor: Rational,
        depth: usize,
        left: &mut usize,
    ) -> Option<()> {
        if let Some(weight) = Self::expand(value, shift, factor, depth, left, |v, s, c, left| {
            self.collect(v, s, c, depth - 1, left)
        })? {
            self.leaf(value, shift, weight)?;
        }
        Some(())
    }

    /// Retry an exhausted traversal on the shared graph. Record one
    /// linear equation per allocation, incoming shift and remaining
    /// depth. Different depths must satisfy the descent limit separately.
    /// The new 512 charges cover these states and scalar inspections.
    /// Each state emits at most three edges. No exponent is expanded.
    ///
    /// Reverse postorder places every parent before its children. Sum
    /// incoming rational weights before distributing the result, including
    /// repeated edges from one parent. Finally consume leaves in order of
    /// first discovery to preserve the original order of atan operands.
    /// All indices refer to this query's live graph. Coefficient growth,
    /// structural comparisons and nested domain checks have separate costs.
    fn read_shared(value: &Computable) -> Option<Self> {
        let mut graph = AngleGraph::default();
        let mut left = MAX_PI_LAURENT_NORMAL_FORM_NODES;
        let root = graph.visit(value, 0, AtanRotation::MAX_DEPTH, &mut left)?;
        let mut weights = vec![Rational::zero(); graph.indices.len()];
        weights[root] = Rational::one();
        for (parent, child, scale) in graph.edges.into_iter().rev() {
            let contribution = &weights[parent] * scale;
            weights[child] = &weights[child] + contribution;
        }
        let mut result = Self::default();
        for (index, leaf, shift) in graph.leaves {
            result.leaf(leaf, shift, weights[index].clone())?;
        }
        Some(result)
    }

    /// Select the projection for a recognized linear graph with a
    /// large shift. Retry only an exhausted scan or collection with
    /// sharing. Ordinary angles keep the Laurent path. Once selected,
    /// a failed coefficient check must not retry dense expansion.
    fn read(value: &Computable) -> Option<Self> {
        let depth = AtanRotation::MAX_DEPTH;
        let mut left = MAX_PI_LAURENT_NORMAL_FORM_NODES;
        if Self::has_large_shift(value, depth, &mut left, &mut |_, _| true) {
            let mut result = Self::default();
            left = MAX_PI_LAURENT_NORMAL_FORM_NODES;
            if result
                .collect(value, 0, Rational::one(), depth, &mut left)
                .is_some()
            {
                return Some(result);
            }
            if left != 0 {
                return None;
            }
        } else {
            if left != 0 {
                return None;
            }
            let mut seen = HashSet::new();
            left = MAX_PI_LAURENT_NORMAL_FORM_NODES;
            if !Self::has_large_shift(value, depth, &mut left, &mut |v, d| {
                seen.insert((Arc::as_ptr(&v.internal), d))
            }) {
                return None;
            }
        }
        Self::read_shared(value)
    }

    /// Supply the same grouped operands and dyadic weights as ordinary
    /// angle recognition. An empty atom list permits the pure π test.
    fn resolve(self) -> Option<(Rational, RadicalCoefficient)> {
        if !self.translation.resolve(false)?.is_zero() {
            return None;
        }
        let mut terms = RadicalCoefficient::rational(Rational::zero());
        for (operand, weight) in self.atoms {
            terms.insert_atom(operand, weight.resolve(false)?);
        }
        Some((self.pi.resolve(true)?, terms))
    }
}

/// Sparse angle dependencies for one retry. Borrowed nodes stay alive
/// throughout the walk. Separate edges preserve repeated contributions
/// even when the corresponding child needs only one expansion.
#[derive(Default)]
struct AngleGraph<'a> {
    /// Allocation, accumulated shift and remaining depth map to a weight slot.
    indices: std::collections::HashMap<(*const Node, i64, usize), usize>,
    /// Parent slot, child slot and local rational multiplier. Each edge
    /// follows every outgoing edge of its child, including on a memo hit.
    edges: Vec<(usize, usize, Rational)>,
    /// Slot, source and accumulated shift in first-visit order.
    leaves: Vec<(usize, &'a Computable, i64)>,
}

impl<'a> AngleGraph<'a> {
    /// Reuse a completed state or charge its expansion. Depth strictly
    /// decreases on descent, so a pending state cannot be visited again.
    /// A failed visit invalidates the entire temporary graph.
    fn visit(
        &mut self,
        value: &'a Computable,
        shift: i64,
        depth: usize,
        left: &mut usize,
    ) -> Option<usize> {
        let key = (Arc::as_ptr(&value.internal), shift, depth);
        if let Some(&index) = self.indices.get(&key) {
            return Some(index);
        }
        let index = self.indices.len();
        self.indices.insert(key, index);
        let leaf = ScaledAngle::expand(
            value,
            shift,
            Rational::one(),
            depth,
            left,
            |v, s, c, left| {
                let child = self.visit(v, s, depth - 1, left)?;
                self.edges.push((index, child, c));
                Some(())
            },
        )?;
        if leaf.is_some() {
            self.leaves.push((index, value, shift));
        }
        Some(index)
    }
}
