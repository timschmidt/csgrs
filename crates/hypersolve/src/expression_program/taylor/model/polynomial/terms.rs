//! Accumulate exact coefficients in graph order and publish canonical rows.
use super::*;
use crate::root_isolation::copy_row;

/// Only positive exponents occur, with each source symbol listed at most once.
type Powers = Vec<(SymbolId, usize)>;

/// Exact coefficients keyed by sparse powers in lexicographic order.
///
/// A key lists distinct symbols in increasing order with positive exponents.
/// The empty key denotes the constant. Zero coefficients may remain after
/// cancellation. Iteration and lookup borrow the retained proof without
/// evaluating scalars or allocating temporary keys.
#[derive(Clone, PartialEq)]
pub struct TaylorPolynomialTerms {
    /// Unique monomials, sorted only after all contributions have been summed.
    rows: Vec<(Powers, Real)>,
}
impl TaylorPolynomialTerms {
    /// Number of represented monomials, including explicit zeros.
    pub fn len(&self) -> usize {
        self.rows.len()
    }
    /// Whether the row has no entries. A nonempty row can still sum to zero.
    pub fn is_empty(&self) -> bool {
        self.rows.is_empty()
    }
    /// Find an exact key. An absent or noncanonical key returns `None`.
    pub fn get(&self, powers: &[(SymbolId, usize)]) -> Option<&Real> {
        self.rows
            .binary_search_by(|(p, _)| p.as_slice().cmp(powers))
            .ok()
            .map(|i| &self.rows[i].1)
    }
    /// Visit every key and coefficient in canonical order, including zeros.
    pub fn iter(&self) -> impl ExactSizeIterator<Item = (&[(SymbolId, usize)], &Real)> {
        self.rows.iter().map(|(p, c)| (p.as_slice(), c))
    }
}
impl fmt::Debug for TaylorPolynomialTerms {
    /// Show each key with its coefficient in the same order used for bounds.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_map().entries(self.iter()).finish()
    }
}

/// Keep small products contiguous. Ordered copies can append indefinitely.
/// Index larger unordered convolutions to avoid quadratic row movement.
pub(super) enum Accumulator {
    /// Sorted unique keys, usually already supplied in this order.
    Ordered(
        /// Partial sums for the keys seen so far.
        Vec<(Powers, Real)>,
    ),
    /// Temporary lookup for a wide row with interleaved contributions.
    Indexed(
        /// Values are combined as encountered, independently of bucket order.
        HashMap<Powers, Real>,
    ),
}
impl Accumulator {
    /// Publish indexed rows only after reserving their final storage.
    /// Sorting distinct keys cannot reorder additions to any coefficient.
    pub(super) fn finish(self) -> Result<TaylorPolynomialTerms, ExpressionError> {
        let rows = match self {
            Self::Ordered(rows) => rows,
            Self::Indexed(index) => {
                let mut rows = graph_row(index.len())?;
                rows.extend(index);
                rows.sort_unstable_by(|a, b| a.0.cmp(&b.0));
                rows
            }
        };
        Ok(TaylorPolynomialTerms { rows })
    }
}

impl Context<'_> {
    /// Reserve a known minimum number of distinct keys within this stage.
    /// Each still needs at least two entries and a visit before publication.
    /// Insertion charges the actual powers and coefficient in traversal order.
    pub(super) fn accumulator(&self, minimum: usize) -> Result<Accumulator, ExpressionError> {
        let available = self.graph.max_entries.saturating_sub(self.entries) / 2;
        let capacity = minimum.min(available).min(self.graph.remaining_work() / 3);
        Ok(Accumulator::Ordered(graph_row(capacity)?))
    }

    /// Combine one contribution in traversal order. Only a distinct monomial
    /// consumes storage for another key, coefficient and sparse powers.
    pub(super) fn insert(
        &mut self,
        terms: &mut Accumulator,
        powers: &[(SymbolId, usize)],
        coefficient: Real,
    ) -> Result<(), TaylorPolynomialError> {
        self.graph.charge(powers.len())?;
        self.graph.charge(1)?;
        let mut new_key = || -> Result<Powers, TaylorPolynomialError> {
            self.reserve(
                powers
                    .len()
                    .checked_add(2)
                    .ok_or(ExpressionError::SizeExhausted)?,
            )?;
            Ok(copy_row(powers)?)
        };
        if let Accumulator::Ordered(rows) = terms {
            let slot = if rows.last().is_none_or(|(last, _)| last.as_slice() < powers) {
                rows.len()
            } else {
                match rows.binary_search_by(|(p, _)| p.as_slice().cmp(powers)) {
                    Ok(i) => {
                        rows[i].1 = rows[i].1.clone() + coefficient;
                        return Ok(());
                    }
                    Err(i) => i,
                }
            };
            let key = new_key()?;
            if slot == rows.len() || rows.len() < 32 {
                rows.try_reserve(1)?;
                rows.insert(slot, (key, coefficient));
            } else {
                let mut index = HashMap::new();
                index.try_reserve(rows.len() + 1)?;
                index.extend(rows.drain(..));
                index.insert(key, coefficient);
                *terms = Accumulator::Indexed(index);
            }
        } else if let Accumulator::Indexed(index) = terms {
            if let Some(old) = index.get_mut(powers) {
                *old = old.clone() + coefficient;
            } else {
                let key = new_key()?;
                index.try_reserve(1)?;
                index.insert(key, coefficient);
            }
        }
        Ok(())
    }
}
