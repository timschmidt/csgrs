//! Exact output maps over a shared Taylor source and its original residual coordinates.
use super::super::*;
use crate::expression_program::graph_row;
use crate::root_isolation::copy_row;
use hyperinterval::{DyadicBudget, DyadicInterval};

/// One exact affine output row. Replay data, not an enclosure certificate.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct TaylorAffineRow {
    /// Weights in the immediate input's output order.
    pub coefficients: Vec<Real>,
    /// Exact additive constant.
    pub offset: Real,
}
/// Finite exact output transformation, including rectangular and singular maps.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct TaylorAffineMap {
    /// Explicit input dimension, also when there are no output rows.
    pub input_count: usize,
    /// Output rows in order.
    pub rows: Vec<TaylorAffineRow>,
}
/// Invalid map shape or an original scalar, Taylor or resource failure.
#[derive(Clone, Debug)]
pub enum TaylorAffineError {
    /// Map input dimension differs from its source output dimension.
    InputCount {
        /// Number of outputs supplied by the source.
        expected: usize,
        /// Number of columns declared by the map.
        actual: usize,
    },
    /// A row does not have one coefficient per input.
    RowWidth {
        /// Zero-based index of the first malformed row.
        row: usize,
        /// Declared map input dimension.
        expected: usize,
        /// Number of weights in this row.
        actual: usize,
    },
    /// Original Taylor/domain/resource diagnostic.
    Taylor(
        /// Source-model, graph-budget or native interval diagnostic.
        TaylorError,
    ),
    /// Original exact aggregate diagnostic.
    Scalar(
        /// Exact dot-product diagnostic from combining coefficients or map rows.
        hyperreal::Problem,
    ),
}
impl fmt::Display for TaylorAffineError {
    /// Format the failed map shape or the underlying diagnostic and its payload.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "affine Taylor form: {self:?}")
    }
}
impl std::error::Error for TaylorAffineError {
    /// Expose a Taylor or scalar cause when the failure came from a lower layer.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Taylor(e) => Some(e),
            Self::Scalar(e) => Some(e),
            _ => None,
        }
    }
}
impl From<TaylorError> for TaylorAffineError {
    /// Preserve a source-model construction or reuse failure.
    fn from(e: TaylorError) -> Self {
        Self::Taylor(e)
    }
}
impl From<ExpressionError> for TaylorAffineError {
    /// Preserve graph work, entry and cancellation diagnostics through the Taylor error.
    fn from(e: ExpressionError) -> Self {
        Self::Taylor(e.into())
    }
}
impl From<hyperinterval::IntervalError> for TaylorAffineError {
    /// Retain the original interval arithmetic diagnostic through the Taylor error.
    fn from(e: hyperinterval::IntervalError) -> Self {
        Self::Taylor(e.into())
    }
}
impl TaylorAffineMap {
    /// Gather one validated coefficient column for an exact dot product.
    /// Reuse the scratch row across columns without retaining earlier scalars.
    fn column(&self, column: usize, scratch: &mut Vec<Real>) -> Result<(), ExpressionError> {
        scratch.clear();
        scratch.try_reserve_exact(self.rows.len())?;
        scratch.extend(self.rows.iter().map(|row| row.coefficients[column].clone()));
        Ok(())
    }

    /// Check the declared shape, charge for inspecting each row, and return the total weight and offset slots.
    fn validate(
        &self,
        expected: usize,
        graph: &mut ExpressionBudget,
    ) -> Result<usize, TaylorAffineError> {
        graph.charge(0)?;
        if self.input_count != expected {
            return Err(TaylorAffineError::InputCount {
                expected,
                actual: self.input_count,
            });
        }
        let mut entries = 0usize;
        for (row, value) in self.rows.iter().enumerate() {
            graph.charge(1)?;
            if value.coefficients.len() != expected {
                return Err(TaylorAffineError::RowWidth {
                    row,
                    expected,
                    actual: value.coefficients.len(),
                });
            }
            entries = entries
                .checked_add(expected)
                .and_then(|n| n.checked_add(1))
                .ok_or(ExpressionError::SizeExhausted)?;
        }
        graph.check_entries(&[entries])?;
        Ok(entries)
    }
}
/// A shared centered monomial and its exact coefficients in transformed output order.
#[derive(Clone, Debug)]
pub struct TaylorAffineTerm {
    /// Powers of one shared centered monomial. The output index is unused for this vector-valued term.
    monomial: CoefficientRequest,
    /// Exact coefficient in each mapped row, including the translation in the constant term.
    coefficients: Vec<Real>,
}
impl TaylorAffineTerm {
    /// Start with one zero per source output, including absent monomials.
    /// The enclosing map replaces this row with its exact image.
    fn group(powers: &[(SymbolId, usize)], inputs: usize) -> Result<Self, ExpressionError> {
        Ok(Self {
            monomial: CoefficientRequest {
                output: 0,
                powers: copy_row(powers)?,
            },
            coefficients: model::filled_row(inputs, Real::zero())?,
        })
    }

    /// Sparse powers of original source variables; empty denotes the constant.
    pub fn powers(&self) -> &[(SymbolId, usize)] {
        &self.monomial.powers
    }
    /// Exact coefficients, including the affine translation in the constant term.
    pub fn coefficients(&self) -> &[Real] {
        &self.coefficients
    }
}
/// Certified Cartesian outer enclosure, distinguishing empty from the zero-dimensional unit.
#[derive(Clone, Debug)]
pub struct TaylorAffineRange {
    /// Dyadic enclosure for each requested output row.
    bounds: Vec<DyadicInterval>,
    /// Whether the input product was empty, including when there are zero output rows.
    empty: bool,
}
impl TaylorAffineRange {
    /// Coordinate bounds; an explicit projection, not a replacement source.
    pub fn bounds(&self) -> &[DyadicInterval] {
        &self.bounds
    }
    /// Whether the input parameter domain was empty, even with zero outputs.
    pub fn is_empty(&self) -> bool {
        self.empty
    }
}
/// Source-bound exact affine image of a Taylor-certified function.
///
/// Represents `A*f(x)+b` on the original certified domain. Exact polynomial
/// coefficients are combined before enclosure. Original residual coordinates
/// remain distinct; their interval bounds do not imply independence or equality.
/// Repeated transforms compose exact weights against the original source before
/// projecting either polynomial or residual. Intermediate boxes are never adopted.
///
/// Replay the source definition and request with [`TaylorModel::remainder_form`],
/// then apply [`Self::map`] to the rebuilt certificate. This retains
/// the final exact transformation, not a history of authored transformation steps.
/// No nonlinear model composition or ODE coordinate certificate is implied.
/// Structural budgets cover new coefficient/map/scratch entries and loops;
/// shared input storage is not copied. Exact Real arithmetic/refinement and
/// payload/heap-byte lifecycle keep TaylorModel's documented exclusions.
/// Entry checks bound individual structural stages, not total live entries or
/// bytes across the retained source and nested enclosure routines.
/// Refusal of group, coefficient, map or projection storage returns
/// [`ExpressionError::StorageUnavailable`] through [`TaylorError::Expression`].
/// Keep a shared source handle and the map recipe for a fresh attempt.
#[derive(Clone, Debug)]
pub struct TaylorAffineModel {
    /// Source certificate that owns the centered coefficients and residual identities.
    source: Arc<TaylorModel>,
    /// Composed weights and offsets relative to the original source outputs.
    map: TaylorAffineMap,
    /// Coefficient vectors grouped by the powers of shared source parameters.
    terms: Vec<TaylorAffineTerm>,
    /// Linear projection of original residual coordinates for each output.
    remainder: Vec<DyadicInterval>,
    /// Full-domain intersection of the polynomial-plus-residual and source projections.
    range: TaylorAffineRange,
}
impl TaylorAffineModel {
    /// Validate an exact output map and transport an existing Taylor certificate.
    /// Shape is validated even for empty sources; all work shares the supplied budgets.
    pub fn new(
        source: Arc<TaylorModel>,
        map: TaylorAffineMap,
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<Self, TaylorAffineError> {
        let inputs = source.source().definition().outputs.len();
        let map_entries = map.validate(inputs, graph)?;
        graph.check_entries(&[map_entries, map.rows.len(), map.rows.len()])?;
        let mut result = Self {
            source,
            map,
            terms: Vec::new(),
            remainder: Vec::new(),
            range: TaylorAffineRange {
                bounds: Vec::new(),
                empty: false,
            },
        };
        if !result.source.is_empty() {
            // Group by the existing canonical sparse powers, retaining shared
            // monomials across output rows rather than boxing each output first.
            graph.check_entries(&[map_entries, inputs, 1])?;
            graph.charge(inputs + 1)?;
            // Each power list occurs at most once per source output. Reserve
            // the resulting lower bound, capped by the current stage limits.
            // Only the translation group has already been charged.
            let minimum = result.source.terms().len().div_ceil(inputs.max(1)).max(1);
            let slots = (graph.max_entries - map_entries) / (inputs + 1);
            let mut groups = graph_row(
                minimum
                    .min(slots)
                    .min(graph.remaining_work().saturating_add(1)),
            )?;
            groups.push(TaylorAffineTerm::group(&[], inputs)?);
            let mut index = Memo::Short(Vec::new());
            let mut group_entries = inputs + 1;
            for term in result.source.terms() {
                let request = &result.source.coefficient_requests()[term.request_index()];
                let powers = request.powers.as_slice();
                graph.charge(powers.len())?;
                graph.charge(1)?;
                let slot = if powers.is_empty() {
                    0
                } else if let Some(slot) = index.get(powers) {
                    slot
                } else {
                    group_entries = group_entries
                        .checked_add(inputs)
                        .and_then(|n| n.checked_add(powers.len()))
                        .and_then(|n| n.checked_add(1))
                        .ok_or(ExpressionError::SizeExhausted)?;
                    graph.check_entries(&[map_entries, group_entries])?;
                    graph.charge(inputs)?;
                    let slot = groups.len();
                    index.insert(powers, slot)?;
                    groups.try_reserve(1).map_err(ExpressionError::from)?;
                    groups.push(TaylorAffineTerm::group(powers, inputs)?);
                    slot
                };
                groups[slot].coefficients[request.output] = term.coefficient().clone();
            }
            drop(index);
            let output_entries = groups
                .len()
                .checked_mul(result.map.rows.len())
                .ok_or(ExpressionError::SizeExhausted)?;
            graph.check_entries(&[
                map_entries,
                group_entries,
                output_entries,
                result.map.rows.len(),
                result.map.rows.len(),
            ])?;
            // Distinct keys make this order independent of index promotion.
            groups.sort_unstable_by(|a, b| a.powers().cmp(b.powers()));
            for term in &mut groups {
                graph.charge(1)?;
                let mut coefficients =
                    graph_row(result.map.rows.len().min(graph.remaining_work()))?;
                for row in &result.map.rows {
                    graph.charge(inputs)?;
                    graph.charge(1)?;
                    let coefficient = Real::sum_products(&row.coefficients, &term.coefficients)
                        .map_err(TaylorAffineError::Scalar)?;
                    let coefficient = if term.powers().is_empty() {
                        coefficient + &row.offset
                    } else {
                        coefficient
                    };
                    coefficients.push(coefficient);
                }
                term.coefficients = coefficients;
            }
            result.terms = groups;
            result.remainder = graph_row(result.map.rows.len().min(graph.remaining_work()))?;
            for row in &result.map.rows {
                graph.charge(1)?;
                result.remainder.push(bound_row(
                    row,
                    result.source.remainder(),
                    false,
                    result.source.request().precision,
                    graph,
                    arithmetic,
                )?);
            }
        }
        result.range = result.enclose_on(&result.source.request().domain, graph, arithmetic)?;
        graph.charge(0)?;
        Ok(result)
    }
    /// Original shared certificate, unchanged by every subsequent output map.
    pub fn source(&self) -> &Arc<TaylorModel> {
        &self.source
    }
    /// Exact composed map acting on the original source output coordinates.
    pub fn map(&self) -> &TaylorAffineMap {
        &self.map
    }
    /// Shared centered monomials with exact mapped coefficients.
    pub fn terms(&self) -> &[TaylorAffineTerm] {
        &self.terms
    }
    /// Projection of the original residual coordinates, with no dropped contribution.
    /// Empty sources carry no residual claim.
    pub fn remainder(&self) -> &[DyadicInterval] {
        &self.remainder
    }
    /// Cached Cartesian enclosure on the original parameter domain. Each nonempty row
    /// intersects its mapped polynomial-plus-remainder enclosure with the interval
    /// projection of the source outputs.
    pub fn range(&self) -> &TaylorAffineRange {
        &self.range
    }
    /// Apply another exact output map. Compose before projecting original residuals.
    /// Failure leaves this form and its shared source unchanged for retry.
    pub fn transform(
        &self,
        next: TaylorAffineMap,
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<Self, TaylorAffineError> {
        let entries = next.validate(self.map.rows.len(), graph)?;
        let inputs = self.map.input_count;
        let outputs = next.rows.len();
        let composed = inputs
            .checked_add(1)
            .and_then(|n| n.checked_mul(outputs))
            .ok_or(ExpressionError::SizeExhausted)?;
        graph.check_entries(&[entries, composed, self.map.rows.len(), self.map.rows.len()])?;
        graph.charge(self.map.rows.len())?;
        let mut offsets = graph_row(self.map.rows.len())?;
        offsets.extend(self.map.rows.iter().map(|row| row.offset.clone()));
        let mut rows = graph_row(outputs.min(graph.remaining_work()))?;
        let mut values = Vec::new();
        for row in next.rows {
            graph.charge(1)?;
            let mut coefficients = graph_row(inputs.min(graph.remaining_work()))?;
            for column in 0..inputs {
                graph.charge(self.map.rows.len())?;
                graph.charge(1)?;
                self.map.column(column, &mut values)?;
                coefficients.push(
                    Real::sum_products(&row.coefficients, &values)
                        .map_err(TaylorAffineError::Scalar)?,
                );
            }
            graph.charge(self.map.rows.len())?;
            let offset = Real::sum_products(&row.coefficients, &offsets)
                .map_err(TaylorAffineError::Scalar)?
                + row.offset;
            rows.push(TaylorAffineRow {
                coefficients,
                offset,
            });
        }
        drop(values);
        drop(offsets);
        Self::new(
            self.source.clone(),
            TaylorAffineMap {
                input_count: inputs,
                rows,
            },
            graph,
            arithmetic,
        )
    }
    /// Reuse on a subdomain, preserving the original global residual and grid.
    /// Even a zero output map cannot bypass the original domain restriction.
    pub fn enclose_on(
        &self,
        domain: &[DyadicInterval],
        graph: &mut ExpressionBudget,
        arithmetic: &mut DyadicBudget,
    ) -> Result<TaylorAffineRange, TaylorAffineError> {
        // The original owner validates containment, dimensions and empty products.
        // Its image also supplies an independent projected enclosure below.
        let original = self.source.enclose_on(domain, graph, arithmetic)?;
        graph.check_entries(&[self.map.rows.len(), self.map.rows.len(), domain.len()])?;
        graph.charge(self.map.rows.len())?;
        graph.charge(domain.len())?;
        if domain.iter().any(DyadicInterval::is_empty) {
            let bounds = model::filled_row(self.map.rows.len(), DyadicInterval::empty())?;
            graph.charge(0)?;
            return Ok(TaylorAffineRange {
                bounds,
                empty: true,
            });
        }
        let shifts = model::shifts(domain, &self.source.request().center, graph, arithmetic)?;
        let precision = self.source.request().precision;
        let mut bounds = graph_row(self.map.rows.len().min(graph.remaining_work()))?;
        for (output, row) in self.map.rows.iter().enumerate() {
            graph.charge(1)?;
            let mut polynomial = model::zero()?;
            for term in &self.terms {
                graph.charge(1)?;
                let coefficient =
                    DyadicInterval::from_real(&term.coefficients[output], precision, arithmetic)?;
                let (_, contribution) = model::contribution(
                    term.powers(),
                    &coefficient,
                    &shifts,
                    self.source.source().definition(),
                    precision,
                    graph,
                    arithmetic,
                )?;
                polynomial = polynomial.add(&contribution, arithmetic)?;
            }
            let independent = bound_row(row, &original, true, precision, graph, arithmetic)?;
            let value = polynomial
                .add(&self.remainder[output], arithmetic)?
                .intersection(&independent, arithmetic)?;
            if value.is_empty() {
                return Err(TaylorError::InconsistentEnclosure { output }.into());
            }
            bounds.push(value);
        }
        graph.charge(0)?;
        Ok(TaylorAffineRange {
            bounds,
            empty: false,
        })
    }
}
/// Bound a dot product on the source grid. Include translation for coordinate images and omit it for residuals.
fn bound_row(
    row: &TaylorAffineRow,
    values: &[DyadicInterval],
    translated: bool,
    precision: i32,
    graph: &mut ExpressionBudget,
    arithmetic: &mut DyadicBudget,
) -> Result<DyadicInterval, TaylorAffineError> {
    assert_eq!(
        row.coefficients.len(),
        values.len(),
        "validated source output shape"
    );
    let mut result = if translated {
        DyadicInterval::from_real(&row.offset, precision, arithmetic)?
    } else {
        model::zero()?
    };
    for (coefficient, value) in row.coefficients.iter().zip(values) {
        graph.charge(1)?;
        let weight = DyadicInterval::from_real(coefficient, precision, arithmetic)?;
        result = result.add(&weight.mul(value, arithmetic)?, arithmetic)?;
    }
    Ok(result)
}

#[cfg(feature = "taylor-polynomial")]
impl TaylorAffineRange {
    /// Pair row enclosures with the validated source-domain emptiness flag.
    pub(super) fn new(bounds: Vec<DyadicInterval>, empty: bool) -> Self {
        Self { bounds, empty }
    }
    /// Move the output enclosures to a caller that already tracks domain emptiness.
    pub(super) fn into_bounds(self) -> Vec<DyadicInterval> {
        self.bounds
    }
}

#[cfg(feature = "taylor-noise")]
mod noise;

#[cfg(feature = "taylor-noise")]
/// Equal bounds do not identify two source terms.
///
pub use noise::TaylorNoiseColumn;
#[cfg(feature = "taylor-noise")]
/// The column limit leaves the original residual coordinates available.
///
pub use noise::TaylorNoiseModel;
