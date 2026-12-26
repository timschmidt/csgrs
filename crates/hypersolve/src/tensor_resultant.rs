//! Exact constrained-axis resultants for dense polynomial tensors.
//!
//! Eliminate one axis of a row-major polynomial tensor against a monic
//! univariate constraint. The coefficients of the result are the norm of the
//! tensor polynomial over the source quotient ring. Every occurrence of the
//! eliminated variable uses the same root. The norm includes all conjugates
//! with multiplicity. Selecting a particular real branch needs separate evidence.
//!
//! A quadratic source admits a closed formula for nominally linear fibers.
//! With one retained variable, a bounded quotient-matrix specialization can
//! compute the norm directly. The general path uses values at exact integer nodes
//! and power-basis interpolation along each retained axis. The promotion budget
//! counts elimination entries. Grid size, temporary memory and total work can
//! grow with the tensor dimensions and coefficient complexity.

use hyperreal::{CertifiedRealSign, Real, RealSign};

use crate::classification::{Classification, UncertaintyReason};
use crate::integer_interpolation::reserved_row;
use crate::resultant::{FiberNormScale, quotient_ring_fiber_resultant_polynomial};
use crate::resultant::{UnivariateResultantError, resultant_univariate_polynomials};
use crate::root_isolation::CertifiedPolynomialDivisor;

/// Dense ascending-power polynomial tensor with row-major coefficients.
///
/// `dimensions[axis]` is one more than the represented power bound on that
/// axis.  The last axis is contiguous.  A rank-zero tensor is one scalar and
/// therefore has exactly one coefficient.
#[derive(Clone, Debug, PartialEq)]
pub struct DenseTensorPolynomial {
    /// Positive coefficient counts in source-axis order. An empty shape stores a scalar.
    dimensions: Vec<usize>,
    /// Exactly the product of the extents in ascending powers, last axis varying fastest.
    coefficients: Vec<Real>,
}

impl DenseTensorPolynomial {
    /// Take ownership of the given shape and coefficients. Return `None` for a zero extent,
    /// an overflowing size product or a coefficient count inconsistent with the shape.
    pub fn try_new(dimensions: Vec<usize>, coefficients: Vec<Real>) -> Option<Self> {
        if dimensions.contains(&0) {
            return None;
        }
        let count = dimensions
            .iter()
            .try_fold(1_usize, |count, dimension| count.checked_mul(*dimension))?;
        (count == coefficients.len()).then_some(Self {
            dimensions,
            coefficients,
        })
    }

    /// Return each axis extent in source order. The slice length is the rank.
    pub fn dimensions(&self) -> &[usize] {
        &self.dimensions
    }

    /// Returns the flat row-major coefficient storage.
    pub fn coefficients(&self) -> &[Real] {
        &self.coefficients
    }

    /// Compacts exact coefficient expressions without changing their values.
    ///
    /// This reuses the owned storage and preserves the validated shape. Values
    /// outside the available exact normal forms keep their original payloads.
    pub fn compact_coefficients(mut self) -> Self {
        self.coefficients = compact_exact_coefficients(self.coefficients);
        self
    }

    /// Move out the dimensions and flat coefficient row without copying
    /// either buffer. The last axis varies fastest. A scalar has no axes
    /// and one coefficient. Pass both vectors to [`Self::try_new`] to
    /// reconstruct the tensor, including its stored high zeros.
    pub fn into_parts(self) -> (Vec<usize>, Vec<Real>) {
        (self.dimensions, self.coefficients)
    }

    /// Borrow the coefficient of the supplied power tuple. A rank mismatch or an
    /// exponent outside its axis extent returns `None`.
    pub fn coefficient(&self, exponents: &[usize]) -> Option<&Real> {
        (exponents.len() == self.dimensions.len()
            && exponents
                .iter()
                .zip(&self.dimensions)
                .all(|(exponent, dimension)| exponent < dimension))
        .then(|| &self.coefficients[flat_index(&self.dimensions, exponents)])
    }

    /// Fill the supplied dense shape with exact zeros. A zero extent, overflowing
    /// coefficient count or failed coefficient reservation returns `None`.
    pub fn zero(dimensions: Vec<usize>) -> Option<Self> {
        let count = checked_coefficient_count(&dimensions)?;
        let mut coefficients = Vec::new();
        coefficients.try_reserve_exact(count).ok()?;
        coefficients.resize(count, Real::zero());
        Self::try_new(dimensions, coefficients)
    }

    /// Embed the supplied ascending powers on one axis, with all other extents one.
    /// An invalid axis, empty coefficients or unavailable rank or coefficient storage returns `None`.
    pub fn from_axis_polynomial(rank: usize, axis: usize, coefficients: &[Real]) -> Option<Self> {
        if rank == 0 || axis >= rank || coefficients.is_empty() {
            return None;
        }
        let mut dimensions = unit_extents(rank)?;
        dimensions[axis] = coefficients.len();
        // All other axes have extent one, so the flat vector already has power order.
        let mut values = Vec::new();
        values.try_reserve_exact(coefficients.len()).ok()?;
        values.extend_from_slice(coefficients);
        Self::try_new(dimensions, values)
    }

    /// Add coefficientwise, padding each axis to the larger extent with zeros.
    /// Different ranks or unavailable output storage return `None`.
    pub fn add(&self, other: &Self) -> Option<Self> {
        self.combine(other, false)
    }

    /// Subtract coefficientwise, padding each axis to the larger extent with zeros.
    /// Different ranks or unavailable output storage return `None`.
    pub fn subtract(&self, other: &Self) -> Option<Self> {
        self.combine(other, true)
    }

    /// Copy the validated extents without committing to a coefficient row.
    /// Refused rank storage leaves this tensor intact.
    pub(crate) fn copy_dimensions(&self) -> Option<Vec<usize>> {
        let mut dimensions = reserved_row(self.dimensions.len()).ok()?;
        dimensions.extend_from_slice(&self.dimensions);
        Some(dimensions)
    }

    /// Scale each coefficient without changing the nominal extents. Even
    /// zero and unit scales need owned output rows. Return `None` if the
    /// shape or coefficient reservation fails. Scalar internals allocate
    /// separately.
    pub fn scale(&self, scale: &Real) -> Option<Self> {
        // The shape is already validated and each branch preserves its
        // coefficient count, including when every entry becomes zero.
        let dimensions = self.copy_dimensions()?;
        if stored_rational_zero(scale) {
            return Self::zero(dimensions);
        }
        if scale
            .exact_rational_ref()
            .is_some_and(|value| value.is_one())
        {
            return Some(Self {
                dimensions,
                coefficients: crate::root_isolation::copy_row(&self.coefficients).ok()?,
            });
        }
        let mut coefficients = reserved_row(self.coefficients.len()).ok()?;
        coefficients.extend(self.coefficients.iter().map(|coefficient| {
            if stored_rational_zero(coefficient) {
                Real::zero()
            } else {
                coefficient * scale
            }
        }));
        Some(Self {
            dimensions,
            coefficients,
        })
    }

    /// Accumulate an exact weighted sum in one output tensor with the largest
    /// supplied extent on each axis. The shape includes terms with a known zero
    /// weight. Empty input, mixed ranks or unavailable output return `None`.
    pub fn linear_combination(terms: &[(&Self, &Real)]) -> Option<Self> {
        let rank = terms.first()?.0.dimensions.len();
        if terms.iter().any(|(term, _)| term.dimensions.len() != rank) {
            return None;
        }
        let dimensions = (0..rank)
            .map(|axis| {
                terms
                    .iter()
                    .map(|(term, _)| term.dimensions[axis])
                    .max()
                    .unwrap_or(1)
            })
            .collect::<Vec<_>>();
        let target_strides = row_major_strides(&dimensions)?;
        let mut result = Self::zero(dimensions)?;
        for (term, scale) in terms {
            if scale.zero_status() == hyperreal::ZeroKnowledge::Zero {
                continue;
            }
            for (target, coefficient) in embedded_nonzero_terms(term, &target_strides)? {
                result.coefficients[target] += coefficient * *scale;
            }
        }
        Some(result)
    }

    /// Accumulates same-rank products in one tensor, subtracting flagged terms.
    /// At publication, stored rational coefficients contribute their numerator
    /// and denominator bit counts to the limit. Other representations and
    /// intermediate products supply no size observation here.
    pub fn sum_products(terms: &[(&Self, &Self, bool)]) -> Option<Self> {
        let rank = terms.first()?.0.dimensions.len();
        if terms
            .iter()
            .any(|(left, right, _)| left.dimensions.len() != rank || right.dimensions.len() != rank)
        {
            return None;
        }
        let mut dimensions = vec![1_usize; rank];
        for (left, right, _) in terms {
            for (axis, dimension) in dimensions.iter_mut().enumerate() {
                *dimension = (*dimension).max(
                    left.dimensions[axis]
                        .checked_add(right.dimensions[axis])?
                        .checked_sub(1)?,
                );
            }
        }
        let target_strides = row_major_strides(&dimensions)?;
        let mut result = Self::zero(dimensions)?;
        for (left, right, subtract) in terms {
            let left_terms = embedded_nonzero_terms(left, &target_strides)?;
            let right_terms = embedded_nonzero_terms(right, &target_strides)?;
            for (left_index, left_coefficient) in &left_terms {
                for (right_index, right_coefficient) in &right_terms {
                    let target = left_index.checked_add(*right_index)?;
                    let product = *left_coefficient * *right_coefficient;
                    if *subtract {
                        result.coefficients[target] -= product;
                    } else {
                        result.coefficients[target] += product;
                    }
                }
            }
        }
        result.within_coefficient_bit_limit()
    }

    /// Embeds a trivariate polynomial in a tensor of `rank`, sending its three
    /// axes to distinct positions in `axes`. Missing ragged entries are zero and
    /// unused axes have extent one. Returns `None` for an invalid map or
    /// unavailable target dimensions or coefficient storage.
    pub fn from_trivariate(
        polynomial: &crate::curve_resultant::TrivariatePolynomial,
        rank: usize,
        axes: [usize; 3],
    ) -> Option<Self> {
        if axes.iter().any(|axis| *axis >= rank)
            || axes[0] == axes[1]
            || axes[0] == axes[2]
            || axes[1] == axes[2]
        {
            return None;
        }
        let (first, second, third) = polynomial.dimensions();
        let mut dimensions = unit_extents(rank)?;
        for (source_axis, count) in [first, second, third].into_iter().enumerate() {
            dimensions[axes[source_axis]] = count.max(1);
        }
        let strides = row_major_strides(&dimensions)?;
        let mut result = Self::zero(dimensions)?;
        for (first, rows) in polynomial.coefficients.iter().enumerate() {
            for (second, row) in rows.iter().enumerate() {
                for (third, coefficient) in row.iter().enumerate() {
                    let target = [first, second, third].into_iter().zip(axes).try_fold(
                        0_usize,
                        |index, (exponent, axis)| {
                            index.checked_add(exponent.checked_mul(strides[axis])?)
                        },
                    )?;
                    result.coefficients[target] = coefficient.clone();
                }
            }
        }
        Some(result)
    }

    /// Returns the flat row-major storage index of an exponent tuple, if it is
    /// within the tensor's extents.
    pub fn storage_index(&self, exponents: &[usize]) -> Option<usize> {
        (exponents.len() == self.dimensions.len()
            && exponents
                .iter()
                .zip(&self.dimensions)
                .all(|(exponent, dimension)| exponent < dimension))
        .then(|| flat_index(&self.dimensions, exponents))
    }

    /// Check the largest stored rational numerator-plus-denominator bit count before publication.
    /// An exhausted scope returns `None`. Other scalar representations supply no bit observation
    /// of their own, and this check does not bound intermediate products.
    #[inline(always)]
    fn within_coefficient_bit_limit(self) -> Option<Self> {
        if !crate::work_budget::is_active() {
            return Some(self);
        }
        let bits = self
            .coefficients
            .iter()
            .filter_map(Real::exact_rational_ref)
            .map(|value| value.numerator().bits() + value.denominator().bits())
            .max()
            .unwrap_or(0);
        crate::work_budget::observe_coefficient_bits(bits)
            .ok()
            .map(|()| self)
    }

    /// Convolve equal-rank tensors, retaining the sum of the input power bounds
    /// on each axis. Rank mismatch, unrepresentable output, failed reservations
    /// and an observed resource denial return `None`. The coefficient bit limit
    /// checks the largest stored rational numerator-plus-denominator size in
    /// the result, including when other coefficients have symbolic representations.
    pub fn multiply(&self, other: &Self) -> Option<Self> {
        if self.dimensions.len() != other.dimensions.len() {
            return None;
        }
        // Scalar shortcuts produce the same coefficients as convolution and
        // answer to the same coefficient bit limit.
        if self.coefficients.len() == 1 {
            return other
                .scale(&self.coefficients[0])?
                .within_coefficient_bit_limit();
        }
        if other.coefficients.len() == 1 {
            return self
                .scale(&other.coefficients[0])?
                .within_coefficient_bit_limit();
        }
        let mut dimensions = reserved_row(self.dimensions.len()).ok()?;
        for (left, right) in self.dimensions.iter().zip(&other.dimensions) {
            dimensions.push((left - 1).checked_add(*right)?);
        }
        let target_strides = row_major_strides(&dimensions)?;
        let left_terms = embedded_nonzero_terms(self, &target_strides)?;
        let mut result = Self::zero(dimensions)?;
        // A cancelled or exhausted scope stops between rows of the product;
        // the unavailable product is never published as a partial sum.
        let interrupted = || crate::work_budget::exhaustion().is_some();
        if std::ptr::eq(self, other) {
            for (position, (left_index, left)) in left_terms.iter().enumerate() {
                if interrupted() {
                    return None;
                }
                result.coefficients[left_index.checked_add(*left_index)?] += *left * *left;
                for (right_index, right) in &left_terms[position + 1..] {
                    let target = left_index.checked_add(*right_index)?;
                    let product = *left * *right;
                    result.coefficients[target] += &product;
                    result.coefficients[target] += product;
                }
            }
            return result.within_coefficient_bit_limit();
        }
        let right_terms = embedded_nonzero_terms(other, &target_strides)?;
        for (left_index, left) in left_terms {
            if interrupted() {
                return None;
            }
            for (right_index, right) in &right_terms {
                result.coefficients[left_index.checked_add(*right_index)?] += left * *right;
            }
        }
        result.within_coefficient_bit_limit()
    }

    /// Multiply by the selected variable raised to `power`. Each fixed
    /// prefix gains `power` zero slices before its original coefficients.
    /// The other extents and every stored coefficient, including trailing
    /// zeros, survive. Power zero returns a checked copy.
    ///
    /// Return `None` for an invalid axis, extent or grid overflow, or
    /// refused shape or coefficient storage. Scalar payloads may allocate
    /// separately.
    pub fn shift_axis(&self, axis: usize, power: usize) -> Option<Self> {
        let extent = *self.dimensions.get(axis)?;
        if power == 0 {
            return crate::tensor_support::try_clone_dense_tensor(self);
        }
        let mut dimensions = self.copy_dimensions()?;
        dimensions[axis] = extent.checked_add(power)?;
        let mut result = Self::zero(dimensions)?;
        // Both products fit because the original and shifted grids exist.
        let stride = self.dimensions[axis + 1..].iter().product::<usize>();
        let source = self.coefficients.chunks_exact(extent * stride);
        let target = result
            .coefficients
            .chunks_exact_mut((extent + power) * stride);
        for (block, values) in target.zip(source) {
            block[power * stride..].clone_from_slice(values);
        }
        Some(result)
    }

    /// Inserts one independent degree-zero axis at `axis`.
    ///
    /// A dimension-one axis does not change row-major coefficient order, so
    /// this is an allocation-only shape lift. It is useful when an exact
    /// elimination construction needs to add a retained tag or image
    /// variable without rebuilding the authored polynomial coefficient by
    /// coefficient. An insertion position past the rank or a refused
    /// shape or coefficient row returns `None`.
    pub fn insert_independent_axis(&self, axis: usize) -> Option<Self> {
        if axis > self.dimensions.len() {
            return None;
        }
        let mut dimensions = reserved_row(self.dimensions.len() + 1).ok()?;
        dimensions.extend_from_slice(&self.dimensions[..axis]);
        dimensions.push(1);
        dimensions.extend_from_slice(&self.dimensions[axis..]);
        Self::try_new(
            dimensions,
            crate::root_isolation::copy_row(&self.coefficients).ok()?,
        )
    }

    /// Substitute the retained variable for the removed one. The two
    /// powers add, and terms landing on the same monomial accumulate in
    /// input order. The caller proves the two selected variables equal.
    ///
    /// Return `None` for equal or invalid indices or refused tensor storage.
    /// Scalar additions can allocate separately.
    pub fn substitute_equal_axes(&self, retained_axis: usize, removed_axis: usize) -> Option<Self> {
        let mut strides = self.copy_dimensions()?;
        let mut result = self.substitution_grid(retained_axis, removed_axis, &mut strides)?;
        strides[removed_axis] = strides[retained_axis];
        for (index, coefficient) in self.coefficients.iter().enumerate() {
            let target = embedded_flat_index(&self.dimensions, &strides, index)?;
            result.coefficients[target] += coefficient;
        }
        Some(result)
    }

    /// Omit a validated axis without retaining spare rank capacity.
    fn dimensions_without_axis(&self, axis: usize) -> Option<Vec<usize>> {
        let mut dimensions = unit_extents(self.dimensions.len() - 1)?;
        dimensions[..axis].copy_from_slice(&self.dimensions[..axis]);
        dimensions[axis..].copy_from_slice(&self.dimensions[axis + 1..]);
        Some(dimensions)
    }

    /// Allocate a zero grid for diagonal or affine substitution and give
    /// each original axis its output stride. Supply a scratch copy of
    /// the original extents as `strides`. The removed axis starts with
    /// stride zero so affine expansion can add each retained power in turn.
    /// For extents a and b the merged extent a + b − 1 is at most ab.
    /// Once the distinct indices are validated, only storage can fail.
    fn substitution_grid(
        &self,
        retained: usize,
        removed: usize,
        strides: &mut [usize],
    ) -> Option<Self> {
        if retained == removed {
            return None;
        }
        let extent = self.dimensions.get(retained)? + (self.dimensions.get(removed)? - 1);
        let mut dimensions = self.dimensions_without_axis(removed)?;
        dimensions[retained - usize::from(removed < retained)] = extent;
        strides[retained] = extent;
        strides[removed] = 1;
        compute_row_major_strides(strides)?;
        strides[removed] = 0;
        Self::zero(dimensions)
    }

    /// Evaluates one tensor axis at an exact value and removes that axis.
    ///
    /// Horner evaluation preserves every remaining tensor axis. Selected-root
    /// callers independently validate the value before using this operation
    /// to avoid a resultant over a source that is already known exactly.
    /// An invalid axis or a refused output row gives `None`. Scalar
    /// arithmetic and payload copies may allocate separately.
    pub(crate) fn substitute_axis_value(&self, axis: usize, value: &Real) -> Option<Self> {
        let axis_dimension = *self.dimensions.get(axis)?;
        let stride = checked_coefficient_count(&self.dimensions[axis + 1..])?;
        let outer_count = self
            .coefficients
            .len()
            .checked_div(axis_dimension.checked_mul(stride)?)?;
        let coefficient_count = outer_count.checked_mul(stride)?;
        let mut coefficients = Vec::new();
        coefficients.try_reserve_exact(coefficient_count).ok()?;
        for outer in 0..outer_count {
            let outer_base = outer.checked_mul(axis_dimension)?.checked_mul(stride)?;
            for inner in 0..stride {
                let source = |power: usize| {
                    outer_base
                        .checked_add(power.checked_mul(stride)?)?
                        .checked_add(inner)
                        .and_then(|index| self.coefficients.get(index))
                };
                let mut evaluated = source(axis_dimension - 1)?.clone();
                for power in (0..axis_dimension - 1).rev() {
                    evaluated = Real::mul_add(&evaluated, value, source(power)?);
                }
                coefficients.push(evaluated);
            }
        }
        Self::try_new(self.dimensions_without_axis(axis)?, coefficients)
    }

    /// Substitutes `removed = scale * retained + offset` and removes that
    /// affine-related tensor axis.
    ///
    /// This is the general exact counterpart of diagonal substitution. It is
    /// an exact binomial expansion even for a zero scale. A selected-root
    /// caller must first establish the affine relation. Other axes keep
    /// their order. Terms accumulate in source order, then increasing
    /// power of the retained variable.
    ///
    /// Equal or invalid indices or refused grid, stride, power or Pascal
    /// rows return `None`. Pascal storage is quadratic in the removed
    /// extent. Scalar arithmetic can allocate separately.
    pub fn substitute_affine_axis(
        &self,
        retained_axis: usize,
        removed_axis: usize,
        scale: &Real,
        offset: &Real,
    ) -> Option<Self> {
        let mut strides = self.copy_dimensions()?;
        let mut result = self.substitution_grid(retained_axis, removed_axis, &mut strides)?;
        let removed_dimension = self.dimensions[removed_axis];
        let retained_stride = strides[retained_axis];
        let removed_stride = self.dimensions[removed_axis + 1..]
            .iter()
            .product::<usize>();
        let mut scale_powers = reserved_row(removed_dimension).ok()?;
        let mut offset_powers = reserved_row(removed_dimension).ok()?;
        scale_powers.push(Real::one());
        offset_powers.push(Real::one());
        for power in 1..removed_dimension {
            scale_powers.push(&scale_powers[power - 1] * scale);
            offset_powers.push(&offset_powers[power - 1] * offset);
        }
        let mut binomial_rows: Vec<Vec<Real>> = reserved_row(removed_dimension).ok()?;
        for power in 0..removed_dimension {
            let mut row = reserved_row(power + 1).ok()?;
            row.push(Real::one());
            if let Some(previous) = binomial_rows.last() {
                for pair in previous.windows(2) {
                    row.push(&pair[0] + &pair[1]);
                }
                row.push(Real::one());
            }
            binomial_rows.push(row);
        }

        for (index, coefficient) in self.coefficients.iter().enumerate() {
            let base = embedded_flat_index(&self.dimensions, &strides, index)?;
            let removed_power = index / removed_stride % removed_dimension;
            for (retained_power, binomial) in binomial_rows[removed_power].iter().enumerate() {
                let target = base + retained_power * retained_stride;
                result.coefficients[target] += coefficient
                    * binomial
                    * &scale_powers[retained_power]
                    * &offset_powers[removed_power - retained_power];
            }
        }
        Some(result)
    }

    /// Remove an axis in place only after proving independence. The remaining
    /// axes keep their order and extents. Removing the sole axis leaves a scalar.
    ///
    /// `Decided(true)` commits the new tensor. `Decided(false)` means a
    /// positive power has a certified nonzero coefficient. An out-of-range
    /// axis gives `Unsupported`. An unresolved coefficient after bounded
    /// refinement and strict fallback gives `RealSign`. Every failure or
    /// negative decision leaves the original tensor intact.
    ///
    /// The output needs one fewer extent and one coefficient per
    /// retained monomial, including zeros. Refusal of either row gives
    /// `StorageUnavailable`. The input remains live during construction.
    /// Observed work exhaustion or cancellation gives `BudgetExhausted`.
    /// Scalar proofs and payload copies can allocate separately.
    ///
    /// ```
    /// use hyperreal::Real;
    /// use hypersolve::{DenseTensorPolynomial, classification::Classification};
    ///
    /// // 3 + 5y, stored with room for x and xy.
    /// let mut p = DenseTensorPolynomial::try_new(
    ///     vec![2, 2], [3, 5, 0, 0].map(Real::from).to_vec(),
    /// ).unwrap();
    /// assert_eq!(p.remove_independent_axis(0, -64), Classification::Decided(true));
    /// assert_eq!(p.dimensions(), &[2]);
    /// assert_eq!(p.coefficients(), &[Real::from(3), Real::from(5)]);
    /// assert_eq!(p.remove_independent_axis(0, -64), Classification::Decided(false));
    /// ```
    #[inline]
    pub fn remove_independent_axis(
        &mut self,
        axis: usize,
        min_precision: i32,
    ) -> Classification<bool> {
        let Some(projection) =
            crate::decided!(self.independent_axis_projection(axis, min_precision))
        else {
            return Classification::Decided(false);
        };
        *self = projection;
        Classification::Decided(true)
    }

    /// Return an independent projection without changing the input.
    /// `None` covers a dependent or invalid axis, unresolved sign, exhausted
    /// work or refused shape or coefficient storage. Use
    /// [`Self::remove_independent_axis`] to preserve the reason for a decline.
    #[deprecated(
        since = "0.4.0",
        note = "use remove_independent_axis on an owned tensor to preserve refusal reasons"
    )]
    pub fn remove_certified_independent_axis(
        &self,
        axis: usize,
        min_precision: i32,
    ) -> Option<Self> {
        match self.independent_axis_projection(axis, min_precision) {
            Classification::Decided(result) => result,
            Classification::Uncertain(_) => None,
        }
    }

    /// Each row-major block fixes the axes preceding `axis`. Its first
    /// stride contains all constant terms, followed by the positive powers
    /// in the original predicate order. Return the stride only after
    /// proving independence. A nonzero coefficient gives no stride.
    /// A validated tensor has positive extents and every partial product fits.
    #[inline(never)]
    fn independent_axis_stride(
        &self,
        axis: usize,
        min_precision: i32,
    ) -> Classification<Option<usize>> {
        if crate::work_budget::exhaustion().is_some() {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        let Some(&extent) = self.dimensions.get(axis) else {
            return Classification::Uncertain(UncertaintyReason::Unsupported);
        };
        let stride = self.dimensions[axis + 1..].iter().product::<usize>();
        let blocks = self.coefficients.chunks_exact(extent * stride);
        for block in blocks {
            for coefficient in &block[stride..] {
                let sign = crate::policy_division::strict_sign_after_refinement(
                    coefficient,
                    min_precision,
                );
                if crate::work_budget::exhaustion().is_some() {
                    return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
                }
                match sign {
                    Some(RealSign::Zero) => {}
                    Some(_) => return Classification::Decided(None),
                    None => return Classification::Uncertain(UncertaintyReason::RealSign),
                }
            }
        }
        Classification::Decided(Some(stride))
    }

    /// Build the compact grid only once independence has been proved.
    /// Keep output storage out of the scalar proof's stack frame.
    fn independent_axis_projection(
        &self,
        axis: usize,
        min_precision: i32,
    ) -> Classification<Option<Self>> {
        let Some(stride) = crate::decided!(self.independent_axis_stride(axis, min_precision))
        else {
            return Classification::Decided(None);
        };
        self.project_constant_blocks(axis, stride)
    }

    /// Copy the first stride of each block for a validated independent
    /// axis. Reserve both compact rows before initializing the output.
    /// Preserve the single zero construction of the original dense grid.
    #[inline(never)]
    fn project_constant_blocks(&self, axis: usize, stride: usize) -> Classification<Option<Self>> {
        let blocks = self
            .coefficients
            .chunks_exact(self.dimensions[axis] * stride);
        let Some(dimensions) = self.dimensions_without_axis(axis) else {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        };
        let count = self.coefficients.len() / self.dimensions[axis];
        let Ok(mut coefficients) = reserved_row(count) else {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        };
        coefficients.resize(count, Real::zero());
        for (target, block) in coefficients.chunks_exact_mut(stride).zip(blocks) {
            target.clone_from_slice(&block[..stride]);
        }
        if crate::work_budget::exhaustion().is_some() {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        Classification::Decided(Some(Self {
            dimensions,
            coefficients,
        }))
    }

    /// Make an independent copy reduced modulo a nonconstant polynomial
    /// in one variable. Each fiber retains its value at every root of
    /// `modulus`. The output extent is the supplied coefficient count
    /// minus one, even if high zeros lower the actual divisor degree.
    ///
    /// Invalid input, unresolved leading signs, denied work and unavailable
    /// storage all give `None`. Even an unchanged result needs both output
    /// rows. Use [`Self::reduce_axis_in_place`] to keep the refusal reason
    /// and reuse an already reduced tensor.
    pub fn reduce_axis_modulo(
        &self,
        axis: usize,
        modulus: &[Real],
        policy: hyperlimit::PredicatePolicy,
    ) -> Option<Self> {
        match self.axis_replacement(axis, modulus, policy).ok()? {
            Some(reduced) => Some(reduced),
            None => crate::tensor_support::try_clone_dense_tensor(self),
        }
    }

    /// Reduce every fiber on `axis` modulo the same nonconstant polynomial,
    /// replacing this tensor only after all remainders are complete.
    /// Coefficients are in ascending power order. Only certified signs
    /// may trim high zeros and establish the leading reciprocal. Pad the
    /// result to `modulus.len() - 1`, retaining the other axes in order.
    /// At any root of the modulus the value is unchanged. No particular
    /// root is selected by reduction.
    ///
    /// An absent axis or constant modulus is `Unsupported`. An unresolved
    /// leading sign gives `RealSign`. Checked row or size failures give
    /// `StorageUnavailable`. A denied work scope gives `BudgetExhausted`.
    /// Every uncertainty leaves the original tensor intact. The operation
    /// checks temporary and output rows, including rational reduction
    /// scratch. Individual scalars and integer magnitudes may still allocate.
    ///
    /// At either root of x² − 2, first reduce 3 + 4x + 5x², then
    /// multiply the remainder by x and reduce again.
    ///
    /// ```
    /// use hyperreal::Real;
    /// use hypersolve::{classification::Classification, DenseTensorPolynomial, PredicatePolicy};
    ///
    /// let modulus = [-2, 0, 1].map(Real::from);
    /// let mut p = DenseTensorPolynomial::from_axis_polynomial(
    ///     1, 0, &[3, 4, 5].map(Real::from),
    /// ).unwrap();
    /// let policy = PredicatePolicy::STRICT;
    /// assert_eq!(p.reduce_axis_in_place(0, &modulus, policy), Classification::Decided(()));
    /// assert_eq!(p.coefficients(), [13, 4].map(Real::from));
    /// let mut xp = p.shift_axis(0, 1).unwrap();
    /// assert_eq!(xp.reduce_axis_in_place(0, &modulus, policy), Classification::Decided(()));
    /// assert_eq!(xp.coefficients(), [8, 13].map(Real::from));
    /// ```
    pub fn reduce_axis_in_place(
        &mut self,
        axis: usize,
        modulus: &[Real],
        policy: hyperlimit::PredicatePolicy,
    ) -> Classification<()> {
        match self.axis_replacement(axis, modulus, policy) {
            Ok(Some(reduced)) => *self = reduced,
            Ok(None) => {}
            Err(reason) => return Classification::Uncertain(reason),
        }
        Classification::Decided(())
    }

    /// Stage the replacement in row-major order. Only a certified
    /// divisor of full nominal degree and a matching source extent
    /// permit `Ok(None)`, meaning that the existing rows already suffice.
    fn axis_replacement(
        &self,
        axis: usize,
        modulus: &[Real],
        policy: hyperlimit::PredicatePolicy,
    ) -> Result<Option<Self>, UncertaintyReason> {
        use UncertaintyReason::{BudgetExhausted, StorageUnavailable, Unsupported};

        crate::work_budget::check_work().map_err(|_| BudgetExhausted)?;
        let source_axis_dimension = *self.dimensions.get(axis).ok_or(Unsupported)?;
        let divisor = CertifiedPolynomialDivisor::new(modulus, policy);
        crate::work_budget::check_work().map_err(|_| BudgetExhausted)?;
        let divisor = divisor?;
        let target_axis_dimension = modulus.len() - 1;
        if source_axis_dimension == target_axis_dimension
            && source_axis_dimension == divisor.degree()
        {
            return Ok(None);
        }
        let mut dimensions = self.copy_dimensions().ok_or(StorageUnavailable)?;
        dimensions[axis] = target_axis_dimension;
        let mut reduced = Self::zero(dimensions).ok_or(StorageUnavailable)?;
        // Positive extents and a validated coefficient count bound every
        // stride and source index. The output has also passed this check.
        let axis_stride = self.dimensions[axis + 1..].iter().product::<usize>();
        let fiber_count = self.coefficients.len() / source_axis_dimension;
        let mut fiber = reserved_row(source_axis_dimension).map_err(|_| StorageUnavailable)?;
        for fiber_index in 0..fiber_count {
            crate::work_budget::check_work().map_err(|_| BudgetExhausted)?;
            let outer = fiber_index / axis_stride;
            let inner = fiber_index % axis_stride;
            let source_base = outer * source_axis_dimension * axis_stride + inner;
            let stored_nonzero = (0..source_axis_dimension).any(|power| {
                !self.coefficients[source_base + power * axis_stride]
                    .exact_rational_ref()
                    .is_some_and(|coefficient| coefficient.is_zero())
            });
            if !stored_nonzero {
                continue;
            }
            fiber.extend(
                (0..source_axis_dimension)
                    .map(|power| self.coefficients[source_base + power * axis_stride].clone()),
            );
            divisor
                .remainder_in_place(&mut fiber)
                .map_err(|_| StorageUnavailable)?;
            let target_base = outer * target_axis_dimension * axis_stride + inner;
            for (power, coefficient) in fiber.drain(..).enumerate() {
                debug_assert!(power < target_axis_dimension);
                let target = target_base + power * axis_stride;
                reduced.coefficients[target] = coefficient;
            }
        }
        crate::work_budget::check_work().map_err(|_| BudgetExhausted)?;
        Ok(Some(reduced))
    }

    /// Add or subtract coefficientwise. Equal shapes reuse the flat order.
    /// Otherwise pad to the larger extent per axis. Rank mismatch, size
    /// overflow or a refused shape, coefficient or stride row returns `None`.
    fn combine(&self, other: &Self, subtract: bool) -> Option<Self> {
        if self.dimensions.len() != other.dimensions.len() {
            return None;
        }
        let mut dimensions = self.copy_dimensions()?;
        if self.dimensions == other.dimensions {
            let mut coefficients = reserved_row(self.coefficients.len()).ok()?;
            coefficients.extend(self.coefficients.iter().zip(&other.coefficients).map(
                |(left, right)| {
                    if subtract { left - right } else { left + right }
                },
            ));
            // Equal extents give equal lengths, so zip preserves the full row.
            return Some(Self {
                dimensions,
                coefficients,
            });
        }
        for (extent, other_extent) in dimensions.iter_mut().zip(&other.dimensions) {
            *extent = (*extent).max(*other_extent);
        }
        let mut result = Self::zero(dimensions)?;
        let target_strides = row_major_strides(&result.dimensions)?;
        for (source, subtract_source) in [(self, false), (other, subtract)] {
            for (index, coefficient) in source.coefficients.iter().enumerate() {
                let target = embedded_flat_index(&source.dimensions, &target_strides, index)?;
                if subtract_source {
                    result.coefficients[target] -= coefficient;
                } else {
                    result.coefficients[target] += coefficient;
                }
            }
        }
        Some(result)
    }
}

/// Status for one exact constrained tensor-axis resultant.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum TensorConstraintResultantStatus {
    /// The retained-axis tensor contains the resultant against the monic constraint.
    Constructed,
    /// The promotion charge or instrumented work during elimination exhausted the active scope.
    BudgetExhausted,
    /// The input tensor shape was invalid for axis elimination.
    InvalidAxis,
    /// A coefficient remained unknown after bounded refinement and the strict
    /// exact predicate cascade.
    UndecidedCoefficient,
    /// The supplied univariate constraint was empty or constant.
    InvalidConstraint,
    /// Retained tensor dimensions overflowed the host index type.
    DimensionOverflow,
    /// A required dense tensor or quotient matrix could not be reserved.
    AllocationFailed,
    /// One sampled exact univariate resultant failed.
    ResultantError,
    /// A sampled line could not be converted to the power basis, including when
    /// trailing-coefficient classification during interpolation remained undecided.
    InterpolationDivisionFailed,
}

/// Exact report for eliminating one dense tensor axis.
#[derive(Clone, Debug, PartialEq)]
pub struct TensorConstraintResultantReport {
    /// Final construction status.
    pub status: TensorConstraintResultantStatus,
    /// Removed source axis.
    pub eliminated_axis: usize,
    /// Conservative power degree bounds on the retained axes.
    pub degree_bounds: Vec<usize>,
    /// Norm over every root of the monic constraint, with its signed coefficient scale and multiplicities.
    pub resultant: Option<DenseTensorPolynomial>,
    /// Sampled univariate resultant error, when applicable.
    pub resultant_error: Option<UnivariateResultantError>,
    /// Compact diagnostic reason.
    pub message: Option<String>,
}

/// Eliminates one tensor axis constrained to a univariate algebraic root.
///
/// The constraint is normalized to monic form. Multiplying it by a nonzero
/// scalar leaves the result unchanged. Multiplying the tensor by a scalar
/// scales the result by that scalar raised to the source constraint degree,
/// including when a sampled fiber drops degree.
/// The output axis order is the input order with `eliminated_axis` removed.
/// For a quadratic constraint and an input of degree at most one on the
/// eliminated axis, use the two coefficient fibers directly. The compact
/// output shape is checked before convolution. An extent product outside
/// `usize` gives [`TensorConstraintResultantStatus::DimensionOverflow`].
/// A refused fiber, quotient matrix or product row gives [`TensorConstraintResultantStatus::AllocationFailed`].
/// Scalar internals, diagnostics and the general interpolation path can
/// still allocate independently.
/// A work budget charges one promotion before constraint normalization or
/// elimination. A denied attempt returns no resultant tensor.
pub fn resultant_tensor_polynomial_univariate_constraint(
    polynomial: &DenseTensorPolynomial,
    constraint: &[Real],
    eliminated_axis: usize,
    min_precision: i32,
) -> TensorConstraintResultantReport {
    let report = |status, degree_bounds, resultant, resultant_error, message| {
        TensorConstraintResultantReport {
            status,
            eliminated_axis,
            degree_bounds,
            resultant,
            resultant_error,
            message,
        }
    };
    let exhausted = |error: crate::work_budget::BudgetExceeded| {
        report(
            TensorConstraintResultantStatus::BudgetExhausted,
            Vec::new(),
            None,
            None,
            Some(error.to_string()),
        )
    };
    if polynomial.dimensions.is_empty() || eliminated_axis >= polynomial.dimensions.len() {
        return report(
            TensorConstraintResultantStatus::InvalidAxis,
            Vec::new(),
            None,
            None,
            Some("tensor resultant requires one valid eliminated axis".to_owned()),
        );
    }
    if let Err(error) =
        crate::work_budget::consume(crate::work_budget::WorkKind::AlgebraicPromotion, 1)
    {
        return exhausted(error);
    }
    let unavailable = || {
        report(
            TensorConstraintResultantStatus::AllocationFailed,
            Vec::new(),
            None,
            None,
            None,
        )
    };
    let constraint = match normalized_constraint(constraint, min_precision) {
        Ok(constraint) => constraint,
        Err(TensorConstraintResultantStatus::AllocationFailed) => return unavailable(),
        Err(TensorConstraintResultantStatus::InvalidConstraint) => {
            return report(
                TensorConstraintResultantStatus::InvalidConstraint,
                Vec::new(),
                None,
                None,
                Some("tensor resultant requires a nonconstant constraint".to_owned()),
            );
        }
        Err(status) => {
            return report(
                status,
                Vec::new(),
                None,
                None,
                Some("constraint degree or monic normalization was undecided".to_owned()),
            );
        }
    };
    let constraint_degree = constraint.len() - 1;

    // A tensor nominally linear in the eliminated variable has a closed-form
    // norm for a quadratic source constraint. For
    //
    //     g(x) = c0 + c1*x + c2*x^2,   f(x) = A + B*x,
    //
    // `Res(g,f) = c2*A^2 - c1*A*B + c0*B^2`. The identity also holds when
    // `B` is exactly zero, so requiring a sign decision for every trailing
    // coefficient before selecting this path would create a predicate hole
    // precisely at quotient-ring degree drops.
    if polynomial.dimensions[eliminated_axis] <= 2 && constraint_degree == 2 {
        // Both slices are bounded by the validated input. Each power
        // exists when requested, so a missing slice means refused storage.
        let Some(a) = tensor_axis_coefficient(polynomial, eliminated_axis, 0) else {
            return unavailable();
        };
        let Some(b) = (if polynomial.dimensions[eliminated_axis] == 2 {
            tensor_axis_coefficient(polynomial, eliminated_axis, 1)
        } else {
            a.scale(&Real::zero())
        }) else {
            return unavailable();
        };
        if !quadratic_norm_fits(&a.dimensions, &b.dimensions) {
            return report(
                TensorConstraintResultantStatus::DimensionOverflow,
                Vec::new(),
                None,
                None,
                Some("quadratic norm dimensions overflow the host index".to_owned()),
            );
        }
        let Some(resultant) = a
            .multiply(&a)
            .and_then(|a_squared| a_squared.scale(&constraint[2]))
            .and_then(|a_squared| {
                a.multiply(&b)
                    .and_then(|product| product.scale(&constraint[1]))
                    .and_then(|product| a_squared.subtract(&product))
            })
            .and_then(|retained| {
                b.multiply(&b)
                    .and_then(|b_squared| b_squared.scale(&constraint[0]))
                    .and_then(|b_squared| retained.add(&b_squared))
            })
        else {
            if let Some(error) = crate::work_budget::exhaustion() {
                return exhausted(error);
            }
            return unavailable();
        };
        let Ok(mut degree_bounds) = reserved_row(polynomial.dimensions.len() - 1) else {
            return unavailable();
        };
        for (axis, extent) in polynomial.dimensions.iter().enumerate() {
            if axis != eliminated_axis {
                degree_bounds.push((extent - 1).saturating_mul(2));
            }
        }
        // The product fits the conservative bound even when compacted fibers have smaller extents.
        // Callers may immediately reduce still-selected axes in their
        // quotient rings, so forcing zero decisions here adds no authority.
        return report(
            TensorConstraintResultantStatus::Constructed,
            degree_bounds,
            Some(resultant),
            None,
            None,
        );
    }
    let Ok(mut retained_axes) = reserved_row(polynomial.dimensions.len() - 1) else {
        return unavailable();
    };
    retained_axes.extend((0..polynomial.dimensions.len()).filter(|axis| *axis != eliminated_axis));
    let degrees = match certified_tensor_degrees(polynomial, min_precision) {
        Ok(Some(degrees)) => degrees,
        Ok(None) => {
            let retained_rank = polynomial.dimensions.len() - 1;
            let dimensions = vec![1; retained_rank];
            let zero = DenseTensorPolynomial::try_new(dimensions, vec![Real::zero()])
                .expect("a scalar zero tensor has a valid shape");
            return report(
                TensorConstraintResultantStatus::Constructed,
                vec![0; retained_rank],
                Some(zero),
                None,
                None,
            );
        }
        Err(()) => {
            return report(
                TensorConstraintResultantStatus::UndecidedCoefficient,
                Vec::new(),
                None,
                None,
                Some("tensor polynomial degree was not certified exactly".to_owned()),
            );
        }
    };
    // When only one retained axis remains, construct its exact quotient-ring
    // norm directly. This avoids reconstructing a high-degree univariate
    // resultant from an exact integer sample grid and preserves its scalar content. The bounded determinant dimension is
    // the selected source degree, not the retained fiber degree.
    if retained_axes.len() == 1 {
        let retained_axis = retained_axes[0];
        // Degree certification has already proved every higher stored
        // retained-axis coefficient zero. Reuse that evidence instead of
        // materializing nominal padding into the quotient-ring determinant.
        let retained_count = degrees[retained_axis] + 1;
        let mut fiber_coefficients = Vec::new();
        if fiber_coefficients
            .try_reserve_exact(retained_count)
            .is_err()
        {
            return report(
                TensorConstraintResultantStatus::AllocationFailed,
                vec![
                    polynomial.dimensions[retained_axis]
                        .saturating_sub(1)
                        .saturating_mul(constraint_degree),
                ],
                None,
                None,
                Some("direct quotient-ring fiber storage could not be reserved".to_owned()),
            );
        }
        for retained_power in 0..retained_count {
            let mut fiber = Vec::new();
            if fiber
                .try_reserve_exact(polynomial.dimensions[eliminated_axis])
                .is_err()
            {
                return report(
                    TensorConstraintResultantStatus::AllocationFailed,
                    vec![
                        polynomial.dimensions[retained_axis]
                            .saturating_sub(1)
                            .saturating_mul(constraint_degree),
                    ],
                    None,
                    None,
                    Some("direct quotient-ring source fiber could not be reserved".to_owned()),
                );
            }
            for eliminated_power in 0..polynomial.dimensions[eliminated_axis] {
                let mut exponents = vec![0; polynomial.dimensions.len()];
                exponents[eliminated_axis] = eliminated_power;
                exponents[retained_axis] = retained_power;
                fiber.push(
                    polynomial
                        .coefficient(&exponents)
                        .expect("both powers are within the validated source shape")
                        .clone(),
                );
            }
            fiber_coefficients.push(fiber);
        }
        let coefficients = match quotient_ring_fiber_resultant_polynomial(
            &constraint,
            &fiber_coefficients,
            8,
            FiberNormScale::MonicResultant,
        ) {
            Ok(result) => result,
            Err(_) => return unavailable(),
        };
        if let Some(coefficients) = coefficients {
            let degree = coefficients.len().saturating_sub(1);
            let resultant = DenseTensorPolynomial::try_new(vec![coefficients.len()], coefficients)
                .expect("a direct univariate quotient-ring norm has a valid dense shape");
            return report(
                TensorConstraintResultantStatus::Constructed,
                vec![degree],
                Some(resultant),
                None,
                None,
            );
        }
        // A declined specialization can fall back to the grid only while the scope is live.
        if let Some(error) = crate::work_budget::exhaustion() {
            return exhausted(error);
        }
    }
    let Some(degree_bounds) = retained_axes
        .iter()
        .map(|axis| degrees[*axis].checked_mul(constraint_degree))
        .collect::<Option<Vec<_>>>()
    else {
        return report(
            TensorConstraintResultantStatus::DimensionOverflow,
            Vec::new(),
            None,
            None,
            Some("tensor resultant degree multiplication overflowed".to_owned()),
        );
    };
    let Some(sample_dimensions) = degree_bounds
        .iter()
        .map(|degree| degree.checked_add(1))
        .collect::<Option<Vec<_>>>()
    else {
        return report(
            TensorConstraintResultantStatus::DimensionOverflow,
            degree_bounds,
            None,
            None,
            Some("tensor resultant sample dimension overflowed".to_owned()),
        );
    };
    let Some(sample_count) = checked_coefficient_count(&sample_dimensions) else {
        return report(
            TensorConstraintResultantStatus::DimensionOverflow,
            degree_bounds,
            None,
            None,
            Some("tensor resultant sample grid overflowed".to_owned()),
        );
    };
    let mut samples = Vec::new();
    if samples.try_reserve_exact(sample_count).is_err() {
        return report(
            TensorConstraintResultantStatus::AllocationFailed,
            degree_bounds,
            None,
            None,
            Some("tensor resultant sample grid could not be reserved".to_owned()),
        );
    }
    for sample_index in 0..sample_count {
        let sample_exponents = exponents(&sample_dimensions, sample_index);
        let retained_values = sample_exponents
            .iter()
            .map(|value| Real::from(*value as u64))
            .collect::<Vec<_>>();
        let fiber = evaluate_retained_tensor_fiber(
            polynomial,
            eliminated_axis,
            &retained_axes,
            &retained_values,
        );
        let resultant = match resultant_univariate_polynomials(&constraint, &fiber, min_precision) {
            Ok(resultant) => resultant.resultant,
            Err(error) => {
                return report(
                    TensorConstraintResultantStatus::ResultantError,
                    degree_bounds,
                    None,
                    Some(error),
                    Some("one exact tensor-grid resultant failed".to_owned()),
                );
            }
        };
        samples.push(resultant);
    }
    if interpolate_tensor_grid(&mut samples, &sample_dimensions, min_precision).is_none() {
        return report(
            TensorConstraintResultantStatus::InterpolationDivisionFailed,
            degree_bounds,
            None,
            None,
            Some("exact tensor-grid interpolation failed".to_owned()),
        );
    }
    let resultant = match canonical_tensor(sample_dimensions, samples, min_precision) {
        Ok(resultant) => resultant,
        Err(CanonicalTensorError::UndecidedCoefficient) => {
            return report(
                TensorConstraintResultantStatus::UndecidedCoefficient,
                degree_bounds,
                None,
                None,
                Some("interpolated tensor degree was not certified exactly".to_owned()),
            );
        }
        Err(CanonicalTensorError::DimensionOverflow) => {
            return report(
                TensorConstraintResultantStatus::DimensionOverflow,
                degree_bounds,
                None,
                None,
                Some("canonical tensor dimensions overflowed".to_owned()),
            );
        }
        Err(CanonicalTensorError::AllocationFailed) => {
            return report(
                TensorConstraintResultantStatus::AllocationFailed,
                degree_bounds,
                None,
                None,
                Some("canonical tensor could not be reserved".to_owned()),
            );
        }
    };
    report(
        TensorConstraintResultantStatus::Constructed,
        degree_bounds,
        Some(resultant),
        None,
        None,
    )
}

/// A² and B² occupy extents 2a − 1 and 2b − 1. Their padded sum
/// bounds every intermediate, including AB. Both slices have the same
/// retained axes and strictly positive extents. The scalar shape fits.
fn quadratic_norm_fits(a: &[usize], b: &[usize]) -> bool {
    a.iter()
        .zip(b)
        .try_fold(1_usize, |count, (&x, &y)| {
            let extent = x.max(y);
            count.checked_mul((extent - 1).checked_add(extent)?)
        })
        .is_some()
}

/// Certify the degree before reserving the monic row. Skip all certified
/// trailing zeros. Distinguish a constant or empty constraint from an
/// unresolved degree or reciprocal and a refused coefficient buffer.
fn normalized_constraint(
    constraint: &[Real],
    min_precision: i32,
) -> Result<Vec<Real>, TensorConstraintResultantStatus> {
    use TensorConstraintResultantStatus as Status;
    let row =
        certified_prefix(constraint, min_precision).map_err(|()| Status::UndecidedCoefficient)?;
    if row.len() <= 1 {
        return Err(Status::InvalidConstraint);
    }
    let leading = &row[row.len() - 1];
    let reciprocal = crate::policy_division::reciprocal_after_certified_nonzero(leading)
        .map_err(|_| Status::UndecidedCoefficient)?;
    let mut normalized = reserved_row(row.len()).map_err(|_| Status::AllocationFailed)?;
    normalized.extend(row.iter().map(|coefficient| coefficient * &reciprocal));
    Ok(normalized)
}

/// Keep rational payloads and replace other coefficients by a compact exact tower or rational normal form when available.
pub(crate) fn compact_exact_coefficients(mut coefficients: Vec<Real>) -> Vec<Real> {
    for coefficient in &mut coefficients {
        // A rational-class Real has no arithmetic DAG to collapse. Preserve
        // its storage directly; Rational operations already consult the lazy
        // canonical-coordinate cache when numeric normalization is required.
        if coefficient.exact_rational_ref().is_some() {
            continue;
        }
        if let Some(compact) = coefficient.compact_quadratic_tower() {
            *coefficient = compact;
        } else if let Some(rational) = coefficient.exact_rational_normal_form() {
            *coefficient = Real::new(rational);
        }
    }
    coefficients
}

/// Reserve the caller's requested rank before filling each new axis with its constant term.
pub(crate) fn unit_extents(rank: usize) -> Option<Vec<usize>> {
    let mut dimensions = Vec::new();
    dimensions.try_reserve_exact(rank).ok()?;
    dimensions.resize(rank, 1);
    Some(dimensions)
}

/// Multiply the extents with checked host arithmetic. The empty product for a scalar has one coefficient.
fn checked_coefficient_count(dimensions: &[usize]) -> Option<usize> {
    dimensions
        .iter()
        .try_fold(1_usize, |count, dimension| count.checked_mul(*dimension))
}

/// Extract a fixed power slice, dropping only outer padding proved zero by its stored rational representation. Keep the retained axes in source order.
fn tensor_axis_coefficient(
    polynomial: &DenseTensorPolynomial,
    axis: usize,
    power: usize,
) -> Option<DenseTensorPolynomial> {
    if axis >= polynomial.dimensions.len() || power >= polynomial.dimensions[axis] {
        return None;
    }
    let mut dimensions = polynomial.copy_dimensions()?;
    dimensions.remove(axis);
    let count = checked_coefficient_count(&dimensions)?;
    let mut source = reserved_row(polynomial.dimensions.len()).ok()?;
    source.resize(polynomial.dimensions.len(), 0);
    source[axis] = power;
    let mut compact_dimensions = unit_extents(dimensions.len())?;
    let mut nonzero = false;
    for _ in 0..count {
        if !stored_rational_zero(polynomial.coefficient(&source)?) {
            nonzero = true;
            for (retained_axis, extent) in compact_dimensions.iter_mut().enumerate() {
                let source_axis = retained_axis + usize::from(retained_axis >= axis);
                *extent = (*extent).max(source[source_axis] + 1);
            }
        }
        advance_retained_tensor_exponents(&mut source, &dimensions, axis);
    }
    if !nonzero {
        return DenseTensorPolynomial::zero(compact_dimensions);
    }
    let compact_count = checked_coefficient_count(&compact_dimensions)?;
    let mut coefficients = Vec::new();
    coefficients.try_reserve_exact(compact_count).ok()?;
    source.fill(0);
    source[axis] = power;
    for _ in 0..compact_count {
        coefficients.push(polynomial.coefficient(&source)?.clone());
        advance_retained_tensor_exponents(&mut source, &compact_dimensions, axis);
    }
    DenseTensorPolynomial::try_new(compact_dimensions, coefficients)
}

/// Advance one row-major position in the retained box while leaving the removed-axis power fixed. The last position wraps to zero.
#[inline]
fn advance_retained_tensor_exponents(
    source: &mut [usize],
    retained_dimensions: &[usize],
    removed_axis: usize,
) {
    for retained_axis in (0..retained_dimensions.len()).rev() {
        let source_axis = retained_axis + usize::from(retained_axis >= removed_axis);
        source[source_axis] += 1;
        if source[source_axis] < retained_dimensions[retained_axis] {
            break;
        }
        source[source_axis] = 0;
    }
}

/// Flatten an in-bounds exponent tuple in a validated shape, with the last axis contiguous.
fn flat_index(dimensions: &[usize], exponents: &[usize]) -> usize {
    dimensions
        .iter()
        .zip(exponents)
        .fold(0_usize, |index, (dimension, exponent)| {
            index * dimension + exponent
        })
}

/// Compute each axis stride from right to left, declining an overflowing extent product.
pub(crate) fn row_major_strides(dimensions: &[usize]) -> Option<Vec<usize>> {
    let mut strides = reserved_row(dimensions.len()).ok()?;
    strides.extend_from_slice(dimensions);
    compute_row_major_strides(&mut strides)?;
    Some(strides)
}

/// Replace extents by their suffix products, rejecting a grid whose
/// total count would overflow. Callers discard the row on failure.
fn compute_row_major_strides(extents: &mut [usize]) -> Option<()> {
    let mut stride = 1_usize;
    for extent in extents.iter_mut().rev() {
        let next = stride.checked_mul(*extent)?;
        *extent = stride;
        stride = next;
    }
    Some(())
}

/// Decode an index in the source shape and re-encode its powers using the target strides. Checked arithmetic rejects overflow.
pub(crate) fn embedded_flat_index(
    source_dimensions: &[usize],
    target_strides: &[usize],
    mut source_index: usize,
) -> Option<usize> {
    let mut target_index = 0_usize;
    for axis in (0..source_dimensions.len()).rev() {
        let exponent = source_index % source_dimensions[axis];
        source_index /= source_dimensions[axis];
        target_index = target_index.checked_add(exponent.checked_mul(target_strides[axis])?)?;
    }
    Some(target_index)
}

/// Recognize zero only from a stored rational coefficient, without a scalar sign query.
fn stored_rational_zero(coefficient: &Real) -> bool {
    coefficient
        .exact_rational_ref()
        .is_some_and(|value| value.is_zero())
}

/// Return stored nonzero terms embedded in a common target shape. Asking an
/// opaque coefficient for `zero_status()` can launch unbounded refinement, so
/// only a represented rational zero is omitted.
fn embedded_nonzero_terms<'a>(
    polynomial: &'a DenseTensorPolynomial,
    target_strides: &[usize],
) -> Option<Vec<(usize, &'a Real)>> {
    let count = polynomial
        .coefficients
        .iter()
        .filter(|coefficient| !stored_rational_zero(coefficient))
        .count();
    let mut terms = Vec::new();
    terms.try_reserve_exact(count).ok()?;
    for (source_index, coefficient) in polynomial.coefficients.iter().enumerate() {
        if !stored_rational_zero(coefficient) {
            terms.push((
                embedded_flat_index(&polynomial.dimensions, target_strides, source_index)?,
                coefficient,
            ));
        }
    }
    Some(terms)
}

/// Decode a validated flat index into ascending-power coordinates using successive extent remainders.
fn exponents(dimensions: &[usize], mut index: usize) -> Vec<usize> {
    let mut exponents = vec![0; dimensions.len()];
    for axis in (0..dimensions.len()).rev() {
        exponents[axis] = index % dimensions[axis];
        index /= dimensions[axis];
    }
    exponents
}

/// Find the largest power on each axis among proved nonzero coefficients. Return an absent degree tuple for the zero tensor and fail on an unresolved sign.
#[inline]
fn certified_tensor_degrees(
    polynomial: &DenseTensorPolynomial,
    min_precision: i32,
) -> Result<Option<Vec<usize>>, ()> {
    let mut degrees = None;
    for (index, coefficient) in polynomial.coefficients.iter().enumerate() {
        match coefficient.certified_sign_until(min_precision) {
            CertifiedRealSign::Known {
                sign: RealSign::Zero,
                ..
            } => {}
            CertifiedRealSign::Known { .. } => {
                let source = exponents(&polynomial.dimensions, index);
                let degrees = degrees.get_or_insert_with(|| vec![0; polynomial.dimensions.len()]);
                for (degree, exponent) in degrees.iter_mut().zip(source) {
                    *degree = (*degree).max(exponent);
                }
            }
            CertifiedRealSign::Unknown { .. } => {
                match crate::policy_division::strict_sign_after_refinement_failure(coefficient) {
                    Some(RealSign::Zero) => {}
                    Some(RealSign::Negative | RealSign::Positive) => {
                        let source = exponents(&polynomial.dimensions, index);
                        let degrees =
                            degrees.get_or_insert_with(|| vec![0; polynomial.dimensions.len()]);
                        for (degree, exponent) in degrees.iter_mut().zip(source) {
                            *degree = (*degree).max(exponent);
                        }
                    }
                    None => return Err(()),
                }
            }
        }
    }
    Ok(degrees)
}

/// Evaluate every retained axis at its grid coordinate and accumulate a univariate polynomial on the eliminated axis. Skip only stored rational zeros.
fn evaluate_retained_tensor_fiber(
    polynomial: &DenseTensorPolynomial,
    eliminated_axis: usize,
    retained_axes: &[usize],
    retained_values: &[Real],
) -> Vec<Real> {
    let powers = retained_axes
        .iter()
        .zip(retained_values)
        .map(|(axis, value)| {
            let mut powers = Vec::with_capacity(polynomial.dimensions[*axis]);
            let mut power = Real::one();
            for _ in 0..polynomial.dimensions[*axis] {
                powers.push(power.clone());
                power *= value;
            }
            powers
        })
        .collect::<Vec<_>>();
    let mut fiber = vec![Real::zero(); polynomial.dimensions[eliminated_axis]];
    for (index, coefficient) in polynomial.coefficients.iter().enumerate() {
        // Nominal dense shapes commonly carry explicit rational padding.
        // Degree certification has already handled semantic zero decisions;
        // this is only a no-refinement arithmetic fast path, so every opaque
        // or otherwise unknown exact coefficient still participates.
        if coefficient
            .exact_rational_ref()
            .is_some_and(|value| value.is_zero())
        {
            continue;
        }
        let source = exponents(&polynomial.dimensions, index);
        let mut value = coefficient.clone();
        for ((axis, powers), _) in retained_axes.iter().zip(&powers).zip(retained_values) {
            value *= &powers[source[*axis]];
        }
        fiber[source[eliminated_axis]] += value;
    }
    fiber
}

/// Convert node values at consecutive integers into power-basis coefficients in place, one axis at a time. Fail if the shape or an interpolation step is unavailable.
fn interpolate_tensor_grid(
    values: &mut [Real],
    dimensions: &[usize],
    min_precision: i32,
) -> Option<()> {
    let total = checked_coefficient_count(dimensions)?;
    if values.len() != total {
        return None;
    }
    for axis in 0..dimensions.len() {
        let length = dimensions[axis];
        let stride = checked_coefficient_count(&dimensions[axis + 1..])?;
        let outer = total.checked_div(length.checked_mul(stride)?)?;
        for outer_index in 0..outer {
            for inner_index in 0..stride {
                let line = (0..length)
                    .map(|power| {
                        values[outer_index * length * stride + power * stride + inner_index].clone()
                    })
                    .collect::<Vec<_>>();
                let coefficients = interpolate_integer_values(&line, min_precision)?;
                for (power, coefficient) in coefficients.into_iter().enumerate() {
                    values[outer_index * length * stride + power * stride + inner_index] =
                        coefficient;
                }
            }
        }
    }
    Some(())
}

/// Reconstruct consecutive-node samples using forward differences and falling factorials. Certify trailing zeros and pad back to the original line length.
fn interpolate_integer_values(values: &[Real], min_precision: i32) -> Option<Vec<Real>> {
    if values.is_empty() {
        return None;
    }
    let mut result = vec![Real::zero(); values.len()];
    let mut differences = values.to_vec();
    let mut falling_factorial = vec![Real::one()];
    let mut factorial = Real::one();
    for order in 0..values.len() {
        let scale = (differences[0].clone() / &factorial).ok()?;
        for (coefficient, basis) in result.iter_mut().zip(&falling_factorial) {
            *coefficient += basis * &scale;
        }
        for index in 0..differences.len() - 1 {
            differences[index] = &differences[index + 1] - &differences[index];
        }
        differences.pop();
        if order + 1 < values.len() {
            falling_factorial =
                multiply_by_linear_factor(falling_factorial, -Real::from(order as u64));
            factorial *= Real::from((order + 1) as u64);
        }
    }
    let trimmed = trim_trailing_zeroes(result, min_precision).ok()?;
    let mut padded = trimmed;
    padded.resize(values.len(), Real::zero());
    Some(padded)
}

/// Multiply ascending coefficients by x plus the supplied constant when extending the Newton basis.
fn multiply_by_linear_factor(polynomial: Vec<Real>, constant: Real) -> Vec<Real> {
    let mut result = vec![Real::zero(); polynomial.len() + 1];
    for (index, coefficient) in polynomial.into_iter().enumerate() {
        result[index] += &coefficient * &constant;
        result[index + 1] += coefficient;
    }
    result
}

/// Trim only certified zeros above the leading term, using strict fallback after bounded refinement. Represent a zero input by one zero coefficient.
#[inline]
fn trim_trailing_zeroes(mut coefficients: Vec<Real>, min_precision: i32) -> Result<Vec<Real>, ()> {
    let length = certified_prefix(&coefficients, min_precision)?.len();
    coefficients.truncate(length);
    if length == 0 {
        coefficients.push(Real::zero());
    }
    Ok(coefficients)
}

/// Borrow through the last certified nonzero coefficient. An empty
/// prefix represents zero. Stop if strict refinement cannot decide the degree.
fn certified_prefix(coefficients: &[Real], min_precision: i32) -> Result<&[Real], ()> {
    for (index, coefficient) in coefficients.iter().enumerate().rev() {
        match coefficient.certified_sign_until(min_precision) {
            CertifiedRealSign::Known {
                sign: RealSign::Zero,
                ..
            } => {}
            CertifiedRealSign::Known { .. } => return Ok(&coefficients[..=index]),
            CertifiedRealSign::Unknown { .. } => {
                return strict_prefix(&coefficients[..=index], min_precision);
            }
        }
    }
    Ok(&[])
}

/// Resume at the unresolved term under the strict policy. Return the
/// nonzero prefix, an empty slice for zero or an error for an undecided sign.
#[cold]
fn strict_prefix(coefficients: &[Real], min_precision: i32) -> Result<&[Real], ()> {
    for (index, coefficient) in coefficients.iter().enumerate().rev() {
        match crate::policy_division::strict_sign_after_refinement(coefficient, min_precision) {
            Some(RealSign::Zero) => {}
            Some(RealSign::Negative | RealSign::Positive) => return Ok(&coefficients[..=index]),
            None => return Err(()),
        }
    }
    Ok(&[])
}

/// Failure certifying or materializing the compact retained tensor.
enum CanonicalTensorError {
    /// A coefficient needed to decide the output degree could not be classified.
    UndecidedCoefficient,
    /// The extents or supplied coefficient count do not form a representable shape.
    DimensionOverflow,
    /// The canonical coefficient vector could not be reserved.
    AllocationFailed,
}

/// Certify a dense tensor’s support bounds and copy the enclosing rectangular coefficient block. An all-zero tensor has extent one on each axis.
fn canonical_tensor(
    dimensions: Vec<usize>,
    coefficients: Vec<Real>,
    min_precision: i32,
) -> Result<DenseTensorPolynomial, CanonicalTensorError> {
    let source = DenseTensorPolynomial::try_new(dimensions, coefficients)
        .ok_or(CanonicalTensorError::DimensionOverflow)?;
    let Some(degrees) = certified_tensor_degrees(&source, min_precision)
        .map_err(|()| CanonicalTensorError::UndecidedCoefficient)?
    else {
        return DenseTensorPolynomial::try_new(
            vec![1; source.dimensions.len()],
            vec![Real::zero()],
        )
        .ok_or(CanonicalTensorError::DimensionOverflow);
    };
    let dimensions = degrees
        .iter()
        .map(|degree| degree.checked_add(1))
        .collect::<Option<Vec<_>>>()
        .ok_or(CanonicalTensorError::DimensionOverflow)?;
    let count =
        checked_coefficient_count(&dimensions).ok_or(CanonicalTensorError::DimensionOverflow)?;
    let mut coefficients = Vec::new();
    coefficients
        .try_reserve_exact(count)
        .map_err(|_| CanonicalTensorError::AllocationFailed)?;
    coefficients.resize(count, Real::zero());
    for (source_index, coefficient) in source.coefficients.into_iter().enumerate() {
        let source_exponents = exponents(&source.dimensions, source_index);
        if source_exponents
            .iter()
            .zip(&dimensions)
            .all(|(exponent, dimension)| exponent < dimension)
        {
            let target = flat_index(&dimensions, &source_exponents);
            coefficients[target] = coefficient;
        }
    }
    DenseTensorPolynomial::try_new(dimensions, coefficients)
        .ok_or(CanonicalTensorError::DimensionOverflow)
}

/// Independent coefficient, certified degree, layout, resource and composition witnesses.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::root_isolation::{
        IsolatedRootInterval, RootIsolationConfig, refine_isolated_univariate_polynomial_interval,
        square_free_part,
    };
    use hyperlimit::PredicatePolicy;

    /// The padded cross-axis shape can overflow even when each slice
    /// fits. Exercise the arithmetic boundary without a huge allocation.
    #[test]
    fn quadratic_norm_checks_the_full_padded_shape() {
        assert!(quadratic_norm_fits(&[], &[]));
        assert!(quadratic_norm_fits(&[usize::MAX / 2 + 1], &[1]));
        assert!(!quadratic_norm_fits(&[1], &[usize::MAX / 2 + 2]));
        let wide = 1_usize << (usize::BITS / 2);
        assert!(!quadratic_norm_fits(&[wide, 1], &[1, wide]));
    }

    /// Embed a signed fixture integer in the exact coefficient ring.
    fn real(value: i64) -> Real {
        Real::from(value)
    }

    /// Check scalar shortcuts and convolution against the same denied and admitted bit counts.
    #[test]
    fn scalar_tensor_products_observe_the_coefficient_bit_limit() {
        use crate::work_budget::{WorkKind, with_coefficient_bit_limit};
        let large = Real::from(1_i64 << 40);
        let scalar = DenseTensorPolynomial::try_new(vec![1], vec![large.clone()]).unwrap();
        let tensor =
            DenseTensorPolynomial::try_new(vec![2], vec![large.clone(), Real::one()]).unwrap();
        // Each product has a 2^80 coefficient: 82 numerator and denominator
        // bits against a 64-bit limit. Every operand order is unavailable.
        for (left, right) in [
            (&scalar, &tensor),
            (&tensor, &scalar),
            (&scalar, &scalar),
            (&tensor, &tensor),
        ] {
            let outcome = with_coefficient_bit_limit(64, || left.multiply(right));
            assert_eq!(
                outcome.result.unwrap_err().kind(),
                WorkKind::CoefficientGrowth
            );
            let wide = with_coefficient_bit_limit(128, || left.multiply(right));
            assert!(wide.result.unwrap().is_some());
        }
    }

    /// Construct the tagged relation t minus the sum of the source generators with one linear axis per variable.
    fn selected_sum_polynomial(radical_count: usize) -> DenseTensorPolynomial {
        let mut dimensions = vec![2; radical_count + 1];
        let count = checked_coefficient_count(&dimensions).unwrap();
        let mut coefficients = vec![Real::zero(); count];
        for axis in 0..radical_count {
            let mut exponent = vec![0; dimensions.len()];
            exponent[axis] = 1;
            coefficients[flat_index(&dimensions, &exponent)] = -Real::one();
        }
        let output_axis = radical_count;
        let mut exponent = vec![0; dimensions.len()];
        exponent[output_axis] = 1;
        coefficients[flat_index(&dimensions, &exponent)] = Real::one();
        DenseTensorPolynomial::try_new(std::mem::take(&mut dimensions), coefficients).unwrap()
    }

    /// Use dispatch counts to exclude a zero-status query when multiplying an opaque coefficient by one.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn dense_tensor_multiplication_does_not_refine_opaque_coefficients_for_zero_pruning() {
        let [_lower, upper] = Real::pi()
            .certified_rational_interval(-256)
            .expect("pi exposes a certified dyadic interval");
        let delayed_positive = Real::from(upper) - Real::pi();
        let left = DenseTensorPolynomial::try_new(vec![1], vec![delayed_positive.clone()])
            .expect("one opaque coefficient forms a tensor");
        let right = DenseTensorPolynomial::try_new(vec![1], vec![Real::one()])
            .expect("one exact coefficient forms a tensor");

        hyperreal::dispatch_trace::reset();
        let product = hyperreal::dispatch_trace::with_recording(|| {
            left.multiply(&right)
                .expect("opaque coefficients remain valid convolution terms")
        });
        let trace = hyperreal::dispatch_trace::take_trace();

        assert_eq!(product.coefficients(), &[delayed_positive]);
        assert_eq!(
            trace.operation_count("real", "zero_status"),
            0,
            "zero pruning must not launch an exact predicate on an opaque coefficient",
        );
    }

    /// Eliminate four distinct radical generators, then refine a root of the resulting degree-sixteen polynomial.
    #[test]
    fn rank_five_eliminates_four_selected_square_roots_without_a_degree_cap() {
        let mut polynomial = selected_sum_polynomial(4);
        for square in [2_i64, 3, 5, 7] {
            let report = resultant_tensor_polynomial_univariate_constraint(
                &polynomial,
                &[-real(square), Real::zero(), Real::one()],
                0,
                PredicatePolicy::MAX_REFINEMENT_PRECISION,
            );
            assert_eq!(report.status, TensorConstraintResultantStatus::Constructed);
            polynomial = report.resultant.unwrap();
        }
        assert_eq!(polynomial.dimensions(), &[17]);
        let refinement = refine_isolated_univariate_polynomial_interval(
            polynomial.coefficients(),
            &IsolatedRootInterval {
                lower: real(8),
                upper: real(9),
                exact_root: None,
                distinct_root_count: 1,
            },
            RootIsolationConfig {
                policy: PredicatePolicy::STRICT,
                max_interval_width: None,
                max_refinement_steps: 4,
            },
        );
        assert!(refinement.refined_interval.is_some(), "{refinement:?}");
    }

    /// Eliminate x and y from t−xy and recover t²−6 after square-free reduction.
    #[test]
    fn tensor_resultant_preserves_a_correlated_product_image() {
        let dimensions = vec![2, 2, 2];
        let mut coefficients = vec![Real::zero(); 8];
        coefficients[flat_index(&dimensions, &[0, 0, 1])] = Real::one();
        coefficients[flat_index(&dimensions, &[1, 1, 0])] = -Real::one();
        let mut polynomial = DenseTensorPolynomial::try_new(dimensions, coefficients).unwrap();
        for square in [2_i64, 3] {
            polynomial = resultant_tensor_polynomial_univariate_constraint(
                &polynomial,
                &[-real(square), Real::zero(), Real::one()],
                0,
                PredicatePolicy::MAX_REFINEMENT_PRECISION,
            )
            .resultant
            .unwrap();
        }
        // Both conjugates of the second selected root have the same squared
        // image, so the raw resultant correctly retains multiplicity. The
        // represented-value layer square-frees only after every source axis
        // has been eliminated.
        assert_eq!(polynomial.dimensions(), &[5]);
        assert_eq!(
            square_free_part(polynomial.coefficients().to_vec(), PredicatePolicy::STRICT).unwrap(),
            vec![real(-6), Real::zero(), Real::one()]
        );
    }

    /// Compare the norm of t²+xt+1 at x²=2 with its independent expansion t⁴+1.
    #[test]
    fn final_axis_quotient_norm_preserves_a_quadratic_source_fiber() {
        // P(x,t)=t²+x*t+1 over x²-2 has norm
        // (t²+1)²-2t²=t⁴+1. The final-axis shortcut must retain the same
        // exact univariate eliminant without grid interpolation.
        let polynomial = DenseTensorPolynomial::try_new(
            vec![2, 3],
            vec![real(1), real(0), real(1), real(0), real(1), real(0)],
        )
        .unwrap();
        let report = resultant_tensor_polynomial_univariate_constraint(
            &polynomial,
            &[real(-2), real(0), real(1)],
            0,
            PredicatePolicy::MAX_REFINEMENT_PRECISION,
        );
        assert_eq!(report.status, TensorConstraintResultantStatus::Constructed);
        assert_eq!(
            report.resultant.unwrap().coefficients(),
            &[real(1), real(0), real(0), real(0), real(1)]
        );
    }

    /// Check the linear-fiber norm when the linear coefficient has no sign at the initial precision.
    #[test]
    fn nominal_linear_quadratic_norm_does_not_require_leading_sign() {
        let [_lower, upper] = Real::pi()
            .certified_rational_interval(-256)
            .expect("pi exposes certified dyadic intervals");
        let delayed_positive = Real::from(upper) - Real::pi();
        assert!(matches!(
            delayed_positive.certified_sign_until(-128),
            CertifiedRealSign::Unknown { .. }
        ));
        // P(x,t)=1+t+b*x over x²-2. The exact norm
        // (1+t)²-2b² is valid without deciding whether the nominal linear
        // coefficient b vanishes.
        let polynomial = DenseTensorPolynomial::try_new(
            vec![2, 2],
            vec![
                Real::one(),
                Real::one(),
                delayed_positive.clone(),
                Real::zero(),
            ],
        )
        .unwrap();
        let report = resultant_tensor_polynomial_univariate_constraint(
            &polynomial,
            &[real(-2), Real::zero(), Real::one()],
            0,
            -128,
        );
        assert_eq!(report.status, TensorConstraintResultantStatus::Constructed);
        let result = report.resultant.unwrap();
        assert_eq!(result.dimensions(), &[3]);
        let expected = [
            Real::one() - real(2) * &delayed_positive * delayed_positive,
            real(2),
            Real::one(),
        ];
        assert!(
            result
                .coefficients()
                .iter()
                .zip(expected)
                .all(|(actual, expected)| {
                    matches!(
                        (actual - expected).certified_sign_until(-512),
                        CertifiedRealSign::Known {
                            sign: RealSign::Zero,
                            ..
                        }
                    )
                })
        );
    }

    /// Verify the coefficients of (1+t)² for a fiber constant on a quadratic source.
    #[test]
    fn constant_quadratic_norm_uses_the_same_nominal_fast_path() {
        let polynomial =
            DenseTensorPolynomial::try_new(vec![1, 2], vec![real(1), real(1)]).unwrap();
        let report = resultant_tensor_polynomial_univariate_constraint(
            &polynomial,
            &[real(-2), Real::zero(), Real::one()],
            0,
            PredicatePolicy::MAX_REFINEMENT_PRECISION,
        );
        assert_eq!(report.status, TensorConstraintResultantStatus::Constructed);
        assert_eq!(
            report.resultant.unwrap().coefficients(),
            &[real(1), real(2), real(1)]
        );
    }

    /// Distinguish an absent tensor axis from a constant constraint.
    #[test]
    fn tensor_resultant_reports_invalid_axes_and_constraints() {
        let polynomial = selected_sum_polynomial(1);
        assert_eq!(
            resultant_tensor_polynomial_univariate_constraint(
                &polynomial,
                &[Real::one()],
                0,
                PredicatePolicy::MAX_REFINEMENT_PRECISION,
            )
            .status,
            TensorConstraintResultantStatus::InvalidConstraint
        );
        assert_eq!(
            resultant_tensor_polynomial_univariate_constraint(
                &polynomial,
                &[Real::zero(), Real::one()],
                2,
                PredicatePolicy::MAX_REFINEMENT_PRECISION,
            )
            .status,
            TensorConstraintResultantStatus::InvalidAxis
        );
    }

    /// Exercise strict fallback for tensor degrees, trimming, compaction and independent-axis removal.
    #[test]
    fn tensor_resultant_helpers_complete_strict_exact_boundaries() {
        let positive = crate::test_support::exact_normal_positive();
        let normalized_zero = real(2).powi_i64(-3000).unwrap() - positive.clone();

        let polynomial = DenseTensorPolynomial::try_new(
            vec![2, 2],
            vec![
                normalized_zero.clone(),
                Real::zero(),
                Real::zero(),
                positive.clone(),
            ],
        )
        .unwrap();
        assert_eq!(
            certified_tensor_degrees(&polynomial, -64),
            Ok(Some(vec![1, 1]))
        );
        assert_eq!(
            trim_trailing_zeroes(
                vec![real(1), positive.clone(), normalized_zero.clone()],
                -64,
            )
            .unwrap()
            .len(),
            2
        );
        let canonical = match canonical_tensor(
            vec![3],
            vec![real(1), positive.clone(), normalized_zero.clone()],
            -64,
        ) {
            Ok(canonical) => canonical,
            Err(_) => panic!("strict degree certification should canonicalize the tensor"),
        };
        assert_eq!(canonical.dimensions(), &[2]);

        let mut independent =
            DenseTensorPolynomial::try_new(vec![2, 1], vec![real(1), normalized_zero]).unwrap();
        assert_eq!(
            independent.remove_independent_axis(0, -64),
            Classification::Decided(true)
        );
        assert_eq!(independent.coefficients(), &[real(1)]);

        let terminal = crate::test_support::terminal_zero();
        let mut unsupported =
            DenseTensorPolynomial::try_new(vec![2, 1], vec![real(1), terminal.clone()]).unwrap();
        assert_eq!(certified_tensor_degrees(&unsupported, -64), Err(()));
        let original = unsupported.clone();
        assert_eq!(
            unsupported.remove_independent_axis(0, -64),
            Classification::Uncertain(UncertaintyReason::RealSign)
        );
        assert_eq!(unsupported, original);
        assert_eq!(trim_trailing_zeroes(vec![real(1), terminal], -64), Err(()));
    }

    /// Normalize a source with an exactly vanishing high coefficient and reject an unresolved degree.
    #[test]
    fn constrained_tensor_resultant_uses_strict_constraint_normalization() {
        let positive = crate::test_support::exact_normal_positive();
        let normalized_zero = real(2).powi_i64(-3000).unwrap() - positive.clone();
        let polynomial =
            DenseTensorPolynomial::try_new(vec![2, 2], vec![real(0), real(1), real(1), real(0)])
                .unwrap();
        let report = resultant_tensor_polynomial_univariate_constraint(
            &polynomial,
            &[
                real(-2) * &positive,
                Real::zero(),
                positive,
                normalized_zero,
            ],
            1,
            -64,
        );
        assert_eq!(report.status, TensorConstraintResultantStatus::Constructed);
        assert_eq!(report.degree_bounds, vec![2]);
        assert!(
            report
                .resultant
                .unwrap()
                .coefficients()
                .iter()
                .zip([real(-2), Real::zero(), Real::one()])
                .all(|(actual, expected)| {
                    crate::policy_division::strict_sign_after_refinement(&(actual - expected), -64)
                        == Some(RealSign::Zero)
                })
        );

        let terminal = resultant_tensor_polynomial_univariate_constraint(
            &polynomial,
            &[
                real(-2),
                Real::zero(),
                Real::one(),
                crate::test_support::terminal_zero(),
            ],
            1,
            -64,
        );
        assert_eq!(
            terminal.status,
            TensorConstraintResultantStatus::UndecidedCoefficient
        );
    }

    /// Use a radical identity to check exact, nonzero and opaque leading terms in a direct norm.
    #[test]
    fn direct_tensor_norm_trims_strictly_exact_zero_output_degree() {
        let alpha = real(2).sqrt().unwrap() + real(3).sqrt().unwrap();
        let beta = real(5) + real(2) * real(6).sqrt().unwrap();
        let radical_zero = &alpha * &alpha - beta.clone();
        assert_eq!(
            crate::policy_division::strict_sign_after_refinement_failure(&radical_zero),
            Some(RealSign::Zero)
        );

        let project = |trailing: Real| {
            // f(x, y) = 1 + y * (x^2 - beta + trailing), constrained by
            // x = alpha.
            let polynomial = DenseTensorPolynomial::try_new(
                vec![3, 2],
                vec![
                    Real::one(),
                    -beta.clone() + trailing,
                    Real::zero(),
                    Real::zero(),
                    Real::zero(),
                    Real::one(),
                ],
            )
            .unwrap();
            resultant_tensor_polynomial_univariate_constraint(
                &polynomial,
                &[-alpha.clone(), Real::one()],
                0,
                -64,
            )
        };

        let report = project(Real::zero());
        assert_eq!(report.status, TensorConstraintResultantStatus::Constructed);
        assert_eq!(report.degree_bounds, vec![0]);
        let resultant = report.resultant.unwrap();
        assert_eq!(resultant.dimensions(), &[1]);
        assert_eq!(resultant.coefficients(), &[Real::one()]);

        let nonzero = project(Real::one());
        assert_eq!(nonzero.degree_bounds, vec![1]);
        let nonzero = nonzero.resultant.unwrap();
        assert_eq!(nonzero.dimensions(), &[2]);
        assert_eq!(
            crate::policy_division::strict_sign_after_refinement_failure(
                &nonzero.coefficients()[1]
            ),
            Some(RealSign::Positive)
        );

        let unsupported = project(crate::test_support::terminal_zero());
        assert_eq!(unsupported.degree_bounds, vec![1]);
        let unsupported = unsupported.resultant.unwrap();
        assert_eq!(unsupported.dimensions(), &[2]);
        assert_eq!(
            crate::policy_division::strict_sign_after_refinement_failure(
                &unsupported.coefficients()[1]
            ),
            None
        );
    }

    /// Compare direct elimination on two storage extents after proving the extra trailing fiber zero.
    #[test]
    fn direct_tensor_norm_preserves_a_certified_degree_below_padded_storage() {
        let compact = DenseTensorPolynomial::try_new(
            vec![2, 2],
            vec![Real::one(), Real::zero(), Real::zero(), Real::one()],
        )
        .unwrap();
        let mut padded_coefficients = vec![Real::zero(); 2 * 64];
        padded_coefficients[0] = Real::one();
        padded_coefficients[64 + 1] = Real::one();
        padded_coefficients[64 + 63] =
            real(2).powi_i64(-3000).unwrap() - crate::test_support::exact_normal_positive();
        let padded = DenseTensorPolynomial::try_new(vec![2, 64], padded_coefficients).unwrap();
        let constraint = [real(-2), Real::one()];

        let compact =
            resultant_tensor_polynomial_univariate_constraint(&compact, &constraint, 0, -64);
        let padded =
            resultant_tensor_polynomial_univariate_constraint(&padded, &constraint, 0, -64);
        assert_eq!(padded.status, TensorConstraintResultantStatus::Constructed);
        assert_eq!(padded.degree_bounds, vec![1]);
        assert_eq!(padded.resultant, compact.resultant);
    }

    /// Compare grid elimination on compact and padded inputs with a nonstructural exact zero.
    #[test]
    fn sampled_tensor_resultant_skips_only_structural_padding() {
        let compact = DenseTensorPolynomial::try_new(
            vec![2, 2, 2],
            vec![
                Real::zero(),
                Real::one(),
                Real::one(),
                Real::zero(),
                Real::one(),
                Real::zero(),
                Real::zero(),
                Real::zero(),
            ],
        )
        .unwrap();
        let mut padded_coefficients = vec![Real::zero(); 2 * 8 * 8];
        padded_coefficients[1] = Real::one();
        padded_coefficients[8] = Real::one();
        padded_coefficients[8 * 8] = Real::one();
        padded_coefficients[8 * 8 + 7 * 8 + 7] =
            real(2).powi_i64(-3000).unwrap() - crate::test_support::exact_normal_positive();
        let padded = DenseTensorPolynomial::try_new(vec![2, 8, 8], padded_coefficients).unwrap();
        let constraint = [real(-2), Real::one()];

        let compact =
            resultant_tensor_polynomial_univariate_constraint(&compact, &constraint, 0, -64);
        let padded =
            resultant_tensor_polynomial_univariate_constraint(&padded, &constraint, 0, -64);
        assert_eq!(padded.status, TensorConstraintResultantStatus::Constructed);
        assert_eq!(padded.degree_bounds, vec![1, 1]);
        assert_eq!(padded.resultant, compact.resultant);
    }

    /// Keep a conservative bound and retain an unresolved outer term in the quadratic formula.
    #[test]
    fn quadratic_closed_form_compacts_only_structural_padding() {
        let mut padded_coefficients = vec![Real::zero(); 2 * 64];
        padded_coefficients[0] = Real::one();
        padded_coefficients[64 + 1] = Real::one();
        let padded = DenseTensorPolynomial::try_new(vec![2, 64], padded_coefficients).unwrap();
        let constraint = [real(-2), Real::zero(), Real::one()];
        let report =
            resultant_tensor_polynomial_univariate_constraint(&padded, &constraint, 0, -64);
        assert_eq!(report.status, TensorConstraintResultantStatus::Constructed);
        assert_eq!(report.degree_bounds, vec![126]);
        let resultant = report.resultant.unwrap();
        assert_eq!(resultant.dimensions(), &[3]);
        assert_eq!(resultant.coefficients(), &[real(1), Real::zero(), real(-2)]);

        let mut unsupported_coefficients = vec![Real::zero(); 2 * 8];
        unsupported_coefficients[0] = Real::one();
        unsupported_coefficients[7] = crate::test_support::terminal_zero();
        unsupported_coefficients[8 + 1] = Real::one();
        let unsupported =
            DenseTensorPolynomial::try_new(vec![2, 8], unsupported_coefficients).unwrap();
        let unsupported =
            resultant_tensor_polynomial_univariate_constraint(&unsupported, &constraint, 0, -64);
        assert_eq!(
            unsupported.status,
            TensorConstraintResultantStatus::Constructed
        );
        assert_eq!(unsupported.resultant.unwrap().dimensions(), &[15]);
    }

    /// Compose embedding, multiplication, shifting and signed cancellation on five axes.
    #[test]
    fn dense_tensor_arithmetic_preserves_rank_and_power_axes() {
        let first = DenseTensorPolynomial::from_axis_polynomial(5, 1, &[real(2), real(3)]).unwrap();
        let second =
            DenseTensorPolynomial::from_axis_polynomial(5, 3, &[real(-1), Real::one()]).unwrap();
        let product = first.multiply(&second).unwrap().shift_axis(4, 2).unwrap();
        assert_eq!(product.dimensions(), &[1, 2, 1, 2, 3]);
        assert_eq!(product.coefficient(&[0, 0, 0, 0, 2]), Some(&real(-2)));
        assert_eq!(product.coefficient(&[0, 1, 0, 1, 2]), Some(&real(3)));
        let replay = product.add(&product.scale(&real(-1)).unwrap()).unwrap();
        assert!(replay.coefficients().iter().all(Real::definitely_zero));
    }

    /// Compare the self-convolution coefficients with an independently expanded bivariate square.
    #[test]
    fn dense_tensor_square_accumulates_symmetric_terms_once() {
        let polynomial = DenseTensorPolynomial::try_new(
            vec![2, 2],
            [1_i64, 2, 3, 4].into_iter().map(real).collect(),
        )
        .unwrap();
        let square = polynomial.multiply(&polynomial).unwrap();
        assert_eq!(square.dimensions(), &[3, 3]);
        assert_eq!(
            square.coefficients(),
            [1_i64, 4, 4, 6, 20, 16, 9, 24, 16].map(real).as_slice(),
        );
    }

    /// Reduce x³ to 2x at x²=2 and preserve the independent y coefficients.
    #[test]
    fn dense_tensor_axis_reduction_uses_the_exact_selected_quotient_ring() {
        let cubic = DenseTensorPolynomial::from_axis_polynomial(
            3,
            0,
            &[Real::zero(), Real::zero(), Real::zero(), Real::one()],
        )
        .unwrap();
        let other = DenseTensorPolynomial::from_axis_polynomial(3, 1, &[real(5), real(7)]).unwrap();
        let reduced = cubic
            .add(&other)
            .unwrap()
            .reduce_axis_modulo(
                0,
                &[real(-2), Real::zero(), Real::one()],
                PredicatePolicy::STRICT,
            )
            .unwrap();
        assert_eq!(reduced.dimensions(), &[2, 2, 1]);
        assert_eq!(reduced.coefficient(&[1, 0, 0]), Some(&real(2)));
        assert_eq!(reduced.coefficient(&[0, 0, 0]), Some(&real(5)));
        assert_eq!(reduced.coefficient(&[0, 1, 0]), Some(&real(7)));
    }

    /// Check padded modulus degree and retain a semantically unresolved coefficient in the remainder.
    #[test]
    fn dense_tensor_axis_reduction_preserves_nominal_shape_and_opaque_fibers() {
        let already_reduced =
            DenseTensorPolynomial::try_new(vec![2, 1], vec![real(5), real(7)]).unwrap();
        let nominally_padded = already_reduced
            .reduce_axis_modulo(
                0,
                &[real(-2), Real::zero(), Real::one(), Real::zero()],
                PredicatePolicy::STRICT,
            )
            .unwrap();
        assert_eq!(nominally_padded.dimensions(), &[3, 1]);
        assert_eq!(
            nominally_padded.coefficients(),
            &[real(5), real(7), Real::zero()]
        );

        let unsupported_zero = crate::test_support::terminal_zero();
        let mut coefficients = vec![Real::zero(); 4 * 3];
        coefficients[3 * 3 + 1] = Real::one();
        coefficients[3 * 3 + 2] = unsupported_zero;
        let polynomial = DenseTensorPolynomial::try_new(vec![4, 3], coefficients).unwrap();
        let reduced = polynomial
            .reduce_axis_modulo(
                0,
                &[real(-2), Real::zero(), Real::one()],
                PredicatePolicy::STRICT,
            )
            .unwrap();
        assert_eq!(reduced.dimensions(), &[2, 3]);
        assert_eq!(reduced.coefficient(&[1, 1]), Some(&real(2)));
        let opaque = reduced.coefficient(&[1, 2]).unwrap();
        assert!(opaque.exact_rational_ref().is_none());
        assert!(!opaque.definitely_zero());
    }

    /// Compare per-axis fiber layout against coordinate-based extraction and reject a zero modulus.
    #[test]
    fn dense_tensor_axis_reduction_matches_coordinate_reference_on_every_axis() {
        /// Extract each source fiber by its exponent tuple and place its exact remainder back in the corresponding target coordinates.
        fn reference(polynomial: &DenseTensorPolynomial, axis: usize) -> DenseTensorPolynomial {
            let modulus = [real(-2), Real::zero(), Real::one()];
            let divisor = crate::root_isolation::CertifiedPolynomialDivisor::new(
                &modulus,
                PredicatePolicy::STRICT,
            )
            .unwrap();
            let mut dimensions = polynomial.dimensions.clone();
            dimensions[axis] = 2;
            let mut reduced = DenseTensorPolynomial::zero(dimensions.clone()).unwrap();
            let retained_dimensions = polynomial
                .dimensions
                .iter()
                .enumerate()
                .filter_map(|(source_axis, dimension)| (source_axis != axis).then_some(*dimension))
                .collect::<Vec<_>>();
            for fiber_index in 0..checked_coefficient_count(&retained_dimensions).unwrap() {
                let retained_exponents = exponents(&retained_dimensions, fiber_index);
                let mut source = vec![0; polynomial.dimensions.len()];
                let mut retained_axis = 0;
                for (source_axis, exponent) in source.iter_mut().enumerate() {
                    if source_axis != axis {
                        *exponent = retained_exponents[retained_axis];
                        retained_axis += 1;
                    }
                }
                let mut fiber = (0..polynomial.dimensions[axis])
                    .map(|power| {
                        source[axis] = power;
                        polynomial.coefficient(&source).unwrap().clone()
                    })
                    .collect::<Vec<_>>();
                divisor.remainder_in_place(&mut fiber).unwrap();
                for (power, coefficient) in fiber.into_iter().enumerate() {
                    source[axis] = power;
                    reduced.coefficients[flat_index(&dimensions, &source)] = coefficient;
                }
            }
            reduced
        }

        let polynomial =
            DenseTensorPolynomial::try_new(vec![3, 4, 2], (1_i64..=24).map(real).collect())
                .unwrap();
        let modulus = [real(-2), Real::zero(), Real::one()];
        for axis in 0..3 {
            let reduced = polynomial
                .reduce_axis_modulo(axis, &modulus, PredicatePolicy::STRICT)
                .unwrap();
            assert_eq!(reduced, reference(&polynomial, axis));
        }
        assert!(
            polynomial
                .reduce_axis_modulo(0, &[Real::zero(), Real::zero()], PredicatePolicy::STRICT)
                .is_none()
        );
    }

    /// Check exponent merging when removing either of two equal generator axes.
    #[test]
    fn dense_tensor_equal_axis_substitution_adds_source_powers() {
        let first = DenseTensorPolynomial::from_axis_polynomial(3, 0, &[Real::zero(), Real::one()])
            .unwrap();
        let second =
            DenseTensorPolynomial::from_axis_polynomial(3, 1, &[Real::zero(), Real::one()])
                .unwrap();
        let diagonal = first
            .add(&second)
            .unwrap()
            .add(&first.multiply(&second).unwrap())
            .unwrap()
            .substitute_equal_axes(0, 1)
            .unwrap();
        assert_eq!(diagonal.dimensions(), &[3, 1]);
        assert_eq!(diagonal.coefficient(&[1, 0]), Some(&real(2)));
        assert_eq!(diagonal.coefficient(&[2, 0]), Some(&Real::one()));

        let reverse = first
            .multiply(&second)
            .unwrap()
            .substitute_equal_axes(1, 0)
            .unwrap();
        assert_eq!(reverse.dimensions(), &[3, 1]);
        assert_eq!(reverse.coefficient(&[2, 0]), Some(&Real::one()));
    }

    /// Evaluate each possible axis at two and inspect the remaining coefficient order.
    #[test]
    fn dense_tensor_exact_axis_substitution_preserves_row_major_layout() {
        let polynomial =
            DenseTensorPolynomial::try_new(vec![2, 3, 2], (1_i64..=12).map(real).collect())
                .unwrap();

        let middle = polynomial.substitute_axis_value(1, &real(2)).unwrap();
        assert_eq!(middle.dimensions(), &[2, 2]);
        assert_eq!(
            middle.coefficients(),
            &[real(27), real(34), real(69), real(76)]
        );

        let first = polynomial.substitute_axis_value(0, &real(2)).unwrap();
        assert_eq!(first.dimensions(), &[3, 2]);
        assert_eq!(
            first.coefficients(),
            &[real(15), real(18), real(21), real(24), real(27), real(30)]
        );

        let last = polynomial.substitute_axis_value(2, &real(2)).unwrap();
        assert_eq!(last.dimensions(), &[2, 3]);
        assert_eq!(
            last.coefficients(),
            &[real(5), real(11), real(17), real(23), real(29), real(35)]
        );
        assert!(polynomial.substitute_axis_value(3, &real(2)).is_none());
    }

    /// Check the three coefficients obtained by substituting 2x+3 for a related axis.
    #[test]
    fn dense_tensor_affine_axis_substitution_expands_exactly() {
        let first = DenseTensorPolynomial::from_axis_polynomial(3, 0, &[Real::zero(), Real::one()])
            .unwrap();
        let second =
            DenseTensorPolynomial::from_axis_polynomial(3, 1, &[Real::zero(), Real::one()])
                .unwrap();
        let affine = first
            .add(&second)
            .unwrap()
            .add(&first.multiply(&second).unwrap())
            .unwrap()
            .substitute_affine_axis(0, 1, &real(2), &real(3))
            .unwrap();
        assert_eq!(affine.dimensions(), &[3, 1]);
        assert_eq!(affine.coefficient(&[0, 0]), Some(&real(3)));
        assert_eq!(affine.coefficient(&[1, 0]), Some(&real(6)));
        assert_eq!(affine.coefficient(&[2, 0]), Some(&real(2)));
    }

    /// Remove a constant axis and retain an axis with unresolved or nonzero dependence.
    #[test]
    fn dense_tensor_removes_only_certified_independent_axes() {
        let mut independent = DenseTensorPolynomial::try_new(
            vec![2, 3],
            vec![
                real(1),
                Real::zero(),
                Real::zero(),
                real(2),
                Real::zero(),
                Real::zero(),
            ],
        )
        .unwrap();
        assert_eq!(
            independent.remove_independent_axis(1, PredicatePolicy::MAX_REFINEMENT_PRECISION),
            Classification::Decided(true)
        );
        assert_eq!(independent.dimensions(), &[2]);
        assert_eq!(independent.coefficients(), &[real(1), real(2)]);

        let mut dependent = DenseTensorPolynomial::try_new(
            vec![2, 2],
            vec![real(1), real(3), real(2), Real::zero()],
        )
        .unwrap();
        let original = dependent.clone();
        assert_eq!(
            dependent.remove_independent_axis(1, PredicatePolicy::MAX_REFINEMENT_PRECISION),
            Classification::Decided(false)
        );
        assert_eq!(dependent, original);
    }
}
