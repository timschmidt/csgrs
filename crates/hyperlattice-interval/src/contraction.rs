//! Identity remainders and norm margins for interval contraction arithmetic.
//!
//! These are Cartesian enclosure operations built on existing matrix norms and
//! scalar subtraction. They supply evidence for consumers that separately
//! establish the hypotheses of a contraction or interval root theorem.

use crate::{IntervalArithmetic, IntervalLatticeError, IntervalMatrix, array_result};

/// Square-matrix remainders and margins with shared scalar context accounting.
impl<I: IntervalArithmetic, const N: usize> IntervalMatrix<I, N, N> {
    /// Encloses `{ Id - A : A in self }`, subtracting from the identity matrix.
    ///
    /// Empty maps to empty. The nonempty 0×0 matrix maps to itself without
    /// constructing scalar one. Otherwise one must be representable: fixed
    /// i32/F31 and i64/F63 return typed overflow, even if some output entries
    /// would fit. Visit entries in row-major order under one context, subtracting
    /// diagonal entries from one and negating off-diagonal intervals on their own
    /// grids. The first scalar failure propagates without partial output.
    ///
    /// This supplies the `Id - C*J(X)` remainder in Krawczyk arithmetic after
    /// a matrix product. It does not establish that `J(X)` encloses a Jacobian,
    /// that `C` is a point preconditioner, or that a root exists or is unique.
    /// Rational/dyadic success gives the exact Cartesian image; primitive
    /// subtraction may widen it. No exact correlated image is implied when
    /// the input was itself an enclosure of a correlated matrix expression.
    pub fn identity_minus(&self, context: &mut I::Context) -> Result<Self, IntervalLatticeError> {
        let Some(rows) = self.rows() else {
            return Self::empty();
        };
        // A nonempty 0-by-0 matrix has no scalar entries to copy.
        if N == 0 {
            return Ok(self.clone());
        }
        let one = I::one()?;
        Self::new(array_result(|r| {
            array_result(|c| {
                if r == c {
                    one.sub(&rows[r][c], context)
                } else {
                    rows[r][c].neg(context)
                }
            })
        })?)
    }

    /// Encloses `{ 1 - ||A||_1 : A in self }` using the induced one-norm.
    ///
    /// A strictly positive lower endpoint supplies a uniform norm-contraction
    /// bound. Containing zero is inconclusive; a negative bound is not a
    /// no-root claim. Solver decisions, Jacobian validity and self-mapping
    /// checks remain the consumer's responsibility.
    ///
    /// Empty maps to empty. The nonempty 0×0 margin is one. Nonempty queries
    /// first construct exact one (typed overflow for fixed i32/F31 or i64/F63),
    /// then for positive dimensions evaluate and subtract the norm under one context.
    /// Rational/dyadic success gives the exact range. Primitive arithmetic may
    /// widen or overflow, including in an intermediate norm. Constant
    /// construction has the same accounting exclusion as scalar zero.
    /// The unit product returns the backend's one directly, with no scalar
    /// work debit. Representability of one is still required.
    pub fn contraction_margin_one(
        &self,
        context: &mut I::Context,
    ) -> Result<I, IntervalLatticeError> {
        self.contraction_margin(context, Self::norm_one)
    }

    /// Encloses `{ 1 - ||A||_infinity : A in self }` using the maximum absolute
    /// row sum. Shares the evidence, empty/unit and resource contract of
    /// [`Self::contraction_margin_one`].
    pub fn contraction_margin_infinity(
        &self,
        context: &mut I::Context,
    ) -> Result<I, IntervalLatticeError> {
        self.contraction_margin(context, Self::norm_infinity)
    }

    /// Handle empty and unit domains before evaluating the selected induced
    /// norm. For positive dimension the same budget covers the norm and the
    /// subtraction from the representable scalar one.
    fn contraction_margin(
        &self,
        context: &mut I::Context,
        norm: impl FnOnce(&Self, &mut I::Context) -> Result<I, IntervalLatticeError>,
    ) -> Result<I, IntervalLatticeError> {
        if self.is_empty() {
            return Ok(I::empty()?);
        }
        let one = I::one()?;
        if N == 0 {
            return Ok(one);
        }
        let norm = norm(self, context)?;
        Ok(one.sub(&norm, context)?)
    }
}
