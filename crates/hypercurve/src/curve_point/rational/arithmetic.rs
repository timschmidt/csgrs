//! Arithmetic aligns retained coordinate fields before combining expressions.

use super::*;

/// Selects the polynomial numerator and guarded denominator to build in the common field.
#[derive(Clone, Copy)]
enum Operation {
    /// Sum with a shared denominator when both denominator polynomials already match.
    Add,
    /// Ordered difference with the same shared-denominator shortcut as addition.
    Subtract,
    /// Product of the numerators over the product of the denominators.
    Multiply,
    /// Quotient retaining the divisor’s original pole guard after inversion.
    Divide,
}

impl CurvePointRationalForm2 {
    /// Adds two rational forms in a certified common point field.
    ///
    /// Polynomial-fiber images, native rational parameter images, similarities
    /// and represented constants are pulled back at their owning layer. A join
    /// of independent unavailable fields remains a typed blocker. Both original
    /// operands, including their denominator guards, remain queryable.
    pub fn add(&self, other: &Self) -> ExactCurveResult<Self> {
        self.combine(other, Operation::Add)
    }

    /// Subtracts in a common retained field without independent root images.
    pub fn subtract(&self, other: &Self) -> ExactCurveResult<Self> {
        self.combine(other, Operation::Subtract)
    }

    /// Multiplies in a common retained field, preserving both original guards.
    pub fn multiply(&self, other: &Self) -> ExactCurveResult<Self> {
        self.combine(other, Operation::Multiply)
    }

    /// Divides in a common retained field. A zero original divisor is rejected
    /// before any cancellation, including `zero / zero`.
    pub fn divide(&self, other: &Self) -> ExactCurveResult<Self> {
        if other.compare_to_real(&Real::zero())? == Ordering::Equal {
            return Err(ExactCurveError::invalid_unattributed(
                CurveOperation2::Construction,
                crate::CurveError::ZeroRationalPointDenominator,
            ));
        }
        self.combine(other, Operation::Divide)
    }

    /// Scales a query without changing its original source or pole guard.
    pub fn scaled(&self, factor: &Real) -> ExactCurveResult<Self> {
        let Self { recipe, operands } = self.try_clone()?;
        let mut form = recipe.source.rational_form(
            bivariate_scale(recipe.numerator, factor),
            recipe.denominator,
        )?;
        form.operands = operands;
        Ok(form)
    }

    /// Pulls both forms back, builds the requested quotient and validates its denominator
    /// before attaching the two original operands. Division requires a checked nonzero divisor.
    /// Cancellation during the final shared allocation withholds the entire form.
    fn combine(&self, other: &Self, operation: Operation) -> ExactCurveResult<Self> {
        let (source, numerator, denominator) = resolve(CurveOperation2::Construction, |policy| {
            // Aligned inputs are already immutable views of the right field.
            // Only distinct sources require owned pullbacks.
            let aligned;
            let [first, second] = if self.recipe.same_source(&other.recipe) {
                [&self.recipe, &other.recipe]
            } else {
                aligned = decided!(
                    crate::bezier_offset::align_distinct_form_sources(
                        [
                            decided!(self.recipe.checked_copy(), Ok),
                            decided!(other.recipe.checked_copy(), Ok)
                        ],
                        policy,
                    )?,
                    Ok
                );
                [&aligned[0], &aligned[1]]
            };
            // Keeping one already shared denominator prevents finite sums
            // (including dot products) from multiplying its degree at every
            // addition. This is structural equality, not a guessed identity.
            let same_denominator = first.denominator == second.denominator;
            let common_denominator =
                matches!(operation, Operation::Add | Operation::Subtract) && same_denominator;
            let numerator = match operation {
                Operation::Add if common_denominator => first.numerator.sum(&second.numerator),
                Operation::Subtract if common_denominator => {
                    first.numerator.difference(&second.numerator)
                }
                Operation::Add | Operation::Subtract => {
                    let a = first
                        .numerator
                        .product(&second.denominator)
                        .map_err(grid_error)?;
                    let b = second
                        .numerator
                        .product(&first.denominator)
                        .map_err(grid_error)?;
                    if matches!(operation, Operation::Add) {
                        a.sum(&b)
                    } else {
                        a.difference(&b)
                    }
                }
                Operation::Multiply => first.numerator.product(&second.numerator),
                Operation::Divide => first.numerator.product(&second.denominator),
            }
            .map_err(grid_error)?;
            let denominator = if common_denominator {
                decided!(copy_bivariate(&first.denominator), Ok)
            } else {
                let factor = if matches!(operation, Operation::Divide) {
                    &second.numerator
                } else {
                    &second.denominator
                };
                first.denominator.product(factor).map_err(grid_error)?
            };
            // Division by b/e is defined only where the original e is
            // nonzero. Keep that guard in the replayable denominator even
            // though algebraic inversion moves e into the numerator. An
            // already shared denominator retains the same guard once.
            let (numerator, denominator) =
                if matches!(operation, Operation::Divide) && !same_denominator {
                    (
                        numerator.product(&second.denominator).map_err(grid_error)?,
                        denominator
                            .product(&second.denominator)
                            .map_err(grid_error)?,
                    )
                } else {
                    (numerator, denominator)
                };
            Ok(Classification::Decided((
                first.source.clone(),
                numerator,
                denominator,
            )))
        })?;
        let mut result = source.rational_form(numerator, denominator)?;
        result.operands = Some(
            crate::storage::share([self.try_clone()?, other.try_clone()?]).map_err(|cause| {
                ExactCurveError::invalid_unattributed(CurveOperation2::Construction, cause)
            })?,
        );
        ExactCurveError::decided(
            CurveOperation2::Construction,
            crate::policy::decided_after_work(result),
        )
    }
}
