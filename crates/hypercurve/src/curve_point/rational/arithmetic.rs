//! Arithmetic aligns retained coordinate fields before combining expressions.

use super::*;
use hypersolve::bivariate_arithmetic::bivariate_add;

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
        let copy =
            ExactCurveError::decided(CurveOperation2::Construction, self.recipe.checked_copy())?;
        let mut form = copy
            .source
            .rational_form(bivariate_scale(copy.numerator, factor), copy.denominator)?;
        form.operands = self.operands.clone();
        Ok(form)
    }

    /// Pulls both forms back, builds the requested quotient and validates its denominator
    /// before attaching the two original operands. Division requires a checked nonzero divisor.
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
                Operation::Add if common_denominator => {
                    bivariate_add(&first.numerator, &second.numerator)
                }
                Operation::Subtract if common_denominator => {
                    bivariate_subtract(&first.numerator, &second.numerator)
                }
                Operation::Add | Operation::Subtract => {
                    let a = bivariate_multiply(&first.numerator, &second.denominator);
                    let b = bivariate_multiply(&second.numerator, &first.denominator);
                    if matches!(operation, Operation::Add) {
                        bivariate_add(&a, &b)
                    } else {
                        bivariate_subtract(&a, &b)
                    }
                }
                Operation::Multiply => bivariate_multiply(&first.numerator, &second.numerator),
                Operation::Divide => bivariate_multiply(&first.numerator, &second.denominator),
            };
            let denominator = if common_denominator {
                decided!(copy_bivariate(&first.denominator), Ok)
            } else {
                bivariate_multiply(
                    &first.denominator,
                    if matches!(operation, Operation::Divide) {
                        &second.numerator
                    } else {
                        &second.denominator
                    },
                )
            };
            // Division by b/e is defined only where the original e is
            // nonzero. Keep that guard in the replayable denominator even
            // though algebraic inversion moves e into the numerator. An
            // already shared denominator retains the same guard once.
            let (numerator, denominator) =
                if matches!(operation, Operation::Divide) && !same_denominator {
                    (
                        bivariate_multiply(&numerator, &second.denominator),
                        bivariate_multiply(&denominator, &second.denominator),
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
        // Copy only the two roots. Each earlier history stays shared.
        let retain = |form: &Self| -> ExactCurveResult<Self> {
            Ok(Self {
                recipe: ExactCurveError::decided(
                    CurveOperation2::Construction,
                    form.recipe.checked_copy(),
                )?,
                operands: form.operands.clone(),
            })
        };
        result.operands = Some(std::sync::Arc::new([retain(self)?, retain(other)?]));
        Ok(result)
    }
}
