//! Extract a univariate root equation while preserving the excluded
//! zeros of zeroth-power bases. The final coefficients describe a
//! root locus and need not reproduce the original residual magnitude.

use super::{
    Expr, PredicatePolicy, Real, SturmError, SymbolId, UnivariateSturmSequence, copy_row,
    exact_quotient_for_proof, gcd_for_proof, reserved_row, trim_for_proof,
    trimmed_polynomial_is_zero,
};
use crate::polynomial::expansion::{ExtractionError, expand};
use crate::symbolic::merge_symbol;

/// Dense ascending coefficients extracted from a scalar expression involving at most one symbol.
pub(crate) struct ExtractedPolynomial {
    /// Original variable shared by all nonconstant input terms, even when those terms cancel.
    pub(crate) symbol: Option<SymbolId>,
    /// Power coefficients before degree trimming.
    pub(crate) coefficients: Vec<Real>,
}

impl ExtractedPolynomial {
    /// An expression independent of the model variables has one coefficient and no symbol.
    fn constant(value: Real) -> Result<Self, ExtractionError> {
        let mut coefficients = reserved_row(1)?;
        coefficients.push(value);
        Ok(Self {
            symbol: None,
            coefficients,
        })
    }

    /// Represent the identity x by coefficients zero and one on the specified axis.
    fn symbol(symbol: SymbolId) -> Result<Self, ExtractionError> {
        let mut coefficients = reserved_row(2)?;
        coefficients.extend([Real::zero(), Real::one()]);
        Ok(Self {
            symbol: Some(symbol),
            coefficients,
        })
    }

    /// Multiply every coefficient by the exact scale while retaining the source symbol.
    fn scale(mut self, scale: Real) -> Self {
        for coefficient in &mut self.coefficients {
            *coefficient = coefficient.clone() * scale.clone();
        }
        self
    }

    /// Allocate the complete accumulator before adding any terms.
    fn accumulator(len: usize) -> Result<Vec<Real>, ExtractionError> {
        let mut row = reserved_row(len)?;
        row.resize(len, Real::zero());
        Ok(row)
    }

    /// Align powers and add coefficients when both expressions use a common variable or a constant.
    fn add(self, other: Self) -> Result<Self, ExtractionError> {
        let symbol = merge_symbol(self.symbol, other.symbol).ok_or(ExtractionError::Unsupported)?;
        let len = self.coefficients.len().max(other.coefficients.len());
        let mut coefficients = Self::accumulator(len)?;
        for (index, coefficient) in self.coefficients.into_iter().enumerate() {
            coefficients[index] = coefficients[index].clone() + coefficient;
        }
        for (index, coefficient) in other.coefficients.into_iter().enumerate() {
            coefficients[index] = coefficients[index].clone() + coefficient;
        }
        Ok(Self {
            symbol,
            coefficients,
        })
    }

    /// Convolve the ascending coefficients and decline operands with different variables.
    fn multiply(self, other: &Self) -> Result<Self, ExtractionError> {
        let symbol = merge_symbol(self.symbol, other.symbol).ok_or(ExtractionError::Unsupported)?;
        let len = self
            .coefficients
            .len()
            .checked_add(other.coefficients.len() - 1)
            .ok_or(ExtractionError::StorageUnavailable)?;
        let mut coefficients = Self::accumulator(len)?;
        for (left_index, left) in self.coefficients.into_iter().enumerate() {
            for (right_index, right) in other.coefficients.iter().enumerate() {
                let index = left_index + right_index;
                coefficients[index] = coefficients[index].clone() + left.clone() * right.clone();
            }
        }
        Ok(Self {
            symbol,
            coefficients,
        })
    }

    /// Expand a positive power in source order. Check the final dense
    /// layout before building any intermediate rows. Constant zero and
    /// units have bounded output even at i64::MAX. Other feasible layouts
    /// can still require substantial scalar work and coefficient space.
    fn positive_power(self, exponent: i64) -> Result<Self, ExtractionError> {
        if exponent < 1 {
            return Err(ExtractionError::Unsupported);
        }
        let degree = self.coefficients.len() - 1;
        if degree == 0
            && let Some(value) = self.coefficients[0].exact_rational_ref()
        {
            if value.is_zero() || value.is_one() {
                return Ok(self);
            }
            if *value == hyperreal::Rational::new(-1) {
                let mut row = self;
                if exponent % 2 == 0 {
                    row.coefficients[0] = Real::one();
                }
                return Ok(row);
            }
        }
        if degree > 0 {
            usize::try_from(exponent)
                .ok()
                .and_then(|n| degree.checked_mul(n))
                .and_then(|n| n.checked_add(1))
                .and_then(|n| std::alloc::Layout::array::<Real>(n).ok())
                .ok_or(ExtractionError::StorageUnavailable)?;
        }
        let mut result = Self::constant(Real::one())?;
        for _ in 0..exponent {
            result = result.multiply(&self)?;
        }
        Ok(result)
    }

    /// A zeroth power contributes one only where its base is nonzero.
    /// A root-free base needs no retained guard. Otherwise preserve its
    /// symbol and keep the polynomial until the entire equation is known.
    fn zeroth_power(
        self,
        guards: &mut Vec<Vec<Real>>,
        policy: PredicatePolicy,
    ) -> Result<Self, ExtractionError> {
        let base = trim_for_proof(self.coefficients, policy)?;
        if base.len() == 1 {
            if trimmed_polynomial_is_zero(&base, policy).ok_or(ExtractionError::Undecided)? {
                return Err(ExtractionError::Unsupported);
            }
        } else if !UnivariateSturmSequence::from_coefficients(&base, policy)?
            .certifies_complete_selection(&[], policy)?
        {
            guards.try_reserve(1)?;
            guards.push(base);
            let mut one = Self::constant(Real::one())?;
            one.symbol = self.symbol;
            return Ok(one);
        }
        Self::constant(Real::one())
    }

    /// Remove every copy of a factor shared with an excluded base.
    /// A monic GCD preserves the leading scale. Each successful division
    /// lowers the degree and leaves multiplicities at allowed roots intact.
    /// A punctured identity has no whole-line polynomial representative.
    fn exclude(
        mut self,
        guards: Vec<Vec<Real>>,
        policy: PredicatePolicy,
    ) -> Result<Self, ExtractionError> {
        if guards.is_empty() {
            return Ok(self);
        }
        let mut row = trim_for_proof(self.coefficients, policy)?;
        if trimmed_polynomial_is_zero(&row, policy).ok_or(ExtractionError::Undecided)? {
            return Err(ExtractionError::Unsupported);
        }
        for guard in guards {
            let mut factor = guard;
            while row.len() > 1 {
                factor = gcd_for_proof(copy_row(&row)?, factor, policy)?;
                if factor.len() == 1 {
                    break;
                }
                row = exact_quotient_for_proof(row, &factor, policy)?;
            }
        }
        self.coefficients = row;
        Ok(self)
    }
}

impl From<SturmError> for ExtractionError {
    /// No storage failure can establish that the expression is unsupported.
    fn from(error: SturmError) -> Self {
        match error {
            SturmError::StorageUnavailable => Self::StorageUnavailable,
            _ => Self::Undecided,
        }
    }
}

impl ExtractionError {
    /// Preserve a failed guard proof separately from an unsupported tree.
    /// Avoid allocating another diagnostic after a refused reservation.
    pub(super) fn message(&self) -> Option<String> {
        match self {
            Self::Unsupported => {
                Some("expression has no supported univariate polynomial representation".to_owned())
            }
            Self::Undecided => Some("could not certify a zeroth-power domain guard".to_owned()),
            Self::StorageUnavailable => None,
        }
    }
}

/// Extract a polynomial equation using certified signs for domain guards.
/// Guards are applied only after the entire tree has been expanded, so a
/// local exclusion cannot change the value of an enclosing sum or product.
pub(crate) fn collect_univariate_polynomial(
    expression: &Expr,
    policy: PredicatePolicy,
) -> Result<ExtractedPolynomial, ExtractionError> {
    let policy = policy.certified_only();
    let mut guards = Vec::new();
    let row = expand(
        expression,
        ..,
        |leaf| match leaf {
            Expr::Constant(value) => ExtractedPolynomial::constant(value.clone()),
            Expr::Symbol(symbol) => ExtractedPolynomial::symbol(symbol.id),
            _ => unreachable!("only scalars and symbols are leaves"),
        },
        ExtractedPolynomial::scale,
        ExtractedPolynomial::add,
        |left, right| left.multiply(&right),
        |base, exponent| match exponent {
            0 => base.zeroth_power(&mut guards, policy),
            _ => base.positive_power(exponent),
        },
    )?;
    row.exclude(guards, policy)
}

#[cfg(test)]
mod tests {
    //! Decision limits for guards on polynomial equations.
    use super::*;
    use crate::{Problem, RootIsolationStatus, isolate_univariate_polynomial_expr};

    /// A bounded terminal cannot prove that a base is nonzero, even
    /// when the extracted residual would otherwise have an obvious root.
    #[test]
    fn undecided_base_withholds_roots() {
        let mut p = Problem::default();
        let x = Expr::anonymous_symbol(p.add_variable("x", Real::zero()).into());
        let guard = Expr::real(crate::test_support::terminal_zero()).powi(0);
        let e = x * guard;
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let report = isolate_univariate_polynomial_expr(0, &e, &p, policy);
            assert_eq!(report.status, RootIsolationStatus::Undecided);
            assert!(report.intervals.is_empty());
        }
    }
}
