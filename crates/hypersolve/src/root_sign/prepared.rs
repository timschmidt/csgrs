//! Operation-owned Sturm sequence for repeated counts on one polynomial.
use super::*;

/// Signed remainder sequence shared by successive open-interval counts for one polynomial.
pub(crate) struct PreparedSturmChain<C> {
    /// Positively scaled defining equation followed by its Sturm sequence in evaluation order.
    polynomials: Vec<Vec<C>>,
}

impl<C: Clone> PreparedSturmChain<C> {
    /// Prepares a chain after removing leading zeros. A nonzero constant needs one entry.
    /// An empty or zero equation, or a declined remainder sequence, returns `None`.
    /// Storage failure while preparing or retaining any row returns the
    /// field error and drops the private table before a count can use it.
    pub(crate) fn new<F: OrderedFieldPolynomialContext<C>>(
        defining: &[C],
        field: &mut F,
    ) -> Result<Option<Self>, F::Error> {
        let mut first = copy_row(defining).map_err(F::storage_error)?;
        field.normalize_positive_scale(&mut first)?;
        trim_polynomial(&mut first, field)?;
        let Some(leading) = first.last() else {
            return Ok(None);
        };
        if first.len() == 1 {
            if field.sign(leading)? == Ordering::Equal {
                return Ok(None);
            }
            return Ok(Some(Self {
                polynomials: array_row([first]).map_err(F::storage_error)?,
            }));
        }
        let second = field_derivative(&first, field)?;
        let budget = RemainderBudget::new(field.remainder_elimination_budget());
        let mut polynomials =
            array_row([copy_row(&first).map_err(F::storage_error)?]).map_err(F::storage_error)?;
        Ok(
            visit_signed_remainders(first, second, budget, field, |polynomial, _| {
                polynomials.try_reserve(1).map_err(F::storage_error)?;
                polynomials.push(copy_row(polynomial).map_err(F::storage_error)?);
                Ok(())
            })?
            .map(|()| Self { polynomials }),
        )
    }

    /// Counts distinct roots by subtracting endpoint sign variations and skipping zero remainders.
    /// Requires provably increasing endpoints and a defining polynomial nonzero at each.
    /// An unproved precondition or inconsistent variation order yields `None`.
    pub(crate) fn count<F: OrderedFieldPolynomialContext<C>>(
        &self,
        lower: &Real,
        upper: &Real,
        field: &mut F,
    ) -> Result<Option<usize>, F::Error> {
        if sign(&(upper - lower)) != Some(Ordering::Greater) {
            return Ok(None);
        }
        let first = &self.polynomials[0];
        if first.len() == 1 {
            return Ok(Some(0));
        }
        let mut previous = [
            field_polynomial_sign(first, lower, field)?,
            field_polynomial_sign(first, upper, field)?,
        ];
        if previous.contains(&Ordering::Equal) {
            return Ok(None);
        }
        let mut variations = [0_usize; 2];
        for polynomial in &self.polynomials[1..] {
            for (endpoint, point) in [lower, upper].into_iter().enumerate() {
                let current = field_polynomial_sign(polynomial, point, field)?;
                if current != Ordering::Equal {
                    variations[endpoint] += usize::from(previous[endpoint] != current);
                    previous[endpoint] = current;
                }
            }
        }
        Ok(variations[0].checked_sub(variations[1]))
    }
}
