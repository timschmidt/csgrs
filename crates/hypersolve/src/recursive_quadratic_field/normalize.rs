//! Remove one common positive factor without breaking sharing.
//! Collect and rebuild visit each distinct value in the same order.

use super::*;

impl RecursiveQuadraticValue {
    /// Removes a positive common rational coefficient scale from a tuple
    /// used projectively or for signs. Selected fields and radical generators
    /// remain identical. Existing scalar witnesses receive the same scale.
    /// If normalization is unavailable, every value stays unchanged,
    /// including its shared identity and cached scalar witness.
    /// A refused reservation for coefficient rows, sharing tables, the
    /// replacement tuple or any rebuilt node gives `StorageUnavailable`.
    /// Interrupted work gives `BudgetExhausted`. Neither failure replaces
    /// any input. Scalar arithmetic can allocate separately.
    pub fn normalize_positive_scale(values: &mut [Self]) -> Result<(), UncertaintyReason> {
        use crate::integer_interpolation::reserved_row;
        use crate::root_isolation::copy_row;
        use std::collections::TryReserveError;

        /// Collect exact rational coefficients once per shared value node in traversal order.
        fn collect<'a>(
            value: &'a RecursiveQuadraticValue,
            coefficients: &mut Vec<&'a HyperRational>,
            visited: &mut std::collections::HashSet<usize>,
        ) -> Result<bool, TryReserveError> {
            let identity = Arc::as_ptr(&value.data) as usize;
            if visited.contains(&identity) {
                return Ok(true);
            }
            visited.try_reserve(1)?;
            visited.insert(identity);
            match value.data.as_ref() {
                RecursiveQuadraticValueData::Base { expression, .. } => {
                    for polynomial in [
                        &expression.rational,
                        &expression.first,
                        &expression.second,
                        &expression.product,
                    ] {
                        for coefficient in polynomial.coefficients() {
                            let Some(rational) = coefficient.exact_rational_ref() else {
                                return Ok(false);
                            };
                            coefficients.try_reserve(1)?;
                            coefficients.push(rational);
                        }
                    }
                }
                RecursiveQuadraticValueData::Extension {
                    retained, radical, ..
                } => {
                    if collect(retained, coefficients, visited)? {
                        return collect(radical, coefficients, visited);
                    }
                    return Ok(false);
                }
            }
            Ok(true)
        }

        /// Rebuild each shared node once from normalized integer coefficients, rescaling any cached witness.
        fn rebuild(
            value: &RecursiveQuadraticValue,
            coefficients: &mut impl Iterator<Item = num::BigInt>,
            scale: &Real,
            memo: &mut std::collections::HashMap<usize, RecursiveQuadraticValue>,
        ) -> Result<RecursiveQuadraticValue, UncertaintyReason> {
            let identity = Arc::as_ptr(&value.data) as usize;
            if let Some(value) = memo.get(&identity) {
                return Ok(value.clone());
            }
            // Reuse only an already known scalar projection. Its positive
            // rescaling preserves selected-root identity and refinements;
            // absent witnesses remain demand-driven.
            let real_witness = value
                .cached_real_witness()
                .map(|witness| witness * scale)
                .map_or_else(OnceLock::new, OnceLock::from);
            let data = match value.data.as_ref() {
                RecursiveQuadraticValueData::Base {
                    field, expression, ..
                } => {
                    let mut polynomial =
                        |source: &DenseTensorPolynomial| -> Result<_, TryReserveError> {
                            let dimensions = copy_row(source.dimensions())?;
                            let count = source.coefficients().len();
                            let mut row = reserved_row(count)?;
                            row.extend(
                                coefficients
                                    .take(count)
                                    .map(HyperRational::from_bigint)
                                    .map(Real::new),
                            );
                            Ok(DenseTensorPolynomial::try_new(dimensions, row)
                            .expect("one primitive integer per coefficient preserves the validated tensor shape"))
                        };
                    // A scalar multiple preserves every existing source-
                    // quotient reduction; no new polynomial replay is needed.
                    RecursiveQuadraticValueData::Base {
                        field: field.clone(),
                        expression: TwoSquareRootExpression {
                            rational: polynomial(&expression.rational)?,
                            first: polynomial(&expression.first)?,
                            second: polynomial(&expression.second)?,
                            product: polynomial(&expression.product)?,
                        },
                        real_witness,
                    }
                }
                RecursiveQuadraticValueData::Extension {
                    field,
                    retained,
                    radical,
                    ..
                } => RecursiveQuadraticValueData::Extension {
                    field: field.clone(),
                    retained: rebuild(retained, coefficients, scale, memo)?,
                    radical: rebuild(radical, coefficients, scale, memo)?,
                    real_witness,
                },
            };
            let result = RecursiveQuadraticValue {
                data: share_coefficient(data)?,
            };
            memo.try_reserve(1)?;
            memo.insert(identity, result.clone());
            Ok(result)
        }

        check_arithmetic_work()?;
        let mut coefficients = Vec::new();
        let mut visited = std::collections::HashSet::new();
        for value in values.iter() {
            if !collect(value, &mut coefficients, &mut visited)? {
                return Ok(());
            }
        }
        let mut normalized = Vec::new();
        HyperRational::write_primitive_bigint_ratio(&coefficients, &mut normalized)?;
        // A nonzero coefficient identifies the common scale. An unchanged
        // tuple keeps every shared value and its retained scalar witness.
        let Some((source, target)) = coefficients
            .iter()
            .zip(&normalized)
            .find(|(source, _)| !source.is_zero())
        else {
            return Ok(());
        };
        let target = HyperRational::from_bigint(target.clone());
        if **source == target {
            return Ok(());
        }
        let scale = Real::new(target / *source);
        let mut normalized = normalized.into_iter();
        let mut memo = std::collections::HashMap::new();
        let mut result = reserved_row(values.len())?;
        for value in values.iter() {
            result.push(rebuild(value, &mut normalized, &scale, &mut memo)?);
        }
        debug_assert!(normalized.next().is_none());
        check_arithmetic_work()?;
        values.clone_from_slice(&result);
        Ok(())
    }
}
