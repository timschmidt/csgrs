//! Optional native witnesses retain the original selected-field authority.

use super::*;
use crate::{
    AlgebraicRootRepresentation, AlgebraicRootValidationReport, AlgebraicRootValidationStatus,
};

/// Recover a scalar from retained recursive witnesses or a parameter-independent extension quotient.
/// A missing witness or failed scalar division declines this optional representation.
pub(super) fn represented(value: &SelectedPolynomialValue) -> Option<Real> {
    match &value.0.coordinates {
        Coordinates::Recursive(scalar) => (scalar
            .numerator
            .exact_real_value_with_retained_witnesses()?
            / scalar
                .denominator
                .exact_real_value_with_retained_witnesses()?)
        .ok(),
        Coordinates::Extension {
            numerator,
            denominator,
        } => {
            let ([numerator], [denominator]) = (numerator.as_slice(), denominator.as_slice())
            else {
                return None;
            };
            (represented(numerator)? / represented(denominator)?).ok()
        }
    }
}

/// Seek a native linear or quadratic root strictly inside the open selector, then replay the original equation in the parent field.
/// A candidate must satisfy the original lifted coefficients before it can
/// replace the working monic relation. Missing witnesses or ordinary predicate
/// uncertainty leave that relation intact. A work or storage refusal from
/// candidate construction or equation replay propagates to the selector.
pub(super) fn parent_image<C: SelectedAlgebraContext>(
    parent: &SelectedPolynomialField,
    defining: &[SelectedPolynomialValue],
    monic: &[SelectedPolynomialValue],
    lower: &Real,
    upper: &Real,
    policy: &C,
) -> Result<Option<SelectedPolynomialValue>, SelectedPolynomialError<C::Error>> {
    if !(2..=3).contains(&monic.len()) {
        return Ok(None);
    }
    let mut coefficients = reserved_row(monic.len()).map_err(|_| StorageUnavailable)?;
    for value in monic {
        let Some(scalar) = represented(value) else {
            return Ok(None);
        };
        coefficients.push(scalar);
    }
    let mut source = AlgebraicRootRepresentation {
        constraint_index: 0,
        symbol: crate::SymbolId(0),
        interval_index: 0,
        polynomial_coefficients: coefficients,
        interval: IsolatedRootInterval {
            lower: lower.clone(),
            upper: upper.clone(),
            exact_root: None,
            distinct_root_count: 1,
        },
        validation: AlgebraicRootValidationReport {
            status: AlgebraicRootValidationStatus::Undecided,
            message: None,
        },
    };
    source.validation =
        crate::validate_algebraic_root_representation(&source, hyperlimit::PredicatePolicy::STRICT);
    let Some(compact) = crate::algebraic_tensor_image::selected_root_compaction(&source)
        .transpose()
        .map_err(|_| StorageUnavailable)?
    else {
        return Ok(None);
    };
    let Some(value) = compact.exact_point_witness() else {
        return Ok(None);
    };
    if policy.real_sign(&(value - lower)) != Some(RealSign::Positive)
        || policy.real_sign(&(upper - value)) != Some(RealSign::Positive)
    {
        return Ok(None);
    }
    // Recognition is optional. The consumed proof always checks the original
    // field equation and original open selector, retaining every parent source.
    let attempt = || {
        Ok(
            (evaluate(defining, value, parent)?.sign_strict(policy)? == RealSign::Zero)
                .then(|| parent.constant(value.clone()))
                .transpose()?,
        )
    };
    optional_representation(attempt())
}
