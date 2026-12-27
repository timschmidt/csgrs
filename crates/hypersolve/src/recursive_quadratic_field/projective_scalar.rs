//! Positive-denominator quotients over one retained recursive quadratic field.

use super::*;

/// A quotient over a shared selected field with a strictly positive denominator.
///
/// The public components can be assembled independently. Use [`Self::validate`]
/// to establish those requirements for the current pair before retaining it as
/// a curve parameter. Changing either component can invalidate that evidence.
#[derive(Clone, Debug)]
pub struct RecursiveQuadraticProjectiveScalar {
    /// Numerator in the shared field.
    pub numerator: RecursiveQuadraticValue,
    /// Denominator in the same field. Its selected value must be strictly positive.
    pub denominator: RecursiveQuadraticValue,
}

impl RecursiveQuadraticProjectiveScalar {
    /// Optionally removes a globally invertible rational polynomial denominator
    /// over one native source. The shared modular helper checks its Bezout
    /// identity against the unchanged defining equation before publication.
    /// The caller has already established denominator positivity. Returning
    /// `None` leaves the original selected-local quotient in place, including
    /// when the denominator has a zero on a different component.
    /// A refused inverse or product row instead stops this attempt.
    /// Base expression construction retains its own optional contract.
    pub(crate) fn normalized_rational_quotient(
        &self,
    ) -> Result<Option<Self>, std::collections::TryReserveError> {
        use crate::integer_interpolation::{
            rational_polynomial_inverse_modulo, rational_polynomial_product_modulo, reserved_row,
        };
        if self.denominator.is_coefficientwise_stored_one() {
            return Ok(None);
        }
        let (
            RecursiveQuadraticValueData::Base {
                field,
                expression: numerator,
                ..
            },
            RecursiveQuadraticValueData::Base {
                field: denominator_field,
                expression: denominator,
                ..
            },
        ) = (self.numerator.data.as_ref(), self.denominator.data.as_ref())
        else {
            return Ok(None);
        };
        if !Arc::ptr_eq(field, denominator_field) || field.sources.len() != 1 {
            return Ok(None);
        }
        let stored_zero = |polynomial: &DenseTensorPolynomial| {
            polynomial.coefficients().iter().all(|coefficient| {
                coefficient
                    .exact_rational_ref()
                    .is_some_and(|value| value.is_zero())
            })
        };
        if [numerator, denominator].iter().any(|expression| {
            ![&expression.first, &expression.second, &expression.product]
                .iter()
                .all(|polynomial| stored_zero(polynomial))
        }) {
            return Ok(None);
        }
        let modulus = &field.sources[0].polynomial_coefficients;
        let inverse = match denominator.rational.coefficients() {
            [constant] if constant.exact_rational_ref().is_some() => {
                let Ok(value) = Real::one() / constant else {
                    return Ok(None);
                };
                let mut inverse = reserved_row(1)?;
                inverse.push(value);
                inverse
            }
            coefficients => {
                let Some(row) = rational_polynomial_inverse_modulo(coefficients, modulus)? else {
                    return Ok(None);
                };
                row
            }
        };
        let Some(coefficients) = rational_polynomial_product_modulo(
            numerator.rational.coefficients(),
            &inverse,
            modulus,
        )?
        else {
            return Ok(None);
        };
        let mut dimensions = reserved_row(1)?;
        dimensions.push(coefficients.len());
        let mut expression = numerator.clone();
        expression.rational = DenseTensorPolynomial::try_new(dimensions, coefficients)
            .expect("a reduced univariate row has at least one coefficient");
        let Ok(numerator) = RecursiveQuadraticValue::from_base(field.clone(), expression) else {
            return Ok(None);
        };
        let Some(denominator) = RecursiveQuadraticField::Base(field.clone()).constant(Real::one())
        else {
            return Ok(None);
        };
        Ok(Some(Self {
            numerator,
            denominator,
        }))
    }

    /// Whether both components belong to the same retained field. Independent
    /// presentations must first be embedded into a common field.
    fn shares_field(&self) -> bool {
        self.numerator.field().same_field(&self.denominator.field())
    }

    /// Require a common retained field and a strictly proved positive denominator.
    /// Unrelated fields yield [`UncertaintyReason::Unsupported`]. An unresolved strict
    /// sign retains its reason. A proved nonpositive denominator is a field invariant error.
    pub fn validate<C: SelectedAlgebraContext>(
        &self,
        policy: &C,
    ) -> Result<Classification<()>, C::Error> {
        if !self.shares_field() {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        }
        self.check_positive_denominator(policy)
    }

    /// Check the denominator on its selected sheet under the strict counterpart of the policy.
    fn check_positive_denominator<C: SelectedAlgebraContext>(
        &self,
        policy: &C,
    ) -> Result<Classification<()>, C::Error> {
        match self.denominator.sign(&policy.strict_counterpart())? {
            Classification::Decided(RealSign::Positive) => Ok(Classification::Decided(())),
            Classification::Decided(RealSign::Zero | RealSign::Negative) => {
                Err(FieldInvariantError(
                    "a recursive projective scalar lost its positive denominator".into(),
                )
                .into())
            }
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        }
    }

    /// Enclose the quotient after cumulative source refinement.
    /// Unrelated fields, unavailable bounds and a denominator interval
    /// without a certified positive lower bound give `Unsupported`.
    /// A work or storage refusal on either component stops the quotient.
    pub fn interval(&self, refinement_steps: usize) -> Result<RealInterval, UncertaintyReason> {
        if !self.shares_field() {
            return Err(UncertaintyReason::Unsupported);
        }
        self.numerator
            .interval(refinement_steps, None)?
            .divide_by_positive(&self.denominator.interval(refinement_steps, None)?)
            .ok_or(UncertaintyReason::Unsupported)
    }

    /// Return a scalar witness for a source-free positive-denominator quotient.
    /// Selected source axes must retain their own authority through publication.
    /// Incompatible fields, missing witnesses and an unproved denominator return `None`.
    pub fn exact_real_value(&self) -> Option<Real> {
        if !self.shares_field() {
            return None;
        }
        let field = self.numerator.field();
        let mut field = &field;
        loop {
            match field {
                RecursiveQuadraticField::Base(base) if base.sources.is_empty() => break,
                RecursiveQuadraticField::Base(_) => return None,
                RecursiveQuadraticField::Extension(extension) => field = &extension.parent,
            }
        }
        let numerator = self.numerator.exact_real_value_with_retained_witnesses()?;
        let denominator = self
            .denominator
            .exact_real_value_with_retained_witnesses()?;
        if strict_real_sign(&denominator) != Some(RealSign::Positive) {
            return None;
        }
        (numerator / denominator).ok()
    }

    /// Publishes this projective scalar as one selected algebraic root.
    ///
    /// Already-proved exact scalar witnesses publish directly over their
    /// coefficient field. Otherwise the linear image equation
    /// `numerator - z * denominator` is projected through the retained tower.
    /// The result identifies the selected scalar image. Keep the original
    /// quotient when a consumer needs its joint field construction. The
    /// projection path uses this quotient's enclosures to select the image
    /// root and can report uncertainty when projection or isolation falls short.
    /// A refused witness or source row stops projection with storage uncertainty.
    pub fn represented_value<C: SelectedAlgebraContext>(
        &self,
        policy: &C,
    ) -> Result<Classification<AlgebraicRootRepresentation>, C::Error> {
        crate::decided!(self.validate(policy)?, Ok);
        let exact_numerator = self.numerator.exact_real_value_with_retained_witnesses();
        let exact_denominator = self.denominator.exact_real_value_with_retained_witnesses();
        if let (Some(numerator), Some(denominator)) = (exact_numerator, exact_denominator)
            && let Ok(inverse) = denominator.inverse_ref_assuming_nonzero()
        {
            let representation = crate::decided!(
                crate::classification::coefficient_storage(
                    AlgebraicRootRepresentation::from_exact_value(&(numerator * inverse))
                ),
                Ok
            );
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypersolve",
                "recursive-projective-scalar-image",
                "exact-scalar-witness",
            );
            return Ok(Classification::Decided(representation));
        }
        let Some((base, mut relation)) = recursive_quadratic_polynomial_projection(vec![
            self.numerator.clone(),
            self.denominator.scale(&Real::from(-1_i8)).ok_or_else(|| {
                FieldInvariantError(
                    "a recursive scalar image exceeded its coefficient-field budget".into(),
                )
            })?,
        ]) else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        // Reuse proved source witnesses before elimination. Rational axes
        // disappear, and quadratic values keep small rational carriers even
        // when their original selected roots came from larger eliminants.
        // General exact coefficient substitution remains available when some
        // axes are unresolved. The original field still owns source replay.
        let has_unresolved_source = base.source_real_witnesses.iter().any(Option::is_none);
        let mut sources = crate::decided!(
            crate::classification::coefficient_storage(crate::integer_interpolation::reserved_row(
                base.sources.len().max(1)
            ),),
            Ok
        );
        for (source, witness) in base.sources.iter().zip(&base.source_real_witnesses) {
            if let Some(witness) = witness {
                let mut compact = crate::decided!(
                    crate::classification::coefficient_storage(
                        AlgebraicRootRepresentation::from_exact_value(witness),
                    ),
                    Ok
                );
                if has_unresolved_source
                    || compact
                        .polynomial_coefficients
                        .iter()
                        .all(|c| c.exact_rational_ref().is_some())
                {
                    compact.constraint_index = source.constraint_index;
                    compact.symbol = source.symbol;
                    compact.interval_index = source.interval_index;
                    sources.push(compact);
                    continue;
                }
            }
            sources.push(crate::decided!(
                crate::classification::coefficient_storage(
                    crate::represented_root::copy_represented_root(source),
                ),
                Ok
            ));
        }
        if sources.is_empty() {
            // The tensor-image authority requires at least one selected axis.
            // A constant exact-zero axis is certified independent and removed
            // before elimination, so it changes neither the image polynomial
            // nor its authored root sheet.
            let dimensions = vec![1, relation.dimensions()[0]];
            let Some(with_dummy_axis) =
                DenseTensorPolynomial::try_new(dimensions, relation.coefficients().to_vec())
            else {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            };
            relation = with_dummy_axis;
            sources.push(crate::decided!(
                crate::classification::coefficient_storage(
                    AlgebraicRootRepresentation::from_exact_value(&Real::zero())
                ),
                Ok
            ));
        }
        Ok(represented_tensor_coordinate_refined(
            &relation,
            &sources,
            8,
            512,
            "recursive-projective-scalar-image",
            |_, refinement_steps, _| match self.interval(refinement_steps) {
                Ok(interval) => Classification::Decided(Some(interval)),
                Err(UncertaintyReason::Unsupported) => Classification::Decided(None),
                Err(reason) => Classification::Uncertain(reason),
            },
        )
        .map(|value| crate::compact_algebraic_root_low_degree_witness(&value).unwrap_or(value)))
    }

    /// Compare with a scalar by signing the cross-multiplied difference. A strict
    /// positive-denominator proof authorizes the sign convention. Unrelated
    /// fields and nonpositive denominators return the context's field error.
    pub fn order_to_real<C: SelectedAlgebraContext>(
        &self,
        value: &Real,
        policy: &C,
    ) -> Result<Classification<std::cmp::Ordering>, C::Error> {
        if !self.shares_field() {
            return Err(FieldInvariantError(
                "a recursive parameter comparison crossed retained fields".into(),
            )
            .into());
        }
        crate::decided!(self.check_positive_denominator(policy)?, Ok);
        let difference = self
            .numerator
            .subtract(&self.denominator.scale(value).ok_or_else(|| {
                FieldInvariantError(
                    "a recursive parameter comparison exceeded its field budget".into(),
                )
            })?)
            .ok_or_else(|| {
                FieldInvariantError(
                    "a recursive parameter comparison crossed retained fields".into(),
                )
            })?;
        Ok(difference.sign(policy)?.map(|sign| match sign {
            RealSign::Negative => std::cmp::Ordering::Less,
            RealSign::Zero => std::cmp::Ordering::Equal,
            RealSign::Positive => std::cmp::Ordering::Greater,
        }))
    }
}
