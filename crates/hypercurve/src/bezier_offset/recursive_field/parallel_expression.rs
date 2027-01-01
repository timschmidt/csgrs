//! Exact signed expressions on a retained quadratic field with one speed root.

use super::*;

impl BezierRecursiveQuadraticParallelExpression2 {
    /// Store the rational and radical coefficient polynomials for R + Q√S with the shared
    /// squared-speed polynomial S. Initialize an empty norm cache. The caller supplies
    /// compatible coefficients and selects the positive sheet during evaluation.
    /// Return a work or storage refusal if the memo cannot be shared.
    pub(in crate::bezier_offset) fn new(
        rational: Vec<RecursiveQuadraticValue>,
        radical: Vec<RecursiveQuadraticValue>,
        speed_squared: triomphe::Arc<[RecursiveQuadraticValue]>,
    ) -> Result<Self, UncertaintyReason> {
        Ok(Self {
            rational,
            radical,
            speed_squared,
            squared_magnitude: crate::storage::proof_owner(OnceLock::new())?,
        })
    }

    /// Substitute √S = 1 for an undisplaced rational target. Adding the
    /// rows directly avoids the conjugate sheet and preserves stationary
    /// parameters. Propagate any refused coefficient arithmetic.
    pub(in crate::bezier_offset) fn unit_speed_polynomial(
        &self,
    ) -> Result<Vec<RecursiveQuadraticValue>, UncertaintyReason> {
        recursive_quadratic_polynomial_combine(&self.rational, &self.radical, false)
    }

    /// Borrow the cached norm for a procedural speed root. Only the
    /// unit-speed chart needs a fresh sum. The caller must use the same
    /// speed convention that produced the expression.
    pub(in crate::bezier_offset) fn elimination_row(
        &self,
        unit_speed: bool,
    ) -> Result<Cow<'_, [RecursiveQuadraticValue]>, UncertaintyReason> {
        if unit_speed {
            self.unit_speed_polynomial().map(Cow::Owned)
        } else {
            self.squared_magnitude_difference().map(Cow::Borrowed)
        }
    }

    /// Compute and share the coefficients of R² − Q²S. A zero of this polynomial still
    /// requires a sheet test for R + Q√S. Check the work scope even for a cache hit.
    /// Failed arithmetic keeps its reason and leaves a cold cache available for retry.
    pub(in crate::bezier_offset) fn squared_magnitude_difference(
        &self,
    ) -> Result<&[RecursiveQuadraticValue], UncertaintyReason> {
        crate::storage::proof_slots(crate::policy::poll_work())?;
        if self.squared_magnitude.get().is_none() {
            let rational_squared =
                recursive_quadratic_polynomial_multiply(&self.rational, &self.rational)?;
            let radical_squared =
                recursive_quadratic_polynomial_multiply(&self.radical, &self.radical)?;
            let radical_speed =
                recursive_quadratic_polynomial_multiply(&radical_squared, &self.speed_squared)?;
            let magnitude =
                recursive_quadratic_polynomial_combine(&rational_squared, &radical_speed, true)?;
            crate::storage::proof_slots(crate::policy::poll_work())?;
            let _ = self.squared_magnitude.set(magnitude);
        }
        self.squared_magnitude
            .get()
            .map(Vec::as_slice)
            .ok_or(UncertaintyReason::Unsupported)
    }

    /// Sign A + B√S through the retained parameter's polynomial
    /// authority. Strict positive speed and component signs select the
    /// authored sheet. Zero speed is a boundary and negative squared
    /// speed is inconsistent. Check work around each callback, including
    /// those that suffice to decide without computing a norm.
    pub(in crate::bezier_offset) fn sign_with_positive_speed(
        &self,
        policy: &CurveContext,
        mut polynomial_sign: impl FnMut(
            &[RecursiveQuadraticValue],
        ) -> CurveResult<Classification<RealSign>>,
    ) -> CurveResult<Classification<RealSign>> {
        let mut sign = |row: &[RecursiveQuadraticValue]| {
            crate::policy::classify_result_with_work(|| polynomial_sign(row))
        };
        match policy.strict_predicate_pass(|| sign(&self.speed_squared))? {
            Classification::Decided(RealSign::Positive) => {}
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Decided(RealSign::Negative) => {
                return Err(CurveError::Topology(
                    "a recursive parallel target had negative speed squared".into(),
                ));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        let rational_sign = sign(&self.rational)?;
        if rational_sign.is_resource_failure() {
            return Ok(rational_sign);
        }
        let radical_sign = sign(&self.radical)?;
        if radical_sign.is_resource_failure() {
            return Ok(radical_sign);
        }
        if let (Classification::Decided(rational), Classification::Decided(radical)) =
            (&rational_sign, &radical_sign)
            && let Some(sign) = same_positive_root_sheet_signs(*rational, *radical)
        {
            return Ok(Classification::Decided(sign));
        }
        let magnitude = decided!(
            Classification::from(self.squared_magnitude_difference()),
            Ok
        );
        let magnitude_sign = sign(magnitude)?;
        Ok(positive_root_sum_sign_from_components(
            rational_sign,
            radical_sign,
            magnitude_sign,
        ))
    }
}
