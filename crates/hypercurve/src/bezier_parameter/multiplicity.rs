//! Determine simplicity in the source polynomial, including when
//! deflation leaves a different polynomial on the selected roots.

use super::*;
use hypersolve::bivariate_arithmetic::polynomial_derivative;

/// Which proofs may be reused after verifying the carrier against
/// the source. Only complete deflation supplies scalar orders too.
enum MultiplicityEvidence<'a> {
    /// Use the carrier's own simplicity tests for algebraic roots.
    Carrier,
    /// Every scalar order is in its output slot. The carrier is the
    /// residual after removing precisely those factors in full.
    Deflated,
    /// This divisor can have lower multiplicities than the source.
    CompareDerivative(
        /// Factor whose selected roots must be checked against the source derivative.
        &'a BezierParameterPolynomial,
    ),
}

impl BezierParameterPolynomial {
    /// Classify simple roots of this equation in input order.
    ///
    /// Represented values must satisfy the equation. Algebraic
    /// selections must share a defining polynomial that divides this
    /// one. Reject a proved nonroot, a nonfactor or mixed carriers.
    /// Selections can come from an earlier isolation of that factor.
    /// Its simple roots can have greater multiplicity in this equation.
    ///
    /// Suppress preview signs through incidence, shared factor tests
    /// and the derivative at each represented root. An approximate
    /// terminal remains visible to the enclosing observation.
    ///
    /// A local sign failure leaves that root uncertain. A failed
    /// common proof affects the roots needing it. Denied work blocks
    /// the batch even on cache hits. If the output cannot be reserved,
    /// return the resource error without a classification vector.
    pub(crate) fn simple_root_classifications(
        &self,
        parameters: &[BezierParameter2],
        policy: &CurveContext,
    ) -> CurveResult<Vec<Classification<bool>>> {
        let mut results = match crate::storage::workspace(parameters.len()) {
            Classification::Decided(values) => values,
            Classification::Uncertain(reason) => {
                return Err(CurveError::UncertainFiniteCurveProjection { reason });
            }
        };
        results.resize(
            parameters.len(),
            Classification::Uncertain(UncertaintyReason::Predicate),
        );
        if let Classification::Uncertain(reason) = evaluate_carrier_fact(policy, |policy| {
            self.classify_multiplicities(parameters, policy, &mut results)
        })? {
            results.fill(Classification::Uncertain(reason));
        }
        Ok(results)
    }

    /// Validate the common carrier before sharing evidence. Reserve
    /// derivative coefficients only for represented values or a proper
    /// factor. The caller discards all results on shared work denial.
    fn classify_multiplicities(
        &self,
        parameters: &[BezierParameter2],
        policy: &CurveContext,
        results: &mut [Classification<bool>],
    ) -> CurveResult<Classification<()>> {
        let mut carrier = None;
        let mut uncached = None;
        let mut represented = false;
        for parameter in parameters {
            match parameter {
                BezierParameter2::Exact(_) => represented = true,
                BezierParameter2::Algebraic(root) => {
                    if *carrier.get_or_insert(root.polynomial()) != root.polynomial() {
                        return Err(CurveError::InvalidBezierAlgebraicParameter);
                    }
                    if uncached.is_none() && root.data.shared.simple_root.get() != Some(&true) {
                        uncached = Some(root);
                    }
                }
            }
        }
        let evidence = match carrier {
            Some(factor) if factor != self => decided!(
                self.factor_evidence(factor, parameters, results, policy)?,
                Ok
            ),
            _ => MultiplicityEvidence::Carrier,
        };
        let deflated = matches!(evidence, MultiplicityEvidence::Deflated);
        let compare = matches!(evidence, MultiplicityEvidence::CompareDerivative(_));
        let derivative = if (represented && !deflated) || compare {
            match polynomial_derivative(self.coefficients()) {
                Ok(row) => row,
                Err(_) => {
                    return Ok(Classification::Uncertain(
                        UncertaintyReason::StorageUnavailable,
                    ));
                }
            }
        } else {
            Vec::new()
        };
        let repeated = if let MultiplicityEvidence::CompareDerivative(factor) = evidence {
            factor.repeated_in_source(&derivative, policy)?
        } else if let Some(root) = uncached {
            root.repeated_in_carrier(policy)?
        } else {
            Classification::Decided(None)
        };
        if let Classification::Uncertain(reason) = repeated
            && reason.is_resource_failure()
        {
            return Ok(Classification::Uncertain(reason));
        }
        for (parameter, result) in parameters.iter().zip(results) {
            decided!(crate::policy::decided_after_work(()), Ok);
            *result = match parameter {
                BezierParameter2::Exact(_) if deflated => continue,
                BezierParameter2::Exact(root) => {
                    match classified_real_sign(&self.evaluate(root), policy) {
                        Classification::Decided(RealSign::Zero) => {
                            classified_real_sign(&Real::eval_poly(&derivative, root), policy)
                                .map(|sign| sign != RealSign::Zero)
                        }
                        Classification::Decided(RealSign::Positive | RealSign::Negative) => {
                            return Err(CurveError::InvalidBezierParameter);
                        }
                        Classification::Uncertain(reason) => Classification::Uncertain(reason),
                    }
                }
                BezierParameter2::Algebraic(root) => {
                    if !compare && root.data.shared.simple_root.get() == Some(&true) {
                        Classification::Decided(true)
                    } else {
                        match &repeated {
                            Classification::Decided(None) => Classification::Decided(true),
                            Classification::Decided(Some(sequence)) => {
                                root_count_in_interval_with_sequence(
                                    root.interval(),
                                    sequence,
                                    policy,
                                )?
                                .map(|count| count == 0)
                            }
                            Classification::Uncertain(reason) => Classification::Uncertain(*reason),
                        }
                    }
                }
            };
        }
        Ok(Classification::Decided(()))
    }

    /// Verify a differing carrier Q. If P = tᵏQ and Q(0) is
    /// nonzero, the coefficient shift preserves all Q multiplicities.
    /// Otherwise try removing the supplied rational roots. A filtered
    /// batch can omit some of them. In that case check divisibility
    /// independently. Equal degrees then imply nonzero proportionality.
    fn factor_evidence<'a>(
        &self,
        factor: &'a Self,
        parameters: &[BezierParameter2],
        results: &mut [Classification<bool>],
        policy: &CurveContext,
    ) -> CurveResult<Classification<MultiplicityEvidence<'a>>> {
        if self.degree() > factor.degree() {
            let (low, high) = self
                .coefficients()
                .split_at(self.degree() - factor.degree());
            if low.iter().all(Real::definitely_zero)
                && high == factor.coefficients()
                && high[0].zero_status() == hyperreal::ZeroKnowledge::NonZero
            {
                return Ok(Classification::Decided(MultiplicityEvidence::Carrier));
            }
            if decided!(
                self.replay_deflation(factor, parameters, results, policy),
                Ok
            ) {
                return Ok(Classification::Decided(MultiplicityEvidence::Deflated));
            }
        }
        let coefficients = decided!(crate::storage::copy(self.coefficients()), Ok);
        if decided!(
            polynomial_remainder(coefficients, factor.coefficients(), policy)?,
            Ok
        )
        .is_some()
        {
            return Err(CurveError::InvalidBezierAlgebraicParameter);
        }
        Ok(Classification::Decided(
            if factor.degree() == self.degree() {
                MultiplicityEvidence::Carrier
            } else {
                MultiplicityEvidence::CompareDerivative(factor)
            },
        ))
    }

    /// Remove every occurrence of each distinct rational scalar.
    /// The degree drop gives its multiplicity since earlier factors
    /// are nonzero there. Require an exact match of the residual.
    /// Missing or duplicate factors decline, and the caller replaces
    /// all provisional scalar slots. A refusal blocks the batch.
    fn replay_deflation(
        &self,
        factor: &Self,
        parameters: &[BezierParameter2],
        results: &mut [Classification<bool>],
        policy: &CurveContext,
    ) -> Classification<bool> {
        if !parameters
            .iter()
            .any(|p| matches!(p, BezierParameter2::Exact(_)))
            || self
                .coefficients()
                .iter()
                .any(|value| value.exact_rational_ref().is_none())
        {
            return Classification::Decided(false);
        }
        let mut residual = decided!(crate::storage::copy(self.coefficients()));
        for (parameter, result) in parameters.iter().zip(results) {
            let BezierParameter2::Exact(root) = parameter else {
                continue;
            };
            if root.exact_rational_ref().is_none() || residual.len() <= factor.coefficients().len()
            {
                return Classification::Decided(false);
            }
            let previous = residual.len();
            residual = decided!(deflate_repeated(
                residual,
                root,
                &policy.strict_counterpart()
            ));
            if previous == residual.len() {
                return Classification::Decided(false);
            }
            *result = Classification::Decided(previous - residual.len() == 1);
        }
        Classification::Decided(residual == factor.coefficients())
    }

    /// For a verified factor Q of P, a selected root of Q repeats
    /// in P exactly when P′ also vanishes there. Build one Sturm
    /// chain for gcd(Q, P′). Each bracket isolates one root of Q,
    /// so a different root of P′ inside the bracket cannot interfere.
    /// A constant GCD gives no repeated roots. A failed proof stays
    /// uncertain and never changes Q's own simplicity certificates.
    fn repeated_in_source(
        &self,
        derivative: &[Real],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<UnivariateSturmSequence>>> {
        let Some(gcd) = decided!(self.gcd_with_coefficients(derivative, policy)?, Ok) else {
            return Ok(Classification::Decided(None));
        };
        Ok(sturm_sequence(gcd.coefficients(), policy)?.map(Some))
    }
}

impl BezierAlgebraicParameter2 {
    /// Once the carrier's orders are known to apply, its last
    /// nonzero Sturm remainder already supplies gcd(Q, Q′).
    /// Borrow it from the retained chain without copying the row.
    fn repeated_in_carrier(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<UnivariateSturmSequence>>> {
        let sequence = decided!(self.retained_sturm_sequence(policy)?, Ok);
        repeated_root_sequence(sequence.terminal_polynomial(), policy)
    }
}

/// A constant GCD proves simplicity throughout the carrier. Otherwise
/// count its distinct roots separately on each selected interval.
fn repeated_root_sequence(
    gcd: &[Real],
    policy: &CurveContext,
) -> CurveResult<Classification<Option<UnivariateSturmSequence>>> {
    if gcd.len() <= 1 {
        Ok(Classification::Decided(None))
    } else {
        Ok(sturm_sequence(gcd, policy)?.map(Some))
    }
}
