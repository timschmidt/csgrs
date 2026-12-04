//! Hypercurve's evaluation context for exact selected-algebra constructions.
//!
//! Dense tuple signs live in Hypersolve; Hypercurve supplies its policy
//! protocol and imports each one-root selection into the parameter sign
//! evaluator. Its finite chart may extend outside the unit interval.

use super::*;

impl hypersolve::SelectedAlgebraContext for CurveContext {
    /// Propagate scalar failures and selected-field invariant errors through the curve kernel.
    type Error = CurveError;

    /// Decide a scalar sign using the active curve predicate pass and its certainty accounting.
    fn real_sign(&self, value: &Real) -> Option<RealSign> {
        real_sign(value, self)
    }

    /// Use the curve context’s certified counterpart for exact polynomial decisions.
    fn strict_counterpart(&self) -> Self {
        Self::strict_counterpart(self)
    }

    /// Suppress approximate terminals while preserving the caller’s replay policy.
    fn strict_predicate_pass<T>(&self, evaluate: impl FnOnce() -> T) -> T {
        Self::strict_predicate_pass(self, evaluate)
    }

    /// Restrict a speculative sign query to the bounded exact pass.
    fn bounded_exact_predicate_pass<T>(&self, evaluate: impl FnOnce() -> T) -> T {
        Self::bounded_exact_predicate_pass(self, evaluate)
    }

    /// Tell the solver when to return an undecided bounded sign to its caller.
    fn has_bounded_exact_predicate_budget(&self) -> bool {
        Self::has_bounded_exact_predicate_budget(self)
    }

    /// Adopt the selected finite root on its own chart, including roots outside the unit
    /// interval. Sign the ascending power coefficients with the retained parameter and
    /// propagate selection failures. Prior work denial skips the import. Dispatch
    /// tracing counts only decisions that survive the final work check.
    fn univariate_sign_at_root(
        &self,
        coefficients: &[Real],
        root: &AlgebraicRootRepresentation,
    ) -> CurveResult<Classification<RealSign>> {
        if hypersolve::work_budget::exhaustion().is_some() {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        let result =
            match BezierParameter2::from_algebraic_root_representation_unbounded(root, self)? {
                Classification::Decided(parameter) => {
                    signed_coefficients_at_parameter(coefficients, &parameter, self)?
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            };
        let result = crate::policy::classification_after_work(result);
        #[cfg(feature = "dispatch-trace")]
        if result.is_decided() {
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "dense-polynomial-tuple-sign",
                "retained-univariate-parameter",
            );
        }
        Ok(result)
    }
}
