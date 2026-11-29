//! Hypercurve's evaluation context for exact selected-algebra constructions.
//!
//! Dense tuple signs live in Hypersolve; Hypercurve supplies its policy
//! protocol and the retained algebraic-parameter sign authority, whose
//! interval, replay and witness caches serve every one-root query.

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
    /// propagate selection failures. Dispatch tracing counts only decided queries.
    fn univariate_sign_at_root(
        &self,
        coefficients: &[Real],
        root: &AlgebraicRootRepresentation,
    ) -> CurveResult<Classification<RealSign>> {
        let result =
            match BezierParameter2::from_algebraic_root_representation_unbounded(root, self)? {
                Classification::Decided(parameter) => {
                    signed_coefficients_at_parameter(coefficients, &parameter, self)?
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            };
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
