//! Rational query forms preserve the joint point on which they are evaluated.

use std::cmp::Ordering;

use hypersolve::BivariatePolynomial;
use hypersolve::bivariate_arithmetic::{bivariate_multiply, bivariate_scale, bivariate_subtract};

use crate::bezier_offset::PointFormSource2;
use crate::classify::sign_order;
use crate::storage::copy_bivariate;
use crate::{
    Classification, CurveContext, CurveOperation2, CurvePoint2, CurveResult, ExactCurveError,
    ExactCurveResult, Real,
};

/// Performs binary operations after expressing both operands over a shared point.
mod arithmetic;

/// The source-bound rational query `numerator(x,y) / denominator(x,y)`.
///
/// Both polynomials are evaluated at the same retained point. In particular,
/// a selected fiber keeps its base root and fiber selector. The original
/// denominator must be nonzero even when the quotient admits cancellation.
/// This query view does not reconstruct independent coordinate roots.
///
/// Operations that retain a copy of these grids can report
/// [`crate::UncertaintyReason::StorageUnavailable`] before returning a form
/// or scalar. This covers the copied rows and their coefficients. It does
/// not bound scalar arithmetic, shared ownership or an explicit [`Clone`].
#[derive(Clone)]
pub struct CurvePointRationalForm2 {
    /// Correlated point and both original grids, including every denominator exclusion.
    recipe: PointFormSource2,
    /// Original binary operands, shared across copies so their checked guards remain inspectable.
    operands: Option<std::sync::Arc<[Self; 2]>>,
}

impl std::fmt::Debug for CurvePointRationalForm2 {
    /// Prints the quotient and presence of operand history without recursively expanding the operand graph.
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        // The operand DAG can share the same child many times. A diagnostic
        // must not recursively expand it into an exponentially larger tree.
        // Callers can inspect original guards explicitly through operands().
        formatter
            .debug_struct("CurvePointRationalForm2")
            .field("source", self.source())
            .field("numerator", self.numerator())
            .field("denominator", self.denominator())
            .field("has_operands", &self.operands.is_some())
            .finish()
    }
}

impl CurvePoint2 {
    /// Retains a rational query after checking its original denominator.
    ///
    /// Coefficients use ascending powers: `[i][j]` multiplies `x^i*y^j`.
    /// Poles return [`crate::CurveError::ZeroRationalPointDenominator`], and unavailable
    /// selected-field proofs remain typed. No cancellation removes a pole.
    pub fn rational_form(
        &self,
        numerator: BivariatePolynomial,
        denominator: BivariatePolynomial,
    ) -> ExactCurveResult<CurvePointRationalForm2> {
        let form = CurvePointRationalForm2 {
            recipe: PointFormSource2::new(self.clone(), numerator, denominator),
            operands: None,
        };
        resolve(CurveOperation2::Construction, |policy| {
            crate::bezier_offset::point_rational_denominator_sign(
                form.source(),
                form.denominator(),
                policy,
            )
        })?;
        Ok(form)
    }
}

impl CurvePointRationalForm2 {
    /// Copies the retained query without evaluating it again.
    ///
    /// Like [`Clone::clone`], this preserves the point selection and all
    /// denominator factors. Both coefficient grids are copied verbatim,
    /// while the original operand history stays shared. Use this when an
    /// operation must report a refused grid or row reservation as a
    /// [`crate::UncertaintyReason::StorageUnavailable`] construction blocker.
    /// This does not bound allocations inside scalars or the source point.
    pub fn try_clone(&self) -> ExactCurveResult<Self> {
        Ok(Self {
            recipe: ExactCurveError::decided(
                CurveOperation2::Construction,
                self.recipe.checked_copy(),
            )?,
            operands: self.operands.clone(),
        })
    }

    /// Original operands of a binary query, when this form was constructed by
    /// arithmetic. Their source points and original pole guards remain owned.
    pub fn operands(&self) -> Option<(&Self, &Self)> {
        self.operands.as_deref().map(|pair| (&pair[0], &pair[1]))
    }
    /// Borrows the complete correlated source point.
    pub const fn source(&self) -> &CurvePoint2 {
        &self.recipe.source
    }

    /// Borrows the numerator in the coordinates of the retained source.
    /// Arithmetic can pull the input polynomials back into that common field.
    pub const fn numerator(&self) -> &BivariatePolynomial {
        &self.recipe.numerator
    }

    /// Borrows the denominator in the retained chart, including pole factors kept by arithmetic.
    pub const fn denominator(&self) -> &BivariatePolynomial {
        &self.recipe.denominator
    }

    /// Compares with an authored value without discarding source correlation.
    pub fn compare_to_real(&self, value: &Real) -> ExactCurveResult<Ordering> {
        resolve(CurveOperation2::Classification, |policy| {
            let residual = bivariate_subtract(
                self.numerator(),
                &bivariate_scale(decided!(copy_bivariate(self.denominator()), Ok), value),
            );
            crate::bezier_offset::point_rational_form_sign(
                self.source(),
                &residual,
                self.denominator(),
                policy,
            )
            .map(|sign| sign.map(sign_order))
        })
    }

    /// Compares two exact queries, retaining both original source authorities.
    pub fn compare(&self, other: &Self) -> ExactCurveResult<Ordering> {
        resolve(CurveOperation2::Classification, |policy| {
            if self.recipe.same_source(&other.recipe) {
                // Subtract in the joint field before constructing any image.
                let residual = bivariate_subtract(
                    &bivariate_multiply(self.numerator(), other.denominator()),
                    &bivariate_multiply(other.numerator(), self.denominator()),
                );
                return crate::bezier_offset::point_rational_form_sign(
                    self.source(),
                    &residual,
                    &bivariate_multiply(self.denominator(), other.denominator()),
                    policy,
                )
                .map(|sign| sign.map(sign_order));
            }
            let first = decided!(self.parameter_with_policy(policy)?, Ok);
            let second = decided!(other.parameter_with_policy(policy)?, Ok);
            first.cmp_by_refinement(&second, policy)
        })
    }

    /// Retains this rational value as a source-bound exact scalar parameter.
    ///
    /// The original point and denominator remain available for native replay.
    /// A zero denominator stays invalid even if algebraic cancellation is possible.
    pub fn parameter(&self) -> ExactCurveResult<crate::CurveParameter2> {
        resolve(CurveOperation2::Evaluation, |policy| {
            crate::selected_query_scalar::SelectedQueryScalar2::replay(
                decided!(self.recipe.checked_copy(), Ok),
                policy,
            )
            .map(|value| value.map(crate::CurveParameter2::from_polynomial_query))
        })
    }

    /// Exposes the polynomial recipe of a retained scalar. The scalar stores the
    /// checked point and polynomials, so this view has no binary operand history.
    pub(crate) fn retained_query(source: PointFormSource2) -> Self {
        Self {
            recipe: source,
            operands: None,
        }
    }

    /// Returns a conservative exact enclosure, with no promised width.
    ///
    /// An image relation, when needed, is selected using this same source.
    /// The enclosure never replaces that source or becomes point authority.
    pub fn bounds(&self) -> ExactCurveResult<(Real, Real)> {
        resolve(CurveOperation2::Evaluation, |policy| {
            Ok(match self.parameter_with_policy(policy)? {
                Classification::Decided(parameter) => match parameter.scalar_bounds() {
                    Some((lower, upper)) => Classification::Decided((lower.clone(), upper.clone())),
                    None => Classification::Uncertain(crate::UncertaintyReason::Unsupported),
                },
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            })
        })
    }

    /// Resolves the quotient for comparison or enclosure under the current operation policy.
    fn parameter_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<crate::CurveParameter2>> {
        crate::bezier_offset::point_rational_form_parameter(
            self.source(),
            self.numerator(),
            self.denominator(),
            policy,
        )
    }
}

/// Runs a classified query in the principal context and attaches the operation
/// to any kernel error or undecided predicate.
fn resolve<T>(
    kind: CurveOperation2,
    operation: impl Fn(&CurveContext) -> CurveResult<Classification<T>>,
) -> ExactCurveResult<T> {
    crate::policy::resolve_certified_operation(&crate::policy::principal_context(), operation)
        .map(crate::CurveOutcome::into_value)
        .map_err(|cause| ExactCurveError::invalid_unattributed(kind, cause))
        .and_then(|value| ExactCurveError::decided(kind, value))
}

#[cfg(test)]
mod tests {
    //! Retained coefficient storage and original poles across arithmetic and replay.
    use super::*;
    use crate::UncertaintyReason;
    use crate::storage::with_refused_workspace;
    use crate::test_support::{bivariate as p, cube_root_half_point, point, ratio};

    /// At y³ = 1/2, 2y⁴ − y − 1 is −1. At y = 1 the same guard vanishes.
    fn selected() -> CurvePointRationalForm2 {
        cube_root_half_point()
            .rational_form(p(&[&[1, 0, 0, 1]]), p(&[&[-1, -1, 0, 0, 2]]))
            .unwrap()
    }

    /// Reject success, invalid geometry and work exhaustion at the selected reservation.
    #[track_caller]
    fn refused<T>(result: ExactCurveResult<T>, kind: CurveOperation2) {
        assert!(matches!(result, Err(ExactCurveError::Blocked(b))
            if b.reason() == UncertaintyReason::StorageUnavailable && b.operation() == kind));
    }

    /// Denying a residual or scalar row must leave the original selected point reusable.
    #[test]
    fn comparison_and_replay_refuse_incomplete_rows() {
        let form = selected();
        let value = ratio(-3, 2);
        refused(
            with_refused_workspace(5, 0, || form.compare_to_real(&value)),
            CurveOperation2::Classification,
        );
        for n in [4, 5] {
            refused(
                with_refused_workspace(n, 0, || form.parameter()),
                CurveOperation2::Evaluation,
            );
        }
        let replay = form.parameter().unwrap().rational_form_source().unwrap();
        assert_eq!(replay.source(), form.source());
        assert_eq!(replay.numerator(), form.numerator());
        assert_eq!(replay.denominator(), form.denominator());
        assert_eq!(replay.compare_to_real(&value).unwrap(), Ordering::Equal);
    }

    /// Neither a shared denominator nor either history entry can be dropped to save space.
    #[test]
    fn binary_and_scaled_forms_require_complete_guards() {
        let a = selected();
        for skip in 0..3 {
            refused(
                with_refused_workspace(5, skip, || a.add(&a)),
                CurveOperation2::Construction,
            );
        }
        let sum = a.add(&a).unwrap();
        for n in [4, 5] {
            refused(
                with_refused_workspace(n, 0, || sum.scaled(&Real::zero())),
                CurveOperation2::Construction,
            );
        }
        let zero = sum.scaled(&Real::zero()).unwrap();
        assert_eq!(zero.denominator(), a.denominator());
        assert_eq!(
            zero.compare_to_real(&Real::zero()).unwrap(),
            Ordering::Equal
        );
        let (left, right) = zero.operands().unwrap();
        for original in [left, right] {
            assert_eq!(original.source(), a.source());
            assert_eq!(original.numerator(), a.numerator());
            assert_eq!(original.denominator(), a.denominator());
        }
        assert!(matches!(
            CurvePoint2::from(point(0, 1))
                .rational_form(zero.numerator().clone(), zero.denominator().clone()),
            Err(ExactCurveError::Invalid {
                cause: crate::CurveError::ZeroRationalPointDenominator,
                ..
            })
        ));
    }

    /// Pullback to the native fiber needs both full grids, even without a map.
    #[test]
    fn selected_source_refuses_partial_pullback() {
        let a = selected();
        let pull = || {
            crate::bezier_offset::point_form_source(
                a.source(),
                a.numerator(),
                a.denominator(),
                &CurveContext::STRICT,
            )
            .unwrap()
        };
        for n in [4, 5] {
            assert!(matches!(
                with_refused_workspace(n, 0, pull),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
        }
        let Classification::Decided(retry) = pull() else {
            panic!("lost native fiber")
        };
        assert_eq!(retry.numerator, *a.numerator());
        assert_eq!(retry.denominator, *a.denominator());
        assert_eq!(retry.source, *a.source());
    }

    /// A reversed selected query is 1 − (−3/2) = 5/2. A constant affine
    /// image and a reciprocal must both retain its original excluded point.
    #[test]
    fn selected_chart_refusal_preserves_complement_and_original_pole() {
        let a = selected();
        let parameter = a.parameter().unwrap();
        let query = parameter.as_polynomial_query().unwrap().unit_complement();
        let affine = || {
            query
                .affine_image_unbounded(&0.into(), &7.into(), &CurveContext::STRICT)
                .unwrap()
        };
        let reciprocal = || {
            query
                .projective_image_unbounded(
                    &[1.into(), 0.into()],
                    &[0.into(), 1.into()],
                    &CurveContext::STRICT,
                )
                .unwrap()
        };
        for chart in [&affine as &dyn Fn() -> _, &reciprocal] {
            assert!(matches!(
                with_refused_workspace(5, 0, chart),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
        }
        for (image, expected) in [(affine(), 7.into()), (reciprocal(), ratio(2, 5))] {
            let Classification::Decided(image) = image else {
                panic!("retry declined")
            };
            let form = CurvePointRationalForm2::retained_query(image.query());
            assert_eq!(form.compare_to_real(&expected).unwrap(), Ordering::Equal);
            assert!(matches!(
                CurvePoint2::from(point(0, 1))
                    .rational_form(form.numerator().clone(), form.denominator().clone()),
                Err(ExactCurveError::Invalid {
                    cause: crate::CurveError::ZeroRationalPointDenominator,
                    ..
                })
            ));
        }
    }

    /// A consumer needing a new owner can refuse the outer table or
    /// either row without affecting the checked operand graph on retry.
    #[test]
    fn checked_form_copy_retains_history_and_guards() {
        let a = selected();
        let sum = a.add(&a).unwrap();
        for (n, skip) in [(1, 0), (4, 0), (1, 1), (5, 0)] {
            refused(
                with_refused_workspace(n, skip, || sum.try_clone()),
                CurveOperation2::Construction,
            );
        }
        let retained = sum.try_clone().unwrap();
        assert_eq!(retained.source(), sum.source());
        assert_eq!(retained.numerator(), sum.numerator());
        assert_eq!(retained.denominator(), sum.denominator());
        let (a, b) = sum.operands().unwrap();
        let (x, y) = retained.operands().unwrap();
        assert!(std::ptr::eq(a, x) && std::ptr::eq(b, y));
        drop(sum);
        assert_eq!(
            retained.compare_to_real(&(-3).into()).unwrap(),
            Ordering::Equal
        );
    }

    /// Pin successful guard and residual dispatch for the same retained source under both policies.
    #[cfg(feature = "dispatch-trace")]
    #[test]
    fn arithmetic_replay_dispatch() {
        use crate::{PredicatePolicy, evaluate_under};
        use hyperreal::dispatch_trace;
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let a = selected();
            dispatch_trace::reset();
            let result = dispatch_trace::with_recording(|| {
                evaluate_under(policy, || {
                    let sum = a.add(&a).unwrap();
                    let quotient = sum.divide(&a).unwrap();
                    assert!(quotient.operands().unwrap().0.operands().is_some());
                    let replay = quotient
                        .parameter()
                        .unwrap()
                        .rational_form_source()
                        .unwrap();
                    assert_eq!(replay.denominator(), quotient.denominator());
                    replay.compare_to_real(&2.into()).unwrap()
                })
            });
            let trace = dispatch_trace::take_trace();
            assert_eq!(
                trace.path_count("hypercurve", "point-polynomial-sign", "dispatch"),
                6
            );
            assert_eq!(
                trace.path_count(
                    "hypercurve",
                    "algebraic-parameter-sign",
                    "retained-interval-sign"
                ),
                1
            );
            assert_eq!(
                trace.path_count(
                    "hypercurve",
                    "algebraic-parameter-sign",
                    "retained-singleton-query"
                ),
                4
            );
            assert_eq!(result.certified().unwrap(), Ordering::Equal);
        }
    }
}
