//! A scalar query retains its correlated point and checked field enclosure.

use crate::bezier_offset::PointFormSource2;
use crate::policy::{classify_with_work, decided_after_work, poll_work};
use crate::selected_field::{self as field, Enclosure, Value};
use crate::selected_scalar::SelectedScalar2;
use crate::storage::copy_bivariate;
use crate::{Classification, CurveContext, CurveResult, Real, UncertaintyReason};
use hypersolve::bivariate_arithmetic::bivariate_scale;
use hypersolve::{BivariatePolynomial, RealInterval};
use std::{cmp::Ordering, sync::OnceLock};
use triomphe::Arc;

/// A rational value in the selected field of one correlated source point.
/// Replaying the retained recipe requires no prior promotion to a standalone Bézier parameter.
#[derive(Clone)]
pub(crate) struct SelectedQueryScalar2 {
    /// Clones and both orientations share one checked field enclosure.
    data: Arc<QueryEnclosure>,
    /// Interpret the original quotient as one minus its value.
    complement: bool,
}

/// A refinement replaces the enclosure and its reflected bounds together.
/// The point and original quotient retain their identity across refinements.
struct QueryEnclosure {
    /// The source point, numerator and uncancelled denominator.
    source: Arc<PointFormSource2>,
    /// Field element and closed interval in the original orientation.
    enclosure: Enclosure,
    /// Exact reflection of this interval, computed only if requested.
    /// This cache contains no predicate result or policy-dependent choice.
    reflected: OnceLock<RealInterval>,
}

impl std::fmt::Debug for SelectedQueryScalar2 {
    /// Shows the current interval and chart orientation without traversing the source graph.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SelectedQueryScalar2")
            .field("bounds", self.bounds())
            .field("complement", &self.complement)
            .finish_non_exhaustive()
    }
}

impl PartialEq for SelectedQueryScalar2 {
    /// Recognizes the same stored recipe in the same orientation. Independent recipes require field comparison.
    fn eq(&self, other: &Self) -> bool {
        self.complement == other.complement && Arc::ptr_eq(&self.data.source, &other.data.source)
    }
}

/// Stop field-image construction if any row of the retained recipe was refused.
fn refused_grid(_: std::collections::TryReserveError) -> field::FieldError<crate::CurveError> {
    field::FieldError::Uncertain(UncertaintyReason::StorageUnavailable)
}

/// Keep a refused shared recipe or enclosure on the field uncertainty channel.
fn share<T>(value: T) -> field::Result<Arc<T>> {
    crate::storage::share(value)
        .map_err(|_| field::FieldError::Uncertain(UncertaintyReason::StorageUnavailable))
}

impl SelectedQueryScalar2 {
    /// Retains a recipe alongside its caller-supplied field value after obtaining an enclosure under the given policy.
    pub(crate) fn new(
        source: PointFormSource2,
        value: Value,
        policy: &CurveContext,
    ) -> field::Result<Self> {
        let enclosure = field::decided(value.enclosed(policy)?)?;
        Self::with_enclosure(share(source)?, enclosure, false)
    }

    /// Publish both orientations as small handles. A refused owner drops
    /// the unpublished enclosure and leaves any earlier refinement intact.
    fn with_enclosure(
        source: Arc<PointFormSource2>,
        enclosure: Enclosure,
        complement: bool,
    ) -> field::Result<Self> {
        Ok(Self {
            data: share(QueryEnclosure {
                source,
                enclosure,
                reflected: OnceLock::new(),
            })?,
            complement,
        })
    }

    /// Recomputes the guarded quotient and enclosure in the strict counterpart of the requested policy.
    pub(crate) fn replay(
        source: PointFormSource2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        let strict = policy.strict_counterpart();
        field::finish(|| {
            let value = crate::bezier_offset::selected_field_query(&source, &strict)?;
            Self::new(source, value, &strict)
        })
    }

    /// Borrow the point shared by the quotient and its unit complement.
    /// Replay can visit this dependency without copying the polynomials
    /// or forming the complementary numerator.
    pub(crate) fn source_point(&self) -> &crate::CurvePoint2 {
        &self.data.source.source
    }

    #[cfg(feature = "svg")]
    /// Identifies shared recipe storage and complement state while writing the native definition graph.
    pub(crate) fn replay_storage_key(&self) -> (bool, *const ()) {
        (self.complement, Arc::as_ptr(&self.data.source).cast())
    }

    /// Share the original field element or subtract it from one for a
    /// complement. Both paths observe a stopped scope, even on cache hits.
    pub(crate) fn value(&self) -> field::Result<Value> {
        field::decided(poll_work())?;
        let value = self.data.enclosure.value();
        field::decided(decided_after_work(if self.complement {
            value.field().constant(Real::one())?.subtract(value)?
        } else {
            value.clone()
        }))
    }

    /// Copy N/D or form (D−N)/D without cancelling any original pole.
    /// A refused grid or interrupted copy publishes neither polynomial.
    pub(crate) fn checked_query(&self) -> Classification<PointFormSource2> {
        classify_with_work(|| {
            if !self.complement {
                return self.data.source.checked_copy();
            }
            let denominator = decided!(copy_bivariate(&self.data.source.denominator));
            decided!(poll_work());
            let Ok(numerator) = denominator.difference(&self.data.source.numerator) else {
                return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
            };
            Classification::Decided(PointFormSource2::new(
                self.data.source.source.clone(),
                numerator,
                denominator,
            ))
        })
    }

    /// Evaluates an ascending-power polynomial at the selected value and asks its field for the sign.
    pub(crate) fn polynomial_sign(
        &self,
        coefficients: &[Real],
        policy: &CurveContext,
    ) -> CurveResult<Classification<hyperreal::RealSign>> {
        field::finish(|| {
            field::decided(field::polynomial(coefficients, &self.value()?)?.sign(policy)?)
        })
    }

    /// Joins both selected fields and signs their difference, propagating an unavailable join or undecided sign.
    pub(crate) fn compare(
        &self,
        other: &SelectedScalar2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Ordering>> {
        field::finish(|| {
            let [first, second] = field::joined(
                &self.value()?,
                &crate::bezier_offset::selected_field_scalar(other, policy)?,
                policy,
            )?;
            Ok(
                match field::decided(first.subtract(&second)?.sign(policy)?)? {
                    hyperreal::RealSign::Negative => Ordering::Less,
                    hyperreal::RealSign::Zero => Ordering::Equal,
                    hyperreal::RealSign::Positive => Ordering::Greater,
                },
            )
        })
    }

    /// Reflect `[a,b]` as `[1−b,1−a]` in the reversed chart. Reversing
    /// twice reuses the original interval without rebuilding expressions.
    fn bounds(&self) -> &RealInterval {
        let original = self.data.enclosure.interval();
        if self.complement {
            self.data.reflected.get_or_init(|| RealInterval {
                lower: Real::one() - &original.upper,
                upper: Real::one() - &original.lower,
            })
        } else {
            original
        }
    }

    /// Borrow the closed endpoints in the current chart orientation.
    pub(crate) fn isolating_bounds(&self) -> (&Real, &Real) {
        let bounds = self.bounds();
        (&bounds.lower, &bounds.upper)
    }

    /// Toggle the unit orientation without allocating a second owner.
    pub(crate) fn unit_complement(&self) -> Self {
        Self {
            complement: !self.complement,
            data: Arc::clone(&self.data),
        }
    }

    /// Refines the stored field enclosure for the requested steps, then restores the original orientation.
    pub(crate) fn refined(
        &self,
        steps: usize,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        field::finish(|| {
            let enclosure = field::decided(self.data.enclosure.refined(steps, policy)?)?;
            Self::with_enclosure(Arc::clone(&self.data.source), enclosure, self.complement)
        })
    }

    /// Maps N/D to (scale·N + offset·D)/D over the same source, preserving the original pole even at zero scale.
    pub(crate) fn affine_image_unbounded(
        &self,
        scale: &Real,
        offset: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        field::finish(|| {
            let image = field::polynomial(&[offset.clone(), scale.clone()], &self.value()?)?;
            let query = field::decided(self.checked_query())?;
            // An affine chart introduces no new pole: (s*N + o*D)/D.
            // Keep D even for a constant image, without squaring its guard.
            let numerator = bivariate_scale(query.numerator, scale)
                .sum(&bivariate_scale(
                    field::decided(copy_bivariate(&query.denominator))?,
                    offset,
                ))
                .map_err(refused_grid)?;
            let source = PointFormSource2::new(query.source, numerator, query.denominator);
            Self::new(source, image, policy)
        })
    }

    /// Applies a ratio of two linear polynomials in the selected value, checking the new divisor and retaining the original pole in the recipe.
    pub(crate) fn projective_image_unbounded(
        &self,
        numerator: &[Real; 2],
        denominator: &[Real; 2],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        field::finish(|| {
            let value = self.value()?;
            let image = field::decided(
                field::polynomial(numerator, &value)?
                    .divide(&field::polynomial(denominator, &value)?, policy)?,
            )?;
            let query = field::decided(self.checked_query())?;
            // Use the owned grids for the second linear form and borrow
            // the original guard, which also applies to a complement.
            let top = bivariate_scale(
                field::decided(copy_bivariate(&query.denominator))?,
                &numerator[0],
            )
            .sum(&bivariate_scale(
                field::decided(copy_bivariate(&query.numerator))?,
                &numerator[1],
            ))
            .map_err(refused_grid)?;
            let guard = &self.data.source.denominator;
            let top = top.product(guard).map_err(refused_grid)?;
            let bottom = bivariate_scale(query.denominator, &denominator[0])
                .sum(&bivariate_scale(query.numerator, &denominator[1]))
                .map_err(refused_grid)?;
            let source = PointFormSource2::new(
                query.source,
                top,
                bottom.product(guard).map_err(refused_grid)?,
            );
            Self::new(source, image, policy)
        })
    }

    /// Reuse coincident certified endpoints without refining the field value.
    /// Wider bounds decline this projection with `Unsupported`. A stopped
    /// scope blocks both outcomes before a consumer can try another proof.
    pub(crate) fn singleton_parameter(&self) -> Classification<crate::BezierParameter2> {
        classify_with_work(|| {
            let bounds = self.bounds();
            if bounds.lower == bounds.upper {
                Classification::Decided(crate::BezierParameter2::Exact(bounds.lower.clone()))
            } else {
                Classification::Uncertain(UncertaintyReason::Unsupported)
            }
        })
    }

    /// Evaluates a rational curve in this query's original joint point field.
    pub(crate) fn rational_point(
        &self,
        curve: &crate::RationalBezier2,
        policy: &CurveContext,
    ) -> crate::ExactCurveResult<crate::CurvePoint2> {
        let basis = curve.homogeneous_power_basis().map_err(|cause| {
            crate::ExactCurveError::invalid_unattributed(crate::CurveOperation2::Evaluation, cause)
        })?;
        self.rational_image(
            &basis.x_numerator,
            &basis.y_numerator,
            &basis.weight,
            policy,
        )
    }

    /// Differentiate the original chart before substituting the correlated
    /// query. Multiply order k by chart_scaleᵏ without cancelling the source
    /// denominator. A refused coefficient row or joint vector box blocks
    /// the whole list, including any already computed lower orders.
    pub(crate) fn rational_derivatives(
        &self,
        curve: &crate::RationalBezier2,
        max_order: usize,
        chart_scale: &Real,
        policy: &CurveContext,
    ) -> crate::ExactCurveResult<Vec<crate::CurveVector2>> {
        let basis = curve.homogeneous_power_basis().map_err(|cause| {
            crate::ExactCurveError::invalid_unattributed(crate::CurveOperation2::Evaluation, cause)
        })?;
        let mut factor = Real::one();
        let images = crate::bezier_algebraic_image::map_rational_derivatives_from_power_basis(
            crate::ExactCurveError::decided(
                crate::CurveOperation2::Evaluation,
                crate::storage::copy(&basis.x_numerator),
            )?,
            crate::ExactCurveError::decided(
                crate::CurveOperation2::Evaluation,
                crate::storage::copy(&basis.y_numerator),
            )?,
            crate::ExactCurveError::decided(
                crate::CurveOperation2::Evaluation,
                crate::storage::copy(&basis.weight),
            )?,
            max_order,
            |values| Ok(Classification::Decided(values)),
            |image| {
                factor = &factor * chart_scale;
                let scale = |coefficients: &[Real]| -> crate::ExactCurveResult<Vec<Real>> {
                    crate::ExactCurveError::decided(
                        crate::CurveOperation2::Evaluation,
                        crate::bezier_algebraic_image::map_coefficients(coefficients, |value| {
                            value * &factor
                        }),
                    )
                };
                self.rational_image(
                    &scale(&image.dx_numerator)?,
                    &scale(&image.dy_numerator)?,
                    &image.denominator,
                    policy,
                )
                .map(crate::CurveVector2::joint)
            },
        )?;
        crate::ExactCurveError::decided(crate::CurveOperation2::Evaluation, images)
    }

    /// Pulls both coordinate quotients back through the selected scalar and uses a common denominator carrying its original guard.
    fn rational_image(
        &self,
        x_numerator: &[Real],
        y_numerator: &[Real],
        denominator: &[Real],
        policy: &CurveContext,
    ) -> crate::ExactCurveResult<crate::CurvePoint2> {
        let query = crate::ExactCurveError::decided_for(
            crate::CurveOperation2::Evaluation,
            crate::CurveFamily2::RationalBezier,
            self.checked_query(),
        )?;
        let operation = crate::CurveOperation2::Evaluation;
        let family = crate::CurveFamily2::RationalBezier;
        let lift = |values: &[Real]| {
            crate::ExactCurveError::decided_for(
                operation,
                family,
                crate::storage::first_variable(values),
            )
        };
        let chart =
            crate::RationalMap2::new([query.numerator, lift(&[Real::zero()])?], query.denominator);
        let weight = lift(denominator)?;
        let pullback = |coefficients| {
            crate::ExactCurveError::decided_for(
                operation,
                family,
                chart.pullback(&lift(coefficients)?, &weight),
            )
        };
        let (x, xw) = pullback(x_numerator)?;
        let (y, yw) = pullback(y_numerator)?;
        let guarded = |a: &BivariatePolynomial, b: &BivariatePolynomial| {
            a.product(b)
                .and_then(|p| p.product(chart.denominator()))
                .map_err(|_| {
                    crate::ExactCurveError::blocked(
                        operation,
                        family,
                        UncertaintyReason::StorageUnavailable,
                    )
                })
        };
        query.source.rational_image_with_policy(
            &crate::RationalMap2::new([guarded(&x, &yw)?, guarded(&y, &xw)?], guarded(&xw, &yw)?),
            policy,
        )
    }
}

/// Refusing either owner must not publish a selected parameter. Reversal
/// shares the original interval and refinement keeps the recipe identity.
#[cfg(test)]
#[test]
fn selected_recipe_owners() {
    use crate::bezier_offset::{matching_rows, refuse_matching_row as deny};
    use crate::test_support::{bivariate, decided_ok, point, ratio};
    let source = crate::CurvePoint2::from(point(0, 1));
    let form = source
        .rational_form(bivariate(&[&[1]]), bivariate(&[&[4]]))
        .unwrap();
    let parameter = || form.parameter();
    // Earlier field arithmetic can request either layout. The final
    // owners each have a single strong count and different payloads.
    let point_owner =
        matching_rows::<(usize, PointFormSource2)>(1, || drop(parameter().unwrap())) - 1;
    let bounds_owner =
        matching_rows::<(usize, QueryEnclosure)>(1, || drop(parameter().unwrap())) - 1;
    for result in [
        deny::<(usize, PointFormSource2), _>(1, point_owner, parameter),
        deny::<(usize, QueryEnclosure), _>(1, bounds_owner, parameter),
    ] {
        assert!(
            matches!(result, Err(crate::ExactCurveError::Blocked(b)) if b.reason()==UncertaintyReason::StorageUnavailable && b.operation()==crate::CurveOperation2::Evaluation)
        );
    }
    let scalar = parameter().unwrap();
    let query = scalar.as_polynomial_query().unwrap();
    let reverse = query.unit_complement();
    assert!(Arc::ptr_eq(&query.data, &reverse.data));
    // The first enclosure of 1/4 is [0,1]. The reversed lower
    // bound advances to 1/2 before the next bisection hits 3/4.
    let unit = (&Real::zero(), &Real::one());
    assert_eq!(query.isolating_bounds(), unit);
    assert_eq!(reverse.isolating_bounds(), unit);
    assert!(std::ptr::eq(
        reverse.bounds(),
        query.unit_complement().bounds()
    ));
    assert!(std::ptr::eq(
        query.bounds(),
        reverse.unit_complement().bounds()
    ));
    let refine = || reverse.refined(1, &CurveContext::STRICT);
    let last = matching_rows::<(usize, QueryEnclosure)>(1, || drop(decided_ok(refine()))) - 1;
    assert!(matches!(
        deny::<(usize, QueryEnclosure), _>(1, last, refine).unwrap(),
        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
    ));
    let refined = decided_ok(refine());
    assert_eq!(reverse, refined);
    assert!(!Arc::ptr_eq(&reverse.data, &refined.data));
    assert_eq!(refined.isolating_bounds(), (&ratio(1, 2), &Real::one()));
    assert_eq!(reverse.isolating_bounds(), unit);
    let exact = decided_ok(refined.refined(1, &CurveContext::STRICT));
    let expected = ratio(3, 4);
    assert_eq!(exact.isolating_bounds(), (&expected, &expected));
    let quarter = ratio(1, 4);
    assert_eq!(
        exact.unit_complement().isolating_bounds(),
        (&quarter, &quarter)
    );
}

/// Neither a wide interval nor a cached singleton may hide stopped work.
/// Retry the two orientations without a refinement allowance and verify
/// their guards, field values and native projections independently.
#[cfg(test)]
#[test]
fn stopped_query_reuse() {
    use crate::test_support::{
        after_denial, bivariate, check_rational_dispatch, decided, decided_ok, point, ratio,
    };
    use crate::{BezierParameter2, CancellationToken, CurveParameter2, WorkBudget, WorkKind};
    let form = crate::CurvePoint2::from(point(0, 1))
        .rational_form(bivariate(&[&[1]]), bivariate(&[&[4]]))
        .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let scalar = form.parameter().unwrap();
        let original = scalar.as_polynomial_query().unwrap();
        for (wide, n, products) in [(original.clone(), 1, 0), (original.unit_complement(), 3, 1)] {
            let query = decided_ok(wide.refined(2, &policy));
            let value = ratio(i64::from(n), 4);
            let native = CurveParameter2::from(value.clone());
            let selected = CurveParameter2::from_polynomial_query(query.clone());
            let promote =
                |p: &CurveParameter2| p.promoted_bezier_parameter_complete(&policy).unwrap();
            let stopped = Classification::Uncertain(UncertaintyReason::BudgetExhausted);
            after_denial(|| {
                assert!(matches!(
                    query.value(),
                    Err(field::FieldError::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ));
                assert_eq!(query.checked_query().map(drop), stopped);
                assert_eq!(wide.singleton_parameter().map(drop), stopped);
                assert_eq!(promote(&selected).map(drop), stopped);
                assert_eq!(promote(&native).map(drop), stopped);
                assert_eq!(query.refined(0, &policy).unwrap().map(drop), stopped);
            });
            // A publication check alone would populate both reflected
            // intervals during the denied pass and shift work off retry.
            assert!(wide.data.reflected.get().is_none());
            assert!(query.data.reflected.get().is_none());
            let token = CancellationToken::new();
            let attempt = crate::evaluate_with_cancellable_budget(
                policy.predicate_policy(),
                WorkBudget::UNLIMITED,
                &token,
                || {
                    let result = crate::storage::interrupt_workspace_for::<Real, _>(
                        1,
                        usize::from(!query.complement),
                        Some(token.clone()),
                        || query.checked_query(),
                    );
                    assert_eq!(result.map(drop), stopped);
                },
            );
            assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
            assert_eq!(
                wide.singleton_parameter(),
                Classification::Uncertain(UncertaintyReason::Unsupported)
            );
            assert_eq!(query.isolating_bounds(), (&value, &value));
            let retry = hypersolve::work_budget::with_budget(WorkBudget::ZERO, || {
                check_rational_dispatch((0, products), || {
                    (
                        query.value().unwrap(),
                        decided(query.checked_query()),
                        decided(promote(&selected)),
                        decided_ok(query.refined(0, &policy)),
                    )
                })
            });
            let (field_value, recipe, exact, refined) = retry.result.unwrap();
            assert_eq!(retry.usage.refinements, 0);
            assert_eq!(exact, BezierParameter2::Exact(value.clone()));
            assert_eq!(exact, decided(promote(&native)));
            assert_eq!(recipe.numerator, bivariate(&[&[n]]));
            assert_eq!(recipe.denominator, *form.denominator());
            assert_eq!(refined.isolating_bounds(), (&value, &value));
            let expected = field_value.field().constant(value).unwrap();
            assert_eq!(
                decided_ok(field_value.subtract(&expected).unwrap().sign(&policy)),
                hyperreal::RealSign::Zero
            );
        }
    }
}

/// A constant query selecting 1/4 still owns its original denominator.
/// For (2t²,4t²) and chart scale two the first two derivatives are
/// (2,4) and (16,32). Preserve both orders on retry.
#[cfg(test)]
#[test]
fn tangent_storage_selected_query() {
    use crate::test_support::{assert_same_point, assert_storage_blocker, bivariate, point};
    let parameter = crate::CurvePoint2::from(point(0, 1))
        .rational_form(bivariate(&[&[1]]), bivariate(&[&[4]]))
        .unwrap()
        .parameter()
        .unwrap();
    let query = parameter.as_polynomial_query().unwrap();
    let source = crate::RationalBezier2::try_new(
        vec![point(0, 0), point(0, 0), point(2, 4)],
        vec![r!(1); 3],
    )
    .unwrap();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let derivatives = || query.rational_derivatives(&source, 2, &r!(2), &policy);
        assert_storage_blocker(
            crate::storage::refuse_box_for::<crate::CurvePoint2, _>(derivatives),
            crate::CurveOperation2::Evaluation,
        );
        let vectors = derivatives().unwrap();
        assert_eq!(vectors.len(), 2);
        for (vector, expected) in vectors.iter().zip([point(2, 4), point(16, 32)]) {
            assert_same_point(
                &vector.coordinate_image().unwrap(),
                &expected.into(),
                &policy,
            );
        }
    }
}
