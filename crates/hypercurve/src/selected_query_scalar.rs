//! A scalar query retains its correlated point and checked field enclosure.

use crate::bezier_offset::PointFormSource2;
use crate::selected_field::{self as field, Enclosure, Value};
use crate::selected_scalar::SelectedScalar2;
use crate::storage::copy_bivariate;
use crate::{Classification, CurveContext, CurveResult, Real, UncertaintyReason};
use hypersolve::bivariate_arithmetic::{bivariate_scale, bivariate_subtract};
use hypersolve::{BivariatePolynomial, RealInterval};
use std::{cmp::Ordering, sync::Arc};

/// A rational value in the selected field of one correlated source point.
/// Replaying the retained recipe requires no prior promotion to a standalone Bézier parameter.
#[derive(Clone)]
pub(crate) struct SelectedQueryScalar2 {
    /// Shared source and guarded quotient before any unit complement.
    source: Arc<PointFormSource2>,
    /// Field element and certified enclosure of the original quotient.
    enclosure: Enclosure,
    /// Selects one minus the original quotient when the parameter chart is reversed.
    complement: bool,
    /// Closed bounds in the current chart, with endpoints reversed and subtracted from one for a complement.
    bounds: RealInterval,
}

impl std::fmt::Debug for SelectedQueryScalar2 {
    /// Shows the current interval and chart orientation without traversing the source graph.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SelectedQueryScalar2")
            .field("bounds", &self.bounds)
            .field("complement", &self.complement)
            .finish_non_exhaustive()
    }
}

impl PartialEq for SelectedQueryScalar2 {
    /// Recognizes the same stored recipe in the same orientation. Independent recipes require field comparison.
    fn eq(&self, other: &Self) -> bool {
        self.complement == other.complement && Arc::ptr_eq(&self.source, &other.source)
    }
}

/// Stop field-image construction if any row of the retained recipe was refused.
fn refused_grid(_: std::collections::TryReserveError) -> field::FieldError<crate::CurveError> {
    field::FieldError::Uncertain(UncertaintyReason::StorageUnavailable)
}

impl SelectedQueryScalar2 {
    /// Retains a recipe alongside its caller-supplied field value after obtaining an enclosure under the given policy.
    pub(crate) fn new(
        source: PointFormSource2,
        value: Value,
        policy: &CurveContext,
    ) -> field::Result<Self> {
        let enclosure = field::decided(value.enclosed(policy)?)?;
        Ok(Self {
            source: Arc::new(source),
            bounds: enclosure.interval().clone(),
            enclosure,
            complement: false,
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
        &self.source.source
    }

    #[cfg(feature = "svg")]
    /// Identifies shared recipe storage and complement state while writing the native definition graph.
    pub(crate) fn replay_storage_key(&self) -> (bool, *const ()) {
        (self.complement, Arc::as_ptr(&self.source).cast())
    }

    /// Returns the selected field element in the current chart, subtracting it from one for a complement.
    pub(crate) fn value(&self) -> field::Result<Value> {
        let value = self.enclosure.value();
        Ok(if self.complement {
            value.field().constant(Real::one())?.subtract(value)?
        } else {
            value.clone()
        })
    }

    /// Expresses the current value on its original source. A complement replaces N by D−N and preserves D.
    pub(crate) fn query(&self) -> PointFormSource2 {
        let mut query = self.source.as_ref().clone();
        if self.complement {
            query.numerator = bivariate_subtract(&query.denominator, &query.numerator);
        }
        query
    }

    /// Retain this chart for a fallible consumer. A complement needs a
    /// new numerator but never a copy of the numerator it replaces.
    pub(crate) fn checked_query(&self) -> Classification<PointFormSource2> {
        if !self.complement {
            return self.source.checked_copy();
        }
        let denominator = decided!(copy_bivariate(&self.source.denominator));
        let Ok(numerator) = denominator.difference(&self.source.numerator) else {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        };
        Classification::Decided(PointFormSource2::new(
            self.source.source.clone(),
            numerator,
            denominator,
        ))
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

    /// Borrows the current enclosure endpoints, including the effect of a chart reversal.
    pub(crate) fn isolating_bounds(&self) -> (&Real, &Real) {
        (&self.bounds.lower, &self.bounds.upper)
    }

    /// Shares the same recipe and enclosure and transports `[a,b]` to `[1−b,1−a]`.
    pub(crate) fn unit_complement(&self) -> Self {
        Self {
            complement: !self.complement,
            bounds: RealInterval {
                lower: Real::one() - &self.bounds.upper,
                upper: Real::one() - &self.bounds.lower,
            },
            ..self.clone()
        }
    }

    /// Refines the stored field enclosure for the requested steps, then restores the original orientation.
    pub(crate) fn refined(
        &self,
        steps: usize,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        field::finish(|| {
            let enclosure = field::decided(self.enclosure.refined(steps, policy)?)?;
            let bounds = enclosure.interval().clone();
            let value = Self {
                source: Arc::clone(&self.source),
                enclosure,
                bounds,
                complement: false,
            };
            Ok(if self.complement {
                value.unit_complement()
            } else {
                value
            })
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
            let guard = &self.source.denominator;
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

    /// Returns an exact Bézier scalar for a singleton enclosure. Wider bounds yield an unsupported classification.
    pub(crate) fn promoted_bezier_parameter_complete(
        &self,
        _policy: &CurveContext,
    ) -> CurveResult<Classification<crate::BezierParameter2>> {
        Ok(if self.bounds.lower == self.bounds.upper {
            Classification::Decided(crate::BezierParameter2::Exact(self.bounds.lower.clone()))
        } else {
            Classification::Uncertain(UncertaintyReason::Unsupported)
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

    /// Shares the original rational-jet recurrence; only the final values are
    /// pulled into the correlated query field. The source polynomials being
    /// differentiated are never reduced by a relation at the selected point.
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
                    let mut scaled = crate::ExactCurveError::decided(
                        crate::CurveOperation2::Evaluation,
                        crate::storage::workspace(coefficients.len()),
                    )?;
                    scaled.extend(coefficients.iter().map(|value| value * &factor));
                    Ok(scaled)
                };
                self.rational_image(
                    &scale(&image.dx_numerator)?,
                    &scale(&image.dy_numerator)?,
                    &image.denominator,
                    policy,
                )
                .map(crate::CurveVector2::joint)
                .map(Classification::Decided)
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
