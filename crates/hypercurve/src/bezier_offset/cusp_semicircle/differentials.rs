//! Differentials use the original circle chart and the selected point's field.

use super::*;
use crate::bezier_algebraic_image::map_rational_derivatives_from_power_basis;
use crate::storage::{copy_bivariate, first_variable};
use crate::{CurveFamily2, CurveOperation2, CurveVector2, ExactCurveError, ExactCurveResult};
use hypersolve::bivariate_arithmetic::bivariate_scale;

/// Attributes an invalid frame or angular definition to circle evaluation.
fn invalid(cause: CurveError) -> ExactCurveError {
    ExactCurveError::invalid(
        CurveOperation2::Evaluation,
        CurveFamily2::CircularArc,
        cause,
    )
}

/// Carries the blocking predicate through the public circular-arc diagnostic.
fn decided<T>(value: Classification<T>) -> ExactCurveResult<T> {
    ExactCurveError::decided_for(
        CurveOperation2::Evaluation,
        CurveFamily2::CircularArc,
        value,
    )
}

/// Reports a missing represented normal or angular point definition.
fn unsupported() -> ExactCurveError {
    ExactCurveError::blocked(
        CurveOperation2::Evaluation,
        CurveFamily2::CircularArc,
        UncertaintyReason::Unsupported,
    )
}

impl BezierAlgebraicCuspSemicircleFragment2 {
    /// Evaluates orders one through `max_order` in the original rational half-circle chart.
    /// The caller checks the fragment range. The frame must supply a represented unit
    /// normal and the cut must be a scalar chart value or admit a guarded joint-field
    /// inverse. Differentiation holds the center fixed. Its inherited qualification
    /// remains attached to every vector, including after center cancellation.
    /// A scalar cut enters the guarded map as the point `(value, 0)`.
    /// Refusal of its coordinate storage or of a control, angular or
    /// derivative grid blocks the entire sequence. Scalar payloads can
    /// still allocate separately.
    pub(crate) fn derivatives_at_parameter(
        &self,
        parameter: &CurveParameter2,
        max_order: usize,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<CurveVector2>> {
        self.validate_policy(policy).map_err(invalid)?;
        let local = parameter
            .as_algebraic_cusp()
            .filter(|_| !parameter.is_algebraic_cusp_complement())
            .ok_or_else(|| invalid(CurveError::InvalidCurveParameter))?;
        local.validate_policy(policy).map_err(invalid)?;
        let circle = self.semicircle();
        let (nx, ny) = circle
            .represented_frame_unit_normal()
            .map_err(invalid)?
            .ok_or_else(unsupported)?;
        // The center is constant in this chart, even if its coordinates and
        // the evaluation parameter depend on the same selected field.
        let rx = circle.radial_distance() * &nx;
        let ry = circle.radial_distance() * &ny;
        let mut controls = decided(crate::storage::workspace(3))?;
        controls.extend([
            crate::HomogeneousControl2::new(rx.clone(), ry.clone(), Real::one()),
            crate::HomogeneousControl2::new(
                -&ry * circle.turn_sign(),
                &rx * circle.turn_sign(),
                Real::zero(),
            ),
            crate::HomogeneousControl2::new(-rx, -ry, Real::one()),
        ]);
        let source = decided(
            RationalBezier2::from_homogeneous_controls_with_policy(controls, policy)
                .map_err(invalid)?,
        )?;
        let angular = match local {
            BezierAlgebraicCuspSemicircleParameter2::Exact(value) => PointFormSource2::new(
                crate::policy::curve_result_with_work(|| {
                    Point2::try_new(value.clone(), Real::zero())
                })
                .map_err(invalid)?
                .into(),
                decided(crate::storage::coordinate_grid(Axis2::X))?,
                decided(first_variable(&[Real::one()]))?,
            ),
            _ => circle.angular_point_form(local, (&nx, &ny), policy)?,
        };
        // All derivative orders share this guarded value substitution. Keep
        // it as a point map instead of expanding its denominator into every
        // derivative polynomial; the original field and map guards survive
        // both interval evaluation and native replay.
        let angular_point = angular
            .source
            .rational_image(&crate::RationalMap2::new(
                [angular.numerator, BivariatePolynomial::new(Vec::new())],
                angular.denominator,
            ))
            .map_err(|error| error.with_operation(CurveOperation2::Evaluation))?;
        let retained_policy = policy.retained_object_policy_with_dependencies(
            [Some(self.data.policy), local.evidence_policy()]
                .into_iter()
                .flatten(),
        );
        let identity = Similarity2::try_from_real_affine(
            Real::one(),
            Real::zero(),
            Real::zero(),
            Real::one(),
            Real::zero(),
            Real::zero(),
        )
        .map_err(invalid)?;
        let chart = source.homogeneous_power_basis().map_err(invalid)?;
        decided(map_rational_derivatives_from_power_basis(
            decided(crate::storage::copy(&chart.x_numerator))?,
            decided(crate::storage::copy(&chart.y_numerator))?,
            decided(crate::storage::copy(&chart.weight))?,
            max_order,
            |values| Ok(Classification::Decided(values)),
            |derivative| {
                let point = angular_point
                    .rational_image(&crate::RationalMap2::new(
                        [
                            decided(first_variable(&derivative.dx_numerator))?,
                            decided(first_variable(&derivative.dy_numerator))?,
                        ],
                        decided(first_variable(&derivative.denominator))?,
                    ))
                    .map_err(|error| error.with_operation(CurveOperation2::Evaluation))?;
                // A constant center can cancel from a derivative without
                // upgrading the certainty of the frame that selected it.
                Ok(Classification::Decided(CurveVector2::joint(
                    BezierSimilarityPoint2::from_retained_policy(
                        point,
                        identity.clone(),
                        &retained_policy,
                    )
                    .map_err(invalid)?
                    .into(),
                )))
            },
        )?)
    }
}

impl BezierAlgebraicCuspSemicircle2 {
    /// Recovers a mapped cut's scalar chart coordinate in its original point field.
    /// For signed radial projections n and b, use b/(r+n+b), switching to
    /// (r−n)/(r−n+b) at the opposite diameter endpoint. Both original radial
    /// denominator guards and the selected inverse denominator must be proved.
    fn angular_point_form(
        &self,
        parameter: &BezierAlgebraicCuspSemicircleParameter2,
        (nx, ny): (&Real, &Real),
        policy: &CurveContext,
    ) -> ExactCurveResult<PointFormSource2> {
        let strict = policy.strict_counterpart();
        let computed;
        let radial = if let BezierAlgebraicCuspSemicircleParameter2::Mapped(data) = parameter
            && let BezierAlgebraicCuspSemicircleMappedParameterData2::IncidentPoint {
                semicircle,
                radial,
                ..
            } = data.as_ref()
            && semicircle == self
        {
            // Incidence already retained this common field; do not repeat
            // coordinate alignment or rebuild independently selected roots.
            radial.as_ref()
        } else {
            let point = decided(
                parameter
                    .coincident_point_evidence(self, policy)
                    .map_err(invalid)?,
            )?
            .ok_or_else(unsupported)?;
            let center = decided(self.center_point_evidence(policy).map_err(invalid)?)?;
            computed =
                decided(common_point_displacement(&point, &center, &strict).map_err(invalid)?)?;
            &computed
        };
        for form in radial {
            decided(
                point_rational_denominator_sign(&form.source, &form.denominator, &strict)
                    .map_err(invalid)?,
            )?;
        }
        let normal = decided(point_form_linear_combination(radial, nx, ny))?;
        let tangent = decided(point_form_linear_combination(
            radial,
            &(-self.turn_sign() * ny),
            &(self.turn_sign() * nx),
        ))?;
        // These linear projections share the same radial coordinate denominator.
        debug_assert_eq!(normal.denominator, tangent.denominator);
        let radius = bivariate_scale(
            decided(copy_bivariate(&normal.denominator))?,
            self.radial_distance(),
        );
        // u=b/(r+n+b). The second inverse covers the diameter endpoint u=1,
        // where the first has 0/0. Incidence and branch ownership were retained
        // by the parameter; every original radial guard is checked above.
        let mut numerator = decided(copy_bivariate(&tangent.numerator))?;
        let mut denominator = decided(coefficient_storage(
            radius
                .sum(&normal.numerator)
                .and_then(|sum| sum.sum(&numerator)),
        ))?;
        if decided(
            point_rational_form_sign(&normal.source, &denominator, &normal.denominator, &strict)
                .map_err(invalid)?,
        )? == RealSign::Zero
        {
            numerator = decided(coefficient_storage(radius.difference(&normal.numerator)))?;
            denominator = decided(coefficient_storage(numerator.sum(&tangent.numerator)))?;
        }
        decided(
            point_rational_denominator_sign(&normal.source, &denominator, &strict)
                .map_err(invalid)?,
        )?;
        Ok(PointFormSource2::new(normal.source, numerator, denominator))
    }
}
