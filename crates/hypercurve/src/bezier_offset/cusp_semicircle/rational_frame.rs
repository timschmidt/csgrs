//! Rational center and unit normal over one selected algebraic root.
//! Keep a shared denominator through displacement, similarity and point
//! evaluation. The caller owns its nonzero proof. Checked reservations
//! cover rows and shared frame records. Exact scalars may allocate separately.

use super::*;
use crate::bezier_power::{polynomial_difference, polynomial_sum, scaled_copy};
use crate::storage::{self, copy, require_slots};
use hypersolve::bivariate_arithmetic::polynomial_add_scaled;

impl BezierParallelAlgebraicCuspFrame2 {
    /// Return the offset of the stored parallel, or zero for a direct center.
    #[inline]
    pub(in crate::bezier_offset) fn center_parallel_distance(&self) -> Real {
        self.data
            .parallel
            .as_ref()
            .map_or_else(Real::zero, |parallel| parallel.distance().clone())
    }

    /// Recovers an exact cardinal frame certificate from the retained
    /// polynomial normal when construction did not cache one. Only STRICT
    /// zero proofs are accepted because this certificate is reusable.
    /// An inconclusive coordinate can decline a candidate. A refused
    /// row or proof terminates the search.
    pub(in crate::bezier_offset) fn certified_cardinal_normal(
        &self,
    ) -> CurveResult<Option<(i8, i8)>> {
        if let Some(normal) = self.data.cardinal_normal {
            return Ok(Some(normal));
        }
        let parameter = BezierParameter2::Algebraic(self.data.parameter.clone());
        for candidate @ (x, y) in [(1_i8, 0_i8), (-1, 0), (0, 1), (0, -1)] {
            let residual_x = polynomial_difference(
                &self.data.normal_x_numerator,
                &scaled_copy(&self.data.denominator, &Real::from(x))?,
            )?;
            let residual_y = polynomial_difference(
                &self.data.normal_y_numerator,
                &scaled_copy(&self.data.denominator, &Real::from(y))?,
            )?;
            let is_zero = |row: &[Real]| -> CurveResult<bool> {
                let sign =
                    signed_coefficients_at_parameter(row, &parameter, &CurveContext::STRICT)?;
                Ok(require_slots(crate::policy::optional_predicate(sign))? == Some(RealSign::Zero))
            };
            if is_zero(&residual_x)? && is_zero(&residual_y)? {
                return Ok(Some(candidate));
            }
        }
        Ok(None)
    }

    /// Carry the selected root into the new frame. Scale the source
    /// and weight together and reverse the left normal under reflection.
    /// Keep a cardinal shortcut only for a proved axis direction. Propagate
    /// errors from normalizing the unit vector or transforming the parallel.
    /// A refused coordinate, copied expression or shared owner leaves
    /// the original frame and its root selection intact.
    pub(in crate::bezier_offset) fn transform_similarity(
        &self,
        transform: &Similarity2,
    ) -> CurveResult<Self> {
        debug_assert!(self.data.direct_center.is_none() || self.data.parallel.is_none());
        let zero = Real::zero();
        let source_length = self
            .data
            .source_x_numerator
            .len()
            .max(self.data.source_y_numerator.len())
            .max(self.data.denominator.len());
        let mut source_x_numerator = require_slots(storage::workspace(source_length))?;
        let mut source_y_numerator = require_slots(storage::workspace(source_length))?;
        for index in 0..source_length {
            let (x, y) = transform.transform_homogeneous_coordinates(
                self.data.source_x_numerator.get(index).unwrap_or(&zero),
                self.data.source_y_numerator.get(index).unwrap_or(&zero),
                self.data.denominator.get(index).unwrap_or(&zero),
            );
            source_x_numerator.push(x * transform.scale());
            source_y_numerator.push(y * transform.scale());
        }

        let normal_length = self
            .data
            .normal_x_numerator
            .len()
            .max(self.data.normal_y_numerator.len());
        let orientation = Real::from(if transform.reverses_orientation() {
            -1_i8
        } else {
            1_i8
        });
        let mut normal_x_numerator = require_slots(storage::workspace(normal_length))?;
        let mut normal_y_numerator = require_slots(storage::workspace(normal_length))?;
        for index in 0..normal_length {
            let (x, y) = transform.transform_vector_coordinates(
                self.data.normal_x_numerator.get(index).unwrap_or(&zero),
                self.data.normal_y_numerator.get(index).unwrap_or(&zero),
            );
            normal_x_numerator.push(&orientation * x);
            normal_y_numerator.push(&orientation * y);
        }

        let cardinal_normal = self.data.cardinal_normal.and_then(|(x, y)| {
            let (x, y) = transform.transform_vector_coordinates(&Real::from(x), &Real::from(y));
            let x = &orientation * x;
            let y = &orientation * y;
            match (
                real_sign(&x, &CurveContext::STRICT),
                real_sign(&y, &CurveContext::STRICT),
            ) {
                (Some(RealSign::Positive), Some(RealSign::Zero)) => Some((1, 0)),
                (Some(RealSign::Negative), Some(RealSign::Zero)) => Some((-1, 0)),
                (Some(RealSign::Zero), Some(RealSign::Positive)) => Some((0, 1)),
                (Some(RealSign::Zero), Some(RealSign::Negative)) => Some((0, -1)),
                _ => None,
            }
        });
        let represented_unit_normal = self
            .data
            .represented_unit_normal
            .as_ref()
            .map(|normal| {
                let (x, y) = transform.transform_vector_coordinates(&normal.0, &normal.1);
                storage::share((
                    (&orientation * x / transform.scale())?,
                    (&orientation * y / transform.scale())?,
                ))
            })
            .transpose()?;
        let source_x_numerator = polynomial_trim_structural_zeros(source_x_numerator);
        let source_y_numerator = polynomial_trim_structural_zeros(source_y_numerator);
        let normal_x_numerator = polynomial_trim_structural_zeros(normal_x_numerator);
        let normal_y_numerator = polynomial_trim_structural_zeros(normal_y_numerator);
        let denominator = scaled_copy(&self.data.denominator, transform.scale())?;
        let direct_center = self
            .data
            .direct_center
            .as_ref()
            .map(|center| {
                RationalBezierAlgebraicPointImage2::from_retained_expression(
                    self.data.parameter.clone(),
                    hypersolve::copy_represented_root(center.parameter())?,
                    require_slots(copy(&source_x_numerator))?,
                    require_slots(copy(&source_y_numerator))?,
                    require_slots(copy(&denominator))?,
                    "retained an exact transformed algebraic circle center",
                )
            })
            .transpose()?;
        Ok(Self {
            data: crate::storage::share(BezierParallelAlgebraicCuspFrameData2 {
                parallel: self
                    .data
                    .parallel
                    .as_ref()
                    .map(|parallel| parallel.transform_similarity(transform))
                    .transpose()?,
                cardinal_normal,
                represented_unit_normal,
                direct_center,
                parameter: self.data.parameter.clone(),
                source_x_numerator,
                source_y_numerator,
                normal_x_numerator,
                normal_y_numerator,
                denominator,
            })?,
        })
    }

    /// Displace the source by the signed distance along its unit normal.
    /// Both numerators use the frame denominator and root. A refused
    /// scaled row or sum withholds the coordinate pair.
    pub(in crate::bezier_offset) fn point_numerators_at_parallel_distance(
        &self,
        distance: &Real,
    ) -> CurveResult<(Vec<Real>, Vec<Real>)> {
        Ok((
            polynomial_add_scaled(
                &self.data.source_x_numerator,
                &self.data.normal_x_numerator,
                distance,
            )?,
            polynomial_add_scaled(
                &self.data.source_y_numerator,
                &self.data.normal_y_numerator,
                distance,
            )?,
        ))
    }

    /// Recovers a represented constant unit normal when both homogeneous
    /// normal numerators are structurally proportional to the frame
    /// denominator. This covers exact similarities of direct cardinal frames
    /// without requiring a separately stored unit vector. A missing pivot
    /// or inconclusive structural identity declines the shortcut.
    pub(in crate::bezier_offset) fn represented_unit_normal(
        &self,
    ) -> CurveResult<Option<(Real, Real)>> {
        let denominator = &self.data.denominator;
        let Some(pivot) = denominator
            .iter()
            .position(|coefficient| coefficient.zero_status() == ZeroKnowledge::NonZero)
        else {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "selected-circle-represented-normal",
                "no-pivot",
            );
            return Ok(None);
        };
        let zero = Real::zero();
        let proportional_scale = |numerator: &[Real]| -> CurveResult<Option<Real>> {
            let pivot_numerator = numerator.get(pivot).unwrap_or(&zero);
            let scale = (pivot_numerator / &denominator[pivot])?;
            let count = numerator.len().max(denominator.len());
            for index in 0..count {
                let numerator_coefficient = numerator.get(index).unwrap_or(&zero);
                let denominator_coefficient = denominator.get(index).unwrap_or(&zero);
                if Real::diff_of_products(
                    numerator_coefficient,
                    &denominator[pivot],
                    pivot_numerator,
                    denominator_coefficient,
                )
                .zero_status()
                    != ZeroKnowledge::Zero
                {
                    return Ok(None);
                }
            }
            Ok(Some(scale))
        };
        let (Some(x), Some(y)) = (
            proportional_scale(&self.data.normal_x_numerator)?,
            proportional_scale(&self.data.normal_y_numerator)?,
        ) else {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "selected-circle-represented-normal",
                "not-proportional",
            );
            return Ok(None);
        };
        if (Real::dot2_refs([&x, &y], [&x, &y]) - Real::one()).zero_status() != ZeroKnowledge::Zero
        {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "selected-circle-represented-normal",
                "unit-unresolved",
            );
            return Ok(None);
        }
        Ok(Some((x, y)))
    }

    /// Signs the retained unit normal dotted with a represented vector in the
    /// frame's single algebraic field.  Evaluating the homogeneous numerator
    /// and denominator separately preserves cancellations that are lost when
    /// the center and a displaced endpoint are reconstructed independently.
    /// A refused numerator row cannot certify a zero dot product.
    pub(in crate::bezier_offset) fn normal_dot_vector_sign(
        &self,
        vector: &(Real, Real),
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        if let Some(normal) = &self.data.represented_unit_normal {
            let negative_normal_x = -normal.0.clone();
            let dot = Real::diff_of_products(&normal.1, &vector.1, &negative_normal_x, &vector.0);
            return Ok(real_sign(&dot, policy)
                .map(Classification::Decided)
                .unwrap_or(Classification::Uncertain(UncertaintyReason::RealSign)));
        }
        let parameter = BezierParameter2::Algebraic(self.data.parameter.clone());
        let numerator = polynomial_sum(
            &scaled_copy(&self.data.normal_x_numerator, &vector.0)?,
            &scaled_copy(&self.data.normal_y_numerator, &vector.1)?,
        )?;
        let numerator = match signed_coefficients_at_parameter(&numerator, &parameter, policy)? {
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Decided(RealSign::Zero));
            }
            Classification::Decided(sign @ (RealSign::Positive | RealSign::Negative)) => sign,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let denominator =
            match signed_coefficients_at_parameter(&self.data.denominator, &parameter, policy)? {
                Classification::Decided(sign @ (RealSign::Positive | RealSign::Negative)) => sign,
                Classification::Decided(RealSign::Zero) => {
                    return Err(CurveError::Topology(
                        "a selected-circle frame retained a zero homogeneous denominator".into(),
                    ));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
        Ok(Classification::Decided(product_sign(
            numerator,
            denominator,
        )))
    }

    /// Form a point in the selected field from the source and unit normal
    /// `N`. Add the weighted sum of `N` and its counterclockwise quarter
    /// turn divided by the caller's certified nonzero source scale.
    /// A vanishing denominator contradicts that proof. If compact image
    /// construction declines for geometric reasons, retain the homogeneous
    /// expression. Denied work or storage must stop before this fallback,
    /// even when the selected point already has a nonzero denominator.
    pub(in crate::bezier_offset) fn point_image_from_frame_scales(
        &self,
        source_scale: &Real,
        normal_scale: &Real,
        tangent_scale: &Real,
        policy: &CurveContext,
    ) -> CurveResult<RationalBezierAlgebraicPointImage2> {
        crate::policy::check_curve_work()?;
        let x_numerator = polynomial_difference(
            &polynomial_sum(
                &scaled_copy(&self.data.source_x_numerator, source_scale)?,
                &scaled_copy(&self.data.normal_x_numerator, normal_scale)?,
            )?,
            &scaled_copy(&self.data.normal_y_numerator, tangent_scale)?,
        )?;
        let y_numerator = polynomial_sum(
            &polynomial_sum(
                &scaled_copy(&self.data.source_y_numerator, source_scale)?,
                &scaled_copy(&self.data.normal_y_numerator, normal_scale)?,
            )?,
            &scaled_copy(&self.data.normal_x_numerator, tangent_scale)?,
        )?;
        let denominator = scaled_copy(&self.data.denominator, source_scale)?;
        let image = rational_point_image_from_power_basis(
            &self.data.parameter,
            require_slots(copy(&x_numerator))?,
            require_slots(copy(&y_numerator))?,
            require_slots(copy(&denominator))?,
            policy,
        )?;
        Ok(match crate::policy::classification_after_work(image) {
            Classification::Decided(image) => image,
            Classification::Uncertain(UncertaintyReason::Boundary) => {
                return Err(CurveError::Topology(
                    "a certified selected-circle frame point acquired a zero denominator".into(),
                ));
            }
            Classification::Uncertain(reason) if reason.is_resource_failure() => {
                return Err(storage::proof_error(reason));
            }
            Classification::Uncertain(_) => {
                // The selected frame and nonzero source scale already certify this affine denominator.
                RationalBezierAlgebraicPointImage2::from_retained_expression(
                    self.data.parameter.clone(),
                    crate::bezier_algebraic_image::parameter_representation(
                        &self.data.parameter,
                        &policy.strict_counterpart(),
                    )?,
                    x_numerator,
                    y_numerator,
                    denominator,
                    "retained a certified algebraic cusp-frame point expression",
                )?
            }
        })
    }

    /// Combine the normal and its counterclockwise quarter turn over the
    /// supplied denominator scale. Preserve derivative magnitude and pass
    /// through any failure or uncertainty from strict image construction.
    pub(in crate::bezier_offset) fn tangent_image_from_frame_scales(
        &self,
        normal_scale: &Real,
        tangent_scale: &Real,
        denominator_scale: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RationalBezierAlgebraicTangentImage2>> {
        let dx_numerator = polynomial_difference(
            &scaled_copy(&self.data.normal_x_numerator, normal_scale)?,
            &scaled_copy(&self.data.normal_y_numerator, tangent_scale)?,
        )?;
        let dy_numerator = polynomial_sum(
            &scaled_copy(&self.data.normal_y_numerator, normal_scale)?,
            &scaled_copy(&self.data.normal_x_numerator, tangent_scale)?,
        )?;
        rational_tangent_image_from_power_basis(
            &self.data.parameter,
            dx_numerator,
            dy_numerator,
            scaled_copy(&self.data.denominator, denominator_scale)?,
            policy,
        )
    }

    /// Specialize the frame point to a pure signed normal displacement.
    /// The center and both diameter endpoints can reuse the same root
    /// even when only a retained expression is available.
    pub(crate) fn point_image_at_parallel_distance(
        &self,
        distance: &Real,
        policy: &CurveContext,
    ) -> CurveResult<RationalBezierAlgebraicPointImage2> {
        self.point_image_from_frame_scales(&Real::one(), distance, &Real::zero(), policy)
    }
}
