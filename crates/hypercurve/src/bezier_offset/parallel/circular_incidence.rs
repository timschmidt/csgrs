//! Exact rational charts and isolated circle contacts for retained circular parallels.

use super::*;

impl BezierParallel2 {
    /// Materializes an exactly recognized rational-circle parallel without
    /// reconstructing its homogeneous speed polynomial.
    ///
    /// The shared circular-conic recognizer supplies the exact supporting-circle
    /// and traversal certificate used by rational intersection and decomposition.
    /// Scaling the original homogeneous controls about that center preserves
    /// its parameter exactly, including negative-radius continuation.
    pub(crate) fn exact_circular_parallel_component(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<RationalBezier2>>> {
        let Some(source) = self.rational_source() else {
            return Ok(Classification::Decided(None));
        };
        let arc = crate::arc_bezier::rational_bezier_circular_arc(source, policy)?;
        let Some(arc) = decided!(crate::policy::classification_after_work(arc), Ok) else {
            return Ok(Classification::Decided(None));
        };
        let radius_scale = arc.left_offset_radius_scale(self.distance())?;
        if radius_scale == Real::one() {
            return Ok(Classification::Decided(Some(source.clone())));
        }
        let translation_x = arc.center().x() * (Real::one() - &radius_scale);
        let translation_y = arc.center().y() * (Real::one() - &radius_scale);
        let curve = source.transformed_affine([
            &radius_scale,
            &Real::zero(),
            &Real::zero(),
            &radius_scale,
            &translation_x,
            &translation_y,
        ]);
        let scale_sign =
            crate::classify::classified_real_sign(&radius_scale, &CurveContext::STRICT);
        let curve = if matches!(
            decided!(
                crate::policy::optional_specialization(scale_sign.map(Some)),
                Ok
            ),
            Some(RealSign::Positive | RealSign::Negative)
        ) {
            let radius_squared = arc.radius_squared_ref() * &radius_scale * &radius_scale;
            let two = Real::from(2_i8);
            curve.with_implicit_quadratic_conic(
                Arc::new([
                    Real::one(),
                    Real::zero(),
                    Real::one(),
                    -(&two * arc.center().x()),
                    -(&two * arc.center().y()),
                    arc.center().x() * arc.center().x() + arc.center().y() * arc.center().y()
                        - &radius_squared,
                ]),
                Some(
                    crate::arc_bezier::circular_conic_provenance(&arc)
                        .1
                        .concentric_image(&radius_scale),
                ),
            )
        } else {
            curve
        };
        Ok(Classification::Decided(Some(curve)))
    }

    /// Recover a concentric rational chart and its directed arc under strict
    /// predicates. The requested range must lie in the unit chart and the
    /// source must reduce to quadratic homogeneous controls. The returned
    /// component keeps its original parameter and full chart for later clipping.
    /// Missing circle provenance, extension and collapse can decline the shortcut.
    pub(crate) fn retained_circular_component_on_range(
        &self,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<(RationalBezier2, crate::CircularArc2)>>> {
        let Some(source) = self.rational_source() else {
            return Ok(Classification::Decided(None));
        };
        if source.retained_circular_conic().is_none() {
            return Ok(Classification::Decided(None));
        }
        let strict = policy.strict_counterpart();
        if decided!(source.quadratic_homogeneous_controls(&strict)?, Ok).is_none()
            || !decided!(
                CurveParameterDomain2::new(&CurveParameterRange2::unit(), None)
                    .contains_finite_range(range, &strict)?,
                Ok
            )
        {
            return Ok(Classification::Decided(None));
        }
        let Some(component) = decided!(self.exact_circular_parallel_component(&strict)?, Ok) else {
            return Ok(Classification::Decided(None));
        };
        Ok(
            crate::arc_bezier::rational_bezier_circular_arc(&component, &strict)?
                .map(|arc| arc.map(|arc| (component, arc))),
        )
    }

    /// An exactly quadratic circle chart has no stationary parameter on its
    /// pole-free unit domain. Its existing concentric parallel construction
    /// preserves that parameter, so the shared circle relation and inverse
    /// can decide incidence without squaring the homogeneous speed expression.
    /// Declined recognition, extension domains, and coincident supports retain
    /// the general incidence authority.
    pub(super) fn retained_circular_source_incidence(
        &self,
        center: &Point2,
        radius_squared: &Real,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Vec<BezierParallelCircleIncidence2>>>> {
        let strict = policy.strict_counterpart();
        let Some((component, arc)) = decided!(
            self.retained_circular_component_on_range(range, &strict)?,
            Ok
        ) else {
            return Ok(Classification::Decided(None));
        };
        let points = match crate::intersect::circle_relation_from_supports(
            arc.center(),
            arc.radius_squared_ref(),
            center,
            radius_squared,
            &strict,
        )? {
            crate::CircleCircleRelation::Disjoint => {
                return Ok(Classification::Decided(Some(Vec::new())));
            }
            crate::CircleCircleRelation::Tangent { point } => vec![(point, true)],
            crate::CircleCircleRelation::Secant {
                first_point,
                second_point,
            } => {
                vec![(first_point, false), (second_point, false)]
            }
            crate::CircleCircleRelation::Coincident => return Ok(Classification::Decided(None)),
            crate::CircleCircleRelation::Uncertain { reason } => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let domain = CurveParameterDomain2::new(range, None);
        let mut contacts: Vec<BezierParallelCircleIncidence2> = Vec::new();
        for (point, tangent) in points {
            let parameters = decided!(
                component.retained_circle_point_parameters(&point, &strict)?,
                Ok
            );
            let crossing = if tangent {
                RealSign::Zero
            } else {
                let (x, y) = point.delta_from(arc.center());
                let (rx, ry) = point.delta_from(center);
                let sign = decided!(
                    crate::classify::classified_real_sign(&(x * ry - y * rx), &strict),
                    Ok
                );
                if arc.is_clockwise() {
                    product_sign(sign, RealSign::Negative)
                } else {
                    sign
                }
            };
            for parameter in parameters {
                if !decided!(
                    domain.contains_finite_parameter(&parameter.clone().into(), &strict)?,
                    Ok
                ) {
                    continue;
                }
                let mut insert_at = contacts.len();
                for (index, existing) in contacts.iter().enumerate() {
                    match decided!(
                        parameter.cmp_by_refinement_with_policy(&existing.parameter, &strict)?,
                        Ok
                    ) {
                        std::cmp::Ordering::Less => {
                            insert_at = index;
                            break;
                        }
                        std::cmp::Ordering::Greater => {}
                        std::cmp::Ordering::Equal => return Ok(Classification::Decided(None)),
                    }
                }
                contacts.insert(
                    insert_at,
                    BezierParallelCircleIncidence2 {
                        parameter,
                        radial_crossing_sign: Some(crossing),
                        point: Some(point.clone()),
                    },
                );
            }
        }
        Ok(Classification::Decided(Some(contacts)))
    }
}
