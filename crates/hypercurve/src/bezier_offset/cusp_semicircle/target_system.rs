//! Assemble and cache recursive circle equations over a rational or parallel target.

use super::*;

impl BezierAlgebraicCuspSemicircle2 {
    /// Cache formal target equations for this target allocation and
    /// predicate mode. Recheck work and frame evidence on a hit. The
    /// caller still has to prove regularity at each admitted parameter.
    /// Publish only after obtaining the target's shared identity token.
    /// A refused token leaves any previous entry intact and permits retry.
    pub(in crate::bezier_offset) fn recursive_circle_parallel_system(
        &self,
        other: &BezierParallel2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<triomphe::Arc<BezierRecursiveCircleTargetSystem2>>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        decided!(self.consume_frame_policy(policy)?, Ok);
        let cached = self
            .data
            .parallel_system_cache
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .as_ref()
            .filter(|cached| {
                cached.policy == *policy
                    && cached.permits_approximate_512 == policy.permits_approximate_512()
                    && other
                        .data
                        .equation_key
                        .get()
                        .is_some_and(|key| triomphe::Arc::ptr_eq(&cached.target, key))
            })
            .map(|cached| cached.system.clone());
        if let Some(cached) = cached {
            return Ok(crate::policy::decided_after_work(cached));
        }
        let built = crate::policy::classification_after_work(
            self.recursive_circle_target_system(other, false, true, policy)?,
        );
        if let Classification::Decided(system) = &built {
            let target = match other
                .data
                .equation_key
                .get_or_try_init(|| crate::storage::proof_owner(()))
            {
                Ok(key) => key,
                Err(UncertaintyReason::StorageUnavailable) => {
                    return Err(CurveError::StorageUnavailable);
                }
                Err(reason) => return Ok(Classification::Uncertain(reason)),
            };
            let mut cache = self
                .data
                .parallel_system_cache
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            decided!(crate::policy::poll_work(), Ok);
            *cache = Some(BezierCircleParallelSystemCacheEntry2 {
                target: target.clone(),
                policy: *policy,
                permits_approximate_512: policy.permits_approximate_512(),
                system: system.clone(),
            });
        }
        Ok(built)
    }

    /// Require a finite rational target on the supplied range. Embed it at zero
    /// distance with unit procedural speed so stationary target parameters do not
    /// require a unit normal.
    pub(in crate::bezier_offset) fn recursive_selected_radial_rational_system(
        &self,
        other: &RationalBezier2,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<triomphe::Arc<BezierRecursiveCircleTargetSystem2>>> {
        match other.denominator_sign(range) {
            Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        let target = BezierParallel2::from_source(
            BezierParallelSource2::Rational(other.clone()),
            Real::zero(),
        )?;
        self.recursive_circle_target_system(&target, true, false, policy)
    }

    /// Express the target relative to the selected circle field. Rational input uses
    /// unit speed. A parallel keeps its normal sheet and may also use a direct pair
    /// projection. Build the global projection only when requested and stop if the
    /// specialization refuses resources. Share the squared speed across
    /// all five expressions. A refused speed, norm or system owner
    /// discards the incomplete equations and permits a fresh attempt.
    pub(in crate::bezier_offset) fn recursive_circle_target_system(
        &self,
        other: &BezierParallel2,
        unit_target_speed: bool,
        project_incidence: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<triomphe::Arc<BezierRecursiveCircleTargetSystem2>>> {
        let frame = match self.recursive_circle_frame_authority(policy)? {
            Classification::Decided(Some(frame)) => frame,
            Classification::Decided(None) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let source = other.source_power_basis()?;
        let differential = other.differential()?;
        let unit_weight = [Real::one()];
        let source_weight = source.weight.unwrap_or(&unit_weight);
        let field = frame.field.clone();
        let circular_incidence =
            if unit_target_speed && let BezierParallelSource2::Rational(curve) = other.source() {
                decided!(
                    self.recursive_rational_circle_incidence_polynomial(curve, &frame, policy)?,
                    Ok
                )
            } else {
                None
            };
        #[cfg(feature = "dispatch-trace")]
        if circular_incidence.is_some() {
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-circle-rational-kernel",
                "circular-radical-axis",
            );
        }
        let assembled = decided!(
            Classification::from((|| {
                let real = |coefficients: &[Real]| {
                    recursive_quadratic_real_polynomial(&field, coefficients.iter().cloned())
                };
                let add = |first: &[RecursiveQuadraticValue],
                           second: &[RecursiveQuadraticValue]| {
                    recursive_quadratic_polynomial_combine(first, second, false)
                };
                let subtract = |first: &[RecursiveQuadraticValue],
                                second: &[RecursiveQuadraticValue]| {
                    recursive_quadratic_polynomial_combine(first, second, true)
                };
                let multiply = |first: &[RecursiveQuadraticValue],
                                second: &[RecursiveQuadraticValue]| {
                    recursive_quadratic_polynomial_multiply(first, second)
                };
                let scale = |polynomial: &[RecursiveQuadraticValue], scale: &Real| {
                    recursive_quadratic_polynomial_scale_real(polynomial, scale)
                };
                let scale_value =
                    |polynomial: &[RecursiveQuadraticValue], scale: &RecursiveQuadraticValue| {
                        recursive_quadratic_polynomial_scale(polynomial, scale)
                    };

                let x = decided!(real(source.x_numerator), Ok);
                let y = decided!(real(source.y_numerator), Ok);
                let weight = decided!(real(source_weight), Ok);
                let tangent_x = decided!(real(&differential.tangent_x), Ok);
                let tangent_y = decided!(real(&differential.tangent_y), Ok);
                let speed_squared = if unit_target_speed {
                    decided!(real(&[Real::one()]), Ok)
                } else {
                    add(
                        &multiply(&tangent_x, &tangent_x)?,
                        &multiply(&tangent_y, &tangent_y)?,
                    )?
                };
                let speed_squared = decided!(crate::storage::share_slice(speed_squared), Ok);
                let normal_x = scale(&tangent_y, &(-other.distance()))?;
                let normal_y = scale(&tangent_x, other.distance())?;
                // With C=(Cx/D,Cy/D), R=D(X,Y)-W(Cx,Cy), and
                // N=d*J(H), the exact circle equation is
                //
                //   sqrt(S) (|R|^2 + W^2 D^2(d^2-r^2))
                //     + 2 W D R.N = 0.
                //
                // Analytic parallels square this one procedural target-speed root
                // to enumerate candidates. A rational target is the exact
                // zero-distance specialization with procedural speed fixed to
                // one, so its unsquared circle polynomial is projected directly;
                // derivative zeros then remain geometric candidates only when
                // they actually satisfy the circle equation.
                let radial_x = subtract(
                    &scale_value(&x, &frame.center.denominator)?,
                    &scale_value(&weight, &frame.center.x)?,
                )?;
                let radial_y = subtract(
                    &scale_value(&y, &frame.center.denominator)?,
                    &scale_value(&weight, &frame.center.y)?,
                )?;
                let weight_denominator = scale_value(&weight, &frame.center.denominator)?;
                let radius_squared = self.radial_distance() * self.radial_distance();
                let distance_radius = other.distance() * other.distance() - &radius_squared;
                let circle_radical = match circular_incidence {
                    Some(incidence) => incidence,
                    None => add(
                        &add(
                            &multiply(&radial_x, &radial_x)?,
                            &multiply(&radial_y, &radial_y)?,
                        )?,
                        &scale(
                            &multiply(&weight_denominator, &weight_denominator)?,
                            &distance_radius,
                        )?,
                    )?,
                };
                let radial_dot_normal = add(
                    &multiply(&radial_x, &normal_x)?,
                    &multiply(&radial_y, &normal_y)?,
                )?;
                let circle_rational = scale(
                    &multiply(&weight_denominator, &radial_dot_normal)?,
                    &Real::from(2_i8),
                )?;
                let circle = BezierRecursiveQuadraticParallelExpression2::new(
                    circle_rational,
                    circle_radical,
                    speed_squared.clone(),
                )?;
                let (base, projection) = if project_incidence {
                    let projected_coefficients = circle.elimination_row(unit_target_speed)?;
                    let (base, projection) =
                        recursive_quadratic_polynomial_projection(&projected_coefficients)?;
                    (base, Some(projection))
                } else {
                    (field.retained_base().clone(), None)
                };
                let (anchor_x, anchor_y, anchor_denominator) =
                    frame.center.difference_numerators(&frame.support_center)?;
                let weight_squared = multiply(&weight, &weight)?;
                let weight_squared_denominator =
                    scale_value(&weight_squared, &frame.center.denominator)?;
                let cross_anchor_radial = subtract(
                    &scale_value(&radial_y, &anchor_x)?,
                    &scale_value(&radial_x, &anchor_y)?,
                )?;
                let cross_anchor_normal = subtract(
                    &scale_value(&normal_y, &anchor_x)?,
                    &scale_value(&normal_x, &anchor_y)?,
                )?;
                let dot_anchor_radial = add(
                    &scale_value(&radial_x, &anchor_x)?,
                    &scale_value(&radial_y, &anchor_y)?,
                )?;
                let dot_anchor_normal = add(
                    &scale_value(&normal_x, &anchor_x)?,
                    &scale_value(&normal_y, &anchor_y)?,
                )?;
                let selected_scale =
                    self.radial_distance() * &frame.normal_denominator * self.turn_sign();
                let diameter_scale = self.radial_distance() * &frame.normal_denominator;
                let selected_half_plane = BezierRecursiveQuadraticParallelExpression2::new(
                    scale(
                        &multiply(&weight_squared_denominator, &cross_anchor_normal)?,
                        &selected_scale,
                    )?,
                    scale(&multiply(&weight, &cross_anchor_radial)?, &selected_scale)?,
                    speed_squared.clone(),
                )?;
                let diameter = BezierRecursiveQuadraticParallelExpression2::new(
                    scale(
                        &multiply(&weight_squared_denominator, &dot_anchor_normal)?,
                        &diameter_scale,
                    )?,
                    scale(&multiply(&weight, &dot_anchor_radial)?, &diameter_scale)?,
                    speed_squared.clone(),
                )?;
                let radius_squared_scale =
                    &radius_squared * &frame.normal_denominator * &frame.normal_denominator;
                let radius_squared_denominator = BezierRecursiveQuadraticParallelExpression2::new(
                    decided!(real(&[Real::zero()]), Ok),
                    scale(
                        &scale_value(&weight_squared_denominator, &anchor_denominator)?,
                        &radius_squared_scale,
                    )?,
                    speed_squared.clone(),
                )?;

                let radial_dot_tangent = add(
                    &multiply(&radial_x, &tangent_x)?,
                    &multiply(&radial_y, &tangent_y)?,
                )?;
                let tangent_cross_source = scale(
                    &multiply(&weight, &radial_dot_tangent)?,
                    &(-self.turn_sign()),
                )?;
                let cross_radial_tangent = subtract(
                    &multiply(&radial_x, &tangent_y)?,
                    &multiply(&radial_y, &tangent_x)?,
                )?;
                let cross_normal_tangent = subtract(
                    &multiply(&normal_x, &tangent_y)?,
                    &multiply(&normal_y, &tangent_x)?,
                )?;
                let tangent_dot_source = BezierRecursiveQuadraticParallelExpression2::new(
                    scale(
                        &multiply(&weight_squared_denominator, &cross_normal_tangent)?,
                        &self.turn_sign(),
                    )?,
                    scale(
                        &multiply(&weight, &cross_radial_tangent)?,
                        &self.turn_sign(),
                    )?,
                    speed_squared.clone(),
                )?;
                Ok(Classification::Decided((
                    base,
                    projection,
                    circle,
                    selected_half_plane,
                    diameter,
                    radius_squared_denominator,
                    tangent_cross_source,
                    tangent_dot_source,
                    weight,
                )))
            })()),
            Ok
        );
        let (
            base,
            projection,
            circle,
            selected_half_plane,
            diameter,
            radius_squared_denominator,
            tangent_cross_source,
            tangent_dot_source,
            weight,
        ) = decided!(assembled, Ok);
        let direct_pair_fast_path = if unit_target_speed || !self.uses_selected_radial_frame() {
            None
        } else {
            decided!(
                crate::policy::optional_predicate(
                    self.direct_pair_radial_parallel_fast_path(other, policy)?
                ),
                Ok
            )
        };
        Ok(Classification::from(crate::storage::proof_owner(
            BezierRecursiveCircleTargetSystem2 {
                field,
                base,
                direct_pair_fast_path,
                unit_target_speed,
                projection,
                incidence_univariate: OnceLock::new(),
                represented_center_schedule: OnceLock::new(),
                circle,
                selected_half_plane,
                diameter,
                radius_squared_denominator,
                tangent_cross_source,
                tangent_dot_source,
                weight,
            },
        )))
    }
}
