//! Exact rational offsets from a certified polynomial square root of the squared hodograph.

use super::*;

impl CertifiedPythagoreanHodographOffset2 {
    /// Select the sign of the stored polynomial square root on the finite chart
    /// and its optional incident ray. A negative sign selects the opposite
    /// rational offset. A zero in the included domain precludes a single sheet.
    /// The open ray excludes its barrier. Unresolved roots and order comparisons
    /// retain their reason so a caller can distinguish a decline from exhaustion.
    pub(in crate::bezier_offset) fn speed_sign_on_domain(
        &self,
        domain: CurveParameterDomain2<'_>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<RealSign>>> {
        let decision = policy.strict_predicate_pass(|| -> CurveResult<_> {
            let polynomial = self.speed_polynomial.as_ref();
            let coefficients = polynomial.coefficients();
            let sign = if domain.finite == &CurveParameterRange2::unit() {
                // Construction already excluded unit-chart roots.
                decided!(
                    crate::classify::classified_real_sign(&coefficients[0], policy),
                    Ok
                )
            } else if let Some(sign) = decided!(
                strict_polynomial_sign_on_curve_region_range(coefficients, domain.finite, policy)?,
                Ok
            ) {
                sign
            } else {
                if !decided!(domain.finite_roots(polynomial, policy)?, Ok).is_empty() {
                    return Ok(Classification::Decided(None));
                }
                let interior = decided!(domain.finite.strict_interior_scalar(policy)?, Ok);
                decided!(
                    crate::classify::classified_real_sign(&polynomial.evaluate(&interior), policy),
                    Ok
                )
            };
            if sign == RealSign::Zero {
                return Ok(Classification::Decided(None));
            }
            let Some(extension) = domain.extension else {
                return Ok(Classification::Decided(Some(sign)));
            };
            let anchor_sign = decided!(
                crate::classify::classified_real_sign(
                    &Real::eval_poly(coefficients, extension.anchor),
                    policy
                ),
                Ok
            );
            if anchor_sign != sign {
                return Ok(Classification::Decided(None));
            }
            if coefficients.len() == 1 {
                return Ok(Classification::Decided(Some(sign)));
            }
            let roots = decided!(
                polynomial.isolate_incident_ray_roots_with_policy(
                    extension.anchor,
                    extension.direction,
                    policy
                )?,
                Ok
            );
            for root in roots {
                let Some(barrier) = extension.barrier else {
                    return Ok(Classification::Decided(None));
                };
                let order = decided!(root.cmp_by_refinement_with_policy(barrier, policy)?, Ok);
                if match extension.direction {
                    BezierParameterRayDirection2::Increasing => order.is_lt(),
                    BezierParameterRayDirection2::Decreasing => order.is_gt(),
                } {
                    return Ok(Classification::Decided(None));
                }
            }
            Ok(Classification::Decided(Some(sign)))
        })?;
        Ok(crate::policy::classification_after_work(decision))
    }
}

impl BezierParallel2 {
    /// Materializes this parallel exactly when the homogeneous hodograph is Pythagorean.
    ///
    /// For a rational source `(X/W, Y/W)`, let
    /// `H = (X'W-XW', Y'W-YW')`. If `H dot H = sigma^2` for a polynomial
    /// `sigma` with certified nonzero sign over `[0, 1]`, the unit normal is
    /// rational and the complete parallel is converted to an arbitrary-degree
    /// [`RationalBezier2`]. Polynomial PH curves are the `W=1` specialization.
    /// `None` means this authored-unit PH construction is unavailable, for
    /// example because the polynomial-square identity fails or the source has
    /// a stationary parameter or pole. Unresolved scalar signs remain explicit
    /// [`Classification::Uncertain`] internally and become typed blockers here.
    /// A refused reservation for the translated line or the homogeneous
    /// control net blocks the attempt. Retrying can reuse a completed speed
    /// proof. A failed materialization leaves the offset cache unfilled.
    /// Refusing the shared speed or offset record blocks publication
    /// of that record. Scalar arithmetic can allocate separately.
    pub fn exact_pythagorean_hodograph_offset(
        &self,
    ) -> crate::ExactCurveResult<Option<CertifiedPythagoreanHodographOffset2>> {
        self.exact_pythagorean_hodograph_offset_with_policy(&crate::policy::principal_context())
            .map_err(|cause| {
                crate::ExactCurveError::invalid(
                    crate::CurveOperation2::Offset,
                    crate::CurveFamily2::AnalyticParallel,
                    cause,
                )
            })
            .and_then(|value| {
                crate::ExactCurveError::decided_for(
                    crate::CurveOperation2::Offset,
                    crate::CurveFamily2::AnalyticParallel,
                    value,
                )
            })
    }

    /// Certify the unit chart under the strict counterpart of the caller's policy.
    /// Cache a rational offset or a completed decline. A refused Bernstein row
    /// or control net blocks fallback and leaves the distance cache untouched.
    pub(crate) fn exact_pythagorean_hodograph_offset_with_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CertifiedPythagoreanHodographOffset2>>> {
        if hypersolve::work_budget::exhaustion().is_some() {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        if let Some(cached) = self.data.certified_ph_offset.get() {
            return Ok(Classification::Decided(cached.as_deref().cloned()));
        }
        // Curve construction is structural. APPROXIMATE_512 may terminate an
        // equality predicate, but it must never select a speed sheet or mint a
        // rational component. Reuse only the caller's STRICT counterpart here.
        let decision = crate::policy::classify_resource_errors(
            self.compute_pythagorean_hodograph_offset(&policy.strict_counterpart()),
        )?;
        let offset = decided!(crate::policy::classification_after_work(decision), Ok);
        crate::policy::classify_resource_errors(self.retain_certified_ph_offset(offset))
    }

    /// Publish the first completed PH decision for this distance and unit chart.
    /// Repeated calls reuse either its rational curve or its recorded decline.
    /// Denial before publication leaves the cache available for retry.
    fn retain_certified_ph_offset(
        &self,
        offset: Option<CertifiedPythagoreanHodographOffset2>,
    ) -> CurveResult<Classification<Option<CertifiedPythagoreanHodographOffset2>>> {
        let shared = offset.map(crate::storage::share).transpose()?;
        decided!(crate::policy::decided_after_work(()), Ok);
        let _ = self.data.certified_ph_offset.set(shared);
        Ok(Classification::Decided(
            self.data
                .certified_ph_offset
                .get()
                .expect("a certified PH result was retained")
                .as_deref()
                .cloned(),
        ))
    }

    /// Retains the complete source hodograph's unit speed proof independently
    /// of offset distance. Primitive fields selected on a regular range obtain
    /// their own certificate and never populate this source-wide cache.
    fn source_unit_ph_speed(
        &self,
        tangent_x: &[Real],
        tangent_y: &[Real],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<triomphe::Arc<BezierParameterPolynomial>>>> {
        if let Some(speed) = self.data.source.unit_ph_speed.get() {
            return Ok(Classification::Decided(speed.clone()));
        }
        let decision = certify_ph_speed_on_range(
            tangent_x,
            tangent_y,
            &Real::zero(),
            &CurveParameterRange2::unit(),
            policy,
        )?;
        Ok(crate::policy::classification_after_work(decision)
            .map(|speed| self.data.source.unit_ph_speed.get_or_init(|| speed).clone()))
    }

    /// Translate a certified line directly. Otherwise certify its homogeneous
    /// tangent speed on the unit chart and construct the corresponding normal sheet.
    #[cold]
    fn compute_pythagorean_hodograph_offset(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<CertifiedPythagoreanHodographOffset2>>> {
        // A retained quadratic line is an affine degree elevation by
        // construction.  Reuse that certificate before rebuilding the zero
        // quadratic coefficient from independently embedded endpoint fields:
        // the latter equality can be harder to prove than the authored line
        // fact even though its hodograph is constant.
        if let BezierParallelSource2::Quadratic(source) = self.source()
            && let Some(line) = source.retained_exact_line_image()
        {
            let offset_line = line.offset_left(self.distance().clone())?;
            let translation = offset_line.start().delta_from(line.start());
            let points = source.control_points();
            let mut controls = decided!(crate::storage::workspace(points.len()), Ok);
            controls.extend(
                points
                    .into_iter()
                    .map(|point| point.translated(translation.0.clone(), translation.1.clone())),
            );
            let mut weights = decided!(crate::storage::workspace(controls.len()), Ok);
            weights.resize(controls.len(), Real::one());
            let curve =
                RationalBezier2::try_new_with_exact_line_image(controls, weights, offset_line)?;
            let (dx, dy) = line.delta();
            let speed_polynomial = match self.source_unit_ph_speed(&[dx], &[dy], policy)? {
                Classification::Decided(Some(speed)) => speed,
                Classification::Decided(None) => return Ok(Classification::Decided(None)),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            return Ok(Classification::Decided(Some(
                CertifiedPythagoreanHodographOffset2 {
                    curve,
                    speed_polynomial,
                    source_degree: 2,
                    distance: self.distance().clone(),
                },
            )));
        }
        let differential = self.differential()?;
        let speed = match self.source_unit_ph_speed(
            &differential.tangent_x,
            &differential.tangent_y,
            policy,
        )? {
            Classification::Decided(Some(speed)) => speed,
            Classification::Decided(None) => return Ok(Classification::Decided(None)),
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        Ok(self
            .compute_pythagorean_hodograph_offset_from_tangent_field(
                &differential.tangent_x,
                &differential.tangent_y,
                &speed,
                &CurveParameterRange2::unit(),
                true,
                policy,
            )?
            .map(|curve| {
                curve.map(|curve| CertifiedPythagoreanHodographOffset2 {
                    curve,
                    speed_polynomial: speed,
                    source_degree: self.source_degree(),
                    distance: self.distance().clone(),
                })
            }))
    }

    /// Materializes one exact rational parallel from an oriented PH tangent
    /// field. The field can be either the source's complete homogeneous
    /// hodograph or the primitive GCD quotient selected on one regular range.
    /// The retained speed certificate selects the polynomial sheet and proves
    /// root exclusion on `range`. Callers prove that the field orientation agrees
    /// with the source before entering this constructor.
    /// Form the homogeneous numerators Xσ−dWHᵧ and Yσ+dWHₓ over Wσ.
    /// A refused row or control net withholds the whole chart.
    #[cold]
    pub(super) fn compute_pythagorean_hodograph_offset_from_tangent_field(
        &self,
        tangent_x: &[Real],
        tangent_y: &[Real],
        speed_polynomial: &BezierParameterPolynomial,
        range: &CurveParameterRange2,
        allow_circular_specialization: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<RationalBezier2>>> {
        use crate::bezier_algebraic_image::quotient;
        use crate::bezier_power::{polynomial_difference, polynomial_scaled, polynomial_sum};
        use crate::storage::{copy, require_slots};
        let speed = speed_polynomial.coefficients();
        // Preserve a constant tangent field as a direct affine translation.
        // The general homogeneous formula is algebraically equivalent, but it
        // introduces canceling speed radicals into every control coordinate.
        // Keeping the source coefficients intact is both smaller and essential
        // when an opaque authored coefficient proves line rank by correlation.
        if let ([tangent_x], [tangent_y]) = (tangent_x, tangent_y) {
            let translation_x = ((-self.distance() * tangent_y) / &speed[0])?;
            let translation_y = ((self.distance() * tangent_x) / &speed[0])?;
            let source = self.source().to_rational_bezier()?;
            let curve = source.transformed_affine([
                &Real::one(),
                &Real::zero(),
                &Real::zero(),
                &Real::one(),
                &translation_x,
                &translation_y,
            ])?;
            return Ok(Classification::Decided(Some(curve)));
        }
        let rational_source = self.rational_source();
        let rational_power_basis = match rational_source {
            Some(source) => Some(source.homogeneous_power_basis()?),
            None => None,
        };
        let polynomial_power_basis = if rational_source.is_none() {
            Some(self.polynomial_power_basis()?)
        } else {
            None
        };
        let (source_x, source_y) = match (rational_power_basis, polynomial_power_basis) {
            (Some(source), None) => (&source.x_numerator, &source.y_numerator),
            (None, Some((source_x, source_y))) => (source_x, source_y),
            _ => unreachable!("parallel source has exactly one power basis"),
        };
        let weight = if let Some(source) = rational_power_basis {
            let weight = polynomial_trim_structural_zeros(require_slots(copy(&source.weight))?);
            let weight_polynomial =
                match polynomial_from_coefficients(require_slots(copy(&weight))?, policy)? {
                    Classification::Decided(Some(polynomial)) => polynomial,
                    Classification::Decided(None) => return Ok(Classification::Decided(None)),
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
            match CurveParameterDomain2::new(range, None)
                .finite_roots(&weight_polynomial, policy)?
            {
                Classification::Decided(roots) if roots.is_empty() => {}
                Classification::Decided(_) => return Ok(Classification::Decided(None)),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            Some(weight)
        } else {
            None
        };
        if allow_circular_specialization
            && let Some(curve) = decided!(
                crate::policy::optional_specialization(
                    self.exact_circular_parallel_component(policy)?
                ),
                Ok
            )
        {
            return Ok(Classification::Decided(Some(curve)));
        }

        let multiply =
            |left: &[Real], right: &[Real]| require_slots(quotient::product(left, right));
        let (normal_x_term, normal_y_term, denominator) = if let Some(weight) = weight {
            let weighted_distance =
                polynomial_scaled(require_slots(copy(&weight))?, self.distance());
            (
                multiply(&weighted_distance, tangent_y)?,
                multiply(&weighted_distance, tangent_x)?,
                multiply(&weight, speed)?,
            )
        } else {
            (
                polynomial_scaled(require_slots(copy(tangent_y))?, self.distance()),
                polynomial_scaled(require_slots(copy(tangent_x))?, self.distance()),
                require_slots(copy(speed))?,
            )
        };
        let numerator_x = polynomial_difference(&multiply(source_x, speed)?, &normal_x_term)?;
        let numerator_y = polynomial_sum(&multiply(source_y, speed)?, &normal_y_term)?;
        let base_degree = numerator_x
            .len()
            .max(numerator_y.len())
            .max(denominator.len())
            .saturating_sub(1);
        let weights = power_to_bernstein_coefficients(&denominator, base_degree)?;
        let x = power_to_bernstein_coefficients(&numerator_x, base_degree)?;
        let y = power_to_bernstein_coefficients(&numerator_y, base_degree)?;
        let mut controls = decided!(crate::storage::workspace(weights.len()), Ok);
        controls.extend(
            x.into_iter()
                .zip(y)
                .zip(weights)
                .map(|((x, y), weight)| crate::HomogeneousControl2::new(x, y, weight)),
        );
        RationalBezier2::from_homogeneous_controls_with_policy(controls, policy)
            .map(|curve| curve.map(Some))
    }
}

#[cfg(test)]
/// Exercise publication and retry at the public offset entry point.
mod tests {
    use super::*;

    /// A denied public query leaves cold caches vacant and warm entries reusable.
    /// The straight segment translates by its left normal. The parabola has
    /// squared speed 4 + 4t², which admits no polynomial square root.
    #[test]
    fn denied_ph_recognition_preserves_caches_and_retries_both_outcomes() {
        let line = LineSeg2::try_new(pt!(0, 0), pt!(2, 0)).unwrap();
        for (source, is_line) in [
            (QuadraticBezier2::from_line_segment(line).unwrap(), true),
            (
                QuadraticBezier2::new(pt!(0, 0), pt!(1, 0), pt!(2, 1)),
                false,
            ),
        ] {
            let parallel = source.parallel_left(Real::one()).unwrap();
            for warm in [false, true] {
                let cache_state = || {
                    (
                        parallel.data.certified_ph_offset.get().is_some(),
                        parallel.data.source.unit_ph_speed.get().is_some(),
                    )
                };
                assert_eq!(cache_state(), (warm, warm));
                let denied = hypersolve::work_budget::with_budget(crate::WorkBudget::ZERO, || {
                    hypersolve::work_budget::consume(crate::WorkKind::AlgebraicPromotion, 1)
                        .unwrap_err();
                    let error = parallel.exact_pythagorean_hodograph_offset().unwrap_err();
                    assert!(matches!(error, crate::ExactCurveError::Blocked(blocker)
                        if blocker.reason() == UncertaintyReason::BudgetExhausted));
                });
                assert_eq!(
                    denied.result.unwrap_err().kind(),
                    crate::WorkKind::AlgebraicPromotion
                );
                assert_eq!(cache_state(), (warm, warm));
                let offset = parallel.exact_pythagorean_hodograph_offset().unwrap();
                if is_line {
                    let offset = offset.expect("a line has constant speed");
                    assert_eq!(offset.curve().start(), &pt!(0, 1));
                    assert_eq!(offset.curve().end(), &pt!(2, 1));
                    assert_eq!(offset.speed_polynomial(), &[Real::from(2)]);
                } else {
                    assert!(offset.is_none());
                }
            }
        }
    }

    /// Zero displacement reuses the source across its stationary parameter.
    /// That shortcut still owes the caller an outstanding work failure.
    #[test]
    fn zero_distance_domain_image_retries_after_work_denial() {
        let source = QuadraticBezier2::new(pt!(4, 0), pt!(2, 0), pt!(1, 0));
        let parallel = source.parallel_left(Real::zero()).unwrap();
        let range = CurveParameterRange2::new_validated(Real::one().into(), Real::from(3).into());
        let domain = CurveParameterDomain2::new(&range, None);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let select = || {
                parallel
                    .rational_parallel_components_in_domains([domain], &policy)
                    .unwrap()
            };
            let denied = hypersolve::work_budget::with_budget(crate::WorkBudget::ZERO, || {
                hypersolve::work_budget::consume(crate::WorkKind::AlgebraicPromotion, 1)
                    .unwrap_err();
                assert!(matches!(
                    select(),
                    Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                ));
            });
            assert_eq!(
                denied.result.unwrap_err().kind(),
                crate::WorkKind::AlgebraicPromotion
            );
            let Classification::Decided(Some([curve])) = select() else {
                panic!("zero displacement has the source image on the whole domain");
            };
            for (t, x) in [(1, 1), (2, 0), (3, 1)] {
                assert_eq!(
                    curve.point_at_affine_classified(&Real::from(t), &policy),
                    Classification::Decided(Point2::new(Real::from(x), Real::zero()))
                );
            }
        }
    }

    /// The stationary point of x=(t−2)² separates two opposite left normals.
    /// A ray may end at that point, or stop sooner, but cannot continue across
    /// it using a single rational offset. An unresolved barrier is retryable.
    #[test]
    fn ph_speed_sheet_clips_the_open_ray_at_its_exact_barrier() {
        let parallel = QuadraticBezier2::new(pt!(4, 0), pt!(2, 0), pt!(1, 0))
            .parallel_left(Real::one())
            .unwrap();
        let offset = parallel
            .exact_pythagorean_hodograph_offset()
            .unwrap()
            .unwrap();
        let stationary = BezierParameter2::Exact(Real::from(2));
        // sqrt(4097/1024) lies just past 2. The supplied isolator straddles 2.
        let past = BezierParameter2::Algebraic(
            BezierAlgebraicParameter2::try_isolate(
                BezierParameterPolynomial::try_new_power_basis(vec![
                    Real::from(-4097),
                    Real::zero(),
                    Real::from(1024),
                ])
                .unwrap(),
                BezierParameterInterval::try_new(r!(7 / 4), r!(9 / 4)).unwrap(),
            )
            .unwrap(),
        );
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (range, anchor, direction, sign) in [
                (
                    CurveParameterRange2::unit(),
                    Real::one(),
                    BezierParameterRayDirection2::Increasing,
                    RealSign::Positive,
                ),
                (
                    CurveParameterRange2::new_validated(Real::from(3).into(), Real::from(4).into()),
                    Real::from(3),
                    BezierParameterRayDirection2::Decreasing,
                    RealSign::Negative,
                ),
            ] {
                let domain = |barrier| {
                    CurveParameterDomain2::new(
                        &range,
                        Some(BezierParameterRay2 {
                            anchor: &anchor,
                            direction,
                            barrier,
                        }),
                    )
                };
                let select = |barrier| {
                    offset
                        .speed_sign_on_domain(domain(barrier), &policy)
                        .unwrap()
                };
                assert_eq!(
                    select(Some(&stationary)),
                    Classification::Decided(Some(sign))
                );
                let denied = hypersolve::work_budget::with_budget(crate::WorkBudget::ZERO, || {
                    assert_eq!(
                        select(Some(&past)),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                });
                assert!(denied.result.is_err());
                assert_eq!(
                    select(Some(&past)),
                    Classification::Decided(
                        if direction == BezierParameterRayDirection2::Increasing {
                            None
                        } else {
                            Some(sign)
                        }
                    )
                );
                assert_eq!(select(None), Classification::Decided(None));
            }
        }
    }
}
